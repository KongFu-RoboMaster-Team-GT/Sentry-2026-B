"""Offline dual Cortex-M4 v5 acceptance. No device or network access.
python -B tests/run_nav_sample.py [--baseline path/to/ec0c21e]
"""
import argparse
from collections import defaultdict
from math import cos, sin, hypot, pi, tau, atan2, degrees
from pathlib import Path
import struct

from run_pc_velocity import M4, ROOT, BUILD, checked, cmd, compile_role, flags, vel, sbus
from run_rotation_guard import radio, UP, MID, DOWN, FOLLOW, FREE, PC, SPIN, ON, RELEASE, GRANT, GIMBAL

BODY, REVOKE, QUERY = cmd(8, b'\0'), cmd(9, b'\0'), cmd(6, b'')
INPUT, YAW, OMEGA, SAMPLE, FEEDBACK, SELECT, CLOCK, ECHO, BEACON, STATUS = (
    0x320, 0x321, 0x322, 0x323, 0x324, 0x325, 0x326, 0x327, 0x328, 0x32f)
OK, DISABLED, SESSION, SYNC, PARTIAL, CRC, ORDER, STALE, ANGLE, WHEELS, TURNING, RATE, PHASE, MISSED, DUP, GAP, UNVERIFIED, BLOCKED, UNREADY, RC, BUS, STOP = range(22)
MASK = 0xffffffff
STEP = .00080035


def u32(buf, i):
    return struct.unpack_from('<I', buf, i)[0]


def wrap(x):
    return (x + pi) % tau - pi


def heading(x, y, angle):
    return vel(cos(angle)*x + sin(angle)*y, -sin(angle)*x + cos(angle)*y)


def emulate(cpu, p, frames):
    assert len(frames) <= 10
    p[6] = len(frames)
    for n, (idx, data) in enumerate(frames):
        assert len(data) == 8
        p[100 + 9*n] = idx & 255
        p[101 + 9*n:109 + 9*n] = data
    cpu.step(p)
    b = bytes(cpu.uc.mem_read(cpu.sym['bridge_out'], 256))
    assert b[0] <= 10
    return b, [(0x300 + b[64 + 9*i], b[65 + 9*i:73 + 9*i]) for i in range(b[0])]


class Rig:
    cycles = 0

    def __init__(self, images, *, qualified=False, offset=(101000, 800), rate=2.48, angle=2.5):
        self.images = images
        self.t, self.offset, self.rate, self.angle = 0, list(offset), rate, angle
        self.qualified = qualified
        self.up, self.low = map(M4, images)
        self.seed = [500, 1500]
        self.q = [defaultdict(list), defaultdict(list)]
        self.drop, self.delay, self.extra = set(), {}, {}
        self.latest, self.count = {}, defaultdict(int)
        self.stop = self.lost = self.scan = self.calibrate = False
        self.rc, self.swc, self.forward = True, MID, MID
        self.sensors = 31
        self.rpm = (0, 0, 0, 0)
        self.body = 0.
        self.u = self.l = bytes(256)
        self.source = self.follow = self.ready = self.active = 0
        self.speed = self.target = self.w = self.x = self.y = self.tx = self.ty = 0.
        self.peak = self.bits = 0
        self.change = None
        self.short_echo = False

    def reboot(self, board):
        if board == 0:
            self.up = M4(self.images[0])
        else:
            self.low = M4(self.images[1])
        self.seed[board] = 3000 + self.t + board
        self.offset[board] = -self.t

    def send(self, board, frames):
        for idx, data in frames:
            self.count[idx] += 1
            self.latest[idx] = data
            if idx == INPUT:
                self.bits = flags(data)
            if idx in (INPUT, YAW, STATUS, OMEGA):
                assert data == checked(data)
            if idx in self.drop:
                continue
            if self.change:
                data = self.change(idx, data)
                if not data:
                    continue
            dt = self.delay.get(idx, 1)
            assert dt >= 1
            self.q[1-board][self.t+dt].append((idx, data))
            if idx in self.extra:
                self.q[1-board][self.t+self.extra[idx]].append((idx, data))

    def tick(self, usb=b'', *, upper=0, lower=0, rx=False, yaw=None, rpm=None,
             upper_bus=0, lower_bus=0, saturated=0):
        assert len(usb) <= 64
        t = self.t
        a, b = bytearray(224), bytearray(224)
        if self.rc and (rx or t % 10 == 0):
            upper |= 1
            a[8:33] = radio(self.swc, self.scan, self.stop, self.lost, self.forward)
        a[36:36+len(usb)] = usb
        for j, (p, op, bus) in enumerate(((a, upper, upper_bus), (b, lower, lower_bus))):
            struct.pack_into('<IBBBB', p, 0, (t+self.offset[j]) & MASK, op, len(usb), 0, self.qualified)
            struct.pack_into('<I', p, 216, self.seed[j])
            self.seed[j] = 0
            p[212:215] = bytes([bus, self.calibrate, saturated])
        if yaw is None:
            yaw = (148 + round(self.angle*8192/tau)) % 8192
        if rpm is None:
            rpm = round(self.rate*60/tau)
        b[192] = self.sensors
        struct.pack_into('>H5h', b, 194, yaw, rpm, *self.rpm)
        struct.pack_into('<f', b, 208, self.body)
        self.u, self.utx = emulate(self.up, a, self.q[0].pop(t, []))
        received = self.q[1].pop(t, [])
        if self.short_echo:
            # Upper reply arrives before the next lower HAL tick, RTT=1 ms.
            received.extend(pair for pair in self.utx if pair[0] == ECHO)
            self.drop.add(ECHO)
        self.l, self.ltx = emulate(self.low, b, received)
        self.send(0, self.utx)
        self.send(1, self.ltx)
        self.sel, self.active, self.ready, self.source, self.follow, self.blocked, self.enabled = self.l[1:8]
        prev = (self.x, self.y)
        self.tx, self.ty, self.x, self.y, self.w, self.theta, self.proxy, self.integral = struct.unpack_from('<8f', self.l, 8)
        self.speed, self.target = hypot(self.x, self.y), hypot(self.tx, self.ty)
        self.transforms, self.commits, self.usb, self.effective, self.latch = struct.unpack_from('<5I', self.l, 40)
        self.fault, self.sync, _, self.fast = self.l[60:64]
        self.ack = self.u[2]
        if self.sel and self.enabled and not (lower & 32):
            delta = hypot(self.x - prev[0], self.y - prev[1])
            self.peak = max(self.peak, delta)
            assert delta <= STEP, (self.t, prev, self.x, self.y, delta, self.fault)
        if self.enabled:
            assert bool(self.follow) == (self.source == FOLLOW)
            assert self.follow or self.integral == 0
            assert not (self.follow and (self.active or self.scan and self.bits & 0x10))
        if not self.qualified:
            assert not self.ready and not self.fast and not self.u[1] & 128
        assert self.target <= 3.000001 and self.speed <= 3.000001
        self.angle += .001*self.rate
        self.t += 1
        Rig.cycles += 1
        return self

    def run(self, n, usb=b'', **kwargs):
        for i in range(n):
            self.tick(usb if i == 0 else b'', **kwargs)
        return self

    def start(self, frame=GIMBAL):
        self.run(160, GRANT + frame)
        assert self.sync and self.sel and not self.active, self.summary()
        assert (self.u[1] & 0x60) == (0x60 if frame == GIMBAL else 0x20), self.summary()
        return self

    def query(self):
        self.tick(QUERY)
        packet = self.u[156:177]
        assert packet[:4] == b'\xaa\x55\x06\x10' and sum(packet[2:-1]) % 256 == packet[-1]
        assert packet[4:16] == bytes(12) and packet[17:19] == b'\x40\0', packet.hex()
        return packet[16], packet[19]

    def summary(self):
        return dict(t=self.t, bits=hex(self.bits), cmd=self.ack, U=list(self.u[1:8]),
                    L=list(self.l[1:8]), fault=self.fault, sync=self.sync, high=self.fast,
                    count=self.commits, rot=self.transforms, body=(self.tx, self.ty),
                    frames=dict(self.count), bad=u32(self.l, 248), state=list(self.l[232:236]))


def build():
    return tuple(compile_role(r, ROOT, 'nav_'+str(r), 'nav_sample_arm.c') for r in (1, 2))


def status_gates(images):
    for qualified in (False, True):
        p = Rig(images, qualified=qualified).start()
        assert p.query() == (255, 0xe3 if qualified else 0x63)
        p.tick(heading(.75, .25, p.angle))
        assert p.ack == 0
        p.run(12)
        assert p.query() == (255, 0xef if qualified else 0x6f)
        assert p.active and p.commits == p.transforms == 1
        p.run(220)
        assert not p.active and p.target == 0 and not p.u[3]
        assert p.query()[1] & 12 == 8
        p.run(2010)
        assert not p.query()[1] & 12
    p = Rig(images).start()
    p.tick(vel(1.01))
    assert p.ack == 3
    p.run(20)
    assert not p.active and not p.ready and not p.transforms and p.blocked
    p.run(30, vel(0))
    assert not p.blocked
    p.tick(vel(3))
    assert p.ack == 3 and not p.ready and not p.fast
    p.run(10)
    assert not p.target
    print('PASS release interlock: 63/6F, >1 rejected; synthetic qualification E3/EF, bit3 2 s, fault_flags 0040')


def straight(images):
    for speed, rate, direction in [(1, 2.48, 0), (1, -2.48, pi/4), (2, -2.48, 0),
                                   (2, 2.48, -.7), (3, 2.48, 0), (3, -2.48, pi/4)]:
        p = Rig(images, qualified=speed > 1, rate=rate,
                offset=(0xfffffe17, 0x80010480), angle=3 if rate > 0 else -3).start()
        p.scan, p.swc = True, UP
        p.run(3)
        p.delay[INPUT] = 2
        p.delay[SAMPLE] = 5
        p.extra[INPUT] = 4
        p.extra[SAMPLE] = 7
        p.extra[STATUS] = 3
        x, y = speed*cos(direction), speed*sin(direction)
        bound, delta, peak, count, latest = 0, 0, 0, 0, None
        origins, latency = {}, []
        n = (int(1250 * speed) // 50 + 5) * 50
        for i in range(n):
            packet = b''
            if i % 50 == 0:
                packet = heading(x, y, p.angle)
                origins[(p.offset[0]+p.t) & MASK] = p.angle
            p.tick(packet, lower=16 if i % 19 == 3 else 0)
            if packet:
                assert p.ack == 0, p.summary()
            assert not p.follow and not p.w, p.summary()
            assert not p.count.get(OMEGA)
            if p.transforms != count:
                assert p.transforms == count+1 == p.commits and p.usb == p.effective
                count += 1
                assert abs(wrap(p.theta*pi/180 - origins[p.usb])) < .00040, p.summary()
                latest = p.tx, p.ty
                latency.append(((p.latch-p.offset[1])-(p.usb-p.offset[0])) & MASK)
            if latest:
                assert latest == (p.tx, p.ty), (i, p.summary())
                bound = max(bound, hypot(x-p.tx, y-p.ty))
                delta = max(delta, abs(wrap(atan2(p.ty, p.tx)-direction)))
                peak = max(peak, p.speed)
                assert p.active and p.ready == (speed > 1), p.summary()
        assert p.transforms == p.commits == n//50 == p.count[SAMPLE]
        assert bound < .0059 and delta < .0035, (bound, delta)
        assert speed-.006 < peak < speed+.003 and max(latency) <= 15
        assert u32(p.u, 196) and u32(p.l, 208) and u32(p.l, 236)
        # All four wheels were deliberately fed measured zero. The ramp
        # therefore cannot be mistaken for a tracking measurement.
        assert p.l[224:232] == bytes(8) and p.l[232] == 15
        p.extra.clear()
        p.run(16, vel(0))
        assert p.target == 0 and p.transforms == count
        before = p.speed
        start = p.t
        while p.speed:
            p.tick(vel(0) if p.t % 50 == 0 else b'')
            assert p.speed <= before and p.t-start <= 1250*speed + 10
            before = p.speed
        assert p.peak <= STEP and p.peak > .000799
        print(f'PASS {"mock" if speed > 1 else "release"} {speed} m/s {rate:+.2f} heading={degrees(direction):+.1f} '
              f'USB=rotations={count} max_error={bound:.6f} m/s angle={degrees(delta):.4f} deg '
              f'peak_ref={peak:.6f} max_step={p.peak:.9f} latch_age={min(latency)}..{max(latency)} ms')


def duplicates(images):
    p = Rig(images).start()
    raw = vel(.81, -.35)
    p.tick(raw)
    p.run(2)
    target = p.tx, p.ty
    first = p.effective
    for i in range(3, 561):
        p.tick(raw if i % 50 == 0 and i <= 500 else b'')
        assert p.transforms == 1 and p.effective == first
        if i <= 200:
            assert target == (p.tx, p.ty) and p.active, (i, p.summary())
        else:
            assert p.target == 0 and not p.active and not p.u[3], (i, p.summary())
    assert not p.speed and u32(p.l, 220) >= 3 and not p.follow and p.u[5] & 1
    # Different pre-quantization binary32 values can map to the same counts.
    p.run(20, vel(.50001))
    before = p.latest[INPUT][:4]
    a = p.transforms
    p.run(50, vel(.50002))
    assert p.latest[INPUT][:4] == before and p.transforms == a+1
    p.run(20, vel(0))
    assert not p.target
    p.run(20, vel(.50002))
    assert p.transforms == a+2 and p.active
    p = Rig(images, rate=0, qualified=True).start()
    p.run(50, vel(2))
    p.run(50, vel(2))
    assert p.fast and p.active and p.transforms == 1 and u32(p.l, 220) == 1
    p.run(110)
    assert not p.active and not p.ready
    print('PASS same nonzero bytes: one transform, expires at +201 ms during 0.5 s resends; distinct raw/same counts, zero, stationary hold')


def passthrough(images):
    p = Rig(images).start(BODY)
    p.run(3, vel(.6, -.8, -.75))
    assert (p.tx, p.ty) != (0, 0)
    assert abs(p.tx-.6) < 1e-6 and abs(p.ty+.8) < 1e-6 and abs(p.w+.75) < 1e-6 and not p.transforms
    for i in range(150):
        p.tick()
        assert not p.transforms and abs(p.tx-.6) < 1e-6 and abs(p.ty+.8) < 1e-6
    p.run(25, GIMBAL)
    assert not p.active and not p.target and not p.w
    p.run(160)
    p.run(15, vel(.4))
    assert p.transforms == 1 and p.active
    p.run(200, BODY)
    assert not p.target and not p.u[1] & 192
    p.run(20, vel(-.45))
    assert p.tx < -.44 and p.ty == 0 and p.transforms == 1
    p.run(30, vel(.45))
    assert p.tx > .44 and p.x < p.tx and p.peak <= STEP
    print('PASS CMD08=0 unrotated with paired wz; frame switch discards old velocity; vector reversal')


def brake(p, why, *, allow=()):
    before, tx, ty = p.speed, p.x, p.y
    assert p.fault in (why, *allow) and p.target == 0 and not p.ready, p.summary()
    for i in range(250):
        p.tick()
        assert p.speed <= before and p.target == 0 and not p.follow, (i, p.summary())
        assert abs(tx*p.y - ty*p.x) < .000003
        before = p.speed
    assert p.speed == 0 and not p.active and not p.ready and p.blocked, p.summary()
    p.tick(heading(1.5, 0, p.angle))
    assert p.ack == 3 and not p.target
    p.run(70, vel(0))
    assert not p.blocked and p.target == 0, p.summary()


def hazards(images):
    def high():
        p = Rig(images, qualified=True).start()
        p.run(50, heading(1.8, .9, p.angle))
        assert p.fast and p.transforms == 1 and p.speed > .03, p.summary()
        return p
    p = high()
    p.run(2, heading(1.8, .9, p.angle-.124))
    brake(p, DUP)
    p = high()
    p.run(2, heading(1.8, .9, p.angle+.08))
    brake(p, PHASE)
    p = high()
    p.run(5)
    p.run(7, heading(1.8, .9, p.angle))
    brake(p, MISSED)
    p = high()
    p.run(25)
    brake(p, MISSED)
    for rate in (0, -2.48, 2.76):
        p = high()
        p.rate = rate
        p.tick()
        brake(p, RATE)
    p = high()
    p.rpm = (200, 200, 200, 200)
    p.tick()
    assert abs(p.proxy) > .05 and p.l[232] == 15
    p.rpm = (0,)*4
    brake(p, TURNING)
    p = high()
    p.body = .11
    p.tick()
    p.body = 0
    brake(p, UNVERIFIED)
    p = high()
    p.tick(yaw=8192)
    brake(p, ANGLE)
    p = high()
    p.sensors = 0x1e
    p.run(6)
    assert p.l[232] == 14
    p.sensors = 31
    brake(p, WHEELS)
    p = high()
    p.run(4, lower=32)
    p.tick()
    brake(p, GAP)
    p = high()
    p.tick(vel(2, 0, .1))
    assert p.ack == 3
    p.run(2)
    brake(p, UNREADY)
    print('PASS high faults: repeat, phase, +/-3 ms window, missed beat, stop/reverse/rate, measured wheels/body, encoder, stall, wz; directional braking and zero interlock')

def transport(images):
    # Each 0x320 companion is either committed as a unit or discarded.
    for lost in (INPUT, SAMPLE):
        p = Rig(images).start()
        p.run(50, vel(.56))
        p.drop.add(lost)
        p.tick(vel(-.53))
        p.drop.clear()
        p.run(22)
        assert not p.target and not p.active and p.transforms == 1, p.summary()
    p = Rig(images).start()
    p.delay[SAMPLE] = 11
    p.run(30, vel(.7))
    assert not p.active and not p.transforms and p.fault == PARTIAL
    p = Rig(images).start()
    p.delay[INPUT] = 4
    p.run(30, vel(.6))  # companion before marker
    assert not p.active and not p.transforms and u32(p.l, 208)
    for victim in (INPUT, SAMPLE):
        p = Rig(images).start()
        def corrupt(idx, d):
            if idx != victim:
                return d
            f = bytearray(d)
            f[3] ^= 1
            # 0x320 XOR valid; the paired CRC must still reject its changed target.
            return checked(f) if idx == INPUT else bytes(f)
        p.change = corrupt
        p.run(25, vel(.6, .1, 1))
        assert not p.active and not p.w and not p.transforms and u32(p.l, 204), p.summary()
    p = Rig(images).start()
    p.tick(vel(.5))
    old = p.latest[SAMPLE]
    p.run(49)
    p.change = lambda idx, d: old if idx == SAMPLE else d
    p.run(25, vel(-.5))
    assert p.fault == CRC and not p.target and p.transforms == 1
    # Independent USB capture clock, delayed parser and bracketing CAN encoder.
    p = Rig(images, rate=-2.48, angle=-pi+.37).start()
    t = p.t
    angle = p.angle
    p.sensors = 15
    p.tick(heading(.95, 0, angle), upper=128)
    p.sensors = 31
    p.run(3, upper=128)
    p.run(12)
    assert p.usb == (p.offset[0]+t) & MASK and p.transforms == 1 and p.tx > .944
    assert abs(wrap(p.theta*pi/180-angle)) < .00041
    p.run(30)
    p.tick(vel(.6), upper=128)
    p.run(24, upper=128)
    p.tick()
    assert p.ack == 3 and p.transforms == 1
    # The ADC/yaw sample at an invalid point must not be interpolated across a hole.
    p = Rig(images).start()
    p.run(3)
    p.sensors = 15
    p.run(5, vel(.6))
    p.sensors = 31
    p.run(25)
    assert not p.transforms and not p.target
    # 1..9 ms phase at USB, bounded main frame/companion CAN skew, dropped
    # duplicate frames and wrap of 8/16/32-bit serials are independent.
    p = Rig(images, offset=(0xfffffc00, 0xffffff10)).start()
    p.delay[SAMPLE] = 6
    p.extra[INPUT] = 2
    p.extra[SAMPLE] = 8
    samples = 0
    for i in range(13100):
        packet = b''
        if i % 50 == (i//50) % 10:
            packet = heading(.65, .2, p.angle)
            samples += 1
        p.tick(packet)
        if p.active:
            assert hypot(p.tx-.65, p.ty-.2) < .003
    assert samples == p.commits == p.transforms == 262, p.summary()
    assert p.sync and p.active and u32(p.l, 252) == (262 & 255)
    print('PASS loss, skew, half pair, out-of-order, CRC, parser backlog, interpolation/gap, 262 samples across 8/16/32-bit wraps')


def link(images):
    p = Rig(images, qualified=True).start()
    p.run(30, vel(2))
    p.drop.add(ECHO)
    p.run(80)
    assert not p.sync and not p.target and not p.ready and not p.u[1] & 128
    p.drop.clear()
    p.run(110)
    assert p.sync and not p.target and p.blocked, p.summary()
    p = Rig(images, qualified=True).start()
    p.delay[ECHO] = 4
    p.run(45)
    assert not p.sync and not p.ready and u32(p.l, 248)
    p.delay.clear()
    p.run(100)
    assert p.sync and p.ready, p.summary()
    p.offset[0] += 4
    p.run(24)
    assert not p.sync and not p.ready
    p = Rig(images).start()
    p.run(10, vel(.75))
    p.drop.add(STATUS)
    for i in range(93):
        p.tick()
        age = (p.t - 1) - 161
        assert bool(p.u[1] & 32) == (age <= 100), (p.summary(), age)
    p.run(20)
    assert not p.u[1] & 224 and u32(p.u, 200) == 1 and not p.active
    p.drop.clear()
    p.run(230)
    assert p.sync and not p.active and u32(p.u, 180) > 100
    p.drop.add(INPUT)
    p.run(110)
    assert not p.enabled and not p.speed and not p.w and not p.target
    p.drop.clear()
    p.run(240)
    assert p.enabled and p.sync and not p.active
    p = Rig(images).start()
    # Busy 0x32F slot, no sequence consumed until it actually queues.
    before = p.count[STATUS]
    p.run(4, lower=8)
    assert p.count[STATUS] == before and u32(p.l, 192) == 4
    p.tick()
    assert p.count[STATUS] == before+1 and u32(p.l, 180) == 24
    last = p.latest[STATUS]
    p.tick()
    p.q[0][p.t] += [(STATUS, last), (STATUS, last[:7]+bytes([last[7]^1])),
                    (STATUS, checked(bytes([4])+last[1:]))]
    p.tick()
    assert [u32(p.u, k) for k in (188, 192, 196)] == [1, 1, 1]
    assert u32(p.l, 184) == u32(p.l, 188) + u32(p.l, 192)
    print('PASS clock timeout/RTT/jump, 100/101 ms status, loss of input, status busy/retry, format/CRC/replay counters')


def resets(images):
    for board in (0, 1):
        p = Rig(images).start()
        p.tick(vel(.76))
        stale = [(INPUT, p.latest[INPUT]), (SAMPLE, p.latest[SAMPLE])]
        p.run(39)
        ids = p.l[240:248]
        p.reboot(board)
        p.run(205, GRANT + GIMBAL if board == 0 else b'')
        assert not p.target and not p.active and not p.follow, p.summary()
        assert p.l[240:248] != ids and p.sync, p.summary()
        p.q[1][p.t] += stale
        p.run(25)
        assert not p.active and not p.target
        p.tick(vel(.76))
        assert p.ack == 3
        p.run(320)
        assert not p.active and not p.target and not p.speed
        p.run(40, vel(0))
        p.run(30, vel(.67))
        assert p.active and p.target > .66
    p = Rig(images).start()
    p.run(25, vel(.55))
    p.tick(upper=2)
    p.run(180)
    assert not p.target
    p.run(15, vel(.55))
    assert not p.target and not p.active
    p.run(20, vel(.56))
    assert p.active
    print('PASS either CPU reset, new nonce, old pair replay, cold-boot bridge repeat quarantine, USB disconnect/reconnect')


def authority(images):
    p = Rig(images).start()
    p.run(50, vel(0, 0, 1.1))
    p.run(20, vel(0, 0, 1.1))
    assert abs(p.w-1.1) < .001 and p.active and not p.transforms
    p.swc = DOWN
    p.run(20)
    assert p.source == SPIN and abs(p.w+tau) < .00001
    p.swc = UP
    p.run(30)
    assert not p.w and not p.follow
    p.run(20, vel(.4, .3, -1.3))
    assert abs(p.w+1.3) < .001
    p.forward = 1450
    p.run(30)
    assert not p.sel and not p.active and p.query()[0] == 1 and not p.w
    p.forward = MID
    p.run(200)
    assert p.sync and not p.active and not p.follow
    p.run(15, vel(.4, .3, -1.3))
    assert not p.active and not p.w
    p.run(20, vel(.5))
    assert p.active
    p.stop = True
    p.run(20)
    assert not p.enabled and not p.speed and not p.target and p.query()[1] & 16
    p.stop = False
    p.run(200)
    assert not p.target and not p.follow
    p.run(30, vel(.6))
    assert p.active
    p.run(20, ON)
    assert not p.speed and not p.w and p.query()[0] == 2
    p.run(200, RELEASE)
    assert p.enabled and not p.active and not p.follow and not p.w
    p.swc = MID
    p.run(20)
    p.swc = UP
    p.run(20)
    assert p.follow and p.source == FOLLOW
    p.scan = True
    p.run(20)
    assert not p.follow and not p.w and not p.integral
    p.scan = False
    p.run(20)
    assert not p.follow and not p.w
    p.swc = MID
    p.run(20)
    p.swc = DOWN
    p.run(20)
    assert p.source == SPIN
    p.rc = False
    p.run(125)
    assert p.enabled and not p.follow and not p.w and p.query()[0] == 255
    p.rc = True
    p.run(30)
    assert not p.w
    p.run(25, REVOKE)
    assert not p.sel and not p.u[1] & 192 and not p.target
    p = Rig(images)
    p.rc = False
    p.start()
    assert p.query() == (255, 0x63)
    p.run(20, vel(.4))
    assert p.active
    p.run(110, REVOKE)
    assert not p.enabled and not p.speed
    print('PASS fresh wz only, spin priority/exit, takeover, SwD, CMD04, reselect, patrol, RC absence, CMD09 revoke')


def waiting(images):
    p = Rig(images).start()
    p.swc, p.scan = UP, True
    p.run(170, vel(.7))
    for i in range(60000):
        p.tick(vel(0) if i < 500 and i % 50 == 0 else b'')
        assert not p.follow and not p.w and not p.integral and p.u[5] & 1
        if i > 660:
            assert p.target == p.speed == 0 and not p.active and p.sync
    p.scan = False
    for goal in range(10):
        for i in range(600):
            packet = b''
            if i < 200 and i % 50 == 0:
                packet = heading(.4 if goal % 2 else -.4, .05, p.angle)
            elif i in (200, 250):
                packet = vel(0)
            p.tick(packet)
            assert not p.follow and not p.w and p.u[5] & 1
        assert not p.active and not p.target and not p.speed
    print('PASS negotiated patrol/60 s idle after 500 ms zeros and 10 goals, no auto-follow')


def mixed(images, original):
    old = [compile_role(r, original, 'ec0_'+str(r)) for r in (1, 2)]
    # Use identical pc_velocity_arm ABI on both sides of this cross-version test.
    new = [compile_role(r, ROOT, 'mixed_v5_'+str(r)) for r in (1, 2)]
    for up, low, want in [(old[0], new[1], 4), (new[0], old[1], 5)]:
        u, l = M4(up), M4(low)
        a = u.upper(1000, vel(.5), sbus())
        assert flags(a) >> 12 == want
        assert l.lower(1000, a[:8], a[8:16])[:2] == b'\0\1'
    p = Rig(images)
    p.drop.update([BEACON, CLOCK])
    p.run(240, GRANT + GIMBAL)
    p.tick(vel(.7))
    assert p.ack == 3 and not p.u[1] & 192 and not p.active
    assert not p.count[SAMPLE] and not p.count[OMEGA]
    print('PASS both directions with actual ec0c21e v4 ARM images, missing capability never falls back')



def boundaries(images):
    for x, y in [(3, 0), (0, -3), (1.8, 2.4), (3/2**.5, -3/2**.5)]:
        p = Rig(images, qualified=True).start()
        p.tick(vel(x, y))
        assert p.ack == 0
        p.run(3)
        assert 2.995 <= p.target <= 3.000001 and p.fast and p.transforms == 1
    p = Rig(images, qualified=True).start()
    p.run(50, heading(2, 0, p.angle))
    p.rate = 2.62  # integer rpm changes 24 -> 25, less than 0.13 rad/s
    p.run(22)
    assert p.fault == RATE and p.blocked and not p.active
    p = Rig(images).start()
    p.run(1)
    p.tick(vel(.7))
    assert p.ack == 0
    p.tick(vel(-.7))
    assert p.ack == 3
    p.run(12)
    assert p.active and p.transforms == 1
    p.tick(vel(.6))
    p.tick(vel(0))
    p.tick(vel(.4))
    assert p.ack == 3
    p.run(12)
    assert p.target == 0 and p.transforms == 1
    p = Rig(images).start()
    p.run(50, vel(.4, .1, .7))
    # Lose both the marker and the companion of a pure wz change. The
    # transport generation in subsequent holds must invalidate old wz.
    p.drop.update([INPUT, SAMPLE])
    p.tick(vel(.4, .1, 0))
    p.drop.clear()
    p.run(12)
    assert not p.w and not p.target and p.transforms == 1
    p = Rig(images).start()
    p.run(3)
    p.tick(vel(.6))
    p.run(20)
    assert p.active and p.transforms == 1
    # Saturation and measured RPM are recorded independently of the target.
    p.rpm = (112, -112, -112, 112)
    p.tick(saturated=0x14)
    assert p.l[233] == 0x14 and p.l[232] == 15 and struct.unpack_from('<4h', p.l, 224) == p.rpm
    p = Rig(images, offset=(0x9fffff00, 0xffffff00), angle=pi-.16*2.48)
    p.short_echo = True
    p.start()
    p.tick(heading(.79, 0, p.angle))
    p.run(12)
    assert p.transforms == 1 and p.tx > .785 and abs(p.ty) < .003
    assert abs(wrap(p.theta*pi/180-(pi-.00124))) < .0004
    print('PASS 3 m/s disk, 0.14 rad/s drift, burst/zero priority, lost wz-only pair, RPM/saturation, half-ms clock across pi')


def main():
    if not __debug__:
        raise RuntimeError('Assertions are required')
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline', type=Path, default=ROOT/'MDK-ARM/build/sample_v5/original')
    args = ap.parse_args()
    images = build()
    for test in (status_gates, boundaries, duplicates, passthrough, hazards, transport, link, resets, authority, straight, waiting):
        test(images)
    if args.baseline.is_dir():
        mixed(images, args.baseline.resolve())
    else:
        raise FileNotFoundError('Extract ec0c21e and pass --baseline PATH for mixed-board tests')
    print(f'PASS {Rig.cycles} paired control cycles; synthetic measurements only, no hardware')


if __name__ == '__main__':
    main()
