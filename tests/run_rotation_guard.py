"""Offline dual Cortex-M4 rotation arbitration, no I/O to the robot.
Optional --baseline points to an extracted 38aed35 tree to reproduce the bug.
"""
import argparse
import math
from pathlib import Path
import struct

from run_pc_velocity import M4, ROOT, checked, cmd, compile_role, flags, vel

UP, MID, DOWN = 240, 1024, 1811
OFF, FREE, FOLLOW, SPIN, PC, NAV, PATROL, RESELECT, PC_WAIT, BAD_YAW = range(10)
ON, RELEASE = cmd(4, b'\1'), cmd(4, b'\0')
GRANT, GIMBAL = cmd(9, b'\1'), cmd(8, b'\1')


def radio(swc, scan=False, stop=False, lost=False, forward=MID):
    channels = [MID, forward, MID, MID, MID, MID, DOWN if scan else UP,
                UP, swc, DOWN if stop else UP]
    packed = sum(v << (11*i) for i, v in enumerate(channels))
    return b'\x0f' + packed.to_bytes(22, 'little') + bytes([8 if lost else 0, 0])


def images(root, prefix):
    return tuple(compile_role(r, root, prefix + str(r), 'rotation_guard_arm.c') for r in (1, 2))


class Pair:
    ticks = 0
    peak_step = 0

    def __init__(self, files, old=False):
        self.files, self.old = files, old
        self.up, self.low = map(M4, files)
        self.t = self.bits = 0
        self.swc, self.forward = UP, MID
        self.ecd = 148 + 512
        self.scan = self.stop = self.lost = self.no_rc = False
        self.no_input = self.no_wz = self.no_yaw = self.no_ecd = False
        self.applied = 0.
        self.calibrate = False

    def tick(self, usb=b'', *, rx=False, reset=False, busy=False, upper_bus=0, lower_bus=0):
        t = self.t
        send_rc = (t % 10 == 0 or rx) and not self.no_rc
        data = bytearray(128)
        struct.pack_into('<IBBB', data, 0, t, send_rc + 2*reset + 8*busy, len(usb), self.calibrate)
        data[7] = upper_bus
        if send_rc:
            data[8:33] = radio(self.swc, self.scan, self.stop, self.lost, self.forward)
        data[40:40+len(usb)] = usb
        a = self.up.step(data)
        self.fresh, self.locked, self.mode, self.hold, self.ready = a[24:29]
        self.tx_wz = any(a[8:16])
        p = bytearray(128)
        struct.pack_into('<I', p, 0, t)
        p[7] = lower_bus
        for i, drop in enumerate((self.no_input, self.no_wz, self.no_yaw)):
            frame = a[8*i:8*i+8]
            if any(frame):
                assert checked(frame) == frame, (t, i, frame.hex())
                if not i:
                    self.bits = flags(frame)
                    assert (self.bits & 12) != 12 and (self.bits & 24) != 24
                if not drop:
                    p[4] |= 1 << i
                    p[8*i+8:8*i+16] = frame
        if not self.no_ecd:
            struct.pack_into('>H', p, 32, self.ecd)
            p[4] |= 8
        b = self.low.step(p)
        enabled, self.follow, self.source, self.reselect, self.pc, self.gimbal, history = b[:7]
        prev = self.applied
        self.w, self.applied, self.integral, self.x, self.y, self.theta = struct.unpack_from('<6f', b, 8)
        wheels = struct.unpack_from('<4f', b, 32)
        self.t += 1
        if self.old:
            return
        Pair.ticks += 1
        assert bool(self.follow) == (self.source == FOLLOW), (t, self.source, self.follow)
        assert self.follow or not history, (t, self.source, self.integral)
        assert not self.follow or not self.pc
        assert self.source in (FOLLOW, SPIN, PC) or self.w == 0, (t, self.w)
        if self.source == SPIN:
            assert self.bits & 4 and abs(self.w + math.tau) < 1e-6
        if self.source == PC:
            assert self.pc and abs(self.w) <= 10.001
        if not enabled or self.source == BAD_YAW:
            assert self.applied == self.w == 0 and not self.follow
        else:
            step = abs(self.applied-prev)
            Pair.peak_step = max(Pair.peak_step, step)
            assert step <= .008001, (t, prev, self.applied, self.source)
            expected = prev + max(-.008, min(.008, self.w-prev))
            assert abs(self.applied-expected) < 1e-6, (t, expected, self.applied)
        # Cancel translation in the actual wheel mix. No hidden rotational term.
        from_wheels = -sum(wheels) * .075 / (4 * 19.20320856 * .22873)
        assert abs(from_wheels-self.applied) < .00001, (t, wheels, self.applied)

    def run(self, ms, usb=b'', **kwargs):
        for i in range(ms):
            self.tick(usb if not i else b'', **kwargs)

    def select(self):
        self.swc = MID
        self.run(10)
        assert self.ready, (self.t, self.mode, self.hold)
        self.swc = UP
        self.run(10)
        assert self.follow and self.w > 0 and self.integral > 0, (self.t, self.source)


def old_repro(files):
    p = Pair(files, True)
    p.run(211, vel(0))
    assert p.follow and p.w > 0 and p.bits & 8
    print(f'38aed35: zero CMD05 then silence, t=210 ms -> follow={p.follow} wz={p.w:.6f}')
    p.scan = True
    p.run(10)
    assert not p.follow
    p.scan = False
    p.run(10)
    assert p.follow
    print('38aed35: SwA off with SwC held up -> follow=1')


def navigation(files):
    p = Pair(files)
    p.scan = True
    for t in range(3000):
        p.ecd = (148 + round(-2.5 * t * 8.192 / math.tau)) % 8192
        p.tick()
        assert not p.follow and p.w == p.applied == 0 and p.mode == PATROL
    p.scan = False
    p.run(300)
    assert p.hold == 2 and not p.follow and not p.w
    print('PASS 1: 3000 scan cycles, held UP after SwA off, no follow')
    for rate in (-2.5, 2.5):
        for t in range(4000):
            a = rate * t / 1000
            p.ecd = (148 + round(a * 8192 / math.tau)) % 8192
            # World-straight command rotated into the moving gimbal frame.
            packet = vel(.5*math.cos(a), -.5*math.sin(a)) if t % 20 == 0 else b''
            p.tick((GIMBAL if t == 0 else b'') + packet)
            assert p.pc and p.gimbal and p.source == PC and p.w == p.applied == 0
            assert not p.follow and not p.bits & 12
            if t > 800:
                assert p.x > .30, (t, p.x, p.y)
    print('PASS 2: CMD08=1, +/-2.5 rad/s, 8000 cycles, zero extra yaw')
    p = Pair(files)
    # Exercise the original radio-authorized path here. The bidirectional
    # v5 grant + negotiated path is covered by run_nav_sample.py.
    p.run(100, GIMBAL + vel(1))
    for t in range(60000):
        p.ecd = (148 + 1000 + t*3) % 8192
        p.tick(vel(0) if t < 500 and t % 20 == 0 else b'')
        assert not p.follow and p.w == p.applied == 0 and p.hold & 1
        assert p.fresh == (t <= 680)
        assert p.pc == (t < 690)
        if t >= 690:
            assert p.mode == NAV and p.source == FREE and not p.bits & 28
            assert p.x == p.y == 0
    print('PASS 3: 60000 ms wait, 500 ms zeros then silence; 200/201 ms cutoff, no follow')
    for goal in range(10):
        for i in range(900):
            packet = b''
            if i < 300 and i % 20 == 0:
                packet = vel(.5 if goal % 2 else -.5, .1)
            elif i in (300, 320, 340):
                packet = vel(0)
            p.tick(packet)
            assert not p.follow and not p.w and not p.bits & 12 and p.hold & 1
        assert not p.pc and p.mode == NAV and p.x == p.y == 0
    print('PASS 4: 10 goal changes, zero and silent intervals, 0 follow transitions')


def transitions(files):
    p = Pair(files)
    p.run(50)
    assert p.mode == RESELECT and not p.follow
    p.select()
    p.run(100)
    assert p.applied > .5
    p.run(10, vel(0))
    assert p.source == PC and p.w == 0 and p.applied > 0 and not p.integral
    p.run(250)
    assert not p.follow and p.w == p.applied == 0
    p.run(20, vel(.4, .3, 1.75))
    assert abs(p.w-1.75) < .001
    p.run(400)
    assert not p.fresh and not p.pc and not p.follow and p.w == p.applied == 0
    assert p.x == p.y == 0
    p.run(20, vel(.2, 0, -2))
    p.tick(reset=True)
    p.run(299)
    assert not p.pc and not p.follow and p.w == 0
    print('PASS 5: PID cleared on takeover; timeout, USB reset, no stale velocity')
    p = Pair(files)
    p.run(10, GRANT)
    p.select()
    assert p.mode == FOLLOW and not p.hold  # CMD09 grant alone
    p.run(10, cmd(9, bytes([0])))  # retain legacy takeover/handback coverage
    p.run(10, vel(.5))
    p.forward = 1300
    p.swc = MID
    p.run(20)
    assert not p.pc and not p.ready and p.hold & 1
    p.swc = UP
    p.run(10)
    assert p.x > 0 and not p.follow
    p.forward = MID
    p.run(10)
    assert p.pc  # still inside the original 200 ms
    p.run(300)
    assert not p.pc and not p.follow
    p.select()
    p.scan = True
    p.run(10)
    assert not p.follow and p.hold == 2
    p.swc = MID
    p.run(10)
    assert not p.ready
    p.scan = False
    p.swc = UP
    p.run(60)
    assert not p.follow
    p.select()
    p.swc = MID
    p.run(200)
    assert not p.w and not p.applied and p.mode == FREE
    print('PASS 6: manual reselect, sticks, no cached edges, CMD09 independent')
    p = Pair(files)
    p.scan = True
    p.run(10, vel(.1, 0, 1.25))
    p.swc = DOWN
    for t in range(900):
        p.tick(vel(.1, 0, 1.25) if t % 40 == 0 else b'')
        assert p.pc and p.source == SPIN and not p.tx_wz
    assert abs(p.applied + math.tau) < 1e-6
    p.swc = UP
    p.no_wz = True
    p.run(10)
    assert p.source == PC_WAIT and p.w == 0
    p.no_wz = False
    p.run(30, vel(.1, 0, -.5))
    assert p.source == PC and abs(p.w+.5) < .001
    p.run(900)
    assert not p.follow and p.mode == PATROL and p.w == p.applied == 0
    p.scan = False
    p.run(20)
    assert not p.follow
    p.select()
    print('PASS 7: explicit spin beats PC during scan, no old wz on exit, new PC then hold')


def faults(files):
    for choice in (UP, DOWN):
        p = Pair(files)
        p.swc = choice
        p.run(30)
        assert not p.bits & 12 and not p.w
        p.swc = MID
        p.run(20)
        p.swc = choice
        p.run(30)
        assert p.w
        p.stop = True
        p.run(20)
        assert p.source == OFF and p.applied == 0 and not p.bits & 0x80c
        p.stop = False
        p.run(40)
        assert not p.w and not p.bits & 12
        p.swc = MID
        p.run(20)
        p.swc = choice
        p.run(10)
        assert p.w
        p.no_input = True
        p.run(110)
        assert p.source == OFF and not p.applied
        p.no_input = False
        p.run(50)
        assert p.reselect and not p.w
        p.low = M4(files[1])
        p.applied = 0
        p.run(50)
        assert p.reselect and not p.w
        p.swc = MID
        p.run(10)
        p.swc = choice
        p.run(20)
        assert p.w
        p.no_rc = True
        p.run(120)
        assert p.source == OFF
        p.no_rc = False
        p.run(20)
        assert not p.w
        p.swc = MID
        p.run(20)
        p.swc = choice
        p.run(10)
        p.lost = True
        p.run(10)
        p.lost = False
        p.run(20)
        assert not p.w and not p.bits & 12
        p.swc = MID
        p.run(10)
        p.swc = choice
        p.run(10)
        assert p.w
        p.run(30, ON + RELEASE)
        assert not p.w and not p.bits & 12
    p = Pair(files)
    p.run(20, vel(1, 0, 2))
    p.run(10, ON)
    p.lost = True
    p.run(20)
    p.lost = False
    p.run(30)
    assert p.locked and p.source == OFF
    p.stop = True
    p.run(10)
    p.stop = False
    p.run(20)
    assert not p.locked and not p.pc and not p.follow and p.hold & 1
    p.run(10, vel(0))
    p.run(10, ON)
    p.run(20, RELEASE)
    assert p.hold & 1 and not p.follow and not p.w
    p.run(100, vel(.5, 0, 1))
    p.up = M4(files[0])
    p.run(300)
    assert not p.w and not p.follow and not p.pc
    p.low = M4(files[1])
    p.run(40)
    assert not p.w and not p.follow
    p.select()
    p.ecd = 8192
    p.run(1)
    assert p.source == BAD_YAW and not p.applied
    p.ecd = 660
    p.run(10)
    p.no_ecd = True
    p.run(100)
    assert p.follow
    p.tick()
    assert p.source == BAD_YAW
    p.no_ecd = False
    p.no_yaw = True
    p.run(110)
    assert p.source == BAD_YAW and not p.w
    p.no_yaw = False
    p.calibrate = True
    p.run(20)
    p.calibrate = False
    p.run(20)
    assert not p.follow and not p.w
    p.select()
    p.run(10, GRANT)
    p.swc = DOWN
    p.run(20)
    p.lost = True
    p.run(20, vel(0))
    p.lost = False
    p.run(300)
    assert not p.bits & 12 and not p.w
    for side in ('upper_bus', 'lower_bus'):
        p = Pair(files)
        p.select()
        p.tick()
        for stage in (1, 2, 0):
            p.tick(**{side: stage})
        p.run(26)
        assert not p.follow and not p.w
        p.select()
    p = Pair(files)
    p.run(200, vel(0))
    p.up, p.low = map(M4, files)
    p.run(200)
    assert not p.follow and not p.w and not p.bits & 12
    print('PASS 8: SwD, CMD04, false release, failsafe, radio loss, CAN gaps, Bus-Off, resets, yaw, calibration')


def edges(files):
    p = Pair(files)
    p.run(10, vel(0))
    p.run(180)
    p.swc = MID
    p.run(9)
    p.swc = UP
    p.tick(rx=True)  # UP at age 199 precedes timeout and next 0x320
    p.run(40)
    assert not p.follow
    for invalid in (0, 2047):
        p.swc = invalid
        p.run(10)
        p.swc = UP
        p.run(10)
        assert not p.follow
    p.select()
    p.tick()
    p.scan = True
    p.tick(rx=True)
    p.scan = False
    p.tick(rx=True)
    p.run(17)
    assert not p.follow and not p.w
    p = Pair(files)
    p.tick(vel(1, 0, 2))
    p.tick(vel(1))
    assert p.tx_wz and p.w == 0
    p = Pair(files)
    p.run(2, vel(1, 0, 2))
    p.tick(vel(1), busy=True)
    assert not p.tx_wz
    p.run(2)
    assert p.tx_wz and p.w == 0
    p = Pair(files)
    p.run(1, vel(.2, 0, 2))
    p.no_wz = True
    for i in range(200):
        p.tick(vel(.2) if i % 20 == 0 else b'')
        assert p.source == PC and p.w == 2
    p.run(1)
    assert p.pc and p.source == PC_WAIT and not p.w
    p.no_wz = False
    p.run(30, vel(.2))
    assert p.source == PC and not p.w
    p = Pair(files)
    p.swc = MID
    p.run(10)
    p.swc = DOWN
    p.run(100)
    assert p.source == SPIN
    p.swc = UP
    p.run(120)
    assert not p.follow and not p.w
    p.select()
    print('PASS 9: expiry edge, invalid SwC, sub-period scan, zero retry, lost 0x322, spin exit')


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    parser = argparse.ArgumentParser()
    parser.add_argument('--baseline', type=Path, help='unmodified 38aed35 root')
    args = parser.parse_args()
    if args.baseline:
        old_repro(images(args.baseline.resolve(), 'old_rotation_'))
    files = images(ROOT, 'rotation_')
    navigation(files)
    transitions(files)
    faults(files)
    edges(files)
    print(f'PASS dual M4: {Pair.ticks} ms, peak normal ramp step {Pair.peak_step:.8f} rad/s')


if __name__ == '__main__':
    main()
