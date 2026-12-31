"""Offline bench HEX + AXF. Supply only raw SPI/EXTI, CAN feedback and USB."""
from math import cos, sin, tau, hypot
import struct
from run_nav_axf import Board, DATA, cmd, vel
from unicorn import UC_HOOK_MEM_READ

SPI = 0x40013000
EXTI_PR = 0x40013c14


class Pair:
    def __init__(self, speed, direction=1):
        self.speed = speed
        self.dir = direction
        self.up = Board('UPPER')
        lo = self.lo = Board('LOWER')
        # HAL_SPI_STATE_READY, ARMCC short enum. Feed actual SPI1 DR reads.
        lo.cpu.mem_map(SPI, 4096)
        lo.cpu.mem_map(0x40020000, 4096)
        lo.write(lo.sym['hspi1'], SPI)
        lo.write(lo.sym['hspi1']+4, 0x104)
        lo.write(lo.sym['hspi1']+80, 0x100)
        lo.write(SPI+8, 3)

        def dr(cpu, access, address, size, value, _):
            lo.write(SPI+12, next(self.rx, 0))

        lo.cpu.hook_add(UC_HOOK_MEM_READ, dr, begin=SPI+12, end=SPI+12)
        self.tick = -1

    def step(self, request=None, edge=True, raw=(0, 0, 0), chip=15):
        self.tick += 1
        i, up, lo = self.tick, self.up, self.lo
        up.prepare(1000+i, lo)
        lo.prepare(0xfffffff0+i, up)
        if 'nav_body_poll' in lo.sym:
            lo.write(EXTI_PR, 32 if edge else 0)
            self.rx = iter(struct.pack('<BBBhhh', 0, chip, 0, *raw))
            ret = lo.call('nav_body_poll')
            assert bool(ret) == (chip == 15 or not edge), (i, ret, lo.read(lo.sym['nav_body_diag']+4))
        angle = 2.1 + self.dir * .00248 * i
        for index in range(5):
            ecd = (148+round(angle*8192/tau)) % 8192 if index == 4 else 0
            lo.cpu.mem_write(DATA, struct.pack('>HhhBB', ecd, 24*self.dir if index == 4 else 0, 0, 30, 0))
            lo.call('board_capture_feedback', index, DATA)
        up.call('board_set_yaw_command', 0)
        if i == 0:
            replies = up.usb(cmd(9, b'\1') + cmd(8, b'\1'))
            assert replies[8] == replies[9] == bytes(1)
        if request == 'stream':
            v = min(self.speed, max(0, (i - 323) * .0008))
            request = vel(v*cos(angle), -v*sin(angle))
        self.ack = up.usb(request) if request else {}
        up.call('board_link_poll')
        lo.call('board_link_poll')
        lo.call('board_prepare_chassis_input')
        x, y, w, sel, valid = struct.unpack('<fffBB', lo.cpu.mem_read(lo.sym['nav_cycle'], 14))
        self.valid = valid
        self.x, self.y = x, y
        self.ready = bool(up.call('board_nav_bits') & 128)
        assert not w
        return self


def stationary(scenario):
    p = Pair(3, 0)
    for i in range(374):
        request = vel(0) if i in (173, 223, 273, 323) else None
        if i == 373:
            request = vel(3)
        p.step(request, edge=scenario != 'missing')
    if scenario == 'missing':
        assert p.ack[5] == b'\x03' and not p.ready
        print('PASS missing gyro at startup')
        return
    assert p.ready and p.ack[5] == bytes(1)
    for i in range(374, 398):
        p.step()
    assert p.valid and p.x and abs(hypot(p.x, p.y)-3) < .002
    if scenario == 'bad chip':
        p.step(chip=255)
        assert not p.valid
    elif scenario == 'miss':
        for i in range(398, 460):
            p.step()
        assert not p.ready and not p.valid
    elif scenario == 'jitter':
        for i in range(398, 427):
            p.step()
        p.step(vel(2))
        assert p.ack[5] == b'\x03' and not p.ready
    elif scenario == 'stop':
        p.step(cmd(4, b'\x01'))
        assert not p.ready
    elif scenario == 'bound':
        assert p.up.usb(vel(3.01))[5] != bytes(1)
        print('PASS >3 m/s rejected')
        return
    elif scenario == 'stale':
        for i in range(398, 597):
            p.step(vel(3) if (i-373)%50 == 0 else None)
        assert not p.valid
    for _ in range(120):
        p.step()
    assert not p.valid and not p.x and not p.y
    print('PASS stationary', scenario, 'no auto resume')


def run(speed, direction, fault):
    p = Pair(speed, direction)
    end = int(speed*1250)+323+75
    for i in range(end):
        send = i >= 173 and (i-173)%50 == 0
        p.step('stream' if send else None)
        if send:
            assert p.ack[5] == bytes(1), (i, p.ack[5], p.ready, p.x)
        assert p.ready == (i >= 323), (i, p.ready)
        if i >= 381:
            expect = min(speed, .04 * ((i-331)//50))
            assert p.valid and hypot(p.x-expect, p.y) < .006, (i, p.valid, p.x, p.y, expect)
    print('PASS target', speed, 'scan', direction*2.48, 'last locked', p.x, p.y)
    assert p.up.usb(cmd(6, b''))[6][15] == 0xef
    for j in range(32):
        p.step(**fault)
        if j >= 3:
            assert not p.valid and not p.x and not p.y, (j, fault)
    assert not p.ready
    print('PASS loss of readiness', fault)


def mixed():
    """No bench capabilities can be negotiated with the default pair."""
    import run_nav_axf as images
    release = images.ROOT.parent/'release'
    if not (release/'MDK-ARM/build/UPPER/UPPER.axf').exists():
        raise FileNotFoundError('Build the default pair in sibling release/ for --mixed')
    for role in ('UPPER', 'LOWER'):
        p = Pair(3, 0)
        root = images.ROOT
        try:
            images.ROOT = release
            other = Board(role)
        finally:
            images.ROOT = root
        if role == 'UPPER':
            p.up = other
        else:
            p.lo = other
        for i in range(440):
            p.step(vel(2) if i == 373 else None)
            if i == 373:
                assert p.ack[5] != bytes(1)
            assert p.up.call('board_nav_bits') & 0xc0 == 0
            assert not p.lo.cpu.mem_read(p.lo.sym['nav_cycle']+13, 1)[0]
        print('PASS default', role, 'cannot enter bench session')


def main():
    import sys
    assert __debug__
    if '--mixed' in sys.argv:
        mixed()
    for case in ('missing', 'bad chip', 'miss', 'jitter', 'stop', 'bound', 'stale'):
        stationary(case)
    run(2, -1, {'edge': False})
    run(3, 1, {'raw': (0, 0, 47)})


if __name__ == '__main__':
    main()
