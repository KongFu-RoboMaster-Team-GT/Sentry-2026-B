"""Offline, deterministic USB -> UPPER ARM -> CAN bytes -> LOWER ARM tests.
Run from this repo with python -B tests/run_pc_velocity.py [--baseline V3_ROOT].
"""
import argparse
import math
from pathlib import Path
import random
import struct
import subprocess
import sys

from pc_rotation import codec, f32, QERR

ROOT = Path(__file__).resolve().parents[1]
# User/control_config.h：CHASSIS_SPEED_UNLIMITED=1 时的 CHASSIS_RC_MAX_SPEED_MPS。
CHASSIS_RC_MAX_SPEED = 5.0
BUILD = ROOT / 'MDK-ARM/build/pc_velocity_tests'
ARM = Path(r'C:\Keil_v5\ARM\ARMCC\bin')
sys.path.insert(0, str(ROOT / 'MDK-ARM/build/test_deps'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import (UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
                               UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_CPU_ARM_CORTEX_M4)


def compile_role(role, root, name, fixture='pc_velocity_arm.c'):
    BUILD.mkdir(parents=True, exist_ok=True)
    obj = BUILD / (name + '.o')
    exe = obj.with_suffix('.axf')
    for args in [
        ['armcc.exe', '--cpu=Cortex-M4', '--fpu=FPv4-SP', '--c99', '-O0', f'-DBOARD_ROLE={role}',
         '-Itests', '-Itests/stubs', '-IUser', '-IUser/Middleware', '-IUser/Algorithm', '-IUser/Heat',
         '-IUser/PC', '-c', str(ROOT / 'tests' / fixture), '-o', str(obj)],
        ['armlink.exe', '--entry=bridge_step', '--ro_base=0x1000', '--rw_base=0x20000000',
         '--no_scanlib', str(obj), '-o', str(exe)]
    ]:
        cp = subprocess.run([str(ARM / args[0]), *args[1:]], cwd=root, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
        (BUILD / (name + '-' + args[0] + '.log')).write_bytes(cp.stdout)
        if cp.returncode:
            raise RuntimeError(cp.stdout.decode('utf-8', 'replace'))
    return exe


class M4:
    def __init__(self, elf):
        u = self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.reg_write(UC_ARM_REG_C1_C0_2, 0xf << 20)
        u.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        u.mem_map(0, 0x20000)
        u.mem_map(0x20000000, 0x20000)
        with elf.open('rb') as stream:
            image = ELFFile(stream)
            for sec in image.iter_sections():
                if sec['sh_flags'] & 2 and sec['sh_type'] != 'SHT_NOBITS':
                    u.mem_write(sec['sh_addr'], sec.data())
            self.sym = {s.name: s['st_value'] for s in image.get_section_by_name('.symtab').iter_symbols()}

    def step(self, inp):
        u = self.uc
        u.mem_write(self.sym['bridge_in'], bytes(inp))
        u.reg_write(UC_ARM_REG_SP, 0x2001fff0)
        u.reg_write(UC_ARM_REG_LR, 0x1ff01)
        u.emu_start(self.sym['bridge_step'] | 1, 0x1ff00, count=200000)
        assert u.reg_read(UC_ARM_REG_PC) == 0x1ff00, 'ARM failed to return'
        return bytes(u.mem_read(self.sym['bridge_out'], 64))

    def upper(self, tick, usb=b'', radio=None, queued=False, drain=False, reset=False, poll=True):
        op = int(radio is not None) + ((4 if queued else 2) if usb else 0)
        op += drain * 8 + reset * 16 + poll * 32
        p = bytearray(128)
        struct.pack_into('<IBB', p, 0, tick & 0xffffffff, op, len(usb))
        if radio is not None:
            p[8:33] = radio
        p[40:40+len(usb)] = usb
        return self.step(p)

    def lower(self, tick, can=b'', omega=b'', angle=0, stall=False):
        p = bytearray(128)
        struct.pack_into('<IB', p, 0, tick & 0xffffffff, bool(can) + 2*bool(omega) + 4*stall)
        p[8:8+len(can)] = can
        p[16:16+len(omega)] = omega
        struct.pack_into('<f', p, 24, angle)
        return self.step(p)


def sbus(ch0=1024, ch1=1024, stop=False, failsafe=False):
    values = (ch0, ch1, 1024, 1024, 1024, 1024, 240, 240, 1024, 1811 if stop else 240)
    packed = sum(v << (11*i) for i, v in enumerate(values))
    return b'\x0f' + packed.to_bytes(22, 'little') + bytes([8 if failsafe else 0, 0])


def cmd(code, payload):
    fields = bytes([code, len(payload)]) + payload
    return b'\xaa\x55' + fields + bytes([sum(fields) & 255])


def vel(x, y=0, w=0):
    return cmd(5, struct.pack('<fff', x, y, w))


def checked(data):
    v = 0xa5
    for b in data[:7]:
        v ^= b
    return data[:7] + bytes([v])


def flags(a):
    return int.from_bytes(a[4:6], 'big')


def xy(a, off=8):
    return struct.unpack_from('<ff', a, off)


def vectors(u, l):
    rng = random.Random(20261230)
    samples = [(0, 0), (0.001, -0.001), (0.002, -0.002), (3, 0.001)]
    for vx, vy in [(1, 0), (2, 0), (3, 0), (1.8, 2.4), (3/math.sqrt(2),)*2]:
        for sx in (-1, 1):
            for sy in (-1, 1):
                samples.extend([(vx*sx, vy*sy), (vy*sy, vx*sx)])
    for i in range(8192):
        r = 3 if i % 2 else rng.uniform(0, 3)
        a = rng.uniform(-math.pi, math.pi)
        samples.append((r*math.cos(a), r*math.sin(a)))
    worst = max_angle = max_speed = 0
    for i, (vx, vy) in enumerate(samples):
        t = 20*(i+1)
        x, y = f32(vx), f32(vy)
        w = (-2.53, 1.0, 2.53, -1.0)[i % 4]
        a = u.upper(t, vel(x, y, w), sbus())
        assert a[16] == 0 and flags(a) == 0x5810 and a[:8] == checked(a[:8]), (i, x, y, a.hex())
        assert a[8:16] == checked(a[8:16]) and a[12] == 5
        b = l.lower(t, a[:8], a[8:16])
        assert b[:4] == bytes([1, 0, 1, 0])
        dx, dy = xy(b)
        assert abs(struct.unpack_from('<f', b, 16)[0] - w) < .00101
        assert (dx, dy) == codec(x, y), (x, y, dx, dy, codec(x, y))
        assert math.hypot(dx, dy) <= 3 and math.hypot(dx-x, dy-y) <= QERR
        max_speed = max(max_speed, math.hypot(dx, dy))
        worst = max(worst, math.hypot(dx-x, dy-y))
        if math.hypot(x, y) >= 1:
            max_angle = max(max_angle, abs(math.degrees(math.atan2(x*dy-y*dx, x*dx+y*dy))))
    print(f'PC: {len(samples)} vectors, peak={max_speed:.8f}, max error={worst:.8f} m/s, '
          f'max angle at >=1 m/s={max_angle:.5f} deg (seed=20261230)')


def manual(u, l, old=None):
    def ref(ch):
        d = ch - 1024
        if abs(d) <= 20:
            return 0.0
        return math.copysign(f32(f32((min(783, abs(d)) - 20)/763)*f32(CHASSIS_RC_MAX_SPEED)), d)
    pairs = [(n, 2047-n) for n in range(2048)]
    pairs += [(a, b) for a in (0, 241, 1003, 1004, 1024, 1044, 1045, 1807, 2047)
              for b in (0, 241, 1003, 1004, 1024, 1044, 1045, 1807, 2047)]
    for i, (ch0, ch1) in enumerate(pairs):
        t = (i+1)*10
        rc = sbus(ch0, ch1)
        a = u.upper(t, radio=rc)
        b = l.lower(t, a[:8], angle=(0, 90, -90, 180)[i % 4])
        assert flags(a) == 0x5800 and struct.unpack('>HH', a[:4]) == (ch0, ch1)
        assert not b[2] and xy(b) == (ref(ch1), -ref(ch0)), (ch0, ch1, xy(b))
        if old:
            v3 = old[0].upper(t, radio=rc)
            before = old[1].lower(t, v3[:8], angle=(0, 90, -90, 180)[i % 4])
            assert flags(v3) == 0x3800 and v3[:4] == a[:4]
            assert before[:44] == b[:44], (ch0, ch1, before.hex(), b.hex())
    print(f'Manual: {len(pairs)} real SBUS combinations, all 2048 codes/axis; '
          + ('v3/v5 bit-identical targets, ramp and wheel mix' if old else 'v3 formula matched'))


def safety(u, l):
    radio = sbus()
    on, off = cmd(4, b'\1'), cmd(4, b'\0')
    a = u.upper(100, vel(1.8, 2.4, 2.53), radio)
    can, omega = a[:8], a[8:16]
    assert flags(a) == 0x5810 and a[16:19] == bytes([0, 1, 1])
    assert abs(struct.unpack_from('<f', l.lower(100, can, omega), 16)[0] - 2.53) < .0011
    assert l.lower(130)[0] and l.lower(200)[0]  # lost frames, age <=100
    assert not l.lower(201)[0]
    for bad, result in [(vel(3, 3), 1), (vel(-2.5, 2), 1), (vel(3.00001), 1),
                        (vel(3, .002), 1), (vel(1, 1, -10.001), 1),
                        (vel(float('nan')), 255), (vel(0, -math.inf), 255),
                        (vel(0, 0, math.inf), 255), (vel(2)[:-1] + b'\0', 255)]:
        z = u.upper(190, bad, radio, poll=False)
        assert z[16] == result and a[20:28] == z[20:28], (bad.hex(), z.hex())
    assert u.upper(300, radio=radio)[17]
    assert not u.upper(301, radio=radio, poll=False)[17]
    b = u.upper(310, radio=radio)
    assert flags(b) == 0x5800 and not any(b[8:16])
    assert not u.upper(320, vel(1), radio, queued=True)[17]
    assert u.upper(515, radio=radio, drain=True)[17]
    assert not u.upper(521, radio=radio)[17]  # age from ISR, not parser
    assert not u.upper(530, vel(1), radio, queued=True)[17]
    assert u.upper(731, radio=radio, drain=True)[16] == 255
    # Emergency stop, release, buffered request and reconnect.
    assert u.upper(750, vel(2, 0, -1), radio)[17]
    z = u.upper(760, on, radio)
    assert z[17:20] == bytes([0, 0, 1]) and not flags(z) & 0x810
    assert u.upper(770, vel(2), radio)[16] == 3
    assert flags(u.upper(780, off, radio)) == 0x5800
    assert u.upper(800, vel(2), radio)[17]
    u.upper(805, vel(1), queued=True, poll=False)
    assert u.upper(810, vel(2), sbus(stop=True))[16] == 3
    assert flags(u.upper(820, radio=radio)) == 0x5800
    z = u.upper(830, radio=radio, drain=True)
    assert z[16:18] == bytes([3, 0])
    assert u.upper(840, vel(2), radio)[17]
    assert not u.upper(850, radio=radio, reset=True, drain=True)[17]
    assert u.upper(860, vel(2), radio)[17]
    assert not u.upper(870, radio=sbus(failsafe=True))[17]
    u.upper(880, radio=radio)
    z = u.upper(900, vel(1), sbus(ch1=1045))
    assert flags(z) == 0x5800 and z[2:4] == (1045).to_bytes(2, 'big')
    assert flags(u.upper(910, radio=sbus(ch1=1044))) == 0x5810
    assert flags(u.upper(920, cmd(8, b'\1'), radio)) == 0x5800
    assert flags(u.upper(930, vel(2), radio)) == 0x5830
    assert flags(u.upper(940, cmd(8, b'\0'), radio)) == 0x5800
    assert not u.upper(1080, vel(1))[17]  # missing RC and no authorization
    u.upper(1100, cmd(9, b'\1'))
    # Neither a peer nor a locked clock: negotiate, without a legacy fallback.
    z = u.upper(1110, vel(3))
    assert flags(z) == 0x5840 and z[16] == 3 and not z[17] and not any(z[8:16])
    assert not u.upper(1120, cmd(9, b'\0'))[17]
    assert flags(u.upper(1130, radio=radio)) == 0x5800
    assert u.upper(1140, vel(1), radio)[17]
    for _ in range(8):
        u.upper(1141, bytes(64), queued=True, poll=False)
    assert not u.upper(1150, radio=radio, drain=True)[17]  # RX overflow
    assert flags(u.upper(1160, vel(1, 0, -10), radio)) == 0x5810
    assert not u.upper(1270)[17]  # RC timeout, no autonomous authorization
    assert flags(u.upper(1280, radio=radio)) == 0x5800
    assert u.upper(1290, vel(2), radio)[17]
    z = u.upper(1300, on + off, radio)
    assert not z[17] and flags(z) == 0x5800
    assert u.upper(0xfffffff0, vel(3, 0, 10), radio)[17]
    assert u.upper(184, radio=radio)[17] and not u.upper(185, radio=radio)[17]
    # Reject an invalid vector even if the checksum, version and seq are OK.
    def frame(seq, bits=0x5810, c0=1024, c1=1364):
        return checked(struct.pack('>HHHB', c0, c1, bits, seq))
    assert l.lower(220, frame(2, c0=4, c1=2044))[:2] == bytes([0, 3])
    assert l.lower(221, frame(2, 0x3810))[:2] == bytes([0, 1])
    assert l.lower(222, frame(2, 0x5800), omega)[2] == 0
    assert xy(l.lower(232, frame(3)), 16)[0] == 0  # no old wz on takeover
    assert l.lower(242, frame(3))[1] == 4
    assert not l.lower(333, frame(4, 0x3810))[0]  # old peer cannot renew
    z = l.lower(340, frame(4), checked(omega[:3] + b'\x02' + omega[4:]))
    assert abs(xy(z, 16)[0] - 2.53) < .0011
    assert not l.lower(350, frame(5, 0x5000))[0]
    assert xy(l.lower(360, frame(6)), 16)[0] == 0
    over = checked(struct.pack('>h', 10001) + omega[2:3] + bytes([3]) + omega[4:])
    assert xy(l.lower(370, frame(7), over), 16)[0] == 0
    z = l.lower(380, frame(8), checked(omega[:3] + bytes([4]) + omega[4:]))
    assert abs(xy(z, 16)[0] - 2.53) < .0011
    assert xy(l.lower(390, frame(9, 0x5830)), 16)[0] == 0
    assert l.lower(400, frame(10, 0x5820))[2:4] == bytes(2)
    print('Gates: rejection, queue age, rollover, radio, stops, USB, takeover, CMD08/09, loss and stale wz passed')


def wheels(l):
    # Actual ramp and wheel mixer with a fixed input. No physical RPM inferred.
    for i in range(2200):
        frame = checked(struct.pack('>HHHB', 1024, 2044, 0x5810, (i//10) & 255))
        out = l.lower(i, frame if i % 10 == 0 else b'')
    assert xy(out, 20) == (3, 0)
    stall = l.lower(2199, stall=True)
    # 解除限速配置：功率缩放被旁路（scale=1.0），80 W 堵转估计不再把输出压到 6144。
    assert struct.unpack_from('<5f', stall, 44) == (8192, 80, 1.0, 8192, -8192)
    wheels = struct.unpack_from('<4f', out, 28)
    assert all(abs(abs(w) - .707*3*19.20320856/.075) < .002 for w in wheels)
    assert all(w*s > 0 for w, s in zip(wheels, (1,-1,1,-1)))
    for i in range(2200, 4210):
        frame = checked(struct.pack('>HHHB', 1024, 1024, 0x5810, (i//10) & 255))
        out = l.lower(i, frame if i % 10 == 0 else b'')
    assert xy(out, 20) == (0, 0)
    print('Ramp, wheel mix, zero passed. Stall: PI 8192, 80 W estimate, bypassed power scale -> 8192')


def transitions(l, version):
    # A steady chassis-frame command followed by centered RC at 90 degrees.
    for i in range(400):
        data = checked(struct.pack('>HHHB', 1024, 1300, (version << 12) | 0x810, i//10))
        prev = l.lower(i, data if i % 10 == 0 else b'', angle=90)
    manual = checked(struct.pack('>HHHB', 1024, 1024, (version << 12) | 0x800, 40))
    out = l.lower(400, manual, angle=90)
    x, y = xy(prev, 20)
    a, b = xy(out, 20)
    assert x > .35 and y == 0
    if version == 3:
        assert a == 0 and b > .35
    else:
        assert abs(a - (x-.003)) < 1e-6 and b == 0
    print(f'v{version} body -> RC at 90 deg: ({x:.5f}, {y:.5f}) -> ({a:.5f}, {b:.5f})')


def main():
    if not __debug__:
        raise RuntimeError('Assertions are required')
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline', type=Path, help='pre-upgrade source directory (v3)')
    args = ap.parse_args()
    up, low = [compile_role(i, ROOT, 'v5_'+str(i)) for i in (1, 2)]
    old = None
    if args.baseline:
        old = [M4(compile_role(i, args.baseline.resolve(), 'v3_'+str(i))) for i in (1, 2)]
        a = M4(up).upper(100, vel(3), sbus())
        assert old[1].lower(100, a[:8])[:2] == b'\0\1'
        v3 = old[0].upper(100, vel(1), sbus())
        assert flags(v3) == 0x3810
        assert M4(low).lower(100, v3[:8])[:2] == b'\0\1'
        print('Mixed versions: both real v3/v5 directions rejected')
        transitions(M4(BUILD / 'v3_2.axf'), 3)
    transitions(M4(low), 5)
    safety(M4(up), M4(low))
    vectors(M4(up), M4(low))
    manual(M4(up), M4(low), old)
    wheels(M4(low))
    print('PASS: dual ARM offline velocity chain')


if __name__ == '__main__':
    main()
