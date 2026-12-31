"""Run the production Keil images, including ARMCC scatter load, in memory.
No tool here communicates with a physical board. Peripheral registers, CAN
delivery, RNG samples, motor feedback and HAL millisecond ticks are synthetic.
"""
from math import cos, sin, tau, hypot
import struct
from hashlib import sha256

from run_pc_velocity import ROOT, ELFFile, cmd, vel
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_CPU_ARM_CORTEX_M4)

FLASH, RAM, RNG = 0x08000000, 0x20000000, 0x50060800
CAN1, CAN2 = 0x40006400, 0x40006800
DATA, RET = RAM + 0x1e000, RAM + 0x1fff0


def hex_image(path):
    """Validate every Intel HEX record, address, EOF and entry point."""
    base, pc, eof = 0, None, False
    memory = {}
    for line in path.read_text(encoding='ascii').splitlines():
        assert line.startswith(':') and not eof
        record = bytes.fromhex(line[1:])
        n, addr, typ = struct.unpack_from('>BHB', record)
        assert n+5 == len(record) and sum(record) % 256 == 0
        data = record[4:-1]
        if typ == 0:
            for i, octet in enumerate(data):
                a = base + addr + i
                assert FLASH <= a < FLASH + 0x100000 and a not in memory
                memory[a] = octet
        elif typ == 1:
            assert n == addr == 0
            eof = True
        elif typ == 4:
            assert n == 2 and addr == 0
            base = int.from_bytes(data, 'big') << 16
        elif typ == 5:
            assert n == 4 and addr == 0 and pc is None
            pc = int.from_bytes(data, 'big')
        else:
            raise ValueError(typ)
    assert eof and pc and min(memory) == FLASH and max(memory)+1 == FLASH+len(memory)
    return bytes(memory[i] for i in range(FLASH, FLASH+len(memory))), pc


class Board:
    def __init__(self, role):
        prefix = ROOT/f'MDK-ARM/build/{role}/{role}'
        hx = prefix.with_suffix('.hex')
        rom, entry = hex_image(hx)
        with prefix.with_suffix('.axf').open('rb') as stream:
            elf = ELFFile(stream)
            table = elf.get_section_by_name('.symtab')
            self.sym = {s.name:s['st_value'] for s in table.iter_symbols()}
            loads = [s for s in elf.iter_segments() if s['p_type'] == 'PT_LOAD']
            assert len(loads) == 1 and loads[0]['p_paddr'] == FLASH
            assert rom == loads[0].data() and entry == elf['e_entry'] == self.sym['__main']
            assert 'nav_fixture_qualified' not in self.sym
            assert table.get_symbol_by_name('hcan1')[0]['st_size'] == 40
        sp, reset = struct.unpack_from('<II', rom)
        assert RAM < sp <= RAM+0x20000 and reset == self.sym['Reset_Handler']
        print(f'{role} FLASH {len(rom)} bytes, HEX=AXF, SHA256 {sha256(hx.read_bytes()).hexdigest()}')
        cpu = self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        cpu.reg_write(UC_ARM_REG_C1_C0_2, 0xf << 20)
        cpu.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        for base, size in ((FLASH, 0x100000), (RAM, 0x20000), (0x10000000, 0x10000),
                           (0x40006000, 0x1000), (0x50060000, 0x1000), (0xe000e000, 0x1000)):
            cpu.mem_map(base, size)
        cpu.mem_write(FLASH, rom)
        cpu.reg_write(UC_ARM_REG_SP, sp)
        # Stop before main() touches real device initialization. The startup
        # code above main decompresses RAM and zeros the linker ZI region.
        main = self.sym['main'] & ~1
        cpu.emu_start(entry | 1, main, count=300000)
        assert cpu.reg_read(UC_ARM_REG_PC) == main
        for peripheral, handle in [(CAN1, 'hcan1'), (CAN2, 'hcan2')]:
            self.write(self.sym[handle], peripheral)
            self.write(self.sym[handle]+32, 2)  # HAL_CAN_STATE_LISTENING
            self.write(peripheral+8, 0x1c000000)  # all three mailboxes free
        self.write(RNG+4, 1)
        self.write(RNG+8, 0x12345678 if role == 'UPPER' else 0x1a2b3c4d)
        self.sent = []
        # Observe actual HAL mailbox writes. No production function is replaced.
        def mailbox(cpu, access, address, size, value, _):
            if value & 1:
                assert (self.read(CAN1+0x184) & 15) == 8
                self.sent.append((value >> 21, bytes(cpu.mem_read(CAN1+0x188, 8))))
        cpu.hook_add(UC_HOOK_MEM_WRITE, mailbox, begin=CAN1+0x180, end=CAN1+0x183)

    def write(self, addr, value):
        self.cpu.mem_write(addr, struct.pack('<I', value & 0xffffffff))

    def read(self, addr):
        return struct.unpack('<I', self.cpu.mem_read(addr, 4))[0]

    def call(self, name, *args):
        cpu = self.cpu
        for reg, val in zip([UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3], args):
            cpu.reg_write(reg, val)
        cpu.reg_write(UC_ARM_REG_SP, RAM+0x1df00)
        cpu.reg_write(UC_ARM_REG_LR, RET|1)
        cpu.emu_start(self.sym[name] | 1, RET, count=150000)
        assert cpu.reg_read(UC_ARM_REG_PC) == RET, name
        return cpu.reg_read(UC_ARM_REG_R0)

    def prepare(self, now, other):
        self.write(self.sym['uwTick'], now)
        for i, d in other.sent:
            self.cpu.mem_write(DATA, d)
            self.call('board_link_receive', i, DATA)
        other.sent.clear()

    def usb(self, data):
        self.cpu.mem_write(DATA, data)
        self.call('pc_receive_isr', DATA, len(data))
        self.call('pc_process_rx')
        results = {}
        while self.call('pc_tx_peek', DATA, DATA+4):
            reply = bytes(self.cpu.mem_read(self.read(DATA), self.read(DATA+4) & 65535))
            assert reply[:2] == b'\xaa\x55' and len(reply) == 5+reply[3]
            assert sum(reply[2:-1]) % 256 == reply[-1]
            results[reply[2]] = reply[4:-1]
            self.call('pc_tx_pop')
        return results


def main():
    assert __debug__
    up, lower = Board('UPPER'), Board('LOWER')
    query = cmd(6, b'')
    angle, held = 2.1, None
    for i in range(520):
        up.prepare(1000+i, lower)
        lower.prepare(0xfffffff0+i, up)
        for index in range(5):
            ecd = (148+round(angle*8192/tau)) % 8192 if index == 4 else 0
            lower.cpu.mem_write(DATA, struct.pack('>HhhBB', ecd, 24 if index == 4 else 0, 0, 30, 0))
            lower.call('board_capture_feedback', index, DATA)
        up.call('board_set_yaw_command', 0)
        if i == 0:
            replies = up.usb(cmd(9, bytes([1])) + cmd(8, bytes([1])))
            assert replies[8] == replies[9] == bytes(1)
        if i == 160:
            status = up.usb(query)[6]
            assert status == bytes(12) + bytes([255, 64, 0, 0x63]), status.hex()
        if i == 173:
            move = vel(.9*cos(angle), -.9*sin(angle))
        if 173 <= i < 410 and (i-173) % 50 == 0:
            assert up.usb(move)[5] == bytes([0])
        if i == 199:
            status = up.usb(query)[6]
            assert status == bytes(12) + bytes([255, 64, 0, 0x6f]), status.hex()
        if i == 425:
            assert up.usb(vel(3))[5] == b'\3'
        if i == 470:
            assert up.usb(cmd(4, b'\1')+query)[6][12:] == bytes([2, 64, 0, 58])
        up.call('board_link_poll')
        lower.call('board_link_poll')
        lower.call('board_prepare_chassis_input')
        v = bytes(lower.cpu.mem_read(lower.sym['nav_cycle'], 14))
        x, y, w, selected, valid = struct.unpack('<fffBB', v)
        assert not up.call('board_nav_bits') & 128
        if 181 <= i <= 373:
            assert valid and selected and not w and hypot(x-.9, y) < .003, (i, v.hex())
            if held is None:
                held = v
            assert v == held
        else:
            assert not valid and not x and not y and not w, (i, v.hex())
        angle += .00248
    # Hold the actual LOWER CAN1 status mailbox busy. The pending lifetime
    # must cancel it at 10 ms, without aborting it at age 9 ms.
    lower.sent.clear()
    lower.write(lower.sym['uwTick'], 0xfffffff0 + 520)
    lower.call('board_link_poll')
    assert any(index == 0x32f for index, _ in lower.sent)
    lower.write(CAN1+8, 0)
    for age in range(1, 11):
        lower.write(lower.sym['uwTick'], 0xfffffff0 + 520 + age)
        lower.call('board_link_poll')
        assert bool(lower.read(CAN1+8) & 0x80) == (age == 10)
    print('PASS production pair: HEX contents, real CMSIS, clock wrap, AA55/CAN, status mailbox abort, '
          'one held vector, timeout, high lockout, CMD04; no simulator qualification flags')


if __name__ == '__main__':
    main()
