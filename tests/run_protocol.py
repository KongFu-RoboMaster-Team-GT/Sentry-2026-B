"""Compile actual protocol/routing C for Cortex-M4, execute it in Unicorn.

python -m pip install --target MDK-ARM/build/test_deps unicorn pyelftools
python tests/run_protocol.py
"""
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'MDK-ARM' / 'build' / 'protocol_tests'
sys.path.insert(0, str(ROOT / 'MDK-ARM' / 'build' / 'test_deps'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_INVALID
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_CPU_ARM_CORTEX_M4

BUILD.mkdir(parents=True, exist_ok=True)
ARM = Path(r'C:\Keil_v5\ARM\ARMCC\bin')
ROLES = [('SINGLE', 0, []), ('UPPER', 1, []),
         ('UPPER_GUARD', 1, ['-DYAW_MOTION_GUARD_ENABLE=1']),
         # 解除限速实验版（5 m/s）：默认已切到 2 m/s，这里显式指定 5.0。
         ('LOWER', 2, ['-DCHASSIS_SPEED_UNLIMITED=1', '-DCHASSIS_SPEED_LIMIT_MPS=5.0f']),
         # 限速 2 / 2.5 / 3 m/s 实测版：验证对应满杆标定与功率缩放旁路。
         ('LOWER_2MPS', 2, ['-DCHASSIS_SPEED_UNLIMITED=1', '-DCHASSIS_SPEED_LIMIT_MPS=2']),
         ('LOWER_2P5MPS', 2, ['-DCHASSIS_SPEED_UNLIMITED=1', '-DCHASSIS_SPEED_LIMIT_MPS=2.5f']),
         ('LOWER_3MPS', 2, ['-DCHASSIS_SPEED_UNLIMITED=1', '-DCHASSIS_SPEED_LIMIT_MPS=3']),
         # 恢复原限速配置的回归：验证 60 W 功率缩放与 1.186 m/s 旧标定仍可工作。
         ('LOWER_LIMITED', 2, ['-DCHASSIS_SPEED_UNLIMITED=0']),
         # 默认编译配置（不传任何宏）：必须出 2 m/s 限速实测版 + 摇杆回中自动减速到停。
         ('LOWER_DEFAULT', 2, [])]
# Optional role filter: python tests/run_protocol.py LOWER
if sys.argv[1:]:
    ROLES = [r for r in ROLES if r[0] in sys.argv[1:]]
for role, number, extra in ROLES:
    obj, elf = BUILD / f'{role}.o', BUILD / f'{role}.axf'
    subprocess.run([str(ARM / 'armcc.exe'), '--cpu=Cortex-M4', '--fpu=FPv4-SP', '--c99', '-O0',
                    f'-DBOARD_ROLE={number}', '-Itests/stubs', '-IUser', '-IUser/Middleware', '-IUser/Algorithm',
                    '-IUser/Heat', '-IUser/PC',
                    *extra, '-c', 'tests/protocol_arm.c', '-o', str(obj)], cwd=ROOT, check=True)
    subprocess.run([str(ARM / 'armlink.exe'), '--entry=test_main', '--ro_base=0x1000',
                    '--rw_base=0x20000000', '--no_scanlib', str(obj), '-o', str(elf)],
                   cwd=ROOT, check=True)
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    uc.reg_write(UC_ARM_REG_C1_C0_2, 0xF << 20)
    uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
    uc.mem_map(0, 0x20000)
    uc.mem_map(0x20000000, 0x20000)
    with elf.open('rb') as stream:
        image = ELFFile(stream)
        for section in image.iter_sections():
            if section['sh_flags'] & 2 and section['sh_type'] != 'SHT_NOBITS':
                uc.mem_write(section['sh_addr'], section.data())
        symbols = {s.name: s['st_value'] for s in image.get_section_by_name('.symtab').iter_symbols()}
    done = symbols['test_done'] & ~1
    stopped = [False]
    call_site = [0]
    def hook(cpu, address, size, _):
        if address == done:
            # CHECK 失败会立刻调 test_done；此时 LR 指向"出错的那一行所在函数"，
            # 用它反查符号，才能知道失败到底出自哪个文件（__LINE__ 会在多个
            # 被 #include 的 .c 之间撞号）。
            call_site[0] = cpu.reg_read(UC_ARM_REG_LR)
            stopped[0] = True
            cpu.emu_stop()
    uc.hook_add(UC_HOOK_CODE, hook)
    def invalid(cpu, access, address, size, value, _):
        raise RuntimeError(f'{role}: memory {address:#x}, PC={cpu.reg_read(UC_ARM_REG_PC):#x}, SP={cpu.reg_read(UC_ARM_REG_SP):#x}')
    uc.hook_add(UC_HOOK_MEM_INVALID, invalid)
    uc.reg_write(UC_ARM_REG_SP, 0x2001FFF0)
    try:
        uc.emu_start(symbols['test_main'] | 1, 0,
                     count=60_000_000 if role.startswith('LOWER') else 10_000_000)
    except Exception:
        print(f'PC={uc.reg_read(UC_ARM_REG_PC):#x}, SP={uc.reg_read(UC_ARM_REG_SP):#x}', flush=True)
        raise
    read = lambda name: struct.unpack('<I', uc.mem_read(symbols[name], 4))[0]
    assert stopped[0], f'{role}: execution limit at {uc.reg_read(UC_ARM_REG_PC):#x}'
    for name in sorted(symbols):
        if name.startswith('test_probe'):
            print(f'  {name} = {read(name)}')
    failed = read('test_failed_line')
    if failed:
        lr = call_site[0] & ~1
        best = None
        for name, value in symbols.items():
            base = value & ~1
            if base <= lr and (best is None or base > (symbols[best] & ~1)):
                best = name
        print(f'  !! 失败调用点 LR={lr:#x} 符号={best}', flush=True)
    assert failed == 0, f'{role}: failed protocol_arm.c:{failed}'
    print(f'{role}: {read("test_assertions")} assertions passed')
