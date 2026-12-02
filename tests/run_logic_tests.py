"""Compile the real pure-C modules and run them as Thumb code in Unicorn.
No peripheral emulation; this validates algorithms, never hardware behavior.
Usage: python tests/run_logic_tests.py --gcc /path/to/arm-none-eabi-gcc
Native alternative: gcc -ICore/Inc tests/test_system.c Core/Src/{pure modules}.c
"""
import argparse
from pathlib import Path
import struct
import subprocess
import sys
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC

root = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser()
parser.add_argument('--gcc', required=True)
args = parser.parse_args()
out = root / 'build' / 'logic_tests'
out.mkdir(parents=True, exist_ok=True)
elf = out / 'logic.elf'
sources = ['scan_motion', 'motion_history', 'background_map', 'object_detection',
           'target_tracking', 'kalman_filter', 'system_fsm', 'sensor_protocol']
subprocess.run([args.gcc, '-std=c11', '-mcpu=cortex-m4', '-mthumb',
    '-mfloat-abi=soft', '-O2', '-g', '-Wall', '-Wextra', '-Wshadow', '-Werror',
    '-ICore/Inc', 'tests/test_system.c',
    *['Core/Src/' + s + '.c' for s in sources], '-nostartfiles',
    '--specs=nano.specs', '--specs=nosys.specs', '-Ttests/logic.ld', '-Wl,--gc-sections', '-lm',
    '-o', str(elf)], cwd=root, check=True)
blob = elf.read_bytes()
entry, phoff = struct.unpack_from('<II', blob, 24)
phsize, phnum = struct.unpack_from('<HH', blob, 42)
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
cpu.mem_map(0x08000000, 0x100000)
cpu.mem_map(0x20000000, 0x20000)
for i in range(phnum):
    kind, offset, address, _, size, _, _, _ = struct.unpack_from('<8I', blob, phoff + i*phsize)
    if kind == 1 and size:
        cpu.mem_write(address, blob[offset:offset+size])
stop = 0x080F0000
cpu.reg_write(UC_ARM_REG_SP, 0x2001FFF8)
cpu.reg_write(UC_ARM_REG_LR, stop | 1)
cpu.emu_start(entry | 1, stop, count=100_000_000)
if cpu.reg_read(UC_ARM_REG_PC) != stop:
    raise RuntimeError('Test instruction budget exceeded')
nm = str(Path(args.gcc).with_name('arm-none-eabi-nm.exe' if sys.platform == 'win32' else 'arm-none-eabi-nm'))
symbols = {}
for line in subprocess.check_output([nm, '-n', str(elf)], text=True).splitlines():
    parts = line.split()
    if len(parts) == 3:
        symbols[parts[2]] = int(parts[0], 16)
def word(name):
    return struct.unpack('<I', cpu.mem_read(symbols[name], 4))[0]
cases, failed = word('test_cases'), word('test_failures')
bitmap = struct.unpack('<Q', cpu.mem_read(symbols['test_failure_bitmap'], 8))[0]
print(f'ARM logic tests: {cases-failed}/{cases} passed; failures={failed}; '
      f'last_line={word("test_failure_line")}; bitmap=0x{bitmap:016x}')
if failed:
    name = bytes(cpu.mem_read(word('test_failure_name'), 96)).split(b'\0', 1)[0].decode('ascii')
    print(f'Last failed case: {name}')
sys.exit(1 if failed or cpu.reg_read(UC_ARM_REG_R0) else 0)
