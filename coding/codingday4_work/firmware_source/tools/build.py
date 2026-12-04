"""Build the Week4 RTOS Maze firmware for STM32F446RE.

Sources: Core/Src + week4/Src + selected FreeRTOS kernel + HAL driver.
week4/Inc is FIRST on the include path so w4_contract.h takes precedence.

Usage:
  python tools/build.py [--gcc PATH_TO_arm-none-eabi-gcc.exe]
Set ARM_GCC env var or pass --gcc if the toolchain is not auto-detected.
"""
from pathlib import Path
import argparse
import os
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
RTOS = 'Middlewares/Third_Party/FreeRTOS/Source'
INCLUDES = [
    'week4/Inc',
    'Core/Inc',
    f'{RTOS}/include',
    f'{RTOS}/CMSIS_RTOS_V2',
    f'{RTOS}/portable/GCC/ARM_CM4F',
    'Drivers/STM32F4xx_HAL_Driver/Inc',
    'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
    'Drivers/CMSIS/Device/ST/STM32F4xx/Include',
    'Drivers/CMSIS/Include',
]
KERNEL = [
    'tasks.c', 'queue.c', 'list.c', 'timers.c', 'event_groups.c', 'stream_buffer.c',
    'CMSIS_RTOS_V2/cmsis_os2.c', 'portable/GCC/ARM_CM4F/port.c', 'portable/MemMang/heap_4.c',
]
DEFINES = [
    '-DUSE_HAL_DRIVER',
    '-DSTM32F446xx',
    '-DW4_ENABLE_RTOS',
    '-DW4_MAZE',
    '-DW4_CALIBRATED',
    '-DW4_LIDAR_RANGE_OFFSET_M=0.258f',
]


def find_gcc(explicit=None, search_roots=None):
    found = explicit or os.environ.get('ARM_GCC') or shutil.which('arm-none-eabi-gcc')
    if found:
        result = Path(found).expanduser().resolve()
        if not result.is_file():
            raise SystemExit(f'ARM GCC does not exist: {result}')
        return result
    if search_roots is None:
        search_roots = [ROOT / '.tools', ROOT.parent / '.tools',
                        *[Path(p) for p in ('C:/ST', 'D:/ST', 'D:/EMBEGGed',
                          'C:/Program Files/Arm GNU Toolchain arm-none-eabi',
                          'D:/Arm', 'D:/ARM_Lab', 'D:/Tools', 'D:/Develop', 'D:/Keil_v5')]]
    for base in search_roots:
        if base.is_dir():
            matches = list(base.rglob('arm-none-eabi-gcc.exe'))
            matches += list(base.rglob('arm-none-eabi-gcc'))
            if matches:
                return sorted(matches)[-1].resolve()
    raise SystemExit('ARM GCC not found. Set ARM_GCC or pass --gcc PATH_TO_arm-none-eabi-gcc.exe.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maze', action='store_true', help='accepted for compatibility (maze build is default)')
    parser.add_argument('--gcc')
    parser.add_argument('--define', action='append', default=[], metavar='NAME[=VALUE]',
                        help='additional board configuration macro; may repeat')
    parser.add_argument('--out', default='build/maze',
                        help='output directory within build/ (default: build/maze)')
    args = parser.parse_args()
    gcc = find_gcc(args.gcc)
    out = (ROOT / args.out).resolve()
    try:
        out.relative_to((ROOT / 'build').resolve())
    except ValueError:
        parser.error('--out must be inside the project build directory')
    if out == (ROOT / 'build').resolve():
        parser.error('--out must be a subdirectory of build/')
    out_rel = out.relative_to(ROOT)
    out.mkdir(parents=True, exist_ok=True)
    common = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard',
              '-g3', '-O2', '-ffunction-sections', '-fdata-sections',
              *DEFINES, *['-D' + d for d in args.define], '--specs=nano.specs']
    includes = [f'-I{x}' for x in INCLUDES]
    sources = sorted(ROOT.glob('Core/Src/*.c')) + sorted(ROOT.glob('week4/Src/*.c'))
    sources += [ROOT / RTOS / name for name in KERNEL]
    sources += sorted(ROOT.glob('Drivers/STM32F4xx_HAL_Driver/Src/*.c'))
    sources += sorted(ROOT.glob('Core/Startup/*.s'))
    assert sum(p.name == 'heap_4.c' for p in sources) == 1
    assert sum(p.name == 'port.c' for p in sources) == 1
    objects = []
    with (out / 'build.log').open('w', encoding='utf-8') as log:
        def run(cmd):
            log.write(subprocess.list2cmdline([str(x) for x in cmd]) + '\n')
            result = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            output = result.stdout.decode('utf-8', errors='replace')
            log.write(output)
            log.flush()
            if output:
                print(output, end='')
            if result.returncode:
                raise SystemExit(result.returncode)
        for src in sources:
            rel = src.relative_to(ROOT)
            obj = out_rel / 'obj' / rel.with_suffix('.o')
            (ROOT / obj).parent.mkdir(parents=True, exist_ok=True)
            objects.append(obj.as_posix())
            flags = ['-std=gnu11', '-Wall', '-Wextra'] if src.suffix == '.c' else ['-x', 'assembler-with-cpp']
            run([str(gcc), *common, *flags, *includes, '-c', rel.as_posix(), '-o', obj.as_posix()])
        (out / 'objects.list').write_text('\n'.join(objects) + '\n')
        elf = (out_rel / 'Week4_Integrated.elf').as_posix()
        object_list = (out_rel / 'objects.list').as_posix()
        map_file = (out_rel / 'Week4_Integrated.map').as_posix()
        run([str(gcc), *common, '-o', elf, '@' + object_list,
             '-TSTM32F446RETX_FLASH.ld', '--specs=nosys.specs', '-Wl,-Map=' + map_file,
             '-Wl,--gc-sections', '-static', '-u', '_printf_float', '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group'])
        suffix = gcc.suffix
        run([str(gcc.with_name('arm-none-eabi-size' + suffix)), elf])
        for fmt, ext in [('ihex', 'hex'), ('binary', 'bin')]:
            run([str(gcc.with_name('arm-none-eabi-objcopy' + suffix)), '-O', fmt,
                 elf, (out_rel / f'Week4_Integrated.{ext}').as_posix()])
    print(f'Built {len(sources)} source files. Output: {elf}')


if __name__ == '__main__':
    main()
