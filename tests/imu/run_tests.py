"""Run from the project root with py -3 tests/imu/run_tests.py (MSVC or native GCC)."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

TEST = Path(__file__).resolve().parent
BSP = TEST.parents[1] / 'bsp'
IMU = BSP / 'imu'


def build(work):
    sources = [TEST / 'test_imu.c', BSP / 'bmi088_mma.c', BSP / 'bmi08g.c']
    sources += [IMU / f'{name}.c' for name in
                ('imu_api', 'icm_acq', 'icm42688p', 'icm45686', 'imu_frame', 'bmi088', 'imu_calib')]
    includes = [TEST / 'stubs', IMU, BSP]
    accel = BSP / 'bmi08a.c'
    exe = work / ('imu.exe' if os.name == 'nt' else 'imu')
    cc = os.getenv('HOST_CC', 'cl' if os.name == 'nt' else 'gcc')
    if Path(cc).stem.lower() == 'cl':
        # MSVC lacks VLAs. In the temporary copy only, bound the unused feature
        # writer's array by 2 * (reg_addr + len), both arguments being uint8_t.
        local = work / accel.name
        local.write_bytes(accel.read_bytes().replace(b'feature_data[read_length]',
                                                     b'feature_data[4 * UINT8_MAX]'))
        args = [cc, '/nologo', '/std:c11', '/utf-8', '/wd5105', '/wd4828',
                *[f'/I{p}' for p in includes], *sources, local, f'/Fe{exe}']
        if not shutil.which(cc):
            finder = Path(os.environ['ProgramFiles(x86)']) / 'Microsoft Visual Studio/Installer/vswhere.exe'
            setup = subprocess.check_output([finder, '-latest', '-products', '*', '-utf8',
                                             '-find', r'VC\Auxiliary\Build\vcvars64.bat'],
                                            encoding='utf-8').strip()
            if not setup:
                raise SystemExit('Install Visual Studio C++ Build Tools or set HOST_CC to native GCC.')
            args = f'cmd.exe /d /c call "{setup}" >nul && {subprocess.list2cmdline(args)}'
    else:
        args = [cc, '-std=c11', '-Wall', '-Wextra', *[f'-I{p}' for p in includes],
                *sources, accel, '-lm', '-o', exe]
    subprocess.run(args, cwd=work, check=True)
    return exe


def main():
    # Separate processes reset static driver state just like independent boots.
    with tempfile.TemporaryDirectory(prefix='imu-') as temp:
        exe = build(Path(temp))
        cases = [(mask, fail, task) for mask in range(8) for fail in range(8)
                 if not (fail & ~mask) for task in range(2)]
        cases += [(8, 0, 0), (16, 0, 0)]  # BMI088 with one missing die
        for case in cases:
            subprocess.run([exe, *map(str, case)], cwd=temp, check=True, timeout=5)
        print(f'PASS: {len(cases)} IMU scenarios including detection, fallback, decoding, DMA, polling and calibration.')


if __name__ == '__main__':
    main()
