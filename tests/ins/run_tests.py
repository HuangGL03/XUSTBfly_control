"""Run with py -3 tests/ins/run_tests.py or python3 tests/ins/run_tests.py."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


TEST = Path(__file__).resolve().parent
ROOT = TEST.parents[1]


def build(work, mode_test=False):
    # Reuse the IMU tests' HAL and RTOS declarations, not their fake sensor data.
    includes = [TEST / 'stubs', TEST.parent / 'imu/stubs', ROOT / 'bsp/imu',
                ROOT / 'bsp', ROOT / 'algorithm', ROOT / 'Core/Inc']
    sources = [TEST / 'test_ins.c', ROOT / 'application/biquad_filter.c',
               ROOT / 'application/imu_learning.c', ROOT / 'application/madgwick_gain.c']
    if mode_test:
        includes += [TEST / 'stubs/common', ROOT / 'application']
        sources = [TEST / 'test_mode.c', ROOT / 'application/Aircraft_ctrl_task.c',
                   ROOT / 'application/imu_learning.c', ROOT / 'application/adrc.c',
                   ROOT / 'algorithm/pid.c', ROOT / 'algorithm/filter.c']
    name = 'mode' if mode_test else 'ins'
    exe = work / (name + '.exe' if os.name == 'nt' else name)
    cc = os.getenv('HOST_CC', 'cl' if os.name == 'nt' else 'gcc')
    if Path(cc).stem.lower() == 'cl':
        args = [cc, '/nologo', '/std:c11', '/utf-8', '/wd5105', '/wd4828',
                *[f'/I{p}' for p in includes], *sources, f'/Fe{exe}']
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
                *sources, '-lm', '-o', exe]
    subprocess.run(args, cwd=work, check=True)
    return exe


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='ins-') as temp:
        binary = build(Path(temp))
        for sensor in ('ICM45686', 'ICM42688', 'BMI088'):
            # A fresh process models a cold boot and resets the static fusion state.
            subprocess.run([binary, sensor], cwd=temp, check=True, timeout=5)
            subprocess.run([binary, sensor, 'learn'], cwd=temp, check=True, timeout=10)
            subprocess.run([binary, sensor, 'adaptive'], cwd=temp, check=True, timeout=10)
        subprocess.run([build(Path(temp), mode_test=True)], cwd=temp, check=True, timeout=5)
