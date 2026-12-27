# Author: Mahad Faisal* (2026)
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
import run

SUITES = ("test", "unit", "drivers", "ams-topology-test", "power-integration",
          "system-sil", "prevehicle-sil", "torque-clamp", "residual-monitor",
          "board-integration", "cross-stress", "can-tx-scheduler-test")

def execute(name):
    root = run.WORKSPACE / ('DER26-AMS/AMS' if name == 'can-tx-scheduler-test' else 'DER26-ECU/ECU') / 'host_tests'
    make = shutil.which('mingw32-make') or 'make'
    recipe = subprocess.check_output([make,'-n','CC=gcc',name], cwd=root, text=True)
    lines = recipe.replace(chr(92)+'\n',' ').splitlines()
    if not any(line.startswith('gcc ') for line in lines):
        raise ValueError('No compile recipe for '+name)
    for line in lines:
        if not line.startswith('gcc '):
            continue
        args = shlex.split(line)[1:]
        index = args.index('-o')
        target = Path(args[index+1]).name
        del args[index:index+2]
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            elf = directory / (target+'.elf')
            arm = ['arm-none-eabi-gcc','-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-d16',
                   '-mfloat-abi=hard','-ffunction-sections','-fdata-sections','-nostartfiles',
                   '--specs=nosys.specs','-Wl,--gc-sections','-T'+str(run.ROOT/'stm32f767-ram.ld')]
            result = subprocess.run(arm+args+['-Os',run.ROOT/'startup.c','-o',elf],cwd=root,
                                    capture_output=True,text=True)
            if result.returncode:
                raise RuntimeError(result.stderr[-1200:])
            run.run_image('renode',target,elf,directory,0,duration='6' if name in ('prevehicle-sil','cross-stress','can-tx-scheduler-test') else '1',suite=True)

if __name__ == '__main__':
    names = sys.argv[1:] or SUITES
    if set(names) - set(SUITES):
        raise SystemExit("Choose from " + ", ".join(SUITES))
    with ThreadPoolExecutor(max_workers=2) as pool:
        tasks = {name: pool.submit(execute,name) for name in names}
        for name, task in tasks.items():
            try:
                task.result()
            except Exception as exc:
                print(name, str(exc)[:800], flush=True)
    sys.exit(any(task.exception() for task in tasks.values()))
