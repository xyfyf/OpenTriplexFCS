"""Build in a scratch directory. Output is laboratory evidence only."""
import os,sys,subprocess,argparse
from pathlib import Path
root=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument('--zig',default='zig')
parser.add_argument('--out',type=Path,required=True)
parser.add_argument('--host-only',action='store_true')
parser.add_argument('--build-only',action='store_true',
                    help='compile and link only, without executing tests or rewriting evidence')
a=parser.parse_args()
dest=a.out.resolve()
dest.mkdir(exist_ok=True,parents=True)
os.environ['PYTHONDONTWRITEBYTECODE']='1'
def run(*c):subprocess.run(c,cwd=root,check=True)
assert subprocess.check_output([a.zig,'version'],text=True).strip()=='0.13.0'
cxx=[a.zig,'c++','-std=c++20','-O2','-Wall','-Wextra','-Werror','-Wconversion',
     '-Wno-missing-field-initializers','-fno-exceptions','-fno-rtti','-fno-fast-math',
     '-ffp-contract=off','-Iflight']+sorted(str(p) for p in (root/'flight').glob('*.cpp'))
lib=dest/('t8.dll' if os.name=='nt' else 'libt8.so')
check=dest/('check.exe' if os.name=='nt' else 'check')
run(*cxx,'tests/check.cpp','-UNDEBUG','-o',check)
if not a.build_only:
    run(check)
sensors=sorted(str(p) for p in (root/'sensors').rglob('*.cpp'))
io=dest/('sensor.exe' if os.name=='nt' else 'sensor')
run(*cxx,'-Isensors/include',*sensors,'tests/device_model.cpp','tests/sensor_tests.cpp','-DSENSOR_HOST','-o',io)
if not a.build_only:
    run(io)
run(*cxx,'-Isensors/include',*sensors,'tests/nav_port.cpp','-shared','-o',lib)
import tempfile,shutil
nav=dest/('nav.exe' if os.name=='nt' else 'nav')
run(*cxx,'-Isensors/include',*sensors,'tests/nav_harness.cpp','-DNAV_HOST','-o',nav)
if not a.build_only:
    with tempfile.TemporaryDirectory(dir=dest) as td:
        folder=Path(td)/'nav'
        run(sys.executable,'-B','tests/navigation.py',nav,folder)
        shutil.copyfile(folder/'summary.json',root/'evidence/navigation.json')
images=[]
if not a.host_only:
    for cpu,target in [('e500mc','powerpc-freestanding-eabi'),('cortex_r5','armeb-freestanding-eabihf')]:
        image=dest/(cpu+'.elf')
        run(*cxx,'platform/mailbox.cpp','platform/memory.cpp','-ffreestanding','-fno-builtin','-fno-stack-protector','-nostdlib','-fno-lto','-target',target,'-mcpu='+cpu,'-T','platform/synthetic.ld','-Wl,--no-gc-sections','-Wl,-e,reset_model','-o',image)
        images.append(image)
        print(cpu,image.stat().st_size,flush=True)
if not a.build_only:
    for test in ('consensus','oracle','loop','replay','fusion','sil9','target9'):
        run(sys.executable,'-B','tests/'+test+'.py',lib,*images)



