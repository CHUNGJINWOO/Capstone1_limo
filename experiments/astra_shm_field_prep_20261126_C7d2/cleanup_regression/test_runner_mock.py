"""실제 A/B runner의 프로세스 연결과 정리를 장치 없는 모의 명령으로 검증한다."""
import hashlib
import os
import signal
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

repo = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
out.mkdir()
root = Path(tempfile.mkdtemp(prefix='astra_ab_mock_', dir='/tmp'))
(root/'bin').mkdir(); (root/'install/astra_camera/lib').mkdir(parents=True)
(root/'tools_install').mkdir(); (root/'tools').mkdir(); (root/'config').mkdir(); (root/'ab_tools').mkdir(); (root/'base').mkdir()
source = root/'empty.c'; source.write_text('int mock_symbol(void) { return 0; }\n')
lib = root/'install/astra_camera/lib/libastra_camera.so'
subprocess.run(['cc', '-shared', '-fPIC', str(source), '-o', str(lib)], check=True)
sha = hashlib.sha256(lib.read_bytes()).hexdigest()
for name in ('run_profile.sh','shm_process.sh'):
    shutil.copy2(repo/'tools'/name, root/'tools'/name)
shutil.copy2(repo/'config/fastdds_shm_large.xml',root/'config/fastdds_shm_large.xml')
shutil.copy2(repo/'ab_tools/owned_processes.sh',root/'ab_tools/owned_processes.sh')
(root/'ab_tools/read_params.py').write_text('print("{}")\n')
(root/'base/sampler.sh').write_text('#!/bin/bash\nwhile :; do sleep 1; done\n')
(root/'base/sampler.sh').chmod(0o755)
(root/'base/astra_depth_locked.launch.py').write_text('# 시험용 자리표시자\n')
(root/'base/measure_depth.py').write_text('import time,sys,pathlib\ntime.sleep(3)\npathlib.Path(sys.argv[1],"observer.json").write_text("{}")\n')
(root/'tools_install/astra_cloud_observer').write_text('#!/bin/bash\ntrap "exit 0" INT TERM\nwhile :; do sleep 1; done\n')
(root/'tools_install/astra_cloud_observer').chmod(0o755)
child = root/'component_container.py'
child.write_text('import ctypes,signal,sys,time\nlib=ctypes.CDLL(sys.argv[2])\nsignal.signal(signal.SIGINT, lambda *_: sys.exit(0))\nsignal.signal(signal.SIGTERM, lambda *_: sys.exit(0))\nwhile True: time.sleep(.1)\n')
launcher = root/'mock_launch.py'
launcher.write_text('import os,subprocess,signal,sys,time\np=subprocess.Popen([sys.executable,sys.argv[1],"component_container",sys.argv[2]])\nif os.getenv("MOCK_ERROR"): print("[ERROR] mock failure",flush=True)\nsignal.signal(signal.SIGINT, lambda *_: None)\nsignal.signal(signal.SIGTERM, lambda *_: None)\nwhile p.poll() is None: time.sleep(.1)\n')
commands = {
 'ros2': '#!/bin/bash\nif [ "$1" = pkg ]; then echo "$FIX_ROOT/install/astra_camera"; elif [ "$1" = launch ]; then exec python3 "$FIX_ROOT/mock_launch.py" "$FIX_ROOT/component_container.py" "$FIX_ROOT/install/astra_camera/lib/libastra_camera.so"; else echo mock; fi\n',
 'lsusb': '#!/bin/bash\necho "Bus 003 Device 018: ID 2bc5:060e mock"\n',
 'journalctl': '#!/bin/bash\nif [[ " $* " == *" -f "* ]]; then trap "" INT; exec sleep 120; else echo mock; fi\n',
 'fuser': '#!/bin/bash\nexit 1\n',
 'lsof': '#!/bin/bash\nexit 0\n',
}
for name, text in commands.items():
    p=root/'bin'/name; p.write_text(text); p.chmod(0o755)
text=(repo/'ab_tools/run_ab_v3.sh').read_text()
text=text.replace('source /opt/ros/humble/setup.bash','').replace('source /home/ROBOT_USER/Capstone1_limo/robot_ws/install/setup.bash','').replace('source /home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install/setup.bash','')
text=text.replace('ROOT=/home/ROBOT_USER/astra_xyz_instrumented_C7d2_20261126', f'ROOT={root}')
text=text.replace('source "$ROOT/install/local_setup.bash"','')
text=text.replace('BASE=/home/ROBOT_USER/astra_candidate_Q8v3_20261126/standalone_test',f'BASE={root}/base')
text=text.replace('02d10cc9aabb5357d1d2461b63cc2d97205f930445b7b04fa1981838c246deea',sha)
runner=root/'runner.sh'; runner.write_text(text); runner.chmod(0o755)
env=dict(os.environ,PATH=str(root/'bin')+':'+os.environ['PATH'],FIX_ROOT=str(root))
for case, sig, expected in [('normal',None,0),('error',None,32),('sigint',signal.SIGINT,31),('sigterm',signal.SIGTERM,31)]:
    run=out/case
    case_env=dict(env)
    if case == 'error': case_env['MOCK_ERROR']='1'
    p=subprocess.Popen(['bash',str(runner),'shm',str(run),'3'],env=case_env,text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
    if sig:
        for _ in range(100):
            if (run/'launch.pid').exists() or p.poll() is not None: break
            time.sleep(.05)
        if not (run/'launch.pid').exists(): raise RuntimeError(f'{case}: launch 등록 실패')
        os.kill(p.pid,sig)
    stdout,stderr=p.communicate(timeout=40)
    (out/(case+'_stdout.log')).write_text(stdout); (out/(case+'_stderr.log')).write_text(stderr)
    cleanup=(run/'cleanup_exit.txt').read_text().strip() if (run/'cleanup_exit.txt').exists() else '없음'
    print(case,'runner 종료',p.returncode,'cleanup',cleanup)
    print((run/'cleanup.log').read_text() if (run/'cleanup.log').exists() else 'cleanup 로그 없음')
    if p.returncode != expected or cleanup != '0': raise SystemExit(1)
print('임시 실행 경로',root)
