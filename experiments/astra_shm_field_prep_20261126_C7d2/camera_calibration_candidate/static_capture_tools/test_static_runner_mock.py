"""[static_capture v1 mock] run_static_capture_v1.sh의 고장 주입·정리 경로를 장치·ROS 없이 모의 명령으로 검증한다(센서·Base·로봇 접속 없음).
경우: normal(주입 2회 후 정상 종료) / filter_error_ok(필터 ERROR는 중단 사유 아님 — normal에 포함) / camera_error(카메라 ERROR는 중단)
      / stuck(주입 뒤 READY 미복귀 → abort 42, 정리 0) / sigint_during_stop(정지 중 SIGINT → SIGCONT 후 정상 정리, 31)"""
import hashlib, os, shutil, signal, subprocess, sys, tempfile, time
from pathlib import Path
repo = Path(sys.argv[1]).resolve(); out = Path(sys.argv[2]).resolve(); out.mkdir()
root = Path(tempfile.mkdtemp(prefix='astra_df_mock_', dir='/tmp'))
for d in ('bin', 'install/astra_camera/lib', 'tools_install', 'tools', 'config', 'ab_tools', 'base', 'depth_filter_tools_c2'): (root/d).mkdir(parents=True, exist_ok=True)
(root/'e.c').write_text('int mock_symbol(void){return 0;}\n')
lib = root/'install/astra_camera/lib/libastra_camera.so'; subprocess.run(['cc','-shared','-fPIC',str(root/'e.c'),'-o',str(lib)],check=True)
sha = hashlib.sha256(lib.read_bytes()).hexdigest()
for n in ('run_profile.sh','shm_process.sh'): shutil.copy2(repo/'tools'/n, root/'tools'/n)
shutil.copy2(repo/'depth_filter_tools_c2/guard.py', root/'depth_filter_tools_c2/guard.py')
shutil.copy2(repo/'config/fastdds_shm_large.xml', root/'config/fastdds_shm_large.xml'); shutil.copy2(repo/'ab_tools/owned_processes.sh', root/'ab_tools/owned_processes.sh')
(root/'ab_tools/read_params.py').write_text('print("{}")\n')
(root/'base/sampler.sh').write_text('#!/bin/bash\nwhile :; do sleep 1; done\n'); (root/'base/sampler.sh').chmod(0o755)
(root/'depth_filter_tools_c2/depth_filter_locked_v2.launch.py').write_text('# mock\n')
# 모의 container/filter: 같은 pgid에서 도는 별도 프로세스. filter 경로 문자열에 pgrep 패턴이 들어 있다.
(root/'component_container.py').write_text('import ctypes,signal,sys,time\nctypes.CDLL(sys.argv[2])\nopen(sys.argv[4],"w").write(str(__import__("os").getpid()))\nsignal.signal(signal.SIGINT,lambda *_:sys.exit(0))\nsignal.signal(signal.SIGTERM,lambda *_:sys.exit(0))\nwhile True: time.sleep(.1)\n')
(root/'lib/limo_depth_obstacles').mkdir(parents=True); (root/'lib/limo_depth_obstacles/depth_obstacle_filter_node').write_text('import os,signal,sys,time\nsignal.signal(signal.SIGINT,lambda *_:sys.exit(0))\nsignal.signal(signal.SIGTERM,lambda *_:sys.exit(0))\nimport time as _t\n_s=_t.time()\nwhile True:\n  if os.getenv("MOCK_FILTER_DIES") and _t.time()-_s>4: sys.exit(1)\n  if os.getenv("MOCK_SPIN"): sum(range(200000))\n  else: time.sleep(.1)\n')
(root/'mock_launch.py').write_text('''import os,subprocess,signal,sys,time
c=subprocess.Popen([sys.executable,sys.argv[1],"component_container",sys.argv[2],"",sys.argv[4]])
e=dict(os.environ)
if not os.getenv("MOCK_NO_ENV"): e.update(OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
f=subprocess.Popen([sys.executable,sys.argv[3]],env=e)
if os.getenv("MOCK_FILTER_ERROR"): print("[depth_obstacle_filter_node-5] [ERROR] [DEPTH SENSOR STALE] mock",flush=True)
if os.getenv("MOCK_CAMERA_ERROR"): time.sleep(0.5); print("[component_container-1] [ERROR] mock camera failure",flush=True)
signal.signal(signal.SIGINT,lambda *_:None); signal.signal(signal.SIGTERM,lambda *_:None)
while c.poll() is None and (f.poll() is None or os.getenv('MOCK_FILTER_DIES')): time.sleep(.1)
for p in (c,f): p.terminate()
''')
# 모의 측정: container가 정지(T)면 DEPTH_STALE, 아니면 READY. MOCK_STUCK이면 정지 뒤 영구 STALE
(root/'base/measure_filter.py').write_text('''import os,sys,time,json,subprocess
out,dur=sys.argv[1],float(sys.argv[2]); end=time.time()+(10**6 if os.environ.get('MOCK_MEASURE_HANG') else dur); stuck=False
def state(p):
    try: return open(f"/proc/{p}/stat").read().rsplit(")",1)[1].split()[0]
    except Exception: return "?"
f=open(out+"/status_events.jsonl","w")
while time.time()<end:
    try: cp=open(os.environ["FIX_ROOT"]+"/container.pid").read().strip()
    except Exception: cp=""
    s=state(cp) if cp else "?"
    if s=="T" and os.getenv("MOCK_STUCK"): stuck=True
    code="DEPTH_STALE" if (s=="T" or stuck) else "DEPTH_READY"
    f.write(json.dumps({"code":code})+"\\n"); f.flush(); time.sleep(.2)
''')
(root/'tools_install/astra_cloud_observer').write_text('#!/bin/bash\ntrap "exit 0" INT TERM\nwhile :; do sleep 1; done\n'); (root/'tools_install/astra_cloud_observer').chmod(0o755)
cmds = {'ros2': '#!/bin/bash\nif [ "$1" = pkg ]; then echo "$FIX_ROOT/install/astra_camera"; elif [ "$1" = bag ] && [ "$2" = record ]; then shift 2; while [ $# -gt 0 ]; do case "$1" in -o) O=$2; shift;; --max-duration) N=$2; shift;; esac; shift; done; mkdir -p "$O"; trap "echo x > $O/bag_0.db3; exit 0" INT TERM; [ -n "$MOCK_BAG_HANG" ] && N=100000; for i in $(seq 1 $((N*10))); do sleep 0.1; done; echo x > "$O/bag_0.db3"; echo m > "$O/metadata.yaml"; exit "${MOCK_BAG_RC:-0}"; elif [ "$1" = launch ]; then exec python3 "$FIX_ROOT/mock_launch.py" "$FIX_ROOT/component_container.py" "$FIX_ROOT/install/astra_camera/lib/libastra_camera.so" "$FIX_ROOT/lib/limo_depth_obstacles/depth_obstacle_filter_node" "$FIX_ROOT/container.pid"; else echo mock; fi\n',
 'lsusb': '#!/bin/bash\necho "Bus 003 Device 018: ID 2bc5:060e mock"\n',
 'journalctl': '#!/bin/bash\nif [[ " $* " == *" -f "* ]]; then trap "" INT; exec sleep 120; else echo mock; fi\n', 'fuser': '#!/bin/bash\nexit 1\n', 'lsof': '#!/bin/bash\nexit 0\n'}
for n,t in cmds.items(): p=root/'bin'/n; p.write_text(t); p.chmod(0o755)
text=(repo/'camera_calibration_candidate/static_capture_tools/run_static_capture_v1.sh').read_text()
for a in ('source /opt/ros/humble/setup.bash','source /home/ROBOT_USER/Capstone1_limo/robot_ws/install/setup.bash','source /home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install/setup.bash','source "$ROOT/install/local_setup.bash"'): text=text.replace(a,'')
text=text.replace('ROOT=/home/ROBOT_USER/astra_xyz_instrumented_C7d2_20261126',f'ROOT={root}').replace('BASE=/home/ROBOT_USER/astra_candidate_Q8v3_20261126/standalone_test',f'BASE={root}/base').replace('02d10cc9aabb5357d1d2461b63cc2d97205f930445b7b04fa1981838c246deea',sha)
text=text.replace('python3 "$DF/measure_filter.py"','python3 "$BASE/measure_filter.py"')
runner=root/'runner.sh'; runner.write_text(text); runner.chmod(0o755)
env=dict(os.environ,WARMUP='1',PATH=str(root/'bin')+':'+os.environ['PATH'],FIX_ROOT=str(root),INJ1_AT='2',INJ2_AT='6',INJECT='1')
cases=[('normal',{},None,0,True),('sampler_missing_at_start',{},None,48,False),('sampler_lost_midrun',{},'LOSE',48,True),('hard_deadline',{'MOCK_BAG_HANG':'1','DEADLINE_EXTRA':'3'},None,49,True),('env_missing',{'MOCK_NO_ENV':'1'},None,45,True),('guard_cpu_abort',{'MOCK_SPIN':'1','FILTER_CORES_MAX':'0.3','GRACE':'2'},None,44,True),('filter_error',{'MOCK_FILTER_ERROR':'1'},None,32,True),('sigint',{},signal.SIGINT,31,True),('bag_fail_rc1',{'MOCK_BAG_RC':'1'},None,30,True),('ssh_loss_independence',{},'SSHLOSS',0,True),('filter_lost_midrun_launch_alive',{'MOCK_FILTER_DIES':'1'},None,44,True)]
bad=0
for case,extra,sig,expected,with_sampler in cases:
    run=out/case; e=dict(env,**extra); smp=None
    if with_sampler:
        smp=subprocess.Popen(['python3','-u','-','0.5'],stdin=subprocess.PIPE,stderr=subprocess.DEVNULL); smp.stdin.write(b'import time\ntime.sleep(300)\n'); smp.stdin.close(); time.sleep(0.5)
    if sig=='SSHLOSS':   # 로봇 측 setsid 실행 후 호출 쪽(=SSH 세션) 프로세스 그룹을 SIGKILL: runner·guard 가 독립적으로 끝까지 가는가
        par=subprocess.Popen(['bash','-c',f'setsid nohup bash {runner} shm {run} 6 > {out}/ssh_loss_runner.log 2>&1 < /dev/null & sleep 30'],env=e,start_new_session=True)
        for _ in range(200):
            if (run/'guard.jsonl').exists(): break
            time.sleep(.05)
        os.killpg(par.pid,signal.SIGKILL); time.sleep(0.3)
        for _ in range(400):
            if (run/'cleanup_exit.txt').exists(): break
            time.sleep(.1)
        rc=0 if (run/'measure_exit.txt').exists() and (run/'measure_exit.txt').read_text().strip()=='0' and not (run/'abort.txt').exists() else 1
        class P: returncode=rc
        p=P(); so=se=''
    else:
        p=subprocess.Popen(['bash',str(runner),'shm',str(run),'6' if case in ('hard_deadline',) else '8'],env=e,text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
        if sig=='LOSE':
            for _ in range(400):
                if (run/'guard.jsonl').exists(): break
                time.sleep(.05)
            time.sleep(2.5); smp.kill()
        elif sig:
            for _ in range(400):
                if (run/'guard.jsonl').exists(): break
                time.sleep(.05)
            time.sleep(1.0); os.kill(p.pid,sig)
        so,se=p.communicate(timeout=90)
    (out/(case+'_stdout.log')).write_text(so); (out/(case+'_stderr.log')).write_text(se)
    if smp and smp.poll() is None: smp.kill()
    cl=(run/'cleanup_exit.txt').read_text().strip() if (run/'cleanup_exit.txt').exists() else '없음'
    info=((run/'abort.txt').read_text().strip() if (run/'abort.txt').exists() else '')
    for _ in range(100):   # runner 의 마지막 후처리(post.txt·커널 로그, 최대 약 7 s)가 끝나길 기다린 뒤 잔류를 센다
        left=[x for x in subprocess.run(['pgrep','-f',str(root)],capture_output=True,text=True).stdout.split() if x!=str(os.getpid())]
        if not left: break
        time.sleep(0.1)
    ok = p.returncode==expected and (cl=='0' or (case=='sampler_missing_at_start' and cl=='없음')) and not left
    print(case,'runner',p.returncode,'기대',expected,'cleanup',cl,'잔류',len(left),'OK' if ok else 'FAIL', '|', info[:80]); bad+=0 if ok else 1
print('임시 경로',root); sys.exit(1 if bad else 0)
