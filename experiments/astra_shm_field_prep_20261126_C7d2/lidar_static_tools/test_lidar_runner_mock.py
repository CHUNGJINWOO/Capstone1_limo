#!/usr/bin/env python3
"""[lidar_static v1 mock] run_lidar_static_v1.sh 와 judge_lidar.py 를 센서·로봇 없이 모의 명령으로 검증한다.
test_v3_mock.py 의 도우미(가짜 sysfs·로봇 폴더)를 재사용하고 ros2 를 *실제 Humble 처럼* 만든다: bag record --max-duration 거부(rc 2),
SIGINT 에 종료하며 bag 파일 생성, `ros2 bag info` 가 /scan 건수를 출력, `ros2 launch ydlidar_ros2_driver ydlidar.launch.py` 는 ydlidar_ros2_driver_node 모의 프로세스를 띄운다.
사용: test_lidar_runner_mock.py <결과 폴더(새 경로)>"""
import json, os, re, signal, subprocess, sys, time, hashlib, shutil
from pathlib import Path
IV3 = Path(__file__).resolve().parent.parent / 'incident_recorder_v3'
_src = (IV3 / 'test_v3_mock.py').read_text()
sys.argv = [sys.argv[0], sys.argv[1]]
exec(compile(_src.split("\nonly = sys.argv[2:]")[0], 'test_v3_mock_helpers', 'exec'))
HERE = IV3
LIDAR = Path(__file__).resolve().parent
ROS2 = '''#!/bin/bash
FX={fx}
if [ "$1" = pkg ]; then echo "$FX/install/ydlidar"
elif [ "$1" = bag ] && [ "$2" = info ]; then d=$3; echo "Files: bag_0.db3"; echo "Messages: 80"; echo "Topic information: Topic: /scan | Type: sensor_msgs/msg/LaserScan | Count: ${{MOCK_SCAN_COUNT:-80}} | Serialization Format: cdr"; echo "                   Topic: /tf_static | Type: tf2_msgs/msg/TFMessage | Count: 0 | Serialization Format: cdr"
elif [ "$1" = bag ] && [ "$2" = record ]; then shift 2; for a in "$@"; do [ "$a" = --max-duration ] && {{ echo "ros2: error: unrecognized arguments: --max-duration" >&2; exit 2; }}; done
  while [ $# -gt 0 ]; do [ "$1" = -o ] && {{ O=$2; shift; }}; shift; done; mkdir -p "$O"
  trap 'echo mockdata > "$O/bag_0.db3"; echo meta > "$O/metadata.yaml"; exit 0' INT TERM
  if [ -n "$MOCK_BAG_HANG" ]; then trap '' INT; fi
  while :; do sleep 0.1; done
elif [ "$1" = launch ]; then exec python3 "$FX/mock_ydlidar_launch.py" "$FX"
else echo mock; fi
'''
LAUNCH = '''import os, subprocess, signal, sys, time
fx = sys.argv[1]; stop = []
signal.signal(signal.SIGINT, lambda *_: stop.append(1)); signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
n = subprocess.Popen([sys.executable, "-c", "import signal,sys,time\\nsignal.signal(signal.SIGINT,lambda *_:sys.exit(0))\\nsignal.signal(signal.SIGTERM,lambda *_:sys.exit(0))\\nt=time.time()\\nwhile True:\\n  time.sleep(.1)\\n  import os\\n  if os.getenv('MOCK_LIDAR_DIES') and time.time()-t>6: sys.exit(1)", "ydlidar_ros2_driver_node"])
print("[INFO] [ydlidar_ros2_driver_node]: mock lidar started", flush=True)
while not stop and n.poll() is None: time.sleep(.05)
n.terminate(); n.wait()
print("[INFO] [launch]: process has finished cleanly", flush=True)
'''


def make_lidar_robot(name, m, with_lidar_usb=True):
    fx, b = make_robot(name, m)
    w(b / 'ros2', ROS2.format(fx=fx), True); w(fx / 'mock_ydlidar_launch.py', LAUNCH)
    w(b / 'lsusb', '#!/bin/bash\n' + ('echo "Bus 003 Device 009: ID 10c4:ea60 mock"\n' if with_lidar_usb else '') + 'echo "Bus 003 Device 003: ID 0484:5750 mock"\n', True)
    w(fx / 'ydlidar_dev', 'x\n')
    text = (LIDAR / 'run_lidar_static_v1.sh').read_text()
    for a_ in ('source /opt/ros/humble/setup.bash\n', 'source /home/ROBOT_USER/Capstone1_limo/robot_ws/install/setup.bash\n', 'source /home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install/setup.bash\n', 'source "$ROOT/install/local_setup.bash"\n'):
        assert a_ in text; text = text.replace(a_, '')
    for key in ('ROOT=', 'BASE='):
        old = next(l for l in text.splitlines() if l.startswith(key))
        new = f'ROOT={fx}' if key == 'ROOT=' else f'BASE={fx}/base'; text = text.replace(old, new)
    lib = fx / 'install/astra_camera/lib/libastra_camera.so'
    assert 'sha256sum "$ROOT/install/astra_camera/lib/libastra_camera.so" "$XML"' in text   # baseline 기록용(검사 아님)
    t = fx / 'lidar_static_20261127'; w(t / 'run_lidar_static_v1.sh', text, True)
    for n in ('blackbox_v1.py', 'remote_sampler_v3.py'):
        shutil.copy2(IV3 / n, t / n)
    return fx, b, t


def renv2(m, b, fx, **extra):
    return renv(m, b, YDLIDAR_DEV=str(fx / 'ydlidar_dev'), **extra)


def go(case, expect, extra=None, secs=4, sampler=True, usb=True, action=None, judge=None, chg=True):
    m = ROOT / 'sL'; make_sysfs(m); fx, b, t = make_lidar_robot('robot_' + case, m, usb); run = OUT / case
    env = renv2(m, b, fx, **(extra or {}))
    if not chg: env.pop('CHARGER_DISCONNECTED', None)
    smp = None
    if sampler:
        smp = subprocess.Popen(['python3', '-u', '-', '0.5'], stdin=subprocess.PIPE); smp.stdin.write(b'import time\ntime.sleep(200)\n'); smp.stdin.close(); time.sleep(0.4)
    p = subprocess.Popen(['bash', str(t / 'run_lidar_static_v1.sh'), 'shm', str(run), str(secs), case], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
    if action == 'SIGINT':
        wait_for(lambda: (run / 'guard.jsonl').exists(), 30); time.sleep(1.5); os.kill(p.pid, signal.SIGINT)
    so, se = p.communicate(timeout=120)
    if smp and smp.poll() is None: smp.kill()
    ok = wait_for(lambda: not procs_with(str(fx)) and not procs_with(str(run)), 30)
    cl = (run / 'cleanup_exit.txt').read_text().strip() if (run / 'cleanup_exit.txt').exists() else 'none'
    ab = (run / 'abort.txt').read_text().strip()[:70] if (run / 'abort.txt').exists() else ''
    check(f'lidar[{case}]: rc {p.returncode} == {expect}', p.returncode == expect or (case == 'lidar_dies_midrun' and p.returncode in (32, 44)), (p.returncode, se[-300:], ab))
    check(f'lidar[{case}]: 잔류 0·cleanup', ok and (cl == '0' or cl == 'none' and expect in (48, 51, 22, 21)), (cl, procs_with(str(fx))))
    if judge is not None:
        r = subprocess.run([sys.executable, str(LIDAR / 'judge_lidar.py'), str(run), '--stage', 'lidar_only'], capture_output=True, text=True, env=dict(os.environ, MOCK_SCAN_COUNT=extra.get('MOCK_SCAN_COUNT', '80') if extra else '80'))
        check(f'lidar[{case}]: judge rc {judge}', r.returncode == judge, r.stdout[-300:])
        (OUT / f'{case}_verdict.txt').write_text(r.stdout)
    return run


if __name__ == '__main__':
    run = go('normal', 0, judge=0)
    check('normal: bag.sha256·scene_label·guard_target 기록', all((run / n).exists() for n in ('bag.sha256', 'scene_label.txt', 'guard_target.txt', 'bag_info.txt', 'run_done.txt')))
    check('normal: ydlidar 노드를 guard 대상으로', 'guard_target=' in (run / 'guard_target.txt').read_text() and 'ydlidar' in (run / 'process_maps.txt').read_text() + (run / 'launch.log').read_text())
    go('sampler_missing', 48, sampler=False)
    go('charger_flag_missing', 51, chg=False)
    go('lidar_usb_absent', 22, usb=False)
    go('lidar_dies_midrun', 44,  # 시작 구간 검사(32) 또는 guard(44) 어느 쪽이 먼저 잡아도 안전 중단
        extra={'MOCK_LIDAR_DIES': '1'}, secs=12)
    go('bag_hang', 49, extra={'MOCK_BAG_HANG': '1', 'DEADLINE_EXTRA': '4'}, secs=3)
    go('sigint', 31, action='SIGINT', secs=20)
    go('scan_too_few', 0, extra={'MOCK_SCAN_COUNT': '5'}, judge=1)
    bad = [n for n, ok in RESULTS if not ok]
    print(f'합계 {len(RESULTS)}건 중 FAIL {len(bad)}건', bad); sys.exit(1 if bad else 0)
