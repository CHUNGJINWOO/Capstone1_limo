#!/usr/bin/env python3
"""기준과 후보의 기존 Python 시험을 같은 조건으로 돌려 비교한다.

실행 위치: unshare -rn(빈 네트워크 공간, loopback만) 안. 원본을 건드리지 않도록 fleet_control 복사본에서 돌리고,
HOME·TMPDIR도 임시 위치로 둔다. ROS 환경은 넣지 않는다(rclpy가 필요한 시험은 SKIP_NO_ROS로 적는다).
사용: unshare -rn python3 -s -B tests/regress.py <fleet_control 복사본> <결과 json> <작업 임시 폴더>
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

fc, out, work = (Path(p).resolve() for p in sys.argv[1:4])
subprocess.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
home = work / 'home'; home.mkdir(parents=True, exist_ok=True)
env = {'PATH': '/usr/bin:/bin:/usr/local/bin', 'HOME': str(home), 'TMPDIR': str(work), 'LANG': 'C.UTF-8',
       'PYTHONDONTWRITEBYTECODE': '1',
       'PYTHONPATH': ':'.join(str(fc / p) for p in ('server', 'agent/limo_robot_agent', 'rmf_adapter', 'tests'))}
results = {}
SKIP = set(os.environ.get('D8_SKIP', '').split())     # 오래 걸려 이번 확인에서 뺀 시험(결과에 SKIP_THIS_RUN으로 남긴다)
for test in sorted((fc / 'tests').glob('test_*.py')):
    if test.stem in SKIP:
        results[test.stem] = {'status': 'SKIP_THIS_RUN', 'ran': 0, 'failed': []}
        continue
    try:
        p = subprocess.run([sys.executable, '-s', '-B', '-m', 'unittest', test.stem], cwd=fc / 'tests', env=env,
                           capture_output=True, text=True, timeout=180)
        text = p.stdout + p.stderr
        ran = re.findall(r'^Ran (\d+) tests?', text, re.M)
        counts = {k: int(v) for k, v in re.findall(r'(failures|errors|skipped)=(\d+)', text.rsplit('Ran ', 1)[-1])}
        if re.search(r"No module named '(rclpy|rcl_interfaces|std_msgs|geometry_msgs|nav_msgs|sensor_msgs|launch|action_msgs|nav2_msgs|ament_index_python|rosbag2_py|limo_msgs|builtin_interfaces|tf2_ros)", text):
            status = 'SKIP_NO_ROS'
        elif ran and ran[-1] == '0':
            status = 'NO_UNITTEST'
        elif p.returncode == 0:
            status = 'PASS'
        else:
            status = 'FAIL'
        results[test.stem] = {'status': status, 'rc': p.returncode, 'ran': int(ran[-1]) if ran else 0, **counts,
                              'failed': sorted(set(re.findall(r'^(?:ERROR|FAIL): (\S+ \([^)]*\))', text, re.M))),
                              'tail': text[-1500:] if status == 'FAIL' else ''}
    except subprocess.TimeoutExpired:
        results[test.stem] = {'status': 'TIMEOUT', 'ran': 0, 'failed': []}
    print(test.stem, results[test.stem]['status'], flush=True)
summary = {}
for r in results.values():
    summary[r['status']] = summary.get(r['status'], 0) + 1
out.write_text(json.dumps({'summary': summary, 'tests': results}, ensure_ascii=False, indent=1))
print(json.dumps(summary))
