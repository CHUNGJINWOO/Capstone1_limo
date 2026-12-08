#!/usr/bin/env python3
"""기존 실패 시험의 원인을 가르는 진단. **임시 복사본만** 바꾸며, 여기의 PASS는 합격 판정이 아니다.

변형  V1: 후보 폴더에 없는 저장소 fleet_control/{docs,scripts,maps} 를 복사해 넣는다(배치 문제 확인).
      V2: V1 + 임시 복사본에서만 D4 이전 정책(운영자 쓰기 허용, distributed_d4=False)을 흉내 낸다(정책 변경 때문인지 확인).
사용: unshare -rn nice -n 19 python3 -s -B classify_failures.py <fleet_control 원본> <저장소 fleet_control> <이전 결과 json> <임시폴더> <결과 json>
"""
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

src, repo_fc, previous, work, out = (Path(p).resolve() for p in sys.argv[1:6])
subprocess.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
failing = [k for k, v in json.loads(previous.read_text())['tests'].items() if v['status'] == 'FAIL']
report = {'source': str(src), 'variants': {}}
for variant in ('V1', 'V2'):
    top = work / variant
    fc = top / 'fleet_control'
    shutil.copytree(src, fc, ignore=shutil.ignore_patterns('__pycache__'))
    for extra in ('docs', 'scripts', 'maps'):
        if (repo_fc / extra).is_dir() and not (fc / extra).exists():
            shutil.copytree(repo_fc / extra, fc / extra, ignore=shutil.ignore_patterns('__pycache__'), symlinks=True)
    applied = []
    if variant == 'V2':
        edits = [('server/fleet_server/http_api.py', "                if p.role != 'admin':\n                    self.close_connection = True",
                  "                if p.role not in ('admin', 'operator'):\n                    self.close_connection = True"),
                 ('server/fleet_server/__main__.py', 'distributed_d4: bool = True', 'distributed_d4: bool = False')]
        for rel, old, new in edits:
            f = fc / rel; t = f.read_text()
            applied.append({'file': rel, 'matched': t.count(old)})
            f.write_text(t.replace(old, new))
    home = top / 'home'; home.mkdir()
    env = {'PATH': '/usr/bin:/bin', 'HOME': str(home), 'TMPDIR': str(top), 'LANG': 'C.UTF-8', 'PYTHONDONTWRITEBYTECODE': '1',
           'PYTHONPATH': ':'.join(str(fc / p) for p in ('server', 'agent/limo_robot_agent', 'rmf_adapter', 'tests'))}
    results = {}
    for name in failing:
        try:
            p = subprocess.run([sys.executable, '-s', '-B', '-m', 'unittest', name], cwd=fc / 'tests', env=env,
                               capture_output=True, text=True, timeout=180)
            text = p.stdout + p.stderr
            status = 'PASS' if p.returncode == 0 else 'FAIL'
            errs = [l.strip() for l in text.splitlines() if re.match(r'^[\w.]*(Error|Exception)\b', l.strip())]
            results[name] = {'status': status, 'last_error': errs[-1][:240] if errs else '', 'tail': text[-2500:] if status == 'FAIL' else ''}
        except subprocess.TimeoutExpired:
            results[name] = {'status': 'TIMEOUT', 'last_error': '', 'tail': ''}
        print(variant, name, results[name]['status'], flush=True)
    report['variants'][variant] = {'edits': applied, 'tests': results}
out.write_text(json.dumps(report, ensure_ascii=False, indent=1))
