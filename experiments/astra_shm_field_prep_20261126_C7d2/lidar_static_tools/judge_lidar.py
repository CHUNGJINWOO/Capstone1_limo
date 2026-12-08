#!/usr/bin/env python3
"""LiDAR 단독 정적 기록 판정(읽기 전용). 사용: judge_lidar.py <run_dir> --stage lidar_only
PASS: abort.txt 없음 · run_done 0 · cleanup 0 · launch 0 · bag 메시지 /scan >= 기대(기록 시간 x 7 Hz) · bag 해시 파일 일치. 기존 알려진 종료 패턴은 NOTE.
이전 v3b 판정(judge_run.py)과 같은 의미의 종료 코드: PASS=0, FAIL=1."""
import argparse, re, subprocess, sys
from pathlib import Path
ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--stage', required=True, choices=['lidar_only']); a = ap.parse_args()
R = Path(a.run); fails, notes = [], []
def rd(n):
    p = R / n
    return p.read_text().strip() if p.exists() else None
if rd('abort.txt'): fails.append('abort.txt: ' + rd('abort.txt'))
for n in ('run_done.txt', 'cleanup_exit.txt', 'launch_exit.txt', 'measure_exit.txt'):
    if rd(n) != '0': fails.append(f'{n} = {rd(n)}')
info = rd('bag_info.txt') or ''
m = re.search(r'Topic: /scan \| Type: [^|]+\| Count: (\d+)', info); n = int(m.group(1)) if m else 0
dur = re.search(r'duration=(\d+)', rd('power_condition.txt') or ''); d = int(dur.group(1)) if dur else 10
if n < d * 7: fails.append(f'/scan 메시지 {n}건 < 기대 {d * 7}건(7 Hz 미만)')
else: notes.append(f'/scan {n}건')
sums = rd('bag.sha256')
if not sums: fails.append('bag.sha256 없음')
else:
    r = subprocess.run(['sha256sum', '-c', str(R / 'bag.sha256')], cwd=R / 'bag', capture_output=True, text=True)
    if r.returncode: fails.append('bag 해시 불일치: ' + r.stdout[-200:])
log = rd('launch.log') or ''
errs = [l for l in log.splitlines() if re.search(r'\[(ERROR|FATAL)\]', l)]
if errs: notes.append(f'launch [ERROR/FATAL] {len(errs)}건(예: {errs[0][:120]})')
for l in log.splitlines():
    if re.search(r'process has died', l): notes.append('종료 패턴: ' + l[:120])
verdict = 'FAIL' if fails else ('PASS_WITH_NOTES' if len(notes) > 1 else 'PASS')
print(f'VERDICT: {verdict} (stage={a.stage}, run={R.name})')
for x in fails: print('  FAIL:', x)
for x in notes: print('  NOTE:', x)
sys.exit(1 if fails else 0)
