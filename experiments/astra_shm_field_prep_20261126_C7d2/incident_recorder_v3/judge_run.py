#!/usr/bin/env python3
"""회수한 로봇 run 폴더를 노트북에서 판정한다(읽기 전용). 사용: judge_run.py <run_dir> --stage astra_only|static_record [--legacy]
--legacy: blackbox·run_done 이 없는 v1 기록에 대해 해당 항목을 평가하지 않는다(평가 안 함으로 표시, PASS 근거 아님).
판정: PASS / PASS_WITH_NOTES / FAIL. '기존 알려진 종료 오류'(cannot undeclare, static_record 의 joint_state_publisher·depth 필터 exit 1)는 NOTE 로만 센다."""
import argparse, hashlib, json, re, sys
from pathlib import Path

ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--stage', required=True, choices=['astra_only', 'static_record']); ap.add_argument('--legacy', action='store_true')
a = ap.parse_args(); R = Path(a.run)
fail, warn, note = [], [], []


def txt(n):
    p = R / n
    return p.read_text(errors='replace') if p.exists() else None


def need_zero(n, label):
    v = txt(n)
    if v is None:
        fail.append(f'{label}: {n} 없음')
    elif v.strip() != '0':
        fail.append(f'{label}: {v.strip()}')


if not R.is_dir():
    sys.exit('run 폴더 없음')
for n in ('abort.txt', 'guard_abort.txt', 'usb_oc_alert.txt'):
    if txt(n) is not None:
        fail.append(f'{n}: {txt(n).strip()[:160]}')
need_zero('cleanup_exit.txt', '정리 종료 코드')
need_zero('launch_exit.txt', 'launch 종료 코드')
cl = txt('cleanup.log')
if cl is None:
    fail.append('cleanup.log 없음')
else:
    for line in cl.splitlines():
        if '신호=KILL' in line or '잔류' in line or ('신호=TERM' in line and line.startswith(('launch ', 'bag '))):
            fail.append(f'강제 종료·잔류: {line}')
base, post = txt('baseline.txt') or '', txt('post.txt') or ''
b0 = re.search(r'boot_id=([0-9a-f-]+)', base); b1 = re.search(r'boot_id=([0-9a-f-]+)', post)
if not b0 or not b1:
    fail.append('Boot ID 확인 불가(baseline/post)')
elif b0.group(1) != b1.group(1):
    fail.append('Boot ID 변경')
if '2bc5:060e' not in post:
    fail.append('종료 후 Astra Depth USB 미확인')
left = [l for l in post.splitlines() if re.match(r'\s*\d+\s+(component_conta|depth_obstacle|astra)', l)]   # ps 의 comm 열만(감시 셸의 인자 문자열 오탐 방지)
if left:
    fail.append(f'종료 후 잔류 프로세스 {len(left)}개')
fu = txt('post_usb_fuser.txt')
if fu and fu.strip():
    fail.append(f'종료 후 USB 점유: {fu.strip()[:80]}')
launch = txt('launch.log')
if not launch:
    fail.append('launch.log 없음 또는 0 바이트')
    launch = ''
undeclare, known_died, other = 0, [], []
for line in launch.splitlines():
    if not re.search(r'\[(ERROR|FATAL)\]', line):
        continue
    if 'cannot undeclare an statically typed parameter' in line:
        undeclare += 1
    elif a.stage == 'static_record' and re.search(r'\[(joint_state_publisher|depth_obstacle_filter_node)-\d+\]: process has died .*exit code 1,', line):
        known_died.append(line)
    else:
        other.append(line)
if other:
    fail.append(f'알려지지 않은 ERROR/FATAL {len(other)}줄: {other[0][:200]}')
if undeclare:
    (note if undeclare == 27 else warn).append(f'기존 cannot undeclare 오류 {undeclare}건(이전 기준 27)')
if known_died:
    note.append(f'기존 종료 패턴(process has died exit 1) {len(known_died)}건')
if re.search(r'segmentation fault|device disconnected', launch, re.I):
    fail.append('launch.log 에 segfault/장치 단절')
if launch and not re.search(r'\[component_container-\d+\]: process has finished cleanly', launch):
    fail.append('component_container 정상 종료 줄 없음')
for n in ('kernel.log', 'kernel_live.log'):
    if re.search(r'usb.*(disconnect|reset|error|failed)|over-current|segfault', txt(n) or '', re.I):
        fail.append(f'{n}: USB/과전류/segfault 커널 메시지')
if a.stage == 'static_record':
    need_zero('measure_exit.txt', 'bag 기록 종료 코드')
    env = txt('filter_env.txt') or ''
    if 'OPENBLAS_NUM_THREADS=1' not in env.split('\n') or 'OMP_NUM_THREADS=1' not in env.split('\n'):
        fail.append('필터 OPENBLAS/OMP=1 확인 실패')
    sums = txt('bag.sha256')
    if not (R / 'bag/metadata.yaml').exists() or not sums:
        fail.append('bag 또는 bag 해시 없음')
    else:
        for l in sums.splitlines():
            h, name = l.split(None, 1); p = R / 'bag' / name.strip()
            if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest() != h:
                fail.append(f'bag 해시 불일치: {name}')
if a.legacy:
    note.append('legacy: blackbox·run_done 항목 평가 안 함')
else:
    if txt('run_done.txt') is None:
        fail.append('run_done.txt 없음(runner 가 끝까지 가지 못함)')
    bb = txt('blackbox.jsonl')
    if not bb:
        fail.append('blackbox.jsonl 없음 또는 0 바이트')
    else:
        rows, bad = [], 0
        for l in bb.splitlines():
            try:
                rows.append(json.loads(l))
            except Exception:
                bad += 1
        if bad:
            warn.append(f'blackbox 해석 불가 줄 {bad}')
        fast = [r for r in rows if r.get('event') == 'fast']
        stop = [r for r in rows if r.get('event') == 'blackbox_stop']
        if not stop or not fast:
            fail.append('blackbox 가 정상 종료하지 않음')
        if fast:
            if len({r['boot_id'] for r in fast}) != 1:
                fail.append('blackbox: Boot ID 변화')
            if not fast[-1]['astra']['astra_depth']:
                fail.append('blackbox: 마지막 표본에 Astra Depth 없음')
            gap = max(r.get('gap_s', 0) for r in fast)
            if gap > 1.0:
                warn.append(f'blackbox 최대 표본 간격 {gap} s')
        if stop and stop[-1]['oc_end'] != stop[-1]['oc_start']:
            fail.append('USB 과전류 카운터 증가')
        if any(r.get('event') == 'astra_usb_lost' for r in rows):
            fail.append('시험 중 Astra USB 소실')
        if any(r.get('event') == 'fsync_error' for r in rows):
            warn.append('fsync 오류 기록 있음')
        for r in rows:
            if r.get('event') == 'change' and r['what'] in ('hdmi', 'rapl_limits'):
                (warn if r['what'] == 'rapl_limits' else note).append(f"{r['what']} 변화(uptime {r['uptime_s']})")
        stages = {r['stage']: r['uptime_s'] for r in rows if r.get('event') == 'stage'}
        missing = [s for s in ('lib_load', 'open_device_start', 'depth_stream_started', 'all_devices_connected') if s not in stages]
        if missing:
            warn.append(f'Astra 단계 로그 누락: {missing}')
        else:
            note.append('Astra 단계(uptime s): ' + ', '.join(f'{k}={v}' for k, v in sorted(stages.items(), key=lambda x: x[1])))
verdict = 'FAIL' if fail else ('PASS_WITH_NOTES' if (warn or note) else 'PASS')
print(f'VERDICT: {verdict} (stage={a.stage}, legacy={a.legacy}, run={R.name})')
for k, v in (('FAIL', fail), ('WARN', warn), ('NOTE', note)):
    for x in v:
        print(f'  {k}: {x}')
sys.exit(1 if fail else 0)
