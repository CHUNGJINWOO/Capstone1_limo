#!/usr/bin/env python3
"""A/B 두 묶음(ABBA + AB)의 판정(AB_PLAN_NAV_20261130.md §3). 읽기만. **계획과 정확히 맞는 자료가 아니면 HOLD**(fail-closed).

입력은 묶음 폴더 2개다(metrics 파일 목록이 아니다). 실행 목록은 계획(ABBA, AB)에서 만들고 폴더·batch.txt와 대조하므로, 실행을
빼거나 더하거나 순서를 바꾸면 HOLD가 된다. 각 실행 폴더에는 ab_metrics.py가 만든 metrics.json이 있어야 한다.
검사하는 것: 실행 ID·순서, 입력·설치본 해시(시작 전 고정 freeze.json), controller가 실제로 읽은 네 값, 모든 수치의 형·범위.
판정: DIRECTION_B_BETTER(종료값 0) · NOT_BETTER(1) · HOLD(2) · 예외(3). 0이 아닌 결과는 개선의 근거가 아니다.
'나은 방향'도 예비 시험의 방향일 뿐 개선 입증·안전·주행 가능의 근거가 아니다.
사용: ab_judge.py <freeze.json> <묶음1 폴더(ABBA)> <묶음2 폴더(AB)> [--out 새 파일]
"""
import hashlib
import json
import math
import statistics
import sys
from pathlib import Path

import yaml

PLAN = (('ABBA', ('A', 'B', 'B', 'A')), ('AB', ('A', 'B')))
RTF_MIN, RTF_MEDIAN_DIFF_MAX, MIN_RUNS, AREA_FLOOR = 0.70, 0.10, 3, 0.9
EXIT = {'DIRECTION_B_BETTER': 0, 'NOT_BETTER': 1, 'HOLD': 2}
# controller가 실제로 읽어야 하는 네 값. ABSENT = 그 구성에서는 매개변수가 선언되지 않아야 한다.
ABSENT = '<ABSENT>'
EXPECTED_PARAMS = {
    'A': {'progress_checker.plugin': 'nav2_controller::SimpleProgressChecker', 'progress_checker.required_movement_angle': ABSENT,
          'FollowPath.use_rotate_to_heading': False, 'FollowPath.rotate_to_heading_min_angle': 0.785},
    'B': {'progress_checker.plugin': 'nav2_controller::PoseProgressChecker', 'progress_checker.required_movement_angle': 0.5,
          'FollowPath.use_rotate_to_heading': True, 'FollowPath.rotate_to_heading_min_angle': 0.785},
}


def num(v, kind, low=None, strict_low=False):
    """bool이 아닌 유한한 수(kind 'int'|'float')이고 범위 안이면 True."""
    if isinstance(v, bool) or not isinstance(v, int if kind == 'int' else (int, float)):
        return False
    if not math.isfinite(v):
        return False
    return low is None or (v > low if strict_low else v >= low)


def read_controller_params(text: str):
    """ros2 param dump /controller_server 출력 → 네 값(없으면 ABSENT)."""
    doc = yaml.safe_load(text)
    params = doc['/controller_server']['ros__parameters']
    out = {}
    for key in EXPECTED_PARAMS['A']:
        node = params
        for part in key.split('.'):
            node = node.get(part, ABSENT) if isinstance(node, dict) else ABSENT
        out[key] = node
    return out


def parse_hashes(path: Path):
    out = {}
    for line in path.read_text().splitlines():
        digest, _, name = line.partition('  ')
        if len(digest) != 64 or not name:
            raise ValueError('bad hash line')
        key = Path(name).name if name.startswith('/') else name
        if key in out:
            raise ValueError('duplicate hash entry ' + key)
        out[key] = digest
    return out


def check_run(run: Path, stage: str, freeze: dict):
    """실행 1개 → (행, HOLD 사유 목록). 값이 없거나 틀리면 기본값으로 바꾸지 않고 사유를 남긴다."""
    bad = []
    row = {'run': '%s/%s' % (run.parent.name, run.name), 'stage': stage, 'class': 'INVALID', 'rtf': None, 'contact_status': None,
           'contact_episodes': None, 'latches': None, 'area': None, 'deaths': None}
    try:
        m = json.loads((run / 'metrics.json').read_text())
        if not isinstance(m, dict):
            raise ValueError('not an object')
    except (OSError, ValueError) as exc:
        return row, ['%s: metrics.json 없음/해석 불가 (%s)' % (row['run'], type(exc).__name__)]
    tag = row['run'] + ': '
    if m.get('run') != run.name:
        bad.append(tag + 'metrics의 run 이름 불일치')
    # 설정·해시
    try:
        got = parse_hashes(run / 'inputs.sha256')
        want = freeze['inputs'][stage]
        if got != want:
            bad.append(tag + '입력 해시가 고정값과 다름: ' + ','.join(sorted(k for k in set(got) | set(want) if got.get(k) != want.get(k)))[:200])
    except (OSError, ValueError, KeyError) as exc:
        bad.append(tag + 'inputs.sha256 없음/오류 (%s)' % type(exc).__name__)
    try:
        if hashlib.sha256((run / 'installed.sha256').read_bytes()).hexdigest() != freeze['installed_sha256_of_list']:
            bad.append(tag + '설치본 해시 목록이 고정값과 다름')
    except (OSError, KeyError) as exc:
        bad.append(tag + 'installed.sha256 없음 (%s)' % type(exc).__name__)
    try:
        actual = read_controller_params((run / 'controller_params.yaml').read_text())
        for key, expected in EXPECTED_PARAMS[stage].items():
            v = actual[key]
            same = (type(v) is type(expected) and v == expected) if not isinstance(expected, float) \
                else (num(v, 'float') and abs(v - expected) < 1e-6)
            if not same:
                bad.append(tag + 'controller 값 불일치 %s=%r (기대 %r)' % (key, v, expected))
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, AttributeError) as exc:
        bad.append(tag + 'controller 설정 기록 없음/해석 불가 (%s)' % type(exc).__name__)
    # 필드 형
    counts, died, finished, window = (m.get(k) for k in ('topic_counts', 'died_before_stop', 'run_finished', 'window'))
    if not isinstance(counts, dict) or not all(num(v, 'int', 0) for v in counts.values()):
        return row, bad + [tag + 'topic_counts 없음/형 오류']
    if not isinstance(died, list) or not all(isinstance(x, str) for x in died):
        return row, bad + [tag + 'died_before_stop 없음/형 오류(목록 없음 ≠ 빈 목록)']
    if not isinstance(finished, bool):
        return row, bad + [tag + 'run_finished 없음/형 오류']
    row['deaths'] = len(died)
    if not counts.get('/clock') or not counts.get('/stall_detector/status_json'):
        row['class'] = 'NO_DATA'
        return row, bad
    if not isinstance(window, dict) or not isinstance(window.get('complete'), bool):
        return row, bad + [tag + 'window.complete 없음/형 오류']
    row['class'] = 'FAILED' if died or not finished or not window['complete'] else 'COMPARABLE'
    contact, stall = window.get('contact'), window.get('stall')
    rtf, area = m.get('rtf'), window.get('area_m2_at_end_of_window')
    status = contact.get('status') if isinstance(contact, dict) else None
    episodes = contact.get('episodes') if isinstance(contact, dict) else None
    latches = stall.get('latch_entries') if isinstance(stall, dict) else None
    row.update(rtf=rtf if num(rtf, 'float', 0, True) else None, contact_status=status if status in ('MEASURED', 'UNCERTAIN') else None,
               contact_episodes=episodes if num(episodes, 'int', 0) else None, latches=latches if num(latches, 'int', 0) else None,
               area=area if num(area, 'float', 0) else None)
    if row['class'] == 'COMPARABLE':                              # 비교에 쓰는 값은 모두 있어야 한다
        if row['rtf'] is None:
            bad.append(tag + 'RTF 없음/비정상 %r' % (rtf,))
        if row['contact_status'] is None:
            bad.append(tag + '접촉 상태 없음/알 수 없음')
        if row['contact_status'] == 'MEASURED' and row['contact_episodes'] is None:
            bad.append(tag + '접촉 사건 수 없음/비정상 %r' % (episodes,))
        if row['latches'] is None:
            bad.append(tag + '래치 수 없음/비정상 %r' % (latches,))
        if row['area'] is None:
            bad.append(tag + '면적 없음/비정상 %r' % (area,))
    return row, bad


def check_batch(folder: Path, name: str, stages):
    """batch.txt의 순서와 실행 폴더가 계획과 정확히 같은가 → [(실행 폴더, 단계)], 사유."""
    bad, runs = [], [(folder / ('r%d_%s' % (i, s)), s) for i, s in enumerate(stages, 1)]
    try:
        head = (folder / 'batch.txt').read_text().splitlines()[0]
        words = head.split()
        listed = tuple(words[words.index(next(w for w in words if w.startswith('stages='))):words.index(
            next(w for w in words if w.startswith('dur=')))])
        listed = (listed[0].split('=', 1)[1],) + listed[1:]
        if listed != tuple(stages):
            bad.append('%s: batch.txt 순서 %s ≠ 계획 %s' % (name, ''.join(listed), ''.join(stages)))
        if 'dur=180' not in words:
            bad.append('%s: 실행 시간이 계획(180 s)과 다름' % name)
    except (OSError, IndexError, StopIteration, ValueError) as exc:
        bad.append('%s: batch.txt 없음/형식 오류 (%s)' % (name, type(exc).__name__))
    present = sorted(p.name for p in folder.iterdir() if p.is_dir()) if folder.is_dir() else []
    expected = sorted(r.name for r, _ in runs)
    if present != expected:
        bad.append('%s: 실행 폴더 %s ≠ 계획 %s' % (name, present, expected))
    return runs, bad


def judge(freeze_path, batch_dirs):
    freeze = json.loads(Path(freeze_path).read_text())
    reasons, rows = [], []
    if len(batch_dirs) != len(PLAN):
        reasons.append('묶음 %d개 ≠ 계획 %d개(첫 묶음만으로는 결론 없음, 추가 묶음·재실행은 별도 시험)' % (len(batch_dirs), len(PLAN)))
    resolved = [Path(b).resolve() for b in batch_dirs]
    if len(set(resolved)) != len(resolved):
        reasons.append('같은 묶음 폴더를 두 번 지정')
    for folder, (name, stages) in zip(resolved, PLAN):
        runs, bad = check_batch(folder, name, stages)
        reasons += bad
        for run, stage in runs:
            row, why = check_run(run, stage, freeze)
            rows.append(row)
            reasons += why
    groups = {s: [r for r in rows if r['stage'] == s] for s in 'AB'}
    comp = {s: [r for r in groups[s] if r['class'] == 'COMPARABLE'] for s in 'AB'}
    for s in 'AB':
        if len(comp[s]) < MIN_RUNS:
            reasons.append('%s 비교 가능 실행 %d < %d' % (s, len(comp[s]), MIN_RUNS))
        if any(r['contact_status'] != 'MEASURED' for r in comp[s]):
            reasons.append('%s 접촉 UNCERTAIN/없음 실행 있음' % s)
        if any(r['rtf'] is not None and r['rtf'] < RTF_MIN for r in comp[s]):
            reasons.append('%s RTF < %.2f 실행 있음' % (s, RTF_MIN))
    totals = {s: {'runs': len(groups[s]), 'comparable': len(comp[s]), 'failed': sum(r['class'] == 'FAILED' for r in groups[s]),
                  'no_data': sum(r['class'] == 'NO_DATA' for r in groups[s]), 'invalid': sum(r['class'] == 'INVALID' for r in groups[s])}
              for s in 'AB'}
    if reasons:
        return {'verdict': 'HOLD', 'reasons': reasons, 'rows': rows, 'totals': totals}
    for s in 'AB':                                                  # 여기부터 비교 가능 실행의 값은 모두 검증됨
        totals[s].update(contact_runs=sum(r['contact_episodes'] > 0 for r in comp[s]),
                         contact_episodes=sum(r['contact_episodes'] for r in comp[s]),
                         latch_runs=sum(r['latches'] > 0 for r in comp[s]), deaths=sum(r['deaths'] for r in groups[s]),
                         area_median=statistics.median(r['area'] for r in comp[s]),
                         rtf_median=statistics.median(r['rtf'] for r in comp[s]))
    if abs(totals['A']['rtf_median'] - totals['B']['rtf_median']) > RTF_MEDIAN_DIFF_MAX:
        return {'verdict': 'HOLD', 'reasons': ['RTF 중앙값 차 > %.2f' % RTF_MEDIAN_DIFF_MAX], 'rows': rows, 'totals': totals}
    worse = [k for k in ('contact_runs', 'contact_episodes', 'deaths', 'failed', 'latch_runs') if totals['B'][k] > totals['A'][k]]
    if not totals['B']['area_median'] >= AREA_FLOOR * totals['A']['area_median']:
        worse.append('area_median')
    return {'verdict': 'NOT_BETTER' if worse else 'DIRECTION_B_BETTER', 'reasons': worse, 'rows': rows, 'totals': totals,
            'note': '예비 시험(조건당 3회)의 방향일 뿐. 개선 입증·안전·주행 가능의 근거가 아니다.'}


def main(argv):
    out = None
    if '--out' in argv:
        i = argv.index('--out')
        out = Path(argv[i + 1])
        argv = argv[:i] + argv[i + 2:]
    if len(argv) < 2:
        print(json.dumps({'verdict': 'HOLD', 'reasons': ['입력 부족: freeze.json 묶음1 [묶음2]']}, ensure_ascii=False))
        return EXIT['HOLD']
    result = judge(argv[0], argv[1:])
    text = json.dumps(result, ensure_ascii=False, indent=1)
    if out is not None:
        with open(out, 'x') as f:
            f.write(text)
    print(text)
    return EXIT[result['verdict']]


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:  # noqa: BLE001 — 예상 못 한 오류는 통과가 아니다
        print(json.dumps({'verdict': 'ERROR', 'reasons': ['%s: %s' % (type(exc).__name__, exc)]}, ensure_ascii=False))
        sys.exit(3)
