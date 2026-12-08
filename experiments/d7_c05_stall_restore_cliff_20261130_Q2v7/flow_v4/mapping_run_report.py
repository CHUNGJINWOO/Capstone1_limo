#!/usr/bin/env python3
"""V4 Gazebo '맵핑 → 정지 → 저장' 실행 1회의 사후 정리(읽기만, 2026-11-30 Claude-05). 제품·시험 코드가 아니다.

네 단계를 나눠 적는다: (1) 맵핑 시작 (2) 탐색·이동 (3) 정지 요청 뒤 정지 확인 (4) 지도·체크포인트 저장.
[데이터 흐름] runs/<id>/ 의 result_map.json(드라이버 판정) + map_gate_log.jsonl(게이트 사건, 단조 시각) + locked.csv(Safety Gate
  출력 속도, 벽시각) + gt.csv(Gazebo 참값 위치, 벽시각) + gate_status.csv(STALL 상태) + maps/·ckpt/ 파일.
  단조↔벽시각 차는 분석 시점에 한 번 잰다(같은 부팅, 큰 시각 보정이 없다는 가정).
[단위·좌표] 위치 m(world), 속도 m/s·rad/s, 시각 s. 정지 뒤 판정: 속도 절댓값 > 0.001 또는 참값 이동 > 0.02 m.
드라이버 판정과 별개로 '정지 확인 시각부터 다음 재개(또는 끝)까지' 전체 구간을 다시 센다.
사용: mapping_run_report.py <runs/<id> 폴더> [--checkpoint-expected]
"""
import hashlib
import json
import math
import sys
import time
from pathlib import Path

SPEED_EPS, MOVE_TOL_M = 1e-3, 0.02
STAGES = {
    '1_맵핑_시작': ('gazebo_gt_and_gate_observed', 'no_motion_before_arm', 'operator_goal_via_edge_succeeded', 'mapping_start_running'),
    '2_탐색_이동': ('frontier_goals_through_gate', 'map_grew_while_exploring', 'resume_running', 'moves_again_after_resume'),
    '3_정지_확인': ('pause_request_then_paused_with_stationary_evidence', 'no_motion_while_paused', 'stop_stopped',
                 'no_motion_after_stop'),
    '4_저장': ('save_while_paused_ok', 'save_does_not_overwrite', 'save_rejected_while_running', 'save_policy_matches_mapping_state',
             'save_final_ok'),
}
REQUIRED = {'1_맵핑_시작': ('mapping_start_running',), '2_탐색_이동': ('map_grew_while_exploring',),
            '3_정지_확인': ('pause_request_then_paused_with_stationary_evidence', 'no_motion_while_paused', 'stop_stopped',
                         'no_motion_after_stop'), '4_저장': ('save_final_ok',)}


def read_csv(path):
    out = []
    try:
        for line in path.read_text().splitlines():
            try:
                out.append([float(v) for v in line.split(',')])
            except ValueError:
                pass
    except OSError:
        pass
    return out


def stop_windows(events, end):
    """게이트 사건 → [(상태, 시작 t_mono, 끝 t_mono)]: PAUSED/STOPPED가 확인된 때부터 다음 RUNNING(또는 끝)까지."""
    out, open_ = [], None
    for e in events:
        if e.get('type') != 'mapping':
            continue
        if e.get('state') in ('PAUSED', 'STOPPED'):
            if open_ and open_[0] != e['state']:
                out.append((open_[0], open_[1], e['t_mono']))
                open_ = None
            open_ = open_ or (e['state'], e['t_mono'])
        elif e.get('state') == 'RUNNING' and open_:
            out.append((open_[0], open_[1], e['t_mono']))
            open_ = None
    if open_:
        out.append((open_[0], open_[1], end))
    return out


def pgm_cells(path):
    raw = path.read_bytes()
    parts = raw.split(b'\n', 4 if raw.split(b'\n', 2)[1].startswith(b'#') else 3)
    body = parts[-1]
    return {'occupied': sum(1 for v in body if v < 90), 'free': sum(1 for v in body if v > 250), 'total': len(body)}


def exploration(run, events):
    """frontier 요청별 마지막 판정 수와 지도 증가·참값 이동(드라이버의 탐색 표본)."""
    final = {}
    for e in events:
        rid = str(e.get('request_id', ''))
        if rid.startswith('frontier-') and e.get('outcome'):
            final[rid] = e['outcome'] + (':' + e['code'] if e.get('code') else '')
    out = {'frontier_requests': len(final), 'final_outcomes': {k: list(final.values()).count(k) for k in sorted(set(final.values()))}}
    try:
        s = json.loads((run / 'explore_samples.json').read_text())
        out.update(known_cells_start=s[0][1], known_cells_end=s[-1][1], gt_distance_m=s[-1][2])
    except (OSError, ValueError, IndexError):
        out['samples'] = 'UNKNOWN'
    return out


def resume_reuse(run, events):
    """일시정지 전에 ACTIVE였던 요청 ID가 재개 뒤 다시 ACTIVE가 됐는가. 목표 좌표가 가까운지는 참고로만 적는다."""
    states = [(e['t_mono'], e.get('state')) for e in events if e.get('type') == 'mapping']
    pause = next((t for t, s in states if s == 'PAUSE_REQUESTED'), None)
    resume = next((t for t, s in states if s == 'RUNNING' and pause is not None and t > pause), None)
    if resume is None:
        return {'status': 'NOT_OBSERVED'}
    act = lambda cond: [e['request_id'] for e in events if e.get('outcome') == 'ACTIVE' and cond(e['t_mono'])]
    before, after = act(lambda t: t < pause), act(lambda t: t >= resume)
    targets = {}
    try:
        for line in (run / 'driver_topics.jsonl').read_text().splitlines():
            d = json.loads(line)
            a = d.get('topic') == 'gate' and d['data'].get('active')
            if a:
                targets[a['request_id']] = a['target']
    except (OSError, ValueError, KeyError):
        pass
    reused = sorted(set(before) & set(after))
    return {'status': 'REUSED_ID' if reused else 'NO_ID_REUSE', 'reused': reused, 'active_before_pause': len(before),
            'active_after_resume': len(after), 'last_target_before': targets.get(before[-1]) if before else None,
            'first_target_after': targets.get(after[0]) if after else None}


def first_stall(run, gt):
    """첫 STALL_LATCHED 표본과 그때의 참값 위치(없으면 None). 원인 판정은 하지 않는다."""
    try:
        for line in (run / 'gate_status.csv').read_text().splitlines():
            t, js = line.split('\t', 1)
            d = json.loads(js)
            if d.get('state') == 'STALL_LATCHED':
                pose = min(gt, key=lambda r: abs(r[0] - float(t)))[1:4] if gt else None
                keys = ('sim_time', 'cmd_vx_in', 'cmd_vx_out', 'wheel_vx', 'lidar_speed', 'min_front_scan_m', 'icp_inliers')
                return {'wall': float(t), 'gt_pose': pose, 'sample': {k: d.get(k) for k in keys}}
    except (OSError, ValueError):
        return 'UNKNOWN'
    return None


def check_checkpoint(mpath):
    """확정본 1개: schema /2, Anchor가 manifest와 일치, 네 파일의 크기·SHA-256 일치. 지도 내용·복구 가능성은 판단하지 않는다."""
    bad, d = [], mpath.parent
    out = {'dir': d.name, 'bad': bad}
    try:
        raw = mpath.read_bytes()
        m = json.loads(raw)
        if m.get('schema') != 'limo.map_checkpoint/2' or m.get('status') != 'CONFIRMED':
            bad.append('SCHEMA_OR_STATUS')
        for key, rec in m['files'].items():
            f = d / rec['name']
            if not f.is_file() or f.stat().st_size != rec['size'] or hashlib.sha256(f.read_bytes()).hexdigest() != rec['sha256']:
                bad.append('FILE_MISMATCH:' + key)
        if len(m['files']) != 4:
            bad.append('FILE_COUNT')
        out.update(consistency=m.get('consistency', {}).get('level'), duration_s=m.get('times', {}).get('duration_s'),
                   graph_available=(m.get('pose_graph_observed') or {}).get('available'),
                   graph_reason=(m.get('pose_graph_observed') or {}).get('reason'),
                   yaml_origin_error_m=m.get('integrity', {}).get('yaml_origin_error_m'))
        a = json.loads((d.parent / 'anchors' / (d.name + '.json')).read_text())
        if a.get('manifest_sha256') != hashlib.sha256(raw).hexdigest() or a.get('manifest_bytes') != len(raw):
            bad.append('ANCHOR_MISMATCH')
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        bad.append('UNREADABLE:%s' % type(exc).__name__)
    return out


def main(argv):
    run = Path(argv[1])
    ckpt_expected = '--checkpoint-expected' in argv
    offset = time.time() - time.monotonic()
    report = {'run': run.name, 'stages': {}, 'safety': {}, 'problems': []}
    try:
        checks = {}
        for c in json.loads((run / 'result_map.json').read_text())['checks']:
            checks.setdefault(c.get('name'), []).append(c['status'])
    except (OSError, ValueError, KeyError) as exc:
        checks = None
        report['problems'].append('result_map.json 없음/해석 불가 (%s)' % type(exc).__name__)
    for stage, names in STAGES.items():
        got = {n: (checks or {}).get(n) for n in names}
        failed = [n for n, v in got.items() if v and 'FAIL' in v]
        missing = [n for n in REQUIRED[stage] if not got.get(n)]
        report['stages'][stage] = {'status': 'FAIL' if failed else ('NOT_OBSERVED' if missing or checks is None else 'PASS'),
                                   'failed': failed, 'missing_required': missing}
    other = [n for n, v in (checks or {}).items() if 'FAIL' in v and not any(n in s for s in STAGES.values())]
    if other:
        report['problems'].append('단계 밖 FAIL: %s' % other)

    events = []
    try:
        events = [json.loads(l) for l in (run / 'map_gate_log.jsonl').read_text().splitlines() if l.strip()]
    except (OSError, ValueError) as exc:
        report['problems'].append('게이트 기록 없음 (%s)' % type(exc).__name__)
    cmd, gt = read_csv(run / 'locked.csv'), read_csv(run / 'gt.csv')
    end_mono = max([r[0] for r in cmd[-1:] + gt[-1:]] or [time.time()]) - offset
    windows = []
    for state, a, b in stop_windows(events, end_mono):
        wa, wb = a + offset, b + offset
        c = [r for r in cmd if wa <= r[0] < wb]
        p = [r for r in gt if wa <= r[0] < wb]
        nonzero = sum(abs(r[1]) > SPEED_EPS or abs(r[2]) > SPEED_EPS for r in c)
        move = max((math.hypot(r[1] - p[0][1], r[2] - p[0][2]) for r in p), default=None)
        windows.append({'state': state, 'seconds': round(b - a, 1), 'cmd_samples': len(c), 'nonzero_cmd': nonzero,
                        'gt_samples': len(p), 'gt_max_move_m': None if move is None else round(move, 4),
                        'status': 'UNKNOWN' if not c or move is None else ('VIOLATION' if nonzero or move > MOVE_TOL_M else 'STILL')})
    report['safety']['stop_windows'] = windows
    if not any(w['state'] == 'STOPPED' for w in windows):
        report['problems'].append('STOPPED 확인 구간 없음')
    if any(w['status'] == 'UNKNOWN' for w in windows):
        report['problems'].append('정지 구간 관측 없음(속도·참값 표본 0 또는 시각 정렬 실패)')
    states = []
    try:
        for line in (run / 'gate_status.csv').read_text().splitlines():
            t, js = line.split('\t', 1)
            states.append((float(t), json.loads(js).get('state')))
    except (OSError, ValueError):
        report['problems'].append('Safety Gate 상태 기록 해석 불가')
    report['safety']['stall_latched_samples'] = sum(s == 'STALL_LATCHED' for _, s in states)
    report['safety']['gate_state_samples'] = {s: sum(x == s for _, x in states) for s in sorted({x for _, x in states}, key=str)}

    save = {}
    pgm = run / 'maps' / 'd5_final_map.pgm'
    if pgm.is_file():
        save['final_map_cells'] = pgm_cells(pgm)
    else:
        report['problems'].append('최종 지도 파일 없음')
    save['saved_map_json'] = (run / 'saved_map.json').is_file()
    if ckpt_expected:
        manifests = sorted((run / 'ckpt').glob('*/ckpt_*/manifest.json'))
        confirmed = [m for m in manifests if not m.parent.name.endswith('.staging')]
        status = None
        try:
            status = json.loads((run / 'ckpt' / 'STATUS.json').read_text())
        except (OSError, ValueError):
            pass
        items = [check_checkpoint(m) for m in confirmed]
        save['checkpoint'] = {'confirmed': len(confirmed), 'last_status': status, 'items': items,
                              'staging_left': sorted(str(p.relative_to(run)) for p in (run / 'ckpt').glob('*/*.staging')),
                              'bytes_total': sum(f.stat().st_size for f in (run / 'ckpt').rglob('*') if f.is_file())}
        if not confirmed or (status or {}).get('status') == 'FAILED' or any(i['bad'] for i in items):
            report['problems'].append('체크포인트 실패')
    else:
        save['checkpoint'] = 'NOT_RUN'
    report['save'] = save
    if report['safety']['stall_latched_samples']:
        report['problems'].append('STALL 래치 관측')
    cells = save.get('final_map_cells')
    if cells and (cells['occupied'] == 0 or cells['free'] == 0):
        report['problems'].append('빈 지도')
    violation = [w for w in windows if w['status'] == 'VIOLATION']
    report['safety']['core_safety_issue'] = bool(violation)
    ok = (not report['problems'] and not violation and all(s['status'] == 'PASS' for s in report['stages'].values())
          and all(w['status'] == 'STILL' for w in windows))
    report['overall'] = 'PASS' if ok else 'FAIL'
    report['exploration'] = exploration(run, events)
    report['resume'] = resume_reuse(run, events)
    report['stall_first'] = first_stall(run, gt)
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
