#!/usr/bin/env python3
"""[Claude-04] reval_v85 Gazebo 14회의 읽기 전용 비교(시뮬). 원본 폴더에는 아무것도 쓰지 않는다(python3 -B).
① 저장 정합: cli_save/before.json의 점수, 참값(gt.csv)과 지도 자세(gate localization)의 어긋남 시계열.
② frontier: 게이트 결과(driver_topics result)의 순서, 거부가 쌓인 시점의 로봇 위치.
사용: python3 -B compare_runs.py <reval_v85 폴더>  → 표준 출력(JSON)"""
import bisect, hashlib, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
sys.path.insert(0, str(ROOT / 'candidate' / 'central'))
import map_checkpoint_core as core          # noqa: E402  (읽기 함수만 씀)
import map_resume_check as resume           # noqa: E402

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))


def jl(path):
    return [json.loads(x) for x in path.read_text().splitlines() if x.strip()] if path.is_file() else []


def analyse(run):
    out = {'run': run.name}
    pre = ROOT / 'console' / run.name / 'pre.txt'
    if pre.is_file():
        out['depth'] = int('depth=1' in pre.read_text())
    gt = [[float(v) for v in x.split(',')][:4] for x in (run / 'gt.csv').read_text().split()]
    gtt = [r[0] for r in gt]
    at = lambda t: gt[min(bisect.bisect_left(gtt, t), len(gt) - 1)]
    topics = jl(run / 'driver_topics.jsonl')
    gate = [(d['t'], d['data']) for d in topics if d['topic'] == 'gate']
    mono_off = None
    for t, g in gate:
        if g.get('t_mono') is not None:
            mono_off = t - g['t_mono'] if mono_off is None else min(mono_off, t - g['t_mono'])
    states = {}
    for e in jl(run / 'automap_gate_log.jsonl'):
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    t0 = states.get('RUNNING')
    if t0 is None:
        out['note'] = 'NOT_RUNNING'
        return out
    t1 = states.get('PAUSE_REQUESTED', gt[-1][0])
    out['mapping_s'] = round(t1 - t0)
    # ① 지도 자세(TF) − 참값
    series = []
    for t, g in gate:
        p = (g.get('localization') or {}).get('pose')
        if p and t >= t0:
            r = at(t)
            series.append((t - t0, math.hypot(p[0] - r[1], p[1] - r[2]), math.degrees(abs(wrap(p[2] - r[3]))), p, r))
    if series:
        drive = [s for s in series if s[0] <= t1 - t0]
        q = lambda v, f: sorted(v)[min(int(f * len(v)), len(v) - 1)]
        out['pose_err_m'] = {'p50': round(q([s[1] for s in drive], .5), 3), 'p90': round(q([s[1] for s in drive], .9), 3),
                             'max': round(max(s[1] for s in drive), 3), 'end': round(series[-1][1], 3)}
        out['pose_err_deg'] = {'p90': round(q([s[2] for s in drive], .9), 1), 'max': round(max(s[2] for s in drive), 1),
                               'end': round(series[-1][2], 1)}
        for name, i, lim in (('first_over_0.12m', 1, .12), ('first_over_0.30m', 1, .30), ('first_over_5deg', 2, 5), ('first_over_10deg', 2, 10)):
            hit = next((s for s in series if s[i] > lim), None)
            out[name] = None if hit is None else round(hit[0])
    # 참값 이동·회전
    seg = [r for r in gt if t0 <= r[0] <= t1]
    dist = rot = 0.0
    last = seg[0]
    for r in seg[1:]:
        if r[0] - last[0] >= 0.5:
            dist += math.hypot(r[1] - last[1], r[2] - last[2]); rot += abs(wrap(r[3] - last[3])); last = r
    out['gt_dist_m'], out['gt_rot_rad'] = round(dist, 1), round(rot, 1)
    # STALL
    stall = [g for _, g in gate if any('STALL_LATCHED' in b for b in g.get('block_reasons', []))]
    edges, prev = [], False
    for t, g in gate:
        now = any('STALL_LATCHED' in b for b in g.get('block_reasons', []))
        if now and not prev:
            edges.append(round(t - t0))
        prev = now
    out['stall_latch_at_s'] = edges
    # 저장 정합
    bf = run / 'cli_save' / 'before.json'
    if bf.is_file():
        b = json.loads(bf.read_text())
        s = b.get('scores') or {}
        out['save'] = {'weak': s.get('hit_fraction', 0) < 0.6, 'hit': s.get('hit_fraction'), 'through': s.get('through_fraction'),
                       'known': s.get('known_fraction'), 'alignment': b.get('alignment'),
                       'search_hit': (b.get('search_scores') or {}).get('hit_fraction'), 'search_diff_m': b.get('diff_m'), 'search_diff_deg': b.get('diff_deg')}
        r = at(gate[-1][0])
        tf = b['tf_pose']
        # 저장 시점 자세: 로봇이 멈춘 뒤이므로 일시정지 뒤의 참값과 비교
        p_after = at(bf.stat().st_mtime)          # before.json을 쓴 시각(STALL 일시정지가 여러 번인 실행이 있어 PAUSED 사건을 쓰지 않는다)
        out['save']['tf_minus_gt_m'] = round(math.hypot(tf[0] - p_after[1], tf[1] - p_after[2]), 3)
        out['save']['tf_minus_gt_deg'] = round(math.degrees(abs(wrap(math.radians(tf[2]) - p_after[3]))), 1)
        # 참값 자세와 넓은 창에서 같은 지도·스캔 점수
        try:
            import map_resume_verify_scan as vt
            d = run / 'cli_save'
            classes, res, origin = core.read_raster(d)
            ranges, amin, ainc, _ = vt.load_scan(d / 'scan_before.yaml')
            m = resume.Matcher(classes, res, origin[:2], ranges, amin, ainc)
            gs = m.score((p_after[1], p_after[2], p_after[3]))
            out['save']['hit_at_gt'] = round(gs['hit_fraction'], 3)
            wide = resume.AlignParams(search_xy_m=1.0, step_xy_m=0.05, search_yaw_rad=math.radians(45), step_yaw_rad=math.radians(1.5))
            mw = resume.Matcher(classes, res, origin[:2], ranges, amin, ainc, wide)
            wr = resume.check_alignment(mw, (tf[0], tf[1], math.radians(tf[2])))
            if wr.get('best_pose'):
                bp = wr['best_pose']
                out['save']['wide_hit'] = round(wr['scores']['hit_fraction'], 3)
                out['save']['wide_diff_m'] = round(math.hypot(bp[0] - tf[0], bp[1] - tf[1]), 2)
                out['save']['wide_diff_deg'] = round(math.degrees(abs(wrap(bp[2] - math.radians(tf[2])))), 1)
        except Exception as exc:                                        # 분석 실패는 기록하고 계속
            out['save']['recompute_error'] = '%s: %s' % (type(exc).__name__, exc)
    # ② frontier 결과 순서
    results = [d['data'] for d in topics if d['topic'] == 'result' and d['data']['request_id'].startswith('frontier-')]
    final = {}
    for r in results:
        if r['outcome'] not in ('VALIDATING', 'ACTIVE'):
            final[r['request_id']] = r
    order = sorted(final.values(), key=lambda r: r['t_mono'])
    seq = []
    for r in order:
        t = r['t_mono'] + mono_off
        p = at(t)
        seq.append({'s': round(t - t0), 'outcome': r['outcome'], 'code': r.get('code', ''), 'gt_xy': [round(p[1], 2), round(p[2], 2)]})
    out['frontier'] = seq
    summ = run / 'automap_summary.json'
    if summ.is_file():
        j = json.loads(summ.read_text())
        out['end_reason'] = j.get('end_reason')
    return out


print(json.dumps([analyse(r) for r in sorted((ROOT / 'runs').iterdir()) if (r / 'gt.csv').is_file()], ensure_ascii=False, indent=1))
