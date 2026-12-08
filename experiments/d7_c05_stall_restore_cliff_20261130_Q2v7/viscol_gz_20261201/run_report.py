#!/usr/bin/env python3
"""[Claude-05 12-01] run별 계획 지표를 한 번에 낸다(읽기만, sim). GAZEBO_RESUME_PLAN의 ①~④ 지표.
사용(시험 폴더에서): nice -n 10 python3 -s -B run_report.py <새 출력.json> <run 폴더> [...]"""
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
import lidar_match  # noqa: E402
import map_eval as M  # noqa: E402
import run_data  # noqa: E402
import stream_check as S  # noqa: E402
import tilt_check  # noqa: E402
import world_geom as W  # noqa: E402

STILL_M, STILL_RAD, STILL_S, LONG_STILL_S = 0.05, 1.0, 15.0, 60.0


def stills(gt, window):
    """맵핑 RUNNING~마지막 PAUSE의 정지 구간(stills.py와 같은 5 cm·1 rad, 15 s 이상)."""
    if gt is None or window is None:
        return None
    seg = [r for r in gt if window[0] <= r[0] <= window[1]]
    if len(seg) < 100:
        return None
    spans, j = [], 0
    for i in range(1, len(seg)):
        if math.hypot(seg[i][1] - seg[j][1], seg[i][2] - seg[j][2]) > STILL_M or \
                abs(math.atan2(math.sin(seg[i][3] - seg[j][3]), math.cos(seg[i][3] - seg[j][3]))) > STILL_RAD:
            if seg[i - 1][0] - seg[j][0] >= STILL_S:
                spans.append(seg[i - 1][0] - seg[j][0])
            j = i
    if seg[-1][0] - seg[j][0] >= STILL_S:
        spans.append(seg[-1][0] - seg[j][0])
    span = seg[-1][0] - seg[0][0]
    return {'drive_s': round(span, 1), 'still_s': round(sum(spans), 1), 'still_fraction': round(sum(spans) / span, 3),
            'long_stills': sum(1 for v in spans if v >= LONG_STILL_S), 'max_still_s': round(max(spans, default=0.0), 1)}


def rtf(run):
    try:
        v = [float(x) for x in re.findall(r'^real_time_factor: ([\d.eE+-]+)', (run / 'gz_stats.txt').read_text(errors='replace'), re.M)]
    except OSError:
        return None
    return {'median': round(statistics.median(v), 3), 'p10': round(sorted(v)[len(v) // 10], 3), 'samples': len(v)} if v else None


def report(run, repo, worlds, cache):
    run = Path(run).resolve()
    out = {'run': run.name}
    gt_pair = J.read_gt(run / 'gt.csv')
    gt = gt_pair[0]
    try:
        result = json.loads((run / 'result_automap.json').read_text())
        out['checks'] = result.get('summary')
        out['failed_checks'] = [c['name'] for c in result.get('checks', []) if c.get('status') != 'PASS']
        for c in result.get('checks', []):
            if c['name'] == 'map_grew_while_exploring' and isinstance(c.get('detail'), (dict, str)):
                m = re.search(r"known_end'?: (\d+).*?gt_distance_m'?: ([\d.]+)", str(c['detail']))
                if m:
                    out['known_end'], out['distance_m'] = int(m.group(1)), float(m.group(2))
    except (OSError, ValueError, KeyError):
        out['checks'] = 'NO_RESULT'
    try:
        env = (run / 'env.txt').read_text(errors='replace')
    except OSError:
        env = ''
    w = re.search(r'^gz_world=(\S+)', env, re.M)
    out['world'] = Path(w.group(1)).name if w else 'default'
    out['rtf'] = rtf(run)
    window = run_data.window(run)
    out['record'] = S.check_run(run, window)
    out['record'] = {'complete': out['record']['complete'],
                     'problems': {k: v['status'] for k, v in out['record']['streams'].items() if v['status'] != 'OK'}}
    status = run / 'bag_status.txt'
    out['bag'] = status.read_text().split('\n')[:-1] if status.is_file() else None
    out['tilt'] = tilt_check.check(run)
    out['lidar'] = lidar_match.match(run, repo, cache)
    boxes, why = run_data.judge_run(run)
    out['boxes'] = [{'n': n, 'status': r['status'], 'separation_m': r['separation_m']} for n, r, _ in boxes]
    out['box_reason'] = why
    try:
        world, wcache = worlds.for_run(run)
        walls = W.static_contact(gt_pair, world, W.run_origin(run), wcache)
        out['walls'] = {k: {x: v.get(x) for x in ('status', 'separation_m', 'object', 'reason')} for k, v in walls.items()}
    except ValueError as exc:
        out['walls'] = {'error': str(exc)}
    out['stills'] = stills(gt, window)
    log = run / 'central_automap.log'
    out['frontier_exhausted'] = log.is_file() and 'FRONTIER_CANDIDATES_EXHAUSTED' in log.read_text(errors='replace')
    if gt is not None:
        import numpy as np
        arr = np.array([r[:4] for r in gt])
        out['save'] = M.save_error(run, arr)
        try:
            out['trajectory'] = M.trajectory(run, arr, window)
        except (OSError, ValueError, KeyError) as exc:
            out['trajectory'] = {'status': 'NO_DATA:%s' % type(exc).__name__}
    return out


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    target = Path(argv[0])
    if target.exists():
        sys.exit('덮어쓰지 않는다: %s' % target)
    repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
    worlds, cache, results = W.Worlds(repo), {}, []
    for r in argv[1:]:
        res = report(r, repo, worlds, cache)
        results.append(res)
        s, st, walls = res.get('save') or {}, res.get('stills') or {}, res.get('walls') or {}
        print('%-26s %-22s checks %s | rtf %s | record %s | tilt %s | lidar %s %s | boxes %s | walls %s %s | still %s long %s | dist %s known %s | save %s %s %s' % (
            res['run'][:26], res['world'][:22], res.get('checks'), (res.get('rtf') or {}).get('median'),
            res['record']['complete'] or res['record']['problems'], res['tilt']['status'], res['lidar']['status'],
            res['lidar'].get('visual'), [b['status'] for b in res['boxes']], (walls.get('sim') or {}).get('status'),
            (walls.get('sim') or {}).get('object'), st.get('still_fraction'), st.get('long_stills'), res.get('distance_m'),
            res.get('known_end'), s.get('cli'), s.get('pos_err_m'), s.get('yaw_err_deg')), flush=True)
    target.write_text(json.dumps(results, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1:])
