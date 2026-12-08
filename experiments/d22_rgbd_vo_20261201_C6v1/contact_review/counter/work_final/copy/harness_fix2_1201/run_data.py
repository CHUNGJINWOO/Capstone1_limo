"""[Claude-05 12-01] run 폴더에서 상자 접촉 판정에 필요한 것을 읽는다(읽기만). aggregate.py와 recheck_v2.py가 함께 쓴다."""
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / 'tests/gazebo'))
import contact_judge as J  # noqa: E402


def box_plan(run):
    pre = run.parent.parent / 'console' / run.name / 'pre.txt'
    m = re.search(r'plan=(\w+)', pre.read_text(errors='replace')) if pre.is_file() else None
    return bool(m) and m.group(1) in ('obstacle', 'lowboxes')


def end_time(run):
    """주행이 끝난 시각: 맵핑 PAUSE_REQUESTED·PAUSED·STOPPED 중 가장 늦은 것(정지한 뒤까지 본다). 없으면 None."""
    try:
        events = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
    except (OSError, ValueError):
        return None
    times = [e.get('gate_t_wall') for e in events
             if e.get('type') == 'mapping' and e.get('state') in ('PAUSE_REQUESTED', 'PAUSED', 'STOPPED') and e.get('gate_t_wall')]
    return max(times) if times else None


def boxes(run):
    """(상자 목록 [(번호, xy, 반폭, 놓은 시각, 원자료 dict)], 사유). 상자 기록이 없으면 ([], 사유)."""
    try:
        data = json.loads((run / 'obstacle.json').read_text())
        if 'boxes' in data:
            return [(b['n'], b['xy'], b.get('size_m', 0.30) / 2, b['t'], b) for b in data['boxes']], None
        return [(1, data['box_map_xy'], data.get('size_m', 0.30) / 2, data['spawned_t'], data)], None
    except OSError:
        return [], 'NO_OBSTACLE_JSON'
    except (ValueError, KeyError, TypeError) as e:
        return [], 'BAD_OBSTACLE_JSON:%s' % type(e).__name__


def judge_run(run):
    """run 하나의 상자별 전체 주행 판정 [(번호, 결과, 원자료)], run 수준 사유."""
    found, why = boxes(run)
    end = end_time(run)
    gt = J.read_gt(run / 'gt.csv')
    out = []
    for n, xy, half, t0, raw in found:
        if end is None:                                   # 끝 시각을 모르면 '끝까지 있었다'고 말할 수 없다
            r = {'status': 'DATA_INVALID', 'reason': 'NO_END_TIME', 'separation_m': None, 'center_m': None, 'samples': 0}
        else:
            r = J.evaluate(gt, xy, half, t0, end)
        out.append((n, r, raw))
    return out, why
