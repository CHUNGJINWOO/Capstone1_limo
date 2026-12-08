"""[Claude-05 12-01] run 폴더에서 상자 접촉 판정에 필요한 것을 읽는다(읽기만). aggregate.py와 recheck_v2.py가 함께 쓴다."""
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path("../../d7_c05_stall_restore_cliff_20261130_Q2v7/harness_fix3_1201/tests/gazebo").resolve()))
import contact_judge as J  # noqa: E402


def box_plan(run):
    pre = run.parent.parent / 'console' / run.name / 'pre.txt'
    m = re.search(r'plan=(\w+)', pre.read_text(errors='replace')) if pre.is_file() else None
    return bool(m) and m.group(1) in ('obstacle', 'lowboxes')


def end_time(run):
    """주행이 끝난 시각. **마지막** 맵핑 상태가 PAUSED·STOPPED일 때 그 시각이다. 다시 RUNNING이 된 채(또는 정지 요청만 남긴 채) 끝난
    기록은 끝까지 보았다고 말할 수 없으므로 None(중간 PAUSE를 끝으로 쓰지 않는다)."""
    try:
        events = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
    except (OSError, ValueError):
        return None
    states = [(e.get('state'), e.get('gate_t_wall')) for e in events if e.get('type') == 'mapping']
    if not states or states[-1][0] not in ('PAUSED', 'STOPPED') or not states[-1][1]:
        return None
    return states[-1][1]


def requested_boxes(run):
    """놓기를 요청했고 **분명한 실패 회신이 없는** 상자 번호(ctl/box.<n>.request). 회신이 없거나(중단) 시간 초과·알 수 없는 회신이면
    놓였을 수 있으므로 포함한다. 'data: false'만 놓이지 않은 것으로 본다."""
    out = set()
    for req in (run / 'ctl').glob('box.*.request'):
        m = re.fullmatch(r'box\.(\d+)\.request', req.name)
        if not m:
            continue
        done = req.with_name('box.%s.done' % m.group(1))
        reply = done.read_text(errors='replace') if done.is_file() else None
        if reply is None or 'data: false' not in reply or 'data: true' in reply:
            out.add(int(m.group(1)))
    return out


def window(run):
    """기록 판정 구간 (첫 맵핑 RUNNING, 마지막 PAUSED·STOPPED) 또는 None."""
    end = end_time(run)
    if end is None:
        return None
    for line in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(line)
        if e.get('type') == 'mapping' and e.get('state') == 'RUNNING' and e.get('gate_t_wall'):
            return (e['gate_t_wall'], end) if end > e['gate_t_wall'] else None
    return None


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
    if found or box_plan(run):                            # 요청했는데 기록에 없는 상자는 조용히 빠지지 않게 한다
        for n in sorted(requested_boxes(run) - {f[0] for f in found}):
            out.append((n, {'status': 'DATA_INVALID', 'reason': 'BOX_REQUESTED_NOT_RECORDED', 'separation_m': None,
                            'center_m': None, 'samples': 0}, {}))
    return out, why
