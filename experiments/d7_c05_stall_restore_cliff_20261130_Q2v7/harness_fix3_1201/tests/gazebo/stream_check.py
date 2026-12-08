"""[Claude-05 12-01] run 기록 스트림의 전체·부분 누락 검출(읽기만, ROS 없음).

[판정 구간] 맵핑 첫 RUNNING ~ 마지막 PAUSED·STOPPED(automap_gate_log의 gate_t_wall). 구간을 알 수 없으면 NO_WINDOW.
[스트림별] MISSING(파일 없음) · EMPTY · BROKEN(읽을 수 없는 줄) · LATE_START · ENDS_EARLY · GAP(구간 안의 간격 초과) · OK.
  주기 기록만 간격을 본다. 사건 기록(frontiers, gate 사건)은 있고 읽히는지만 본다 — 사건 하나가 빠진 것은 알 수 없다(한계).
[끝 상태 누락] 맵핑 로그의 꼬리가 잘리면 앞의 PAUSE가 '끝'으로 보일 수 있다. 끝 시각 뒤에 로봇이 2 cm 넘게 움직였거나 잠금 뒤
  구동 명령이 0이 아니면 MOTION_AFTER_END로 표시한다.
[문턱] 각 스트림의 평상시 주기보다 크게 잡은 값이다. 문턱을 넘지 않는 짧은 누락(표본 몇 개)은 찾지 못한다."""
import json
import math
from pathlib import Path

# 이름: (파일, 형식, 허용 간격 [s] 또는 None, 필수 여부)
STREAMS = {
    'gt': ('gt.csv', 'csv', 0.5, True),
    'locked_cmd': ('locked.csv', 'csv', 1.0, True),
    'raw_cmd': ('raw.csv', 'csv', 1.0, True),
    'odom_lidar': ('odom_lidar.csv', 'csv', 1.0, True),
    'gate_status': ('gate_status.csv', 'tsv_json', 1.0, True),
    'net_status': ('net_status.jsonl', 'jsonl_any', None, True),
    'driver_gate': ('driver_topics.jsonl', 'topic:gate', 3.0, True),
    'driver_edge': ('driver_topics.jsonl', 'topic:edge', 3.0, True),
    'driver_central': ('driver_topics.jsonl', 'topic:central', 3.0, True),
    'gate_events': ('automap_gate_log.jsonl', 'jsonl_any', None, True),
    'frontiers': ('frontiers.jsonl', 'jsonl_any', None, True),
    'central_log': ('central_automap.log', 'text', None, True),
}
AFTER_END_MOVE_M = 0.02


def _lines(path):
    """끝난 줄들(줄바꿈 없는 마지막 조각은 버리고 알린다)."""
    text = path.read_text(errors='replace')
    parts = text.split('\n')
    return parts[:-1], bool(parts[-1])


def read_stream(run, name, cache):
    """(시각 목록 또는 None, 문제 문자열 또는 None, 줄 수, 잘린 꼬리 여부)"""
    file, kind, _, _ = STREAMS[name]
    path = Path(run) / file
    if not path.is_file():
        return None, 'MISSING', 0, False
    if file not in cache:
        cache[file] = _lines(path)
    lines, tail = cache[file]
    if not lines:
        return None, 'EMPTY', 0, tail
    times = []
    try:
        if kind == 'text':
            return None, None, len(lines), tail
        if kind == 'csv':
            times = [float(l.split(',', 1)[0]) for l in lines]
        elif kind == 'tsv_json':
            for l in lines:
                t, body = l.split('\t', 1)
                json.loads(body)
                times.append(float(t))
        else:
            key = '_parsed:' + file
            if key not in cache:
                cache[key] = [json.loads(l) for l in lines]
            if kind == 'jsonl_any':
                return None, None, len(lines), tail
            topic = kind.split(':')[1]
            times = [float(j['t']) for j in cache[key] if j.get('topic') == topic]
    except (ValueError, KeyError, TypeError, AttributeError):
        return None, 'BROKEN', len(lines), tail
    if not times:
        return None, 'EMPTY', len(lines), tail
    if not all(math.isfinite(t) for t in times):
        return None, 'BROKEN', len(lines), tail
    return times, None, len(lines), tail


def judge_times(times, t0, t1, limit):
    """구간 [t0, t1]에 대한 (상태, 세부)."""
    inside = [t for t in times if t0 <= t <= t1]
    if not inside:
        return 'ENDS_EARLY' if times[-1] < t0 else 'GAP', '구간 안 기록 없음'
    before = [t for t in times if t < t0]
    after = [t for t in times if t > t1]
    if not before and inside[0] - t0 > limit:
        return 'LATE_START', '%.2f s 늦게 시작' % (inside[0] - t0)
    if not after and t1 - inside[-1] > limit:
        return 'ENDS_EARLY', '%.2f s 먼저 끝남' % (t1 - inside[-1])
    edge = ([before[-1]] if before else [t0]) + inside + ([after[0]] if after else [t1])
    ordered = sorted(edge)
    worst = max(b - a for a, b in zip(ordered, ordered[1:]))
    if worst > limit:
        return 'GAP', '최대 간격 %.2f s' % worst
    return 'OK', '최대 간격 %.2f s' % worst


def motion_after_end(run, t1, cache):
    """끝 시각 뒤의 움직임 [m]과 0이 아닌 잠금 후 명령 수. 읽을 수 없으면 None."""
    gt_path = Path(run) / 'gt.csv'
    try:
        lines = cache.get('gt.csv', None) or _lines(gt_path)
        rows = [[float(v) for v in l.split(',')[:3]] for l in lines[0]]
        later = [r for r in rows if r[0] > t1 + 1.0]
        moved = max((math.hypot(r[1] - later[0][1], r[2] - later[0][2]) for r in later), default=0.0)
        cmds = [[float(v) for v in l.split(',')[:3]] for l in _lines(Path(run) / 'locked.csv')[0]]
        commands = sum(1 for c in cmds if c[0] > t1 + 1.0 and (abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3))
    except (OSError, ValueError, IndexError):
        return None
    return {'moved_m': round(moved, 4), 'nonzero_locked_cmds': commands,
            'flag': moved > AFTER_END_MOVE_M or commands > 0}


def check_run(run, window):
    """window = (t0, t1) 또는 None. {'streams': {이름: {status, detail, lines}}, 'complete': bool, 'after_end': …}"""
    cache, streams = {}, {}
    for name, (_, _, limit, required) in STREAMS.items():
        times, problem, count, tail = read_stream(run, name, cache)
        if problem:
            status, detail = problem, ''
        elif times is None or limit is None:
            status, detail = 'OK', '있음(간격 판정 없음)'
        elif any(b < a - 0.5 for a, b in zip(times, times[1:])):
            status, detail = 'BROKEN', '시각 역행'
        elif window is None:
            status, detail = 'NO_WINDOW', ''
        else:
            status, detail = judge_times(sorted(times), window[0], window[1], limit)
        streams[name] = {'status': status, 'detail': detail, 'lines': count, 'cut_tail': tail, 'required': required}
    after = motion_after_end(run, window[1], cache) if window else None
    complete = window is not None and all(s['status'] == 'OK' for s in streams.values() if s['required']) \
        and after is not None and not after['flag']
    return {'streams': streams, 'complete': complete, 'window': window, 'after_end': after}
