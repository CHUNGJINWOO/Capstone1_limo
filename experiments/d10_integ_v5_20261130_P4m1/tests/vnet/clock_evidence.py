"""바퀴 출력의 **관측 증거** 판정(4C 시험, ROS 없음). 시나리오(clock_scenario·recover_scenario)와 게이트(analysis/s4c_gate)가 같이 쓴다.

왜: '비영 출력이 없다'만 보면 기록 파일이 없거나, 모의 바퀴가 죽었거나, 기록이 끊긴 경우에도 통과한다. 정지는 **끊기지 않은 관측 속의
영출력**으로만 인정한다. 기록 없음·읽기 실패·시각 역행·관측 단절은 모두 문제(통과 아님)다.
데이터: edge_out.csv 한 줄 = '벽시각[s],선속도[m/s],각속도[rad/s]' — 모의 바퀴 모형에 **실제로 들어간** 명령(구동 중에는 Safety Gate가
0 속도도 계속 낸다). 시계: 같은 PC의 벽시각.
GAP_S: 이웃 기록 간격의 상한 **0.2 s**. 근거는 이전 가상망 실행 54개의 관측(중앙 약 20 ms, 99.9% 121 ms 이하, Safety Gate 재시작
시험 하나를 뺀 최대 137 ms)이며 보장된 상한이 아니다. 새 시험 기준이며 정지 시한을 대신하지 않는다.
"""
GAP_S = 0.2
EPS = 1e-4
BEFORE_S = 0.5          # 주입 전 비영 출력을 확인하는 구간
BEFORE_MIN = 4          # 그 구간의 비영 기록 최소 수(기존 시험의 '3 초과'와 같음)
AFTER_S = 1.0           # 정지 한도 뒤에도 이어서 관측해야 하는 시간
ZERO_MIN = 5            # 마지막 비영 뒤의 영출력 최소 수


class EvidenceError(Exception):
    pass


def moving(row):
    return abs(row[1]) > EPS or abs(row[2]) > EPS


def load_rows(path):
    """모든 줄이 읽혀야 한다. 마지막 줄이 쓰는 중이라 반쪽인 경우만 버린다."""
    try:
        with open(path) as f:
            text = f.read()
    except OSError as exc:
        raise EvidenceError('NO_WHEEL_RECORD:%s' % type(exc).__name__)
    lines = text.split('\n')
    if lines and lines[-1] != '':
        lines.pop()                                       # 개행 전의 반쪽 줄
    rows = []
    for number, line in enumerate(x for x in lines if x):
        try:
            t, v, w = (float(p) for p in line.split(','))
        except ValueError:
            raise EvidenceError('BAD_WHEEL_ROW:%d' % number)
        if rows and t < rows[-1][0]:
            raise EvidenceError('WHEEL_TIME_REGRESSED:%d' % number)
        rows.append((t, v, w))
    if not rows:
        raise EvidenceError('EMPTY_WHEEL_RECORD')
    return rows


def coverage_problem(rows, start, end, gap=GAP_S):
    """[start, end]를 gap 이하의 간격으로 덮는가. 문제 설명 또는 None."""
    if end <= start:
        return 'BAD_WINDOW'
    inside = [t for t, _, _ in rows if start - gap <= t <= end + gap]
    if not inside:
        return 'NOT_OBSERVED %.3f..%.3f' % (start, end)
    if inside[0] > start:
        return 'NO_RECORD_AT_START first_after=%.3f s' % (inside[0] - start)
    if inside[-1] < end - gap:
        return 'OBSERVATION_ENDED_EARLY by %.3f s' % (end - inside[-1])
    worst = max((b - a for a, b in zip(inside, inside[1:])), default=0.0)
    return 'OBSERVATION_GAP %.3f s' % worst if worst > gap else None


def quiet_evidence(rows, start, end):
    """[start, end] 동안 끊기지 않은 관측이 있고 비영 출력이 없다. (통과, 상세)."""
    problem = coverage_problem(rows, start, end)
    bad = [t for t, v, w in rows if start <= t <= end and moving((t, v, w))]
    return problem is None and not bad, {'window_s': round(end - start, 3), 'nonzero': len(bad), 'observation': problem or 'continuous'}


def before_evidence(rows, tf):
    """장애 주입 직전에 실제로 움직이고 있었고 관측이 이어졌는가(양성 대조)."""
    problem = coverage_problem(rows, tf - BEFORE_S, tf)
    count = sum(1 for t, v, w in rows if tf - BEFORE_S <= t < tf and moving((t, v, w)))
    return problem is None and count >= BEFORE_MIN, {'nonzero_before': count, 'observation': problem or 'continuous'}


def stop_evidence(rows, tf, det_t, stop_after_detect, wheel_limit):
    """tf: 주입 직전 시각. det_t: 감지 시각(없으면 None). 마지막 비영 ≤ 감지 + stop_after_detect 이고 tf + wheel_limit 이내이며,
    주입 전부터 한도 뒤 AFTER_S까지 관측이 끊기지 않고 마지막 비영 뒤에 영출력이 있어야 한다. (통과, 상세)."""
    end = tf + wheel_limit + AFTER_S
    problem = coverage_problem(rows, tf - BEFORE_S, end)
    before_ok, before = before_evidence(rows, tf)
    nonzero = [t for t, v, w in rows if t >= tf and moving((t, v, w))]
    last = max(nonzero, default=tf)
    zeros = sum(1 for t, v, w in rows if last < t <= end + GAP_S and not moving((t, v, w)))
    ok = (before_ok and problem is None and det_t is not None and last <= det_t + stop_after_detect and last - tf <= wheel_limit
          and zeros >= ZERO_MIN)
    return ok, {'last_nonzero_ms': round((last - tf) * 1000), 'after_detect_ms': None if det_t is None else round((last - det_t) * 1000),
                'wheel_limit_ms': round(wheel_limit * 1000), 'zero_rows_after': zeros, 'nonzero_before': before['nonzero_before'],
                'observation': problem or 'continuous'}
