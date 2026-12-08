"""[Claude-05 12-01] 상자 접촉 판정(ROS 없이 단위 시험 가능). 접촉 여부는 **참값 로봇 외곽(0.29 × 0.23 m)–상자 간격**으로만 정한다.

자료가 믿을 수 없으면 통과가 아니다: 깨진 줄, 숫자가 아닌 값, NaN·inf, 시각 역행, 표본 부족, 시작 지연, 중간 끊김, 이른 끝은
끝 시각 미지정, 표본 사이의 위치 도약은 모두 DATA_INVALID다. 가까운 구간은 표본 사이를 보간해 본다(5 mm·0.05 rad). 로봇이 상자에 접근하지 않은 것(NOT_APPROACHED)은 자료 없음과 구분하며, 회피 성공의 근거로 세지 않는다.
상태: CLEAR(통과) · NEAR(0.01 m 이하) · CONTACT(0.005 m 이하) · NOT_APPROACHED · DATA_INVALID. PASS는 CLEAR뿐이다."""
import math

CLEAR_MIN_M = 0.01      # PASS는 이 값 초과(이전과 같음)
CONTACT_M = 0.005       # 접촉 집계 문턱(보고 기준)
APPROACH_M = 0.8        # 로봇 중심–상자 중심이 이보다 가까운 표본이 있어야 '접근'
MAX_GAP_S = 5.0         # 참값 표본 간 최대 간격(지난 76 run의 최대 0.19 s)
MIN_SAMPLES = 10
MAX_STEP_M = 0.10       # 연속 표본의 최대 이동(0.15 m/s × 0.5 s보다 크게; 지난 상자 근처 최대 0.004 m)
INTERP_M, INTERP_RAD = 0.005, 0.05
ROBOT_HALF = (0.145, 0.115)


def read_gt(path):
    """gt.csv를 엄격히 읽는다. (rows, None) 또는 (None, 사유). 줄바꿈 없이 끝난 마지막 줄(기록 중)만 버린다."""
    try:
        with open(path, errors='replace') as f:
            text = f.read()
    except OSError as e:
        return None, 'NO_FILE:%s' % type(e).__name__
    lines = text.split('\n')
    lines = lines[:-1]          # 마지막 조각: 정상 파일이면 빈 문자열, 기록 중이면 끝나지 않은 줄
    rows, last = [], -math.inf
    for n, line in enumerate(lines, 1):
        try:
            v = [float(x) for x in line.split(',')]
        except ValueError:
            return None, 'BROKEN_LINE:%d' % n
        if len(v) < 4:
            return None, 'SHORT_LINE:%d' % n
        if not all(math.isfinite(x) for x in v[:4]):
            return None, 'NOT_FINITE:%d' % n
        if v[0] < last:
            return None, 'TIME_BACKWARD:%d' % n
        last = v[0]
        rows.append(v)
    return (rows, None) if rows else (None, 'EMPTY')


def separation(x, y, a, bx, by, half):
    """로봇 외곽 둘레 표본점과 축 정렬 정사각 상자 사이의 최소 거리."""
    c, s = math.cos(a), math.sin(a)
    lx, ly = ROBOT_HALF
    best = math.inf
    for i in range(81):
        t = i / 40 - 1
        for u, v in ((t * lx, ly), (t * lx, -ly), (lx, t * ly), (-lx, t * ly)):
            px, py = x + c * u - s * v, y + s * u + c * v
            best = min(best, math.hypot(max(abs(px - bx) - half, 0.0), max(abs(py - by) - half, 0.0)))
    return best


def _result(status, reason=None, sep=None, center=None, samples=0):
    return {'status': status, 'reason': reason, 'separation_m': sep, 'center_m': center, 'samples': samples}


def _between(seg):
    """가까운 표본과 그 사이 보간 자세 (x, y, yaw)."""
    for a, b in zip(seg, seg[1:]):
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        n = max(1, int(math.ceil(max(math.hypot(b[1] - a[1], b[2] - a[2]) / INTERP_M, abs(dyaw) / INTERP_RAD))))
        for i in range(n):
            f = i / n
            yield a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, a[3] + dyaw * f
    yield seg[-1][1], seg[-1][2], seg[-1][3]


def evaluate(gt, box_xy, half, t0, t1):
    """gt는 read_gt의 결과 (rows, 사유). t0~t1 구간의 상자 하나를 판정한다. 끝 시각 t1은 반드시 알아야 한다."""
    rows, problem = gt
    if rows is None:
        return _result('DATA_INVALID', problem)
    try:
        bx, by, half, t0 = float(box_xy[0]), float(box_xy[1]), float(half), float(t0)
        if t1 is None:
            return _result('DATA_INVALID', 'NO_END_TIME')
        t1 = float(t1)
    except (TypeError, ValueError, IndexError):
        return _result('DATA_INVALID', 'BAD_BOX_OR_TIME')
    if not all(math.isfinite(v) for v in (bx, by, half, t0, t1)) or half <= 0 or t1 <= t0:
        return _result('DATA_INVALID', 'BAD_BOX_OR_TIME')
    seg = [r for r in rows if t0 <= r[0] <= t1]
    if len(seg) < MIN_SAMPLES:
        return _result('DATA_INVALID', 'FEW_SAMPLES', samples=len(seg))
    if seg[0][0] - t0 > MAX_GAP_S:
        return _result('DATA_INVALID', 'LATE_START', samples=len(seg))
    gap = max(b[0] - a[0] for a, b in zip(seg, seg[1:]))
    if gap > MAX_GAP_S:
        return _result('DATA_INVALID', 'GAP:%.2f' % gap, samples=len(seg))
    if t1 - seg[-1][0] > MAX_GAP_S:
        return _result('DATA_INVALID', 'ENDS_EARLY', samples=len(seg))
    step = max(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(seg, seg[1:]))
    if step > MAX_STEP_M:
        return _result('DATA_INVALID', 'JUMP:%.3f' % step, samples=len(seg))
    center = min(math.hypot(r[1] - bx, r[2] - by) for r in seg)
    if center >= APPROACH_M:
        return _result('NOT_APPROACHED', center=center, samples=len(seg))
    # 접근 범위 안의 연속 표본(끊기면 구간을 나눈다)을 보간해 최소 간격을 구한다.
    sep, part = math.inf, []
    for r in seg + [None]:
        if r is not None and math.hypot(r[1] - bx, r[2] - by) < APPROACH_M:
            part.append(r)
        elif part:
            sep = min(sep, min(separation(x, y, a, bx, by, half) for x, y, a in _between(part)))
            part = []
    status = 'CONTACT' if sep <= CONTACT_M else 'NEAR' if sep <= CLEAR_MIN_M else 'CLEAR'
    return _result(status, sep=sep, center=center, samples=len(seg))


def check_ok(result):
    """상자 하나의 점검 통과 여부. CLEAR만 True."""
    return bool(result) and result.get('status') == 'CLEAR' and result.get('separation_m') is not None \
        and math.isfinite(result['separation_m']) and result['separation_m'] > CLEAR_MIN_M


def boxes_ok(results):
    """상자 목록 전체. 비어 있거나 하나라도 CLEAR가 아니면 False."""
    return bool(results) and all(check_ok(r) for r in results)
