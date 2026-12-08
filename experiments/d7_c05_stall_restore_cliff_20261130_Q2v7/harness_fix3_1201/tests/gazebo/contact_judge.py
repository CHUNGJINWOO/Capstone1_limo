"""[Claude-05 12-01] 상자 접촉 판정(ROS 없이 단위 시험 가능). 접촉 여부는 **참값 로봇 외형–상자 간격**으로만 정한다.

[외형] geom2d.OUTLINES의 두 가지(sim = 모의 충돌 형상, real = 저장소 모델의 실차 크기 투영)를 각각 판정한다.
  전체 상태는 둘 중 **나쁜 쪽**이다. PASS는 둘 다 CLEAR일 때뿐이다.
[기록 공백의 한계] 두 표본 사이의 참값은 모른다. 외형의 어떤 점도 초당 (V_BOUND + 모서리 반지름 × W_BOUND)보다 빠르게
  움직이지 않는다고 두면, 간격 dt인 두 표본 사이의 간격은 (두 끝의 작은 값 − 그 속도 × dt/2)보다 작아질 수 없다. 이 하한이
  문턱 이하면 접촉이 보이지 않아도 통과가 아니다(UNCERTAIN_GAP). V_BOUND·W_BOUND는 지난 123 run 참값의 최대
  (0.23 m/s, 0.91 rad/s)보다 크게 잡은 **가정**이며, 공백 안의 속도를 확인한 값은 아니다.
[자료] 깨진 줄, 숫자가 아닌 값, NaN·inf, 시각 역행, 표본 부족, 시작 지연, 중간 끊김, 이른 끝, 끝 시각 미지정, 표본 사이의 위치
  도약은 모두 DATA_INVALID다. 로봇이 접근하지 않은 것(NOT_APPROACHED)은 자료 없음과 구분하며 회피 성공의 근거로 세지 않는다.
상태: CLEAR(통과) · UNCERTAIN_GAP(공백 때문에 단정 불가) · NEAR(0.01 m 이하) · CONTACT(0.005 m 이하) · NOT_APPROACHED · DATA_INVALID."""
import math

from geom2d import OUTLINES, box_separation, corner_radius

CLEAR_MIN_M = 0.01      # PASS는 이 값 초과(이전과 같음)
CONTACT_M = 0.005       # 접촉 집계 문턱(보고 기준, 이전과 같음)
APPROACH_M = 0.8        # 로봇 중심–상자 중심이 이보다 가까운 표본이 있어야 '접근'
MAX_GAP_S = 0.5         # 참값 표본 간 최대 간격
MIN_SAMPLES = 10
MAX_STEP_M = 0.10       # 연속 표본의 최대 이동
INTERP_M, INTERP_RAD = 0.005, 0.05
V_BOUND, W_BOUND = 0.25, 1.0    # [m/s], [rad/s] 표본 사이의 속도 상한 가정
STILL_M, STILL_RAD, STILL_DT_S = 0.0005, 0.001, 0.05   # 앞뒤 자세가 같으면 그 사이도 서 있었다고 보고 공백을 이 길이로만 센다
SEVERITY = {'DATA_INVALID': 5, 'CONTACT': 4, 'NEAR': 3, 'UNCERTAIN_GAP': 2, 'CLEAR': 1, 'NOT_APPROACHED': 0}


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


def _result(status, reason=None, sep=None, center=None, samples=0, **more):
    return dict({'status': status, 'reason': reason, 'separation_m': sep, 'center_m': center, 'samples': samples}, **more)


def unseen_s(a, b):
    """두 표본 사이에서 '모르는 시간' [s]. 앞뒤 자세가 사실상 같으면(시작 직후의 약 1 s 기록 공백이 그렇다) 움직였다가 정확히
    제자리로 돌아오지는 않았다고 **가정**해 STILL_DT_S까지만 센다."""
    dt = b[0] - a[0]
    dyaw = abs(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])))
    if math.hypot(b[1] - a[1], b[2] - a[2]) <= STILL_M and dyaw <= STILL_RAD:
        return min(dt, STILL_DT_S)
    return dt


def _between(a, b):
    """두 표본 a→b의 보간 자세 (x, y, yaw), b는 빼고."""
    dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    n = max(1, int(math.ceil(max(math.hypot(b[1] - a[1], b[2] - a[2]) / INTERP_M, abs(dyaw) / INTERP_RAD))))
    for i in range(n):
        f = i / n
        yield a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, a[3] + dyaw * f


def _judge_outline(seg, bx, by, half, outline):
    """외형 하나: (상태, 표본·보간 최소 간격, 공백을 고려한 하한)."""
    rate = V_BOUND + corner_radius(outline) * W_BOUND
    sep = floor = math.inf
    previous = None                                           # 직전 표본 (행, 간격)
    for r in seg:
        if math.hypot(r[1] - bx, r[2] - by) >= APPROACH_M:
            previous = None
            continue
        here = box_separation(r[1], r[2], r[3], bx, by, half, outline)
        sep = min(sep, here)
        floor = min(floor, here)
        if previous is not None:
            a, before = previous
            floor = min(floor, max(0.0, min(before, here) - rate * unseen_s(a, r) / 2))
            if min(before, here) < 0.05:                      # 가까울 때만 보간해 접촉을 더 찾는다
                for x, y, yaw in _between(a, r):
                    sep = min(sep, box_separation(x, y, yaw, bx, by, half, outline))
        previous = (r, here)
    floor = min(floor, sep)
    status = 'CONTACT' if sep <= CONTACT_M else 'NEAR' if sep <= CLEAR_MIN_M else \
        'UNCERTAIN_GAP' if floor <= CLEAR_MIN_M else 'CLEAR'
    return {'status': status, 'separation_m': sep, 'lower_bound_m': floor}


def evaluate(gt, box_xy, half, t0, t1):
    """gt는 read_gt의 결과 (rows, 사유). t0~t1 구간의 상자 하나를 판정한다. 끝 시각 t1은 반드시 알아야 한다.
    반환의 separation_m은 두 외형 가운데 작은 값, outlines에 외형별 결과가 있다."""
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
        return _result('NOT_APPROACHED', center=center, samples=len(seg), outlines={})
    per = {name: _judge_outline(seg, bx, by, half, outline) for name, outline in OUTLINES.items()}
    status = max((v['status'] for v in per.values()), key=SEVERITY.get)
    return _result(status, sep=min(v['separation_m'] for v in per.values()), center=center, samples=len(seg), outlines=per,
                   max_gap_s=gap)


def check_ok(result):
    """상자 하나의 점검 통과 여부. 두 외형 모두 CLEAR일 때만 True."""
    if not result or result.get('status') != 'CLEAR':
        return False
    per = result.get('outlines') or {}
    sep = result.get('separation_m')
    return set(per) == set(OUTLINES) and all(v.get('status') == 'CLEAR' for v in per.values()) \
        and sep is not None and math.isfinite(sep) and sep > CLEAR_MIN_M


def boxes_ok(results):
    """상자 목록 전체. 비어 있거나 하나라도 CLEAR가 아니면 False."""
    return bool(results) and all(check_ok(r) for r in results)
