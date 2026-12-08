"""[Claude-06 12-03 후보] 자동 확정이 거부됐을 때 사용자에게 보일 위치 후보를 고르는 규칙(ROS 없음).

후보는 '선택지'일 뿐이다. 선택해도 확정이 아니며, 선택 뒤 새 스캔으로 다시 검증한다(verify.py).
자격 미달·너무 많음·복도 능선이면 후보를 만들지 않는다."""
import math

# 문턱은 mc1(1층) 기록에서 정하고 mc2·다른 지도로 확인한다. ratio .60은 worker MATCH_OK(그 아래는 어차피 확정 불가).
MIN_RATIO, MIN_RAY, WINDOW, MAX_N = 0.60, 0.50, 0.15, 4
RIDGE_N, RIDGE_LINE_M, RIDGE_YAW = 3, 0.25, math.radians(10)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def distinct(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y']) >= 0.5 or abs(wrap(a['yaw'] - b['yaw'])) >= math.radians(20)


def corridor(best, probes, window=WINDOW):
    """1위 자리에서 같은 방향으로 밀어도 거의 같은 만큼 맞는 자리가 한 직선 위 서로 다른 거리 RIDGE_N곳 이상이면 능선."""
    near = [p for p in probes if p['score'] >= best['score'] - window and abs(wrap(p['yaw'] - best['yaw'])) < RIDGE_YAW]
    for q in near:
        d = math.hypot(q['x'] - best['x'], q['y'] - best['y'])
        if d < 0.3:
            continue
        ux, uy = (q['x'] - best['x']) / d, (q['y'] - best['y']) / d
        seen = set()
        for p in near:
            dx, dy = p['x'] - best['x'], p['y'] - best['y']
            if abs(-uy * dx + ux * dy) < RIDGE_LINE_M and abs(ux * dx + uy * dy) >= 0.3:
                seen.add(round((ux * dx + uy * dy) / 0.25))
        if len(seen) >= RIDGE_N:
            return True
    return False


def pick(verified, probes, min_ratio=MIN_RATIO, min_ray=MIN_RAY, window=WINDOW, max_n=MAX_N):
    """verified: 점수 내림차순 가설. 반환 (이유 'OFFER'|'NONE'|'TOO_MANY'|'CORRIDOR', 후보 목록)."""
    pool = sorted(list(verified) + list(probes), key=lambda h: -h['score'])
    ok = [h for h in pool if h['ratio'] >= min_ratio and h['ray'] >= min_ray]
    if not ok:
        return 'NONE', []
    best = ok[0]
    if corridor(best, probes, window):
        return 'CORRIDOR', []
    out = []
    for h in ok:
        if h['score'] >= best['score'] - window and all(distinct(h, o) for o in out):
            out.append(h)
    if len(out) > max_n:
        return 'TOO_MANY', []
    return 'OFFER', out
