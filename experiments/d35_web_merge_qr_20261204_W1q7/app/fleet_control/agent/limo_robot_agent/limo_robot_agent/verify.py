"""[Claude-06 12-03 후보] 정지 스캔으로 '자동 초기 위치 판정'과 '초기 위치 설정 뒤 재검증'을 한다(ROS 없음).

학습 메모
  * AMCL 확정 기준(정합률·공분산)은 틀린 위치를 통과시킬 수 있다(12-03 격리 재현). 그래서 새 스캔으로 지도 전체를 다시 탐색해 대조한다.
  * 사람이 고른 위치의 재검증이 잡을 수 있는 것: 스캔과 맞지 않는 선택, 더 잘 맞는 다른 곳이 있는 선택, 복도 능선.
    잡을 수 없는 것: 정지 스캔으로는 똑같이 보이는 닮은 위치끼리의 오선택. 그건 운용자의 눈 확인이 마지막 방어다."""
import math

from .candidates import MIN_RATIO, MIN_RAY, distinct, pick, wrap

STRICT = dict(min_ratio=0.90, min_ray=0.85, margin=0.12)
BETTER = 0.08                      # 고른 곳보다 이만큼 더 잘 맞는 다른 곳이 있으면 거부
AUTO_NEAR = (0.30, math.radians(10))
PICK_NEAR = (0.50, math.radians(15))
SAME = (0.15, math.radians(5))


def near(a, b, tol):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y']) <= tol[0] and abs(wrap(a['yaw'] - b['yaw'])) <= tol[1]


def classify(results):
    """연속 정지 스캔의 locate() 결과 → (상태, 이유, 후보). 상태: UNIQUE | SELECT | NONE | CORRIDOR | TOO_MANY.
    후보는 모든 스캔에 나타난 것만. 같은 자리의 반복 스캔은 독립 증거가 아니다."""
    last = results[-1]
    if all(r['status'] == 'UNIQUE' for r in results) and all(near(r['best'], last['best'], SAME) for r in results):
        return 'UNIQUE', 'strict unique on all scans', [last['best']]
    picked = [pick(r.get('verified', []), r.get('probes', [])) for r in results]
    for why, _ in picked:
        if why != 'OFFER':
            return why, {'NONE': 'no hypothesis good enough', 'CORRIDOR': 'corridor: position along the passage is undetermined',
                         'TOO_MANY': 'too many look-alike places'}[why], []
    common = [c for c in picked[-1][1] if all(any(not distinct(c, d) for d in cs) for _, cs in picked[:-1])]
    if not common:
        return 'NONE', 'candidates are not stable between scans', []
    return 'SELECT', 'not unique: operator must choose', common


def sensor_proves(result, pose):
    """이 스캔만으로 자동 확정 수준(엄격 단일해)으로 그 자리를 가리키는가. 아니면 재검증 통과만으로 확정하지 않는다.

    학습 메모: 후보·손 입력의 재검증 문턱은 후보를 낸 문턱과 같아, 통과해도 새 증거가 아니다. 격리 시험에서 다른 지도의
    틀린 후보가 통과했다(e2e_a_a1 S7). 틀린 지도 1395장 중 엄격 단일해는 0장이었다."""
    return result['status'] == 'UNIQUE' and near(result['best'], pose, AUTO_NEAR)


def verify_one(result, pose, source, chosen):
    """result: 새 스캔의 locate(). pose: AMCL 자세. source: auto|candidate|manual|return(저하 뒤 복귀). 반환 (통과, 이유)."""
    if source == 'auto':
        if result['status'] != 'UNIQUE':
            return False, 'fresh scan is not strictly unique (%s)' % result['status']
        if not near(result['best'], pose, AUTO_NEAR):
            return False, 'fresh scan places the robot elsewhere'
        return True, ''
    if chosen is not None and not near(chosen, pose, PICK_NEAR):
        return False, 'AMCL moved away from the chosen position'
    why, cands = pick(result.get('verified', []), result.get('probes', []))
    if why != 'OFFER':
        return False, 'fresh scan offers no usable candidate (%s)' % why
    hit = [c for c in cands if near(c, pose, PICK_NEAR)]
    if not hit:
        return False, 'AMCL position is not among the places the fresh scan supports'
    mine = max(h['score'] for h in hit)
    if any(c['score'] > mine + BETTER for c in cands):
        return False, 'another place fits the fresh scan clearly better'
    if any(h['ratio'] < MIN_RATIO or h['ray'] < MIN_RAY for h in hit):
        return False, 'match too weak'
    return True, ''
