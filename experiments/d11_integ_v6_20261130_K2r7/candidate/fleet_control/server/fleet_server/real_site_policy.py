"""[D12] 제품의 현장(REAL_SITE) 지도 평가 정책 1개 — 캡스톤1 초기 기준(사용자 승인 2026-11-30).

지도 작성에 쓰지 않은 현장 측정 파일(kind 'real_site_check_v1', JSON) 하나를 받아 서버가 오차를 계산한다.
  - 줄자 거리 대조 3건 이상(서로 다른 두 점), 그중 1건은 줄자 5 m 이상, 모든 건의 |지도 거리 − 줄자| ≤ max(0.10 m, 2 %)
  - 위치추정 대조 3곳 이상(기준 위치가 서로 2 m 이상), 모든 건의 위치 오차 ≤ 0.20 m, 방향 오차 ≤ 10°
  - 측정 파일의 floor_id가 지도의 층과 같아야 하고 robot_id를 적는다(주행 판정은 그 로봇에만)
측정값 하나라도 기준을 넘으면 FAIL, 수가 모자라면 INCONCLUSIVE이며 사유를 남긴다. 기준은 코드 상수이며 설정·환경변수·API로 바꾸지 않는다.

한계: 서버는 제출한 숫자로 오차를 계산할 뿐, 실제로 그렇게 측정했는지와 '지도 작성에 쓰지 않았다'는 표시를 독립 확인하지 못한다.
통과·승인해도 게이트 지도 허가·관리자 arm·위치 확인과 별도의 모터 구동 승인은 그대로 필요하다.
"""
from __future__ import annotations

import hashlib
import json
import math

POLICY_ID = 'capstone1-real-site-v1'
KIND = 'real_site_check_v1'
CRITERIA = {'min_distance_checks': 3, 'long_distance_m': 5.0, 'distance_abs_m': 0.10, 'distance_rel': 0.02,
            'min_localization_checks': 3, 'localization_separation_m': 2.0, 'position_error_m': 0.20, 'yaw_error_deg': 10.0}
MAX_CHECKS = 100


class Invalid(ValueError):
    pass


def _number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 1e6:
        raise Invalid(name + ' must be a finite number')
    return float(value)


def _point(value, name):
    if not isinstance(value, list) or len(value) != 2:
        raise Invalid(name + ' must be [x, y]')
    return _number(value[0], name), _number(value[1], name)


def _pose(value, name):
    if not isinstance(value, dict):
        raise Invalid(name + ' must be {x, y, yaw_deg}')
    return _number(value.get('x'), name + '.x'), _number(value.get('y'), name + '.y'), _number(value.get('yaw_deg'), name + '.yaw_deg')


def _inside(identity, x, y):
    """지도 좌표계의 점이 지도 영역 안인가."""
    yaw = identity.get('origin_yaw') or 0.0
    dx, dy = x - identity['origin_x'], y - identity['origin_y']
    u, v = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
    return 0 <= u <= identity['width'] * identity['resolution'] and 0 <= v <= identity['height'] * identity['resolution']


def _reject_constant(value):
    raise Invalid('non-finite number ' + value)


def parse(data):
    """측정 파일 → dict. 형식이 틀리면 Invalid."""
    try:
        doc = json.loads(data.decode('utf-8'), parse_constant=_reject_constant)
    except (UnicodeDecodeError, json.JSONDecodeError):
        raise Invalid('measurement file is not valid JSON')
    if not isinstance(doc, dict) or doc.get('v') != 1 or type(doc.get('v')) is not int:
        raise Invalid('measurement file needs "v": 1')
    for key in ('robot_id', 'floor_id'):
        if not isinstance(doc.get(key), str) or not doc[key].strip() or len(doc[key]) > 64:
            raise Invalid(key + ' is required')
    for key in ('distance_checks', 'localization_checks'):
        rows = doc.get(key)
        if not isinstance(rows, list) or len(rows) > MAX_CHECKS or not all(isinstance(r, dict) for r in rows):
            raise Invalid(key + ' must be a list of objects')
    return doc


def judge(identity, doc):
    """(verdict, reasons). 모든 측정이 기준 안이고 수가 충분할 때만 PASS."""
    c, fail, short = CRITERIA, [], []
    if doc['floor_id'] != identity['floor_id']:
        fail.append('FLOOR_MISMATCH file=%s map=%s' % (doc['floor_id'], identity['floor_id']))
    pairs, long_count = set(), 0
    for i, row in enumerate(doc['distance_checks'], 1):
        a, b = _point(row.get('map_a'), 'map_a'), _point(row.get('map_b'), 'map_b')
        tape = _number(row.get('tape_m'), 'tape_m')
        if tape <= 0:
            raise Invalid('tape_m must be positive')
        if not (_inside(identity, *a) and _inside(identity, *b)):
            fail.append('DIST%d_POINT_OUTSIDE_MAP' % i)
            continue
        measured = math.dist(a, b)
        limit = max(c['distance_abs_m'], c['distance_rel'] * tape)
        if abs(measured - tape) > limit + 1e-9:
            fail.append('DIST%d_ERROR %.3fm>%.3fm map=%.3f tape=%.3f' % (i, abs(measured - tape), limit, measured, tape))
        key = frozenset((tuple(round(v, 1) for v in a), tuple(round(v, 1) for v in b)))
        if len(key) == 2 and key not in pairs:                    # 같은 두 점을 반복해 건수를 채우지 못한다
            pairs.add(key)
            long_count += tape >= c['long_distance_m']
    places = []
    for i, row in enumerate(doc['localization_checks'], 1):
        ref, est = _pose(row.get('reference'), 'reference'), _pose(row.get('estimate'), 'estimate')
        if not _inside(identity, ref[0], ref[1]):
            fail.append('LOC%d_REFERENCE_OUTSIDE_MAP' % i)
            continue
        position = math.dist(ref[:2], est[:2])
        yaw = abs((est[2] - ref[2] + 180.0) % 360.0 - 180.0)
        if position > c['position_error_m'] + 1e-9:
            fail.append('LOC%d_POSITION_ERROR %.3fm>%.2fm' % (i, position, c['position_error_m']))
        if yaw > c['yaw_error_deg'] + 1e-9:
            fail.append('LOC%d_YAW_ERROR %.1fdeg>%.0fdeg' % (i, yaw, c['yaw_error_deg']))
        if all(math.dist(ref[:2], other) >= c['localization_separation_m'] - 1e-9 for other in places):
            places.append(ref[:2])
    if len(pairs) < c['min_distance_checks']:
        short.append('DISTANCE_CHECKS %d<%d (distinct point pairs)' % (len(pairs), c['min_distance_checks']))
    if long_count < 1:
        short.append('NO_DISTANCE_CHECK_OF_%.0fm' % c['long_distance_m'])
    if len(places) < c['min_localization_checks']:
        short.append('LOCALIZATION_PLACES %d<%d (>=%.0fm apart)' % (len(places), c['min_localization_checks'], c['localization_separation_m']))
    if fail:
        return 'FAIL', fail + short
    if short:
        return 'INCONCLUSIVE', short
    return 'PASS', []


class Policy:
    policy_id = POLICY_ID
    sha256 = hashlib.sha256(json.dumps([POLICY_ID, KIND, CRITERIA], sort_keys=True).encode()).hexdigest()

    def evaluate(self, identity, scope, items):
        files = [i for i in items if i['kind'] == KIND]
        if len(files) != 1:
            return 'INCONCLUSIVE', ['ONE_%s_FILE_REQUIRED got %d' % (KIND.upper(), len(files))]
        try:
            return judge(identity, parse(files[0]['data']))
        except Invalid as e:
            return 'INCONCLUSIVE', ['MEASUREMENT_FILE_INVALID: %s' % e]


POLICY = Policy()
