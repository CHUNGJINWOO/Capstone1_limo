"""[d44] Nav2 비교 '준비': 각 AI 입력 시각 t0에 대해 같은 회차의 /plan, TF, EKF를 로봇 기준 좌표로 옮겨 저장한다.

좌표 변환(평면 SE(2)):
  T_map_base(t0) = T_map_odom(t0) · T_odom_base(t0)          (/tf: slam_toolbox와 EKF가 낸 값)
  p_base = T_map_base(t0)^-1 · p_map                          (/plan은 map 좌표)
  EKF(/odometry/filtered)의 이후 궤적도 같은 방법으로 odom 좌표에서 t0 몸체 좌표로 옮긴다.
모든 조회는 t0 '이전'의 마지막 값만 쓰고 외삽·미래 치환을 하지 않는다. 단 '이후 실제 주행 자취'는
비교용 참고선일 뿐이며 모델 입력에 넣지 않았다.

비교 가능성: AI 경로의 목표는 영어 명령이고 /plan의 목표는 탐색 노드(explore_node)의 frontier 목표라서 같지 않다.
또 실내 AI 8점에는 시간이 없다. 따라서 이 파일은 정량 우열 판단에 쓰지 않는다(quantitative=false).

사용: python3 -s nav2_prep.py <bag_extract.json> <jobs.json ...> --out <out.json>
"""
import argparse
import bisect
import json
import math
from pathlib import Path


def yaw_of(r):
    qx, qy, qz, qw = r[7:11]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def compose(a, b):
    x, y, t = a
    return (x + b[0] * math.cos(t) - b[1] * math.sin(t), y + b[0] * math.sin(t) + b[1] * math.cos(t), t + b[2])


def into(frame, p):
    """전역 좌표의 점 p를 frame(x, y, yaw) 몸체 좌표 (전방, 왼쪽)로."""
    dx, dy = p[0] - frame[0], p[1] - frame[1]
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return (c * dx + s * dy, -s * dx + c * dy)


class Series:
    def __init__(self, rows, key):
        self.t = [r['t'] if isinstance(r, dict) else r[0] for r in rows]; self.v = [key(r) for r in rows]

    def before(self, t, max_age):
        i = bisect.bisect_right(self.t, t) - 1
        if i < 0 or t - self.t[i] > max_age:
            return None, None
        return self.v[i], t - self.t[i]


def length(pts):
    return sum(math.dist(pts[i][:2], pts[i + 1][:2]) for i in range(len(pts) - 1))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('jobs', nargs='+'); ap.add_argument('--out', required=True)
    a = ap.parse_args()
    d = json.loads(Path(a.bag).read_text())
    mo = Series([r for r in d['tf'] if r[2] == 'map' and r[3] == 'odom'], lambda r: (r[4], r[5], yaw_of(r)))
    ob = Series([r for r in d['tf'] if r[2] == 'odom' and r[3] == 'base_footprint'], lambda r: (r[4], r[5], yaw_of(r)))
    plans = Series(d['plan'], lambda r: r)
    times = {}
    for jf in a.jobs:
        for j in json.loads(Path(jf).read_text())['jobs']:
            times[round(j['meta']['t_obs']['wall_epoch'], 4)] = j['meta']['scene']
    out = []
    for t0, scene in sorted(times.items()):
        row = {'t0': t0, 'scene': scene, 'quantitative': False,
               'why_not_quantitative': 'goal differs (language instruction vs exploration frontier); indoor waypoints have no time base'}
        m, m_age = mo.before(t0, 1.0); o, o_age = ob.before(t0, 0.5)
        if m is None or o is None:
            row['status'] = 'TF_MISSING_OR_STALE'; out.append(row); continue
        base_map = compose(m, o)
        row.update(map_base=[round(v, 4) for v in base_map], tf_age_s={'map_odom': round(m_age, 3), 'odom_base': round(o_age, 3)})
        p, p_age = plans.before(t0, 10.0)
        if p is None:
            row['status'] = 'NO_FRESH_PLAN_10S'
        else:
            pts = [into(base_map, q) for q in p['poses']]
            k = min(range(len(pts)), key=lambda i: math.hypot(*pts[i])) if pts else None
            if k is None:
                row['status'] = 'EMPTY_PLAN'
            else:
                rest = pts[k:]
                row.update(status='PLAN_FOUND', plan_age_s=round(p_age, 3), plan_frame=p['frame'],
                           plan_nearest_offset_m=round(math.hypot(*pts[k]), 3), plan_remaining_length_m=round(length(rest), 3),
                           plan_goal_base=[round(v, 3) for v in pts[-1]],
                           plan_base=[[round(v, 3) for v in q] for q in rest])
        # 이후 12 s 동안 실제로 지나간 자취(odom 좌표 → t0 몸체 좌표)
        i = bisect.bisect_right(ob.t, t0)
        future = [(0.0, 0.0)]
        while i < len(ob.t) and ob.t[i] <= t0 + 12.0:
            q = into(o, ob.v[i])
            if math.dist(q, future[-1]) >= 0.02:
                future.append(q)
            i += 1
        row.update(driven_next12s_base=[[round(v, 3) for v in q] for q in future], driven_next12s_length_m=round(length(future), 3))
        out.append(row)
    with open(a.out, 'x') as f:
        json.dump({'plans_total': len(d['plan']), 'moments': out}, f, ensure_ascii=False)
    n = {}
    for r in out:
        n[r['status']] = n.get(r['status'], 0) + 1
    print(len(out), n)
    for r in out:
        if r['scene'].startswith('s'):
            print(r['scene'], r['status'], r.get('plan_age_s'), r.get('plan_nearest_offset_m'), r.get('plan_remaining_length_m'),
                  r.get('plan_goal_base'), r.get('driven_next12s_length_m'))


if __name__ == '__main__':
    main()
