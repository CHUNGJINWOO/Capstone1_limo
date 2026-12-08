"""[d44] 추론 결과 JSONL을 장면·명령별로 요약하고, 미리 정한 규칙으로 이상 출력을 표시한다.

좌표: 모델 출력 [forward_m, left_m, yaw_rad], 원점은 현재 프레임 시점의 base_footprint(평면).
LiDAR: /scan 점을 base_link→laser_link 정적 TF(x +0.103 m, 회전 없음)로 같은 평면에 옮긴다.
       관측 시각 '이전'의 마지막 스캔만 쓴다. 유리·거울 바닥은 LiDAR가 놓칠 수 있어 '가깝다'만 의미가 있고
       '멀다'는 안전의 증거가 아니다. 충돌 검사나 주행 가능 판정이 아니다.

이상 표시 규칙(결과를 보기 전에 고정):
  STOP       8점 모두 원점에서 0.10 m 이내(모델의 '정지' 표현)
  BACKWARD   어느 점이든 forward < -0.10 m
  JUMP       이웃 점 사이 0.75 m 초과(기본 한 걸음 0.25 m의 3배)
  NEAR_LIDAR 원점→8점 꺾은선이 LiDAR 점에서 0.22 m(LIMO 회전 반경) 이내
"""
import bisect
import json
import math
from pathlib import Path

LASER_X = 0.103
RADIUS = 0.22


def load(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


class Bag:
    def __init__(self, path):
        self.d = json.loads(Path(path).read_text())
        self.scan_t = [r[0] for r in self.d['scan']]

    def scan_points(self, t):
        """시각 t 이전 마지막 스캔의 (forward, left) 점 목록과 나이[s]. 0.5 s보다 낡으면 None."""
        i = bisect.bisect_right(self.scan_t, t) - 1
        if i < 0 or t - self.scan_t[i] > 0.5:
            return None, None
        _, _, frame, a0, da, ranges = self.d['scan'][i]
        assert frame == 'laser_link'
        pts = [(LASER_X + r * math.cos(a0 + k * da), r * math.sin(a0 + k * da)) for k, r in enumerate(ranges) if r is not None]
        return pts, round(t - self.scan_t[i], 3)


def seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    s = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - s * dx, py - ay - s * dy)


def describe(w, scan):
    pts = [(0.0, 0.0)] + [(r[0], r[1]) for r in w]
    seg = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
    out = {'length_m': round(sum(seg), 3), 'end_fwd_m': round(w[-1][0], 3), 'end_left_m': round(w[-1][1], 3),
           'end_yaw_deg': round(math.degrees(w[-1][2]), 1), 'max_step_m': round(max(seg), 3)}
    flags = []
    if max(math.hypot(r[0], r[1]) for r in w) < 0.10:
        flags.append('STOP')
    if min(r[0] for r in w) < -0.10:
        flags.append('BACKWARD')
    if max(seg) > 0.75:
        flags.append('JUMP')
    if scan:
        d = min((seg_dist(p, pts[i], pts[i + 1]) for p in scan for i in range(len(pts) - 1)), default=None)
        if d is not None:
            out['min_lidar_dist_m'] = round(d, 3)
            if d < RADIUS:
                flags.append('NEAR_LIDAR')
    out['flags'] = flags
    return out


def summarize(results, bag):
    jobs = {}
    for r in results:
        if r['kind'] == 'predict':
            jobs.setdefault(r['job'], []).append(r)
    table = []
    for jid, rs in jobs.items():
        meta = rs[0]['meta']
        scan, age = bag.scan_points(meta['t_obs']['wall_epoch'])
        ok = [r for r in rs if r.get('ok')]
        per = [dict(seed=r['seed'], **describe(r['waypoints'], scan)) for r in ok]
        row = {'job': jid, 'goal': rs[0]['goal'], 'meta': meta, 'n_frames': rs[0]['n_frames'], 'tokens': rs[0].get('tokens'),
               'calls': len(rs), 'ok': len(ok), 'errors': [r['error'] for r in rs if not r.get('ok')], 'scan_age_s': age, 'per_seed': per}
        if ok:
            ends = [(r['waypoints'][-1][0], r['waypoints'][-1][1]) for r in ok]
            mx, my = (sum(v) / len(v) for v in zip(*ends))
            row.update(end_mean=[round(mx, 3), round(my, 3)],
                       end_spread_rms_m=round(math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in ends) / len(ends)), 4),
                       end_yaw_range_deg=round(max(p['end_yaw_deg'] for p in per) - min(p['end_yaw_deg'] for p in per), 1),
                       total_s_mean=round(sum(r['total_s'] for r in ok) / len(ok), 3),
                       peak_alloc_gib=max((r.get('torch_peak_alloc_gib', 0) for r in ok)),
                       identical=all(r['waypoints'] == ok[0]['waypoints'] for r in ok))
        table.append(row)
    return table


if __name__ == '__main__':
    import sys
    bag = Bag(sys.argv[2])
    t = summarize(load(sys.argv[1]), bag)
    if len(sys.argv) > 3:
        with open(sys.argv[3], 'x') as f:
            json.dump(t, f, ensure_ascii=False, indent=1)
    for r in t:
        flags = {}
        for p in r['per_seed']:
            for x in p['flags']:
                flags[x] = flags.get(x, 0) + 1
        print(f"{r['job']:28s} ok {r['ok']}/{r['calls']} end {r.get('end_mean')} spread {r.get('end_spread_rms_m')} "
              f"yaw0 {r['per_seed'][0]['end_yaw_deg'] if r['per_seed'] else None} t {r.get('total_s_mean')} {flags}")
