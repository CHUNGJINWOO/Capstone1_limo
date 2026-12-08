"""[Claude-06 2026-12-03 후보] 정지 상태 자동 초기 위치 탐색(순수 numpy+scipy, ROS 의존 없음, 로봇을 움직이지 않음).

저장 지도 전체(또는 hint 주변)의 자유 칸 × 방향을 상관 정합(correlative scan matching, Olson 2009 계열)으로 훑고,
서로 떨어진 가설을 모두 남긴다. 하나만 뚜렷할 때만 UNIQUE, 아니면 AMBIGUOUS/NO_MATCH로 거부한다.
UNIQUE도 '확정'이 아니라 AMCL 초기값 제안이다. 확정은 기존 localization_worker 기준(정합률·공분산)이 그대로 한다.
좌표: 탐색은 laser 자세에서 하고 base_laser(base_footprint→laser)로 base 자세를 환산한다."""
import math
import numpy as np
from scipy import ndimage

# 판정 문턱. mc1(1층) 표본에서 정했고 mc2(2층) 표본·다른 지도로 확인한다. worker의 CONFIRMED 문턱과 별개이며 그보다 엄격하다.
P = dict(sigma_coarse=0.20, sigma_fine=0.10, coarse_step=0.15, coarse_yaw_deg=3.0, coarse_beams=45, top_k=300, clusters_verify=12,
         cluster_xy=0.5, cluster_yaw_deg=20.0, min_valid=60, min_ratio=0.75, min_ray=0.70, margin=0.08, ray_tol=0.25, max_range=12.0,
         probe_offsets=(0.5, 0.75, 1.0, 1.5, 2.0, 3.0))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Localizer:
    def __init__(self, occ, free, res, origin, base_laser=(0.103, 0.0, 0.0), params=None):
        """occ/free: bool [row, col], row 0 = origin의 y(OccupancyGrid 순서). origin=(x, y, yaw), yaw는 0만 지원."""
        if abs(origin[2]) > 1e-3:
            raise ValueError('회전된 지도 원점은 지원하지 않는다')
        self.p = dict(P, **(params or {}))
        self.res, self.ox, self.oy = float(res), float(origin[0]), float(origin[1])
        self.occ, self.free = occ, free
        self.base_laser = base_laser
        self.pad = int(math.ceil(self.p['max_range'] / self.res)) + 4
        dist = ndimage.distance_transform_edt(~occ) * self.res
        like = lambda s: np.pad(np.exp(-0.5 * (dist / s) ** 2).astype(np.float32), self.pad)
        self.Lc, self.Lf = like(self.p['sigma_coarse']), like(self.p['sigma_fine'])
        self.dil = ndimage.binary_dilation(occ, np.ones((3, 3)))
        self.occ_pad = np.pad(occ, self.pad)

    @classmethod
    def from_occupancy(cls, grid, res, origin, **kw):
        """nav_msgs/OccupancyGrid 값(-1, 0..100)."""
        return cls(grid >= 65, (grid >= 0) & (grid < 25), res, origin, **kw)

    # ---------------------------------------------------------------- 점수
    def _scores(self, L, xs, ys, yaw, r, a):
        """laser 위치 배열(xs, ys), 방향 하나(yaw)에서 끝점 우도의 평균."""
        ex, ey = r * np.cos(a + yaw), r * np.sin(a + yaw)
        c = np.floor((xs[:, None] + ex[None, :] - self.ox) / self.res).astype(np.int32) + self.pad
        w = np.floor((ys[:, None] + ey[None, :] - self.oy) / self.res).astype(np.int32) + self.pad
        np.clip(c, 0, L.shape[1] - 1, out=c); np.clip(w, 0, L.shape[0] - 1, out=w)
        return L[w, c].mean(1)

    def ratio(self, x, y, yaw, r, a):
        """localization_worker.match_ratio 와 같은 정의(3x3 팽창 점유 칸 적중 비율)."""
        c = np.floor((x + r * np.cos(a + yaw) - self.ox) / self.res).astype(int)
        w = np.floor((y + r * np.sin(a + yaw) - self.oy) / self.res).astype(int)
        m = (c >= 0) & (c < self.occ.shape[1]) & (w >= 0) & (w < self.occ.shape[0])
        h = np.zeros(c.size, bool); h[m] = self.dil[w[m], c[m]]
        return float(h.mean())

    def ray(self, x, y, yaw, r, a):
        """지도에서 광선을 쏜 기대 거리와 측정 거리가 맞는 빔 비율(벽 너머 끝점 적중을 걸러낸다)."""
        step = self.res * 0.5
        d = np.arange(step, self.p['max_range'] + self.p['ray_tol'], step)
        c = np.floor((x + np.outer(np.cos(a + yaw), d) - self.ox) / self.res).astype(np.int32) + self.pad
        w = np.floor((y + np.outer(np.sin(a + yaw), d) - self.oy) / self.res).astype(np.int32) + self.pad
        np.clip(c, 0, self.occ_pad.shape[1] - 1, out=c); np.clip(w, 0, self.occ_pad.shape[0] - 1, out=w)
        hit = self.occ_pad[w, c]
        exp = np.where(hit.any(1), d[hit.argmax(1)], np.inf)
        return float((np.abs(exp - r) < self.p['ray_tol']).mean())

    def refine(self, x, y, yaw, r, a, half_xy=0.12, step_xy=0.03, half_yaw=3.0, step_yaw=0.5):
        dx = np.arange(-half_xy, half_xy + 1e-9, step_xy)
        gx, gy = np.meshgrid(x + dx, y + dx)
        gx, gy = gx.ravel(), gy.ravel()
        best = (-1.0, x, y, yaw)
        for t in np.radians(np.arange(-half_yaw, half_yaw + 1e-9, step_yaw)):
            s = self._scores(self.Lf, gx, gy, yaw + t, r, a)
            i = int(s.argmax())
            if s[i] > best[0]:
                best = (float(s[i]), float(gx[i]), float(gy[i]), wrap(yaw + t))
        return best

    def _describe(self, h, r, a):
        s, x, y, yaw = h
        ratio, ray = self.ratio(x, y, yaw, r, a), self.ray(x, y, yaw, r, a)
        return dict(x=x, y=y, yaw=yaw, like=s, ratio=ratio, ray=ray, score=(s + ratio + ray) / 3.0)

    def _base(self, h):
        bx, by, byaw = self.base_laser
        yaw = wrap(h['yaw'] - byaw)
        c, s = math.cos(yaw), math.sin(yaw)
        return dict(h, x=h['x'] - (c * bx - s * by), y=h['y'] - (s * bx + c * by), yaw=yaw)

    # ---------------------------------------------------------------- 탐색
    def locate(self, ranges, angle_min, angle_increment, range_min=0.05, range_max=12.0, hint=None):
        """hint=(laser_x, laser_y, 반경 m) 이면 그 원 안만 탐색(유일성 판정도 그 안에서만 — 반경 밖 가설은 보지 않는다)."""
        p = self.p
        r = np.asarray(ranges, np.float64)
        a = angle_min + np.arange(r.size) * angle_increment
        ok = np.isfinite(r) & (r > max(range_min, 0.05)) & (r < min(range_max * .98, p['max_range']))
        if ok.sum() < p['min_valid']:
            return dict(status='NO_MATCH', reason=f'유효 빔 {int(ok.sum())} < {p["min_valid"]}', hypotheses=[])
        r, a = r[ok], a[ok]
        sub = np.linspace(0, r.size - 1, min(p['coarse_beams'], r.size)).astype(int)
        k = max(1, int(round(p['coarse_step'] / self.res)))
        mask = np.zeros_like(self.free); mask[k // 2::k, k // 2::k] = True
        w, c = np.nonzero(mask & self.free)
        xs, ys = self.ox + (c + .5) * self.res, self.oy + (w + .5) * self.res
        if hint is not None:
            m = np.hypot(xs - hint[0], ys - hint[1]) <= hint[2]
            xs, ys = xs[m], ys[m]
        if xs.size == 0:
            return dict(status='NO_MATCH', reason='탐색할 자유 칸 없음', hypotheses=[])
        yaws = np.radians(np.arange(-180, 180, p['coarse_yaw_deg']))
        S = np.empty((yaws.size, xs.size), np.float32)
        for i, t in enumerate(yaws):
            for j in range(0, xs.size, 4000):
                S[i, j:j + 4000] = self._scores(self.Lc, xs[j:j + 4000], ys[j:j + 4000], t, r[sub], a[sub])
        flat = S.ravel()
        n = min(p['top_k'] * 20, flat.size)
        order = np.argpartition(flat, -n)[-n:]
        order = order[np.argsort(flat[order])[::-1]]
        seeds = []
        for q in order:
            i, j = divmod(int(q), xs.size)
            h = (xs[j], ys[j], yaws[i])
            if all(math.hypot(h[0] - s[0], h[1] - s[1]) >= p['cluster_xy'] / 2 or abs(wrap(h[2] - s[2])) >= math.radians(p['cluster_yaw_deg'] / 2) for s in seeds):
                seeds.append(h)
                if len(seeds) >= p['top_k'] // 5:
                    break
        fine = sorted((self.refine(*s, r, a) for s in seeds), reverse=True)
        hyps = []
        for h in fine:
            if all(math.hypot(h[1] - g[1], h[2] - g[2]) >= p['cluster_xy'] or abs(wrap(h[3] - g[3])) >= math.radians(p['cluster_yaw_deg']) for g in hyps):
                hyps.append(h)
                if len(hyps) >= p['clusters_verify']:
                    break
        H = sorted((self._describe(h, r, a) for h in hyps), key=lambda d: -d['score'])
        best = H[0]
        # 능선(복도) 모호성: 최선 자세에서 8방향으로 밀어 다시 맞춰도 점수가 거의 같은 곳이 있으면 하나로 정할 수 없다
        rivals = H[1:]
        if best['ratio'] >= min(p['min_ratio'], 0.60):      # 후보 제시용 능선 확인은 확정 문턱보다 낮은 정합에서도 한다
            for off in p['probe_offsets']:
                for ang in np.radians(np.arange(0, 360, 45)):
                    x, y = best['x'] + off * math.cos(ang), best['y'] + off * math.sin(ang)
                    if hint is not None and math.hypot(x - hint[0], y - hint[1]) > hint[2]:
                        continue
                    h = self.refine(x, y, best['yaw'], r, a, half_xy=0.09, half_yaw=2.0, step_yaw=1.0)
                    if h[0] >= best['like'] - 2 * p['margin'] and math.hypot(h[1] - best['x'], h[2] - best['y']) >= p['cluster_xy'] * .9:
                        rivals.append(self._describe(h, r, a))
        probes = rivals[len(H) - 1:]      # 8방향 밀어보기에서 나온 '같은 만큼 맞는 다른 자리'
        second = max(rivals, key=lambda d: d['score'], default=None)
        gap = None if second is None else best['score'] - second['score']
        if best['ratio'] < p['min_ratio'] or best['ray'] < p['min_ray']:
            status, reason = 'NO_MATCH', f'최선 가설 정합 부족 ratio {best["ratio"]:.2f} ray {best["ray"]:.2f}'
        elif gap is not None and gap < p['margin']:
            status, reason = 'AMBIGUOUS', f'비슷한 다른 위치 있음: 점수 차 {gap:.3f} < {p["margin"]}, 거리 {math.hypot(second["x"] - best["x"], second["y"] - best["y"]):.1f} m'
        else:
            status, reason = 'UNIQUE', f'점수 차 {gap if gap is None else round(gap, 3)}'
        return dict(status=status, reason=reason, best=self._base(best), second=None if second is None else self._base(second),
                    gap=gap, valid_beams=int(r.size), positions=int(xs.size), hypotheses=[self._base(h) for h in H[:5]],
                    verified=[self._base(h) for h in H], probes=[self._base(h) for h in probes], valid_ranges=int(r.size))
