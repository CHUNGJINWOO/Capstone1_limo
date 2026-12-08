"""합성 2D 스캔·자이로·바퀴(참값 있음). 잡음값은 runs/noise_probe_r1.txt 근거: 거리 σ=0.003+0.003r m, 결측 5%, gyro σ 0.001 + 실행별 바이어스 σ 0.0015 rad/s.
LiDAR: 242빔 ±1.92 rad, base 앞 0.103 m, 스캔 stamp=첫 빔, 빔 간격 0.25 ms(스캔 중 이동 왜곡 포함), 10 Hz."""
import math
from types import SimpleNamespace
import numpy as np

N, A0, A1, TI, DT = 242, -1.92, 1.92, 0.00025, 0.1
ANG = np.linspace(A0, A1, N)


def poly(*pts, close=True):
    p = list(pts) + ([pts[0]] if close else [])
    return [(p[i], p[i + 1]) for i in range(len(p) - 1)]


def box(x, y, w, h):
    return poly((x - w / 2, y - h / 2), (x + w / 2, y - h / 2), (x + w / 2, y + h / 2), (x - w / 2, y + h / 2))


def world(name):
    if name == 'room':
        return poly((-2, -2), (4, -2), (4, 2.2), (-2, 2.2)) + box(1.8, 1.3, 0.6, 0.4) + box(2.6, -1.2, 0.4, 0.8) + box(-1.0, -1.1, 0.5, 0.5) + box(0.4, 1.7, 0.3, 0.5)
    if name == 'corridor':
        return [((-30, 0.8), (40, 0.8)), ((-30, -0.8), (40, -0.8))]
    if name == 'corridor_doors':
        s = []
        for side in (0.8, -0.8):
            x = -30.0
            off = 0.0 if side > 0 else 1.4
            while x < 40:
                a, b = x + off + 2.2, x + off + 3.0
                d = side + (0.18 if side > 0 else -0.18)
                s += [((x + off, side), (a, side)), ((a, side), (a, d)), ((a, d), (b, d)), ((b, d), (b, side))]
                s += [((b, side), (x + off + 3.0, side))]
                x += 3.0
        return s
    if name == 'longwall':
        return [((-30, 0.7), (40, 0.7)), ((6.0, -3.0), (6.0, -2.0))]
    raise KeyError(name)


def cast(segs, ox, oy, th, circ):
    """빔마다 원점이 다른 광선(ox, oy, th: N) → 최단 거리."""
    P = np.array([s[0] for s in segs], float); E = np.array([s[1] for s in segs], float) - P
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    wx, wy = P[None, :, 0] - ox[:, None], P[None, :, 1] - oy[:, None]
    den = dx * E[None, :, 1] - dy * E[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (wx * E[None, :, 1] - wy * E[None, :, 0]) / den
        u = (wx * dy - wy * dx) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    r = t.min(1)
    if circ is not None:
        cx, cy, rad = circ
        fx, fy = ox - cx, oy - cy
        b = fx * dx[:, 0] + fy * dy[:, 0]
        disc = b * b - (fx * fx + fy * fy - rad * rad)
        tc = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.inf)
        r = np.minimum(r, np.where(tc > 0, tc, np.inf))
    return r


def integrate(cmd, T, h=0.001):
    """cmd(t) -> (vx, wz, drift_vx, drift_vy[세계]) → 참 자세 표."""
    n = int(T / h) + 200
    P = np.zeros((n, 3)); W = np.zeros(n); V = np.zeros(n)
    x = y = a = 0.0
    for i in range(n):
        v, w, ex, ey = cmd(i * h)
        P[i] = x, y, a; W[i] = w; V[i] = v
        am = a + w * h / 2
        x += (v * math.cos(am) + ex) * h; y += (v * math.sin(am) + ey) * h; a += w * h
    return np.arange(n) * h, P, V, W


def still(t):
    return 0.0, 0.0, 0.0, 0.0


SCEN = {
    # 이름: (세계, 명령, 길이 s, 옵션)
    'room_still': ('room', still, 20, {}),
    'room_straight': ('room', lambda t: (0.14 if 1 < t < 15 else 0.0, 0, 0, 0), 17, {}),
    'room_spin': ('room', lambda t: (0, 0.45 if 1 < t < 15 else 0.0, 0, 0), 17, {}),
    'room_spin_slow': ('room', lambda t: (0, 0.2 if 1 < t < 15 else 0.0, 0, 0), 17, {}),
    'room_spin_drift': ('room', lambda t: (0, 0.3, 0.025 * math.cos(0.3 * t), 0.025 * math.sin(0.3 * t)) if 1 < t < 15 else (0, 0, 0, 0), 17, {}),
    'room_arc': ('room', lambda t: (0.12 if 1 < t < 15 else 0.0, 0.35 if 1 < t < 15 else 0.0, 0, 0), 17, {}),
    'room_stopgo': ('room', lambda t: (0.14 if (1 < t < 4) or (6 < t < 9) or (11 < t < 14) else 0.0, 0, 0, 0), 16, {}),
    'corr_straight': ('corridor', lambda t: (0.14 if 1 < t < 15 else 0.0, 0, 0, 0), 17, {}),
    'corr_doors': ('corridor_doors', lambda t: (0.14 if 1 < t < 15 else 0.0, 0, 0, 0), 17, {}),
    'corr_spin': ('corridor', lambda t: (0, 0.4 if 1 < t < 9 else 0.0, 0, 0), 11, {}),
    'longwall_straight': ('longwall', lambda t: (0.14 if 1 < t < 15 else 0.0, 0, 0, 0), 17, {}),
    'room_person_alongside': ('room', lambda t: (0.14 if 1 < t < 13 else 0.0, 0, 0, 0), 15, {'person': 'along'}),
    'room_person_crossing': ('room', lambda t: (0.14 if 1 < t < 13 else 0.0, 0, 0, 0), 15, {'person': 'cross'}),
    'room_spin_drop40': ('room', lambda t: (0, 0.45 if 1 < t < 15 else 0.0, 0, 0), 17, {'drop': 0.4}),
    'room_spin_stamp30': ('room', lambda t: (0, 0.45 if 1 < t < 15 else 0.0, 0, 0), 17, {'gyro_offset': 0.03}),
    'room_spin_bias': ('room', lambda t: (0, 0.45 if 1 < t < 15 else 0.0, 0, 0), 17, {'bias': 0.02}),
}


def generate(name, seed):
    wname, cmd, T, opt = SCEN[name]
    rng = np.random.default_rng(1000 + seed)
    tt, P, V, W = integrate(cmd, T)
    segs = world(wname)
    scans, truth = [], []
    for k in range(int(T / DT)):
        tb = k * DT + np.arange(N) * TI
        x, y, a = np.interp(tb, tt, P[:, 0]), np.interp(tb, tt, P[:, 1]), np.interp(tb, tt, P[:, 2])
        ox, oy = x + 0.103 * np.cos(a), y + 0.103 * np.sin(a)
        circ = None
        if opt.get('person') == 'along':           # 로봇과 같은 속도로 왼쪽 앞에서 함께 걷는다
            bx = np.interp(k * DT, tt, P[:, 0])
            circ = (bx + 0.45, 0.55, 0.25)
        elif opt.get('person') == 'cross':
            circ = (1.2, 1.8 - 0.35 * (k * DT), 0.25)
        r = cast(segs, ox, oy, a + ANG, circ)
        r = r + rng.normal(0, 0.003 + 0.003 * np.minimum(r, 12))
        r[(rng.random(N) < opt.get('drop', 0.05)) | ~np.isfinite(r) | (r > 12)] = np.inf
        scans.append(SimpleNamespace(t=100.0 + k * DT, ranges=r.astype(np.float32), angle_min=A0, angle_increment=(A1 - A0) / (N - 1), range_min=0.01, range_max=64.0))
        truth.append((np.interp(k * DT, tt, P[:, 0]), np.interp(k * DT, tt, P[:, 1]), np.interp(k * DT, tt, P[:, 2])))
    ti = np.arange(-0.2, T + 0.2, 0.01)
    bias = opt.get('bias', rng.normal(0, 0.0015))
    gz = np.interp(ti - opt.get('gyro_offset', 0.0), tt, W) + bias + rng.normal(0, 0.001, len(ti))
    return scans, np.array(truth), np.column_stack((100.0 + ti, gz))
