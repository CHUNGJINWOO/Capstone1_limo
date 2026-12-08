#!/usr/bin/env python3
"""[d55 후속] 점군 번짐 원인 분리: 시각 방식 4종 × 자세 2종(SLAM 보정 A / odom 단독 B)을 같은 스캔·같은 해상도·같은 공간 범위로 비교한다.

시각 방식
  T0 수신시각 최근접(기존 A/B 방식: 스캔 수신 = 한 바퀴 끝)
  T1 header.stamp(= 한 바퀴 시작) 에서 자세 보간
  T2 header.stamp + scan_time/2(= 한 바퀴 중간) 에서 자세 보간
  T3 빔별 시각(stamp + i*time_increment)으로 자세를 보간해 빔마다 변환(LiDAR 움직임 왜곡 보정)
측정값(참값 없음, 국소·형상 일관성만)
  * 셀 수/1000점(3등분), 국소 두께(0.5 m 블록 공분산 작은 고유값의 제곱근 중앙값),
  * 복도 직선 구간 y∈[Y0,Y1] 의 좌/우 벽을 1 m 슬랩으로 찾아 직선 피팅한 잔차 RMS 와 슬랩별 벽 두께(표준편차) 중앙값.
학습 메모
  * odom→base 는 /tf 의 header.stamp 로 보간(선형 x,y, 각도는 래핑 보간). map→odom 은 slam_toolbox 가 약 0.65 s 앞선 stamp 로 낸다(수신-stamp 평균 -0.65 s). 따라서 map→odom 은 두 방식으로 쓴다:
    'recv' = 수신 시각 순서로 최근접 / 'stamp' = header.stamp 로 보간(tf2 조회와 같은 의미). 둘의 차이도 결과에 남긴다.
  * 해석: 시각 방식을 바꿔도 번짐이 그대로면 번짐 원인은 시각 정렬이 아니다. 줄면 그만큼이 시각 정렬 몫이다.
사용: source /opt/ros/humble/setup.bash && python3 -B scan_accum2.py <bag> <새 출력폴더> [y0 y1]
"""
import bisect, glob, json, math, sqlite3, sys
from pathlib import Path
import numpy as np
from PIL import Image

def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def hs(h): return h.stamp.sec + h.stamp.nanosec*1e-9

class Track:
    """시각열 (t, x, y, yaw) 보간기. 각도는 unwrap 후 선형 보간."""
    def __init__(s, rows):
        rows = sorted(rows); s.t = np.array([r[0] for r in rows]); s.x = np.array([r[1] for r in rows]); s.y = np.array([r[2] for r in rows]); s.w = np.unwrap([r[3] for r in rows])
    def at(s, t):
        t = np.asarray(t, float); return np.interp(t, s.t, s.x), np.interp(t, s.t, s.y), np.interp(t, s.t, s.w)
    def nearest_idx(s, t): return int(min(max(np.searchsorted(s.t, t), 0), len(s.t)-1))

def compose(a, b):  # a * b, 각 (x,y,yaw) 배열 가능
    ca, sa = np.cos(a[2]), np.sin(a[2]); return a[0]+ca*b[0]-sa*b[1], a[1]+sa*b[0]+ca*b[1], a[2]+b[2]

def main(bag, out, y0=-12.0, y1=6.0):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    out = Path(out); assert not out.exists(); out.mkdir(parents=True)
    od_stamp, mo_stamp, mo_recv, scans, static = [], [], [], [], {}
    for db in sorted(glob.glob(bag+'/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True); ids = {n: i for i, n in c.execute('select id,name from topics')}
        for (d,) in c.execute('select data from messages where topic_id=?', (ids['/tf_static'],)):
            for t in deserialize_message(d, TFMessage).transforms:
                static[(t.header.frame_id, t.child_frame_id)] = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/tf'],)):
            for tr in deserialize_message(d, TFMessage).transforms:
                x = tr.transform.translation; yw = yaw_of(tr.transform.rotation); k = (tr.header.frame_id, tr.child_frame_id)
                if k == ('odom', 'base_footprint'): od_stamp.append((hs(tr.header), x.x, x.y, yw))
                elif k == ('map', 'odom'): mo_stamp.append((hs(tr.header), x.x, x.y, yw)); mo_recv.append((t*1e-9, x.x, x.y, yw))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/scan'],)):
            m = deserialize_message(d, LaserScan)
            scans.append((hs(m.header), t*1e-9, np.array(m.ranges, 'f4'), m.angle_min, m.angle_increment, m.time_increment, m.scan_time, m.range_min, m.range_max))
    lk = static[('base_link', 'laser_link')]
    OD = Track(od_stamp); MS = Track(mo_stamp); MR = Track(mo_recv)
    # 사용 가능 범위: 스캔 stamp 가 odom TF 시간 범위 안이고 근처(0.1 s) 표본이 있는 것만
    usable = [s for s in scans if OD.t[0] <= s[0] <= OD.t[-1]-0.2 and MS.t[0] <= s[0] <= MS.t[-1]]
    report = {'scans_total': len(scans), 'scans_usable': len(usable), 'scan_dt_median_s': float(np.median(np.diff([s[0] for s in scans]))),
              'scan_gaps_over_0.5s': int(sum(np.diff([s[0] for s in scans]) > 0.5)), 'time_increment': scans[0][5], 'scan_time': scans[0][6],
              'mo_stamp_minus_recv_median_s': float(np.median(np.array([a[0]-b[0] for a, b in zip(mo_stamp, mo_recv)])))}
    variants = [('T0_recv', 'recv'), ('T1_stamp_start', 'stamp'), ('T2_stamp_mid', 'stamp'), ('T3_deskew', 'stamp')]
    pts = {f'{p}_{v}': [] for p in 'AB' for v, _ in variants}
    for st, rt, rg, a0, ai, ti, sct, rmin, rmax in usable[::2]:
        ang = a0 + ai*np.arange(len(rg)); ok = np.isfinite(rg) & (rg > max(rmin, 0.15)) & (rg < min(rmax, 8.0))
        lp = np.stack([rg[ok]*np.cos(ang[ok]), rg[ok]*np.sin(ang[ok])], 1); idx = np.where(ok)[0]
        for v, mo_kind in variants:
            if v == 'T0_recv':
                j = OD.nearest_idx(rt); base = (OD.x[j], OD.y[j], OD.w[j]); tmo = rt; one = True
            elif v == 'T1_stamp_start':
                base = tuple(float(q) for q in OD.at(st)); tmo = st; one = True
            elif v == 'T2_stamp_mid':
                base = tuple(float(q) for q in OD.at(st+sct/2)); tmo = st+sct/2; one = True
            else:
                tb = st + idx*ti; bx, by, bw = OD.at(tb); base = (bx, by, bw); tmo = st+sct/2; one = False
            for pk in 'AB':
                if pk == 'A':
                    if mo_kind == 'recv': j = MR.nearest_idx(tmo); mo = (MR.x[j], MR.y[j], MR.w[j])
                    else: mo = tuple(float(q) for q in MS.at(tmo))
                    b = compose(mo, base)
                else: b = base
                l = compose(b, (lk[0], lk[1], lk[2]))
                c_, s_ = np.cos(l[2]), np.sin(l[2])
                px = l[0] + c_*lp[:, 0] - s_*lp[:, 1]; py = l[1] + s_*lp[:, 0] + c_*lp[:, 1]
                pts[f'{pk}_{v}'].append(np.stack([np.broadcast_to(px, lp[:, 0].shape), np.broadcast_to(py, lp[:, 0].shape)], 1) if one else np.stack([px, py], 1))
    P = {k: np.concatenate(v) for k, v in pts.items()}
    res = 0.05; ref = P['A_T0_recv']; lo = np.percentile(ref, 0.5, axis=0)-1; hi = np.percentile(ref, 99.5, axis=0)+1  # 모든 변형에 같은 범위
    metrics = {}
    for k, p in P.items():
        m_in = (p[:, 0] >= lo[0]) & (p[:, 0] <= hi[0]) & (p[:, 1] >= lo[1]) & (p[:, 1] <= hi[1]); q = p[m_in]
        H = np.zeros((int((hi[1]-lo[1])/res)+1, int((hi[0]-lo[0])/res)+1), 'u4')
        ix = ((q[:, 0]-lo[0])/res).astype(int); iy = ((q[:, 1]-lo[1])/res).astype(int); np.add.at(H, (iy, ix), 1)
        th = np.array_split(np.arange(H.shape[0]), 3)
        cells = [round(1000.0*float((H[r] > 0).sum())/max(float(H[r].sum()), 1), 1) for r in th]
        # 국소 두께: 0.5 m 블록
        bi = np.floor((q-lo)/0.5).astype('i8'); key = bi[:, 0]*100000+bi[:, 1]; order = np.argsort(key); ks = key[order]; qs = q[order]
        cut = np.flatnonzero(np.diff(ks))+1; thick = []
        for blk in np.split(qs, cut):
            if len(blk) >= 30:
                ev = np.linalg.eigvalsh(np.cov(blk.T)); thick.append(math.sqrt(max(ev[0], 0)))
        # 복도 벽 직선 피팅(슬랩 1 m)
        wl, wr, tl, tr = [], [], [], []
        for ys in np.arange(y0, y1, 1.0):
            s = q[(q[:, 1] >= ys) & (q[:, 1] < ys+1.0) & (q[:, 0] > -1.0) & (q[:, 0] < 6.0)]
            if len(s) < 200: continue
            h, e = np.histogram(s[:, 0], bins=np.arange(-1.0, 6.0+0.05, 0.05)); thr = max(8, 0.25*h.max()); pk = np.flatnonzero(h >= thr)
            if len(pk) < 2: continue
            xl, xr = e[pk[0]]+0.025, e[pk[-1]]+0.025
            for xw, L, T in ((xl, wl, tl), (xr, wr, tr)):
                near = s[np.abs(s[:, 0]-xw) < 0.25]; L.append((ys+0.5, near[:, 0].mean())); T.append(near[:, 0].std())
        def fit(L):
            if len(L) < 6: return None
            a = np.array(L); A = np.polyfit(a[:, 0], a[:, 1], 1); r = a[:, 1]-np.polyval(A, a[:, 0]); return {'slope_deg': round(math.degrees(math.atan(A[0])), 2), 'resid_rms_m': round(float(np.sqrt((r**2).mean())), 3), 'n_slabs': len(L)}
        metrics[k] = {'points': int(len(q)), 'cells_per_1000pts_top_mid_bottom': cells, 'local_thickness_median_m': round(float(np.median(thick)), 3) if thick else None,
                      'wall_left': fit(wl), 'wall_right': fit(wr), 'wall_thickness_std_median_m': {'left': round(float(np.median(tl)), 3) if tl else None, 'right': round(float(np.median(tr)), 3) if tr else None}}
        np.save(out/f'{k}_hist.npy', H)
        Image.fromarray((255-np.clip(np.log1p(H)*60, 0, 255)).astype('u1')[::-1]).save(out/f'{k}.png')
    report['grid_lo_hi_res'] = [lo.tolist(), hi.tolist(), res]; report['corridor_slab_y_range'] = [y0, y1]; report['metrics'] = metrics
    (out/'summary.json').write_text(json.dumps(report, indent=1, ensure_ascii=False)); print(json.dumps(report, indent=1, ensure_ascii=False)[:6000])

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], *(float(x) for x in sys.argv[3:5]))
