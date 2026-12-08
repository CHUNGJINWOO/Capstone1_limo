#!/usr/bin/env python3
"""[d55 후속] 당시 TF 로 누적한 점군(A: map→odom 적용, B: odom 단독)을 저장된 SLAM 지도(최종 최적화 결과)와 비교한다(읽기 전용).

  지표: 누적 점(0.1 m 격자 대표점, 점 5개 이상 셀)에서 저장 지도의 점유 셀까지의 최근접 거리(m)의 중앙값·90분위·0.15 m 이하 비율.
  B 는 지도 프레임과 다르므로 ICP(점-최근접점, 강체) 로 맞춘 뒤 잔차를 보고한다(정렬 전/후, 이동량·회전량도 함께).
  시각: 저장 시점(PAUSE 13:57:35 이전)까지의 스캔만 사용. 기준 방식은 T2(header.stamp+scan_time/2 보간).
  해석 한계: 저장 지도는 최종 최적화 후이고 A 는 최적화 전 당시 TF 이므로 차이는 'SLAM 이 과거 자세를 고친 양 + 점군 번짐'이 섞인 값이다.
사용: source /opt/ros/humble/setup.bash; python3 -B accum_vs_saved_map.py <bag> <map.pgm> <새 json> [끝 epoch=1796533055]
"""
import json, math, re, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import glob, sqlite3
from scan_accum2 import Track, compose, hs, yaw_of

def main(bag, pgm, out, tend=1796533055.0):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    assert not Path(out).exists()
    b = open(pgm, 'rb').read(); m = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', b); w, h = int(m[1]), int(m[2]); g = np.frombuffer(b[m.end():], 'u1').reshape(h, w)
    origin = (-4.86, -28.5); res = 0.05
    occ = np.argwhere(g < 50); occ_xy = np.stack([origin[0]+(occ[:, 1]+0.5)*res, origin[1]+(h-1-occ[:, 0]+0.5)*res], 1); 
    occ32 = occ_xy.astype('f4')
    def nn(q):
        # scipy 가 이 환경(numpy 2)에서 깨져 있어 numpy 로 직접 최근접 점을 찾는다(청크 처리).
        q = np.asarray(q, 'f4'); D = np.empty(len(q), 'f4'); J = np.empty(len(q), 'i8')
        for i in range(0, len(q), 2000):
            c = q[i:i+2000]; d2 = ((c[:, None, :]-occ32[None, :, :])**2).sum(2); J[i:i+2000] = d2.argmin(1); D[i:i+2000] = np.sqrt(d2.min(1))
        return D, J
    od, mo, scans, static = [], [], [], {}
    for db in sorted(glob.glob(bag+'/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True); ids = {n: i for i, n in c.execute('select id,name from topics')}
        for (d,) in c.execute('select data from messages where topic_id=?', (ids['/tf_static'],)):
            for t in deserialize_message(d, TFMessage).transforms: static[(t.header.frame_id, t.child_frame_id)] = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? and timestamp<? order by timestamp', (ids['/tf'], int((tend+5)*1e9))):
            for tr in deserialize_message(d, TFMessage).transforms:
                x = tr.transform.translation; yw = yaw_of(tr.transform.rotation); k = (tr.header.frame_id, tr.child_frame_id)
                if k == ('odom', 'base_footprint'): od.append((hs(tr.header), x.x, x.y, yw))
                elif k == ('map', 'odom'): mo.append((hs(tr.header), x.x, x.y, yw))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? and timestamp<? order by timestamp', (ids['/scan'], int(tend*1e9))):
            s = deserialize_message(d, LaserScan); scans.append((hs(s.header), np.array(s.ranges, 'f4'), s.angle_min, s.angle_increment, s.scan_time, s.range_min, s.range_max))
    lk = static[('base_link', 'laser_link')]; OD = Track(od); MO = Track(mo)
    PA, PB = [], []
    for st, rg, a0, ai, sct, rmin, rmax in scans[::2]:
        if not (OD.t[0] <= st <= OD.t[-1] and MO.t[0] <= st <= MO.t[-1]): continue
        ang = a0+ai*np.arange(len(rg)); ok = np.isfinite(rg) & (rg > max(rmin, 0.15)) & (rg < min(rmax, 8.0)); lp = np.stack([rg[ok]*np.cos(ang[ok]), rg[ok]*np.sin(ang[ok])], 1)
        base = tuple(float(q) for q in OD.at(st+sct/2)); mo_ = tuple(float(q) for q in MO.at(st+sct/2))
        for P, bb in ((PA, compose(mo_, base)), (PB, base)):
            l = compose(bb, lk); c_, s_ = math.cos(l[2]), math.sin(l[2]); P.append(np.stack([l[0]+c_*lp[:, 0]-s_*lp[:, 1], l[1]+s_*lp[:, 0]+c_*lp[:, 1]], 1))
    def dense(P):
        p = np.concatenate(P); k = np.floor(p/0.1).astype('i8'); key = k[:, 0]*1000003+k[:, 1]; u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        sel = cnt[inv] >= 5; q = p[sel]; kk = key[sel]; _, first = np.unique(kk, return_index=True); return q[first]
    def stat(q): d, _ = nn(q); return {'n': int(len(q)), 'median_m': round(float(np.median(d)), 3), 'p90_m': round(float(np.percentile(d, 90)), 3), 'frac_le_0.15m': round(float((d <= 0.15).mean()), 3)}
    QA, QB = dense(PA), dense(PB)
    rng = np.random.default_rng(0); QA = QA[rng.permutation(len(QA))[:25000]]; QB = QB[rng.permutation(len(QB))[:25000]]  # 계산량 제한용 무작위 표본(재현: seed 0)
    res_d = {'scans_used': int(sum(len(p) > 0 for p in PA)), 'time_end_epoch': tend, 'A_vs_saved_map': stat(QA), 'B_before_align': stat(QB)}
    # ICP 로 B 를 저장 지도에 강체 정렬
    R = np.eye(2); t = np.zeros(2); q = QB.copy()
    for _ in range(30):
        d, j = nn(q); keep = d < 1.0; src = q[keep]; dst = occ_xy[j[keep]]
        cs, cd = src.mean(0), dst.mean(0); H = (src-cs).T @ (dst-cd); U, _, Vt = np.linalg.svd(H); Ri = Vt.T @ U.T
        if np.linalg.det(Ri) < 0: Vt[-1] *= -1; Ri = Vt.T @ U.T
        ti = cd - Ri @ cs; q = (Ri @ q.T).T + ti; R = Ri @ R; t = Ri @ t + ti
    res_d['B_after_rigid_ICP'] = stat(q); res_d['B_icp_shift_m'] = round(float(np.hypot(*t)), 2); res_d['B_icp_rot_deg'] = round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 2)
    Path(out).write_text(json.dumps(res_d, indent=1)); print(json.dumps(res_d, indent=1))

if __name__ == '__main__': main(sys.argv[1], sys.argv[2], sys.argv[3], *(float(x) for x in sys.argv[4:5]))
