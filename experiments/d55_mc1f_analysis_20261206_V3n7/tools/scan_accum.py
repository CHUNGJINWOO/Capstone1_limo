#!/usr/bin/env python3
"""[d55] d54 bag 의 /scan 을 세 가지 자세로 누적해 비교 이미지를 만든다(읽기 전용, 새 폴더에만 씀).

  A) SLAM : map->odom(/tf, slam_toolbox 가 낸 값) * odom->base_footprint
  B) ODOM : odom->base_footprint 만(보정 없음, 바퀴+EKF)
  C) GYRO : 위치는 B 의 이동량, 방향은 IMU 자이로 적분(처음 3 s 평균 바이어스 제거)으로 바꾼 추측항법
학습 메모
  * A 는 SLAM 이 틀었는지, B 는 원래 odom 이 얼마나 틀렸는지, C 는 yaw 를 자이로로 바꾸면 어떻게 되는지 본다. 참값이 없어 '어느 것이 맞다'는 말하지 않고 벽이 곧게 겹치는 정도만 눈으로 비교한다.
  * 라이다 장착 자세는 /tf_static 의 base_link->laser_link 를 쓴다(base_footprint 와 base_link 는 같다고 가정: 정적 TF 에 base_footprint->base_link 가 없으면 확인 필요).
사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B scan_accum.py <bag> <새 출력폴더>
"""
import bisect, glob, json, math, sqlite3, sys
from pathlib import Path
import numpy as np
from PIL import Image

def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def main(bag, out):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_msgs.msg import TFMessage
    out = Path(out); assert not out.exists(); out.mkdir(parents=True)
    od, imu, mo, scans, static = [], [], [], [], {}
    for db in sorted(glob.glob(bag+'/*.db3'), key=lambda p: int(p.rsplit('_',1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        ids = {n: i for i, n in c.execute('select id,name from topics')}
        for (d,) in c.execute('select data from messages where topic_id=?', (ids['/tf_static'],)):
            for t in deserialize_message(d, TFMessage).transforms:
                static[(t.header.frame_id, t.child_frame_id)] = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/tf'],)):
            for tr in deserialize_message(d, TFMessage).transforms:
                x = tr.transform.translation; yw = yaw_of(tr.transform.rotation)
                if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'): mo.append((t*1e-9, x.x, x.y, yw))
                elif (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_footprint'): od.append((t*1e-9, x.x, x.y, yw))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/imu'],)):
            imu.append((t*1e-9, deserialize_message(d, Imu).angular_velocity.z))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/scan'],)):
            m = deserialize_message(d, LaserScan)
            scans.append((t*1e-9, np.array(m.ranges, 'f4'), m.angle_min, m.angle_increment, m.range_min, m.range_max))
    lk = static.get(('base_link', 'laser_link')); assert lk, ('laser_link 정적 TF 없음', list(static))
    print('laser_link', lk, 'static', list(static))
    # 자이로 yaw
    t0 = imu[0][0]; bias = np.mean([w for t, w in imu if t-t0 < 3]); gy, prev, y = [], imu[0][0], 0.0
    for t, w in imu: y += (w-bias)*(t-prev); prev = t; gy.append(y)
    ti = [t for t, _ in imu]; to = [r[0] for r in od]; tm = [r[0] for r in mo]
    def near(ts, arr, t):
        j = bisect.bisect_left(ts, t); j = min(max(j, 0), len(ts)-1)
        if j > 0 and abs(ts[j-1]-t) < abs(ts[j]-t): j -= 1
        return arr[j]
    def comp(a, b):  # a * b (x,y,yaw)
        ca, sa = math.cos(a[2]), math.sin(a[2]); return (a[0]+ca*b[0]-sa*b[1], a[1]+sa*b[0]+ca*b[1], a[2]+b[2])
    res = 0.05; pts = {'A_slam': [], 'B_odom': [], 'C_gyro': []}; poses = {k: [] for k in pts}
    yaw0_o = od[0][3]
    prev_o = None; cx, cy, cyaw = 0.0, 0.0, 0.0
    for (t, rg, a0, ai, rmin, rmax) in scans[::2]:
        o = near(to, od, t); g = gy[min(bisect.bisect_left(ti, t), len(gy)-1)]
        if abs(o[0]-t) > 0.3: continue
        mrow = near(tm, mo, t)
        base_o = (o[1], o[2], o[3])
        base_a = comp((mrow[1], mrow[2], mrow[3]), base_o)
        # C: 방향 = 자이로, 위치 = B 의 이동량을 자이로 방향으로 회전해 누적
        if prev_o is not None:
            dx, dy = o[1]-prev_o[1], o[2]-prev_o[2]; lx = math.cos(prev_o[3])*dx+math.sin(prev_o[3])*dy; ly = -math.sin(prev_o[3])*dx+math.cos(prev_o[3])*dy
            cx += math.cos(cyaw)*lx-math.sin(cyaw)*ly; cy += math.sin(cyaw)*lx+math.cos(cyaw)*ly
        prev_o = o; cyaw = g
        base_c = (cx, cy, cyaw)
        ang = a0 + ai*np.arange(len(rg)); ok = np.isfinite(rg) & (rg > max(rmin, 0.15)) & (rg < min(rmax, 8.0))
        lp = np.stack([rg[ok]*np.cos(ang[ok]), rg[ok]*np.sin(ang[ok])], 1)
        for k, b in (('A_slam', base_a), ('B_odom', base_o), ('C_gyro', base_c)):
            lx_, ly_, lyw = comp(b, lk)
            c_, s_ = math.cos(lyw), math.sin(lyw)
            pts[k].append(np.stack([lx_+c_*lp[:, 0]-s_*lp[:, 1], ly_+s_*lp[:, 0]+c_*lp[:, 1]], 1)); poses[k].append((b[0], b[1]))
    summary = {}
    allp = np.concatenate([np.concatenate(v) for v in pts.values()])
    lo, hi = np.percentile(allp, 0.5, axis=0)-1, np.percentile(allp, 99.5, axis=0)+1
    for k, v in pts.items():
        p = np.concatenate(v); H = np.zeros((int((hi[1]-lo[1])/res)+1, int((hi[0]-lo[0])/res)+1), 'u4')
        ix = ((p[:, 0]-lo[0])/res).astype(int); iy = ((p[:, 1]-lo[1])/res).astype(int); m = (ix >= 0) & (ix < H.shape[1]) & (iy >= 0) & (iy < H.shape[0])
        np.add.at(H, (iy[m], ix[m]), 1)
        np.save(out/f'{k}_hist.npy', H)
        # 선명도: 같은 점 수에서 점이 차지한 셀이 적을수록(벽이 얇게 겹칠수록) 선명. 구역은 이미지 세로를 3등분(위=복도 끝, 중=복도, 아래=홀).
        thirds = np.array_split(np.arange(H.shape[0]), 3); summary.setdefault(k, {})['cells_per_1000pts_top_mid_bottom'] = [round(1000.0*float((H[r] > 0).sum())/max(float(H[r].sum()), 1), 1) for r in thirds]
        img = (255-np.clip(np.log1p(H)*60, 0, 255)).astype('u1')[::-1]
        im = Image.fromarray(img).convert('RGB')
        pp = np.array(poses[k]); px = ((pp[:, 0]-lo[0])/res).astype(int); py = (H.shape[0]-1-((pp[:, 1]-lo[1])/res)).astype(int)
        for x, y in zip(px[::3], py[::3]):
            if 0 <= x < im.width and 0 <= y < im.height: im.putpixel((x, y), (220, 30, 30))
        im.save(out/f'{k}.png'); summary[k].update({'img_wh': im.size, 'path_end_xy': [round(float(pp[-1, 0]), 2), round(float(pp[-1, 1]), 2)], 'path_extent_xy': [round(float(np.ptp(pp[:, 0])), 1), round(float(np.ptp(pp[:, 1])), 1)]})
    summary['origin_lo_xy_res'] = [float(lo[0]), float(lo[1]), res]
    (out/'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False)); print(json.dumps(summary, ensure_ascii=False, indent=1))

if __name__ == '__main__': main(sys.argv[1], sys.argv[2])
