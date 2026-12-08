#!/usr/bin/env python3
"""[d55] d54 MC1F 자동 맵핑 bag 에서 지도 틀어짐 후보를 읽기 전용으로 계산한다.

학습 메모
  * 바퀴 odom(/odom)과 IMU 자이로 적분 yaw 를 비교한다. 제자리 회전·미끄러짐에서 바퀴 odom 은 yaw 를 과소·과대 추정하기 쉽다.
  * map->odom(/tf) 의 변화량은 SLAM 이 odom 을 얼마나 고쳤는지다. 큰 점프(루프 클로저·스캔 정합 실패)를 센다.
  * 참값이 없다. 이 숫자는 '의심 구간'을 찾는 용도이며 정확도 평가가 아니다.
사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B odom_slam_check.py <bag 폴더> <새 결과.json>
"""
import glob, json, math, sqlite3, sys
from pathlib import Path


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main(bag, out):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    odom, imu, mapodom = [], [], []
    for db in sorted(glob.glob(bag + '/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        ids = {n: i for i, n in c.execute('select id,name from topics')}
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/odom'],)):
            m = deserialize_message(d, Odometry); p = m.pose.pose
            odom.append((t * 1e-9, p.position.x, p.position.y, yaw_of(p.orientation)))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/imu'],)):
            m = deserialize_message(d, Imu); imu.append((t * 1e-9, m.angular_velocity.z))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/tf'],)):
            for tr in deserialize_message(d, TFMessage).transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    x = tr.transform.translation; mapodom.append((t * 1e-9, x.x, x.y, yaw_of(tr.transform.rotation)))
    # IMU yaw 적분(바이어스 보정 없음: 처음 3 s 의 평균을 정지 바이어스로 뺀다)
    t0 = imu[0][0]; bias_s = [w for t, w in imu if t - t0 < 3.0]; bias = sum(bias_s) / len(bias_s)
    yaw, prev, imu_yaw = 0.0, imu[0][0], []
    for t, w in imu:
        yaw += (w - bias) * (t - prev); prev = t; imu_yaw.append((t, yaw))
    # odom 길이, odom yaw 누적
    length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(odom, odom[1:]))
    oy, acc = [0.0], 0.0
    for a, b in zip(odom, odom[1:]):
        acc += wrap(b[3] - a[3]); oy.append(acc)
    # 같은 시각의 odom 누적 yaw 와 imu 적분 yaw 차(분 단위)
    import bisect
    ts = [t for t, _ in imu_yaw]; rows = []
    for i in range(0, len(odom), 1000):
        j = min(bisect.bisect_left(ts, odom[i][0]), len(imu_yaw) - 1)
        rows.append((round(odom[i][0] - odom[0][0], 1), round(math.degrees(oy[i]), 1), round(math.degrees(imu_yaw[j][1]), 1)))
    # map->odom 점프
    jumps = []
    for a, b in zip(mapodom, mapodom[1:]):
        d = math.hypot(b[1] - a[1], b[2] - a[2]); dy = abs(wrap(b[3] - a[3]))
        if d > 0.10 or dy > math.radians(3):
            jumps.append((round(b[0] - odom[0][0], 1), round(d, 2), round(math.degrees(dy), 1)))
    res = {'bag': bag, 'duration_s': round(odom[-1][0] - odom[0][0], 1), 'odom_msgs': len(odom), 'imu_msgs': len(imu), 'map_odom_msgs': len(mapodom),
           'odom_path_m': round(length, 2), 'imu_gyro_bias_rad_s': round(bias, 5),
           'odom_total_yaw_deg': round(math.degrees(oy[-1]), 1), 'imu_total_yaw_deg': round(math.degrees(imu_yaw[-1][1]), 1),
           'yaw_samples_t_odomdeg_imudeg': rows[::4][:40], 'map_odom_jumps_over_0.10m_or_3deg': len(jumps), 'jump_examples_t_m_deg': jumps[:25],
           'map_odom_range_xy': [round(min(m[1] for m in mapodom), 2), round(max(m[1] for m in mapodom), 2), round(min(m[2] for m in mapodom), 2), round(max(m[2] for m in mapodom), 2)]}
    with open(out, 'x') as f:
        json.dump(res, f, indent=1, ensure_ascii=False)
    print(json.dumps({k: v for k, v in res.items() if k not in ('yaw_samples_t_odomdeg_imudeg', 'jump_examples_t_m_deg')}, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
