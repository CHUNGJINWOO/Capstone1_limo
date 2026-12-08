"""[F6] 정지한 로봇의 odometry가 게이트의 '정지' 기준을 만족하는지 측정한다(rosbag 읽기 전용, 발행·구독 없음).

사용(노트북, ROS Humble source 뒤): python3 -s -B integ/field/f6_odom_stationary.py <bag 폴더>... [--topic /odom /odom_nav2]
      python3 -s -B integ/field/f6_odom_stationary.py --selftest
왜: 맵핑 PAUSE/STOP 확인과 지도 저장 허가는 |v|<0.01 m/s·|ω|<0.02 rad/s가 1.0 s 이어져야 한다. 11-30 LiDAR odom(/odom_nav2)은
    정지 중에도 이 조건을 한 번도 채우지 못했다. 바퀴 odom(/odom)으로 같은 기준(값 변경 없음)을 쓸 수 있는지 F6에서 잰다.
계산은 gate/goal_gate_node.py on_odom 과 같다: 받은 시각 기준, 1.0 s 넘는 수신 공백이면 처음부터, 한 표본이라도 넘으면 처음부터.
판정을 내리지 않고 수치를 낸다. 토픽이 없거나 60 s 미만이면 INCONCLUSIVE(통과 아님). 기록 중 로봇이 정지해 있었다는 것은
사람이 확인해야 하며 이 도구는 알 수 없다.
"""
import argparse
import math
import sys

V_MAX, W_MAX, HOLD_S, GAP_S, MIN_DURATION_S = 0.01, 0.02, 1.0, 1.0, 60.0


def analyse(samples, request_step=1.0, wait_s=5.0):
    """samples = [(수신 시각 s, |v|, |ω|)]. 요청 시각을 1 s 간격으로 옮기며 'wait_s 안에 정지 1 s가 확인되는 비율'도 센다."""
    n = len(samples)
    if n < 2:
        return {'n': n, 'duration_s': 0.0}
    still_since, prev, runs, confirmed_at, longest = None, None, 0, [], 0.0
    stills = []                                            # 표본별 정지 시작 시각(없으면 None)
    for t, v, w in samples:
        if prev is not None and t - prev > GAP_S:
            still_since = None
        prev = t
        if v < V_MAX and w < W_MAX:
            still_since = t if still_since is None else still_since
            longest = max(longest, t - still_since)
        else:
            still_since = None
        stills.append(still_since)
    t0, t1 = samples[0][0], samples[-1][0]
    ok = total = 0
    req, i = t0, 0
    while req + wait_s <= t1:
        while samples[i][0] < req:
            i += 1
        j, found = i, False
        while j < n and samples[j][0] <= req + wait_s:
            s = stills[j]
            if s is not None and samples[j][0] - max(s, req) >= HOLD_S:   # 요청 뒤에 관측한 정지가 1 s 이상
                found = True
                break
            j += 1
        ok += found
        total += 1
        req += request_step
    q = lambda k, f: sorted(x[k] for x in samples)[int(f * (n - 1))]
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    return {'n': n, 'duration_s': t1 - t0, 'rate_hz': (n - 1) / (t1 - t0) if t1 > t0 else 0.0, 'max_gap_s': max(gaps),
            'v_p50': q(1, .5), 'v_p95': q(1, .95), 'v_max': q(1, 1.0), 'w_p50': q(2, .5), 'w_p95': q(2, .95), 'w_max': q(2, 1.0),
            'sample_ok_pct': 100.0 * sum(1 for _, v, w in samples if v < V_MAX and w < W_MAX) / n,
            'longest_still_s': longest, 'confirm_within_wait_pct': 100.0 * ok / total if total else None, 'requests': total}


def report(name, r):
    if r['n'] < 2 or r['duration_s'] < MIN_DURATION_S:
        print('  %-14s INCONCLUSIVE (표본 %d, 길이 %.0f s < %.0f s)' % (name, r['n'], r['duration_s'], MIN_DURATION_S))
        return False
    print('  %-14s 표본 %d, %.0f s, %.1f Hz, 최대 공백 %.2f s' % (name, r['n'], r['duration_s'], r['rate_hz'], r['max_gap_s']))
    print('      |v| p50 %.4f p95 %.4f max %.4f | |w| p50 %.4f p95 %.4f max %.4f | 표본 기준 충족 %.1f%%'
          % (r['v_p50'], r['v_p95'], r['v_max'], r['w_p50'], r['w_p95'], r['w_max'], r['sample_ok_pct']))
    print('      최장 연속 정지 %.2f s | 요청 후 5 s 안에 1 s 정지 확인 %.1f%% (요청 %d회)'
          % (r['longest_still_s'], r['confirm_within_wait_pct'], r['requests']))
    return True


def selftest():
    quiet = [(i * 0.05, 0.0, 0.0) for i in range(2000)]
    a = analyse(quiet)
    assert a['confirm_within_wait_pct'] == 100.0 and a['longest_still_s'] > 99, a
    noisy = [(i * 0.05, 0.02 if i % 10 == 0 else 0.0, 0.0) for i in range(2000)]     # 0.5 s마다 초과 → 1 s 불가
    b = analyse(noisy)
    assert b['confirm_within_wait_pct'] == 0.0 and b['longest_still_s'] < 0.5, b
    holes = [(i * 1.5, 0.0, 0.0) for i in range(100)]                                  # 공백 1.5 s → 매번 초기화
    c = analyse(holes)
    assert c['confirm_within_wait_pct'] == 0.0 and c['longest_still_s'] == 0.0, c
    assert report('short', analyse(quiet[:100])) is False
    print('SELFTEST OK (조용한 입력 100%, 주기적 초과 0%, 수신 공백 0%, 짧은 기록 INCONCLUSIVE)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='*')
    ap.add_argument('--topic', nargs='+', default=['/odom', '/odom_nav2'])
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.bags:
        ap.error('bag 폴더가 필요합니다')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    complete = True
    for path in a.bags:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        data = {t: [] for t in a.topic}
        while r.has_next():
            t, d, ts = r.read_next()
            if t in data:
                tw = deserialize_message(d, Odometry).twist.twist
                data[t].append((ts / 1e9, math.hypot(tw.linear.x, tw.linear.y), abs(tw.angular.z)))
        print('==', path)
        for t in a.topic:
            complete &= report(t, analyse(data[t]))
    sys.exit(0 if complete else 3)                          # 3 = INCONCLUSIVE 있음


if __name__ == '__main__':
    main()
