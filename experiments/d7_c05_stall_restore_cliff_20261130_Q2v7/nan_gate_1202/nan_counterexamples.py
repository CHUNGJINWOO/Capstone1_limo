#!/usr/bin/env python3
"""[Claude-05 12-02] 비유한 표본 후보의 반례·가용성 시험. ../property_tests_1201/stall_property.py(대역 ROS)를 그대로 쓴다.
 N1 NaN 진단(ICP 인라이어)만 계속 → 3 s 안에 주행 출력 0 (ICP 저하·정지 경로)
 N2 NaN 추정 odom만 계속 → 1 s 안에 출력 0
 N3 주행 중 NaN LiDAR·바퀴만 계속(걸림 아님, 정상 이동) → 1 s 안에 출력 0
 N4 가용성: 각 입력에 드문 단발 NaN·inf(50표본에 1개, 서로 어긋나게) + 정상 이동 → FAILSAFE·래치 없이 6 s 주행 유지
 N5 NaN 폭주 뒤 정상값이 돌아와도 reset 없이는 다시 주행하지 않고, reset하면 다시 주행(기존 수동 해제 동작 유지)
 N6 걸림 상황에서 LiDAR에 NaN이 섞여도(5표본에 1개) 3 s 안에 래치
사용: python3 -s -B nan_counterexamples.py <stall_detector_node.py>  → 속성별 실패 수, 실패가 있으면 종료 1"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'property_tests_1201'))
import stall_property as S  # noqa: E402

NAN, INF = float('nan'), float('inf')


def drive(mod, w, steps, overrides, moving=0.1, k0=0):
    """steps × 20 ms 정상 이동. overrides(k) → {입력: kw}. (마지막으로 0이 아닌 출력의 시각, 출력 여부 목록)"""
    outs = []
    for k in range(k0, k0 + steps):
        o = overrides(k)
        w.send('cmd', vx=0.1)
        w.send('wheel', **o.get('wheel', {'vx': 0.1}))
        w.send('est', **o.get('est', {'vx': 0.1}))
        if k % 5 == 0:
            w.x += moving * 0.1
            w.send('scan')
            w.send('lidar', **o.get('lidar', {'x': w.x, 'vx': moving}))
            w.send('diag', **o.get('diag', {}))
        outs.append(any(m.linear.x != 0.0 for m in w.tick()))
    return outs


def stop_time(outs):
    """마지막으로 주행 출력이 있었던 시각 [s](없으면 0)."""
    idx = [i for i, v in enumerate(outs) if v]
    return (idx[-1] + 1) * 0.02 if idx else 0.0


def est_nan(v):
    return {'est': {'vx': v}}


def run(path):
    mod = S.load(path)
    res = {}
    # reset 절차가 요구하는 감시 노드 상태 발행자(같은 참가자)를 대역에 추가한다(N5에서만 의미가 있다).
    original = S._Node.get_publishers_info_by_topic

    def publishers(self, topic):
        if topic == '/fleet/motion_watchdog/status':
            return [S._Endpoint('fleet_motion_watchdog', 7)]
        return original(self, topic)

    S._Node.get_publishers_info_by_topic = publishers

    def new():
        w = S.World(mod, 'disabled')
        assert w.arm(), 'arm 실패'
        base = drive(mod, w, 100, lambda k: {})
        assert sum(base) > 90, '정상 주행이 안 됨'
        return w

    for seed in range(10):
        for name, ov, limit in (
                ('N1_nan_diag_stops', lambda k: {'diag': {'inliers': NAN}}, 3.0),
                ('N1_inf_diag_stops', lambda k: {'diag': {'inliers': INF}}, 3.0),
                ('N2_nan_est_stops', lambda k: {'est': {'vx': NAN}}, 1.0),
                ('N3_nan_lidar_while_moving_stops', lambda k: {'lidar': {'x': NAN, 'vx': NAN}}, 1.0),
                ('N3_inf_wheel_while_moving_stops', lambda k: {'wheel': {'vx': -INF}}, 1.0)):
            w = new()
            t = stop_time(drive(mod, w, 300, ov, k0=100 + seed))
            S.check(res, name, t <= limit, {'seed': seed, 'drove_for_s': round(t, 2), 'state': w.n.state})
        w = new()
        outs = drive(mod, w, 300, lambda k: {key: val for key, val, every, off in (
            ('wheel', {'vx': NAN}, 50, 3 + seed), ('est', {'vx': INF}, 50, 17 + seed), ('lidar', {'x': NAN, 'vx': 0.0}, 50, 25 + 5 * seed),
            ('diag', {'inliers': NAN}, 50, 40 + 5 * seed)) if (k - off) % every == 0}, k0=100)
        S.check(res, 'N4_isolated_nan_keeps_driving', sum(outs) >= 295 and w.n.state == mod.STATE_NORMAL,
                {'seed': seed, 'driving_ticks': sum(outs), 'state': w.n.state})
        w = new()
        drive(mod, w, 100, lambda k: {'lidar': {'x': NAN, 'vx': NAN}}, k0=100)
        after = drive(mod, w, 150, lambda k: {}, k0=200)
        held = sum(after) == 0
        from std_srvs.srv import Trigger
        for _ in range(3):
            drive(mod, w, 30, lambda k: {}, k0=350)
        resp = None
        for k in range(150):                       # 명령을 0으로 두고 reset(기존 절차)
            w.healthy(k)
            w.send('cmd')
            w.tick()
        resp = w.n.cb_reset_latch(Trigger.Request(), Trigger.Response())
        for k in range(100):
            w.healthy(k)
            w.send('cmd')
            w.tick()
        again = drive(mod, w, 100, lambda k: {}, k0=500)
        S.check(res, 'N5_needs_reset_then_drives', held and sum(again) > 50,
                {'seed': seed, 'drove_without_reset': sum(after), 'after_reset': sum(again), 'reset': resp.message if resp else None, 'state': w.n.state})
        w = S.World(mod, 'disabled')
        assert w.arm()
        latched = None
        for k in range(300):
            w.send('cmd', vx=0.1)
            w.send('wheel', vx=0.1)
            w.send('est', vx=0.0)
            if k % 5 == 0:
                w.send('scan')
                bad = (k // 5) % 5 == seed % 5
                w.send('lidar', x=NAN if bad else 0.0, vx=0.0)
                w.send('diag')
            w.tick()
            if w.n.state == mod.STATE_STALL_LATCHED and latched is None:
                latched = k * 0.02
        S.check(res, 'N6_stall_latched_with_sparse_nan', latched is not None and latched <= 3.0, {'seed': seed, 'latched_at_s': latched})
    # [Claude-06 검토 반영] 기동부터 ICP 진단이 NaN이거나 아예 없는 경우: ICP 점검 없이 무장·주행하지 않아야 한다는 속성.
    # 원본과 후보 모두 실패가 예상된다(진단 신선을 무장 조건에 넣는 것은 무장 조건 변경 = 별도 승인 대상, 여기서는 기록만).
    for seed in range(5):
        for name, send_diag in (('G1_no_arm_without_icp_diag', None), ('G2_no_arm_with_nan_diag_from_boot', NAN)):
            w = S.World(mod, 'disabled')
            drove = 0
            for k in range(600):
                w.send('wheel', vx=0.0)
                w.send('est', vx=0.0)
                if k % 5 == 0:
                    w.send('scan')
                    w.send('lidar', x=0.0, vx=0.0)
                    if send_diag is not None:
                        w.send('diag', inliers=send_diag)
                w.send('cmd', vx=0.1 if w.n.state == mod.STATE_NORMAL else 0.0)
                drove += sum(1 for m in w.tick() if m.linear.x != 0.0)
            S.check(res, name, drove == 0, {'seed': seed, 'driving_ticks': drove, 'state': w.n.state})
    return res


if __name__ == '__main__':
    r = run(sys.argv[1])
    print(json.dumps({'file': sys.argv[1], 'properties': r}, ensure_ascii=False, indent=1, default=str))
    sys.exit(1 if any(v['fail'] for v in r.values()) else 0)
