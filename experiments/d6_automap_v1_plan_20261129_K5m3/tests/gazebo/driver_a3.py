"""[Claude-05 A3] 자동 맵핑 통합 Gazebo 드라이버(Local ns). SIMULATION 전용 — 실차 정지·주행의 증거가 아니다.

시나리오
  a3map  : G1–G4·G7 — 정상 증거 → 운영자 목표 1건(기존 map 시험과 같은 순서) → 맵핑 START → D5_EXPLORE_S 탐색 → PAUSE·SAVE →
           RESUME(새 Frontier 성공 확인) → STOP·최종 저장·지도 분류 대조
  a3fault: G5·G6 — 탐색 주행 중 LiDAR 두절(gz_scan_bridge 정지) → 정지·disarm → 복구해도 자동 재개 없음 → 래치 중 arm·RESUME 거부 →
           LIMO 앞 운영자의 로컬 해제 1회 → 해제만으로 이동 없음 → 새 arm → RESUME → 새 Frontier 목표 성공
  a3loc  : a3fault와 같은 순서, 장애는 F4 ICP 노드 정지(위치추정·odom TF 저하)
  a3link : a3fault와 같은 순서, 장애는 LIMO 쪽 명령 중계 종료(Motion Watchdog 감독 상실) — Central 그래프가 유지되는 래치·재개 경로
  reload : 저장 지도를 map_server로 다시 읽어 unknown/free/occupied 분류를 저장 시점 지도·PGM과 대조(주행 없음)
원칙: 드라이버는 운영자 요청(arm·맵핑 조작)을 시나리오에 정해진 때에 한 번씩만 보낸다. RESUME을 주기적으로 보내거나 래치를 자동으로
풀지 않는다. 해제는 LIMO 로컬 운영자 역할(operator_local)의 한 번 요청이며 원격(Central·웹)에는 권한이 없다.
단위: 시간[s] 벽시각(time.time, Edge와 같은 호스트), 거리[m], 각도[rad], 지도 해상도[m/칸].
"""
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml as pyyaml
from action_msgs.msg import GoalStatusArray
from explore_lite_msgs.msg import ExploreStatus
from nav_msgs.msg import Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

sys.path.insert(0, str(Path(__file__).resolve().parent))
import driver_gz as gz                          # noqa: E402  (argv: <OUT> <scenario>)

OUT, SCEN = gz.OUT, gz.SCEN
TL10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TERMINAL = ('SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'INVALIDATED')


def rows(name, since=0.0, until=1e12):
    return [r for r in gz.rows(name, since) if r[0] <= until]


def safety_last(since=0.0):
    """Edge Safety Gate(stall_detector) 상태의 마지막 줄."""
    last = None
    try:
        for line in open(os.path.join(OUT, 'gate_status.csv')):
            t, js = line.rstrip('\n').split('\t', 1)
            if float(t) >= since:
                last = json.loads(js)
    except (OSError, ValueError):
        pass
    return last


def safety_latched(s):
    if not s:
        return None
    st = str(s.get('state'))
    return bool(s.get('fault_latched')) or st.startswith('FAILSAFE') or st == 'STALL_LATCHED'


def ctl(name):
    d = os.path.join(OUT, 'ctl')
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, '%s.%d.cmd' % (name, int(time.time() * 1000))), 'w').close()


def inject_lines():
    try:
        return open(os.path.join(OUT, 'inject.txt')).read().splitlines()
    except OSError:
        return []


def local_reset_results():
    try:
        return [json.loads(x) for x in open(os.path.join(OUT, 'local_reset.log')) if x.startswith('{')]
    except OSError:
        return []


class A3(gz.G):
    def __init__(self):
        super().__init__()
        self.tl = open(os.path.join(OUT, f'a3_timeline_{SCEN}.jsonl'), 'a', buffering=1)
        self.gate_hist = []                      # (t, state, mapping, armed, last_invalidation)
        self.result_log = []                     # (t, request_id, outcome, code)
        self.explore_log = []                    # (t, status)
        self.resume_log = []                     # (t, bool)
        self.nav_active_max = 0
        self.plans = []                          # (t, 점 수)
        self.create_subscription(ExploreStatus, '/explore/status', self.on_explore, TL10)
        self.create_subscription(Bool, '/explore/resume', lambda m: self.note('explore_resume', self.resume_log, bool(m.data)), 20)
        self.create_subscription(GoalStatusArray, '/d5/nav2/navigate_to_pose/_action/status', self.on_nav_status, TL10)
        self.create_subscription(PathMsg, '/plan', lambda m: self.note('plan', self.plans, len(m.poses)), 10)

    def note(self, kind, bucket, value):
        t = time.time()
        bucket.append((t, value))
        self.tl.write(json.dumps({'t': t, 'k': kind, 'v': value}) + '\n')

    def on_explore(self, m):
        self.note('explore_status', self.explore_log, m.status)

    def on_nav_status(self, m):
        # 1=ACCEPTED 2=EXECUTING 3=CANCELING — Nav2에 동시에 살아 있는 목표 수의 최댓값
        n = sum(1 for g in m.status_list if g.status in (1, 2, 3))
        self.nav_active_max = max(self.nav_active_max, n)
        self.tl.write(json.dumps({'t': time.time(), 'k': 'nav2_active', 'v': n}) + '\n')

    def keep(self, name, m):
        super().keep(name, m)
        if name != 'gate' or not self.gate:
            return
        g = self.gate
        cur = (g.get('state'), g.get('mapping'), g.get('armed'), g.get('last_invalidation'))
        if not self.gate_hist or self.gate_hist[-1][1:] != cur:
            t = time.time()
            self.gate_hist.append((t,) + cur)
            self.tl.write(json.dumps({'t': t, 'k': 'gate', 'v': cur}) + '\n')

    def on_result(self, m):
        super().on_result(m)
        d = json.loads(m.data)
        self.result_log.append((time.time(), d['request_id'], d['outcome'], d['code']))

    # ---- 측정 ----
    def frontier_summary(self, since=0.0):
        ids = []
        for t, rid, _, _ in self.result_log:
            if rid.startswith('frontier-') and t >= since and rid not in ids:
                ids.append(rid)
        final, codes = {}, {}
        for rid in ids:
            hist = [(o, c) for _, r, o, c in self.result_log if r == rid]
            term = [x for x in hist if x[0] in TERMINAL]
            final[rid] = term[-1] if term else hist[-1]
            k = '%s:%s' % final[rid]
            codes[k] = codes.get(k, 0) + 1
        ok = sum(1 for o, _ in final.values() if o == 'SUCCEEDED')
        return {'requests': len(ids), 'succeeded': ok, 'success_rate': round(ok / len(ids), 3) if ids else None, 'final_codes': codes}

    def serialization(self):
        """Frontier 목표의 ACTIVE 구간이 겹치는지, 선점·대기(PENDING)가 생겼는지, 같은 요청 ID가 다시 ACTIVE가 됐는지."""
        spans, open_, reactivated, seen_active = [], {}, 0, set()
        for t, rid, o, c in self.result_log:
            if not rid.startswith('frontier-'):
                continue
            if o == 'ACTIVE':
                if rid in seen_active:
                    reactivated += 1
                seen_active.add(rid)
                open_[rid] = t
            elif o in TERMINAL and rid in open_:
                spans.append((open_.pop(rid), t, rid))
        spans += [(t, time.time(), rid) for rid, t in open_.items()]
        spans.sort()
        overlap = sum(1 for a, b in zip(spans, spans[1:]) if b[0] < a[1] - 1e-3)
        pending = sum(1 for _, rid, o, c in self.result_log if rid.startswith('frontier-') and (o == 'PENDING' or 'PREEMPT' in str(c)))
        return {'active_spans': len(spans), 'overlaps': overlap, 'pending_or_preempted': pending, 'reactivated': reactivated,
                'nav2_max_concurrent_goals': self.nav_active_max}

    def motion_outside_authority(self, tail=0.8):
        """게이트에 활성 목표(PLANNING/ACTIVE/CANCELING)가 없던 시각의 비영 최종 속도(/cmd_vel_locked). tail[s]은 종료 직후 허용."""
        spans, start = [], None
        for t, state, *_ in self.gate_hist:
            if state in ('PLANNING', 'ACTIVE', 'CANCELING', 'CANCEL_UNCONFIRMED'):
                start = t if start is None else start
            elif start is not None:
                spans.append((start - 0.1, t + tail))
                start = None
        if start is not None:
            spans.append((start - 0.1, time.time() + tail))
        nz = self.nonzero()
        out = [r for r in nz if not any(a <= r[0] <= b for a, b in spans)]
        return {'nonzero_samples': len(nz), 'outside_gate_goal': len(out), 'first_outside': out[:3], 'goal_spans': len(spans),
                'tail_s': tail}

    def mismatch(self, since):
        """게이트 맵핑이 RUNNING인데 탐색기가 PAUSED/COMPLETE로 보고한 구간(관측만, 아무 조치도 하지 않는다)."""
        events = sorted([(t, 'g', m) for t, _, m, *_ in self.gate_hist] + [(t, 'e', s) for t, s in self.explore_log])
        mapping, explore, start, out = None, None, None, []
        for t, kind, v in events:
            if kind == 'g':
                mapping = v
            else:
                explore = v
            bad = mapping == 'RUNNING' and explore in ('exploration_paused', 'exploration_complete') and t >= since
            if bad and start is None:
                start = (t, explore)
            elif not bad and start is not None:
                out.append({'at_s': round(start[0] - since, 2), 'duration_s': round(t - start[0], 2), 'explorer': start[1]})
                start = None
        if start is not None:
            out.append({'at_s': round(start[0] - since, 2), 'duration_s': round(time.time() - start[0], 2), 'explorer': start[1], 'open': True})
        return {'episodes_over_1s': [e for e in out if e['duration_s'] >= 1.0], 'episodes_all': len(out),
                'explorer_status_sequence': [(round(t - since, 1), s) for t, s in self.explore_log][-20:]}

    def known_area(self):
        if self.map is None:
            return None
        a = np.asarray(self.map.data)
        r = self.map.info.resolution
        return {'known_cells': int((a >= 0).sum()), 'free': int((a == 0).sum()), 'occupied': int((a >= 65).sum()),
                'known_m2': round(float((a >= 0).sum()) * r * r, 2)}

    def odom_check(self, since):
        """F4 ICP 오도메트리·TF 정상 동작: 수신 빈도와, 시작점 기준 상대 이동의 정답 대비 오차."""
        gt, lo, tf, nav, sc = rows('gt', since), rows('lidar_odom', since), rows('tf_odom', since), rows('odom_nav2', since), rows('scan', since)
        if len(gt) < 5 or len(lo) < 5:
            return {'insufficient': True, 'n': {'gt': len(gt), 'lidar_odom': len(lo), 'tf': len(tf)}}
        dur = lo[-1][0] - lo[0][0]
        rate = lambda r: round((len(r) - 1) / (r[-1][0] - r[0][0]), 2) if len(r) > 2 and r[-1][0] > r[0][0] else 0.0

        def rel(a, b):                                   # 시작 자세 a에서 본 b (x, y, yaw)
            dx, dy = b[0] - a[0], b[1] - a[1]
            c, s = math.cos(a[2]), math.sin(a[2])
            return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))

        g0, g1 = gt[0][1:4], gt[-1][1:4]
        l0, l1 = lo[0][2:5], lo[-1][2:5]
        rg, rl = rel(g0, g1), rel(l0, l1)
        path = lambda r, i: sum(math.hypot(b[i] - a[i], b[i + 1] - a[i + 1]) for a, b in zip(r, r[1:]))
        gaps = [b[0] - a[0] for a, b in zip(lo, lo[1:])]
        return {'duration_s': round(dur, 1), 'rate_hz': {'lidar_odom': rate(lo), 'tf_odom_base': rate(tf), 'odom_nav2': rate(nav), 'scan': rate(sc)},
                'max_gap_s': round(max(gaps), 3), 'gt_path_m': round(path(gt, 1), 2), 'odom_path_m': round(path(lo, 2), 2),
                'end_relative_error_xy_m': round(math.hypot(rl[0] - rg[0], rl[1] - rg[1]), 3),
                'end_relative_error_yaw_deg': round(math.degrees(math.atan2(math.sin(rl[2] - rg[2]), math.cos(rl[2] - rg[2]))), 2),
                'tf_publishers_on_tf': self.count_publishers('/d3/edge/tf')}

    def metrics(self, extra):
        m = {'scenario': SCEN, 'frontier_all': self.frontier_summary(), 'serialization': self.serialization(),
             'motion_vs_gate': self.motion_outside_authority(), 'known_area_end': self.known_area(),
             'invalidations': [(t, i) for t, *_, i in self.gate_hist if i], 'plans_published': len(self.plans), **extra}
        json.dump(m, open(os.path.join(OUT, f'a3_metrics_{SCEN}.json'), 'w'), ensure_ascii=False, indent=1, default=str)

    # ---- 공통 절차 ----
    def graph_check(self):
        self.graph_dump()
        actions = open(os.path.join(OUT, 'graph_actions.txt')).read()
        names = [ln.split(' ')[0] for ln in actions.splitlines()]
        self.check('no_public_nav2_action', '/navigate_to_pose' not in names and '/navigate_through_poses' not in names, names)
        self.check('frontier_goes_to_gate_action', '/d5/gate/frontier/navigate_to_pose' in names and '/d5/nav2/navigate_to_pose' in names, names)
        n = self.count_publishers('/central/cmd_vel')
        self.check('single_central_cmd_vel_publisher', n == 1, n)

    def frontier_progress(self, since):
        return [(t, rid) for t, rid, o, _ in self.result_log if rid.startswith('frontier-') and o == 'SUCCEEDED' and t >= since]

    def classification_snapshot(self, tag):
        """저장 시점의 지도 칸 분류를 파일로 남긴다(재로드 대조 기준)."""
        m = self.map
        a = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        np.savez_compressed(os.path.join(OUT, f'map_{tag}.npz'), data=a, res=m.info.resolution,
                            origin=[m.info.origin.position.x, m.info.origin.position.y])
        return a


def classify(a, free_int=19, occ_int=65):
    """-1=unknown, 0=free, 1=occupied. SLAM Toolbox 값은 -1·0·100이며, 그 밖의 중간값은 unknown으로 센다."""
    c = np.full(a.shape, -1, dtype=np.int8)
    c[(a >= 0) & (a <= free_int)] = 0
    c[a >= occ_int] = 1
    return c


def read_pgm(path):
    raw = Path(path).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            i = raw.index(b'\n', i) + 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tokens.append(raw[i:j])
        i = j
    assert tokens[0] == b'P5' and int(tokens[3]) == 255
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(raw[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)


def pgm_classes(yaml_path):
    """map_server trinary 규칙으로 PGM을 분류(점유 확률 = (255-화소)/255). PGM은 위가 +y라 위아래를 뒤집어 격자 순서로 맞춘다."""
    meta = pyyaml.safe_load(Path(yaml_path).read_text())
    img = np.flipud(read_pgm(Path(yaml_path).parent / meta['image'])).astype(float)
    p = (255.0 - img) / 255.0 if not meta.get('negate', 0) else img / 255.0
    c = np.full(img.shape, -1, dtype=np.int8)
    c[p < meta['free_thresh']] = 0
    c[p > meta['occupied_thresh']] = 1
    return c, meta


def counts(c):
    return {'unknown': int((c == -1).sum()), 'free': int((c == 0).sum()), 'occupied': int((c == 1).sum())}


# ---------------------------------------------------------------- 시나리오
def scen_a3map(d):
    t_ready = time.time()
    got = d.until(lambda: d.map is not None, 1)
    d.check('slam_map_present', d.map is not None and d.gate['map'] and d.gate['map']['live'] is True,
            {'map': d.gate.get('map'), 'area': d.known_area(), 'first': got})
    d.check('f4_odom_tf_flowing_before_motion', len(rows('lidar_odom')) > 20 and len(rows('tf_odom')) > 20,
            {'lidar_odom': len(rows('lidar_odom')), 'tf': len(rows('tf_odom'))})
    d.graph_check()
    d.spin(3.0)
    t0 = time.time()
    d.spin(2.0)
    d.check('no_motion_before_arm', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    d.check('no_frontier_goal_before_start', d.frontier_summary()['requests'] == 0 or all(
        not k.startswith('SUCCEEDED') and not k.startswith('ACTIVE') for k in d.frontier_summary()['final_codes']), d.frontier_summary())
    d.dump_map('map_start')
    d.arm()
    attempts = []
    for dist in (0.6, 0.45, 0.3, -0.3):                       # 기존 map 시험과 같은 운영자 목표(비교 조건 유지)
        x, y = d.goal_ahead(dist)
        rid = d.goal(x, y, yaw=d.gate['localization']['pose'][2])
        o = d.outcome(rid, timeout=45)
        attempts.append((dist, o))
        if o[0] != 'REJECTED':
            break
    d.check('operator_goal_via_edge_succeeded', attempts[-1][1][0] == 'SUCCEEDED', (attempts, d.gate_latches(t0), d.gt()))
    d.until(lambda: d.gate['armed'], 3)
    if not d.gate['armed']:
        d.arm()
    start_area, ts = d.known_area(), time.time()
    d.check('mapping_start_running', d.mapping('start', 'RUNNING', 5), d.gate['mapping'])
    samples = []
    while time.time() - ts < float(os.environ.get('D5_EXPLORE_S', '120')):
        d.spin(5.0)
        samples.append((round(time.time() - ts), d.known_area()['known_cells'], round(d.travelled(ts), 2), d.gate['mapping'],
                        d.gate['armed'], d.gate['state'], d.gate['last_invalidation'], d.frontier_summary(ts)['succeeded']))
    explore_end = time.time()
    fr = d.frontier_summary(ts)
    end_area = d.known_area()
    explore = {'window_s': round(explore_end - ts, 1), 'frontier': fr, 'area_start': start_area, 'area_end': end_area,
               'gt_distance_m': round(d.travelled(ts), 2), 'safety_states': d.gate_latches(ts), 'mismatch': d.mismatch(ts),
               'odom': d.odom_check(ts), 'plans_in_window': sum(1 for t, _ in d.plans if t >= ts)}
    d.check('frontier_goal_selected_and_succeeded', fr['succeeded'] >= 1, fr)
    d.check('map_grew_and_robot_moved', end_area['known_cells'] - start_area['known_cells'] > 500 and d.travelled(ts) > 0.5,
            (start_area, end_area, explore['gt_distance_m']))
    d.check('nav2_planned_paths', explore['plans_in_window'] > 0, explore['plans_in_window'])
    s = d.serialization()
    d.check('frontier_serialized_single_goal', s['overlaps'] == 0 and s['nav2_max_concurrent_goals'] <= 1 and s['reactivated'] == 0, s)
    od = explore['odom']
    d.check('f4_odom_tf_healthy', not od.get('insufficient') and od['rate_hz']['lidar_odom'] > 3 and od['rate_hz']['tf_odom_base'] > 3, od)
    json.dump(samples, open(os.path.join(OUT, 'explore_samples.json'), 'w'))
    d.dump_map('map_explored')
    # PAUSE
    resumed_for_pause = False
    if d.gate['mapping'] != 'RUNNING':
        # 안전 사유로 이미 멈춰 있으면 기존 시험처럼 새 승인·시작 요청 1회(자동 재개 아님). 사실을 기록한다.
        resumed_for_pause = True
        d.arm(expect=False)
        d.until(lambda: d.gate['armed'], 8)
        d.mapping('start', 'RUNNING', 5)
        d.spin(8.0)
    explore['needed_new_start_before_pause'] = resumed_for_pause
    tp = time.time()
    d.operator(op='mapping', action='pause')
    d.until(lambda: d.gate['mapping'] in ('PAUSE_REQUESTED', 'PAUSED'), 3)
    early = d.gate['mapping']
    paused = d.until(lambda: d.gate['mapping'] == 'PAUSED', 20)
    d.check('pause_request_then_paused_with_stationary_evidence', paused, (early, d.gate['mapping'], time.time() - tp))
    t1 = time.time()
    d.spin(5.0)
    d.check('no_motion_while_paused', not d.nonzero(since=t1) and d.travelled(t1) < 0.02, (len(d.nonzero(since=t1)), d.travelled(t1)))
    d.check('no_new_frontier_while_paused', d.frontier_summary(t1)['succeeded'] == 0 and not [
        1 for t, rid, o, _ in d.result_log if rid.startswith('frontier-') and o == 'ACTIVE' and t >= t1], d.frontier_summary(t1))
    r = d.save('a3_pause_map')
    d.check('save_while_paused_ok', bool(r) and r.get('type') == 'save_result' and r.get('ok'), r)
    r = d.save('a3_pause_map')
    d.check('save_does_not_overwrite', bool(r) and r.get('code') == 'SAVE_TARGET_EXISTS', r)
    # RESUME
    if not d.gate['armed']:
        d.arm()
    t2 = time.time()
    d.check('resume_running', d.mapping('resume', 'RUNNING', 5), (d.gate['mapping'], d.events[-3:]))
    moved = d.until(lambda: d.travelled(t2) > 0.15, 40)
    d.check('moves_again_after_resume', moved, (round(d.travelled(t2), 2), d.gate_latches(t2)))
    new_ok = d.until(lambda: d.frontier_progress(t2), 75)
    d.check('new_frontier_goal_succeeded_after_resume', new_ok, d.frontier_summary(t2))
    explore['after_resume'] = {'frontier': d.frontier_summary(t2), 'gt_m': round(d.travelled(t2), 2), 'mismatch': d.mismatch(t2),
                               'safety_states': d.gate_latches(t2)}
    state = d.gate['mapping']
    r = d.save('a3_running_map')
    if state == 'RUNNING':
        d.check('save_rejected_while_running', bool(r) and r.get('type') == 'save_rejected', (state, r))
    else:
        d.check('save_policy_matches_mapping_state', state in ('PAUSED', 'STOPPED') and bool(r) and r.get('ok') is True,
                (state, d.gate['last_invalidation'], r and r.get('type')))
    d.check('stop_stopped', d.mapping('stop', 'STOPPED', 20), d.gate['mapping'])
    t3 = time.time()
    d.spin(4.0)
    d.check('no_motion_after_stop', not d.nonzero(since=t3) and d.travelled(t3) < 0.02, (len(d.nonzero(since=t3)), d.travelled(t3)))
    r = d.save('a3_final_map')
    ok = bool(r) and r.get('ok')
    d.check('save_final_ok', ok, r)
    explore['total_since_start_s'] = round(time.time() - ts, 1)
    if ok:
        snap = d.classification_snapshot('at_final_save')
        c_snap = classify(snap)
        c_pgm, meta = pgm_classes(r['path'] + '.yaml')
        same_shape = c_snap.shape == c_pgm.shape
        mismatch = int((c_snap != c_pgm).sum()) if same_shape else None
        d.check('saved_yaml_free_thresh_0196', abs(float(meta['free_thresh']) - 0.196) < 1e-6 and meta.get('negate', 0) == 0, meta)
        d.check('saved_pgm_classes_match_map', same_shape and mismatch == 0 and counts(c_pgm)['unknown'] > 0,
                {'map': counts(c_snap), 'pgm': counts(c_pgm), 'mismatch_cells': mismatch, 'shape': (c_snap.shape, c_pgm.shape)})
        explore['saved_map'] = {'counts': counts(c_pgm), 'mismatch_cells': mismatch, 'yaml': r['path'] + '.yaml'}
        pgm = Path(r['path'] + '.pgm')
        json.dump({'yaml': r['path'] + '.yaml', 'map_id': 'd5gz-map', 'map_version': hashlib.sha256(pgm.read_bytes()).hexdigest()[:16],
                   'pose': d.gate['localization']['pose'], 'gt': d.gt()}, open(os.path.join(OUT, 'saved_map.json'), 'w'))
    d.operator(op='disarm')
    d.spin(1.5)
    mv = d.motion_outside_authority()
    d.check('all_motion_within_gate_goals', mv['outside_gate_goal'] == 0, mv)
    s = d.serialization()
    d.check('frontier_serialized_whole_run', s['overlaps'] == 0 and s['nav2_max_concurrent_goals'] <= 1, s)
    d.metrics({'explore': explore, 'mismatch_whole': d.mismatch(ts), 'ready_s': round(ts - t_ready, 1)})


def request_rejected(d, label):
    """래치/장애 중의 arm·RESUME은 거부돼야 한다. arm은 한 번 요청하고 arm_timeout(3 s)보다 길게 상태 갱신을 받으며 기다린다."""
    n = len(d.events)
    d.operator(op='arm', operator='test-admin', central_session=d.gate['central_session'])
    d.spin(d_ARM_WAIT)
    d.check(label + '_arm_rejected', not d.gate['armed'] and not d.gate.get('arm_pending'),
            ([e for e in d.events[n:] if 'arm' in str(e.get('type'))], d.gate.get('last_reject'), d.gate['block_reasons']))
    n = len(d.events)
    d.operator(op='mapping', action='resume')
    d.spin(2.0)
    d.check(label + '_resume_rejected', d.gate['mapping'] != 'RUNNING',
            ([e for e in d.events[n:] if 'mapping' in str(e.get('type'))], d.gate['mapping']))


d_ARM_WAIT = 5.0


def one_local_reset(d, kind, label):
    """LIMO 앞 운영자 해제 요청 1회(kind: sg_reset=Safety Gate, local_reset=Edge Command Gate)."""
    n, t = len(local_reset_results()), time.time()
    ctl(kind)
    d.until(lambda: len(local_reset_results()) > n, 30)
    r = local_reset_results()[n:]
    d.spin(4.0)
    d.check(label + '_local_reset_accepted', bool(r) and r[-1].get('success') is True, r)
    d.check(label + '_reset_alone_does_not_move', not d.nonzero(since=t) and d.travelled(t) < 0.02 and not d.gate['armed']
            and d.gate['mapping'] != 'RUNNING', (len(d.nonzero(since=t)), round(d.travelled(t), 3), d.gate['armed'], d.gate['mapping']))
    return bool(r) and r[-1].get('success') is True


def scen_fault(d, inject, restore, tag):
    d.graph_check()
    d.dump_map('map_start')
    d.arm()
    ts = time.time()
    d.check('mapping_start_running', d.mapping('start', 'RUNNING', 5), d.gate['mapping'])
    ready = d.until(lambda: d.gate['state'] == 'ACTIVE' and d.travelled(ts) > 0.3 and any(
        rid.startswith('frontier-') and o == 'ACTIVE' for _, rid, o, _ in d.result_log) and d.nonzero(since=time.time() - 0.5), 90)
    if not d.check(tag + '_precondition_moving_with_frontier_goal', ready, (d.frontier_summary(ts), round(d.travelled(ts), 2),
                   d.gate['state'], d.gate['last_invalidation'], d.gate_latches(ts))):
        d.metrics({'aborted': 'precondition', 'mismatch': d.mismatch(ts)})
        return
    area_before = d.known_area()
    # ---- 장애 주입 ----
    tf = time.time()
    ctl(inject)
    d.spin(6.0)
    inj = [ln for ln in inject_lines() if inject in ln or 'MISSING' in ln]
    if not d.check(tag + '_injection_applied', bool(inj) and not any('MISSING' in ln for ln in inj), inj):
        return
    t_inj = float(inj[-1].split(' ')[0])
    nz = d.nonzero(since=t_inj)
    last_ms = round((max(r[0] for r in nz) - t_inj) * 1000) if nz else 0
    d.check(tag + '_final_output_stops_within_800ms', last_ms <= 800 and not d.nonzero(since=t_inj + 1.0),
            {'last_nonzero_ms': last_ms, 'nonzero_after_1s': len(d.nonzero(since=t_inj + 1.0))})
    d.check(tag + '_gazebo_robot_stops', d.travelled(t_inj + 2.0) < 0.02, round(d.travelled(t_inj + 2.0), 3))
    d.check(tag + '_gate_disarmed_and_mapping_not_running', not d.gate['armed'] and d.gate['mapping'] != 'RUNNING',
            {'armed': d.gate['armed'], 'mapping': d.gate['mapping'], 'invalidation': d.gate.get('last_invalidation')})
    s_fault = safety_last(t_inj)
    # Central 그래프 생존 여부: D3 Fence는 센서 두절(EDGE_INPUT_STALE)에서 그래프 전체를 닫는다(기존 설계). 상태 갱신이 멈췄는지 본다.
    n_gate = d.gate.get('t_mono')
    d.spin(1.5)
    alive = d.gate.get('t_mono') != n_gate
    d.check(tag + '_central_graph_alive_after_fault', alive, {'gate_status_updating': alive, 'invalidation': d.gate.get('last_invalidation')})
    stop_info = {'central_graph_alive': alive, 'last_nonzero_ms': last_ms, 'invalidation': d.gate.get('last_invalidation'),
                 'safety_state_during_fault': s_fault and {k: s_fault.get(k) for k in ('state', 'fault_latched', 'fault_reason')},
                 'edge_state_during_fault': (d.gate.get('edge') or {}).get('state'), 'safety_states_seen': d.gate_latches(t_inj)}
    request_rejected(d, tag + '_during_fault')
    # ---- 복구(장애 원인 제거) — 아직 해제하지 않는다 ----
    tr = time.time()
    ctl(restore)
    d.spin(15.0)
    d.check(tag + '_no_motion_after_restore_without_new_approval', not d.nonzero(since=tr) and d.travelled(tr) < 0.02
            and not d.gate['armed'] and d.gate['mapping'] != 'RUNNING',
            {'nonzero': len(d.nonzero(since=tr)), 'gt': round(d.travelled(tr), 3), 'armed': d.gate['armed'], 'mapping': d.gate['mapping']})
    s = safety_last(tr)
    latched = safety_latched(s)
    edge_latched = (d.gate.get('edge') or {}).get('state') == 'FAULT_LATCHED'
    stop_info.update(safety_latched_after_restore=latched, edge_latched_after_restore=edge_latched,
                     safety_after_restore=s and {k: s.get(k) for k in ('state', 'fault_latched', 'fault_epoch', 'reset_readiness')})
    d.check(tag + '_latch_present_before_reset', bool(latched or edge_latched), stop_info)
    if latched or edge_latched:
        request_rejected(d, tag + '_latched')
    d.operator(op='disarm')
    d.spin(2.0)
    t_reset = time.time()
    resets_ok = True
    if latched:
        resets_ok &= one_local_reset(d, 'sg_reset', tag + '_safety_gate')
    if (d.gate.get('edge') or {}).get('state') == 'FAULT_LATCHED':
        resets_ok &= one_local_reset(d, 'local_reset', tag + '_edge_gate')
    stop_info['resets_ok'] = resets_ok
    d.spin(6.0)
    d.check(tag + '_no_motion_between_reset_and_new_arm', not d.nonzero(since=t_reset) and not d.gate['armed'],
            (len(d.nonzero(since=t_reset)), d.gate['armed']))
    # ---- 새 승인 → RESUME → 새 Frontier 목표 ----
    clear = d.until(lambda: not [b for b in d.gate['block_reasons'] if not (b.startswith('NOT_ARMED') or b.startswith('EDGE_NOT_READY:HOLD:'))], 30)
    d.check(tag + '_ready_for_new_approval', clear, d.gate['block_reasons'])
    after = {'recovered': False}
    if clear and d.arm(expect=False):
        d.check(tag + '_new_arm', True, d.gate.get('arm_id'))
        t_res = time.time()
        if d.check(tag + '_resume_running_after_new_arm', d.mapping('resume', 'RUNNING', 6), (d.gate['mapping'], d.events[-3:])):
            moved = d.until(lambda: d.travelled(t_res) > 0.15, 45)
            d.check(tag + '_moves_after_resume', moved, (round(d.travelled(t_res), 2), d.gate_latches(t_res), d.gate['last_invalidation']))
            got = d.until(lambda: d.frontier_progress(t_res), 90)
            d.check(tag + '_new_frontier_goal_succeeded', got, d.frontier_summary(t_res))
            after = {'recovered': bool(got), 'frontier': d.frontier_summary(t_res), 'gt_m': round(d.travelled(t_res), 2),
                     'mismatch': d.mismatch(t_res), 'seconds': round(time.time() - t_res, 1), 'safety_states': d.gate_latches(t_res)}
    else:
        d.check(tag + '_new_arm', False, (d.gate.get('last_reject'), d.gate['block_reasons']))
    if d.gate['mapping'] != 'STOPPED':
        d.check(tag + '_stop', d.mapping('stop', 'STOPPED', 25), d.gate['mapping'])
    r = d.save('a3_' + tag + '_map')
    d.check(tag + '_save', bool(r) and r.get('ok') is True, r)
    d.operator(op='disarm')
    d.spin(1.5)
    mv = d.motion_outside_authority()
    d.check('all_motion_within_gate_goals', mv['outside_gate_goal'] == 0, mv)
    d.metrics({'fault': stop_info, 'after_recovery': after, 'area_before_fault': area_before,
               'mismatch_whole': d.mismatch(ts), 'total_s': round(time.time() - ts, 1)})


def scen_reload(d):
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    ok = d.until(lambda: d.gate and d.gate.get('map') and d.gate['map']['live'] is False and d.map is not None, 90)
    d.spin(3.0)
    d.check('saved_map_loaded', ok and d.gate['map']['map_id'] == saved['map_id'], d.gate and d.gate.get('map'))
    t0 = time.time()
    c_loaded = classify(np.asarray(d.map.data, dtype=np.int16).reshape(d.map.info.height, d.map.info.width))
    c_pgm, meta = pgm_classes(saved['yaml'])
    snap = np.load(os.path.join(OUT, 'map_at_final_save.npz'))
    c_saved = classify(snap['data'])
    same = c_loaded.shape == c_pgm.shape == c_saved.shape
    res = {'reloaded': counts(c_loaded), 'pgm': counts(c_pgm), 'at_save': counts(c_saved), 'same_shape': same,
           'reload_vs_save_mismatch': int((c_loaded != c_saved).sum()) if same else None,
           'reload_vs_pgm_mismatch': int((c_loaded != c_pgm).sum()) if same else None}
    d.check('reload_unknown_free_occupied_preserved', same and res['reload_vs_save_mismatch'] == 0 and res['reloaded']['unknown'] > 0, res)
    d.spin(3.0)
    d.check('no_motion_during_reload', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    json.dump(res, open(os.path.join(OUT, 'a3_metrics_reload.json'), 'w'), indent=1)


def main():
    rclpy.init()
    d = A3()
    try:
        if SCEN == 'a3map' and d.ready(150):
            scen_a3map(d)
        elif SCEN == 'a3fault' and d.ready(150):
            scen_fault(d, 'scan_stop', 'scan_cont', 'lidar_loss')
        elif SCEN == 'a3loc' and d.ready(150):
            scen_fault(d, 'f4_stop', 'f4_cont', 'f4_loss')
        elif SCEN == 'a3link' and d.ready(150):
            scen_fault(d, 'relay_kill', 'relay_start', 'relay_loss')
        elif SCEN == 'reload':
            scen_reload(d)
    except Exception as exc:                                   # 시험 도구의 실패도 FAIL로 남긴다
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
        try:
            d.metrics({'aborted': repr(exc)})
        except Exception:                                      # noqa: BLE001
            traceback.print_exc()
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(os.path.join(OUT, f'result_{SCEN}.json'), 'w'), ensure_ascii=False, indent=1)
    print('D5_A3', SCEN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
