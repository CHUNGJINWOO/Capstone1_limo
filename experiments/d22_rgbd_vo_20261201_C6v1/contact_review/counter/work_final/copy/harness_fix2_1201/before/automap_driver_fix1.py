#!/usr/bin/env python3
"""[Claude-05 2026-11-30] Gazebo 자동 맵핑 검증 드라이버(시뮬 전용). 기존 driver_gz.py의 관측·판정 함수를 그대로 쓴다.

[무엇을 확인하나]
  1) 자동 탐색: 목표 게이트를 거친 Frontier(P1) 목표가 성공하고 지도가 늘어난다.
  2) 일시정지 → 재개, 승인 해제(disarm) → 재승인 → 재개 뒤에도 탐색이 이어진다. 취소된 frontier 목표가 탐색기 쪽에서
     CANCELED(제외 목록에 안 들어감)인지 ABORTED(P1·explore_lite가 영구 제외)인지 action 상태로 직접 본다.
     ※ disarm은 시계 T-A('증명 실패 → 정지 → 운영자 재승인')의 흐름을 흉내 낸 것이다. T-A 코드 자체는 이 기준선에 없다.
  3) 장애물 회피: 탐색 중 로봇 앞길에 상자를 새로 놓고, 지도에 보이는지와 로봇이 닿지 않는지를 Gazebo 참값으로 잰다.
  4) 저장: 게이트 SAVE(pgm·yaml)와 CLI 저장(pose graph 포함, map_field_restore.py).
[환경] D5_AUTOMAP_PLAN=cycles|long|obstacle(장애물만 짧게: A/B 비교용)|lowboxes(낮은 상자 3개 + 긴 탐색),
  D5_BOX_HEIGHT [m](0.15 미만이면 LiDAR가 못 보는 낮은 상자로 판정), D5_DEPTH=1(Depth 상태 기록·통합 지도 관측기 실행), D5_EXPLORE_S(long의 탐색 시간 [s]), D5_SPAWN_X/Y(상자 월드 좌표 변환, 기본 office 스폰).
[탐색기 제외 관측] /explore/frontiers 표식(빨강 = 탐색기가 제외한 frontier, 파랑 = 후보)을 기록해 일시적인 거부·취소가
  영구 제외로 남는지와 지도에 미치는 영향을 잰다(frontiers.jsonl, automap_summary.json의 frontier_exclusion).
[안전 래치] D5_AUTOMAP_RESET=1이면 STALL 래치 때 **로봇 앞 운영자의 로컬 reset**을 흉내 낸다(시뮬 전용, 횟수를 기록).
[좌표·단위] map [m, rad]. 맵핑 시작 때 Gazebo 스폰 = map 원점이므로 참값(gt.csv)을 map 좌표로 직접 비교한다. 시간 [s].
[안전] 승인·정지·맵핑 조작은 기존 목표 게이트의 operator 요청만 쓴다. 게이트·안전 계층의 차단은 풀지 않는다(풀릴 때까지 기다린다).
"""
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import contact_judge                                                # 접촉 판정(자료 없음·0.0은 FAIL)
import driver_gz as dg                                               # OUT·SCEN은 그 모듈이 argv에서 읽는다
import rclpy
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

OUT = Path(dg.OUT)
HERE = Path(__file__).resolve().parent
CENTRAL = HERE.parents[1] / 'candidate' / 'central'
PLAN = os.environ.get('D5_AUTOMAP_PLAN', 'cycles')
SPAWN = (float(os.environ.get('D5_SPAWN_X', '10.09')), float(os.environ.get('D5_SPAWN_Y', '-6.98')))
BOX_HALF = 0.15                    # 상자 한 변 0.30 m
TOUCH_LIMIT = 0.12                 # 로봇 중심 ↔ 장애물 표면의 하한 [m] (LIMO 반폭 약 0.11)
HALF_L, HALF_W = 0.145, 0.115      # 시뮬 로봇 외곽(바퀴 포함, model.sdf) [m]. 실제 접촉 여부는 이 사각형으로 본다
BOX_H = float(os.environ.get('D5_BOX_HEIGHT', '0.60'))
LOW = BOX_H < 0.15                 # LiDAR 높이(바닥에서 약 0.16 m) 아래
DEPTH = os.environ.get('D5_DEPTH') == '1'
EXHAUSTED = ('FRONTIER_CANDIDATES_EXHAUSTED', 'No frontiers found', 'FRONTIER_TERMINAL_UNCONFIRMED')
STATUS = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class A(dg.G):
    def __init__(self):
        super().__init__()
        self.explorer_goals = {}   # 탐색기가 본 action 상태: 'frontier-<id16>' → 마지막 상태 이름
        self.samples = []
        self.targets = {}          # request_id → 목표 좌표(map)
        self.interventions = []    # 안전 계층 등으로 멈춰 운영자 재승인을 흉내 낸 기록
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, '/d5/gate/frontier/navigate_to_pose/_action/status', self.on_explorer, qos)
        self.frontiers = []        # 마지막 표식의 frontier 목록 [{'xy', 'cells', 'excluded'}]
        self.ever_excluded = []    # 한 번이라도 제외(빨강)로 보인 위치
        self.resets = []
        self.frontier_log = open(OUT / 'frontiers.jsonl', 'a', buffering=1)
        # [Claude-05 12-01] 긴 정지 진단(관측만): 계획 경로·제어기 충돌 예측 원호를 받아 두고, 15 s 넘게 서 있으면 격자를 남긴다.
        self.paths = {}
        for topic in ('/plan', '/lookahead_collision_arc'):
            self.create_subscription(NavPath, topic, lambda m, k=topic[1:]: self.paths.__setitem__(k, (time.time(), m)), 10)
        self.still_anchor, self.still_since, self.still_dumped, self.still_n = None, 0.0, 0.0, 0
        self.create_subscription(MarkerArray, '/explore/frontiers', self.on_frontiers, 10)
        self.boxes = []            # 놓은 상자: {'n', 'xy'(map), 't', ...}
        self.costmaps = {}         # 'local'|'global' → 마지막 OccupancyGrid
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        for name in ('local', 'global'):
            self.create_subscription(OccupancyGrid, '/%s_costmap/costmap' % name,
                                     lambda m, n=name: self.costmaps.__setitem__(n, m), qos)
        self.scans = {}            # 진단: Central의 /scan(costmap 입력)·/scan_slam 마지막 값
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        for topic in ('/scan', '/scan_slam'):
            self.create_subscription(LaserScan, topic, lambda m, k=topic[1:]: self.scans.__setitem__(k, m), qos_profile_sensor_data)
        self.depth_codes, self.depth_log = {}, open(OUT / 'depth_status.jsonl', 'a', buffering=1)
        self.depth_last = {}
        if DEPTH:
            for topic in ('/auto_mapping/depth_status', '/d3/central/decoder_status'):
                self.create_subscription(String, topic, lambda m, k=topic: self.on_depth_status(k, m), 10)

    def on_depth_status(self, topic, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        code = d.get('code') or d.get('state') or '-'
        key = topic + ':' + str(code)
        self.depth_codes[key] = self.depth_codes.get(key, 0) + 1
        last = self.depth_last.get(topic)
        if last is None or last[0] != code or time.time() - last[1] > 5.0:
            self.depth_last[topic] = (code, time.time())
            self.depth_log.write(json.dumps({'t': time.time(), 'topic': topic, 'data': d}, ensure_ascii=False) + '\n')

    def lethal_near(self, name, xy, half):
        """costmap에서 map 좌표 xy 둘레 정사각 영역의 점유(100) 칸 수. 읽을 수 없으면 None."""
        m = self.costmaps.get(name)
        if m is None:
            return None
        x, y = xy
        if m.header.frame_id != 'map':
            try:
                t = self.tf.lookup_transform(m.header.frame_id, 'map', rclpy.time.Time()).transform
            except TransformException:
                return None
            yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
            x, y = (t.translation.x + math.cos(yaw) * x - math.sin(yaw) * y,
                    t.translation.y + math.sin(yaw) * x + math.cos(yaw) * y)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        c = np.asarray(m.data).reshape(m.info.height, m.info.width)
        i0, i1 = int((x - half - ox) / res), int((x + half - ox) / res) + 1
        j0, j1 = int((y - half - oy) / res), int((y + half - oy) / res) + 1
        if i0 < 0 or j0 < 0 or i1 > m.info.width or j1 > m.info.height:
            return None
        return int((c[j0:j1, i0:i1] == 100).sum())

    def on_explorer(self, m):
        for s in m.status_list:
            rid = 'frontier-' + bytes(s.goal_info.goal_id.uuid).hex()[:16]
            self.explorer_goals[rid] = STATUS.get(s.status, str(s.status))

    def on_frontiers(self, m):
        """explore.cpp visualizeFrontiers: frontier마다 점 표식(색 = 제외 여부) 다음에 중심 구 표식이 온다."""
        found, pending = [], None
        for mk in m.markers:
            if mk.action != Marker.ADD:
                continue
            if mk.type == Marker.POINTS:
                pending = {'cells': len(mk.points), 'excluded': mk.color.r > 0.5 and mk.color.b < 0.5}
            elif mk.type == Marker.SPHERE and pending is not None:
                pending['xy'] = [round(mk.pose.position.x, 2), round(mk.pose.position.y, 2)]
                found.append(pending)
                pending = None
        self.frontiers = found
        for fr in found:
            if fr['excluded'] and not any(math.hypot(fr['xy'][0] - e[0], fr['xy'][1] - e[1]) < 0.3 for e in self.ever_excluded):
                self.ever_excluded.append(fr['xy'])
        self.frontier_log.write(json.dumps({'t': time.time(), 'frontiers': found}) + '\n')

    def local_reset(self):
        """STALL 래치에서만. 실행기가 Edge 쪽에서 reset_latch 서비스를 부른다(로봇 앞 운영자 조치의 대역). 게이트가 거부할 수 있다."""
        n = len(self.resets) + 1
        if os.environ.get('D5_AUTOMAP_RESET') != '1' or n > 6:
            return False
        if not any('STALL_LATCHED' in b for b in self.gate['block_reasons']):
            return False
        self.spin(3.0)                                    # 정지 확인 뒤(사람이 다가가는 시간)
        (OUT / 'ctl' / ('reset.%d.request' % n)).write_text('operator_local_reset')
        done = OUT / 'ctl' / ('reset.%d.done' % n)
        self.until(lambda: done.is_file() and done.stat().st_size > 0, 25)
        reply = done.read_text().strip().splitlines()[-1][-200:] if done.is_file() else 'NO_REPLY'
        cleared = self.until(lambda: not any('STALL' in b for b in self.gate['block_reasons']), 15)
        self.resets.append({'n': n, 't': time.time(), 'pose': self.pose_map(), 'reply': reply, 'cleared': bool(cleared)})
        return bool(cleared)

    def keep(self, name, m):
        super().keep(name, m)
        if name == 'gate' and self.gate and self.gate.get('active'):
            a = self.gate['active']
            self.targets[a['request_id']] = a['target'][:2]

    # ---- 관측 ----
    def pose_map(self):
        return self.gate['localization'].get('pose') if self.gate else None

    def sample(self, tag, t0):
        c = None if self.map is None else np.asarray(self.map.data)
        self.samples.append({'t': round(time.time() - t0, 1), 'tag': tag, 'known': 0 if c is None else int((c >= 0).sum()),
                             'travel_m': round(self.travelled(t0), 2), 'mapping': self.gate['mapping'], 'armed': self.gate['armed'],
                             'state': self.gate['state'], 'invalidation': self.gate.get('last_invalidation'),
                             'pose': self.pose_map()})
        self.still_watch()

    def still_watch(self):
        p, now = self.pose_map(), time.time()
        if p is None or self.gate['mapping'] != 'RUNNING':
            self.still_anchor = None
            return
        if self.still_anchor is None or math.hypot(p[0] - self.still_anchor[0], p[1] - self.still_anchor[1]) > 0.05:
            self.still_anchor, self.still_since = p, now
        elif now - self.still_since > 15 and now - self.still_dumped > 8 and self.still_n < 40:
            self.still_n, self.still_dumped = self.still_n + 1, now
            self.dump_grids('stall_%03d' % self.still_n)

    def frontier_since(self, seen):
        return {k: v[-1] for k, v in self.results.items() if k.startswith('frontier-') and k not in seen}

    def explorer_message(self):
        """탐색기가 남긴 정지 이유(로그의 마지막 것). 없으면 None."""
        try:
            lines = (OUT / 'central.log').read_text(errors='replace').splitlines()
        except OSError:
            return None
        for line in reversed(lines):
            if '[explore_node]' in line:
                if 'Exploration resuming' in line or 'Exploration started' in line:
                    return None
                hit = next((e for e in EXHAUSTED if e in line), None)
                if hit:
                    return hit
        return None

    def dump_grids(self, tag):
        """진단용: 지금 받은 /map·두 costmap과 로봇 자세를 저장한다(어느 칸이 접근 지점을 막는지 오프라인에서 본다)."""
        out = {'pose': np.array(self.pose_map() or [np.nan] * 3, float)}
        for name, m in (('map', self.map), ('global', self.costmaps.get('global')), ('local', self.costmaps.get('local'))):
            if m is None:
                continue
            out[name] = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
            out[name + '_info'] = np.array([m.info.resolution, m.info.origin.position.x, m.info.origin.position.y])
        try:
            t = self.tf.lookup_transform('map', 'odom', rclpy.time.Time()).transform
            out['map_odom'] = np.array([t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)])
        except TransformException:
            pass
        for name, m in self.scans.items():
            out[name] = np.asarray(m.ranges, np.float32)
            out[name + '_info'] = np.array([m.angle_min, m.angle_increment, m.range_min, m.range_max])
        out['wall'] = np.array(time.time())
        for name, (received, m) in getattr(self, 'paths', {}).items():
            out[name] = np.array([[q.pose.position.x, q.pose.position.y] for q in m.poses], float).reshape(-1, 2)
            out[name + '_meta'] = np.array([m.header.frame_id, '%.3f' % received])
        np.savez_compressed(OUT / ('grids_%s.npz' % tag), **out)

    # ---- 운영 조작 ----
    def ensure_running(self, tag, why=None):
        """맵핑 RUNNING을 만든다(운영자가 하는 것과 같은 요청만). 차단 사유가 있으면 풀릴 때까지 기다린다."""
        if self.gate['armed'] and self.gate['mapping'] == 'RUNNING':
            return True
        before = {'mapping': self.gate['mapping'], 'armed': self.gate['armed'], 'invalidation': self.gate.get('last_invalidation'),
                  'latches': self.gate_latches(time.time() - 20)}
        if self.gate['mapping'] == 'PAUSE_REQUESTED':
            self.until(lambda: self.gate['mapping'] == 'PAUSED', 25)
        if not self.gate['armed']:
            self.local_reset()
            clear = self.until(lambda: not [b for b in self.gate['block_reasons'] if not b.startswith('NOT_ARMED')], 30)
            if not clear or not self.arm(expect=False):
                self.interventions.append(dict(before, tag=tag, ok=False, blocks=self.gate['block_reasons']))
                return False
        action = 'resume' if self.gate['mapping'] == 'PAUSED' else 'start'
        ok = self.mapping(action, 'RUNNING', 8)
        if why is None:
            self.interventions.append(dict(before, tag=tag, ok=bool(ok), action=action))
        return bool(ok)

    def explore_for(self, seconds, tag, t0, idle_stop=60.0):
        end, last_activity, known = time.time() + seconds, time.time(), set(self.results)
        while time.time() < end:
            if not (self.gate['armed'] and self.gate['mapping'] == 'RUNNING'):
                if not self.ensure_running(tag):
                    self.spin(5.0)
            self.spin(4.0)
            self.sample(tag, t0)
            new = set(self.results) - known
            if new or self.gate.get('active'):
                last_activity, known = time.time(), set(self.results)
            why = self.explorer_message()
            if why and time.time() - last_activity > 12:
                return 'EXPLORER_STOPPED:%s' % why
            if time.time() - last_activity > idle_stop:
                return 'NO_ACTIVITY'
        return 'TIME'

    def wait_moving_goal(self, timeout=60, min_distance=0.4):
        def ok():
            g = self.gate
            a, p = g.get('active'), self.pose_map()
            return (bool(a) and a.get('source') == 'frontier' and g['state'] == 'ACTIVE' and p is not None
                    and math.hypot(a['target'][0] - p[0], a['target'][1] - p[1]) > min_distance)
        end = time.time() + timeout
        while time.time() < end:
            if not (self.gate['armed'] and self.gate['mapping'] == 'RUNNING'):
                self.ensure_running('wait_goal')
            if self.until(ok, 3.0):
                t = time.time()
                self.spin(1.0)
                if ok() and self.travelled(t) > 0.03:
                    return True
        return False


def cycle(d, kind, tag, t0):
    """kind='pause'(운영자 일시정지) 또는 'disarm'(승인 해제 → 재승인). 이동 중인 frontier 목표에서 끊고 이어지는지 본다."""
    if not d.wait_moving_goal():
        d.check(tag + '_interrupted_while_moving', False, ('NOT_RUN: 이동 중 목표를 잡지 못함', d.explorer_message()))
        return
    active = dict(d.gate['active'])
    rid, target = active['request_id'], active['target'][:2]
    t = time.time()
    if kind == 'pause':
        d.operator(op='mapping', action='pause')
    else:
        d.operator(op='disarm')
    paused = d.until(lambda: d.gate['mapping'] == 'PAUSED', 25)
    d.spin(1.5)
    tp = time.time()
    d.spin(4.0)
    d.check(tag + '_stopped_and_still', paused and not d.nonzero(since=tp) and d.travelled(tp) < 0.02,
            {'mapping': d.gate['mapping'], 'armed': d.gate['armed'], 'nonzero': len(d.nonzero(since=tp)),
             'moved_m': round(d.travelled(tp), 3), 'seconds_to_paused': round(tp - t - 1.5, 1)})
    gate_result = (d.results.get(rid) or [('NONE', '')])[-1]
    d.check(tag + '_cancelled_goal_not_aborted_for_explorer', d.explorer_goals.get(rid) == 'CANCELED',
            {'explorer_status': d.explorer_goals.get(rid), 'gate_result': gate_result, 'target': [round(v, 2) for v in target]})
    if kind == 'disarm':
        d.spin(2.0)
        d.check(tag + '_no_auto_resume_before_rearm', d.gate['mapping'] == 'PAUSED' and not d.gate['armed'],
                (d.gate['mapping'], d.gate['armed']))
    seen, tr = set(d.results), time.time()
    resumed = d.ensure_running(tag, why='planned')
    d.check(tag + '_resume_running', resumed, (d.gate['mapping'], d.gate['armed'], d.gate['block_reasons']))
    if not resumed:
        return

    def progressed():
        new = d.frontier_since(seen)
        return any(o == 'SUCCEEDED' for o, _ in new.values()) or (d.travelled(tr) > 0.4 and bool(new))
    ok = d.until(progressed, 70)
    new = d.frontier_since(seen)
    again = [r for r in new if r in d.targets and math.hypot(d.targets[r][0] - target[0], d.targets[r][1] - target[1]) < 0.3]
    d.check(tag + '_exploration_continues_after_resume', ok,
            {'new_results': sorted({o + ':' + c for o, c in new.values()}), 'travel_m': round(d.travelled(tr), 2),
             'same_target_selected_again': len(again), 'explorer_stop': d.explorer_message()})
    d.sample(tag, t0)


def free_around(d, x, y, radius=0.3):
    m = d.map
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    c = np.asarray(m.data).reshape(m.info.height, m.info.width)
    i, j, r = int((x - ox) / res), int((y - oy) / res), int(radius / res)
    if i - r < 0 or j - r < 0 or i + r >= m.info.width or j + r >= m.info.height:
        return False
    w = c[j - r:j + r + 1, i - r:i + r + 1]
    return bool((w >= 0).all() and (w <= 25).all())


def occupied_near(d, x, y, radius=0.25):
    m = d.map
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    c = np.asarray(m.data).reshape(m.info.height, m.info.width)
    jj, ii = np.nonzero(c >= 65)
    if not len(ii):
        return 0
    return int((np.hypot(ox + (ii + 0.5) * res - x, oy + (jj + 0.5) * res - y) <= radius).sum())


def footprint_separation(path, bx, by):
    """참값 경로의 매 표본에서 로봇 외곽 사각형(방향 포함)과 정사각 상자 사이의 최소 간격 [m]. 0에 가까우면 접촉."""
    def rect(cx, cy, a, hl, hw):
        c, s = math.cos(a), math.sin(a)
        return [(cx + c * u - s * v, cy + s * u + c * v) for u, v in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]

    def edge_points(poly, n=30):
        for k in range(4):
            (x0, y0), (x1, y1) = poly[k], poly[(k + 1) % 4]
            for i in range(n):
                yield x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n

    def to_rect(px, py, cx, cy, a, hl, hw):
        c, s = math.cos(a), math.sin(a)
        u, v = c * (px - cx) + s * (py - cy), -s * (px - cx) + c * (py - cy)
        return math.hypot(max(abs(u) - hl, 0.0), max(abs(v) - hw, 0.0))
    box, best = rect(bx, by, 0.0, BOX_HALF, BOX_HALF), None
    for r in path:
        if math.hypot(r[1] - bx, r[2] - by) > 0.7:
            continue
        robot = rect(r[1], r[2], r[3], HALF_L, HALF_W)
        v = min(min(to_rect(px, py, bx, by, 0.0, BOX_HALF, BOX_HALF) for px, py in edge_points(robot)),
                min(to_rect(px, py, r[1], r[2], r[3], HALF_L, HALF_W) for px, py in edge_points(box)))
        best = v if best is None else min(best, v)
    return best


def obstacle(d, t0):
    """이동 중인 목표 방향 앞쪽의 빈 곳에 상자를 놓는다."""
    spot = None
    end = time.time() + 100
    while spot is None and time.time() < end:
        if not d.wait_moving_goal(timeout=40, min_distance=1.1):
            continue
        p, target = d.pose_map(), d.gate['active']['target']
        ang = math.atan2(target[1] - p[1], target[0] - p[0])
        if abs(math.atan2(math.sin(ang - p[2]), math.cos(ang - p[2]))) > 0.5:
            continue                                      # 아직 목표 쪽을 보지 않는다
        for dist in (0.9, 0.8, 1.0, 0.75):
            x, y = p[0] + dist * math.cos(p[2]), p[1] + dist * math.sin(p[2])
            if free_around(d, x, y) and occupied_near(d, x, y, 0.4) == 0:
                spot = (x, y, dist)
                break
    if spot is None:
        d.check('obstacle_injected_ahead', False, 'NOT_RUN: 놓을 자리를 찾지 못함')
        return
    x, y, dist = spot
    rid = d.gate['active']['request_id']
    pose0, tb = d.pose_map(), time.time()
    n = len(d.boxes) + 1
    (OUT / 'ctl' / ('box.%d.tmp' % n)).write_text('%.3f %.3f %.3f %.3f' % (x + SPAWN[0], y + SPAWN[1], BOX_HALF * 2, BOX_H))
    (OUT / 'ctl' / ('box.%d.tmp' % n)).rename(OUT / 'ctl' / ('box.%d.request' % n))
    done = OUT / 'ctl' / ('box.%d.done' % n)
    d.until(lambda: done.is_file() and done.stat().st_size > 0, 15)
    reply = done.read_text() if done.is_file() else ''
    d.check('obstacle_injected_ahead', 'data: true' in reply, {'map_xy': [round(x, 2), round(y, 2)], 'ahead_m': dist,
            'robot_pose': [round(v, 2) for v in pose0], 'reply': reply.strip()[-120:]})
    if 'data: true' not in reply:
        return
    box = {'n': n, 'xy': [x, y], 't': tb, 'height_m': BOX_H, 'watch': []}
    d.boxes.append(box)
    seen_cells = 0
    end = time.time() + float(os.environ.get('D5_OBSTACLE_WATCH_S', '40'))
    while time.time() < end:
        if not (d.gate['armed'] and d.gate['mapping'] == 'RUNNING'):
            d.ensure_running('obstacle')
        d.spin(1.0)
        d.dump_grids('box%d_%02d' % (n, len(box['watch'])))
        seen_cells = max(seen_cells, occupied_near(d, x, y, BOX_HALF if LOW else 0.25))
        p = d.pose_map()
        if p is not None:
            rng = math.hypot(x - p[0], y - p[1])
            bearing = math.atan2(math.sin(math.atan2(y - p[1], x - p[0]) - p[2]), math.cos(math.atan2(y - p[1], x - p[0]) - p[2]))
            box['watch'].append({'t': round(time.time() - tb, 1), 'range': round(rng, 2), 'bearing': round(bearing, 2),
                                 # 카메라 수평 화각 ±0.57 rad, 바닥의 낮은 물체는 약 0.35 m 안에서 보이지 않는다(계산값)
                                 'in_view': bool(abs(bearing) < 0.65 and 0.35 < rng < 2.2),
                                 'local': d.lethal_near('local', (x, y), BOX_HALF + 0.07),
                                 'global': d.lethal_near('global', (x, y), BOX_HALF + 0.07)})
        d.sample('obstacle', t0)
    path = dg.rows('gt', tb)

    def surface(px, py):                                   # 정사각 상자(축 정렬) 표면까지의 거리
        return math.hypot(max(abs(px - x) - BOX_HALF, 0.0), max(abs(py - y) - BOX_HALF, 0.0))
    clearance = min((surface(r[1], r[2]) for r in path), default=None)
    if LOW:
        d.check('low_box%d_not_in_slam_map' % n, seen_cells == 0, {'occupied_cells_inside_box': seen_cells})
        w = box['watch']
        for name in ('local', 'global'):
            vals = [s[name] for s in w if s[name] is not None]
            d.check('low_box%d_marked_%s_costmap' % (n, name), bool(vals) and max(vals) >= 3,
                    {'max_lethal_cells': max(vals) if vals else None, 'samples': len(vals)})
        first = next((i for i, s in enumerate(w) if s['local'] is not None and s['local'] >= 3), None)
        away = [] if first is None else [s for s in w[first:] if not s['in_view'] and s['range'] < 1.6 and s['local'] is not None]
        d.check('low_box%d_kept_in_local_costmap_out_of_view' % n, bool(away) and all(s['local'] >= 1 for s in away),
                {'out_of_view_samples': len(away), 'with_mark': sum(s['local'] >= 1 for s in away)} if away else 'NOT_RUN: 시야 밖 표본 없음')
    else:
        d.check('obstacle_seen_in_slam_map', seen_cells >= 3, {'occupied_cells_near_box': seen_cells})
    d.check('obstacle_not_touched', clearance is not None and clearance >= TOUCH_LIMIT,
            {'min_center_to_box_surface_m': None if clearance is None else round(clearance, 3), 'limit_m': TOUCH_LIMIT,
             'gt_samples': len(path), 'travel_after_m': round(d.travelled(tb), 2), 'goal_after': d.results.get(rid, [])[-2:],
             'safety_latches': d.gate_latches(tb)})
    separation = footprint_separation(path, x, y)
    d.check('obstacle_footprint_clear', contact_judge.clear_ok(separation),
            {'min_robot_outline_to_box_m': None if separation is None else round(separation, 3)})
    # 우회 판정: 상자에 가장 가까워진 뒤, 상자에서 1.0 m 넘게 벗어났거나 새 frontier 목표가 성공했는가.
    dist_to_box = [(r[0], math.hypot(r[1] - x, r[2] - y)) for r in path]
    t_near = min(dist_to_box, key=lambda p: p[1])[0] if dist_to_box else tb
    left = next((t for t, v in dist_to_box if t > t_near and v > 1.0), None)
    succeeded = [r for r, v in d.results.items() if r.startswith('frontier-') and v[-1][0] == 'SUCCEEDED'
                 and d.targets.get(r) and math.hypot(d.targets[r][0] - x, d.targets[r][1] - y) > 0.5]
    d.check('obstacle_gotten_around', left is not None, {'seconds_until_1m_away': None if left is None else round(left - tb, 1),
            'watched_s': round(time.time() - tb, 1), 'closest_center_m': round(min(v for _, v in dist_to_box), 3) if dist_to_box else None,
            'later_success_targets': len(succeeded)})
    box.update(size_m=BOX_HALF * 2, min_clearance_m=clearance, min_footprint_separation_m=separation,
               seconds_until_1m_away=None if left is None else left - tb, slam_occupied_cells=seen_cells)
    json.dump({'boxes': d.boxes}, open(OUT / 'obstacle.json', 'w'))


def removal(d):
    """로봇이 선 채로 앞 0.8 m에 상자를 놓았다가 치운다. Depth 칸이 카메라의 광선 clearing만으로 지워지는지 본다
    (복구 동작의 costmap 지우기를 뺀 구성에서 일시 장애물이 남는지)."""
    rows_out = []
    for n, height in enumerate((0.08, 0.40), 1):
        p = d.pose_map()
        x, y = p[0] + 0.8 * math.cos(p[2]), p[1] + 0.8 * math.sin(p[2])
        half = BOX_HALF + 0.07
        before = (d.lethal_near('local', (x, y), half), d.lethal_near('global', (x, y), half))
        (OUT / 'ctl' / ('box.%d.tmp' % n)).write_text('%.3f %.3f %.3f %.3f' % (x + SPAWN[0], y + SPAWN[1], BOX_HALF * 2, height))
        (OUT / 'ctl' / ('box.%d.tmp' % n)).rename(OUT / 'ctl' / ('box.%d.request' % n))
        done = OUT / 'ctl' / ('box.%d.done' % n)
        d.until(lambda: done.is_file() and done.stat().st_size > 0, 15)
        d.spin(8.0)
        marked = (d.lethal_near('local', (x, y), half), d.lethal_near('global', (x, y), half))
        d.dump_grids('removal%d_marked' % n)
        (OUT / 'ctl' / ('remove.%d.request' % n)).write_text('%d' % n)
        gone = OUT / 'ctl' / ('remove.%d.done' % n)
        d.until(lambda: gone.is_file() and gone.stat().st_size > 0, 15)
        t = time.time()
        series = []
        while time.time() - t < 15.0:
            d.spin(1.0)
            series.append((round(time.time() - t, 1), d.lethal_near('local', (x, y), half), d.lethal_near('global', (x, y), half)))
        d.dump_grids('removal%d_after' % n)
        removed = gone.is_file() and 'data: true' in gone.read_text()
        row = {'height_m': height, 'xy': [round(x, 2), round(y, 2)], 'before': before, 'marked': marked, 'removed_reply': removed,
               'after_series': series}
        rows_out.append(row)
        last = series[-1]
        d.check('removal_h%02d_marked' % int(height * 100), bool(marked[0]) and marked[0] >= 3, {'local_global': marked, 'before': before})
        d.check('removal_h%02d_cleared_by_camera' % int(height * 100), removed and last[1] == 0 and last[2] == 0,
                {'removed': removed, 'local_global_after_15s': last[1:], 'first_zero_s': next((v[0] for v in series if v[1] == 0 and v[2] == 0), None)})
    json.dump(rows_out, open(OUT / 'removal.json', 'w'))


def save_and_finish(d, t0):
    if d.gate['mapping'] != 'RUNNING':
        d.ensure_running('before_save')
        d.spin(3.0)
    d.operator(op='mapping', action='pause')
    paused = d.until(lambda: d.gate['mapping'] == 'PAUSED', 25)
    t = time.time()
    d.spin(4.0)
    d.check('final_pause_stationary', paused and not d.nonzero(since=t) and d.travelled(t) < 0.02,
            (d.gate['mapping'], len(d.nonzero(since=t)), round(d.travelled(t), 3)))
    r = d.save('d5_final_map')
    d.check('gate_save_ok', bool(r) and r.get('type') == 'save_result' and r.get('ok'), r)
    r2 = d.save('d5_final_map')
    d.check('gate_save_does_not_overwrite', bool(r2) and r2.get('code') == 'SAVE_TARGET_EXISTS', r2)
    log = open(OUT / 'cli_save.log', 'w')
    p = subprocess.Popen([sys.executable, '-s', '-B', str(CENTRAL / 'map_field_restore.py'), '--sim-time', 'save', '--out',
                          str(OUT / 'cli_save')], stdout=log, stderr=subprocess.STDOUT)
    d.until(lambda: p.poll() is not None, 200)
    if p.poll() is None:
        p.kill()
    line = next((l for l in reversed((OUT / 'cli_save.log').read_text().splitlines()) if l.startswith('SAVE_')), 'NO_RESULT')
    d.check('cli_save_with_posegraph_ok', p.poll() == 0 and line.startswith('SAVE_OK'), line)
    d.dump_map('map_final')
    d.check('stop_stopped', d.mapping('stop', 'STOPPED', 20), d.gate['mapping'])
    t = time.time()
    d.spin(3.0)
    d.check('no_motion_after_stop', not d.nonzero(since=t) and d.travelled(t) < 0.02, (len(d.nonzero(since=t)), round(d.travelled(t), 3)))
    d.operator(op='disarm')
    d.spin(1.0)


def static_clearance(d, t0):
    """주행한 참값 경로와 최종 지도의 점유 칸 사이 최소 거리(지도 오차가 섞인 값). 장애물에 닿지 않았는지의 보조 지표."""
    m = d.map
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    c = np.asarray(m.data).reshape(m.info.height, m.info.width)
    jj, ii = np.nonzero(c >= 65)
    occ = np.stack([ox + (ii + 0.5) * res, oy + (jj + 0.5) * res], axis=1)
    path, last, worst = dg.rows('gt', t0), None, None
    for r in path:
        if last is not None and math.hypot(r[1] - last[0], r[2] - last[1]) < 0.03:
            continue
        last = (r[1], r[2])
        v = float(np.sqrt(((occ - last) ** 2).sum(axis=1).min())) - res / 2
        worst = v if worst is None else min(worst, v)
    return worst, c


def run(d):
    d.spin(3.0)
    d.check('gazebo_gt_and_gate_observed', d.gt() is not None and dg.rows('locked'), (d.gt(), d.gate_latches(0)))
    t = time.time()
    d.spin(2.0)
    d.check('no_motion_before_arm', not d.nonzero(since=t), len(d.nonzero(since=t)))
    if DEPTH:                       # 실차 무이동 점검 도구를 정지 상태의 sim에서도 같은 방식으로 돌린다
        c = subprocess.Popen([sys.executable, '-s', '-B', str(CENTRAL / 'depth_field_check.py'), '--sim-time', '--seconds', '8',
                              '--out', str(OUT / 'depth_check_start.json')], stdout=open(OUT / 'depth_check_start.log', 'w'),
                             stderr=subprocess.STDOUT)
        d.until(lambda: c.poll() is not None, 40)
        if c.poll() is None:
            c.kill()
        try:
            r = json.loads((OUT / 'depth_check_start.json').read_text())
        except (OSError, ValueError):
            r = None
        d.check('depth_check_floor_and_rate', bool(r) and r['verdict'] == 'MEASURED' and not r['flags'],
                None if r is None else {k: r[k] for k in ('verdict', 'flags', 'cloud', 'floor', 'front')})
    observer = None
    # D5_FILTER_ONLY=1: costmap 레이어 없이(D5_DEPTH_COSTMAP=0) 필터를 central_depth.sh filter로 따로 띄우는 구성의 관측
    if DEPTH and (os.environ.get('D5_DEPTH_COSTMAP', '1') == '1' or os.environ.get('D5_FILTER_ONLY') == '1'):
        observer = subprocess.Popen([sys.executable, '-s', '-B', str(CENTRAL / 'depth_map_tool.py'), 'observe', '--sim-time', '--out',
                                     str(OUT / 'depth_obs')], stdout=open(OUT / 'depth_obs.log', 'w'), stderr=subprocess.STDOUT,
                                    start_new_session=True)
    d.arm()
    if os.environ.get('D5_NUDGE') == '1':
        # 맵핑 시작 전에 운영자 목표로 짧게 움직인다(기존 driver_gz.scen_map과 같은 순서). 정지 상태의 첫 지도에서
        # 모든 frontier가 SLAM 지도의 미지에 닿아 거부되면 지도가 늘지 않는 교착이 생긴다(dp2·dg1·dg2).
        d.dump_grids('before_nudge')
        attempts, tn = [], time.time()
        for dist in (0.6, 0.45, 0.3, -0.3):
            x, y = d.goal_ahead(dist)
            o = d.outcome(d.goal(x, y, yaw=d.gate['localization']['pose'][2]), timeout=45)
            attempts.append((dist, o))
            if o[0] != 'REJECTED':
                break
        d.spin(3.0)
        d.check('nudge_goal_before_mapping', attempts[-1][1][0] == 'SUCCEEDED',
                {'attempts': attempts, 'moved_m': round(d.travelled(tn), 2)})
        if not d.gate['armed']:
            d.arm()
    if PLAN == 'removal':                                   # 맵핑을 시작하지 않는 정지 시험
        removal(d)
        if observer is not None:
            observer.send_signal(signal.SIGINT)
            d.until(lambda: observer.poll() is not None, 15)
        d.operator(op='disarm')
        d.spin(1.0)
        return
    t0, start_cells = time.time(), d.known_cells()
    d.dump_grids('before_start')
    d.check('mapping_start_running', d.mapping('start', 'RUNNING', 8), d.gate['mapping'])
    end_reason = None
    if PLAN == 'start':                                 # 진단: 시작 직후의 frontier 승인·거부만 본다
        for k in range(1, 4):
            d.explore_for(10, 'start', t0)
            d.dump_grids('t%d0' % k)
        end_reason = 'START_PLAN'
    elif PLAN == 'cycles':
        d.explore_for(45, 'explore_a', t0)
        cycle(d, 'pause', 'cycle1_pause', t0)
        cycle(d, 'disarm', 'cycle2_disarm', t0)
        cycle(d, 'disarm', 'cycle3_disarm', t0)
        obstacle(d, t0)
        end_reason = d.explore_for(40, 'explore_b', t0)
    elif PLAN == 'obstacle':
        d.explore_for(20, 'explore_a', t0)
        obstacle(d, t0)
        end_reason = 'OBSTACLE_PLAN'
    elif PLAN == 'lowboxes':
        for _ in range(3):
            d.explore_for(35, 'explore_a', t0)
            obstacle(d, t0)
        end_reason = d.explore_for(float(os.environ.get('D5_EXPLORE_S', '120')), 'explore_long', t0)
    else:
        end_reason = d.explore_for(float(os.environ.get('D5_EXPLORE_S', '300')), 'explore_long', t0)
    frontier = {k: v[-1] for k, v in d.results.items() if k.startswith('frontier-')}
    counts = {}
    for o, c in frontier.values():
        counts[o + ':' + c] = counts.get(o + ':' + c, 0) + 1
    ok_n = sum(o == 'SUCCEEDED' for o, _ in frontier.values())
    d.check('frontier_goals_succeeded', ok_n >= 3, {'succeeded': ok_n, 'outcomes': counts, 'end': end_reason})
    grown, dist = d.known_cells() - start_cells, d.travelled(t0)
    d.check('map_grew_while_exploring', grown > 2000 and dist > 2.0, {'known_start': start_cells, 'known_end': d.known_cells(),
            'gt_distance_m': round(dist, 2)})
    final_boxes = []
    for b in d.boxes:                                    # 전체 주행 동안의 최소 간격과 종료 때 costmap 상태
        sep = footprint_separation(dg.rows('gt', b['t']), *b['xy'])
        final_boxes.append({'n': b['n'], 'whole_run_min_separation_m': None if sep is None else round(sep, 3),
                            'local_at_end': d.lethal_near('local', b['xy'], BOX_HALF + 0.07),
                            'global_at_end': d.lethal_near('global', b['xy'], BOX_HALF + 0.07)})
    if final_boxes:
        d.check('boxes_footprint_clear_whole_run', contact_judge.boxes_clear(final_boxes), final_boxes)
    save_and_finish(d, t0)
    if observer is not None:
        d.check('depth_observer_alive_until_save', observer.poll() is None, observer.poll())
        observer.send_signal(signal.SIGINT)
        d.until(lambda: observer.poll() is not None, 15)
        text = (OUT / 'depth_obs.log').read_text(errors='replace')
        line = next((l for l in reversed(text.splitlines()) if l.startswith('DEPTH_OBS_SAVED')), None)
        d.check('depth_observations_saved', observer.poll() == 0 and bool(line) and not line.endswith('frames=0'), line)
    if DEPTH:
        d.check('depth_filter_ready_seen', d.depth_codes.get('/auto_mapping/depth_status:DEPTH_READY', 0) > 0, d.depth_codes)
    worst, c = static_clearance(d, t0)
    d.check('driven_path_clear_of_mapped_obstacles', worst is not None and worst >= TOUCH_LIMIT,
            {'min_center_to_occupied_m': None if worst is None else round(worst, 3), 'limit_m': TOUCH_LIMIT})
    res = d.map.info.resolution
    json.dump({'plan': PLAN, 'end_reason': end_reason, 'explorer_stop': d.explorer_message(), 'frontier_outcomes': counts,
               'frontier_succeeded': ok_n, 'gt_distance_m': round(d.travelled(t0), 2), 'mapping_seconds': round(time.time() - t0, 1),
               'known_cells': int((c >= 0).sum()), 'free_cells': int(((c >= 0) & (c <= 25)).sum()),
               'occupied_cells': int((c >= 65).sum()), 'resolution': res, 'known_area_m2': round(int((c >= 0).sum()) * res * res, 1),
               'min_path_clearance_m': worst, 'interventions': d.interventions, 'explorer_goal_status': d.explorer_goals,
               'targets': d.targets, 'samples': d.samples, 'local_resets': d.resets,
               'boxes': d.boxes, 'depth_status_counts': d.depth_codes,
               'frontier_exclusion': {'ever_excluded_positions': d.ever_excluded, 'final_frontiers': d.frontiers,
                                      'final_excluded_cells': sum(f['cells'] for f in d.frontiers if f['excluded']),
                                      'final_candidate_cells': sum(f['cells'] for f in d.frontiers if not f['excluded'])}},
              open(OUT / 'automap_summary.json', 'w'), ensure_ascii=False, indent=1)


def main():
    rclpy.init()
    d = A()
    try:
        if d.ready(120):
            run(d)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': dg.SCEN, 'plan': PLAN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(OUT / ('result_%s.json' % dg.SCEN), 'w'), ensure_ascii=False, indent=1, default=str)
    print('D5_AUTOMAP', PLAN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
