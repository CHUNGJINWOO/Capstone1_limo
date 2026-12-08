"""[Claude-06 12-03 후보, 미배포] LocalizationWorker에 덧붙이는 자동 위치 탐색·후보 제시·재검증·확정 알림.

네 단계를 서로 다른 것으로 다룬다.
  ① 초기 위치 설정(/initialpose)  ② 센서 입력 정상(입력 관문)  ③ AMCL 위치 확정(기존 기준 + 새 스캔 재검증)  ④ 주행 권한(기존 안전 래치 해제 + 새 임무)
이 모듈은 ③까지만 다루고 속도·목표를 내지 않는다. 어느 것도 모르면 확정하지 않는다."""
import json, math, threading, time, uuid

import numpy as np
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

GATE_FRESH_S, ODOM_FRESH_S, STILL_S, STILL_V, STILL_W = 1.5, 0.5, 2.0, 0.01, 0.02
SCANS, SEARCH_TTL_S, RETRY_S, POSE_MAX_AGE_S, VERIFY_RETRY_S, VERIFY_MOVE_M = 3, 90.0, 20.0, 30.0, 5.0, 0.10
CHECK_MAX_AGE_S = 10.0
VERIFY_FAILS_MAX, CONVERGE_MAX_S = 3, 60.0     # 이만큼 못 확정하면 새 초기 위치 대기로(자동 탐색·후보가 다시 나온다)
EYE_WAIT_S = 300.0                             # 센서만으로 증명되지 않을 때 사람의 눈 확인을 기다리는 한도


class AutoLocate:
    def al_init(self, robot):
        self.gate = None                 # (수신 monotonic, dict)
        self.gate_id = None              # (boot, epoch) 마지막으로 본 값
        self.odom_t = None; self.moving_t = None
        self.scan_seq = 0
        self.raw = None; self.localizer = None
        self.boot_tag = uuid.uuid4().hex[:8]; self.search_n = 0
        self.search = None               # 마지막 탐색 결과(화면·서버로 나가는 것)
        self.search_busy = False; self.search_t = 0.0
        self.verify = None               # 통과한 재검증 {seq, x, y}
        self.verify_busy = False; self.verify_t = 0.0; self.verify_note = ''
        self.pose_source = None; self.chosen = None; self.pose_refused = ''
        self.verify_fails = 0
        self.my_stamps = {}              # seq -> stamp(ns). 같은 seq의 재전송은 최초 stamp를 유지
        self.current_pose = None         # 마지막으로 내가 보낸 초기 위치 (stamp, x, y, qz, qw)
        self.generation = 0              # 근거가 무효가 될 때마다 +1: 진행 중이던 탐색·검증 결과를 버린다
        self.al_lock = threading.Lock()
        robot.create_subscription(Odometry, '/odometry/filtered', self.on_odom_al, 20)
        robot.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_any_initialpose, 10)
        self.confirm_pub = robot.create_publisher(String, '/localization/confirm', 10)
        self.check_pub = robot.create_publisher(String, '/localization/operator_check', 10)
        self.last_confirm = 0.0; self.check_done = None

    # ------------------------------------------------------------ 입력
    def on_odom_al(self, m):
        now = time.monotonic(); t = m.twist.twist
        v = math.hypot(t.linear.x, t.linear.y)
        self.odom_t = now
        if self.moving_t is None or not (math.isfinite(v) and math.isfinite(t.angular.z)) or v > STILL_V or abs(t.angular.z) > STILL_W:
            self.moving_t = now

    def still(self):
        now = time.monotonic()
        return self.odom_t is not None and now - self.odom_t < ODOM_FRESH_S and now - self.moving_t >= STILL_S

    def on_gate(self, d):
        self.gate = (time.monotonic(), d)

    def map_ok(self):
        """지금 /map이 내가 LOAD 때 확인한 내용 그대로이고, 관문이 지도를 대조하는 구성이면 관문의 지문과도 같은가."""
        if self.map_loaded is None or self.map_now != self.map_loaded:
            return False
        return self.gate_field('localization_map_required') is not True or self.gate_field('localization_map_digest') == self.map_loaded

    def uart(self):
        w = getattr(self.robot, 'uart_watch', None)
        return None if w is None else w.view(time.monotonic())

    def inputs(self):
        """(정상인가, 사유). 입력 관문의 알림이 없거나 낡았으면 정상이 아니다."""
        if self.gate is None or time.monotonic() - self.gate[0] > GATE_FRESH_S:
            return False, 'input gate silent'
        d = self.gate[1]
        if d.get('ok') is not True:
            return False, 'sensor input unhealthy'
        return True, ''

    def gate_field(self, *names):
        d = self.gate[1] if self.gate else {}
        return next((d[n] for n in names if n in d), None)

    def al_invalidate(self, why):
        self.generation += 1
        self.search, self.verify, self.chosen, self.pose_source = None, None, None, None
        self.verify_note = why
        self.verify_fails = 0

    def al_drop(self, why):
        """지금의 위치 확정·수렴을 버리고 새 초기 위치를 기다린다. 같은 seq는 다시 보내지 않는다."""
        self.al_invalidate(why)
        if self.status in ('CONVERGING', 'CONFIRMED', 'DEGRADED'):
            self.status, self.detail = 'WAIT_INITIAL_POSE', why
            self.matches, self.pose_sent_t, self.lost_since = [], None, None

    def on_any_initialpose(self, m):
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        q = m.pose.pose
        got = (stamp, q.position.x, q.position.y, q.orientation.z, q.orientation.w)
        cur = self.current_pose
        # 지금 확정하려는 바로 그 위치의 (재)전송만 내 것이다. 옛 stamp의 재생이나 같은 stamp에 다른 값은 남의 것이다.
        mine = cur is not None and got[0] == cur[0] and all(abs(a - b) < 1e-9 for a, b in zip(got[1:], cur[1:]))
        if not mine and self.status in ('CONVERGING', 'CONFIRMED', 'DEGRADED'):
            self.pose_refused = 'another /initialpose publisher moved AMCL'
            self.al_drop('unknown /initialpose received; set the initial pose again')

    # ------------------------------------------------------------ 초기 위치 수용
    def al_accept(self, pose):
        """서버가 준 새 초기 위치를 AMCL에 보내도 되는가. 거절한 것은 소비하고(나중에 되살리지 않음) 사유를 남긴다."""
        ok, why = self.inputs()
        source = pose.get('source') or 'manual'
        if not ok:
            return why
        age = pose.get('age_s')
        if not isinstance(age, (int, float)) or not 0 <= age <= POSE_MAX_AGE_S:
            return 'initial pose too old (%s s)' % age
        epoch = self.gate_field('localization_epoch')
        if pose.get('loc_epoch') != epoch:
            return 'initial pose belongs to another recovery session (%s != %s)' % (pose.get('loc_epoch'), epoch)
        if source in ('auto', 'candidate'):
            s = self.search
            if not s or s.get('search_id') != pose.get('search_id'):
                return 'search result is no longer current'
            if self.moving_t is None or self.moving_t > s['t']:
                return 'robot moved after the search'
        return ''

    # ------------------------------------------------------------ 탐색
    def al_localizer(self):
        if self.localizer is None:
            from .autoloc import Localizer
            from .verify import STRICT
            occ, free, res, origin = self.raw
            self.localizer = Localizer(occ, free, res, origin, params=STRICT)
        return self.localizer

    def al_scans(self, n, after_t, gen):
        """after_t 뒤에 새로 받은 서로 다른 스캔 n장. 움직임·무효화·시간 초과면 None."""
        out, last, end = [], None, time.monotonic() + 8
        while len(out) < n and time.monotonic() < end:
            s, t = self.scan, self.scan_t
            if gen != self.generation or not self.still() or self.moving_t > after_t:
                return None
            if s is not None and t > after_t and s is not last:
                out.append(s); last = s
            time.sleep(.05)
        return out if len(out) == n else None

    def al_locate(self, s):
        return self.al_localizer().locate(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    def al_search(self, request, epoch, gen):
        try:
            from .verify import classify
            t0 = time.monotonic()
            scans = self.al_scans(SCANS, t0, gen)
            if scans is None:
                return
            status, reason, cands = classify([self.al_locate(s) for s in scans])
            if gen != self.generation or not self.still() or self.moving_t > t0 or not self.inputs()[0]:
                return
            self.search_n += 1
            self.search = dict(search_id=f'{self.boot_tag}-{self.search_n}', status=status, reason=reason, t=t0, loc_epoch=epoch,
                               request_id=request['request_id'], map_version_id=request['map_version_id'],
                               candidates=[dict(id=i + 1, x=round(c['x'], 3), y=round(c['y'], 3), yaw=round(c['yaw'], 3), ratio=round(c['ratio'], 3), ray=round(c['ray'], 3))
                                           for i, c in enumerate(cands)])
        except Exception as exc:                       # scipy 없음 등: 후보를 만들지 않고 실패 상태로 둔다
            self.search = dict(search_id=None, status='UNAVAILABLE', reason=f'{type(exc).__name__}: {str(exc)[:120]}', t=time.monotonic(),
                               loc_epoch=epoch, request_id=request['request_id'], map_version_id=request['map_version_id'], candidates=[])
        finally:
            self.search_busy = False; self.search_t = time.monotonic()

    def al_maybe_search(self):
        r = self.request
        if self.status != 'WAIT_INITIAL_POSE' or r is None or self.raw is None or self.search_busy or not self.inputs()[0] or not self.still():
            return
        now = time.monotonic(); s = self.search; epoch = self.gate_field('localization_epoch')
        if s is not None:
            stale = s['loc_epoch'] != epoch or s['request_id'] != r['request_id'] or self.moving_t > s['t'] or now - s['t'] > SEARCH_TTL_S
            retry = s['status'] not in ('UNIQUE', 'SELECT') and now - self.search_t > RETRY_S
            if not (stale or retry):
                return
            if stale:
                self.search = None
        self.search_busy = True
        threading.Thread(target=self.al_search, args=(dict(r), epoch, self.generation), daemon=True).start()

    # ------------------------------------------------------------ 재검증
    def al_verify(self, seq, source, chosen, gen):
        try:
            from .verify import sensor_proves, verify_one
            t0 = time.monotonic()
            scans = self.al_scans(SCANS, t0, gen)
            if scans is None:
                self.verify_note = 'verification needs a stationary robot and fresh scans'
                return
            a = self.amcl
            pose = dict(x=a[1], y=a[2], yaw=a[3])
            unproven = False
            for s in scans:
                found = self.al_locate(s)
                ok, why = verify_one(found, pose, source, chosen)
                unproven = unproven or (source != 'auto' and not sensor_proves(found, pose))
                if not ok:
                    if gen == self.generation:
                        self.verify_note = 're-verification failed: ' + why; self.verify_fails += 1
                    return
            a = self.amcl
            if gen != self.generation or not self.still() or a is None or math.hypot(a[1] - pose['x'], a[2] - pose['y']) > VERIFY_MOVE_M or not self.inputs()[0]:
                return
            # 센서만으로 자동 확정 수준이 아니면 → 사람이 지도 표시와 실제 로봇을 한 번 더 대조한다.
            # 입력 단절 복구(관문 INVALID) 중에는 관문의 눈 확인이 이미 있으므로 겹쳐 묻지 않는다.
            eye = unproven and self.gate_field('localization') != 'INVALID'
            self.verify = dict(seq=seq, x=a[1], y=a[2], need_eye=eye, t=time.monotonic()); self.verify_note = ''
        except Exception as exc:
            self.verify_note = f're-verification unavailable: {type(exc).__name__}'
        finally:
            self.verify_busy = False; self.verify_t = time.monotonic()

    def al_verified(self):
        """기존 확정 기준을 통과한 뒤의 추가 조건. 통과 기록이 지금 AMCL 자세의 것이어야 한다. 없으면 검증을 시작하고 False."""
        a = self.amcl; v = self.verify
        if v and a and v['seq'] == self.applied_seq and math.hypot(a[1] - v['x'], a[2] - v['y']) <= VERIFY_MOVE_M and self.inputs()[0]:
            return not v.get('need_eye')
        if not self.verify_busy and self.still() and time.monotonic() - self.verify_t > (VERIFY_RETRY_S if self.verify_note else 0.0) and self.inputs()[0]:
            self.verify_busy = True
            source, chosen = (self.pose_source or 'manual', self.chosen) if self.status == 'CONVERGING' else ('return', None)
            threading.Thread(target=self.al_verify, args=(self.applied_seq, source, chosen, self.generation), daemon=True).start()
        return False

    def eye_waiting(self):
        v = self.verify
        return bool(v and v.get('need_eye') and v['seq'] == self.applied_seq and self.status in ('CONVERGING', 'DEGRADED')
                    and time.monotonic() - v['t'] < EYE_WAIT_S and self.inputs()[0])

    def al_give_up(self):
        """확정에 이르지 못하는 초기 위치를 붙잡고 있지 않는다. 확정 기준을 낮추는 것이 아니라 처음으로 돌아간다."""
        if self.status != 'CONVERGING' or self.verify_busy or self.eye_waiting():
            return
        if self.verify_fails >= VERIFY_FAILS_MAX:
            note = self.verify_note
            self.al_drop('position not confirmed: ' + note); self.pose_refused = note
        elif self.pose_sent_t is not None and time.monotonic() - self.pose_sent_t > CONVERGE_MAX_S:
            note = self.detail
            self.al_drop('position not confirmed within %d s' % CONVERGE_MAX_S); self.pose_refused = note

    # ------------------------------------------------------------ 알림
    def al_publish(self, desired):
        """③ 확정 알림(2 Hz 심장박동)과, 사람이 방금 누른 눈 확인(한 번만)."""
        self.al_operator_check(desired)
        now = time.monotonic()
        if now - self.last_confirm < 0.5 or self.applied_seq is None or self.my_stamps.get(self.applied_seq) is None:
            return
        self.last_confirm = now
        r = self.request or {}
        d = dict(epoch=self.gate_field('localization_epoch'), gate_boot=self.gate_field('localization_boot'), pose_stamp_ns=self.my_stamps[self.applied_seq],
                 pose_seq=self.applied_seq, map_version_id=r.get('map_version_id'), map_digest=self.map_loaded, source=self.pose_source,
                 status=self.status if self.map_ok() else 'MAP_MISMATCH')
        self.confirm_pub.publish(String(data=json.dumps(d)))

    def al_operator_check(self, desired):
        """사람의 클릭 하나당 한 번만 낸다. 재전송하지 않는다. 화면에 보였던 관문 boot·회차·stamp가 지금과 같아야 한다."""
        c = desired.get('pose_check') if isinstance(desired, dict) else None
        if not isinstance(c, dict) or c.get('id') == self.check_done:
            return
        self.check_done = c.get('id')
        r = self.request or {}
        if c.get('map_version_id') != r.get('map_version_id') or c.get('request_id') != r.get('request_id'):
            self.verify_note = 'eye check discarded: made for a different map or load request'
            return
        if not self.map_ok():
            self.verify_note = 'eye check discarded: the map being published is not the one that was loaded'
            return
        u = self.uart()
        if u is not None and u['seen'] and u['ok'] is not True:
            self.verify_note = 'eye check discarded: motor driver (UART) not ready: %s' % u['state']
            return
        stamp = self.my_stamps.get(self.applied_seq)
        if self.eye_waiting():                      # 위치 확정 단계의 눈 확인(관문에는 보내지 않는다)
            if (isinstance(c.get('age_s'), (int, float)) and 0 <= c['age_s'] <= CHECK_MAX_AGE_S and c.get('seq') == self.applied_seq
                    and stamp is not None and c.get('stamp') == str(stamp) and c.get('boot') == self.gate_field('localization_boot')
                    and c.get('epoch') == self.gate_field('localization_epoch') and self.still()):
                self.verify['need_eye'] = False
            else:
                self.verify_note = 'eye check discarded: the shown position is no longer current'
            return
        if (self.status == 'CONFIRMED' and isinstance(c.get('age_s'), (int, float)) and 0 <= c['age_s'] <= CHECK_MAX_AGE_S and c.get('seq') == self.applied_seq
                and stamp is not None and c.get('stamp') == str(stamp) and c.get('boot') == self.gate_field('localization_boot')
                and c.get('epoch') == self.gate_field('localization_epoch') and self.inputs()[0] and self.still()):
            self.check_pub.publish(String(data=json.dumps(dict(gate_boot=c['boot'], epoch=c['epoch'], pose_stamp_ns=stamp, map_digest=self.map_loaded))))
        else:
            self.verify_note = 'eye check discarded: the shown position is no longer current'

    def shown_status(self):
        # AMCL이 확정해도 관문이 INVALID면 '확정'이라고 알리지 않는다(Claude-03 loc_v2와 같은 규칙). 정지 자체는 안전 래치·드라이버가 한다.
        if self.status == 'CONFIRMED' and self.gate_field('localization') == 'INVALID':
            return 'UNCONFIRMED_AFTER_INPUT_LOSS'
        return self.status

    def al_snapshot(self):
        s = self.search; ok, why = self.inputs()
        search = None if s is None else dict({k: v for k, v in s.items() if k != 't'}, age_s=round(time.monotonic() - s['t'], 1))
        stamp = self.gate_field('localization_pose_stamp')
        extra = {}
        if self.eye_waiting():
            stamp = self.my_stamps.get(self.applied_seq)
            extra['recovery_need'] = 'UNPROVEN_EYE_CHECK'
        return dict(extra, autoloc=search, searching=self.search_busy,
                    inputs=dict(ok=ok, reason=why, reasons=self.gate_field('reasons'), loc_epoch=self.gate_field('localization_epoch'), localization=self.gate_field('localization'),
                                boot=self.gate_field('localization_boot'), need=extra.get('recovery_need') or self.gate_field('localization_need'),
                                pose_stamp=None if stamp is None else str(stamp), map_digest=self.map_loaded, map_ok=self.map_ok()),          # ns 정수는 브라우저에서 정밀도를 잃으므로 문자열
                    pose_source=self.pose_source, pose_refused=self.pose_refused or None, verify_note=self.verify_note or None, verified=self.verify is not None)
