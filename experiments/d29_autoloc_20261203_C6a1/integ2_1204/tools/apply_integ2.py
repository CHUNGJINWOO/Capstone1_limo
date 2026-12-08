"""[Claude-06 12-04] integ2 보강 치환(시험 사본에만). 각 치환은 정확히 1곳이어야 하며, 아니면 아무것도 쓰지 않고 실패한다."""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
A = ROOT / 'app/fleet_control/agent/limo_robot_agent/limo_robot_agent'
S = ROOT / 'app/fleet_control/server/fleet_server'
G = ROOT / 'bundle/localization/ekf_gate'
out = {}


def sub(path, old, new):
    text = out.get(path) or path.read_text()
    n = text.count(old)
    if n != 1:
        raise SystemExit(f'{path.name}: {n} matches for {old[:70]!r}')
    out[path] = text.replace(old, new)


# ---------------------------------------------------------------- 공용: 지도 내용 지문(관문과 Agent에 같은 파일)
DIGEST = '''"""[Claude-06 12-04] 지금 /map으로 나오는 지도의 '내용 지문'. 관문(ekf_gate)과 웹 Agent가 같은 계산을 쓴다.

학습 메모: 지도 '버전 이름'은 보내는 쪽이 적는 글자라서 그대로 믿을 수 없다. 관문은 map_server가 실제로 내보내는 격자를
직접 읽어 지문을 만들고, 확인 알림에 적힌 지문과 같을 때만 증거로 받는다. 레지스트리의 버전 이름 ↔ 파일 내용의 연결은
서버(번들 무결성)와 Agent(SHA-256 대조 후 그 파일로 map_server 기동)가 맡는다.
"""
import hashlib
import struct


def digest(msg):
    i = msg.info
    o = i.origin.position
    q = i.origin.orientation
    h = hashlib.sha256(struct.pack('<IIfffffff', i.width, i.height, i.resolution, o.x, o.y, q.x, q.y, q.z, q.w))
    h.update(bytes(memoryview(msg.data).cast('B')) if hasattr(msg.data, 'typecode') else bytes((v & 0xFF) for v in msg.data))
    return h.hexdigest()[:20]
'''
out[G / 'map_digest.py'] = DIGEST
out[A / 'map_digest.py'] = DIGEST

UART = '''"""[Claude-06 12-04] 보호 모드 limo_base의 /limo_base/state(5 Hz) 감시. ROS 비의존.

값: 'OK' | 'MCU_NOT_READY' | 'INHIBITED <사유>'. 부팅 ID·stamp가 없어 수신 시각으로만 신선도를 판단한다.
한 번도 못 받았으면 UNKNOWN(None)이며 정상으로 보지 않는다(이 알림이 없는 옛 드라이버).
epoch는 '정상 → 비정상(값 또는 끊김)'이 일어날 때마다 +1: 그 전에 화면에 보였던 확인 요청을 무효로 한다.
"""
STALE_S = 1.5


class UartWatch:
    def __init__(self):
        self.at = None
        self.text = None
        self.was_ok = None
        self.epoch = 0

    def _mark(self, ok):
        if self.was_ok is True and not ok:
            self.epoch += 1
        self.was_ok = ok

    def feed(self, now, text):
        if self.at is not None and now - self.at > STALE_S:
            self._mark(False)                          # 사이에 아무도 보지 않았어도 끊김은 센다
        self.at, self.text = now, str(text)[:120]
        self._mark(self.text == 'OK')

    def view(self, now):
        if self.at is None:
            return {'seen': False, 'state': None, 'age_s': None, 'ok': None, 'epoch': self.epoch}
        age = now - self.at
        ok = self.text == 'OK' and 0 <= age <= STALE_S
        if not ok:
            self._mark(False)
        return {'seen': True, 'state': self.text, 'age_s': round(age, 2), 'ok': ok, 'epoch': self.epoch}
'''
out[A / 'uart_state.py'] = UART

# ---------------------------------------------------------------- (a) 관문: 복구 증거를 지도 내용에 묶는다
V = G / 'validity.py'
sub(V, "    def __init__(self, require_operator=True):\n", "    def __init__(self, require_operator=True, require_map=False):\n")
sub(V, "        self.require_operator = require_operator\n",
       "        self.require_operator = require_operator\n"
       "        self.require_map = require_map      # [12-04] 지도 기반 복구: 초기 위치·확정·눈 확인을 지금 /map의 내용 지문에 묶는다\n"
       "        self.map_ident = None\n")
sub(V, "    def healthy(self, now):\n",
       "    def map(self, ident):\n"
       "        \"\"\"지금 /map의 내용 지문(None: 없거나 발행자가 하나가 아님). 복구 증거가 있는 중에 바뀌면 증거를 버리고 새 회차.\"\"\"\n"
       "        if ident == self.map_ident:\n"
       "            return\n"
       "        self.map_ident = ident\n"
       "        if self.require_map and self.state == INVALID and self.pose_stamp is not None:\n"
       "            self.epoch += 1\n"
       "            self._clear_evidence()\n"
       "\n"
       "    def same_map(self, ident):\n"
       "        return not self.require_map or (ident is not None and ident == self.map_ident)\n"
       "\n"
       "    def healthy(self, now):\n")
sub(V, "        if self.slam_at_loss is not None or not self.healthy(now) or frame != 'map' or not values_ok:\n",
       "        if self.slam_at_loss is not None or not self.healthy(now) or frame != 'map' or not values_ok:\n"
       "            return False\n"
       "        if self.require_map and self.map_ident is None:\n")
sub(V, "    def confirm(self, now, epoch, pose_stamp, status):\n", "    def confirm(self, now, epoch, pose_stamp, status, map_ident=None):\n")
sub(V, "        if status != 'CONFIRMED':\n", "        if status != 'CONFIRMED' or not self.same_map(map_ident):\n")
sub(V, "    def operator(self, now, epoch, pose_stamp):\n", "    def operator(self, now, epoch, pose_stamp, map_ident=None):\n")
sub(V, "        if self.state != INVALID or epoch != self.epoch or pose_stamp != self.pose_stamp or self.pose_stamp is None or not self.confirmed(now):\n",
       "        if self.state != INVALID or epoch != self.epoch or pose_stamp != self.pose_stamp or self.pose_stamp is None or not self.confirmed(now) \\\n"
       "                or not self.same_map(map_ident):\n")

N = G / 'ekf_input_gate_node.py'
sub(N, "from nav_msgs.msg import Odometry\n", "from nav_msgs.msg import OccupancyGrid, Odometry\n")
sub(N, "from rclpy.qos import QoSProfile, ReliabilityPolicy\n", "from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\n")
sub(N, "import validity as valid_logic                                        # noqa: E402\n",
       "import validity as valid_logic                                        # noqa: E402\nimport map_digest                                                     # noqa: E402\n")
sub(N, "        self.validity = valid_logic.Validity(require_operator=bool(self.declare_parameter('require_operator_check', True).value))\n",
       "        # [12-04] require_map_identity(저장 지도 NAV에서 true): 복구 증거를 map_server가 실제로 내는 지도 내용에 묶는다\n"
       "        self.require_map = bool(self.declare_parameter('require_map_identity', False).value)\n"
       "        self.validity = valid_logic.Validity(require_operator=bool(self.declare_parameter('require_operator_check', True).value),\n"
       "                                             require_map=self.require_map)\n"
       "        self.map_seen = None\n"
       "        if self.require_map:\n"
       "            self.create_subscription(OccupancyGrid, '/map', self.on_map,\n"
       "                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))\n")
sub(N, "    def on_initialpose(self, m):\n",
       "    def on_map(self, m):\n"
       "        self.map_seen = map_digest.digest(m)\n"
       "        self.check_map()\n"
       "\n"
       "    def check_map(self):\n"
       "        # 발행자가 정확히 하나일 때만 그 지문을 인정한다(둘 이상이면 어느 지도인지 모른다, 없으면 latched 값은 옛것이다)\n"
       "        if self.require_map:\n"
       "            self.validity.map(self.map_seen if self.count_publishers('/map') == 1 else None)\n"
       "\n"
       "    def on_initialpose(self, m):\n"
       "        self.check_map()\n")
sub(N, "        now = time.monotonic()\n        if kind == 'confirm':\n            self.validity.confirm(now, epoch, stamp, d.get('status'))\n        elif not self.validity.operator(now, epoch, stamp):\n            self.get_logger().warning('운용자 확인을 받지 않음(AMCL 확정 전이거나 회차·위치가 다름)')\n",
       "        now = time.monotonic()\n        self.check_map()\n        ident = d.get('map_digest') if isinstance(d.get('map_digest'), str) else None\n"
       "        if kind == 'confirm':\n            self.validity.confirm(now, epoch, stamp, d.get('status'), ident)\n        elif not self.validity.operator(now, epoch, stamp, ident):\n"
       "            self.get_logger().warning('운용자 확인을 받지 않음(AMCL 확정 전이거나 회차·위치·지도가 다름)')\n")
sub(N, "        if self.probing():                 # 탐침이 끝나기 전에는 VALID를 선언하지 않는다\n            return\n",
       "        if self.probing():                 # 탐침이 끝나기 전에는 VALID를 선언하지 않는다\n            return\n        self.check_map()\n")
sub(N, "'localization_epoch': self.validity.epoch, 'slam_paused'",
       "'localization_epoch': self.validity.epoch, 'localization_map_required': self.require_map, 'localization_map_digest': self.validity.map_ident, 'slam_paused'")

L = ROOT / 'bundle/launch/light_navigation.launch.py'
sub(L, "                                 '-p', 'use_sim_time:=' + ('true' if sim else 'false')], output='screen'))\n",
       "                                 '-p', 'use_sim_time:=' + ('true' if sim else 'false'),\n"
       "                                 '-p', 'require_map_identity:=true'], output='screen'))     # [12-04] 저장 지도 NAV: 복구를 지도 내용에 묶는다\n")

# ---------------------------------------------------------------- Agent: 지도 지문·UART 상태를 확인 알림과 보고에
W = A / 'localization_worker.py'
sub(W, "from nav_msgs.msg import Path as NavPath\n", "from nav_msgs.msg import OccupancyGrid, Path as NavPath\n")
sub(W, "from rclpy.qos import qos_profile_sensor_data\n", "from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data\n")
sub(W, "from .autoloc_agent import AutoLocate\n", "from .autoloc_agent import AutoLocate\nfrom . import map_digest\n")
sub(W, "        self.al_init(robot)\n",
       "        self.al_init(robot)\n"
       "        # [12-04] 내가 띄운 map_server의 지도 지문(LOAD 때 고정). 그 뒤 /map이 달라지면 확정·확인을 보내지 않는다.\n"
       "        self.map_now = self.map_loaded = None\n"
       "        robot.create_subscription(OccupancyGrid, '/map', self.on_map,\n"
       "                                  QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))\n")
sub(W, "    def on_amcl(self, m):\n", "    def on_map(self, m):\n        self.map_now = map_digest.digest(m)\n\n    def on_amcl(self, m):\n")
sub(W, "        self.al_invalidate(''); self.raw = self.localizer = None;", "        self.map_now = self.map_loaded = None\n        self.al_invalidate(''); self.raw = self.localizer = None;")
sub(W, "        if not self.wait(lambda: self.robot.count_publishers('/map') == 1, 10):\n            raise RuntimeError('map_server did not publish /map')\n",
       "        if not self.wait(lambda: self.robot.count_publishers('/map') == 1, 10):\n            raise RuntimeError('map_server did not publish /map')\n"
       "        if not self.wait(lambda: self.map_now is not None, 10):\n            raise RuntimeError('/map content not received')\n"
       "        self.map_loaded = self.map_now\n")

AL = A / 'autoloc_agent.py'
sub(AL, "    def inputs(self):\n",
       "    def map_ok(self):\n"
       "        \"\"\"지금 /map이 내가 LOAD 때 확인한 내용 그대로이고, 관문이 지도를 대조하는 구성이면 관문의 지문과도 같은가.\"\"\"\n"
       "        if self.map_loaded is None or self.map_now != self.map_loaded:\n"
       "            return False\n"
       "        return self.gate_field('localization_map_required') is not True or self.gate_field('localization_map_digest') == self.map_loaded\n"
       "\n"
       "    def uart(self):\n"
       "        w = getattr(self.robot, 'uart_watch', None)\n"
       "        return None if w is None else w.view(time.monotonic())\n"
       "\n"
       "    def inputs(self):\n")
sub(AL, "                 pose_seq=self.applied_seq, map_version_id=r.get('map_version_id'), source=self.pose_source, status=self.status)\n",
        "                 pose_seq=self.applied_seq, map_version_id=r.get('map_version_id'), map_digest=self.map_loaded, source=self.pose_source,\n"
        "                 status=self.status if self.map_ok() else 'MAP_MISMATCH')\n")
sub(AL, "        stamp = self.my_stamps.get(self.applied_seq)\n        if self.eye_waiting():                      # 위치 확정 단계의 눈 확인(관문에는 보내지 않는다)\n",
        "        if not self.map_ok():\n"
        "            self.verify_note = 'eye check discarded: the map being published is not the one that was loaded'\n"
        "            return\n"
        "        u = self.uart()\n"
        "        if u is not None and u['seen'] and u['ok'] is not True:\n"
        "            self.verify_note = 'eye check discarded: motor driver (UART) not ready: %s' % u['state']\n"
        "            return\n"
        "        stamp = self.my_stamps.get(self.applied_seq)\n        if self.eye_waiting():                      # 위치 확정 단계의 눈 확인(관문에는 보내지 않는다)\n")
sub(AL, "            self.check_pub.publish(String(data=json.dumps(dict(gate_boot=c['boot'], epoch=c['epoch'], pose_stamp_ns=stamp))))\n",
        "            self.check_pub.publish(String(data=json.dumps(dict(gate_boot=c['boot'], epoch=c['epoch'], pose_stamp_ns=stamp, map_digest=self.map_loaded))))\n")
sub(AL, "                                pose_stamp=None if stamp is None else str(stamp)),",
        "                                pose_stamp=None if stamp is None else str(stamp), map_digest=self.map_loaded, map_ok=self.map_ok()),")

R = A / 'ros_adapter.py'
sub(R, "        self.onboard_loc = None                           # agent_node가 LocalizationWorker를 만든 뒤 넣는다\n",
       "        self.onboard_loc = None                           # agent_node가 LocalizationWorker를 만든 뒤 넣는다\n"
       "        from .uart_state import UartWatch                 # [12-04] 보호 모드 limo_base의 UART 상태(읽기만)\n"
       "        from std_msgs.msg import String as _Str\n"
       "        self.uart_watch = UartWatch()\n"
       "        self.create_subscription(_Str, '/limo_base/state', lambda m: self.uart_watch.feed(time.monotonic(), m.data), 10)\n")
sub(R, "                'safety_boot': self.onboard_safety_boot, 'navigation': self.onboard_nav_enabled}\n",
       "                'safety_boot': self.onboard_safety_boot, 'navigation': self.onboard_nav_enabled,\n"
       "                'uart': None if getattr(self, 'uart_watch', None) is None else self.uart_watch.view(time.monotonic())}\n")

# ---------------------------------------------------------------- 서버
NV = S / 'navigation.py'
# 세션에 지도 지문·UART 회차 포함, UART 비정상·지도 불일치면 확인 대상 없음
sub(NV, "        v = dict(seq=pose['seq'], boot=inp['boot'], loc_epoch=inp['loc_epoch'], stamp=inp['pose_stamp'],\n                 request_id=rec['request_id'], map_version_id=rec['map_version_id'])\n",
        "        if inp.get('map_ok') is False or self._nav_uart(robot_id)[0] is False:\n"
        "            return None\n"
        "        v = dict(seq=pose['seq'], boot=inp['boot'], loc_epoch=inp['loc_epoch'], stamp=inp['pose_stamp'],\n"
        "                 request_id=rec['request_id'], map_version_id=rec['map_version_id'], map_digest=inp.get('map_digest'),\n"
        "                 uart_epoch=(self._nav_uart(robot_id)[1] or {}).get('epoch'))\n")
sub(NV, "    # ------------------------------------------------------------ [Claude-06 12-04] 복구 세션·확인 요청\n",
        "    # ------------------------------------------------------------ [Claude-06 12-04] 복구 세션·확인 요청\n"
        "    def _nav_uart(self, robot_id):\n"
        "        \"\"\"(True 정상 | False 비정상 | None 알 수 없음, 보고 원문). 알림이 없는 옛 드라이버는 None이며 정상으로 표시하지 않는다.\"\"\"\n"
        "        report = (((self.robots.get(robot_id) or {}).get('state') or {}).get('onboard'))\n"
        "        u = report.get('uart') if isinstance(report, dict) else None\n"
        "        if not isinstance(u, dict) or u.get('seen') is not True:\n"
        "            return None, u if isinstance(u, dict) else None\n"
        "        return u.get('ok') is True, u\n"
        "\n")
# 확인 요청 거부 사유를 명확히
sub(NV, "                got = self._nav_session(robot_id, rec)\n                if not got:\n",
        "                if self._nav_uart(robot_id)[0] is False:\n"
        "                    raise ApiError(409, 'driver_not_ready', 'motor driver (UART) is not ready; recover it first')\n"
        "                if (((self.robots[robot_id].get('state') or {}).get('localization') or {}).get('inputs') or {}).get('map_ok') is False:\n"
        "                    raise ApiError(409, 'robot_map_mismatch', 'the robot is publishing a different map from the one it loaded')\n"
        "                got = self._nav_session(robot_id, rec)\n                if not got:\n")
sub(NV, "                                     'by': actor, 'lease_epoch': lease['epoch'], 'at': time.time()}\n",
        "                                     'by': actor, 'lease_epoch': lease['epoch'], 'server_boot': self.boot_id, 'at': time.time()}\n")
sub(NV, "        c = (rec or {}).get('pose_check')\n        if not isinstance(c, dict):\n            return None\n",
        "        c = (rec or {}).get('pose_check')\n        if not isinstance(c, dict) or c.get('server_boot') != self.boot_id:        # 서버 재시작 전의 요청은 버린다\n            return None\n"
        "        if self._nav_uart(robot_id)[0] is False:\n            return None\n")
# (c) 제어권이 바뀌었으면 아직 로봇이 적용하지 않은 사람의 초기 위치를 전달하지 않는다
sub(NV, "        if isinstance(pose, dict):\n            want['initial_pose'] = dict(pose, age_s=round(max(0.0, time.time() - (pose.get('at') or 0)), 2))\n",
        "        if isinstance(pose, dict):\n            want['initial_pose'] = dict(pose, age_s=round(max(0.0, time.time() - (pose.get('at') or 0)), 2))\n"
        "            if not self._nav_pose_authority(robot_id, pose):\n                want['initial_pose'] = None\n")
sub(NV, "    def _nav_live_check(self, robot_id):\n",
        "    def _nav_pose_authority(self, robot_id, pose):\n"
        "        \"\"\"사람이 낸 초기 위치(manual·candidate)를 아직 전달해도 되는가. 이미 적용됐으면 그대로 둔다(알림 재전송용).\n"
        "        적용 전에 제어권(소유자·회차)이나 서버가 바뀌었으면 전달하지 않는다. 자동 탐색 결과(auto)는 사람의 권한과 무관하다.\"\"\"\n"
        "        if (pose.get('source') or 'manual') == 'auto':\n"
        "            return True\n"
        "        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}\n"
        "        if loc.get('initial_pose_seq') == pose.get('seq'):\n"
        "            return True\n"
        "        lease = self.lease_view(robot_id)\n"
        "        return bool(lease) and pose.get('server_boot') == self.boot_id and lease['owner'] == pose.get('by') and lease['epoch'] == pose.get('lease_epoch')\n"
        "\n"
        "    def _nav_live_check(self, robot_id):\n")
sub(NV, "        rec['initial_pose'] = {'x': x, 'y': y, 'yaw': yaw, 'seq': seq, 'by': actor, 'at': time.time(), 'source': source,\n",
        "        lease = self.lease_view(robot_id)\n"
        "        rec['initial_pose'] = {'x': x, 'y': y, 'yaw': yaw, 'seq': seq, 'by': actor, 'at': time.time(), 'source': source,\n"
        "                               'lease_epoch': lease['epoch'] if lease else None, 'server_boot': self.boot_id,\n")
# 화면 단계: UART 상태
sub(NV, "        if not fresh or reasons is None:\n            link = stage('link', '구동기·UART 데이터', None, '보고 없음')\n        else:\n            missing = [x for x in reasons if 'MISSING_OR_STALE' in str(x)]\n            link = stage('link', '구동기·UART 데이터', not missing, ('수신 끊김: ' + ', '.join(missing) if missing else '바퀴·IMU 수신 중')\n                         + ' (UART 복구 절차 자체는 서버가 알 수 없어 수신 여부로만 판단)')\n",
        "        if not fresh or reasons is None:\n            link = stage('link', '구동기·UART 데이터', None, '보고 없음')\n        else:\n            missing = [x for x in reasons if 'MISSING_OR_STALE' in str(x)]\n"
        "            uok, u = self._nav_uart(robot_id)\n"
        "            drv = ('드라이버 정상(OK)' if uok else '드라이버 이상: %s%s' % (u.get('state'), '' if (u.get('age_s') or 0) <= 1.5 else ' (알림 끊김)')\n"
        "                   if uok is False else '드라이버 상태 UNKNOWN(알림 없음)')\n"
        "            data = '수신 끊김: ' + ', '.join(missing) if missing else '바퀴·IMU 수신 중'\n"
        "            link = stage('link', '구동기·UART 데이터', False if missing or uok is False else (True if uok else None), data + ' · ' + drv)\n")

for p, t in out.items():
    p.write_text(t)
print('wrote', len(out), 'files')
