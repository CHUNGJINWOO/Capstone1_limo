"""제품 수정 '후보' diff를 만든다(원본은 읽기만, 적용하지 않음). 인자: <원본 candidate 폴더> <스크래치 출력 폴더> <패치 출력>"""
import difflib
import sys
from pathlib import Path

base, work, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])


def apply(rel, pairs):
    old = (base / rel).read_text()
    new = old
    for a, b in pairs:
        assert new.count(a) == 1, (rel, a)
        new = new.replace(a, b)
    (work / rel).parent.mkdir(parents=True, exist_ok=True)
    (work / rel).write_text(new)
    return list(difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/candidate/' + rel, 'b/candidate/' + rel))


bridge = apply('gate/watchdog_bridge.py', [
    ("시간은 모두 노트북 단조 시계로 잰 '나이'[s]로 보낸다(LIMO와의 벽시계 동기에 의존하지 않는다).\n",
     "시간은 모두 노트북 단조 시계로 잰 '나이'[s]로 보낸다(LIMO와의 벽시계 동기에 의존하지 않는다).\n"
     "세션 결속: Nav2 상태와 취소 응답은 '지금의 상태 발행자(GID)'에게서 받은 것만 싣는다. 발행자가 바뀌거나 식별되지 않으면 이전 증거를\n"
     "버린다(UNKNOWN). LIMO 쪽은 nav.server와 nav.observed_s로 어느 서버의 증거이며 얼마나 지켜봤는지 안다.\n"),
    ("        self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n",
     "        self.server = None         # 증거를 받고 있는 Central Nav2 상태 발행자 GID(정확히 1개이고 식별될 때만)\n"
     "        self.server_since = None   # 그 발행자를 새 구독으로 보기 시작한 단조 시각\n"
     "        self.status_sub = self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n"),
    ("    def on_cancel_request(self, m):\n",
     "    def observe_server(self, now):\n"
     "        \"\"\"상태 발행자가 바뀌었거나 없거나 둘 이상이면 이전 상태·취소 응답을 버리고, 새 구독으로 지금 서버의 보관 상태만 다시 받는다.\"\"\"\n"
     "        try:\n"
     "            gids = [bytes(i.endpoint_gid) for i in self.get_publishers_info_by_topic(STATUS)]\n"
     "        except Exception:\n"
     "            gids = []\n"
     "        gid = gids[0].hex() if len(gids) == 1 and any(gids[0]) else None\n"
     "        if gid == self.server:\n"
     "            return\n"
     "        self.server, self.server_since = gid, (now if gid else None)\n"
     "        self.nav, self.reply = None, None\n"
     "        self.destroy_subscription(self.status_sub)\n"
     "        self.status_sub = self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n"
     "\n"
     "    def on_cancel_request(self, m):\n"),
    ("        if not isinstance(rid, str) or rid in self.seen_req or not self.cancel.service_is_ready():\n"
     "            return                                    # 서비스가 없으면 응답하지 않는다 → LIMO는 증명 실패로 본다\n",
     "        server = self.server\n"
     "        if not isinstance(rid, str) or rid in self.seen_req or server is None or not self.cancel.service_is_ready():\n"
     "            return                                    # 서비스·서버 신원이 없으면 응답하지 않는다 → LIMO는 증명 실패로 본다\n"),
    ("            if r is not None:\n"
     "                self.reply = (time.monotonic(), {'id': rid, 'return_code': int(r.return_code),\n",
     "            if r is not None and server == self.server:      # 호출 뒤 서버가 바뀌었으면 옛 서버의 응답은 버린다\n"
     "                self.reply = (time.monotonic(), {'id': rid, 'server': server, 'return_code': int(r.return_code),\n"),
    ("        now = time.monotonic()\n        self.seq += 1\n",
     "        now = time.monotonic()\n        self.observe_server(now)\n        self.seq += 1\n"),
    ("                     'received': self.nav is not None, 'active': self.nav or []}}\n",
     "                     'received': self.nav is not None, 'active': self.nav or [], 'server': self.server,\n"
     "                     'observed_s': None if self.server_since is None else round(now - self.server_since, 3)}}\n"),
])

relay = apply('edge_link/edge_watchdog_relay.py', [
    ("이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다.",
     "상태 증거의 결속: Central Nav2 서버(브리지 부팅 + 상태 발행자 GID)가 바뀌면 이 노드의 상태 발행자를 없앤다. 새 서버를\n"
     "SERVER_SETTLE_S 이상 지켜본 뒤에야 새 발행자를 만든다. Watchdog는 발행자 교체를 보고 이전 관측을 버리고, 안정 시간과 새 전체 취소\n"
     "증명을 다시 요구한다(Watchdog 코드는 바꾸지 않는다). 옛 목표를 '끝남'으로 만들지 않는다.\n"
     "이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다."),
    ("import sys\nimport time\n", "import sys\nimport threading\nimport time\n"),
    ("CANCEL_WAIT_S = 1.5        # Watchdog의 cancel_response_timeout_s(2.0)보다 짧게 끝내 실패를 명확히 돌려준다\n",
     "CANCEL_WAIT_S = 1.5        # Watchdog의 cancel_response_timeout_s(2.0)보다 짧게 끝내 실패를 명확히 돌려준다\n"
     "SERVER_SETTLE_S = 0.5      # Watchdog의 status_settle_s 기본값과 같게: 새 서버의 보관 상태가 브리지에 도착할 시간\n"),
    ("        self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)\n",
     "        self.server = None           # (bridge_boot, Central 상태 발행자 GID)\n"
     "        self.status_pub = None       # 현재 서버를 충분히 지켜봤을 때만 존재(없으면 Watchdog에는 증거가 없다)\n"
     "        self.server_lock = threading.Lock()\n"),
    ("        reply = d.get('cancel_reply')\n"
     "        if isinstance(reply, dict) and reply.get('id') in self.pending:\n",
     "        server = nav.get('server') if isinstance(nav, dict) and isinstance(nav.get('server'), str) else None\n"
     "        reply = d.get('cancel_reply')\n"
     "        if isinstance(reply, dict) and reply.get('id') in self.pending and server is not None and reply.get('server') == server:\n"),
    ("        if nav.get('received') and active != self.active_sent:\n"
     "            self._publish_status(active)\n",
     "        with self.server_lock:\n"
     "            mature = self._bind_server(None if server is None else (boot, server), nav.get('observed_s'))\n"
     "            if mature and nav.get('received') and active != self.active_sent:\n"
     "                self._publish_status(active)\n"),
    ("    def _publish_status(self, active):\n",
     "    def _bind_server(self, key, observed_s):\n"
     "        \"\"\"서버가 바뀌면 옛 상태 발행자를 없앤다. 새 서버를 충분히 지켜봤으면 발행자를 만들고 True. server_lock을 쥐고 부른다.\"\"\"\n"
     "        if key != self.server:\n"
     "            if self.status_pub is not None:\n"
     "                self.destroy_publisher(self.status_pub)      # 옛 서버의 보관 상태를 현재 증거로 남기지 않는다\n"
     "                self.status_pub = None\n"
     "            self.server, self.active_sent = key, None\n"
     "        mature = key is not None and isinstance(observed_s, (int, float)) and observed_s >= SERVER_SETTLE_S\n"
     "        if mature and self.status_pub is None:\n"
     "            self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)\n"
     "        return mature\n"
     "\n"
     "    def _publish_status(self, active):\n"),
])
with open(out, 'x') as f:
    f.write(''.join(bridge + relay))
print('ok', len(bridge), len(relay))
