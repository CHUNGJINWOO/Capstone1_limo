"""제품 수정안 v2 diff를 만든다(원본은 읽기만, 적용하지 않음). 인자: <원본 candidate> <스크래치 출력> <패치 출력>"""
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
     "서버 결속: Nav2 상태는 '지금의 상태 발행자(GID, 정확히 1개)'를 새로 구독해 받은 것만 싣는다. 발행자가 바뀌거나 없거나 둘 이상이거나\n"
     "식별되지 않으면 받은 상태와 취소 응답을 버린다. 취소 요청은 신원과 관계없이 늘 Nav2에 전달하고(정지 경로), 응답에 결속된 서버를\n"
     "적는 것은 호출과 응답 사이에 서버가 같을 때뿐이다. GID는 그래프 관측 증거이며 인증이 아니다.\n"),
    ("        self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n",
     "        self.server = None         # 상태를 받고 있는 Central Nav2 상태 발행자 GID. None = 식별되지 않음\n"
     "        self.server_since = None   # 그 발행자를 새 구독으로 보기 시작한 단조 시각\n"
     "        self.status_sub = self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n"),
    ("    def on_cancel_request(self, m):\n",
     "    def current_server(self):\n"
     "        \"\"\"상태 발행자가 정확히 1개이고 GID가 읽히면 그 값(16진), 아니면 None.\"\"\"\n"
     "        try:\n"
     "            gids = [bytes(i.endpoint_gid) for i in self.get_publishers_info_by_topic(STATUS)]\n"
     "        except Exception:\n"
     "            return None\n"
     "        return gids[0].hex() if len(gids) == 1 and any(gids[0]) else None\n"
     "\n"
     "    def observe_server(self, now):\n"
     "        \"\"\"서버가 바뀌면 이전 상태·취소 응답을 버리고 새 구독을 만들어 지금 서버의 보관 상태만 다시 받는다.\"\"\"\n"
     "        gid = self.current_server()\n"
     "        if gid == self.server:\n"
     "            return\n"
     "        self.server, self.server_since = gid, (None if gid is None else now)\n"
     "        self.nav, self.reply = None, None\n"
     "        self.destroy_subscription(self.status_sub)\n"
     "        self.status_sub = self.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)\n"
     "\n"
     "    def on_cancel_request(self, m):\n"),
    ("        self.seen_req = {rid} if len(self.seen_req) > 200 else self.seen_req | {rid}\n"
     "        fut = self.cancel.call_async(CancelGoal.Request())          # 0 UUID·0 stamp = 모든 목표 취소\n",
     "        self.seen_req = {rid} if len(self.seen_req) > 200 else self.seen_req | {rid}\n"
     "        server = self.current_server()\n"
     "        server = server if server == self.server else None\n"
     "        fut = self.cancel.call_async(CancelGoal.Request())          # 0 UUID·0 stamp = 모든 목표 취소(서버 신원과 무관하게 보낸다)\n"),
    ("            if r is not None:\n"
     "                self.reply = (time.monotonic(), {'id': rid, 'return_code': int(r.return_code),\n",
     "            if r is not None:\n"
     "                bound = server if server is not None and server == self.server and server == self.current_server() else None\n"
     "                self.reply = (time.monotonic(), {'id': rid, 'server': bound, 'return_code': int(r.return_code),\n"),
    ("        now = time.monotonic()\n        self.seq += 1\n",
     "        now = time.monotonic()\n        self.observe_server(now)\n        self.seq += 1\n"),
    ("                     'received': self.nav is not None, 'active': self.nav or []}}\n",
     "                     'received': self.nav is not None, 'active': self.nav or [], 'server': self.server,\n"
     "                     'observed_s': None if self.server_since is None else round(now - self.server_since, 3)}}\n"),
])

relay = apply('edge_link/edge_watchdog_relay.py', [
    ("이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다.",
     "서버 결속: 상태 증거는 (브리지 부팅, Central 상태 발행자 GID)에 묶는다. 결속이 바뀌면 상태 발행자를 **없애** Watchdog가 옛 관측을\n"
     "버리게 한다. 늦은 증거는 같은 브리지 부팅이면 순번(seq)으로, 지나간 부팅이면 부팅 목록으로 거부한다. 새 서버를 SERVER_SETTLE_S 이상\n"
     "지켜본 뒤에야 발행자를 다시 만든다.\n"
     "이 0.5 s는 '관측을 다시 열어도 되는 조건'일 뿐 유휴 증명이 아니다. 유휴 판정은 Watchdog의 기존 절차(발행자 안정 시간 + 그 뒤의 빈\n"
     "전체 취소 + 활성 목표 없음)가 한다. 이 노드는 상태를 지어내지 않고 옛 목표를 끝난 것으로 만들지 않는다.\n"
     "이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다."),
    ("import sys\nimport time\n", "import sys\nimport threading\nimport time\n"),
    ("CANCEL_WAIT_S = 1.5        # Watchdog의 cancel_response_timeout_s(2.0)보다 짧게 끝내 실패를 명확히 돌려준다\n",
     "CANCEL_WAIT_S = 1.5        # Watchdog의 cancel_response_timeout_s(2.0)보다 짧게 끝내 실패를 명확히 돌려준다\n"
     "SERVER_SETTLE_S = 0.5      # 새 서버의 보관 상태가 브리지에 도착할 시간(Watchdog status_settle_s 기본값과 같음)\n"
     "RETIRED_KEPT = 64          # 늦은 증거를 거부할 지나간 브리지 부팅의 보관 수\n"),
    ("        self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)\n",
     "        self.binding = None          # (bridge_boot, Central 상태 발행자 GID). None = 결속 없음\n"
     "        self.retired_boots = []      # 지나간 브리지 부팅(여기서 온 증거는 늦은 것으로 보고 거부)\n"
     "        self.status_pub = None       # 현재 결속을 충분히 지켜봤을 때만 존재. 없으면 Watchdog에는 상태 증거가 없다\n"
     "        self.bind_lock = threading.RLock()\n"),
    ("        self.pending = {}                     # 취소 요청 id → (Future, 마감)\n",
     "        self.pending = {}                     # 취소 요청 id → (Future, 마감, 요청 때의 결속)\n"),
    ("        self.stats = {'accepted': 0, 'stale_token': 0, 'replayed': 0, 'no_agent': 0, 'bad': 0, 'cancel_timeout': 0}\n",
     "        self.stats = {'accepted': 0, 'stale_token': 0, 'replayed': 0, 'no_agent': 0, 'bad': 0, 'cancel_timeout': 0,\n"
     "                      'late_boot': 0, 'reply_unbound': 0}\n"),
    ("        for rid, (fut, deadline) in list(self.pending.items()):\n",
     "        for rid, (fut, deadline, _) in list(self.pending.items()):\n"),
    ("        if self.last is not None and boot == self.last[0] and seq <= self.last[1]:\n"
     "            self.stats['replayed'] += 1\n"
     "            return\n"
     "        self.last = (boot, seq)\n"
     "        reply = d.get('cancel_reply')\n"
     "        if isinstance(reply, dict) and reply.get('id') in self.pending:\n"
     "            fut, _ = self.pending.pop(reply['id'])\n"
     "            if not fut.done():\n"
     "                fut.set_result(reply)\n"
     "        if nav.get('received') and active != self.active_sent:\n"
     "            self._publish_status(active)\n",
     "        server = nav.get('server') if isinstance(nav.get('server'), str) and nav.get('server') else None\n"
     "        key = None if server is None else (boot, server)\n"
     "        with self.bind_lock:\n"
     "            if boot in self.retired_boots:\n"
     "                self.stats['late_boot'] += 1\n"
     "                return                       # 지나간 브리지의 늦은 증거: 상태·취소 응답·하트비트 모두 쓰지 않는다\n"
     "            if self.last is not None and boot == self.last[0] and seq <= self.last[1]:\n"
     "                self.stats['replayed'] += 1\n"
     "                return\n"
     "            if self.last is not None and boot != self.last[0]:\n"
     "                self.retired_boots = (self.retired_boots + [self.last[0]])[-RETIRED_KEPT:]\n"
     "            self.last = (boot, seq)\n"
     "            mature = self._bind(key, nav.get('observed_s'))\n"
     "            reply = d.get('cancel_reply')\n"
     "            rid = reply.get('id') if isinstance(reply, dict) else None\n"
     "            entry = self.pending.pop(rid, None) if isinstance(rid, str) else None    # tick의 시간초과 처리와 겹쳐도 한쪽만 가져간다\n"
     "            if entry is not None:\n"
     "                fut, _, asked = entry\n"
     "                proof = key is not None and asked == key == self.binding and reply.get('server') == server\n"
     "                if not proof:\n"
     "                    self.stats['reply_unbound'] += 1\n"
     "                if not fut.done():\n"
     "                    fut.set_result(reply if proof else None)      # None → ERROR_REJECTED: 유휴 증명으로 쓰이지 않는다\n"
     "            if mature and nav.get('received') and active != self.active_sent:\n"
     "                self._publish_status(active)\n"),
    ("    def _publish_status(self, active):\n",
     "    def _bind(self, key, observed_s):\n"
     "        \"\"\"결속이 바뀌면 옛 상태 발행자를 없앤다. 현재 결속을 충분히 지켜봤으면 발행자를 만들고 True. bind_lock을 쥐고 부른다.\"\"\"\n"
     "        if key != self.binding:\n"
     "            if self.status_pub is not None:\n"
     "                self.destroy_publisher(self.status_pub)      # 옛 서버의 보관 상태를 현재 증거로 남기지 않는다\n"
     "                self.status_pub = None\n"
     "            self.binding, self.active_sent = key, None\n"
     "        mature = key is not None and type(observed_s) in (int, float) and observed_s >= SERVER_SETTLE_S\n"
     "        if mature and self.status_pub is None:\n"
     "            self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)\n"
     "            self.active_sent = None\n"
     "        return mature\n"
     "\n"
     "    def _publish_status(self, active):\n"),
    ("        self.pending[rid] = (fut, time.monotonic() + CANCEL_WAIT_S)\n",
     "        with self.bind_lock:\n"
     "            self.pending[rid] = (fut, time.monotonic() + CANCEL_WAIT_S, self.binding if self.status_pub is not None else None)\n"),
])
with open(out, 'x') as f:
    f.write(''.join(bridge + relay))
print('ok', len(bridge), len(relay))
