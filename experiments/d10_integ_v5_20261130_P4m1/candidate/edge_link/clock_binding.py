"""시계 증거를 ROS writer·세션에 결속한다. 호출은 Central 연결부가 직렬화한다."""

import re
from typing import NamedTuple

from clock_ingest_wire import HEALTH, PROBE, HEARTBEAT, INGEST_ERROR, valid_writer_gid
from sync_monitor import verify_clock_health_hmac

PATH_FAILED = 'EDGE_EVIDENCE_PATH_FAILED:'
SESSION_CHANGED = 'EDGE_SESSION_CHANGED'
SESSION_ID = re.compile(r'[0-9a-f]{16}')
HEX_GID = re.compile(r'[0-9a-f]{48}')


class Decision(NamedTuple):
    accept: bool
    reason: str | None


class ClockBinding:
    def __init__(self, key: bytes, robot_id: str, heartbeat_timeout_ns=1_000_000_000,
                 graph_fresh_ns=300_000_000, hold_ns=500_000_000,
                 frame_max_age_ns=1_000_000_000, frame_future_ns=50_000_000):
        self._key = key
        self._robot_id = robot_id
        self._heartbeat_timeout = heartbeat_timeout_ns
        self._graph_fresh = graph_fresh_ns
        self._hold = hold_ns
        self._max_age = frame_max_age_ns
        self._future = frame_future_ns
        self._latched = None
        self._instance = None
        self._seq = 0
        self._rx = None
        self._heartbeat = None
        self._graph_time = None
        self._graph = {HEALTH: (), PROBE: ()}
        self._duplicates = {}
        self._missing = {HEALTH: {}, PROBE: {}}
        self._edge = None
        self._probe_gid = None
        self._pending = {}

    @property
    def latched(self) -> str | None:
        return self._latched

    def _fail(self, reason):
        if self._latched is None:
            self._latched = reason
            # 경로 장애 뒤 옛 writer가 돌아와도 이전 결속을 재사용할 수 없다.
            self._edge = self._probe_gid = self._graph_time = None
            self._pending.clear()
            self._duplicates.clear()
            for pending in self._missing.values():
                pending.clear()
            self._graph = {HEALTH: (), PROBE: ()}
        return self._latched

    def check_stream(self, frame, now_mono_ns) -> str | None:
        if self._latched:
            return self._latched
        if self._instance is not None and frame.ingest_instance != self._instance:
            return self._fail(PATH_FAILED + 'INSTANCE_CHANGED')
        if frame.frame_seq != self._seq + 1:
            return self._fail(PATH_FAILED + 'SEQ')
        rx = frame.rx_mono_ns
        if (not -self._future <= now_mono_ns - rx <= self._max_age
                or (self._rx is not None and rx < self._rx)):
            return self._fail(PATH_FAILED + 'STALE_FRAME')
        # 긴 처리 지연 뒤 도착한 새 생존 프레임으로 이미 끝난 기한을 되살리지 않는다.
        if why := self.check_alive(now_mono_ns):
            return why
        if frame.type == INGEST_ERROR:
            return self._fail(PATH_FAILED + 'INGEST_ERROR')
        if frame.type not in (HEALTH, PROBE, HEARTBEAT):
            return self._fail(PATH_FAILED + 'FRAME_INVALID')
        self._instance, self._seq, self._rx = frame.ingest_instance, frame.frame_seq, rx
        if frame.type == HEARTBEAT:
            self._heartbeat = rx
        return None

    def check_alive(self, now_mono_ns) -> str | None:
        # 첫 생존 신호 전에는 그래프가 없어 닫힌다. 시작 시한 값은 연결부에서 결정한다.
        if not self._latched and self._heartbeat is not None:
            if now_mono_ns - self._heartbeat > self._heartbeat_timeout:
                return self._fail(PATH_FAILED + 'HEARTBEAT_TIMEOUT')
        return self._latched

    def on_stream_end(self, detail: str = 'EOF') -> str:
        # EOF, 연결 재설정, 끝에 남은 부분 프레임은 모두 동일한 경로 상실이다.
        # 연결부가 FrameError를 관측한 경우에만 고정된 별도 사유를 넘긴다.
        return self._fail(PATH_FAILED + ('FRAME_INVALID' if detail == 'FRAME_INVALID' else 'EOF'))

    def _fixed_gid(self, kind):
        return self._edge[2] if kind == HEALTH and self._edge else (
            self._probe_gid if kind == PROBE else None
        )

    def update_graph(self, graph: dict, now_mono_ns) -> str | None:
        if self._latched:
            return self._latched
        if not isinstance(graph, dict):
            return self._fail(PATH_FAILED + 'FRAME_INVALID')
        taken = graph.get('taken_mono_ns')
        if (type(taken) is not int or taken < 0 or taken > now_mono_ns + self._future
                or (self._rx is not None and taken > self._rx)
                or (self._graph_time is not None and taken < self._graph_time)):
            return self._fail(PATH_FAILED + 'FRAME_INVALID')
        parsed = {}
        for kind, name in ((HEALTH, 'health'), (PROBE, 'probe')):
            entries = graph.get(name)
            if not isinstance(entries, list) or len(entries) > 8:
                return self._fail(PATH_FAILED + 'FRAME_INVALID')
            if any(not isinstance(e, str) or not HEX_GID.fullmatch(e) for e in entries):
                return self._fail(PATH_FAILED + 'FRAME_INVALID')
            gids = tuple(bytes.fromhex(e) for e in entries)
            if any(not valid_writer_gid(gid) for gid in gids):
                return self._fail(PATH_FAILED + 'FRAME_INVALID')
            parsed[kind] = gids
        if self._graph_time is not None and taken - self._graph_time > self._graph_fresh:
            self._duplicates.clear()
        self._graph_time, self._graph = taken, parsed
        if now_mono_ns - taken > self._graph_fresh:
            return None
        for kind, gids in parsed.items():
            fixed = self._fixed_gid(kind)
            if fixed is not None and gids and gids != (fixed,):
                return self._fail(SESSION_CHANGED)
            if len(gids) > 1:
                if taken - self._duplicates.setdefault(kind, taken) > self._hold:
                    return self._fail(SESSION_CHANGED)
            else:
                self._duplicates.pop(kind, None)
                if gids:
                    self._missing[kind].pop(gids[0], None)
        return None

    def _graph_decision(self, kind, gid, now):
        if self._graph_time is None or now - self._graph_time > self._graph_fresh:
            return Decision(False, PATH_FAILED + 'GRAPH_STALE')
        gids = self._graph[kind]
        if gids == (gid,):
            self._missing[kind].clear()
            return Decision(True, None)
        if self._fixed_gid(kind) is None and len(gids) < 2:
            first_by_gid = self._missing[kind]
            if gid not in first_by_gid and len(first_by_gid) == 8:
                return Decision(False, self._fail(PATH_FAILED + 'GRAPH_MISMATCH'))
            rx = now if self._rx is None else self._rx
            if rx - first_by_gid.setdefault(gid, rx) > self._hold:
                return Decision(False, self._fail(PATH_FAILED + 'GRAPH_MISMATCH'))
        # 유예된 자료는 저장하거나 뒤늦게 Monitor에 전달하지 않는다.
        return Decision(False, PATH_FAILED + 'GRAPH_PENDING')

    def _authenticate(self, msg, kind):
        if self._latched:
            return Decision(False, self._latched)
        try:
            signed = isinstance(msg, dict) and verify_clock_health_hmac(msg, self._key)
        except (TypeError, ValueError, RecursionError):
            signed = False
        if not signed:
            return Decision(False, 'EDGE_HEALTH_AUTH_FAILED' if kind == HEALTH else 'PROBE_AUTH_FAILED')
        if msg.get('robot_id') != self._robot_id:
            return Decision(False, 'EDGE_HEALTH_ROBOT_MISMATCH' if kind == HEALTH else 'PROBE_ROBOT_MISMATCH')
        return None

    def _check(self, kind, msg, gid, now):
        self._pending.pop(kind, None)
        if decision := self._authenticate(msg, kind):
            return decision
        if kind == PROBE and self._edge is None:
            return Decision(False, 'PROBE_NO_EDGE_SESSION')
        if not valid_writer_gid(gid):
            return Decision(False, self._fail(PATH_FAILED + 'FRAME_INVALID'))
        boot, session = msg.get('boot_id'), msg.get('session_id')
        if not isinstance(boot, str) or not boot or not isinstance(session, str) or not SESSION_ID.fullmatch(session):
            return Decision(False, self._fail(SESSION_CHANGED))
        if self._edge is not None:
            if (boot, session) != self._edge[:2]:
                return Decision(False, self._fail(SESSION_CHANGED))
            if kind == PROBE:
                health_gid = self._edge[2]
                if gid == health_gid:
                    return Decision(False, self._fail(PATH_FAILED + 'FRAME_INVALID'))
                if gid[:12] != health_gid[:12]:
                    return Decision(False, self._fail(SESSION_CHANGED))
            fixed = self._fixed_gid(kind)
            if fixed is not None and fixed != gid:
                return Decision(False, self._fail(SESSION_CHANGED))
        decision = self._graph_decision(kind, gid, now)
        if decision.accept:
            self._pending[kind] = (boot, session, gid, msg['hmac_hex'])
        return decision

    def check_health(self, msg, gid, now_mono_ns) -> Decision:
        return self._check(HEALTH, msg, gid, now_mono_ns)

    def check_probe(self, msg, gid, now_mono_ns) -> Decision:
        return self._check(PROBE, msg, gid, now_mono_ns)

    def _commit(self, kind, msg, gid):
        expected = self._pending.pop(kind, None)
        actual = (msg.get('boot_id'), msg.get('session_id'), gid, msg.get('hmac_hex'))
        if self._latched or expected is None or expected != actual:
            return
        # 호출자는 기존 Monitor가 nonce와 순번까지 확인해 수락했을 때만 commit한다.
        if kind == HEALTH and self._edge is None:
            self._edge = actual[:3]
        if kind == PROBE and self._edge is not None and self._probe_gid is None:
            self._probe_gid = gid

    def commit_health(self, msg, gid) -> None:
        self._commit(HEALTH, msg, gid)

    def commit_probe(self, msg, gid) -> None:
        self._commit(PROBE, msg, gid)
