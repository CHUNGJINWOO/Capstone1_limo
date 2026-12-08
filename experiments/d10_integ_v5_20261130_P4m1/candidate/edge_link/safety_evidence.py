"""SP1: Edge의 안전 증거를 모으는 부분(ROS 없음). central_net이 받은 원문을 게이트가 판정할 필드로 줄이고, 순서 위반을 래치한다.

여기서는 '정상'을 만들지 않는다. 받지 못한 것은 None이고, 나이는 이 프로세스의 단조 시계로 잰다. 판정은 gate/safety_profile이 한다.
Safety Gate의 boot 변경·fault_epoch 역행·순번 재사용은 기존 Agent의 safety_protocol.GateObservationTracker 규칙을 그대로 쓴다
(host_boot_id는 Central 호스트가 아니라 처음 받은 Edge의 값에 고정한다: 분산 구성에서는 두 호스트가 다르다).
단위: 시간 [s].
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'fleet_control/agent/limo_robot_agent/limo_robot_agent'))
from safety_protocol import GateObservationTracker   # noqa: E402


def _text(v, n=80):
    return v[:n] if isinstance(v, str) else None


def _int(v):
    return v if type(v) is int and 0 <= v < 2**63 else None


def _flag(v):
    return v if type(v) is bool else None


class SafetyStatus:
    """/stall_detector/status_json. 순서 위반은 이 객체(=central_net 프로세스)가 살아 있는 동안 풀리지 않는다."""

    def __init__(self):
        self.tracker = GateObservationTracker()
        self.tracker.host_boot_id = None
        self.rx = None
        self.fields = None

    def feed(self, d, now):
        if not isinstance(d, dict):
            return
        t = self.tracker
        if t.host_boot_id is None and isinstance(d.get('host_boot_id'), str):
            t.host_boot_id = d['host_boot_id']
        t.on_message(d, now)
        problem = ('BOOT_CHANGED' if t.boot_changed else 'FAULT_EPOCH_REGRESSED' if t.epoch_regressed
                   else 'SEQUENCE_OR_CONTRACT_INVALID' if t.r7_invalid else None)
        ready = d.get('reset_readiness') if isinstance(d.get('reset_readiness'), dict) else {}
        ci = d.get('cmd_input') if isinstance(d.get('cmd_input'), dict) else None
        self.rx = now
        self.fields = {
            'state': _text(d.get('state'), 60), 'safety_state': _text(d.get('safety_state'), 40),
            'cmd_blocked': _flag(d.get('cmd_blocked')), 'fault_latched': _flag(d.get('fault_latched')),
            'fault_reasons': [str(x)[:80] for x in (d.get('fault_reasons') or [])][:4],
            # LIMO 로컬 reset이 지금 거부될 이유(Gate 자신의 판정). 표시용이며 Central은 해제하지 않는다.
            'reset_blockers': [str(x)[:80] for x in (ready.get('blockers') or [])][:6],
            'boot_id': _text(d.get('boot_id')), 'fault_epoch': _int(d.get('fault_epoch')),
            'fault_epoch_pending': _int(d.get('fault_epoch_pending')), 'status_seq': _int(d.get('status_seq')),
            'require_operator_unlatch': _flag(d.get('require_operator_unlatch')),
            'enable_auto_reverse': _flag(d.get('enable_auto_reverse')),
            'cmd_input': None if ci is None else {'state': _text(ci.get('state'), 60),
                                                  'allowed': [str(x)[:60] for x in (ci.get('allowed') or [])][:4]},
            # Gate가 스스로 '아직 준비 안 됨'이라고 보고한 항목(icp·scan·depth 등). 없거나 목록이 아니면 None(승인 거부).
            'not_ready': [str(x)[:40] for x in d['not_ready']][:8] if isinstance(d.get('not_ready'), list) else None,
            'order_ok': problem is None, 'order_problem': problem}

    def snapshot(self, now, publishers):
        if self.fields is None:
            return None
        return {**self.fields, 'publishers': publishers, 'age_s': round(now - self.rx, 3)}


class WatchdogStatus:
    """/fleet/motion_watchdog/status. 재시작(새 boot_id)은 게이트가 세대 변경으로 본다. 같은 boot의 시각 역행·옛 boot 재등장은 래치."""

    def __init__(self):
        self.rx = None
        self.fields = None
        self.last = {}                    # boot_id → 마지막 발행 시각 t
        self.current = None
        self.problem = None

    def feed(self, d, now):
        if not isinstance(d, dict):
            return
        boot, t = _text(d.get('boot_id')), d.get('t')
        if boot is None or type(t) not in (int, float) or not math.isfinite(t):
            return                        # 식별할 수 없는 상태는 신선도를 갱신하지 않는다
        if boot != self.current and boot in self.last:
            self.problem = self.problem or 'OLD_BOOT_REAPPEARED'
        elif boot in self.last and t <= self.last[boot]:
            self.problem = self.problem or 'TIME_NOT_INCREASING'
            return                        # 재생·뒤바뀐 순서: 새 증거로 치지 않는다
        self.current = boot
        self.last[boot] = t
        self.rx = now
        self.fields = {'state': _text(d.get('state'), 40), 'reason': _text(d.get('reason'), 60), 'boot_id': boot,
                       'trips': _int(d.get('trips')), 'ready_to_submit': _flag(d.get('ready_to_submit')),
                       'shutting_down': _flag(d.get('shutting_down'))}

    def snapshot(self, now, publishers):
        if self.fields is None:
            return None
        return {**self.fields, 'publishers': publishers, 'order_ok': self.problem is None, 'order_problem': self.problem,
                'age_s': round(now - self.rx, 3)}


class EdgeGateWatch:
    """Edge Command Gate 매개변수 조회 결과. 조회를 보낸 때의 Edge boot에 묶고, 응답 때 boot가 달라졌으면 버린다."""

    NAMES = ['watchdog_status_topic', 'watchdog_status_timeout_ms']

    def __init__(self):
        self.value = None                 # (확인 시각, topic, timeout_ms, edge_boot)

    def accept(self, topic, timeout_ms, boot_at_request, boot_now, now):
        if boot_at_request is None or str(boot_at_request) != str(boot_now):
            return
        self.value = (now, topic if isinstance(topic, str) else None, timeout_ms if type(timeout_ms) is int else None, str(boot_now))

    def snapshot(self, now):
        if self.value is None:
            return None
        t, topic, timeout, boot = self.value
        return {'topic': topic, 'timeout_ms': timeout, 'edge_boot_id': boot, 'age_s': round(now - t, 3)}
