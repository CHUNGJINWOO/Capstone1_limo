"""Edge 링크 상태 보고 블록 (분산 SIMULATION/향후 분산 실차 공용, 읽기 전용) — claude-02, 2026-11-26.

무엇: Central Command Adapter(fleet_control/dist_sim/central_command_adapter.py)가 발행하는 /central/adapter_status_json을
      받아 Agent state의 'edge' 키로 서버·웹에 보고한다. 서버는 state를 그대로 저장하므로 서버 코드 변경이 필요 없다.
왜: 운영자가 웹에서 "Edge가 왜 멈췄는지(TIMEOUT/FAULT·사유)", "운영자 재승인이 필요한지", "링크가 살아 있는지"를 구분해야
    재개 판단을 할 수 있다. 이 블록은 **표시용**이다: 모터 경로·승인 권한과 무관하며 Agent는 이것으로 아무것도 실행하지 않는다.
데이터 흐름: Adapter(10 Hz JSON) → on_message(수신 시각 기록) → report(now) → state['edge'].
            분산 구성이 아니면(토픽 없음) status='NOT_CONFIGURED'로 보고한다(가짜 정상값을 만들지 않는다).
안전·한계: 수신 나이가 stale_after_s를 넘으면 마지막 값을 'STALE'로 표시한다. 메시지 내용은 인증되지 않은 관측값이다.
"""
import json
import time

TOPIC = '/central/adapter_status_json'
_FIELDS = ('adapter_state', 'reason', 'needs_operator_approval', 'edge_state', 'edge_reason', 'edge_heartbeat_age_s',
           'edge_last_decision', 'session_id', 'generation', 'approved_count', 'hold_count')
# 표시용 블록이 상태 POST(와 그 응답으로 받는 lease 갱신)를 깨지 않도록 크기와 타입을 제한한다.
_MAX_MESSAGE_CHARS = 4096
_MAX_TEXT = 120


def _bounded(value):
    """문자열은 자르고, bool·유한한 작은 수만 통과시킨다. 그 밖(중첩 객체·목록·NaN·거대 정수)은 버린다."""
    if isinstance(value, str):
        return value[:_MAX_TEXT]
    if isinstance(value, bool) or (isinstance(value, (int, float)) and -2**64 < value < 2**64):
        return value
    return None


class EdgeLinkView:
    def __init__(self, stale_after_s=1.0):
        self.stale_after_s = stale_after_s
        self._last = None          # (monotonic 수신 시각, dict)
        self.bad_messages = 0

    def on_message(self, data, now=None):
        try:
            if len(data) > _MAX_MESSAGE_CHARS:
                raise ValueError('oversize')
            v = json.loads(data)
        except (TypeError, ValueError, RecursionError):
            self.bad_messages += 1
            return
        if isinstance(v, dict):
            self._last = (time.monotonic() if now is None else now, v)
        else:
            self.bad_messages += 1

    def report(self, now=None):
        now = time.monotonic() if now is None else now
        if self._last is None:
            return {'status': 'NOT_CONFIGURED', 'age_s': None, 'bad_messages': self.bad_messages}
        age = now - self._last[0]
        d = {k: _bounded(self._last[1].get(k)) for k in _FIELDS}
        out = dict(d)
        # session_id는 40비트 난수라 JS Number로도 정확하지만, 표시용이므로 문자열로 보낸다(정밀도 논쟁 회피).
        if out.get('session_id') is not None:
            out['session_id'] = str(out['session_id'])
        if age > self.stale_after_s:
            status = 'STALE'                       # Adapter가 죽었거나 Agent와 끊김: 판단 근거로 쓰지 말 것
        elif d.get('adapter_state') == 'ACTIVE':
            status = 'ACTIVE'
        elif d.get('needs_operator_approval'):
            status = 'HOLD_NEEDS_APPROVAL'
        else:
            status = str(d.get('adapter_state') or 'UNKNOWN')
        out.update(status=status, age_s=round(age, 3), bad_messages=self.bad_messages,
                   # Edge가 FAULT_LATCHED이면 Central 승인만으로는 재개 불가: LIMO(Edge) 쪽 로컬 reset이 먼저 필요하다.
                   edge_local_reset_required=(d.get('edge_state') == 'FAULT_LATCHED'))
        return out
