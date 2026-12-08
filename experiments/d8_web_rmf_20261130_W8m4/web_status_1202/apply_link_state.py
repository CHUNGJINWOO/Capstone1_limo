#!/usr/bin/env python3
"""[Claude-04] 2차 표시 전용 수정(apply_clock_status.py 뒤에 적용): 통신 지연/차단 구분, 시계 복구 대기, 승인 무효 안내.
판정 필드(edge·central·motion_allowed·block_reasons·권한)는 바꾸지 않는다. 사용: apply_link_state.py <fleet_control>"""
import sys
from pathlib import Path
root = Path(sys.argv[1])
def sub(rel, old, new):
    p = root / rel; s = p.read_text()
    assert s.count(old) == 1, (rel, old[:60], s.count(old))
    p.write_text(s.replace(old, new))

A = 'agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py'
sub(A, """            cg = e.get('clock_gate')
""", """            bundle['edge']['link_connected'] = e.get('link_connected') is True
            if type(hb_age) in (int, float) and math.isfinite(hb_age) and hb_age >= 0:
                bundle['edge']['heartbeat_age_s'] = round(hb_age, 3)
            cg = e.get('clock_gate')
""")

S = 'server/fleet_server/distributed.py'
sub(S, """def runtime_view(robot):""", """def _link_detail(report, age, online):
    \"\"\"표시용: 연결 판정(OFFLINE)의 이유를 지연과 끊김으로 나눈다. 보고가 낡았거나 항목이 없으면 None(추측하지 않는다).\"\"\"
    if not online or age is None or not isinstance(report, dict):
        return None
    source_age = _age(report.get('report_age_s'))
    if source_age is None or source_age + age > 2.0 or type(report.get('link_connected')) is not bool:
        return None
    heartbeat = _age(report.get('heartbeat_age_s'))
    state = ('LINK_DOWN' if not report['link_connected'] else 'NORMAL' if report.get('connected') is True else
             'NO_HEARTBEAT' if heartbeat is None else 'DELAYED' if heartbeat >= 0.5 else 'UNKNOWN')
    return {'state': state, 'heartbeat_age_s': heartbeat}


def runtime_view(robot):""")
sub(S, """    edge_state, central_state = _link(edge, age, online), _link(central, age, online)
""", """    edge_state, central_state = _link(edge, age, online), _link(central, age, online)
    edge_link = _link_detail(edge, age, online)
""")
sub(S, """'sensors': sensors, 'clock_gate': clock_gate,
""", """'sensors': sensors, 'clock_gate': clock_gate, 'edge_link': edge_link,
""")

O = 'server/fleet_server/static/distributed_ops_panel.js'
sub(O, """    return `닫힘 · ${g.reason || '사유 미수신'}""", """    const wait = String(g.reason || '').startsWith('CLOCK_REPROVING') ? '복구 대기(연속 정상 확인 중, 다시 열려도 자동 재개 없음) · ' : '';
    return `닫힘 · ${wait}${g.reason || '사유 미수신'}""")
sub(O, """  /** 연결·센서·안전 증거·구동 가능 상태를 따로 보여 준다.""", """  /** 통신 상태: 정상·지연·끊김을 나눠 적는다. 보고가 없으면 null. */
  function linkText(d) {
    const l = d && d.edge_link;
    if (!l) return null;
    const hb = typeof l.heartbeat_age_s === 'number' ? ` ${l.heartbeat_age_s.toFixed(1)} s` : '';
    return { NORMAL: 'LIMO 통신 정상', DELAYED: `LIMO 통신 지연 · 하트비트${hb}`, NO_HEARTBEAT: 'LIMO 하트비트 없음',
      LINK_DOWN: 'Central 내부 통신 끊김' }[l.state] || 'LIMO 통신 상태 미확인';
  }

  /** 승인이 무효가 된 뒤의 안내. 게이트가 사유를 남겼고 아직 다시 arm하지 않았을 때만. */
  function invalidationText(d) {
    const g = d && d.goal_gate;
    if (!g || g.armed === true || typeof g.last_invalidation !== 'string' || !g.last_invalidation) return null;
    return `이전 승인 무효 · ${g.last_invalidation} · 이전 명령은 다시 실행하지 않음 · 원인 확인 뒤 제어권·Arm부터 다시`;
  }

  /** 연결·센서·안전 증거·구동 가능 상태를 따로 보여 준다.""")
sub(O, """    return [
      { label: '연결',""", """    const comm = linkText(d), voided = invalidationText(d);
    return [
      { label: '연결',""")
sub(O, """      ...(clock ? [{ label: '시계 게이트', text: clock, ok: !closed }] : []),
""", """      ...(clock ? [{ label: '시계 게이트', text: clock, ok: !closed }] : []),
      ...(comm ? [{ label: '통신', text: comm, ok: d.edge_link.state === 'NORMAL' }] : []),
      ...(voided ? [{ label: '승인', text: voided, ok: false }] : []),
""")
sub(O, """clockGateText, locationLabel""", """clockGateText, linkText, invalidationText, locationLabel""")
print('applied')
