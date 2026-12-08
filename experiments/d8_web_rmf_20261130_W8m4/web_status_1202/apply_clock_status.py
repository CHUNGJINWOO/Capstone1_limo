#!/usr/bin/env python3
"""[Claude-04] 표시 전용 수정: 시계 게이트 닫힘·센서 전달 차단·Central 기록 미연결을 웹에 보인다.
판정·차단 사유(block_reasons)·motion_allowed·권한은 바꾸지 않는다. 각 치환은 정확히 1곳이어야 한다.
사용: apply_clock_status.py <fleet_control>"""
import sys
from pathlib import Path
root = Path(sys.argv[1])
def sub(rel, old, new):
    p = root / rel; s = p.read_text()
    assert s.count(old) == 1, (rel, old[:60], s.count(old))
    p.write_text(s.replace(old, new))

A = 'agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py'
sub(A, """                              'block_reasons': [binder['edge_reason']] if binder.get('edge_state') in ('TIMEOUT_STOPPED', 'FAULT_LATCHED') else []}
""", """                              'block_reasons': [binder['edge_reason']] if binder.get('edge_state') in ('TIMEOUT_STOPPED', 'FAULT_LATCHED') else []}
            # 시계 게이트가 닫히면 연결 보고가 와도 센서·TF가 Central로 넘어가지 않는다. 표시용으로 그대로 전한다(판정에 쓰지 않음).
            cg = e.get('clock_gate')
            if isinstance(cg, dict) and type(cg.get('ok')) is bool:
                bundle['edge']['clock_gate'] = {'ok': cg['ok'], 'reason': str(cg.get('reason'))[:80], 'latched': cg.get('latched') is True}
""")

S = 'server/fleet_server/distributed.py'
sub(S, """    epoch = edge.get('epoch')
""", """    epoch = edge.get('epoch')
    cg = edge.get('clock_gate')           # 새로운 Edge 보고에 있을 때만. 없으면 None(열림으로 간주하지 않는다)
    clock_gate = ({'ok': cg['ok'], 'reason': _text(cg.get('reason')), 'latched': cg.get('latched') is True}
                  if isinstance(cg, dict) and type(cg.get('ok')) is bool else None)
""")
sub(S, """'central_session': _text(central.get('central_session')), 'sensors': sensors,
""", """'central_session': _text(central.get('central_session')), 'sensors': sensors, 'clock_gate': clock_gate,
""")

O = 'server/fleet_server/static/distributed_ops_panel.js'
sub(O, """  /** 연결·센서·안전 증거·구동 가능 상태를 따로 보여 준다.""", """  /** 시계 게이트 문장. 보고가 없으면 null(열림이라고 쓰지 않는다). 연결 ONLINE은 센서가 Central에 전달된다는 뜻이 아니다. */
  function clockGateText(d) {
    const g = d && d.clock_gate;
    if (!g || typeof g.ok !== 'boolean') return null;
    if (g.ok) return '열림 · 센서 전달 가능(주행 허가 아님)';
    return `닫힘 · ${g.reason || '사유 미수신'}${g.latched ? ' · 다시 시작할 때까지 유지' : ''} · 닫힌 동안 LIMO 센서·TF가 Central로 넘어가지 않아 지도가 갱신되지 않습니다`;
  }

  /** 연결·센서·안전 증거·구동 가능 상태를 따로 보여 준다.""")
sub(O, """    return [
      { label: '연결', text: `Edge ${d.edge || 'UNKNOWN'} · Central ${d.central || 'UNKNOWN'}`, ok: link },""", """    const clock = clockGateText(d), closed = Boolean(clock) && d.clock_gate.ok === false;
    return [
      { label: '연결', text: `Edge ${d.edge || 'UNKNOWN'} · Central ${d.central || 'UNKNOWN'}${closed ? ' · 센서 전달 차단(시계 게이트)' : ''}`, ok: link && !closed },""")
sub(O, """      { label: '구동 가능', text: `${summary.state === 'ADMISSIBLE' ? '새 임무 접수 가능' : summary.state === 'BLOCKED' ? '새 임무 차단' : 'UNKNOWN'} · ${authority}`, ok: summary.state === 'ADMISSIBLE' },
    ];""", """      { label: '구동 가능', text: `${summary.state === 'ADMISSIBLE' ? '새 임무 접수 가능' : summary.state === 'BLOCKED' ? '새 임무 차단' : 'UNKNOWN'} · ${authority}`, ok: summary.state === 'ADMISSIBLE' },
      ...(clock ? [{ label: '시계 게이트', text: clock, ok: !closed }] : []),
    ];""")
sub(O, """safetyEvidence, locationLabel""", """safetyEvidence, clockGateText, locationLabel""") if 'safetyEvidence, locationLabel' in (root / O).read_text() else None

E = 'server/fleet_server/static/edge_panel.js'
sub(E, """    return { level: stops.length ? 'warn' : 'none', title: stops.length ? 'Edge 정지 사유 보고' : 'Edge 연결 보고 수신', next: '연결 보고는 안전 정상이나 주행 허가가 아닙니다.',
      lines: ['서버 판정: ONLINE(Agent 보고가 새로움)', `Edge 안전 게이트 보고: ${d.safety_gate || '미확인'}`, `Watchdog 보고: ${d.watchdog || '미확인'}`,""", """    const shut = Boolean(d.clock_gate) && d.clock_gate.ok === false;      // 연결 보고는 와도 센서 전달이 막힌 상태
    return { level: stops.length || shut ? 'warn' : 'none', title: shut ? 'Edge 보고 수신 · 시계 게이트 닫힘(센서 전달 차단)' : stops.length ? 'Edge 정지 사유 보고' : 'Edge 연결 보고 수신', next: '연결 보고는 안전 정상이나 주행 허가가 아닙니다.',
      lines: ['서버 판정: ONLINE(Agent 보고가 새로움)', ...(shut ? [`시계 게이트: ${d.clock_gate.reason || '사유 미수신'}${d.clock_gate.latched ? ' (다시 시작할 때까지 유지)' : ''}`] : []), `Edge 안전 게이트 보고: ${d.safety_gate || '미확인'}`, `Watchdog 보고: ${d.watchdog || '미확인'}`,""")

J = 'server/fleet_server/static/app.js'
sub(J, """        ...Object.entries(dist.sensors).map(""", """        ...(dist.clock_gate ? [`시계 게이트 ${dist.clock_gate.ok ? '열림' : `닫힘 · ${dist.clock_gate.reason ?? 'UNKNOWN'} · 센서 전달 차단`}`] : []),
        ...Object.entries(dist.sensors).map(""")
sub(J, """      ['LiDAR', fresh ? s.lidar?.status || 'UNKNOWN' : 'UNKNOWN'],
      ['Depth', fresh ? s.depth_camera?.status || 'UNKNOWN' : 'UNKNOWN'],""", """      // 분산 구성은 단일 구성의 state.lidar가 없다. 서버가 판정한 Central 수신 나이를 쓴다(끊김·오래된 보고는 UNKNOWN).
      ['LiDAR', !fresh ? 'UNKNOWN' : r.distributed ? r.distributed.sensors?.lidar?.status || 'UNKNOWN' : s.lidar?.status || 'UNKNOWN'],
      ['Depth', !fresh ? 'UNKNOWN' : r.distributed ? r.distributed.sensors?.depth?.status || 'UNKNOWN' : s.depth_camera?.status || 'UNKNOWN'],""")
sub(J, """    $('recordingPath').textContent = rec?.run_dir ? `저장 경로: ${rec.run_dir}${rec.bag_bytes != null ? ` · ${rec.bag_bytes} bytes` : ''}` : '저장 경로 미확인';""", """    $('recordingPath').textContent = sel?.distributed && !rec ? 'Central 원본 기록(rosbag)은 웹에 연결되어 있지 않습니다. 기록 여부·완결 여부는 Central 기록 도구에서 확인하세요.'
      : rec?.run_dir ? `저장 경로: ${rec.run_dir}${rec.bag_bytes != null ? ` · ${rec.bag_bytes} bytes` : ''}` : '저장 경로 미확인';""")
print('applied')
