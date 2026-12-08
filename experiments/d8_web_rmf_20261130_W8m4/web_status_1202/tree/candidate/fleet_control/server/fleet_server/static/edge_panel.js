'use strict';
/* 분산 Edge 링크 상태 카드 (2026-11-26, claude-02). 읽기 전용.
   무엇: Agent가 보고한 state.edge(Central Command Adapter 상태)를 사람이 읽는 문장으로 보여 준다.
   왜: Edge(LIMO 역할)가 멈춘 이유(TIMEOUT/FAULT·사유), 마지막으로 거부된 명령의 판정, 링크 단절 여부, 그리고
       "운영자 재승인이 필요한지 / Edge 로컬 reset이 먼저 필요한지"를 운영자가 구분해야 재개 판단을 할 수 있다.
   안전: 이 카드에는 버튼이 없다. 웹에서 승인·reset·속도 명령을 보내는 경로를 만들지 않는다(웹→모터 직접 경로 금지).
         재승인 경로는 서버 권한·Lease를 거치는 별도 계약으로 제안만 했다(CP-G07). 표시값은 인증되지 않은 관측값이다.
   순수 함수 view()는 Node 시험용으로 내보낸다. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.EdgePanel = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  const EDGE = { BOOT_STOPPED: '정지(세션 없음)', SESSION_PENDING: '세션 열림·무장 대기', ARMED: '무장(0 속도)', DRIVING: '주행 명령 수락 중',
    TIMEOUT_STOPPED: '타임아웃 정지', FAULT_LATCHED: '장애 래치(로컬 reset 필요)', NO_HEARTBEAT: 'Edge 하트비트 없음' };
  const DECISION = { ACCEPTED: '수락', OLD_SESSION: '이전 세션 명령 거부', STALE_TOKEN: '오래된(지연) 명령 거부', STALE_SEQ: '순서 역전 명령 거부',
    NEW_SESSION_REQUIRED: '정지 후 새 세션 필요', LATCHED: '래치 중 거부', NO_SESSION: '세션 없음', TOKEN_BEFORE_SESSION: '세션 이전 토큰 거부' };
  const REASON = { NOT_APPROVED: '시작 후 아직 승인 안 됨', EDGE_HEARTBEAT_LOST: 'Edge 하트비트 끊김(링크 단절 의심)', OPERATOR_REVOKE: '운영자가 중지함',
    ARM_TIMEOUT: '무장 시간 초과', OPEN_TIMEOUT: '세션 열기 시간 초과', SESSION_OR_GENERATION_MISMATCH: '세션·세대 불일치', NO_EDGE_HEARTBEAT: 'Edge가 보이지 않음' };
  const reasonText = r => { const s = String(r || ''); if (REASON[s]) return REASON[s];
    if (s.startsWith('EDGE_')) return 'Edge 정지: ' + s.slice(5); if (s.startsWith('OPEN_REJECTED:')) return 'Edge가 세션 거부: ' + s.slice(14); return s || '-'; };

  const LINK = { STALE: ['Edge 상태 오래됨', 'bad'], OFFLINE: ['Edge 연결 끊김', 'bad'], UNRECEIVED: ['Edge 보고 없음', 'warn'], UNKNOWN: ['Edge 상태 확인 불가', 'warn'] };
  /** 분산 구성(state.distributed.edge). 신선도는 서버 판정(robot.distributed.edge)만 쓴다. 연결 보고는 안전·주행 허가의 근거가 아니므로 'ok'로 보이지 않는다. */
  function distributedView(state, d) {
    if (d.edge !== 'ONLINE') {
      const status = LINK[d.edge] ? d.edge : 'UNKNOWN';
      return { level: LINK[status][1], title: LINK[status][0], lines: [`서버 판정: ${status}`], next: '지난 Edge 값을 판단 근거로 쓰지 마세요.' };
    }
    const e = (state && state.distributed && state.distributed.edge) || {};
    const stops = Array.isArray(e.block_reasons) ? e.block_reasons.map(String) : [];
    const shut = Boolean(d.clock_gate) && d.clock_gate.ok === false;      // 연결 보고는 와도 센서 전달이 막힌 상태
    return { level: stops.length || shut ? 'warn' : 'none', title: shut ? 'Edge 보고 수신 · 시계 게이트 닫힘(센서 전달 차단)' : stops.length ? 'Edge 정지 사유 보고' : 'Edge 연결 보고 수신', next: '연결 보고는 안전 정상이나 주행 허가가 아닙니다.',
      lines: ['서버 판정: ONLINE(Agent 보고가 새로움)', ...(shut ? [`시계 게이트: ${d.clock_gate.reason || '사유 미수신'}${d.clock_gate.latched ? ' (다시 시작할 때까지 유지)' : ''}`] : []), `Edge 안전 게이트 보고: ${d.safety_gate || '미확인'}`, `Watchdog 보고: ${d.watchdog || '미확인'}`,
        `Edge 정지 사유: ${stops.join(', ') || '보고 없음'}`, `부팅 ${e.boot_id ?? '-'} · 세대 ${e.epoch ?? '-'}`] };
  }

  /** state.edge(단독 Adapter 구성) 또는 분산 구성의 보고 → 표시 모델. level: ok | warn | bad | none */
  function view(state, distributed) {
    const e = (state && typeof state.edge === 'object' && state.edge) || null;
    if ((!e || e.status === 'NOT_CONFIGURED') && distributed) return distributedView(state, distributed);
    if (!e || e.status === 'NOT_CONFIGURED') return { level: 'none', title: '분산 Edge 미구성', lines: ['이 로봇은 Central/Edge 분산 구성이 아닙니다.'], next: '' };
    if (e.status === 'STALE') return { level: 'bad', title: 'Edge 상태 오래됨', lines: [`마지막 보고 ${e.age_s ?? '?'} s 전 — Central Adapter 정지 또는 Agent 단절`], next: '상태를 판단 근거로 쓰지 마세요.' };
    const lines = [
      `Edge: ${EDGE[e.edge_state] || e.edge_state || '-'}${e.edge_reason ? ' · ' + e.edge_reason : ''}`,
      `Central: ${e.adapter_state || '-'} · ${reasonText(e.reason)}`,
      `마지막 판정: ${DECISION[e.edge_last_decision] || e.edge_last_decision || '-'}`,
      `하트비트 나이: ${e.edge_heartbeat_age_s ?? '-'} s · 세대 ${e.generation ?? '-'} · 승인 ${e.approved_count ?? 0}회 · 정지 ${e.hold_count ?? 0}회`,
    ];
    let next = '', level = 'ok', title = 'Edge 링크 정상';
    if (e.status === 'HOLD_NEEDS_APPROVAL') {
      level = 'warn'; title = '주행 보류 — 운영자 재승인 필요';
      next = e.edge_local_reset_required ? '먼저 로봇(Edge) 쪽 로컬 reset이 필요합니다. 그 뒤 재승인해야 합니다. 자동 재개는 없습니다.'
                                         : '재승인 전에는 주행하지 않습니다. 자동 재개는 없습니다.';
      if (e.edge_state === 'NO_HEARTBEAT' || String(e.reason).includes('HEARTBEAT')) { level = 'bad'; title = '링크 단절 — 주행 보류'; }
    } else if (e.status !== 'ACTIVE') { level = 'warn'; title = `세션 진행 중 (${e.status})`; }
    return { level, title, lines, next };
  }

  function mount(host, opts) {
    const render = () => {
      const r = opts.getRobot ? opts.getRobot() : null;
      const v = opts.isConnected && !opts.isConnected()
        ? { level: 'warn', title: '서버 연결 없음 · Edge 상태 확인 불가', lines: ['지난 값은 표시하지 않습니다.'], next: '' }
        : view(r && r.state, r && r.distributed);
      host.dataset.level = v.level;
      host.innerHTML = `<h2>분산 Edge 링크</h2><p class="muted small">읽기 전용 · 승인/Reset 버튼 없음(서버 경유 계약 제안 중)</p>`
        + `<p><strong data-edge-title>${esc(v.title)}</strong></p><ul>${v.lines.map(l => `<li>${esc(l)}</li>`).join('')}</ul>`
        + (v.next ? `<p data-edge-next>${esc(v.next)}</p>` : '');
    };
    render();
    return setInterval(render, 1000);
  }
  return { view, mount };
});
