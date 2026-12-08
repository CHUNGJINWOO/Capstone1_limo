'use strict';
/* 분산 구성(Central 목표 게이트) 운영 카드: arm·disarm, 맵핑 START/PAUSE/RESUME/STOP, 지도 저장, 위치 확정.
   학습 요점
   - 이 화면은 요청만 보낸다. 요청은 Fleet 서버(역할·Lease·상호 배제) → Agent → Central 게이트 → Edge 순서의 기존 승인 체인을 탄다.
     브라우저와 서버는 속도·모터 토픽을 만들지 않는다.
   - "접수(202)"와 "성공"은 다르다. 성공은 게이트 상태를 본 Agent가 SUCCEEDED를 보낸 경우뿐이다.
   - 실패·시간 초과·통신 단절 뒤에는 같은 요청을 자동으로 다시 보내지 않는다. 사람이 게이트 상태를 보고 다시 판단한다. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.DistributedOpsPanel = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const OPS = [
    ['arm', 'Arm (이동 허용 요청)'], ['disarm', 'Disarm'],
    ['mapping_start', '맵핑 START'], ['mapping_pause', 'PAUSE'], ['mapping_resume', 'RESUME'], ['mapping_stop', 'STOP'],
    ['save', 'SAVE'], ['confirm_localization', '위치 확정'],
  ];
  const STOP_OPS = ['disarm', 'mapping_pause', 'mapping_stop'];
  const MOVING = ['arm', 'mapping_start', 'mapping_resume'];
  const FINAL = ['SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED'];
  const POLL_MS = 1000, DEADLINE_MS = 40000;

  const MAPPING_LABEL = {
    IDLE: '맵핑 시작 전', RUNNING: '맵핑 진행 중(이동 임무 차단)', PAUSE_REQUESTED: '일시 정지 요청됨 · 정지 확인 전(이동 임무 차단)',
    PAUSED: '일시 정지 · 세션 유지(이동 임무 차단, RESUME 가능)', STOP_REQUESTED: '종료 요청됨 · 정지 확인 전(이동 임무 차단)', STOPPED: '맵핑 종료됨',
  };
  /** 시작 버튼 문구. STOPPED 뒤의 시작은 같은 SLAM 지도를 잇는다. IDLE이라도 새 지도라고 단정하지 않는다(SLAM이 계속 실행 중일 수 있음). */
  function mappingStartText(robot, connected) {
    const state = connected && robot && robot.online && robot.distributed && robot.distributed.goal_gate && robot.distributed.goal_gate.mapping;
    if (state === 'STOPPED') return { label: '같은 지도 이어서 만들기', note: '새 지도를 만들려면 Central의 맵핑 세션을 새로 시작해야 합니다' };
    return { label: state === 'IDLE' ? '맵핑 시작' : '맵핑 START', note: '' };
  }

  /** 맵핑 상태 문구. 서버와 끊겼거나 보고가 없으면 지난 값을 보이지 않는다. */
  function mappingLabel(robot, connected) {
    const state = connected && robot && robot.online && robot.distributed && robot.distributed.goal_gate && robot.distributed.goal_gate.mapping;
    return MAPPING_LABEL[state] || '맵핑 상태 미확인';
  }

  const CENTRAL_MAP_LABEL = {
    NONE: '저장 지도 선택 없음',
    SELECTED_NOT_APPLIED: '선택됨 · Central에 적용되지 않음(이동 차단)',
    APPLIED_GRID_NOT_RECEIVED: 'Central 지도 이름 일치 · 격자 미수신(이동 차단)',
    CONTENT_MISMATCH: 'Central 격자가 선택한 지도와 다름(이동 차단)',
    LOCALIZATION_UNCONFIRMED: '지도 적용 확인 · 위치추정 미확정(이동 차단)',
    READY: '지도 적용·위치추정 확인됨',
    REGISTRY_MAP_INTEGRITY_FAILED: '등록 지도 파일 확인 실패(이동 차단)',
    REGISTRY_MAP_QUARANTINED: '격리된 지도(이동 차단)',
    SELECTION_RECORD_INVALID: '선택 기록 손상(이동 차단) · 선택 해제 필요',
    SELECTION_REQUIRED: 'Central이 저장 지도 모드인데 선택 기록 없음(이동 차단) · 등록 지도 선택 필요',
    LIVE_MAP_UNCONFIRMED: '저장 지도 선택 없음 · 실시간 지도 보고 미확인(이동 차단)',
    APPLIED_MODE_UNCONFIRMED: '선택한 지도 이름 일치 · 저장 지도 모드 보고 없음(이동 차단)',
    REGISTRY_UNAVAILABLE: '지도 등록 정보를 조회할 수 없음(이동 차단)',
    MAP_UNVERIFIED: '검증되지 않은 지도(이동 차단) · 등록·조회·표시만 가능',
    MAP_VERIFICATION_UNPROVEN: '승인 근거를 확인할 수 없는 지도(이동 차단)',
    MAP_VERIFICATION_NOT_REAL_SITE: '실차(또는 환경 미확인)용 검증을 확인할 수 없음 · 이동 차단',
    REGISTRY_MAP_CHANGED: '선택한 지도와 등록 파일 해시가 다름(이동 차단) · 다시 선택 필요',
    REGISTRY_MAP_REVOKED: '검증이 폐기·거부된 지도(이동 차단)',
  };
  /** 저장 지도 상태 문구. '적용됨'은 서버가 READY/LOCALIZATION_UNCONFIRMED로 확인한 경우에만 보인다. */
  function centralMapLabel(robot, connected) {
    const view = connected && robot && robot.online && robot.distributed && robot.distributed.central_map;
    if (!view || !CENTRAL_MAP_LABEL[view.state]) return '저장 지도 상태 미확인';
    const name = view.selected && view.selected.map_version_id ? ` · ${view.selected.map_version_id}` : '';
    const diff = view.differences && view.differences.length ? ` (${view.differences.join(', ')})` : '';
    const status = view.selected && view.selected.current_verification_status;
    return CENTRAL_MAP_LABEL[view.state] + diff + name + (status ? ` · 검증 상태 ${status}` : '');
  }

  /* 차단 코드 설명. 코드(원문)는 항상 함께 보여 준다: 설명은 이해를 돕는 것이고 판정 근거는 코드다.
     앞에서부터 처음 일치하는 접두어를 쓴다. 모르는 코드는 설명 없이 원문만 보인다(추측하지 않는다). */
  const REASON_HELP = [
    ['NEW_GOAL_PROFILE_NO_DRIVE', '현재 안전 프로파일은 주행을 승인하지 않습니다'],
    ['NEW_GOAL_EVIDENCE:safety:EDGE_SAFETY_BLOCKED:STALL_PENDING', '정체 판정 중 · 새 목표는 판정이 끝난 뒤에만 받습니다'],
    ['NEW_GOAL_EVIDENCE', '새 목표에 필요한 안전 증거가 아직 정상이 아닙니다'],
    ['PROFILE_NO_DRIVE', '현재 안전 프로파일은 주행을 승인하지 않습니다'],
    ['PROFILE_SIM_MISMATCH', '안전 프로파일과 시계 설정(시뮬레이션/실제)이 맞지 않습니다'],
    ['EDGE_PROFILE_MISMATCH', 'Central과 LIMO의 안전 프로파일이 서로 다릅니다'],
    ['EDGE_PROFILE_UNDECLARED', 'LIMO가 안전 프로파일을 알리지 않았습니다'],
    ['EDGE_CLOCK', '두 장치의 시계 확인이 실패했거나 낡았습니다'],
    ['EDGE_SAFETY_STATUS_STALE', 'LIMO Safety Gate 상태가 오지 않거나 낡았습니다'],
    ['EDGE_SAFETY_BLOCKED', 'LIMO Safety Gate가 이동을 막고 있습니다 · 원인 확인 뒤 LIMO 쪽 해제 절차가 필요합니다'],
    ['EDGE_SAFETY_NOT_READY', 'LIMO Safety Gate가 센서 준비가 끝나지 않았다고 알립니다'],
    ['EDGE_SAFETY', 'LIMO Safety Gate 증거가 요구 조건을 만족하지 않습니다'],
    ['EDGE_WATCHDOG', '모터 감시기(Watchdog) 증거가 없거나 주행을 허가하지 않는 상태입니다'],
    ['EDGE_GATE', 'LIMO 명령 게이트가 감시기를 감시하는지 확인되지 않습니다'],
    ['EDGE_LINK_LOST', 'LIMO와 통신이 끊겼습니다'],
    ['EDGE_BOOT_MISMATCH', '센서 데이터와 명령 경로의 LIMO 부팅이 다릅니다'],
    ['EDGE_NOT_READY', 'LIMO 명령 세션이 준비되지 않았습니다'],
    ['FOREIGN_WRITER', '허용되지 않은 명령 발행자가 있습니다'],
    ['SAFETY_GENERATION_CHANGED', '안전 계층이 다시 시작되었습니다 · 이전 승인은 무효이며 다시 Arm해야 합니다'],
    ['LOCALIZATION_INVALID', '위치추정이 확인되지 않았습니다'],
    ['MAP_UNAVAILABLE', 'Central 지도가 없습니다'],
    ['COSTMAP_UNAVAILABLE', 'costmap이 없습니다'],
    ['NOT_ARMED', 'Arm(이동 허용)되지 않았습니다'],
    ['CANCEL_UNCONFIRMED', '이전 목표의 종료가 확인되지 않았습니다'],
    ['DRIVE_AUTHORITY_REVOKE_PENDING', '운영 권한(제어권)을 잃어 서버가 승인 해제·맵핑 정지를 요청 중입니다 · 게이트 확인 뒤 제어권·Arm부터 다시 해야 합니다'],
    ['CENTRAL_STALE', 'Central 보고가 낡았습니다'], ['CENTRAL_OFFLINE', 'Central과 연결되지 않았습니다'],
    ['EDGE_STALE', 'LIMO 보고가 낡았습니다'], ['EDGE_OFFLINE', 'LIMO와 연결되지 않았습니다'],
    ['SAVED_MAP_MAP_VERIFICATION_UNPROVEN', 'VERIFIED 표시만으로는 주행하지 않습니다 · 서버 평가와 검토 승인 기록이 필요합니다'],
    ['SAVED_MAP_GATE_PERMIT_UNAVAILABLE', '게이트가 지도 승인을 확인하는 기능이 아직 없어 저장 지도의 Arm·주행은 열지 않습니다'],
    ['SAVED_MAP_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 등록·조회·표시만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],
    ['SAVED_MAP_MAP_VERIFICATION_NOT_REAL_SITE', '실차의 저장 지도 주행은 장소·로봇·지도까지 확인하는 검증이 아직 없어 열지 않습니다'],
    ['SAVED_MAP_REGISTRY_MAP_REVOKED', '검증이 폐기·거부된 지도입니다 · 다른 지도를 선택해야 합니다'],
    ['SAVED_MAP_SELECTION_REQUIRED', 'Central이 저장 지도 모드인데 등록 지도 선택 기록이 없습니다 · 지도를 선택하세요'],
    ['SAVED_MAP_LIVE_MAP_UNCONFIRMED', '실시간 지도라는 Central 보고가 확인되지 않았습니다'],
    ['SAVED_MAP_STOP_UNCONFIRMED', '지도 무효화 뒤 정지(승인 해제)가 확인되지 않았습니다 · 새 승인과 이동을 막습니다'],
    ['SAVED_MAP_', '선택한 저장 지도의 적용·위치 확인이 끝나지 않았습니다'],
    ['MAPPING_NOT_STOPPED', '맵핑 시작은 맵핑이 꺼진 상태에서만 가능합니다'],
    ['MAPPING_NOT_PAUSED', '재개는 정지가 확인된 일시 정지 상태에서만 가능합니다'],
    ['MAPPING_NOT_READY', '맵핑을 시작할 조건(실시간 지도·위치 TF)이 준비되지 않았습니다'],
    ['MAPPING_', '맵핑 중이거나 맵핑 세션이 열려 있어 이동 임무를 받지 않습니다'],
  ];
  function explainReason(code) {
    const text = String(code ?? '');
    const hit = REASON_HELP.find(([prefix]) => text.startsWith(prefix));
    return hit ? `${hit[1]} (${text})` : text;
  }

  const EVIDENCE_LABEL = { clock: '두 장치 시계', safety: 'Safety Gate', watchdog: '모터 감시기', edge_gate_watch: '명령 게이트의 감시 설정',
    declared: 'LIMO 프로파일 선언', sim_clock: '시뮬레이션 시계' };
  /** 안전 증거 표. 보고가 없으면 '정상'으로 채우지 않는다. */
  function safetyEvidence(robot, connected) {
    const sp = connected && robot && robot.online && robot.distributed && robot.distributed.safety_profile;
    if (!sp) return { profile: null, items: [], note: '안전 증거 미수신 · 상태를 확인할 수 없습니다' };
    const items = Object.keys(sp.evidence).filter((name) => sp.required.includes(name))
      .map((name) => ({ name, label: EVIDENCE_LABEL[name] || name, ok: sp.evidence[name] === 'OK', code: sp.evidence[name] }));
    for (const name of sp.required) if (!(name in sp.evidence)) items.push({ name, label: EVIDENCE_LABEL[name] || name, ok: false, code: 'EVIDENCE_MISSING' });
    const note = sp.drive_allowed_by_profile ? `프로파일 ${sp.profile} · 필수 증거 ${items.filter((i) => i.ok).length}/${items.length} 정상`
      : `프로파일 ${sp.profile} · 이 프로파일은 주행을 승인하지 않습니다`;
    return { profile: sp.profile, items, note };
  }

  /** 지도 위치 문구. '선택한 지도의 위치'와 '적용이 확인된 위치'를 구분한다. 로봇의 층을 자동으로 알아내는 기능은 없다. */
  function locationLabel(robot, connected) {
    const d = connected && robot && robot.online && robot.distributed;
    if (!d) return '건물·층 미확인';
    const view = d.central_map, loc = view && view.location;
    if (!view || view.state === 'NONE') return '건물·층 미지정 · 등록된 저장 지도를 선택하지 않았습니다(실시간 지도의 위치는 알 수 없음)';
    if (!loc) return '건물·층 미확인 · 선택한 지도의 등록 정보를 읽지 못했습니다';
    const place = [loc.facility, loc.building, loc.level_name, loc.area].filter(Boolean).join(' · ');
    if (view.state === 'READY') return `현재 지도: ${place} (적용·위치추정 확인됨)`;
    if (view.state === 'LOCALIZATION_UNCONFIRMED') return `적용된 지도: ${place} (로봇 위치 미확정)`;
    return `선택한 지도: ${place} (Central 적용 확인 전 · 로봇 위치로 보지 마세요)`;
  }

  /** 시계 게이트 문장. 보고가 없으면 null(열림이라고 쓰지 않는다). 연결 ONLINE은 센서가 Central에 전달된다는 뜻이 아니다. */
  function clockGateText(d) {
    const g = d && d.clock_gate;
    if (!g || typeof g.ok !== 'boolean') return null;
    if (g.ok) return '열림 · 센서 전달 가능(주행 허가 아님)';
    const wait = String(g.reason || '').startsWith('CLOCK_REPROVING') ? '복구 대기(연속 정상 확인 중, 다시 열려도 자동 재개 없음) · ' : '';
    return `닫힘 · ${wait}${g.reason || '사유 미수신'}${g.latched ? ' · 다시 시작할 때까지 유지' : ''} · 닫힌 동안 LIMO 센서·TF가 Central로 넘어가지 않아 지도가 갱신되지 않습니다`;
  }

  /** 통신 상태: 정상·지연·끊김을 나눠 적는다. 보고가 없으면 null. */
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

  /** 연결·센서·안전 증거·구동 가능 상태를 따로 보여 준다. 하나가 정상이어도 다른 줄을 정상으로 만들지 않는다. */
  function statusRows(robot, connected) {
    const d = connected && robot && robot.online ? robot.distributed : null;
    if (!d) {
      const why = !connected ? '서버 연결 없음' : robot && !robot.online ? 'Agent OFFLINE' : '분산 상태 미수신';
      return ['연결', '센서', '안전 증거', '구동 가능'].map((label) => ({ label, text: `UNKNOWN · ${why}`, ok: false }));
    }
    const link = d.central === 'ONLINE' && d.edge === 'ONLINE';
    const sensors = Object.entries(d.sensors || {});
    const sensorText = sensors.length ? sensors.map(([n, v]) => `${n.toUpperCase()} ${v.status}${v.data_age_s == null ? '' : ' ' + v.data_age_s.toFixed(1) + 's'}`).join(' · ') : '센서 상태 미수신';
    const required = d.safety_profile ? safetyEvidence(robot, connected) : null;
    const good = required ? required.items.filter((i) => i.ok).length : 0;
    const summary = motionSummary(robot, connected);
    const authority = d.drive_authority === true ? '게이트가 현재 목표의 구동을 허가 중' : '지금 구동 허가 없음';
    const clock = clockGateText(d), closed = Boolean(clock) && d.clock_gate.ok === false;
    const comm = linkText(d), voided = invalidationText(d);
    return [
      { label: '연결', text: `Edge ${d.edge || 'UNKNOWN'} · Central ${d.central || 'UNKNOWN'}${closed ? ' · 센서 전달 차단(시계 게이트)' : ''}`, ok: link && !closed },
      { label: '센서', text: sensorText, ok: sensors.length > 0 && sensors.every(([, v]) => v.status === 'FRESH') },
      { label: '안전 증거', text: required ? required.note : '안전 증거 미수신', ok: Boolean(required && d.safety_profile.drive_allowed_by_profile && required.items.length && good === required.items.length) },
      { label: '구동 가능', text: `${summary.state === 'ADMISSIBLE' ? '새 임무 접수 가능' : summary.state === 'BLOCKED' ? '새 임무 차단' : 'UNKNOWN'} · ${authority}`, ok: summary.state === 'ADMISSIBLE' },
      ...(clock ? [{ label: '시계 게이트', text: clock, ok: !closed }] : []),
      ...(comm ? [{ label: '통신', text: comm, ok: d.edge_link.state === 'NORMAL' }] : []),
      ...(voided ? [{ label: '승인', text: voided, ok: false }] : []),
    ];
  }

  /** 지도의 네 상태(등록·선택·적용·위치추정). 선택은 적용이 아니고, 적용은 위치 확정이 아니다. */
  function mapStages(robot, connected) {
    const d = connected && robot && robot.online ? robot.distributed : null;
    const view = d && d.central_map;
    if (!view || !CENTRAL_MAP_LABEL[view.state]) return ['등록', '선택', '적용', '위치추정'].map((label) => ({ label, text: 'UNKNOWN', ok: false }));
    const sel = view.selected, state = view.state;
    const registry = !sel ? '선택한 등록 지도 없음' : state === 'SELECTION_RECORD_INVALID' ? '선택 기록 손상'
      : state === 'REGISTRY_MAP_INTEGRITY_FAILED' ? '등록 파일 확인 실패' : state === 'REGISTRY_MAP_QUARANTINED' ? '격리됨'
      : `Registry ${sel.current_verification_status || sel.verification_status || 'UNKNOWN'}`;      // 지금의 Registry 값 우선
    const matched = ['READY', 'LOCALIZATION_UNCONFIRMED'];                                       // 적용(이름·버전·격자)이 확인된 상태
    const applied = { READY: '확인됨(이름·버전·격자 일치)', LOCALIZATION_UNCONFIRMED: '확인됨(이름·버전·격자 일치)',
      SELECTION_REQUIRED: '선택 없음 · Central은 저장 지도 모드', CONTENT_MISMATCH: '이름만 일치 · 격자가 다름',
      APPLIED_GRID_NOT_RECEIVED: '이름만 일치 · 격자 미수신', SELECTED_NOT_APPLIED: '적용되지 않음', NONE: '선택 없음 · 실시간 지도 여부는 아래 값' }[state] || '확인 불가';
    const live = d.map_id ? `Central 보고 지도 ${d.map_id}` : 'Central 지도 미보고';
    const loc = d.localization === 'CONFIRMED' ? 'CONFIRMED (Central 보고)' : d.localization || 'UNKNOWN';
    return [
      { label: '등록', text: registry, ok: Boolean(sel) && registry === 'Registry VERIFIED' },
      { label: '선택', text: sel ? sel.map_version_id : '없음', ok: Boolean(sel) },
      { label: '적용', text: `${applied} · ${live}`, ok: matched.includes(state) },
      // 위치추정 CONFIRMED는 '보고된 지도'에 대한 값이다. 선택한 지도의 적용이 확인되지 않았으면 그 지도의 위치 확정이 아니다.
      { label: '위치추정', text: sel && !matched.includes(state) ? `${loc} · 선택한 지도에 대한 값 아님` : loc,
        ok: d.localization === 'CONFIRMED' && (state === 'READY' || state === 'NONE') },
    ];
  }

  const TERMINAL_MISSION = ['SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED'];
  /** 임무의 취소 버튼 상태. 취소 접수는 정지 완료가 아니며, 결과를 모르는 임무는 그대로 '결과 불명'으로 보인다. */
  function cancelState(m) {
    if (!m || m.terminal || TERMINAL_MISSION.includes(m.status)) return { show: false, enabled: false, note: '' };
    const c = m.cancel;
    if (!c) return { show: m.status !== 'CANCELING', enabled: m.status !== 'CANCELING', note: m.status === 'CANCELING' ? '취소 요청 중 · 정지 완료가 아닙니다' : '' };
    const notes = [];
    if (c.state === 'PENDING') notes.push('취소 결과 대기 · 정지 완료가 아닙니다');
    if (c.state === 'PENDING' && c.manual_retry_allowed) notes.push('로봇이 목표를 아직 추적 중 · 관리자가 다시 요청할 수 있습니다');
    if (c.state === 'NOTHING_TO_CANCEL') notes.push('Agent가 추적 중인 목표 없음 · 종료 증거 아님');
    if (c.state === 'UNCONFIRMED') notes.push('취소 확인 안 됨');
    if (c.goal_tracked && c.state !== 'PENDING') notes.push('로봇이 목표를 아직 추적 중');
    if (m.central_session_changed) notes.push('게이트 재시작 · 종료 증거가 없을 수 있음');
    return { show: true, enabled: c.state !== 'PENDING' || c.manual_retry_allowed === true, note: notes.join(' · ') };
  }

  const SOFTWARE_STOP_NOTICE = '취소·Disarm은 소프트웨어 요청입니다. 물리 비상정지(E-Stop)를 대신하지 않으며 접수는 정지 완료가 아닙니다.';

  /** 임무 취소의 논리적 요청 ID. 서버 응답을 받지 못한 요청은 같은 ID로 다시 보내고(명령이 늘지 않는다), 서버가 답한 뒤의 누름은 새 요청이다.
      자동 재전송은 하지 않는다. */
  function createCancelRequester({ request, newId }) {
    const unanswered = new Map();        // mission_id → request_id
    const inflight = new Set();
    return {
      unanswered,
      async send(missionId) {
        if (inflight.has(missionId)) return null;                // 응답을 기다리는 동안의 연타는 보내지 않는다
        const id = unanswered.get(missionId) || newId();
        unanswered.set(missionId, id);
        inflight.add(missionId);
        try {
          const r = await request(`/missions/${encodeURIComponent(missionId)}/cancel`, { method: 'POST', body: JSON.stringify({ request_id: id }), timeoutMs: 4000 });
          if (r.status < 500) unanswered.delete(missionId);      // 5xx는 처리 여부를 모르므로 같은 ID를 유지한다
          return r;
        } finally { inflight.delete(missionId); }
      },
    };
  }

  /** 브라우저의 난수로 요청 ID를 만든다(randomUUID는 보안 연결에서만 있어 getRandomValues를 쓴다). */
  function newCancelId() {
    const bytes = new Uint8Array(12);
    globalThis.crypto.getRandomValues(bytes);
    return 'web-cancel:' + Array.from(bytes, (b) => b.toString(16).padStart(2, '0')).join('');
  }

  /** 상단 차단 표시. 서버와 끊겼으면 마지막 값을 보여 주지 않고 UNKNOWN으로 둔다. */
  function motionSummary(robot, connected) {
    if (!connected) return { state: 'UNKNOWN', reasons: ['서버 연결 없음 · 현재 로봇 상태를 확인할 수 없습니다'] };
    const d = robot && robot.distributed;
    if (!d) return { state: 'UNKNOWN', reasons: ['분산 상태 미수신'] };
    if (!robot.online) return { state: 'BLOCKED', reasons: ['Agent OFFLINE'] };
    if (!d.goal_gate_connected) return { state: 'BLOCKED', reasons: ['CENTRAL_GOAL_GATE_UNAVAILABLE'] };
    if (d.motion_allowed !== true) return { state: 'BLOCKED', reasons: (d.block_reasons && d.block_reasons.length) ? d.block_reasons : ['차단 사유 미수신'] };
    if (d.map_view && d.map_view.ok !== true) return { state: 'BLOCKED', reasons: [d.map_view.reason || 'MAP_VIEW_UNKNOWN'] };
    if (d.new_goal_block) return { state: 'BLOCKED', reasons: [d.new_goal_block] };
    return { state: 'ADMISSIBLE', reasons: ['임무 접수 조건 충족 · 실제 구동 허가는 Central 게이트와 Edge가 판정'] };
  }

  /** 목표 창·점검 목록용 항목. app.js의 evaluateSafetyReadiness와 같은 모양을 돌려준다. */
  function readiness(robot, me, connected) {
    const d = (robot && robot.distributed) || {}, gate = d.goal_gate || {}, lease = robot && robot.lease;
    const up = Boolean(connected && robot && robot.online);
    const check = (label, ok, detail) => ({ label, ok: Boolean(up && ok), detail: up ? detail : 'UNKNOWN' });
    const checks = [
      check('Central 게이트 보고', d.goal_gate_connected && d.central === 'ONLINE', d.central || 'UNKNOWN'),
      check('Edge 보고', d.edge === 'ONLINE', d.edge || 'UNKNOWN'),
      check('이동 접수 조건', d.motion_allowed === true, d.motion_allowed === true ? '충족' : (d.block_reasons || []).join(', ') || '차단'),
      check('새 목표 안전 증거', !d.new_goal_block, d.new_goal_block ? explainReason(d.new_goal_block) : (d.safety_profile ? '충족' : '미수신(게이트가 접수 때 판정)')),
      check('맵핑 정지', ['IDLE', 'STOPPED'].includes(gate.mapping), gate.mapping || 'UNKNOWN'),
      check('화면 지도 일치', d.map_view && d.map_view.ok === true, d.map_view ? (d.map_view.ok ? '일치' : d.map_view.reason) : 'UNKNOWN'),
      check('본인 Lease', Boolean(lease && me && lease.owner === me.name), lease ? lease.owner : '없음'),
    ];
    const blockers = checks.filter((c) => !c.ok);
    return { checks, blockers, readyForMission: blockers.length === 0 };
  }

  /** 버튼별 사용 가능 여부와 이유. 서버가 같은 조건을 다시 검사하며, 화면 판정은 권한이 아니다. */
  function evaluate({ robot, me, connected, missions, pending }) {
    const d = (robot && robot.distributed) || {};
    const gate = d.goal_gate || {};
    const common = [];
    if (!connected) common.push('서버 연결 없음');
    if (!me || me.role !== 'admin') common.push('관리자 권한 필요');
    if (!robot || !d.goal_gate_connected) common.push('Central 게이트 연결 없음');
    else if (!robot.online) common.push('Agent OFFLINE');
    else if (d.central !== 'ONLINE') common.push('Central ' + (d.central || 'UNKNOWN'));
    const lease = robot && robot.lease;
    const leaseMine = Boolean(lease && me && lease.owner === me.name);
    // 내가 RMF에 지정한 제어권: Arm만 허용한다(서버가 다시 검사).
    const delegated = d.operating_authority && d.operating_authority.delegated;
    const armDelegated = Boolean(lease && me && delegated && delegated.assigned_by === me.name && delegated.owner === lease.owner);
    const unfinished = (missions || []).some((m) => robot && m.robot_id === robot.robot_id && !m.terminal);
    const out = {};
    for (const [op] of OPS) {
      const reasons = common.slice();
      if (!STOP_OPS.includes(op)) {
        if (!leaseMine && !(op === 'arm' && armDelegated)) reasons.push('본인 Lease 필요');
        if (pending && pending.has(op)) reasons.push('앞 요청 결과 대기');
      }
      if (MOVING.includes(op)) {
        if (d.unresolved) reasons.push('이전 이동 결과 불명: ' + d.unresolved);
        const saved = d.central_map && d.central_map.state;
        if (op === 'arm' && saved && !['NONE', 'READY'].includes(saved)) reasons.push('저장 지도 미확인: ' + saved);
        if (op !== 'arm' && saved && saved !== 'NONE') reasons.push(d.central_map.selected ? '저장 지도 선택 해제 필요' : '지도 상태 미확인: ' + saved);
      }
      if (op === 'arm' && gate.armed === true) reasons.push('이미 arm 상태');
      if (op === 'mapping_start' || op === 'mapping_resume') {
        if (gate.armed !== true) reasons.push('arm 필요');
        if (d.new_goal_block) reasons.push('안전 증거 미충족: ' + d.new_goal_block);
        if (unfinished) reasons.push('끝나지 않은 이동 임무 있음');
      }
      if (op === 'mapping_start' && !['IDLE', 'STOPPED'].includes(gate.mapping)) reasons.push('맵핑 상태 ' + (gate.mapping || 'UNKNOWN'));
      if (op === 'mapping_resume' && gate.mapping !== 'PAUSED') reasons.push('정지가 확인된 일시 정지 상태 아님');
      if (op === 'save') {
        if (!['IDLE', 'STOPPED', 'PAUSED'].includes(gate.mapping)) reasons.push('저장 전 PAUSE 또는 STOP 필요');
        if (gate.state !== 'IDLE') reasons.push('목표 상태 ' + (gate.state || 'UNKNOWN'));
      }
      out[op] = { enabled: reasons.length === 0, reasons };
    }
    return out;
  }

  /** 서버가 알려 준 명령 상태를 화면 문구로 바꾼다. SUCCEEDED만 성공이다. */
  function describe(status, detail) {
    const tail = detail ? ` · ${detail}` : '';
    if (status === 'SUCCEEDED') return { done: true, ok: true, text: '성공(게이트 상태 확인)' + tail };
    if (status === 'RECONCILIATION_REQUIRED') return { done: true, ok: false, text: '결과 불명 · 운영자 확인 필요' + tail };
    if (FINAL.includes(status) && String(detail || '').startsWith('SAVED_NOT_REGISTERED')) return { done: true, ok: false, text: '지도 파일은 저장됨 · Registry 등록 실패' + tail };
    if (FINAL.includes(status) && String(detail || '').startsWith('SAVED_REGISTRATION_UNCONFIRMED')) return { done: true, ok: false, text: '지도 파일은 저장됨 · 등록 결과 미확인(지도 목록 확인)' + tail };
    if (FINAL.includes(status)) return { done: true, ok: false, text: `실패/거부: ${status}` + tail };
    return { done: false, ok: false, text: `접수됨 · 결과 대기 (${status || 'UNKNOWN'})` + tail };
  }

  /** 한 번 보내고 결과만 조회한다. request는 app.js의 api()와 같은 fetch 래퍼. 재전송 경로는 없다. */
  function createTracker({ request, now = () => Date.now(), onChange = () => {}, onDone = () => {} }) {
    const entries = new Map();          // op → {text, ok, done, commandId, robotId, since, bootId}
    // onDone은 한 요청의 결과가 정해지는 순간(대기 → 끝) 한 번만 부른다. 성공·실패·미확인 모두 '끝'이다.
    const set = (op, patch) => {
      const waiting = entries.get(op) && !entries.get(op).done;
      entries.set(op, Object.assign({}, entries.get(op), patch));
      if (waiting && patch.done) onDone(op);
      onChange();
    };
    return {
      entries,
      pending() { return new Set([...entries].filter(([, e]) => !e.done).map(([op]) => op)); },
      async send(robotId, op, body, bootId) {
        set(op, { done: false, ok: false, text: '전송 중', commandId: null, robotId, since: now(), bootId });
        let r, j;
        try {
          r = await request(`/robots/${encodeURIComponent(robotId)}/distributed-op`, { method: 'POST', body: JSON.stringify(body), timeoutMs: 4000 });
          j = await r.json();
        } catch (_) {
          set(op, { done: true, text: '전송 결과 불명 · 다시 보내지 않았습니다. 게이트 상태를 확인하세요' });
          return;
        }
        if (!r.ok) { set(op, { done: true, text: `거부: ${(j.error && (j.error.code + ' · ' + j.error.message)) || r.status}` }); return; }
        set(op, { commandId: j.command_id, text: '접수됨 · 결과 대기' });
      },
      async poll(connected, bootId) {
        for (const [op, e] of entries) {
          if (e.done || !e.commandId) continue;
          if (bootId && e.bootId && bootId !== e.bootId) { set(op, { done: true, text: '서버 재시작 · 이 요청의 결과는 미확인' }); continue; }
          if (now() - e.since > DEADLINE_MS) { set(op, { done: true, text: '결과 미확인(시간 초과) · 다시 보내지 않았습니다' }); continue; }
          if (!connected) { set(op, { text: '서버 연결 없음 · 결과 미확인' }); continue; }
          try {
            const r = await request(`/robots/${encodeURIComponent(e.robotId)}/distributed-op/${e.commandId}`, { timeoutMs: 2500 });
            if (!r.ok) continue;
            const j = await r.json();
            set(op, describe(j.status, j.detail));
          } catch (_) { set(op, { text: '결과 조회 실패 · 미확인' }); }
        }
      },
    };
  }

  /** SAVE를 어디에 남길지. 선택한 층이 없으면 Central 파일 저장만 한다(등록하지 않음). */
  function saveTarget(selection) {
    const floor = selection && selection.floorId;
    if (!floor) return { body: {}, note: '층 미선택 · SAVE는 Central에 PGM·YAML만 저장하고 Registry에 등록하지 않습니다' };
    const body = selection.areaId ? { floor_id: floor, area_id: selection.areaId } : { floor_id: floor };
    return { body, note: `SAVE 뒤 층 ${floor}${selection.areaId ? ' · 구역 ' + selection.areaId : ''}에 UNVERIFIED로 등록(지도 이미지만 · pose graph·복구 자료 없음 · 주행에는 검증 필요)` };
  }

  function mount(host, { request, getMe, getRobot, getMissions, isConnected, getServerBoot, confirmFn, getSelection, onSaveSettled }) {
    const doc = host.ownerDocument;
    const el = (tag, text, cls) => { const n = doc.createElement(tag); if (text != null) n.textContent = text; if (cls) n.className = cls; return n; };
    const title = el('h2', '분산 운영 (Central 게이트)');
    const motion = el('p', 'UNKNOWN'); motion.id = 'distMotionState'; motion.setAttribute('role', 'status');
    const why = el('ul', null, 'small'); why.id = 'distMotionReasons';
    const row = el('div'); const name = el('input'); name.id = 'distSaveName'; name.placeholder = '저장 지도 이름(영문·숫자·-_)'; name.maxLength = 64;
    const buttons = {};
    for (const [op, label] of OPS) {
      const b = el('button', label, 'small'); b.type = 'button'; b.dataset.distOp = op; b.disabled = true; buttons[op] = b; row.append(b, ' ');
    }
    const log = el('ul', null, 'small'); log.id = 'distOpResults'; log.setAttribute('aria-live', 'polite');
    const mapping = el('p', '맵핑 상태 미확인', 'small'); mapping.id = 'distMappingState';
    const savedState = el('p', '저장 지도 상태 미확인', 'small'); savedState.id = 'distCentralMapState';
    const savedRow = el('div'); const mapInput = el('input'); mapInput.id = 'distMapVersion'; mapInput.placeholder = '등록 지도 버전 ID'; mapInput.maxLength = 80;
    const selectButton = el('button', '저장 지도 선택', 'small'); selectButton.type = 'button'; selectButton.id = 'distMapSelect';
    const clearButton = el('button', '선택 해제', 'small'); clearButton.type = 'button'; clearButton.id = 'distMapClear';
    savedRow.append(mapInput, ' ', selectButton, ' ', clearButton);
    const savedHelp = el('pre', '', 'small'); savedHelp.id = 'distMapInstructions';
    let savedBusy = false;
    const stopNotice = el('p', SOFTWARE_STOP_NOTICE, 'small warn'); stopNotice.id = 'distStopNotice';
    const place = el('p', '건물·층 미확인', 'small'); place.id = 'distLocation';
    const evidenceNote = el('p', '안전 증거 미수신', 'small'); evidenceNote.id = 'distEvidenceNote';
    const evidenceList = el('ul', null, 'small'); evidenceList.id = 'distEvidence';
    const saveNote = el('p', '', 'small'); saveNote.id = 'distSaveTarget';
    const rows = el('ul', null, 'small'); rows.id = 'distStatusRows';
    const stages = el('ul', null, 'small'); stages.id = 'distMapStages';
    host.append(title, motion, rows, why, stopNotice, evidenceNote, evidenceList, mapping, row, name, saveNote, place, savedState, stages, savedRow, savedHelp, log);
    let shownRobot = null;
    // SAVE 결과가 정해지면(등록 실패·미확인 포함) 지도 목록을 다시 읽는다. 읽기만 하며 명령을 다시 보내지 않는다.
    const tracker = createTracker({ request, onChange: () => render(), onDone: (op) => { if (op === 'save' && onSaveSettled) onSaveSettled(); } });

    function render() {
      const robot = getRobot(), connected = isConnected(), me = getMe();
      host.hidden = Boolean(robot) && !robot.distributed;      // 분산 구성이 아닌 로봇에는 보이지 않는다.
      if (robot && robot.robot_id !== shownRobot) { shownRobot = robot.robot_id; tracker.entries.clear(); savedHelp.textContent = ''; }
      const s = motionSummary(robot, connected);
      motion.textContent = s.state === 'ADMISSIBLE' ? '임무 접수 가능' : s.state;
      motion.className = s.state === 'ADMISSIBLE' ? 'muted' : 'warn';
      why.replaceChildren(...s.reasons.map((t) => el('li', explainReason(t))));
      rows.replaceChildren(...statusRows(robot, connected).map((r) => el('li', `${r.label}: ${r.text}`, r.ok ? 'muted' : 'warn')));
      stages.replaceChildren(...mapStages(robot, connected).map((r) => el('li', `${r.label}: ${r.text}`, r.ok ? 'muted' : 'warn')));
      const safety = safetyEvidence(robot, connected);
      evidenceNote.textContent = safety.note;
      evidenceList.replaceChildren(...safety.items.map((i) => el('li', `${i.label}: ${i.ok ? '정상' : '차단 · ' + explainReason(i.code)}`, i.ok ? 'muted' : 'warn')));
      place.textContent = locationLabel(robot, connected);
      const start = mappingStartText(robot, connected);
      mapping.textContent = mappingLabel(robot, connected) + (start.note ? ' · ' + start.note : '');
      buttons.mapping_start.textContent = start.label;
      saveNote.textContent = saveTarget(getSelection ? getSelection() : null).note;
      savedState.textContent = centralMapLabel(robot, connected);
      const mayChange = Boolean(connected && !savedBusy && me && me.role === 'admin' && robot && robot.online && robot.lease && robot.lease.owner === me.name
        && robot.distributed && robot.distributed.goal_gate_connected);
      selectButton.disabled = !mayChange; clearButton.disabled = !mayChange;
      const ev = evaluate({ robot, me, connected, missions: getMissions(), pending: tracker.pending() });
      for (const [op] of OPS) { buttons[op].disabled = !ev[op].enabled; buttons[op].title = ev[op].reasons.join(' · '); }
      log.replaceChildren(...[...tracker.entries].map(([op, e]) => el('li', `${op}: ${e.text}`, e.ok ? 'muted' : 'warn')));
    }

    row.addEventListener('click', async (event) => {
      const b = event.target.closest('[data-dist-op]');
      if (!b || b.disabled) return;
      const op = b.dataset.distOp, robot = getRobot();
      if (!robot) return;
      if (MOVING.includes(op) && !(confirmFn || ((t) => root().confirm(t)))(`${robot.robot_id}: '${op}' 요청은 로봇 이동을 허용할 수 있습니다. 보낼까요?`)) return;
      const body = { op, lease_epoch: robot.lease ? robot.lease.epoch : null };
      if (op === 'save') Object.assign(body, { name: name.value.trim() }, saveTarget(getSelection ? getSelection() : null).body);
      await tracker.send(robot.robot_id, op, body, getServerBoot());
    });
    async function changeMap(action) {
      const robot = getRobot();
      if (!robot || savedBusy) return;
      const body = { action, lease_epoch: robot.lease ? robot.lease.epoch : null };
      if (action === 'select') body.map_version_id = mapInput.value.trim();
      savedBusy = true; savedHelp.textContent = '전송 중'; render();
      try {
        const r = await request(`/robots/${encodeURIComponent(robot.robot_id)}/central-map`, { method: 'POST', body: JSON.stringify(body), timeoutMs: 6000 });
        const j = await r.json();
        if (!r.ok) savedHelp.textContent = `거부: ${(j.error && (j.error.code + ' · ' + j.error.message)) || r.status}`;
        else if (j.apply_instructions) {
          const i = j.apply_instructions;
          savedHelp.textContent = '선택만 기록됐습니다. Central 운영자가 저장 지도 모드로 다시 시작해야 적용됩니다.\n'
            + `mode:=${i.mode} map_yaml:=${i.map_yaml} map_id:=${i.map_id} map_version:=${i.map_version}`;
        } else savedHelp.textContent = '선택 해제됨';
      } catch (_) { savedHelp.textContent = '전송 결과 불명 · 다시 보내지 않았습니다. 저장 지도 상태를 확인하세요'; }
      savedBusy = false; render();
    }
    selectButton.addEventListener('click', () => { if (!selectButton.disabled) changeMap('select'); });
    clearButton.addEventListener('click', () => { if (!clearButton.disabled) changeMap('clear'); });
    function root() { return doc.defaultView; }
    render();
    const timer = setInterval(async () => { await tracker.poll(isConnected(), getServerBoot()); render(); }, POLL_MS);
    return { render, tracker, stop: () => clearInterval(timer) };
  }

  return { saveTarget, statusRows, mapStages, explainReason, safetyEvidence, clockGateText, linkText, invalidationText, locationLabel, OPS, STOP_OPS, SOFTWARE_STOP_NOTICE, createCancelRequester, newCancelId, centralMapLabel, cancelState, mappingLabel, mappingStartText, motionSummary, readiness, evaluate, describe, createTracker, mount };
});
