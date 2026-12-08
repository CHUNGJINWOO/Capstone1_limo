'use strict';
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.FleetHelpers = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const GATE_FAULT_STATES = new Set([
    'STALL_LATCHED',
    'FAILSAFE_SENSOR_TIMEOUT',
    'FAILSAFE_ICP_DEGRADED',
    'FAULT',
    'ERROR',
  ]);

  function esc(s) {
    return String(s ?? '').replace(/[&<>"']/g, function (c) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c];
    });
  }

  function fmt(v, d) {
    if (d === undefined) d = 2;
    if (v === null || v === undefined || v === '' || Number.isNaN(Number(v))) return '-';
    return Number(v).toFixed(d);
  }

  function fmtAge(sec) {
    if (sec === null || sec === undefined || Number.isNaN(Number(sec))) return 'UNKNOWN';
    return Number(sec).toFixed(1) + ' s 전';
  }

  /** The server keeps the LAST reported state with the age_s it had at report time. When the robot is offline (or the state is old)
      those values are history: show them as such and add the time since the report to every displayed sensor age. */
  const STALE_AFTER_S = 3;
  function staleInfo(r) {
    const age = r && typeof r.state_age_s === 'number' && Number.isFinite(r.state_age_s) ? r.state_age_s : null;
    const stale = !r || !r.online || age === null || age > STALE_AFTER_S;
    let label = '';
    if (stale) {
      if (age === null) label = '과거 표본';
      else if (age >= 120) label = `과거 표본 · ${Math.round(age / 60)}분 전`;
      else label = `과거 표본 · ${Math.round(age)}초 전`;
    }
    return { stale, ageS: age, label };
  }
  function shownAge(reportedAge, r) {
    if (reportedAge === null || reportedAge === undefined || Number.isNaN(Number(reportedAge))) return reportedAge;
    const info = staleInfo(r);
    return info.stale && info.ageS !== null ? Number(reportedAge) + info.ageS : Number(reportedAge);
  }

  function toneForStatus(s) {
    if (!s) return 'muted';
    if (['OK', 'NORMAL', 'READY', 'ONLINE', 'LOCKED', 'CONFIRMED', 'UPDATING', 'STATIC', 'SUCCEEDED', 'ACTIVE_GOAL'].includes(s)) return 'ok';
    if (['STALE', 'VOLTAGE_ONLY', 'SIM_GATED', 'CANCELED', 'CANCELING', 'EXECUTING', 'ACCEPTED', 'DISPATCHED', 'QUEUED'].includes(s)) return 'warn';
    if (['NO_DATA', 'UNKNOWN', 'UNAVAILABLE', 'NO_MAP'].includes(s)) return 'muted';
    return 'bad';
  }

  /* 분산 구성의 Safety Gate 표시. 출처가 둘이다: Edge가 보고한 Gate 상태(distributed.safety_gate)와 Central 게이트가 승인 기준으로 낸
     판정(distributed.safety_profile.evidence.safety). '정상'은 두 값이 모두 정상일 때만이며, 한쪽이 없거나 다르면 그렇다고 적는다.
     단일 구성의 state.safety_gate는 분산 Agent가 보내지 않으므로 읽지 않는다. */
  function classifyDistributedGate(robot) {
    const d = robot.distributed;
    const raw = typeof d.safety_gate === 'string' && d.safety_gate ? d.safety_gate : null;
    const out = (category, label, tone, stale) => ({ category, rawStatus: raw || 'UNKNOWN', label, tone, staleOrOffline: stale });
    if (!robot.online) return out('UNKNOWN', 'OFFLINE · Gate 상태 미확인', 'bad', true);
    if (d.central !== 'ONLINE' || d.edge !== 'ONLINE') {
      return out('STALE', `UNKNOWN · 보고 지연 (Edge ${d.edge || 'UNKNOWN'} · Central ${d.central || 'UNKNOWN'})`, 'warn', true);
    }
    const sp = d.safety_profile;
    const judged = sp && sp.evidence ? sp.evidence.safety : null;
    if (/LATCHED|FAILSAFE/.test(raw || '') || /LATCHED|FAILSAFE/.test(judged || '')) {
      return out('FAULT', `고장 · Edge ${raw || '미보고'} / Central ${judged || '미보고'}`, 'bad', false);
    }
    if (!sp) return out('UNKNOWN', `UNKNOWN · Central 안전 증거 미수신 (Edge ${raw || '미보고'})`, 'warn', true);
    if (!sp.required.includes('safety')) return out('UNKNOWN', `이 프로파일은 Gate 증거를 요구하지 않음 (Edge ${raw || '미보고'})`, 'warn', false);
    if (judged !== 'OK') return out('UNKNOWN', `차단 · Central ${judged || 'EVIDENCE_MISSING'} (Edge ${raw || '미보고'})`, 'warn', false);
    if (raw === 'NORMAL') return out('NORMAL', '정상 · Edge NORMAL / Central 판정 OK', 'ok', false);
    return out('UNKNOWN', `Central 판정 OK · Edge ${raw || '상태 미보고'}${raw && raw !== 'NOT_CONNECTED' ? ' (불일치 · 확인 필요)' : ''}`, 'warn', false);
  }

  function classifySafetyGate(robot) {
    if (!robot) {
      return { category: 'UNKNOWN', rawStatus: 'UNKNOWN', label: 'UNKNOWN', tone: 'muted', staleOrOffline: true };
    }
    if (robot.distributed) return classifyDistributedGate(robot);
    const state = robot.state || {};
    const sg = (state && typeof state.safety_gate === 'object' && state.safety_gate) || {};
    const raw = sg.status || 'UNKNOWN';
    const offline = !robot.online;
    if (raw === 'NO_DATA' || raw === 'UNKNOWN') {
      return {
        category: 'UNKNOWN',
        rawStatus: raw,
        label: offline ? 'OFFLINE (마지막: ' + raw + ')' : raw,
        tone: offline ? 'bad' : 'muted',
        staleOrOffline: true,
      };
    }
    if (GATE_FAULT_STATES.has(raw) || sg.fault_latched === true || sg.cmd_blocked === true) {
      return {
        category: 'FAULT',
        rawStatus: raw,
        label: offline ? 'OFFLINE (마지막 고장: ' + raw + ')' : '고장 · ' + raw,
        tone: 'bad',
        staleOrOffline: offline,
      };
    }
    if (raw === 'STALE' || sg.rx_fresh === false || sg.source_fresh === false) {
      return {
        category: 'STALE',
        rawStatus: raw,
        label: offline ? 'OFFLINE (마지막: ' + raw + ')' : '지연/만료 · ' + raw,
        tone: offline ? 'bad' : 'warn',
        staleOrOffline: true,
      };
    }
    if (raw === 'NORMAL') {
      return {
        category: 'NORMAL',
        rawStatus: raw,
        label: offline ? 'OFFLINE (마지막: NORMAL)' : '정상 · NORMAL',
        tone: offline ? 'bad' : 'ok',
        staleOrOffline: offline,
      };
    }
    return {
      category: 'UNKNOWN',
      rawStatus: raw,
      label: offline ? 'OFFLINE (' + raw + ')' : String(raw),
      tone: offline ? 'bad' : 'warn',
      staleOrOffline: offline,
    };
  }

  function classifyMotorPath(robot) {
    const mp = ((robot && robot.state && robot.state.safety_gate) || {}).motor_path || {};
    const status = mp.status || 'UNKNOWN';
    if (status === 'LOCKED') return { status: 'LOCKED', label: 'LOCKED (모터 잠금)', tone: 'ok', publishers: mp.cmd_vel_publishers || [] };
    if (status === 'SIM_GATED') return { status: 'SIM_GATED', label: 'SIM_GATED (시뮬 안전 게이트)', tone: 'warn', publishers: mp.cmd_vel_publishers || [] };
    if (status === 'ARMED') return { status: 'ARMED', label: 'ARMED (/cmd_vel 발행 감지)', tone: 'bad', publishers: mp.cmd_vel_publishers || [] };
    return { status: 'UNKNOWN', label: 'UNKNOWN', tone: 'muted', publishers: mp.cmd_vel_publishers || [] };
  }

  function classifyAllowMissions(robot) {
    const agent = (robot && robot.agent) || {};
    if (agent.missions_enabled === false) {
      return { value: false, label: 'false (임무 차단 · 안전 기본)', tone: 'ok' };
    }
    if (agent.missions_enabled === true) {
      return { value: true, label: 'true (임무 허용)', tone: 'warn' };
    }
    return { value: null, label: 'UNKNOWN', tone: 'muted' };
  }

  function collectFaultReasons(robot) {
    if (!robot || !robot.state) return [];
    const s = robot.state;
    const sg = (s.safety_gate && typeof s.safety_gate === 'object') ? s.safety_gate : {};
    const out = [];
    const seen = new Set();
    function pushItem(prefix, item) {
      if (item === null || item === undefined || item === '') return;
      const text = prefix ? prefix + ': ' + String(item) : String(item);
      if (!seen.has(text)) {
        seen.add(text);
        out.push(text);
      }
    }
    (Array.isArray(s.errors) ? s.errors : []).forEach(function (e) { pushItem('error', e); });
    (Array.isArray(sg.errors) ? sg.errors : []).forEach(function (e) { pushItem('gate_error', e); });
    (Array.isArray(sg.fault_reasons) ? sg.fault_reasons : []).forEach(function (e) { pushItem('fault', e); });
    (Array.isArray(sg.last_fault_reasons) ? sg.last_fault_reasons : []).forEach(function (e) { pushItem('last_fault', e); });
    (Array.isArray(sg.movement_block_reasons) ? sg.movement_block_reasons : []).forEach(function (e) { pushItem('block', e); });
    if (Array.isArray(sg.missing_fields) && sg.missing_fields.length) {
      pushItem('missing_gate_fields', sg.missing_fields.join(','));
    }
    if (sg.wheel_odom_stale) pushItem('stale', 'wheel_odom_stale');
    if (sg.est_odom_stale) pushItem('stale', 'est_odom_stale');
    if (sg.depth_stale) pushItem('stale', 'depth_stale');
    if (sg.epoch_regressed) pushItem('safety', 'gate fault_epoch 역행 감지');
    if (sg.source_clock_regressed) pushItem('safety', 'gate source_clock 역행 감지');
    if (out.length === 0 && (GATE_FAULT_STATES.has(sg.status) || sg.fault_latched === true || sg.cmd_blocked === true)) {
      pushItem('gate_status', sg.status || (sg.fault_latched ? 'FAULT_LATCHED' : 'CMD_BLOCKED'));
    }
    return out;
  }

  function evaluateSafetyReadiness(robot, currentUserName) {
    if (!robot) return { readyForMission: false, blockers: ['로봇 미선택'], checks: [] };
    const s = robot.state || {};
    const a = robot.agent || {};
    const sg = (s.safety_gate && typeof s.safety_gate === 'object') ? s.safety_gate : {};
    const ex = (s.execution && typeof s.execution === 'object') ? s.execution : {};
    const ng = (ex.nav2_goals && typeof ex.nav2_goals === 'object') ? ex.nav2_goals : {};
    const lease = robot.lease || null;

    const checks = [
      { key: 'online', label: 'Agent 연결 (ONLINE)', ok: robot.online === true, detail: robot.online ? 'ONLINE' : 'OFFLINE' },
      { key: 'reconciled', label: '세션 동기화 & 복구 차단 없음', ok: robot.reconciled === true && !robot.reconciliation_required, detail: robot.reconciliation_required ? 'RECONCILIATION_REQUIRED' : (robot.reconciled ? 'reconciled' : '미동기화') },
      { key: 'contract', label: 'Safety Contract v1 (Protocol v2)', ok: a.protocol_version === 2 && a.safety_contract_version === 1 && Boolean(a.boot_id), detail: `proto=${a.protocol_version ?? '?'} / contract=${a.safety_contract_version ?? '?'}` },
      { key: 'gate', label: 'Safety Gate 정상 & 이동 허용', ok: sg.status === 'NORMAL' && sg.fault_latched === false && sg.cmd_blocked === false && sg.movement_permitted === true, detail: `status=${sg.status || 'NO_DATA'}, permitted=${sg.movement_permitted ?? 'UNKNOWN'}` },
      { key: 'opmode', label: '운용 모드 (NAVIGATION)', ok: s.operation_mode === 'NAVIGATION' && Number.isInteger(s.operation_revision), detail: `${s.operation_mode || 'UNKNOWN'} (rev ${s.operation_revision ?? '-'})` },
      { key: 'map', label: '지도 검증 (map_verified)', ok: s.map_verified === true && Boolean(s.map_version_id) && Number.isInteger(s.map_epoch), detail: `${s.map_version_id || 'NONE'} (epoch ${s.map_epoch ?? '-'}, verified=${s.map_verified ?? 'UNKNOWN'})` },
      { key: 'loc', label: '위치추정 확정 (CONFIRMED)', ok: s.localization_status === 'CONFIRMED' && Boolean(s.map_version_id) && s.localization_map_version_id === s.map_version_id && Number.isInteger(s.localization_epoch), detail: `${s.localization_status || 'UNKNOWN'} (epoch ${s.localization_epoch ?? '-'})` },
      { key: 'nav2', label: 'Nav2 유휴 & 상태 배열 신선', ok: ng.known === true && ng.received_status_array === true && ng.active_count === 0 && ex.active === null, detail: `known=${ng.known ?? 'UNKNOWN'}, active=${ng.active_count ?? 'UNKNOWN'}` },
      { key: 'lease', label: '현재 사용자 제어권 Lease 보유', ok: Boolean(lease && currentUserName && lease.owner === currentUserName && Number.isInteger(lease.epoch)), detail: lease ? `${lease.owner} (epoch ${lease.epoch}, ${fmt(lease.remaining_s, 1)}s)` : '미획득' },
    ];

    const blockers = checks.filter(function (c) { return !c.ok; }).map(function (c) { return c.label + ': ' + c.detail; });
    return {
      readyForMission: blockers.length === 0,
      blockers: blockers,
      checks: checks,
    };
  }

  function classifyMissionSource(m) {
    if (!m) return 'UNKNOWN';
    if (m.created_by === 'rmf-adapter' || String(m.idempotency_key || '').startsWith('rmf:')) return 'RMF';
    return 'FLEET_UI';
  }

  function classifyFleetOrigin(robot, missions) {
    if (!robot) return { label: 'UNKNOWN', kind: 'unknown' };
    if (robot.lease && robot.lease.owner === 'rmf-adapter') {
      return { label: 'Open-RMF 제어 중 (rmf-adapter)', kind: 'rmf' };
    }
    const recentRmf = (missions || []).find(function (m) {
      return m.robot_id === robot.robot_id && !m.terminal && classifyMissionSource(m) === 'RMF';
    });
    if (recentRmf) return { label: 'Open-RMF 임무 실행 중', kind: 'rmf' };
    if (robot.lease && robot.lease.owner) return { label: '웹/직접 제어 (' + robot.lease.owner + ')', kind: 'direct' };
    return { label: 'Fleet 대기 (제어권 미점유)', kind: 'idle' };
  }

  function filterMissions(missions, filters) {
    const f = filters || {};
    return (missions || []).filter(function (m) {
      if (f.robotId && f.robotId !== 'ALL' && m.robot_id !== f.robotId) return false;
      if (f.source && f.source !== 'ALL' && classifyMissionSource(m) !== f.source) return false;
      if (f.statusGroup && f.statusGroup !== 'ALL') {
        if (f.statusGroup === 'ACTIVE' && m.terminal) return false;
        if (f.statusGroup === 'FAILED_GROUP' && !['FAILED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED'].includes(m.status)) return false;
        if (f.statusGroup === 'SUCCEEDED' && m.status !== 'SUCCEEDED') return false;
        if (f.statusGroup === 'CANCELED' && !['CANCELED', 'CANCELING'].includes(m.status)) return false;
        if (f.statusGroup === 'RECONCILIATION_REQUIRED' && m.status !== 'RECONCILIATION_REQUIRED') return false;
      }
      return true;
    });
  }

  /** [D18] 실차·시뮬레이션 표시. 분산 구성은 Agent가 보고하는 mode가 아니라 Central 게이트의 안전 프로파일을 쓴다
   *  (분산 Agent는 실차에서도 simulated=true를 보낸다). 표시일 뿐이며 주행 판정에 쓰지 않는다. */
  function modeLabel(robot) {
    const d = robot && robot.distributed, a = (robot && robot.agent) || {};
    if (d) {
      const profile = robot.online && d.safety_profile && d.safety_profile.profile;
      if (!profile) return { text: '구분 미확인', short: '미확인', cls: '' };
      return /^real/.test(profile) ? { text: `실차 · ${profile}`, short: '실차', cls: 'on' } : { text: `SIMULATED · ${profile}`, short: 'SIM', cls: 'sim' };
    }
    return a.simulated ? { text: 'SIMULATED', short: 'SIM', cls: 'sim' } : { text: a.mode || 'UNKNOWN', short: '', cls: '' };
  }

  /** 분산 구성의 실시간 지도에 Agent 상태 보고의 위치(state.pose)를 참고용으로 그릴 수 있는지. meta는 화면에 그린 지도 그림의 것.
   *  표시 여부만 정한다. 위치 정확도나 주행 허가의 근거가 아니다. 단일 구성·위치값 없음은 null(기존 표시 규칙 유지). */
  const REPORTED_POSE_MAX_AGE_S = 2.0;
  function reportedPose(robot, meta) {
    const d = robot && robot.distributed, st = (robot && robot.state) || {}, p = st.pose;
    if (!d || !p) return null;
    const hide = (reason) => ({ show: false, reason });
    if (!robot.online || d.central !== 'ONLINE') return hide('로봇·Central 보고 끊김 또는 오래됨');
    if (p.frame_id !== 'map' || ![p.x, p.y, p.yaw].every(Number.isFinite)) return hide('위치값 형식 확인 불가');
    if (d.localization !== 'CONFIRMED') return hide('Central 위치추정 미확정');
    if (!meta || !d.map_id || meta.bound_map_id !== d.map_id || meta.bound_map_version !== d.map_version) return hide('표시 중인 지도와 위치의 지도가 같은지 확인 불가');
    const central = (st.distributed || {}).central || {};
    const ages = [p.age_s, central.report_age_s, robot.state_age_s];       // TF 나이 + Agent가 받은 표본 나이 + 서버 수신 뒤 경과
    if (!ages.every((v) => Number.isFinite(v) && v >= 0)) return hide('위치 나이 확인 불가');
    const age = ages[0] + ages[1] + ages[2];
    if (age > REPORTED_POSE_MAX_AGE_S) return hide(`위치 오래됨(${age.toFixed(1)} s)`);
    return { show: true, x: p.x, y: p.y, yaw: p.yaw, age_s: age };
  }

  /** [D12] 화면 버튼 표시용(권한의 근거는 서버). 운영자는 담당 로봇만, RMF가 만든 임무의 취소는 아직 열지 않는다. */
  function mayCancel(me, mission) {
    if (!me || !mission) return false;
    if (me.role === 'admin') return true;
    return me.role === 'operator' && Boolean(me.robot_id) && mission.robot_id === me.robot_id && !String(mission.created_by || '').startsWith('rmf');
  }
  function mayStop(me, robot) {
    return Boolean(me && robot && robot.distributed && (me.role === 'admin' || (me.role === 'operator' && me.robot_id && me.robot_id === robot.robot_id)));
  }
  const STOP_TEXT = { REQUESTED: '정지 요청됨 · 확인 전', STOP_CONFIRMED: '게이트 정지 확인(arm 해제·맵핑 STOPPED) · 물리 정지 확인은 현장에서',
    UNCONFIRMED: '정지 확인 안 됨 · 현장 비상정지를 사용하세요' };

  // Map coordinate helpers (supports non-zero origin_yaw and view pan/zoom/rotation)
  /** 저장 지도 미리보기의 검증 상태 문구. VERIFIED만 '검증됨'이며 모르는 상태·격리는 검증됨으로 보이지 않는다. */
  const MAP_STATUS_TEXT = { VERIFIED: '검증됨(VERIFIED)', UNVERIFIED: '미검증(UNVERIFIED · 로봇 활성화 불가)', REJECTED: '거부됨(REJECTED)',
    REVOKED: '검증 폐기(REVOKED · 사용 불가)' };
  function mapStatusLabel(status, quarantine) {
    const known = Object.prototype.hasOwnProperty.call(MAP_STATUS_TEXT, status);
    const text = known ? MAP_STATUS_TEXT[status] : `상태 확인 불가(${status || 'UNKNOWN'})`;
    if (quarantine && quarantine.is_quarantined) return { text: `격리됨(사용 불가) · 등록 상태 ${status || 'UNKNOWN'}`, bad: true };
    return { text, bad: status !== 'VERIFIED' && status !== 'UNVERIFIED' };
  }

  function gridOrigin(meta) {
    return {
      x: Number(meta.origin_x || 0),
      y: Number(meta.origin_y || 0),
      yaw: Number(meta.origin_yaw || 0),
    };
  }

  function gridToWorld(meta, u, v) {
    const o = gridOrigin(meta);
    const c = Math.cos(o.yaw);
    const s = Math.sin(o.yaw);
    const res = Number(meta.resolution || 0.05);
    return {
      x: o.x + res * (c * u - s * v),
      y: o.y + res * (s * u + c * v),
    };
  }

  function worldToScreen(view, p) {
    const c = Math.cos(view.rotation || 0);
    const s = Math.sin(view.rotation || 0);
    const x = p.x - view.x;
    const y = p.y - view.y;
    return {
      x: view.width / 2 + view.panX + view.zoom * (c * x - s * y),
      y: view.height / 2 + view.panY - view.zoom * (s * x + c * y),
    };
  }

  function screenToWorld(view, p) {
    const c = Math.cos(view.rotation || 0);
    const s = Math.sin(view.rotation || 0);
    const x = (p.x - view.width / 2 - view.panX) / view.zoom;
    const y = -(p.y - view.height / 2 - view.panY) / view.zoom;
    return {
      x: view.x + c * x + s * y,
      y: view.y - s * x + c * y,
    };
  }

  /** [D8] 목표 요청의 멱등 키. 응답을 확인하지 못한 요청과 **같은 내용**을 다시 보내면 같은 키를 쓴다(서버가 앞 임무를 돌려준다).
      확정 응답(2xx·4xx)을 받았거나 내용이 바뀌면 새 키다. 5xx·통신 실패는 처리 여부를 모른다. */
  function createGoalKeys(newId) {
    let pending = null;
    const signature = (b) => JSON.stringify([b.robot_id, b.goal && [b.goal.frame_id, b.goal.x, b.goal.y, b.goal.yaw_rad], b.note,
      b.map_id, b.map_version, b.lease_id, b.lease_epoch]);
    return {
      keyFor(body) { return pending && pending.sig === signature(body) ? pending.key : 'ui-' + newId(); },
      unanswered(body) { pending = { sig: signature(body), key: body.idempotency_key }; },
      answered() { pending = null; },
    };
  }

  return {
    createGoalKeys,
    GATE_FAULT_STATES,
    esc,
    fmt,
    fmtAge,
    toneForStatus,
    classifySafetyGate,
    classifyMotorPath,
    staleInfo,
    shownAge,
    classifyAllowMissions,
    collectFaultReasons,
    evaluateSafetyReadiness,
    classifyMissionSource,
    classifyFleetOrigin,
    filterMissions,
    modeLabel,
    reportedPose,
    mayCancel,
    mayStop,
    STOP_TEXT,
    mapStatusLabel,
    gridOrigin,
    gridToWorld,
    worldToScreen,
    screenToWorld,
  };
});
