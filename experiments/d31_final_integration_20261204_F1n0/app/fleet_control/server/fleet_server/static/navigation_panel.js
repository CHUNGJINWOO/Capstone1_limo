'use strict';
/* Saved-map navigation card (NAVIGATION mode): Registry map version -> LOAD -> initial pose -> localization -> goal check.
   HTTP 202 only queues a request; map loading and localization results come from the Agent report (localization block).
   Missions are still submitted with the existing goal drawer; the server re-checks mode, localization and the goal cell.
   Pure helpers exported for Node tests. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.NavigationPanel = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  const LOC = { IDLE: '대기', LOADING: '지도 다운로드·map_server/AMCL 기동 중', WAIT_INITIAL_POSE: '초기 위치 지정 필요',
    CONVERGING: '위치 추정 수렴 중', CONFIRMED: '위치 확인됨 (AMCL + 스캔/지도 일치)', DEGRADED: '위치 신뢰도 저하 · 이동 차단',
    FAILED: '실패', UNAVAILABLE: 'Agent에 Localization Worker 없음' };
  const GOAL = { OUTSIDE_MAP: '지도 밖', OCCUPIED: '벽·장애물 셀', UNKNOWN_AREA: '미지 영역', FOOTPRINT_OCCUPIED: '로봇 반경 안에 장애물',
    FOOTPRINT_UNKNOWN: '로봇 반경 안에 미지 영역', FOOTPRINT_OUTSIDE_MAP: '로봇 반경이 지도 밖', NO_MAP_LOADED: '지도 미로딩', NOT_FINITE: '좌표 오류' };

  // [12-04] 사람이 알아볼 지도 이름: 층 · 저장 시각(오늘 표시) · (직접 붙인 이름 또는 ID 앞 6자리). 서버 ID 와 요청 값은 바꾸지 않는다(표시만).
  const mapNames = {};
  function mapName(m, now = new Date()) {
    const f = String(m.floor_id || '?');
    const floor = /^mc_f\d+$/.test(f) ? `MC ${f.slice(4)}층` : /^h_\d{3}$/.test(f) ? `H${f.slice(2)}` : f;
    const d = new Date(Number(m.created_at) * 1000), p = n => String(n).padStart(2, '0');
    const when = Number.isFinite(d.getTime()) ? `${d.toDateString() === now.toDateString() ? '★오늘' : `${d.getMonth() + 1}/${d.getDate()}`} ${p(d.getHours())}:${p(d.getMinutes())}` : '시각 미상';
    const id = String(m.map_version_id || '');
    const label = m.label && !/^web_[0-9a-f]+_[0-9a-f]+$/.test(m.label) ? m.label : id.replace(/^web_/, '').slice(0, 6);
    return `${floor} · ${when} 저장 · ${label}`;
  }

  /** Which step the operator is on and why the next one is blocked (server stays the authority). */
  function steps(robot, me) {
    const om = robot && robot.operating_mode, nav = robot && robot.navigation;
    const loc = (robot && robot.state && robot.state.localization) || {};
    const leaseOwned = !!(robot && robot.lease && me && robot.lease.owner === me.name);
    const out = { load: '', pose: '', goal: '' };
    const onboardNav = !!(robot && robot.agent && robot.agent.navigation_profile === 'onboard_nav');   // 온보드 NAV는 운용 모드 전환 없이 쓴다
    if (!me || !['operator', 'admin'].includes(me.role)) out.load = '운영자 권한 필요';
    else if (!leaseOwned) out.load = 'Lease 미보유';
    else if (!onboardNav && (!om || om.mode !== 'NAVIGATION' || (om.transition && om.transition.state !== 'ACTIVE' && om.transition.state !== 'FAILED')))
      out.load = '운용 모드를 NAVIGATION으로 전환 필요';
    else if (!robot.agent || robot.agent.navigation_localization !== true) out.load = 'Agent에 저장 지도 Localization 없음';
    out.pose = out.load || (!nav ? '먼저 지도를 로딩' : (loc.status === 'LOADING' ? '지도 로딩 중' : (loc.status === 'FAILED' ? '로딩 실패 · 다시 로딩' : '')));
    out.goal = out.pose || (!(nav && nav.localized) ? '위치 확인(CONFIRMED) 후 목표 가능' : (nav.map_verified || (robot.navigation_policy && robot.navigation_policy.unverified_maps_allowed) ? '' : 'UNVERIFIED 지도 · 임무 불가'));
    return out;
  }

  function view(robot, me) {
    const nav = robot && robot.navigation;
    const loc = (robot && robot.state && robot.state.localization) || {};
    const a = loc.amcl_pose;
    const rows = [
      ['지도', nav ? `${mapNames[nav.map_version_id] || nav.map_version_id} · ${nav.verification_status}${nav.map_verified ? '' : ' (주행 불가)'}` : '미로딩'],
      ['위치 추정', `${LOC[loc.status] || loc.status || '미보고'}${loc.detail ? ' · ' + loc.detail : ''}`],
      ['초기 위치', nav && nav.initial_pose ? `(${nav.initial_pose.x.toFixed(2)}, ${nav.initial_pose.y.toFixed(2)}, ${nav.initial_pose.yaw.toFixed(2)}) #${nav.initial_pose.seq}` : '미지정'],
      ['스캔/지도 일치', loc.match_ratio == null ? '미보고' : `${Math.round(loc.match_ratio * 100)}% (확인 기준 60%)`],
      ['AMCL', a ? `(${a.x}, ${a.y}, ${a.yaw}) 분산 xx ${a.cov_xx} · yy ${a.cov_yy} · yaw ${a.cov_yaw}` : '미보고'],
      ['계획기 미지 영역', loc.planner_allow_unknown === false ? '불허 (저장 지도 순찰)' : loc.planner_allow_unknown === true ? '허용' : '미보고'],
      ['Nav2 경로', loc.nav_path ? `${loc.nav_path.points.length}점 · ${loc.nav_path.age_s}s 전` : '없음'],
    ];
    return { rows, blocked: steps(robot, me), search: searchView(robot), check: checkView(robot, me), stages: stageView(robot, me) };
  }

  const SEARCH = { UNIQUE: '자동 추정 성공 · 위치 전달 중', SELECT: '자동으로 하나를 고를 수 없음 · 지도의 번호 중 실제 위치를 고르세요',
    NONE: '자동 추정 실패 · 믿을 만한 후보 없음', CORRIDOR: '자동 추정 실패 · 복도 방향 위치를 가를 수 없음', TOO_MANY: '자동 추정 실패 · 닮은 곳이 너무 많음',
    UNAVAILABLE: '자동 추정 사용 불가' };

  /** [Claude-06 12-03 후보] 자동 탐색 상태와 선택지. 선택은 확정이 아니다. */
  function searchView(robot) {
    const loc = (robot && robot.state && robot.state.localization) || {};
    if (loc.status === 'UNCONFIRMED_AFTER_INPUT_LOSS') return { text: '입력 단절 뒤 위치 미복구 · 필요한 단계: ' + (loc.recovery_need || '?'), searchId: null, items: [] };
    if (loc.recovery_need === 'UNPROVEN_EYE_CHECK') return { text: '센서만으로는 확정할 수 없음 · 지도의 노란 표시와 실제 로봇을 대조해 확인해야 확정', searchId: null, items: [] };
    if (loc.status !== 'WAIT_INITIAL_POSE') return { text: loc.pose_refused ? '거절된 위치 입력: ' + loc.pose_refused : (loc.verify_note || ''), searchId: null, items: [] };
    const s = loc.autoloc, inp = loc.inputs || {};
    const refused = loc.pose_refused ? ' · 직전 입력 거절: ' + loc.pose_refused : '';
    if (inp.ok !== true) return { text: '센서 입력 이상 · 위치 추정 보류' + refused, searchId: null, items: [] };
    if (!s) return { text: (loc.searching ? '자동 위치 추정 중' : '자동 위치 추정 대기(정지 상태 필요)') + refused, searchId: null, items: [] };
    const items = s.status === 'SELECT' ? (s.candidates || []).map(c => ({ id: c.id, label: `후보 ${c.id} · (${c.x.toFixed(1)}, ${c.y.toFixed(1)}) · 방향 ${Math.round(c.yaw * 180 / Math.PI)}° · 일치 ${Math.round(c.ratio * 100)}%` })) : [];
    return { text: (SEARCH[s.status] || s.status) + refused, searchId: items.length ? s.search_id : null, items };
  }

  const OPERATOR = me => !!me && ['operator', 'admin'].includes(me.role);

  /** 위치 확인·복구 요청. 서버가 지금의 복구 세션으로 인정한 것만 버튼이 된다. 보낸 값은 화면에 보였던 그 값이다. */
  function checkView(robot, me) {
    const nav = robot && robot.navigation, loc = (robot && robot.state && robot.state.localization) || {};
    const rc = nav && nav.recovery, a = loc.amcl_pose;
    if (!(OPERATOR(me) && rc && rc.session_id && rc.request && !rc.sent && a && loc.initial_pose_seq === rc.request.seq)) return null;
    return { session_id: rc.session_id, map_version_id: rc.request.map_version_id, seq: rc.request.seq, boot: rc.request.boot,
      loc_epoch: rc.request.loc_epoch, stamp: rc.request.stamp,
      label: `위치 확인·복구 요청: 노란 표시 (${a.x.toFixed(1)}, ${a.y.toFixed(1)}) · 방향 ${Math.round(a.yaw * 180 / Math.PI)}° 가 로봇의 실제 위치·방향과 같음` };
  }

  const MARK = { ok: '✔', wait: '…', unknown: '?' };
  function stageView(robot, me) {
    const rc = robot && robot.navigation && robot.navigation.recovery;
    if (!OPERATOR(me) || !rc) return [];                       // 화면의 robot.navigation 은 요약본이라 request 항목이 없다
    return rc.stages.map(s => ({ state: s.state, label: s.label, text: s.text, mark: MARK[s.state] || '?' }));
  }

  function goalText(r) {
    if (!r) return '';
    return r.ok ? `유효한 목표 (반경 ${r.clearance_m} m 여유)${r.localized ? '' : ' · 위치 미확인이라 제출 불가'}` : `거부: ${GOAL[r.reason] || r.reason}`;
  }

  function mount(host, opts) {
    host.innerHTML = `<div class="sec-head"><h2>저장 지도 자율주행</h2><span class="badge" data-nv="badge">확인 중</span></div>
      <div class="toolbar-row small"><label>지도 버전 <select data-nv="map"><option value="">목록 불러오는 중</option></select></label>
        <button type="button" data-nv="load">지도 로딩</button></div>
      <div class="toolbar-row small"><label>x <input data-nv="x" type="number" step="0.05" class="in-s"/></label><label>y <input data-nv="y" type="number" step="0.05" class="in-s"/></label>
        <label>yaw <input data-nv="yaw" type="number" step="0.05" class="in-s" value="0"/></label>
        <button type="button" data-nv="fromgoal" title="목표 입력칸(지도 클릭 좌표)을 가져옵니다">지도 클릭 좌표 사용</button>
        <button type="button" data-nv="pose">초기 위치 지정</button><button type="button" data-nv="check">목표 검사</button></div>
      <div class="toolbar-row small" data-nv="search"><span data-nv="searchtext" role="status"></span><span data-nv="cands"></span>
        <button type="button" data-nv="eyecheck" hidden></button></div>
      <ul class="block-list small recovery-stages" data-nv="stages" aria-label="위치 복구 단계" hidden></ul>
      <p class="small bad" data-nv="policy" role="alert"></p><p class="small" data-nv="result" role="status"></p><p class="small bad" data-nv="error" role="alert"></p>
      <dl class="mission-kv" data-nv="rows"></dl><ul class="block-list small" data-nv="why"></ul>
      <p class="small muted">HTTP 접수와 실제 결과는 다릅니다. 위치가 CONFIRMED이고 VERIFIED 지도일 때만 임무가 허용되며, 목표는 서버가 지도 범위·벽·미지 영역·로봇 반경으로 다시 검사합니다.</p>`;
    const q = n => host.querySelector(`[data-nv="${n}"]`);
    let error = '', result = '';
    async function call(path, body, method = 'POST') {
      const r = await opts.request(path, method === 'GET' ? {} : { method, body: JSON.stringify(body) });
      const j = await r.json().catch(() => ({}));
      if (!r.ok) throw Error((j.error && `${j.error.code}: ${j.error.message}`) || `HTTP ${r.status}`);
      return j;
    }
    async function loadMaps() {
      try {
        const j = await call('/map-registry/maps', null, 'GET');
        const list = j.map_versions || j.maps || [];
        list.forEach(m => { mapNames[m.map_version_id] = mapName(m); });
        q('map').innerHTML = list.map(m => `<option value="${esc(m.map_version_id)}" title="${esc(m.map_version_id)}">${esc(mapNames[m.map_version_id])} · ${m.verification_status === 'VERIFIED' ? '검증됨' : '미검증'}</option>`).join('') || '<option value="">등록된 지도 없음</option>';
      } catch (e) { q('map').innerHTML = '<option value="">지도 목록 실패</option>'; }
    }
    const robotPath = suffix => { const r = opts.getRobot(); return r ? `/robots/${encodeURIComponent(r.robot_id)}${suffix}` : null; };
    async function act(fn) { error = ''; try { await fn(); } catch (e) { error = e.message; } if (opts.refresh) await opts.refresh(); render(); }
    q('load').addEventListener('click', () => act(async () => {
      const r = opts.getRobot(); await call(robotPath('/navigation'), { action: 'LOAD', epoch: r.lease ? r.lease.epoch : null, map_version_id: q('map').value });
      result = '로딩 요청 접수 — Agent의 위치 추정 상태를 확인하세요';
    }));
    q('pose').addEventListener('click', () => act(async () => {
      const r = opts.getRobot();
      await call(robotPath('/navigation'), { action: 'INITIAL_POSE', epoch: r.lease ? r.lease.epoch : null, x: +q('x').value, y: +q('y').value, yaw: +q('yaw').value });
      result = '초기 위치 전달 — CONFIRMED가 될 때까지 기다리세요';
    }));
    q('check').addEventListener('click', () => act(async () => {
      const j = await call(robotPath(`/goal-check?x=${encodeURIComponent(q('x').value)}&y=${encodeURIComponent(q('y').value)}`), null, 'GET');
      result = goalText(j);
    }));
    q('fromgoal').addEventListener('click', () => { const g = opts.getGoal ? opts.getGoal() : null; if (g) { q('x').value = g.x; q('y').value = g.y; q('yaw').value = g.yaw; } });
    function render() {
      const robot = opts.getRobot(), me = opts.getMe(); const v = view(robot, me);
      if (typeof document !== 'undefined' && document.body) document.body.classList.toggle('onboard-nav-profile', !!(robot && robot.agent && robot.agent.navigation_profile === 'onboard_nav'));
      const loc = (robot && robot.state && robot.state.localization) || {};
      q('badge').textContent = LOC[loc.status] || loc.status || '미보고';
      q('badge').className = 'badge ' + (loc.status === 'CONFIRMED' ? 'ok' : ['FAILED', 'DEGRADED'].includes(loc.status) ? 'bad' : 'warn');
      q('rows').innerHTML = v.rows.map(([k, val]) => `<div><dt>${esc(k)}</dt><dd>${esc(val)}</dd></div>`).join('');
      q('load').disabled = !!v.blocked.load; q('pose').disabled = !!v.blocked.pose;
      q('why').innerHTML = Object.entries(v.blocked).filter(([, w]) => w).map(([k, w]) => `<li><b>${{ load: '지도 로딩', pose: '초기 위치', goal: '목표 제출' }[k]}</b> — ${esc(w)}</li>`).join('');
      q('error').textContent = error; q('result').textContent = result;
      q('searchtext').textContent = v.search.text;
      const html = v.search.items.map(i => `<button type="button" data-cand="${esc(i.id)}" data-search="${esc(v.search.searchId)}" ${v.blocked.pose ? 'disabled' : ''}>${esc(i.label)}</button>`).join('');
      if (html !== shown) { shown = html; q('cands').innerHTML = html; }          // 누르는 중에 버튼이 새로 그려지지 않게
      q('stages').hidden = !v.stages.length;
      q('stages').innerHTML = v.stages.map(s => `<li data-state="${esc(s.state)}"><b>${esc(s.mark)} ${esc(s.label)}</b> — ${esc(s.text)}</li>`).join('');
      shownCheck = v.check;
      q('eyecheck').hidden = !v.check; q('eyecheck').disabled = !!v.blocked.pose; if (v.check) q('eyecheck').textContent = v.check.label;
      q('policy').textContent = (robot && robot.navigation_policy && robot.navigation_policy.unverified_maps_allowed) ? '⚠ UNVERIFIED 지도 시험 허용 중 (서버 시작 옵션). 시험이 끝나면 옵션 없이 서버를 다시 띄우세요. 지도 검증 상태는 UNVERIFIED 그대로입니다.' : '';
    }
    let shown = '', shownCheck = null;
    q('cands').addEventListener('click', e => {
      const b = e.target.closest('button[data-cand]'); if (!b) return;
      act(async () => { const r = opts.getRobot();
        await call(robotPath('/navigation'), { action: 'INITIAL_POSE_CANDIDATE', epoch: r.lease ? r.lease.epoch : null, search_id: b.dataset.search, candidate_id: +b.dataset.cand });
        result = '후보 선택 전달 — 새 스캔 재검증을 통과해야 확정됩니다'; });
    });
    q('eyecheck').addEventListener('click', () => act(async () => {
      const r = opts.getRobot(), c = shownCheck; if (!c) return;               // 화면에 보였던 값을 그대로 보낸다(바뀌었으면 서버가 거절)
      if (typeof window !== 'undefined' && window.confirm && !window.confirm(c.label + ' — 맞습니까?')) return;
      await call(robotPath('/navigation'), { action: 'POSE_CHECK', epoch: r.lease ? r.lease.epoch : null, session_id: c.session_id, map_version_id: c.map_version_id,
        seq: c.seq, boot: c.boot, loc_epoch: c.loc_epoch, stamp: c.stamp });
      result = '위치 확인·복구 요청 접수 — 로봇이 다시 검사합니다. 잠금 해제나 주행은 아닙니다(안전 해제와 새 임무는 따로)';
    }));
    loadMaps(); const timer = setInterval(render, 500); render();
    return { render, reloadMaps: loadMaps, destroy() { clearInterval(timer); } };
  }
  return { view, steps, goalText, mapName, searchView, checkView, stageView, mount };
});
