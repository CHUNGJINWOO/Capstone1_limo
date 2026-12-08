'use strict';
/* Visitor guide page (Phase 5, 2026-11-21). Mobile first. Uses ONLY /api/v1/visitor/* with the visitor link token
   (`Authorization: Visitor <token>`) and a random per-browser session id. It cannot reach any operator endpoint: the server
   refuses this token everywhere else. The page never shows coordinates, robots' internals or diagnostics. */
(function () {
  const $ = id => document.getElementById(id);
  const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  const store = (k, v) => { try { if (v === undefined) return localStorage.getItem(k); if (v === null) localStorage.removeItem(k); else localStorage.setItem(k, v); } catch (_) { return null; } };
  // token: from the QR link fragment (#t=...), kept for this tab only and removed from the address bar
  const m = /[#&]t=([A-Za-z0-9_-]{16,64})/.exec(location.hash);
  if (m) { try { sessionStorage.setItem('visitor_token', m[1]); } catch (_) {} history.replaceState(null, '', location.pathname); }
  let token = null; try { token = sessionStorage.getItem('visitor_token'); } catch (_) {}
  // Per-link namespace (Codex 2026-11-21): two visitor links opened in one browser never share a session id or a remembered request.
  // FNV-1a of the token: an identifier for the key only (the token itself stays in sessionStorage, never in localStorage).
  const ns = (t => { let h = 0x811c9dc5; for (const c of String(t || '')) { h ^= c.codePointAt(0); h = Math.imul(h, 0x01000193) >>> 0; } return h.toString(16).padStart(8, '0'); })(token);
  const K_SESSION = `visitor_session:${ns}`, K_REQUEST = `visitor_request:${ns}`;
  try { localStorage.removeItem('visitor_session'); localStorage.removeItem('visitor_request'); } catch (_) {}   // pre-fix global keys
  let session = store(K_SESSION);
  if (!session || !/^[A-Za-z0-9_-]{16,64}$/.test(session)) {
    const a = new Uint8Array(18); crypto.getRandomValues(a); session = Array.from(a, b => (b % 36).toString(36)).join(''); store(K_SESSION, session);
  }
  const K_FLOOR = `visitor_floor:${ns}`;
  const state = { catalog: null, floor: '', area: '', q: '', request: store(K_REQUEST), timer: null };

  async function api(path, opt = {}) {
    const r = await fetch('/api/v1/visitor' + path, { method: opt.method || 'GET', body: opt.body ? JSON.stringify(opt.body) : undefined,
      headers: { 'Authorization': 'Visitor ' + token, 'X-Visitor-Session': session, 'Content-Type': 'application/json' } });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) { const e = new Error(j.error?.message || `HTTP ${r.status}`); e.status = r.status; e.code = j.error?.code; throw e; }
    return j;
  }
  const show = id => { ['vLink', 'vPick', 'vReq'].forEach(x => $(x).classList.toggle('hidden', x !== id)); if (id === 'vLink') $('vMap').classList.add('hidden'); };
  // 내용이 같으면 다시 그리지 않는다(주기 갱신이 열려 있는 선택 상자나 누르는 중인 버튼을 바꾸지 않게).
  const painted = new WeakMap();
  const paint = (el, html) => { if (painted.get(el) !== html) { el.innerHTML = html; painted.set(el, html); } };
  // 안내 요청의 결과 문구(접수 여부 불명·거부)는 방문객이 다음 요청을 확정하기 전까지 남긴다.
  // 목록·상태 갱신이 성공하거나 다시 실패해도 err()로는 지워지지 않는다.
  let requestNotice = '';
  const err = t => { $('vError').textContent = requestNotice || t || ''; };

  function linkProblem(why) { show('vLink'); $('vLinkWhy').textContent = why || ''; $('vService').textContent = '안내 링크 확인 필요'; }

  async function loadCatalog() {
    const seen = listSeq;
    const c = await api('/catalog');
    if (lostAt > seen) return;        // 이 요청을 보낸 뒤 단절이 감지됐으면 늦게 온 응답으로 화면을 되돌리지 않는다
    listLost = false; state.catalog = c;      // 단절 표시는 감지 뒤에 보낸 카탈로그 응답을 받아야 풀린다
    $('vService').textContent = c.service_open ? '안내 서비스 운영 중' : '현재 안내 서비스가 운영 중이 아닙니다';
    const sel = $('vFloor');
    paint(sel, c.floors.map(f => `<option value="${esc(f.floor_id)}">${esc(f.facility)} · ${esc(f.building)} · ${esc(f.level_name)}</option>`).join('') || '<option value="">안내 가능한 장소 없음</option>');
    if (!state.floor || !c.floors.some(f => f.floor_id === state.floor)) state.floor = c.floors[0]?.floor_id || '';
    sel.value = state.floor; renderAreas();
  }
  function renderAreas() {
    const f = (state.catalog?.floors || []).find(x => x.floor_id === state.floor);
    const areas = f ? f.areas : [];
    if (!areas.some(a => a.area_id === state.area)) state.area = '';
    paint($('vAreas'), [`<button type="button" data-area="" aria-pressed="${state.area === ''}">전체</button>`]
      .concat(areas.map(a => `<button type="button" data-area="${esc(a.area_id)}" aria-pressed="${state.area === a.area_id}">${esc(a.name)}</button>`)).join(''));
  }
  // ---- 층 지도(표시 전용). 지도가 없거나 불러오지 못해도 목록과 요청은 그대로 동작한다. ----
  // mapSeq: 늦게 온 이전 층의 응답을 버린다. 그림은 지도 판(revision)이 바뀔 때만 다시 받는다.
  const mapView = { floor: '', revision: '', url: null, markers: [], selected: '', listed: null, zoom: 1 };
  let mapSeq = 0;
  function hideMapImage(note) {
    $('vMapFrame').classList.add('hidden'); $('vMapLabel').classList.add('hidden'); $('vMapNote').textContent = note || '';
    if (mapView.url) { URL.revokeObjectURL(mapView.url); mapView.url = null; }
    mapView.revision = ''; mapView.markers = []; paint($('vMarkers'), '');
  }
  function renderMarkers(size) {
    if (size) mapView.size = size;
    const s = mapView.size; if (!s) return;
    paint($('vMarkers'), mapView.markers.filter(k => mapView.listed === null || mapView.listed.has(k.destination_id) || k.destination_id === mapView.selected)
      .map(k => `<button type="button" class="v-pin${k.destination_id === mapView.selected ? ' sel' : ''}" data-pin="${esc(k.destination_id)}"
        style="left:${(100 * k.px / s.width).toFixed(3)}%;top:${(100 * k.py / s.height).toFixed(3)}%" aria-label="지도 위 목적지 ${esc(k.name)}"
        aria-pressed="${k.destination_id === mapView.selected}"><span>${esc(k.name)}</span></button>`).join(''));
  }
  async function loadMap(floor) {
    const mine = ++mapSeq;
    if (!floor) { $('vMap').classList.add('hidden'); return; }
    let m;
    try { m = await api(`/floors/${encodeURIComponent(floor)}/map`); }
    catch (e) {
      if (mine !== mapSeq) return;
      if (e.status === 401) throw e;
      // 같은 층의 그림이 이미 있으면 남기고(고정된 그림), 다른 층이면 지운다.
      if (mapView.floor !== floor) { hideMapImage('지도를 불러오지 못했습니다. 아래 목록에서 선택하세요.'); $('vMap').classList.remove('hidden'); }
      return;
    }
    if (mine !== mapSeq) return;
    mapView.floor = floor; $('vMap').classList.remove('hidden');
    if (!m.map) { hideMapImage(m.notice); return; }
    if (m.map.revision !== mapView.revision) {
      const r = await fetch(`/api/v1/visitor/floors/${encodeURIComponent(floor)}/map.png`, { headers: { 'Authorization': 'Visitor ' + token, 'X-Visitor-Session': session } });
      if (mine !== mapSeq) return;
      if (!r.ok) { hideMapImage('지도 그림을 불러오지 못했습니다. 아래 목록에서 선택하세요.'); return; }
      const blob = await r.blob();
      if (mine !== mapSeq) return;
      if (mapView.url) URL.revokeObjectURL(mapView.url);
      mapView.url = URL.createObjectURL(blob); mapView.revision = m.map.revision; $('vMapImg').src = mapView.url;
    }
    $('vMapFrame').classList.remove('hidden');
    $('vMapLabel').textContent = m.map.label || ''; $('vMapLabel').classList.toggle('hidden', !m.map.label);
    $('vMapNote').textContent = [m.notice, m.unmapped ? `지도에 표시하지 못한 목적지 ${m.unmapped}곳은 목록에서 선택하세요.` : ''].filter(Boolean).join(' ');
    mapView.markers = m.markers; renderMarkers(m.map);
  }
  // 확대한 상태에서도 고른 목적지가 보이게 틀 안에서 가운데로 옮긴다(방문객이 조작했을 때만. 주기 갱신은 화면을 움직이지 않는다).
  function centerSelected() {
    const frame = $('vMapFrame'), pin = $('vMarkers').querySelector('.v-pin.sel');
    if (pin) frame.scrollTo({ left: pin.offsetLeft - frame.clientWidth / 2, top: pin.offsetTop - frame.clientHeight / 2 });
  }
  function selectDestination(id, fromMap) {
    mapView.selected = id || ''; renderMarkers();
    document.querySelectorAll('#vList li[data-dest]').forEach(li => li.classList.toggle('sel', li.dataset.dest === id));
    if (fromMap) document.querySelector(`#vList li[data-dest="${CSS.escape(id)}"]`)?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  }
  function setZoom(next) {
    mapView.zoom = Math.max(1, Math.min(4, next)); $('vMapCanvas').style.width = `${mapView.zoom * 100}%`;
    requestAnimationFrame(centerSelected);
    $('vZoomOut').disabled = mapView.zoom <= 1; $('vZoomIn').disabled = mapView.zoom >= 4;
  }
  // listSeq: 목록 요청 순번. listLost: 단절을 감지해 화면을 잠근 상태. lostAt: 감지한 때의 순번(그보다 앞선 응답은 쓰지 않는다).
  let listSeq = 0, listLost = false, lostAt = 0;
  async function loadList() {
    const qs = new URLSearchParams(); if (state.floor) qs.set('floor_id', state.floor); if (state.area) qs.set('area_id', state.area); if (state.q) qs.set('q', state.q);
    const mine = ++listSeq;
    const { destinations } = await api('/destinations?' + qs.toString());
    // 그 사이 새 조회가 있었거나(층·구역·검색어) 단절이 감지됐으면 늦게 온 목록은 그리지 않는다. 단절 중에는 버튼을 열지 않는다.
    if (mine !== listSeq || listLost) return;
    paint($('vList'), destinations.map(d => `<li class="v-item" data-dest="${esc(d.destination_id)}" data-available="${d.available}">
        <b>${esc(d.name)}</b><button type="button" data-go="${esc(d.destination_id)}" ${d.available ? '' : 'disabled'} aria-label="${esc(d.name)}(으)로 안내 요청">안내 요청</button>
        <span class="v-desc">${esc(d.description || '')}</span>${d.available ? '' : `<span class="v-why">이용 불가: ${esc(d.reason_text || d.reason)}</span>`}</li>`).join('')
      || '<li class="v-muted">조건에 맞는 목적지가 없습니다.</li>');
    mapView.listed = new Set(destinations.map(d => d.destination_id));      // 지도 표식은 목록의 구역·검색 조건을 따른다
    selectDestination(mapView.selected, false);
  }
  const ORDER = ['RECEIVED', 'ACCEPTED', 'IN_PROGRESS', 'COMPLETED'];
  function renderRequest(r) {
    mapView.listed = new Set(); mapView.selected = r.destination_id; renderMarkers();      // 요청한 목적지만 표시
    show('vReq'); $('vReqDest').textContent = `목적지: ${r.destination_name || ''}`;
    $('vReqStatus').textContent = r.status_text + (r.status === 'QUEUED' && r.queue_position ? ` (대기 ${r.queue_position}번째)` : '');
    $('vReqStatus').dataset.status = r.status;
    $('vReqReason').textContent = r.reason_text || '';
    // UNKNOWN(결과 불명)은 어느 단계도 강조하지 않는다. '안내 중'으로 보이면 방문객이 로봇을 따라가게 된다.
    const idx = ORDER.indexOf(r.status === 'QUEUED' ? 'RECEIVED' : r.status === 'CANCELING' ? 'IN_PROGRESS' : r.status);
    document.querySelectorAll('#vSteps li').forEach((li, i) => { li.classList.toggle('done', idx >= 0 && i < idx || r.status === 'COMPLETED'); li.classList.toggle('now', i === idx && r.status !== 'COMPLETED'); });
    $('vCancel').classList.toggle('hidden', r.terminal); $('vCancel').disabled = r.status === 'CANCELING';
    $('vAgain').classList.toggle('hidden', !r.terminal);
  }
  let linkLost = false;      // 상태 조회가 실패해 상단에 '연결 끊김'을 적었는지
  async function poll() {
    clearTimeout(state.timer);
    if (!state.request) return;
    try {
      const r = await api('/requests/' + state.request); renderRequest(r); err('');
      // 알 수 있는 것은 '서버의 요청 기록을 다시 받았다'뿐이다. 로봇이 지금 그 상태인지는 확인한 것이 아니다.
      if (linkLost) { linkLost = false; $('vService').textContent = '서버 연결 복구 · 요청 기록을 다시 받음(로봇 상태 확인 아님)'; }
      if (!r.terminal) state.timer = setTimeout(poll, 2000);
    } catch (e) {
      if (e.status === 401) return linkProblem(e.message);
      if (e.status === 404) { store(K_REQUEST, null); state.request = null; return pick(); }
      // 이전 상태를 현재 진행 상태로 읽지 않도록 연결 오류를 별도로 표시한다.
      linkLost = true;
      $('vService').textContent = '연결 끊김 · 현재 임무 상태 미확인';
      $('vCancel').disabled = true;
      err('연결이 불안정합니다. 잠시 후 다시 확인합니다.'); state.timer = setTimeout(poll, 4000);
    }
  }
  // 목록 화면의 안내 가능 여부는 바뀔 수 있어 주기적으로 다시 읽는다(GET만, 요청은 자동으로 보내지 않는다).
  const LIST_REFRESH_MS = 5000;
  let listTimer = null;
  function listStale() {
    // 연결을 확인할 수 없으면 지난 '가능' 표시를 남기지 않는다.
    listLost = true; lostAt = ++listSeq;             // 이미 보낸 목록·카탈로그 응답을 모두 무효로 한다
    $('vService').textContent = '연결 끊김 · 안내 가능 여부 미확인';
    document.querySelectorAll('#vList button[data-go]').forEach(b => { b.disabled = true; });
    painted.delete($('vList'));                       // 연결이 돌아오면 서버의 값으로 다시 그린다
  }
  async function refreshList() {
    clearTimeout(listTimer);
    if (state.request || $('vPick').classList.contains('hidden')) return;
    try { await loadCatalog(); await loadList(); err(''); await loadMap(state.floor); }
    catch (e) { if (e.status === 401) return linkProblem(e.message); listStale(); err('목적지를 불러오지 못했습니다.'); }
    listTimer = setTimeout(refreshList, LIST_REFRESH_MS);
  }
  async function pick() {
    show('vPick');
    await refreshList();
  }
  // 방문객이 조작한 목록 조회가 실패해도 주기 갱신과 같은 기준으로 잠근다.
  const listFailed = e => { if (e.status === 401) return linkProblem(e.message); listStale(); err('목적지를 불러오지 못했습니다.'); };
  $('vFloor').addEventListener('change', e => { state.floor = e.target.value; state.area = ''; mapView.selected = ''; renderAreas(); loadList().catch(listFailed); loadMap(state.floor).catch(listFailed); });
  $('vMarkers').addEventListener('click', e => { const b = e.target.closest('button[data-pin]'); if (b && !state.request) selectDestination(b.dataset.pin, true); });
  $('vZoomIn').addEventListener('click', () => setZoom(mapView.zoom + 0.5));
  $('vZoomOut').addEventListener('click', () => setZoom(mapView.zoom - 0.5));
  setZoom(1);
  $('vAreas').addEventListener('click', e => { const b = e.target.closest('button[data-area]'); if (!b) return; state.area = b.dataset.area; renderAreas(); loadList().catch(listFailed); });
  let qTimer = null;
  $('vSearch').addEventListener('input', e => { clearTimeout(qTimer); qTimer = setTimeout(() => { state.q = e.target.value.trim().slice(0, 40); loadList().catch(listFailed); }, 250); });
  $('vList').addEventListener('click', async e => {
    const b = e.target.closest('button[data-go]');
    if (!b) { const li = e.target.closest('li[data-dest]'); if (li) { selectDestination(li.dataset.dest, false); centerSelected(); } return; }   // 항목을 누르면 지도에서 강조
    if (b.disabled) return;
    // 요청 전에 방문객이 건물·층을 확인한다. 로봇은 층을 이동하지 않는다.
    const floor = (state.catalog?.floors || []).find(x => x.floor_id === state.floor);
    const where = floor ? `${floor.facility} · ${floor.building} · ${floor.level_name}` : '선택한 장소';
    const name = b.closest('[data-dest]')?.querySelector('b')?.textContent || '선택한 목적지';
    if (!window.confirm(`지금 계신 곳이 "${where}"인가요?\n"${name}"(으)로 안내를 요청합니다.`)) return;
    b.disabled = true;
    requestNotice = ''; err('');
    try {
      const r = await api('/requests', { method: 'POST', body: { destination_id: b.dataset.go } });
      painted.delete($('vList'));     // 누를 때 잠근 버튼이 남은 목록은 다음에 서버 값으로 다시 그린다(내용이 같아도)
      state.request = r.request_id; store(K_REQUEST, r.request_id); store(K_FLOOR, state.floor); renderRequest(r); err(''); if (!r.terminal) poll();
    } catch (ex) {
      if (ex.status === 401) return linkProblem(ex.message);
      // 응답을 받지 못하면 접수 여부를 알 수 없다. 자동으로 다시 보내지 않는다(서버는 브라우저당 진행 요청 1건만 받는다).
      requestNotice = ex.code === 'request_active' ? '이미 진행 중인 안내 요청이 있습니다.' : ex.code === 'rate_limited' ? '요청이 많습니다. 잠시 후 다시 시도해 주세요.'
        : ex.status ? '요청을 보내지 못했습니다.' : '응답을 받지 못했습니다. 접수 여부를 직원에게 확인해 주세요.';
      err('');
      // 실패 처리에서 버튼을 직접 열지 않는다. 다음 목록 응답(서버의 지금 안내 가능 조건)이 다시 그릴 때만 열린다.
      // 연결이 끊긴 상태면 목록 갱신이 실패해 잠긴 채로 남는다.
      painted.delete($('vList'));
      if (!ex.status) listStale();     // 응답 자체가 없으면 연결 장애로 보고, 그 전에 보낸 목록 응답까지 무효로 한다
    }
  });
  $('vCancel').addEventListener('click', async () => {
    if (!state.request || !window.confirm('안내 요청을 취소할까요?')) return;
    try { renderRequest(await api(`/requests/${state.request}/cancel`, { method: 'POST', body: {} })); poll(); } catch (e) { err('취소 요청을 보내지 못했습니다.'); }
  });
  $('vAgain').addEventListener('click', () => { store(K_REQUEST, null); state.request = null; pick(); });
  if (!token) linkProblem('');
  else if (state.request) { loadMap(store(K_FLOOR) || '').catch(() => {}); poll(); } else pick();
})();
