'use strict';
/* Visitor guide administration card (Phase 5, 2026-11-21) in the operator dashboard.
   - Guide service open / close for the selected robot (the server requires the lease holder; visitor missions run under it).
   - Destinations: list with availability / reason; add one from the map-click goal fields on the robot's LOADED map version
     (the server validates the pose with the same goal check as missions and refuses otherwise).
   - Admin: issue / revoke visitor links (QR + plain URL; the token is shown once). */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.GuidePanel = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  /** 목적지를 묶을 지도 버전. 분산 구성은 Central에 적용·위치 확정까지 확인된(READY) 저장 지도이고 화면 지도 그림도 그 지도일 때만.
      그 밖에는 클릭 좌표가 다른 지도의 것일 수 있어 추가하지 않는다. 서버는 좌표를 그 지도 파일로 다시 검사한다. */
  function destinationMap(robot, previewing, goalMap, pick) {
    // [D18] 등록 지도 미리보기에서 누른 위치: 로봇 없이 목적지를 만든다. 서버가 그 지도 파일로 위치를 다시 검사한다.
    if (previewing && pick && pick.map_version_id && Number.isFinite(pick.x) && Number.isFinite(pick.y)) {
      return { map_version_id: pick.map_version_id, x: pick.x, y: pick.y };
    }
    const d = robot && robot.distributed;
    if (!d) {
      const nav = robot && robot.navigation;
      const mv = nav && (nav.map_version_id || nav.request?.map_version_id);
      return mv ? { map_version_id: mv } : { why: '먼저 NAVIGATION에서 지도를 로딩하세요(목적지는 로딩된 지도 버전에 묶입니다).' };
    }
    if (previewing) return { why: '등록 지도 미리보기에서 목적지 위치를 클릭하거나, 미리보기를 닫고 로봇의 현재 지도에서 좌표를 지정하세요.' };
    const c = d.central_map;
    if (!robot.online || !c || c.state !== 'READY' || !c.selected?.map_version_id) {
      return { why: '저장 지도를 선택·적용·위치 확정해 확인된 상태(READY)에서만 목적지를 추가할 수 있습니다.' };
    }
    if (!d.map_view || d.map_view.ok !== true) return { why: '화면 지도가 Central의 현재 지도와 일치하지 않습니다. 새 지도 그림을 기다리세요.' };
    if (!goalMap || goalMap.rid !== robot.robot_id || goalMap.map_id !== c.selected.central_map_id || goalMap.map_version !== c.selected.central_map_version) {
      return { why: '현재 확인된 지도에서 좌표를 다시 클릭하세요(좌표를 지정할 때의 지도가 다르거나 없습니다).' };
    }
    return { map_version_id: c.selected.map_version_id };
  }

  /** [D18] 방문객에게 지금 무엇이 보이는지 한 줄로. */
  function visitorMapText(v) {
    const policy = v.policy === 'published' ? '게시 허용(미검증은 참고 표시)' : '검증 지도만';
    if (!v.shown_map_version_id) return `정책: ${policy} · 방문객에게 보이는 지도 없음 (이 층 목적지 ${v.destinations}곳)`;
    return `정책: ${policy} · 보이는 지도 ${String(v.shown_map_version_id).split('#')[0]} (${v.shown_verified ? '검증' : '미검증 참고 지도'}) · 지도 표식 ${v.markers}곳${v.unmapped ? ` · 지도에 없는 목적지 ${v.unmapped}곳` : ''}`;
  }

  /** [D12] 안내를 연 본인의 화면이 보이는 동안만 그 Lease를 연장한다(남의 Lease·새 취득 없음). 화면을 숨기거나 닫거나 로그아웃하면
      연장하지 않으므로 Lease가 만료되고, 기존 규칙대로 안내가 닫히고 진행 임무가 취소된다. */
  function renewTtl({ service, lease, me, visible }) {
    if (!visible || !me || me.role !== 'admin' || !service || service.enabled !== true || service.operator !== me.name) return null;
    if (!lease || lease.owner !== me.name || lease.epoch !== service.lease_epoch) return null;
    const ttl = Number(lease.ttl_s), left = Number(lease.remaining_s);
    if (!Number.isFinite(ttl) || !Number.isFinite(left) || left <= 0 || left > ttl * 0.6) return null;
    return ttl;
  }

  function mount(host, opts) {
    host.innerHTML = `<div class="sec-head"><h2>방문객 안내 서비스</h2><span class="badge" data-gp="svc">확인 중</span></div>
      <div class="toolbar-row small"><button type="button" data-gp="open">안내 서비스 시작</button><button type="button" data-gp="close">중지</button></div>
      <h3 class="small">목적지</h3><table class="small"><thead><tr><th>이름</th><th>지도</th><th>안내</th></tr></thead><tbody data-gp="dests"></tbody></table>
      <div class="toolbar-row small"><label>이름 <input data-gp="name" class="in-s" maxlength="80"/></label><label>설명 <input data-gp="desc" maxlength="200"/></label>
        <label>구역 ID <input data-gp="area" class="in-s"/></label><button type="button" data-gp="add">지도 클릭 좌표로 목적지 추가</button></div>
      <p class="small muted">로봇 없이 추가: Maps 탭에서 등록 지도를 미리보기 → 지도에서 위치 클릭(Maps 또는 이 화면) → 이름 입력 → 추가.</p>
      <h3 class="small">방문객 화면의 층 지도</h3><p class="small" data-gp="vmap">확인 중</p>
      <div class="toolbar-row small"><button type="button" data-gp="publish">미리보기 지도를 방문객에게 게시</button><button type="button" data-gp="unpublish">게시 해제</button></div>
      <div data-gp="admin" class="hidden"><h3 class="small">방문객 링크(QR)</h3>
        <div class="toolbar-row small"><label>이름 <input data-gp="label" class="in-s" value="안내데스크"/></label><label>유효(시간) <input data-gp="ttl" type="number" min="1" max="720" value="168" class="in-s"/></label>
          <button type="button" data-gp="issue">링크 발급</button></div>
        <div data-gp="qr"></div><ul class="block-list small" data-gp="links"></ul></div>
      <p class="small" data-gp="result" role="status"></p>`;
    const q = n => host.querySelector(`[data-gp="${n}"]`);
    const say = t => { q('result').textContent = t; };
    async function call(path, body) {
      const r = await opts.request(path, body ? { method: 'POST', body: JSON.stringify(body) } : undefined);
      const j = await r.json().catch(() => ({})); if (!r.ok) throw new Error(j.error?.message || `HTTP ${r.status}`); return j;
    }
    async function load() {
      const robot = opts.getRobot(); const me = opts.getMe();
      q('admin').classList.toggle('hidden', !(me && me.role === 'admin'));
      if (robot) try {
        const s = await call(`/guide/service/${encodeURIComponent(robot.robot_id)}`);
        q('svc').textContent = s.effective ? '운영 중' : (s.enabled ? `중지됨 (${s.reason})` : '중지'); q('svc').className = 'badge ' + (s.effective ? 'ok' : 'off');
        q('svc').dataset.effective = String(s.effective);
        const ttl = renewTtl({ service: s, lease: robot.lease, me, visible: host.ownerDocument.visibilityState === 'visible' });
        if (ttl !== null && opts.isConnected?.() !== false) {
          await call(`/robots/${encodeURIComponent(robot.robot_id)}/lock`, { action: 'renew', ttl_s: ttl });
          say('안내 제어권 연장됨(이 화면이 보이는 동안만)');
        }
      } catch (_) {}
      try {
        const { destinations } = await call('/guide/destinations');
        q('dests').innerHTML = destinations.map(d => `<tr data-dest="${esc(d.destination_id)}"><td>${esc(d.name)}</td><td title="${esc(d.map_version_id)}">${esc(String(d.map_version_id).split('#')[0])}</td>
          <td>${d.available ? '가능' : esc(d.reason_text || d.reason)}</td></tr>`).join('') || '<tr><td colspan="3" class="muted">등록된 목적지 없음</td></tr>';
      } catch (_) {}
      const preview = opts.getPreview ? opts.getPreview() : null;
      const floor = preview?.floor_id || (opts.getSelectedFloor ? opts.getSelectedFloor() : null);
      const admin = Boolean(me && me.role === 'admin');
      let shownFloor = null;
      if (floor) try {
        const v = await call(`/guide/visitor-map?floor_id=${encodeURIComponent(floor)}`);
        shownFloor = floor; q('vmap').dataset.floor = floor;
        q('vmap').textContent = visitorMapText(v);
      } catch (_) { q('vmap').textContent = '방문객 지도 상태를 확인할 수 없습니다'; }
      else q('vmap').textContent = '층을 선택하거나 등록 지도를 미리보기하세요';
      q('publish').disabled = !admin || !preview || !preview.floor_id;
      q('unpublish').disabled = !admin || !shownFloor;
      if (me && me.role === 'admin') try {
        const { links } = await call('/visitor-links');
        q('links').innerHTML = links.map(l => `<li>${esc(l.label)} · ${l.active ? '유효' : '만료/폐기'} · ${new Date(l.expires_at * 1000).toLocaleString()} ${l.active ? `<button type="button" data-revoke="${esc(l.link_id)}">폐기</button>` : ''}</li>`).join('');
      } catch (_) {}
    }
    host.addEventListener('click', async ev => {
      const t = ev.target; const robot = opts.getRobot();
      try {
        if (t === q('open') || t === q('close')) { if (!robot) return; await call('/guide/service', { robot_id: robot.robot_id, enabled: t === q('open') }); say('반영됨'); }
        else if (t === q('add')) {
          const goal = opts.getGoal();
          const pick = opts.getPreviewPick ? opts.getPreviewPick() : null;
          const target = destinationMap(robot, opts.isPreviewing ? opts.isPreviewing() : false, opts.getGoalMap ? opts.getGoalMap() : null, pick);
          if (!target.map_version_id) { say(target.why); return; }
          const mv = target.map_version_id;
          const at = Number.isFinite(target.x) ? { x: target.x, y: target.y, yaw: 0 } : { x: goal.x, y: goal.y, yaw: goal.yaw || 0 };
          const d = await call('/guide/destinations', Object.assign({ name: q('name').value, description: q('desc').value, area_id: q('area').value || undefined,
            map_version_id: mv }, at));
          say(`목적지 추가: ${d.name} (${d.available ? '안내 가능' : d.reason_text || d.reason})${d.picked_on_merged_map ? ' · 통합 지도에서 고른 위치를 원본 지도에 결속' : ''}`);
        } else if (t === q('publish')) {
          const preview = opts.getPreview ? opts.getPreview() : null;
          if (!preview || !preview.floor_id) { say('게시할 지도를 먼저 미리보기하세요'); return; }
          if (preview.verification_status !== 'VERIFIED'
              && !(host.ownerDocument.defaultView || window).confirm('검증되지 않은 지도입니다. 방문객에게 "미검증 참고 지도"로 보입니다. 게시할까요?')) return;
          const v = await call('/guide/visitor-map', { floor_id: preview.floor_id, map_version_id: preview.map_version_id });
          say(visitorMapText(v));
        } else if (t === q('unpublish')) {
          const v = await call('/guide/visitor-map', { floor_id: q('vmap').dataset.floor, map_version_id: null });
          say(visitorMapText(v));
        } else if (t === q('issue')) {
          const l = await call('/visitor-links', { label: q('label').value, ttl_s: Math.round(Number(q('ttl').value || 168) * 3600) });
          const url = (opts.getMe()?.visitor_origin ?? location.origin) + l.path;
          q('qr').innerHTML = (window.QrEncode ? window.QrEncode.svg(url, 4) : '') + `<p class="small">QR 코드 아래 주소를 함께 안내하세요(한 번만 표시): <code data-gp="url">${esc(url)}</code></p>`;
          say('방문객 링크 발급됨');
        } else if (t.dataset && t.dataset.revoke) { await call(`/visitor-links/${t.dataset.revoke}/revoke`, {}); say('링크 폐기됨'); }
        else return;
      } catch (e) { say('거부: ' + e.message); }
      load();
    });
    const timer = setInterval(load, 3000); load();
    return { refresh: load, destroy() { clearInterval(timer); } };
  }
  return { mount, destinationMap, renewTtl, visitorMapText };
});
