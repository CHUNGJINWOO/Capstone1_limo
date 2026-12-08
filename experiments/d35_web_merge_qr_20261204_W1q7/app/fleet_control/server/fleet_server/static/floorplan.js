'use strict';

window.FloorplanPanel = function (panel, request, options = {}) {
  const view = panel.querySelector('select');
  const status = panel.querySelector('[role=status]');
  const rooms = panel.querySelector('.floorplan-rooms');
  const canvas = panel.querySelector('canvas');
  const ctx = canvas.getContext('2d');
  const modelHost = document.createElement('div');
  modelHost.hidden = true;
  canvas.after(modelHost);
  let disposeModel;

  /* [12-04 d35] 2D·3D 보기 통합: 펼침 목록 대신 한 줄의 전환 단추를 쓴다.
     학습 메모
       * 단추는 기존 <select> 의 선택지를 그대로 비춘 것이다. 요청 경로·권한 검사는 바뀌지 않는다(select 는 그대로 남는다).
       * options.live 가 있으면(운영자 화면) '실시간 지도' 단추를 더한다. '지금 무엇을 보는가'의 원본은 <details>.open 하나다:
         닫힘 = 실시간 지도, 열림 = 평면도·3D. 그래서 캠퍼스 입장·저장 지도 선택처럼 기존 코드가 패널을 여닫아도 단추가 따라간다.
       * 평면도·3D 는 표시용이며 SLAM 좌표와 정합하지 않았으므로, 합쳐 보여도 로봇 위치를 3D 위에 그리지 않는다. */
  const tabs = document.createElement('div');
  tabs.className = 'view-tabs';
  tabs.setAttribute('role', 'group');
  tabs.setAttribute('aria-label', '지도 보기 전환');
  panel.before(tabs);
  const isDetails = panel.tagName === 'DETAILS';
  panel.classList.add('view-managed');
  const TAB_LABELS = [['display', '2D 평면도'], ['model3d', '3D 층'], ['building3d', '3D 건물'], ['complex3d', '3D 단지']];

  function activeView() {
    return options.live && isDetails && !panel.open ? 'live' : view.value;
  }

  function renderTabs() {
    const slam = [...choices.keys()].filter(k => k.startsWith('slam/'));
    const items = TAB_LABELS.filter(([k]) => choices.has(k));
    if (slam.length) items.push(['slam', '저장 SLAM']);
    if (options.live) items.unshift(['live', '실시간 지도']);
    const now = activeView();
    const current = String(now).startsWith('slam/') ? 'slam' : now;
    tabs.replaceChildren(...items.map(([key, label]) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'view-tab';
      b.dataset.view = key;
      b.textContent = label;
      b.setAttribute('aria-pressed', String(key === current));
      return b;
    }));
    tabs.hidden = panel.hidden || items.length < 2;
    view.closest('label')?.classList.toggle('view-select-off', !(current === 'slam' && slam.length > 1));
    options.onView?.(now);
  }

  tabs.addEventListener('click', ev => {
    const b = ev.target.closest('button[data-view]');
    if (!b) return;
    const key = b.dataset.view;
    if (key === 'live') { panel.open = false; renderTabs(); return; }
    const target = key === 'slam' ? [...choices.keys()].find(k => k.startsWith('slam/')) : key;
    if (!choices.has(target)) return;
    const reload = view.value !== target;
    view.value = target;
    lastMode = target;
    if (isDetails) panel.open = true;
    renderTabs();
    if (reload) load();
  });
  if (isDetails) panel.addEventListener('toggle', () => { renderTabs(); if (panel.open) window.dispatchEvent(new Event('resize')); });
  new MutationObserver(() => { tabs.hidden = panel.hidden || tabs.childElementCount < 2; options.onView?.(panel.hidden ? 'campus' : activeView()); })
    .observe(panel, { attributes: true, attributeFilter: ['hidden'] });

  function hideModel() {
    if (disposeModel) disposeModel();
    disposeModel = null;
    modelHost.hidden = true;
  }
  const choices = new Map();
  let floor = '', version = 0, image, meta, overlay = null, pendingMode = null, lastMode = null;

  function project(m, p) {
    return [m[0]*p.x + m[1]*p.y + m[2], m[3]*p.x + m[4]*p.y + m[5]];
  }

  function draw() {
    if (!image) return;
    ctx.drawImage(image, 0, 0);
    const a = meta?.alignment;
    if (view.value !== 'display' || !a || !overlay ||
        overlay.map_version_id !== a.map_version_id || overlay.frame_id !== a.frame_id) return;
    if (overlay.path.length > 1) {
      ctx.beginPath();
      overlay.path.forEach((p, i) => {
        const [x, y] = project(a.matrix, p);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.lineWidth = Math.max(2, canvas.width / 300);
      ctx.strokeStyle = '#075bb0';
      ctx.stroke();
    }
    if (overlay.pose) {
      ctx.beginPath();
      ctx.arc(...project(a.matrix, overlay.pose), Math.max(4, canvas.width / 145), 0, 2*Math.PI);
      ctx.fillStyle = '#d63832';
      ctx.fill();
    }
  }

  async function fetchModeResponse(mode) {
    if (mode === 'complex3d') return request('complex', 'model3d');
    if (mode === 'building3d' && meta?.building_id) return request('building/' + meta.building_id, 'model3d');
    return request(floor, mode);
  }

  async function load() {
    const id = ++version;
    hideModel();
    image = null;
    canvas.hidden = true;
    if (!floor || !choices.has(view.value)) return;
    lastMode = view.value;
    const label = choices.get(view.value);
    status.textContent = '지도 불러오는 중';
    try {
      const mode = view.value;
      const r = await fetchModeResponse(mode);
      if (!r.ok) throw Error('map unavailable');
      if (mode === 'model3d' || mode === 'building3d' || mode === 'complex3d') {
        const [scene, renderer] = await Promise.all([r.json(), import('./floorplan-3d.js')]);
        if (version !== id) return;
        modelHost.hidden = false;
        disposeModel = renderer.mountFloorplan3D(modelHost, scene);
        if (mode === 'complex3d') {
          status.textContent = `${scene.label} · 호실/통로 클릭 가능 · 조회 전용`;
        } else if (mode === 'building3d') {
          status.textContent = `${scene.label} (${scene.floors?.length || 0}개 층) · 층별 표시/숨김 · 추정 층고 · 조회 전용`;
        } else {
          const basis = {drawing: '도면 기반', slam: 'SLAM 관측 부분', synthetic: '합성 예시'}[scene.basis] || '도면 기반';
          const elev = typeof scene.elevation_z_m === 'number' ? ` · 기준 Z ${scene.elevation_z_m.toFixed(1)} m` : '';
          status.textContent = `${scene.label} · ${basis}${elev} · 높이 추정 ${scene.height_m} m · 조회 전용`;
        }
        return;
      }
      const url = URL.createObjectURL(await r.blob());
      let loaded;
      try {
        loaded = new Image();
        loaded.src = url;
        await loaded.decode();
      } finally {
        URL.revokeObjectURL(url);
      }
      if (version !== id) return;
      image = loaded;
      canvas.width = loaded.naturalWidth;
      canvas.height = loaded.naturalHeight;
      canvas.hidden = false;
      status.textContent = label + (view.value === 'display' && meta.display === 'floorplan'
        ? (meta.alignment ? ' · 좌표 정합 확인 · 주행 상태는 운용 화면에서 확인' : ' · 좌표 미정합 · 주행 가능 구역 미확인')
        : ' · 주행 가능 구역은 현행 지도 검증 및 목표 검사 기준 적용');
      draw();
    } catch (_) {
      if (version === id) {
        hideModel();
        status.textContent = '이 보기를 열 수 없습니다. 다른 지도를 선택하세요.';
      }
    }
  }

  view.addEventListener('change', () => { lastMode = view.value; renderTabs(); load(); });
  return {
    async select(id, force = false, preferMode = null) {
      if (preferMode) pendingMode = preferMode;
      if (floor === id && !force && meta) {
        const target = pendingMode;
        pendingMode = null;
        if (target && choices.has(target) && view.value !== target) {
          view.value = target;
          lastMode = target;
          renderTabs();
          await load();
        }
        return;
      }
      floor = id;
      const ticket = ++version;
      const is3D = m => m === 'model3d' || m === 'building3d' || m === 'complex3d';
      const curMode = view.value || lastMode;
      const prevMode = pendingMode || (is3D(curMode) ? curMode : null);
      hideModel();
      image = null;
      meta = null;
      choices.clear();
      view.replaceChildren();
      view.disabled = true;
      canvas.hidden = true;
      rooms.textContent = '';
      status.textContent = '등록된 표시용 지도가 없습니다.';
      renderTabs();
      if (!id) return;
      try {
        const r = await request(id, '');
        if (!r.ok) return;
        const data = await r.json();
        if (ticket !== version) return;
        const finalPrefer = pendingMode || prevMode;
        pendingMode = null;
        meta = data;
        if (meta.display === 'floorplan') choices.set('display', '2D 건물 평면도');
        if (meta.display === 'slam') choices.set('display', 'SLAM 표시용 지도');
        if (meta.model3d) choices.set('model3d', '3D 현재 층 보기');
        if (meta.building3d) choices.set('building3d', '3D 건물 전체 층 보기');
        if (meta.complex3d) choices.set('complex3d', '3D 통합 단지 보기');
        for (const m of meta.maps) {
          choices.set('slam/' + encodeURIComponent(m.map_version_id), `원본 SLAM · ${m.label} · ${m.verification_status}`);
        }
        for (const [value, label] of choices) view.add(new Option(label, value));
        view.disabled = choices.size < 2;
        if (finalPrefer && choices.has(finalPrefer)) view.value = finalPrefer;
        else if (choices.has('model3d') && !choices.has('display')) view.value = 'model3d';
        if (meta.rooms.length) rooms.textContent = '도면 표기 · 현황 확인 필요 · ' + meta.rooms.join(' · ');
        renderTabs();
        await load();
      } catch (_) {
        if (ticket === version) status.textContent = '지도 정보를 불러올 수 없습니다.';
      }
    },
    setOverlay(value) {
      overlay = value;
      if (image && meta?.alignment) draw();
    },
  };
};
