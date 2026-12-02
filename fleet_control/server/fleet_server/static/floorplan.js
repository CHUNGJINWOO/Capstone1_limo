'use strict';

window.FloorplanPanel = function (panel, request) {
  const view = panel.querySelector('select');
  const status = panel.querySelector('[role=status]');
  const rooms = panel.querySelector('.floorplan-rooms');
  const canvas = panel.querySelector('canvas');
  const ctx = canvas.getContext('2d');
  const modelHost = document.createElement('div');
  modelHost.hidden = true;
  canvas.after(modelHost);
  let disposeModel;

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

  view.addEventListener('change', () => { lastMode = view.value; load(); });
  return {
    async select(id, force = false, preferMode = null) {
      if (preferMode) pendingMode = preferMode;
      if (floor === id && !force && meta) {
        const target = pendingMode;
        pendingMode = null;
        if (target && choices.has(target) && view.value !== target) {
          view.value = target;
          lastMode = target;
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
