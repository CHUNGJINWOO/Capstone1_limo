'use strict';

window.FloorplanPanel = function (panel, request) {
  const view = panel.querySelector('select');
  const status = panel.querySelector('[role=status]');
  const rooms = panel.querySelector('.floorplan-rooms');
  const canvas = panel.querySelector('canvas');
  const ctx = canvas.getContext('2d');
  const choices = new Map();
  let floor = '', version = 0, image, meta, overlay = null;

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

  async function load() {
    const id = ++version;
    image = null;
    canvas.hidden = true;
    if (!floor || !choices.has(view.value)) return;
    const label = choices.get(view.value);
    status.textContent = '지도 불러오는 중';
    try {
      const r = await request(floor, view.value);
      if (!r.ok) throw Error('map unavailable');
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
      if (version === id) status.textContent = '지도 이미지를 불러올 수 없습니다.';
    }
  }

  view.addEventListener('change', load);
  return {
    async select(id, force = false) {
      if (floor === id && !force) return;
      floor = id;
      const ticket = ++version;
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
        meta = data;
        if (meta.display === 'floorplan') choices.set('display', '건물 평면도');
        if (meta.display === 'slam') choices.set('display', 'SLAM 표시용 지도');
        for (const m of meta.maps) {
          choices.set('slam/' + encodeURIComponent(m.map_version_id), `원본 SLAM · ${m.label} · ${m.verification_status}`);
        }
        for (const [value, label] of choices) view.add(new Option(label, value));
        view.disabled = choices.size < 2;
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
