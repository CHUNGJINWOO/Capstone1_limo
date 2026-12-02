import {
  AmbientLight, BoxGeometry, Color, DirectionalLight, EdgesGeometry, Group, LineBasicMaterial,
  LineSegments, Mesh, MeshStandardMaterial, OrbitControls, OrthographicCamera, Scene,
  Vector3, WebGLRenderer,
} from './vendor/three-display.js';

const KIND_COLORS = {
  room: '#fcfbf7',
  lab_highlight: '#d6f2e2',
  atrium: '#f3ebd7',
  restroom: '#dbeafe',
  lobby: '#e3f0e5',
  stair: '#e9d8ba',
  void: '#cbd5e1',
};

function toWorld(x, z, pose) {
  if (!pose) return [x, z];
  const rad = ((pose.yaw_deg || 0) * Math.PI) / 180;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  const wx = x * c + z * s + (pose.offset_x_m || 0);
  const wz = -x * s + z * c + (pose.offset_z_m || 0);
  return [wx, wz];
}

function makeRayIntersectsAABB(ro, rd, b) {
  let tmin = -Infinity;
  let tmax = Infinity;
  for (const [o, d, b0, b1] of [
    [ro.x, rd.x, b.minX, b.maxX],
    [ro.y, rd.y, b.minY, b.maxY],
    [ro.z, rd.z, b.minZ, b.maxZ],
  ]) {
    if (Math.abs(d) < 1e-8) {
      if (o < b0 || o > b1) return null;
    } else {
      let t1 = (b0 - o) / d;
      let t2 = (b1 - o) / d;
      if (t1 > t2) [t1, t2] = [t2, t1];
      tmin = Math.max(tmin, t1);
      tmax = Math.min(tmax, t2);
      if (tmin > tmax) return null;
    }
  }
  return tmin;
}

export function mountFloorplan3D(host, model) {
  const mode = model.mode || 'floor';
  const scene = new Scene();
  scene.background = new Color('#e8eff5');
  const camera = new OrthographicCamera(-5, 5, 5, -5, 0.05, 5000);
  const renderer = new WebGLRenderer({antialias: true, alpha: false});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.75));
  renderer.domElement.setAttribute('aria-label', (model.label || '3D 건물') + ' 3D 지도');
  renderer.domElement.setAttribute('role', 'img');

  const wrapper = document.createElement('div');
  wrapper.className = 'floorplan-3d-shell';

  const topBar = document.createElement('div');
  topBar.className = 'floorplan-3d-topbar';

  const viewport = document.createElement('div');
  viewport.className = 'floorplan-3d-viewport';
  const labelLayer = document.createElement('div');
  labelLayer.className = 'floorplan-3d-labels';
  const infoCard = document.createElement('div');
  infoCard.className = 'floorplan-3d-info';
  infoCard.hidden = true;
  viewport.append(renderer.domElement, labelLayer, infoCard);

  const actions = document.createElement('div');
  actions.className = 'floorplan-3d-buttons';
  wrapper.append(topBar, viewport, actions);

  const world = new Group();
  scene.add(world);

  // Shared materials (reused & disposed cleanly)
  const mats = new Map();
  const mat = (key, props) => {
    if (!mats.has(key)) mats.set(key, new MeshStandardMaterial(props));
    return mats.get(key);
  };
  const edgeMat = new LineBasicMaterial({color: '#465c72', transparent: true, opacity: .48});
  const glassEdgeMat = new LineBasicMaterial({color: '#0f766e', transparent: true, opacity: .75});
  const highlightMat = new MeshStandardMaterial({
    color: '#f59e0b', transparent: true, opacity: .45, roughness: .4,
  });

  function addBox(parent, length, height, width, x, y, z, angle, material, withEdges = true, edgeStyle = edgeMat) {
    if (length <= 0.01 || height <= 0.005 || width <= 0.01) return null;
    const geometry = new BoxGeometry(length, height, width);
    const mesh = new Mesh(geometry, material);
    mesh.position.set(x, y, z);
    mesh.rotation.y = angle;
    if (withEdges) mesh.add(new LineSegments(new EdgesGeometry(geometry), edgeStyle));
    parent.add(mesh);
    return mesh;
  }

  // Track floor entries, label anchors, pickables, bridges, ceiling meshes
  const floorEntries = [];
  const labelItems = [];
  const pickables = [];
  const ceilingMeshes = [];
  const bridgeGroups = [];
  const buildingGroups = new Map();

  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity, maxZ = -Infinity;
  function expandBounds(wx, wy, wz) {
    minX = Math.min(minX, wx); maxX = Math.max(maxX, wx);
    minY = Math.min(minY, wy); maxY = Math.max(maxY, wy);
    minZ = Math.min(minZ, wz); maxZ = Math.max(maxZ, wz);
  }

  function buildFloorGroup(f, parentGroup, buildingMeta, bPose, floorIndex) {
    const fg = new Group();
    const baseY = typeof f.elevation_z_m === 'number' ? f.elevation_z_m : 0;
    fg.position.y = baseY;
    parentGroup.add(fg);

    const wallH = f.height_m || 2.7;
    const [fx0, fz0, fx1, fz1] = f.floor;
    for (const [cx, cz] of [[fx0, fz0], [fx1, fz1]]) {
      const [wx, wz] = toWorld(cx, cz, bPose);
      expandBounds(wx, baseY, wz);
      expandBounds(wx, baseY + wallH, wz);
    }

    // Floor base slab
    const floorMat = mat('floor_' + (f.basis || 'drawing'), {
      color: f.basis === 'slam' ? '#b0c7da' : '#dce3eb', roughness: .92,
    });
    addBox(fg, fx1 - fx0, .08, fz1 - fz0, (fx0 + fx1) / 2, -.04, (fz0 + fz1) / 2, 0, floorMat, true);

    // Corridors
    const corrMat = mat('corridor', {color: '#cfdbe8', roughness: .9});
    for (const [cx0, cz0, cx1, cz1] of (f.corridors || [])) {
      addBox(fg, cx1 - cx0, .03, cz1 - cz0, (cx0 + cx1) / 2, .015, (cz0 + cz1) / 2, 0, corrMat, false);
    }

    // Rooms & clickable pickables
    const isConn = buildingMeta?.connection_floor_id && f.floor_id === buildingMeta.connection_floor_id;
    for (const r of (f.rooms || [])) {
      const [rx0, rz0, rx1, rz1] = r.rect;
      const rw = rx1 - rx0, rd = rz1 - rz0;
      const kind = r.kind || 'room';
      if (kind !== 'void') {
        const rMat = mat('room_' + kind, {color: KIND_COLORS[kind] || KIND_COLORS.room, roughness: .88});
        addBox(fg, Math.max(.1, rw - .06), .035, Math.max(.1, rd - .06), (rx0 + rx1) / 2, .02, (rz0 + rz1) / 2, 0, rMat, false);
      }
      const p0 = toWorld(rx0, rz0, bPose);
      const p1 = toWorld(rx1, rz1, bPose);
      const item = {
        id: r.id || (f.floor_id + '_' + r.name),
        name: r.name,
        kind,
        buildingId: buildingMeta?.building_id || f.building_id || '',
        buildingName: buildingMeta?.name || '',
        floorId: f.floor_id || '',
        levelName: f.level_name || '',
        elevationZ: baseY,
        floorToFloor: f.floor_to_floor_m || 3.4,
        status: f.verification_status || '',
        sources: f.sources || [],
        isConn,
        floorEntryIndex: floorEntries.length,
        localCenter: [(rx0 + rx1) / 2, (rz0 + rz1) / 2],
        localSize: [rw, rd],
        pose: bPose,
        worldBox: {
          minX: Math.min(p0[0], p1[0]), maxX: Math.max(p0[0], p1[0]),
          minZ: Math.min(p0[1], p1[1]), maxZ: Math.max(p0[1], p1[1]),
          localH: Math.min(wallH, 1.4),
        },
        highlightTarget: fg,
        localRect: [rx0, rz0, rx1, rz1],
      };
      pickables.push(item);
      if (rw >= 2.2 && rd >= 2.2 && !/^B1-\d+$/.test(r.name)) {
        labelItems.push({
          text: r.name,
          item,
          priority: kind === 'lab_highlight' ? 3 : (kind === 'atrium' || isConn ? 2 : 1),
          el: null,
        });
      }
    }

    // Stepped Stairs
    const stairMat = mat('stair', {color: '#d8c29d', roughness: .84});
    for (const s of (f.stairs || [])) {
      const [sx0, sz0, sx1, sz1] = s.rect;
      const sw = sx1 - sx0, sd = sz1 - sz0;
      const steps = 6;
      const alongZ = sd >= sw;
      for (let i = 0; i < steps; i++) {
        const sh = ((i + 1) / steps) * Math.min(wallH * .88, 2.5);
        if (alongZ) {
          const dz = sd / steps;
          addBox(fg, sw - .08, sh, dz - .02, (sx0 + sx1) / 2, sh / 2, sz0 + (i + .5) * dz, 0, stairMat, true);
        } else {
          const dx = sw / steps;
          addBox(fg, dx - .02, sh, sd - .08, sx0 + (i + .5) * dx, sh / 2, (sz0 + sz1) / 2, 0, stairMat, true);
        }
      }
      labelItems.push({
        text: '계단', priority: 0, el: null,
        item: {
          name: s.name || '계단', kind: 'stair', buildingName: buildingMeta?.name || '',
          floorId: f.floor_id || '', levelName: f.level_name || '', elevationZ: baseY,
          status: f.verification_status || '', sources: f.sources || [],
          floorEntryIndex: floorEntries.length, pose: bPose,
          localCenter: [(sx0 + sx1) / 2, (sz0 + sz1) / 2],
        },
      });
    }

    // Elevators
    const evMat = mat('elevator', {color: '#93a8be', roughness: .55, metalness: .15});
    for (const ev of (f.elevators || [])) {
      const [ex0, ez0, ex1, ez1] = ev.rect;
      addBox(fg, (ex1 - ex0) * .72, wallH * .95, (ez1 - ez0) * .72, (ex0 + ex1) / 2, (wallH * .95) / 2, (ez0 + ez1) / 2, 0, evMat, true);
      labelItems.push({
        text: 'E/V', priority: 1, el: null,
        item: {
          name: ev.name || '승강기(E/V)', kind: 'elevator', buildingName: buildingMeta?.name || '',
          floorId: f.floor_id || '', levelName: f.level_name || '', elevationZ: baseY,
          status: f.verification_status || '', sources: f.sources || [],
          floorEntryIndex: floorEntries.length, pose: bPose,
          localCenter: [(ex0 + ex1) / 2, (ez0 + ez1) / 2],
        },
      });
    }

    // Doors / Threshold accents
    for (const d of (f.doors || [])) {
      const [ax, az, bx, bz, dkind] = d;
      const dx = bx - ax, dz = bz - az;
      const len = Math.hypot(dx, dz);
      if (len < 0.05) continue;
      const dColor = dkind === 'bridge_door' ? '#0d9488' : (dkind === 'entrance' ? '#2563eb' : '#d4a373');
      const dMat = mat('door_' + dkind, {color: dColor, roughness: .75});
      addBox(fg, len, .09, .18, (ax + bx) / 2, .045, (az + bz) / 2, -Math.atan2(dz, dx), dMat, false);
    }

    // Optional interior furniture
    for (const fur of (f.furniture || [])) {
      const [ux0, uz0, ux1, uz1] = fur.rect;
      const fy0 = fur.z0 || 0;
      const fh = fur.h || 0.75;
      const isGlass = fur.kind === 'glass_booth';
      const fMat = mat('fur_' + fur.color + '_' + isGlass, {
        color: fur.color || '#cbd5e1',
        roughness: isGlass ? .25 : .78,
        transparent: isGlass,
        opacity: isGlass ? .55 : 1.0,
      });
      addBox(fg, ux1 - ux0, fh, uz1 - uz0, (ux0 + ux1) / 2, fy0 + fh / 2, (uz0 + uz1) / 2, 0, fMat, true, isGlass ? glassEdgeMat : edgeMat);
    }

    // Walls (bright clean plaster look, slightly highlighted if connection floor in stack)
    const wallMat = isConn && mode !== 'floor'
      ? mat('wall_conn', {color: '#f0fdf9', roughness: .82})
      : mat('wall_std', {color: '#f6f4ef', roughness: .85});
    const wallThick = mode === 'complex' ? .16 : .12;
    for (const [ax, az, bx, bz] of (f.walls || [])) {
      const dx = bx - ax, dz = bz - az;
      const len = Math.hypot(dx, dz);
      if (len < 0.03) continue;
      addBox(fg, len, wallH, wallThick, (ax + bx) / 2, wallH / 2, (az + bz) / 2, -Math.atan2(dz, dx), wallMat, true);
    }

    // Optional ceiling/roof frame (hidden by default for crisp interior visibility)
    const ceilMat = mat('ceiling_wire', {color: '#e2e8f0', transparent: true, opacity: .28, roughness: .9});
    const cMesh = addBox(fg, fx1 - fx0, .05, fz1 - fz0, (fx0 + fx1) / 2, wallH + .03, (fz0 + fz1) / 2, 0, ceilMat, true);
    if (cMesh) {
      cMesh.visible = false;
      ceilingMeshes.push(cMesh);
    }

    floorEntries.push({
      floor: f,
      buildingId: buildingMeta?.building_id || f.building_id || 'b',
      buildingCode: buildingMeta?.code || '',
      group: fg,
      baseY,
      indexInBuilding: floorIndex,
      visible: true,
      isConn: Boolean(isConn),
    });
  }

  // Populate scene based on payload mode
  if (mode === 'complex') {
    for (const b of (model.buildings || [])) {
      const bg = new Group();
      const pose = b.campus_pose || {offset_x_m: 0, offset_z_m: 0, yaw_deg: 0};
      bg.position.set(pose.offset_x_m || 0, 0, pose.offset_z_m || 0);
      bg.rotation.y = ((pose.yaw_deg || 0) * Math.PI) / 180;
      world.add(bg);
      buildingGroups.set(b.building_id, bg);
      (b.floors || []).forEach((f, idx) => buildFloorGroup(f, bg, b, pose, idx));
    }
  } else if (mode === 'building') {
    const bg = new Group();
    world.add(bg);
    buildingGroups.set(model.building_id || 'b', bg);
    const bMeta = {building_id: model.building_id, name: model.building_name, code: model.building_code, connection_floor_id: model.connection_floor_id};
    (model.floors || []).forEach((f, idx) => buildFloorGroup(f, bg, bMeta, null, idx));
  } else {
    const bg = new Group();
    world.add(bg);
    const bMeta = {building_id: model.building_id || '', name: model.label, code: (model.building_id || '').toUpperCase()};
    buildFloorGroup(model, bg, bMeta, null, 0);
  }

  // Render inter-building bridges in complex / building modes
  const poseByBuilding = new Map();
  if (mode === 'complex') {
    for (const b of (model.buildings || [])) poseByBuilding.set(b.building_id, b.campus_pose);
  }
  const bridgeSlabMat = mat('bridge_slab', {color: '#99f6e4', roughness: .6});
  const bridgeGlassMat = mat('bridge_glass', {color: '#2dd4bf', transparent: true, opacity: .38, roughness: .25});
  for (const conn of (model.connections || [])) {
    if (mode === 'complex' && poseByBuilding.has(conn.from_building) && poseByBuilding.has(conn.to_building)) {
      const [fx, fz] = toWorld(conn.from_local[0], conn.from_local[1], poseByBuilding.get(conn.from_building));
      const [tx, tz] = toWorld(conn.to_local[0], conn.to_local[1], poseByBuilding.get(conn.to_building));
      const dx = tx - fx, dz = tz - fz;
      const len = Math.hypot(dx, dz);
      const ang = -Math.atan2(dz, dx);
      const bGrp = new Group();
      bGrp.position.set((fx + tx) / 2, conn.elevation_z_m, (fz + tz) / 2);
      bGrp.rotation.y = ang;
      addBox(bGrp, len, .14, conn.width_m || 2.8, 0, -.05, 0, 0, bridgeSlabMat, true, glassEdgeMat);
      addBox(bGrp, len, conn.height_m || 2.7, .12, 0, (conn.height_m || 2.7) / 2, -(conn.width_m || 2.8) / 2, 0, bridgeGlassMat, true, glassEdgeMat);
      addBox(bGrp, len, conn.height_m || 2.7, .12, 0, (conn.height_m || 2.7) / 2, (conn.width_m || 2.8) / 2, 0, bridgeGlassMat, true, glassEdgeMat);
      world.add(bGrp);
      bridgeGroups.push({conn, group: bGrp, baseY: conn.elevation_z_m});
      labelItems.push({
        text: '⇄ ' + conn.label.replace(' 연결통로', ''),
        priority: 4,
        el: null,
        item: {
          name: conn.label,
          kind: 'bridge',
          buildingName: '건물 간 연결 통로 (표시용 추정)',
          floorId: `${conn.from_floor} ↔ ${conn.to_floor}`,
          levelName: `기준 높이 Z=${conn.elevation_z_m}m`,
          elevationZ: conn.elevation_z_m,
          status: 'estimated_visual',
          sources: conn.sources || [],
          fixedWorld: [(fx + tx) / 2, conn.elevation_z_m + 1.5, (fz + tz) / 2],
        },
      });
    }
  }

  // Fallback safe bounds
  if (!Number.isFinite(minX)) {
    [minX, minZ, maxX, maxZ] = model.floor || [0, 0, 10, 10];
    minY = 0; maxY = model.height_m || 3;
  }
  const center = new Vector3((minX + maxX) / 2, (minY + maxY) * 0.42, (minZ + maxZ) / 2);
  const extent = Math.max(maxX - minX, maxZ - minZ, (maxY - minY) * 1.4, 8);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enablePan = true;
  controls.enableDamping = true;
  controls.dampingFactor = .12;
  controls.maxPolarAngle = Math.PI * .48;
  controls.minZoom = .38;
  controls.maxZoom = 8;
  controls.target.copy(center);
  camera.position.copy(center).add(new Vector3(extent * .75, extent * .92, extent * .95));
  controls.update();
  controls.saveState();

  scene.add(new AmbientLight('#edf4fc', 2.05));
  const sun = new DirectionalLight('#fff4e6', 2.15);
  sun.position.set(center.x - extent, extent * 2.2, center.z + extent * .9);
  scene.add(sun);
  const fillLight = new DirectionalLight('#dbeafe', 0.75);
  fillLight.position.set(center.x + extent, extent * 1.4, center.z - extent);
  scene.add(fillLight);

  // Selection highlight mesh
  let highlightMesh = null;
  function clearSelection() {
    if (highlightMesh) {
      highlightMesh.parent?.remove(highlightMesh);
      highlightMesh.geometry?.dispose();
      highlightMesh = null;
    }
    infoCard.hidden = true;
  }

  function selectItem(item) {
    clearSelection();
    if (item.highlightTarget && item.localRect) {
      const [rx0, rz0, rx1, rz1] = item.localRect;
      const g = new BoxGeometry(Math.max(.2, rx1 - rx0), .45, Math.max(.2, rz1 - rz0));
      highlightMesh = new Mesh(g, highlightMat);
      highlightMesh.position.set((rx0 + rx1) / 2, .25, (rz0 + rz1) / 2);
      item.highlightTarget.add(highlightMesh);
    }
    const statusMap = {
      verified_with_evac_photo: '피난안내도 현장 확인',
      verified_partial_photo_and_pdf: '현장 사진 + 석면지도 대조 (일부 추정)',
      pdf_only_unconfirmed_current: '석면지도 PDF 기반 (현장 현황 미확인)',
      estimated_visual: '표시용 추정 연결 (Open-RMF 주행 미등록)',
    };
    const statusText = statusMap[item.status] || '표시용 모델';
    const srcText = (item.sources || []).slice(0, 2).join(', ');
    infoCard.innerHTML = '';
    const title = document.createElement('strong');
    title.textContent = item.name;
    const metaLine = document.createElement('span');
    metaLine.textContent = ` · ${item.buildingName || item.buildingId.toUpperCase()} ${item.levelName} (Z=${Number(item.elevationZ || 0).toFixed(1)}m)`;
    const stLine = document.createElement('div');
    stLine.className = 'floorplan-3d-info-sub';
    stLine.textContent = statusText + (srcText ? ' · 출처: ' + srcText : '');
    const closeBtn = document.createElement('button');
    closeBtn.type = 'button';
    closeBtn.className = 'floorplan-3d-info-close';
    closeBtn.setAttribute('aria-label', '정보 닫기');
    closeBtn.textContent = '×';
    closeBtn.addEventListener('click', () => { clearSelection(); render(); });
    infoCard.append(title, metaLine, closeBtn, stLine);
    infoCard.hidden = false;
    render();
  }

  // Labels & explode state
  let showLabels = mode === 'floor';
  let explodeFactor = 0;

  function applyStackOffsets() {
    for (const fe of floorEntries) {
      const tier = fe.baseY / 3.4;
      fe.group.position.y = fe.baseY + tier * explodeFactor * 2.8;
      fe.group.visible = fe.visible;
    }
    for (const bg of bridgeGroups) {
      const tier = bg.baseY / 3.4;
      bg.group.position.y = bg.baseY + tier * explodeFactor * 2.8;
      bg.group.visible = floorEntries.some(e => e.visible && e.isConn);
    }
  }

  function updateLabels() {
    const w = viewport.clientWidth, h = viewport.clientHeight;
    if (!w || !h) return;
    labelLayer.replaceChildren();
    if (!showLabels) return;
    const candidates = [];
    const projVec = new Vector3();
    for (const lbl of labelItems) {
      const it = lbl.item;
      let wx, wy, wz;
      if (it.fixedWorld) {
        [wx, wy, wz] = it.fixedWorld;
        if (explodeFactor) wy += ((it.elevationZ || 0) / 3.4) * explodeFactor * 2.8;
      } else {
        const fe = floorEntries[it.floorEntryIndex];
        if (!fe || !fe.visible || !fe.group.parent?.visible) continue;
        [wx, wz] = toWorld(it.localCenter[0], it.localCenter[1], it.pose);
        wy = fe.group.position.y + .45;
      }
      projVec.set(wx, wy, wz).project(camera);
      if (projVec.z < -1 || projVec.z > 1) continue;
      const sx = (projVec.x * .5 + .5) * w;
      const sy = (-projVec.y * .5 + .5) * h;
      if (sx < 24 || sx > w - 24 || sy < 24 || sy > h - 24) continue;
      candidates.push({lbl, sx, sy});
    }
    candidates.sort((a, b) => b.lbl.priority - a.lbl.priority);
    const placed = [];
    const maxLabels = mode === 'floor' ? 42 : 24;
    for (const c of candidates) {
      if (placed.length >= maxLabels) break;
      const bw = Math.min(115, c.lbl.text.length * 9 + 18);
      const bh = 22;
      if (placed.some(p => Math.abs(p.x - c.sx) < (p.w + bw) * .48 && Math.abs(p.y - c.sy) < (p.h + bh) * .62)) {
        continue;
      }
      placed.push({x: c.sx, y: c.sy, w: bw, h: bh});
      const pill = document.createElement('button');
      pill.type = 'button';
      pill.className = 'floorplan-3d-pill' + (c.lbl.item.kind === 'bridge' ? ' bridge' : (c.lbl.item.kind === 'lab_highlight' ? ' highlight' : ''));
      pill.style.left = c.sx.toFixed(1) + 'px';
      pill.style.top = c.sy.toFixed(1) + 'px';
      pill.textContent = c.lbl.text;
      pill.addEventListener('click', ev => { ev.stopPropagation(); selectItem(c.lbl.item); });
      labelLayer.append(pill);
    }
  }

  let labelRaf = 0;
  function render() {
    renderer.render(scene, camera);
    if (!labelRaf) {
      labelRaf = requestAnimationFrame(() => {
        labelRaf = 0;
        updateLabels();
      });
    }
  }

  // Click / Tap picking via orthographic unproject
  let downPos = null;
  renderer.domElement.addEventListener('pointerdown', ev => {
    downPos = [ev.clientX, ev.clientY];
  });
  renderer.domElement.addEventListener('pointerup', ev => {
    if (!downPos) return;
    const dist = Math.hypot(ev.clientX - downPos[0], ev.clientY - downPos[1]);
    downPos = null;
    if (dist > 6) return;
    const rect = renderer.domElement.getBoundingClientRect();
    const nx = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    const ny = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
    const pNear = new Vector3(nx, ny, -1).unproject(camera);
    const pFar = new Vector3(nx, ny, 1).unproject(camera);
    const dir = pFar.clone().sub(pNear).normalize();
    let bestT = Infinity, bestItem = null;
    for (const item of pickables) {
      const fe = floorEntries[item.floorEntryIndex];
      if (!fe || !fe.visible || !fe.group.parent?.visible) continue;
      const yBase = fe.group.position.y;
      const t = makeRayIntersectsAABB(pNear, dir, {
        minX: item.worldBox.minX, maxX: item.worldBox.maxX,
        minY: yBase, maxY: yBase + item.worldBox.localH,
        minZ: item.worldBox.minZ, maxZ: item.worldBox.maxZ,
      });
      if (t !== null && t < bestT) {
        bestT = t;
        bestItem = item;
      }
    }
    if (bestItem) selectItem(bestItem);
  });

  // Top bar: building filters (complex), floor show/hide toggles, explode, labels, roof
  if (mode === 'complex' && buildingGroups.size > 1) {
    const bWrap = document.createElement('div');
    bWrap.className = 'floorplan-3d-chips';
    for (const b of (model.buildings || [])) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'chip active';
      btn.setAttribute('aria-pressed', 'true');
      btn.textContent = `${b.code} (${b.floors.length}개층)`;
      btn.addEventListener('click', () => {
        const bg = buildingGroups.get(b.building_id);
        if (!bg) return;
        bg.visible = !bg.visible;
        btn.classList.toggle('active', bg.visible);
        btn.setAttribute('aria-pressed', String(bg.visible));
        render();
      });
      bWrap.append(btn);
    }
    topBar.append(bWrap);
  }

  if (floorEntries.length > 1) {
    const fWrap = document.createElement('div');
    fWrap.className = 'floorplan-3d-chips';
    const mkQuick = (text, fn) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'chip';
      btn.textContent = text;
      btn.addEventListener('click', fn);
      return btn;
    };
    fWrap.append(mkQuick('전 층 표시', () => {
      for (const fe of floorEntries) {
        fe.visible = true;
        fe.btn?.classList.add('active');
        fe.btn?.setAttribute('aria-pressed', 'true');
      }
      applyStackOffsets();
      render();
    }));
    if (mode === 'complex' && floorEntries.some(fe => fe.isConn)) {
      fWrap.append(mkQuick('연결층만 표시', () => {
        for (const fe of floorEntries) {
          fe.visible = fe.isConn;
          fe.btn?.classList.toggle('active', fe.visible);
          fe.btn?.setAttribute('aria-pressed', String(fe.visible));
        }
        applyStackOffsets();
        render();
      }));
    }
    // Deduplicate floor pills cleanly by building+level
    for (const fe of floorEntries) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'chip active' + (fe.isConn ? ' conn' : '');
      btn.setAttribute('aria-pressed', 'true');
      const prefix = mode === 'complex' ? fe.buildingCode + ' ' : '';
      btn.textContent = prefix + (fe.floor.level_name || '') + (fe.isConn ? ' ★' : '');
      btn.addEventListener('click', () => {
        fe.visible = !fe.visible;
        btn.classList.toggle('active', fe.visible);
        btn.setAttribute('aria-pressed', String(fe.visible));
        applyStackOffsets();
        render();
      });
      fe.btn = btn;
      fWrap.append(btn);
    }
    topBar.append(fWrap);
  }

  const optWrap = document.createElement('div');
  optWrap.className = 'floorplan-3d-chips';
  const lblBtn = document.createElement('button');
  lblBtn.type = 'button';
  lblBtn.className = 'chip' + (showLabels ? ' active' : '');
  lblBtn.setAttribute('aria-pressed', String(showLabels));
  lblBtn.textContent = '호실 라벨';
  lblBtn.addEventListener('click', () => {
    showLabels = !showLabels;
    lblBtn.classList.toggle('active', showLabels);
    lblBtn.setAttribute('aria-pressed', String(showLabels));
    render();
  });
  optWrap.append(lblBtn);

  if (floorEntries.length > 1) {
    const expBtn = document.createElement('button');
    expBtn.type = 'button';
    expBtn.className = 'chip';
    expBtn.setAttribute('aria-pressed', 'false');
    expBtn.textContent = '층 간격 펼치기';
    expBtn.addEventListener('click', () => {
      explodeFactor = explodeFactor ? 0 : 1;
      expBtn.classList.toggle('active', Boolean(explodeFactor));
      expBtn.setAttribute('aria-pressed', String(Boolean(explodeFactor)));
      applyStackOffsets();
      render();
    });
    optWrap.append(expBtn);
  }

  const roofBtn = document.createElement('button');
  roofBtn.type = 'button';
  roofBtn.className = 'chip';
  roofBtn.setAttribute('aria-pressed', 'false');
  roofBtn.textContent = '천장 프레임';
  roofBtn.addEventListener('click', () => {
    const nxt = !(ceilingMeshes[0]?.visible);
    for (const cm of ceilingMeshes) cm.visible = nxt;
    roofBtn.classList.toggle('active', nxt);
    roofBtn.setAttribute('aria-pressed', String(nxt));
    render();
  });
  optWrap.append(roofBtn);
  topBar.append(optWrap);

  // Camera action buttons
  function move(angle) {
    const offset = camera.position.clone().sub(controls.target);
    offset.applyAxisAngle(new Vector3(0, 1, 0), angle);
    camera.position.copy(controls.target).add(offset);
    controls.update();
    render();
  }
  function zoom(factor) {
    camera.zoom = Math.max(controls.minZoom, Math.min(controls.maxZoom, camera.zoom * factor));
    camera.updateProjectionMatrix();
    render();
  }
  function topView() {
    controls.target.copy(center);
    camera.position.copy(center).add(new Vector3(0, extent * 1.6, 0.01));
    controls.update();
    render();
  }
  for (const [label, act] of [
    ['왼쪽 회전', () => move(.30)],
    ['오른쪽 회전', () => move(-.30)],
    ['위 시점', topView],
    ['확대', () => zoom(1.25)],
    ['축소', () => zoom(.8)],
    ['초기 시점', () => { controls.reset(); render(); }],
  ]) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = label;
    b.addEventListener('click', act);
    actions.append(b);
  }

  host.replaceChildren(wrapper);
  function resize() {
    const width = viewport.clientWidth, height = viewport.clientHeight;
    if (!width || !height) return;
    const halfHeight = extent * .60 * Math.max(1, height / width);
    const halfWidth = halfHeight * width / height;
    Object.assign(camera, {left: -halfWidth, right: halfWidth, top: halfHeight, bottom: -halfHeight});
    camera.updateProjectionMatrix();
    renderer.setSize(width, height);
    render();
  }
  const observer = new ResizeObserver(resize);
  observer.observe(viewport);
  controls.addEventListener('change', render);
  resize();

  return () => {
    if (labelRaf) cancelAnimationFrame(labelRaf);
    observer.disconnect();
    controls.dispose();
    world.traverse(o => o.geometry?.dispose());
    for (const m of mats.values()) m.dispose();
    edgeMat.dispose();
    glassEdgeMat.dispose();
    highlightMat.dispose();
    renderer.dispose();
  };
}
