'use strict';

window.CampusMap = function (mount, request, lookup, onEnter, onOpen) {
  mount.innerHTML = `
    <div class="campus-toolbar">
      <button type="button" class="campus-toggle" aria-expanded="false">캠퍼스 전체 지도</button>
    </div>
    <section class="campus-content" hidden aria-label="캠퍼스 전체 지도">
      <div class="campus-toolbar campus-tools">
        <label>보기 <select class="campus-mode"><option value="layout">건물 배치</option></select></label>
        <button type="button" class="campus-zoom-in" aria-label="캠퍼스 지도 확대">+</button>
        <button type="button" class="campus-zoom-out" aria-label="캠퍼스 지도 축소">−</button>
        <button type="button" class="campus-reset">전체 맞춤</button>
      </div>
      <div class="campus-scroll" tabindex="0" aria-label="캠퍼스 지도 위치 이동"></div>
      <div class="campus-selection">
        <p class="campus-status" role="status"></p>
        <button type="button" hidden class="campus-enter">실내 지도 보기</button>
        <button type="button" hidden class="campus-enter-3d">전체 3D 건물</button>
        <button type="button" hidden class="campus-enter-complex">통합 3D 건물</button>
      </div>
      <details class="campus-directory"><summary>건물·시설 목록</summary><div></div></details>
    </section>`;

  const el = selector => mount.querySelector(selector);
  const toggle = el('.campus-toggle');
  const content = el('.campus-content');
  const mode = el('.campus-mode');
  const viewport = el('.campus-scroll');
  const status = el('.campus-status');
  const enter = el('.campus-enter');
  const enter3d = el('.campus-enter-3d');
  const enterComplex = el('.campus-enter-complex');
  const list = el('.campus-directory div');
  const ns = 'http://www.w3.org/2000/svg';
  let data, selected, node, illustration, imagePromise, loading, zoom = 1;

  function svg(tag, attrs = {}) {
    const result = document.createElementNS(ns, tag);
    for (const [key, value] of Object.entries(attrs)) result.setAttribute(key, value);
    return result;
  }

  function select(place) {
    selected = place;
    refresh();
  }

  function firstIndoorPlace() {
    for (const p of (data?.buildings || [])) {
      const indoor = lookup(p);
      if (indoor) return indoor;
    }
    return null;
  }

  function refresh() {
    const indoor = selected && lookup(selected);
    const anyIndoor = firstIndoorPlace();
    status.textContent = selected
      ? `${selected.code} · ${selected.name} · ${indoor ? '실내 지도 보기 가능' : '실내 지도 미등록'}`
      : '지도에서 건물·시설을 선택하세요.';
    enter.hidden = !indoor;
    enter3d.hidden = !indoor;
    enterComplex.hidden = !anyIndoor;
    for (const item of content.querySelectorAll('[data-place]')) {
      item.setAttribute('aria-pressed', String(item.dataset.place === selected?.code));
    }
  }

  const fit = value => {
    zoom = Math.max(1, Math.min(4, value));
    if (node) {
      const x = (viewport.scrollLeft+viewport.clientWidth/2)/Math.max(1,node.clientWidth);
      const y = (viewport.scrollTop+viewport.clientHeight/2)/Math.max(1,node.clientHeight);
      node.style.width = zoom*100 + '%';
      viewport.scrollLeft = x * node.clientWidth - viewport.clientWidth/2;
      viewport.scrollTop = y * node.clientHeight - viewport.clientHeight/2;
    }
  };

  function render() {
    const isImage = mode.value === 'image' && illustration;
    const [width, height] = isImage ? data.illustration_size : [680, 680];
    node = svg('svg', {viewBox: `0 0 ${width} ${height}`, 'aria-label': '캠퍼스 건물 배치', role: 'group'});
    node.style.width = zoom*100 + '%';
    if (isImage) node.append(svg('image', {href: illustration, width, height}));
    else {
      node.append(svg('rect', {width, height, class: 'campus-base'}));
      const north = svg('text', {x: 38, y: 40, class: 'campus-orientation'});
      north.textContent = '↑ N';
      node.append(north);
    }

    const baseRadius = (isImage ? Math.max(width,height) : width)*.021;
    for (const place of data.buildings) {
      const point = isImage ? place.image_point : place.point;
      if (!point) continue;
      const offset = !isImage && place.label_offset || [0, 0];
      const [dx, dy] = [offset[0]*width, offset[1]*height];
      const radius = baseRadius * (place.building_id ? 1.2 : 1);
      const marker = svg('g', {transform: `translate(${point[0]*width} ${point[1]*height})`,
        role: 'button', tabindex: '0', 'aria-label': `${place.code} ${place.name}`,
        class: place.building_id ? 'campus-marker indoor' : 'campus-marker', 'data-place': place.code});
      const title = svg('title');
      title.textContent = place.name;
      const label = svg('text', {'font-size': radius * Math.min(1, 3 / place.code.length), dy: '.35em'});
      label.textContent = place.code;
      if (dx || dy) {
        marker.append(svg('line', {x2: dx, y2: dy, class: 'campus-callout'}),
          svg('circle', {r: 3.5, class: 'campus-anchor'}));
      }
      label.setAttribute('x', dx);
      label.setAttribute('y', dy);
      marker.append(title, svg('circle', {r: radius, cx: dx, cy: dy}), label);
      marker.addEventListener('click', () => select(place));
      marker.addEventListener('keydown', event => {
        if (event.key === 'Enter' || event.key === ' ') {
          event.preventDefault();
          select(place);
        }
      });
      node.append(marker);
    }
    viewport.replaceChildren(node);
    refresh();
  }

  async function changeMode() {
    if (mode.value === 'image' && !illustration) {
      try {
        imagePromise ||= request('/image.png').then(async resp => {
          if (!resp.ok) throw Error('illustration unavailable');
          return URL.createObjectURL(await resp.blob());
        });
        illustration = await imagePromise;
      } catch (_) {
        imagePromise = null;
        mode.value = 'layout';
        render();
        status.textContent = '공식 안내도를 불러오지 못했습니다.';
        return;
      }
    }
    zoom = 1;
    render();
  }

  async function load() {
    const resp = await request('');
    if (!resp.ok) throw Error('campus unavailable');
    data = await resp.json();
    if (data.illustration_size) mode.add(new Option('공식 안내도', 'image'));
    for (const place of data.buildings) {
      const item = document.createElement('button');
      item.type = 'button';
      item.dataset.place = place.code;
      item.textContent = `${place.code} · ${place.name}`;
      item.addEventListener('click', () => select(place));
      list.append(item);
    }
    render();
  }

  function setOpen(open) {
    content.hidden = !open;
    toggle.setAttribute('aria-expanded', String(open));
    onOpen(open);
    if (open && !data && !loading) {
      status.textContent = '캠퍼스 지도 불러오는 중';
      loading = load().catch(() => {
        status.textContent = '등록된 캠퍼스 지도가 없습니다.';
      }).finally(() => { loading = null; });
    } else if (open && data) refresh();
  }

  toggle.addEventListener('click', () => setOpen(content.hidden));
  mode.addEventListener('change', changeMode);
  el('.campus-zoom-in').addEventListener('click', () => fit(zoom*1.4));
  el('.campus-zoom-out').addEventListener('click', () => fit(zoom/1.4));
  el('.campus-reset').addEventListener('click', () => fit(1));
  let pinchDistance = 0;
  viewport.addEventListener('touchmove', event => {
    if (event.touches.length !== 2) {
      pinchDistance = 0;
      return;
    }
    if (event.cancelable) event.preventDefault();
    const [a, b] = event.touches;
    const next = Math.hypot(a.clientX-b.clientX, a.clientY-b.clientY);
    if (pinchDistance && next) fit(zoom * (next / pinchDistance));
    pinchDistance = next;
  }, {passive: false});
  for (const name of ['touchend', 'touchcancel']) {
    viewport.addEventListener(name, () => { pinchDistance = 0; });
  }
  enter.addEventListener('click', () => {
    const indoor = selected && lookup(selected);
    if (indoor) {
      setOpen(false);
      onEnter(indoor, 'display');
    } else refresh();
  });
  enter3d.addEventListener('click', () => {
    const indoor = selected && lookup(selected);
    if (indoor) {
      setOpen(false);
      onEnter(indoor, 'building3d');
    } else refresh();
  });
  enterComplex.addEventListener('click', () => {
    const indoor = (selected && lookup(selected)) || firstIndoorPlace();
    if (indoor) {
      setOpen(false);
      onEnter(indoor, 'complex3d');
    }
  });

  // 바깥에서 지도를 바꿀 때 캠퍼스 패널을 접는다(열린 패널이 지도 칸을 눌러 축척이 작아지는 것을 막는다).
  return { close: () => { if (!content.hidden) setOpen(false); } };
};
