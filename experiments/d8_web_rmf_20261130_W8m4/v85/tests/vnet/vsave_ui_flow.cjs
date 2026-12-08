'use strict';
/* [D18] 한 흐름: 화면의 SAVE 버튼 → (실제 Agent·게이트가 저장·등록) → 층 목록 → 통합본 업로드 → 목적지 → 방문객 페이지.
   가상망 안에서 돈다(로봇은 모의). 통합본은 방금 저장한 격자에 점유 칸 몇 개를 더한 **합성** 지도다(실제 Depth 관측 아님).
   사용: READY_JSON=… node vsave_ui_flow.cjs <결과 폴더>. sandbox는 항상 켠다. 토큰은 화면·로그에 남기지 않는다. */
const fs = require('fs');
const path = require('path');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');
const [out] = process.argv.slice(2);
const ready = JSON.parse(process.env.READY_JSON);
const results = [];
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, what, ms = 15000) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) { try { last = await fn(); if (last) return last; } catch (e) { last = e.message; } await sleep(250); }
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 300)})`);
}
function readPgm(file) {
  const buf = fs.readFileSync(file);
  const m = /^P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s/.exec(buf.subarray(0, 200).toString('latin1'));
  return { buf, head: m[0].length, w: Number(m[1]), h: Number(m[2]) };
}

(async () => {
  fs.mkdirSync(out, { recursive: true });
  const token = fs.readFileSync(ready.admin_token_file, 'utf8').trim();
  const visitorToken = /#t=([A-Za-z0-9_-]+)/.exec(ready.visitor_url)[1];
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const admin = await (await browser.newContext({ viewport: { width: 1440, height: 1100 } })).newPage();
  const phone = await (await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true })).newPage();
  const errors = [];
  const rejected = { seen: 0, console: 0 };                   // 목적지 거부(409)는 흐름이 일부러 만들거나 후보를 바꿔 가며 겪는다
  for (const [name, p] of [['admin', admin], ['phone', phone]]) {
    p.on('pageerror', (e) => errors.push(`${name} pageerror ${e.message}`));
    p.on('console', (m) => {
      if (m.type() !== 'error') return;
      if (m.text().includes('status of 409') && rejected.console < rejected.seen) { rejected.console++; return; }
      errors.push(`${name} console ${m.text().slice(0, 200)}`);
    });
    p.on('dialog', (d) => d.accept());
    p.on('response', (r) => {
      if (r.status() < 400 || r.status() === 401) return;
      const key = `${r.status()} ${new URL(r.url()).pathname}`;
      if (key === '409 /api/v1/guide/destinations' || (ready.policy === 'verified' && key === '409 /api/v1/guide/visitor-map')) { rejected.seen++; return; }
      errors.push(`${name} http ${key}`);
    });
  }
  const shot = async (page, name, full) => {
    const body = await page.textContent('body');
    if (body.includes(token) || body.includes(visitorToken) || page.url().includes(visitorToken)) throw new Error('token visible');
    await page.screenshot({ path: path.join(out, name + '.png'), fullPage: Boolean(full) });
  };
  let failed = false;
  const step = async (name, fn) => {
    if (failed) { results.push([name, 'NOT_RUN']); console.log(results.at(-1).join(' | ')); return; }
    try { const note = await fn(); results.push([name, 'PASS', note || '']); } catch (e) {
      failed = true; results.push([name, 'FAIL', e.message.split('\n').slice(0, 9).join(' / ').slice(0, 900)]);
      await admin.screenshot({ path: path.join(out, 'fail_admin.png'), fullPage: true }).catch(() => {});
      await phone.screenshot({ path: path.join(out, 'fail_phone.png'), fullPage: true }).catch(() => {});
    }
    console.log(results.at(-1).join(' | '));
  };
  const tab = (name) => admin.click(`#navTabs [data-tab="${name}"]`, { timeout: 4000 });
  const gp = (n) => admin.locator(`#guideAdminCard [data-gp="${n}"]`);
  const options = () => admin.locator('#mapVersionSelect option').evaluateAll((l) => l.map((o) => o.value));
  const openSettings = async () => { if (!(await admin.isVisible('#mapVersionSelect'))) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  const closeSettings = async () => { if (await admin.isVisible('#mapVersionSelect')) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  let original, merged, saved, grid, added = 0, spots;

  await step('01 로그인', async () => {
    await admin.goto(ready.url + '/');
    await admin.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await admin.fill('#tok', token); await admin.click('#go');
    await until(async () => admin.isVisible('#main'), 'dashboard');
    await sleep(800);
    for (let i = errors.length - 1; i >= 0; i--) if (errors[i].includes('401 (Unauthorized)')) errors.splice(i, 1);
  });
  await step('02 건물·층 선택(저장 지도 0개)', async () => {
    await tab('maps');
    await openSettings();
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    await sleep(1000);
    const before = (await options()).filter((v) => v.includes('#'));
    await closeSettings();
    if (before.length) throw new Error('floor already has maps ' + before);
  });
  await step('03 화면에서 제어권(Lease) 획득', async () => {
    await tab('control');
    await admin.locator('#leaseTtl').scrollIntoViewIfNeeded();
    await admin.fill('#leaseTtl', '180');
    await admin.click('#leaseAcquire');
    await until(async () => (await admin.textContent('#leaseInfo')).includes('admin'), 'lease owner');
    const err = (await admin.textContent('#leaseErr')).trim();
    if (err) throw new Error(err);
  });
  await step('04 화면의 SAVE → 실제 Agent·게이트 저장·등록', async () => {
    const button = admin.locator('#distributedOpsCard [data-dist-op="save"]');
    await button.scrollIntoViewIfNeeded();
    await until(async () => { if (await button.isEnabled()) return true; throw new Error(await button.getAttribute('title')); }, 'save enabled', 30000);
    const note = await admin.textContent('#distSaveTarget');
    if (!note.includes(ready.floor_id) || !note.includes('UNVERIFIED')) throw new Error(note);
    await admin.fill('#distSaveName', 'vsave_ui');
    await button.click();
    const text = await until(async () => { const t = await admin.textContent('#distOpResults'); if (/registered \S+#[0-9a-f]+/.test(t)) return t; throw new Error(t); }, 'save result', 60000);
    original = /registered (\S+#[0-9a-f]+)/.exec(text)[1];
    saved = /saved (\S+) ·/.exec(text)[1].replace(/\.pgm$|\.yaml$/, '');
    await shot(admin, '01_save_result');
    return original;
  });
  await step('05 층을 다시 고르지 않아도 목록에 새 버전', async () => {
    await tab('maps');
    await openSettings();
    await until(async () => (await options()).includes(original), 'new version in list', 8000);
    await admin.selectOption('#mapVersionSelect', original);
    await closeSettings();
    await until(async () => (await admin.textContent('body')).includes('UNVERIFIED'), 'banner');
    await sleep(1000);
    await shot(admin, '02_original_preview');
  });
  await step('06 통합본(합성) 업로드, 원본은 목록에서 선택', async () => {
    grid = readPgm(saved + '.pgm');
    const yamlText = fs.readFileSync(saved + '.yaml', 'utf8');
    const res = Number(/resolution:\s*([-\d.e]+)/.exec(yamlText)[1]);
    const [ox, oy] = /origin:\s*\[([^\]]+)\]/.exec(yamlText)[1].split(',').map(Number);
    ready.map = { width: grid.w, height: grid.h, resolution: res, origin_x: ox, origin_y: oy };
    // 정지한 모의 로봇의 지도는 작다(vui11: 빈 영역 폭 약 0.7–0.9 m). 장애물은 빈 영역의 끝에 두고 목적지는 0.2 m 이상만 띄운다.
    const { buf, head, w, h } = grid, margin = 5;
    const at = (px, py) => buf[head + py * w + px];
    const free = [];
    for (let py = margin + 1; py < h - margin - 1; py++) for (let px = margin + 1; px < w - margin - 1; px++) {
      let ok = true;
      for (let dy = -margin; ok && dy <= margin; dy++) for (let dx = -margin; dx <= margin; dx++) if (at(px + dx, py + dy) < 250) { ok = false; break; }
      if (ok) free.push([px, py]);
    }
    if (!free.length) throw new Error('no free area in saved map');
    const cx = free.reduce((s, p) => s + p[0], 0) / free.length, cy = free.reduce((s, p) => s + p[1], 0) / free.length;
    free.sort((a, b) => (b[0] - cx) ** 2 + (b[1] - cy) ** 2 - (a[0] - cx) ** 2 - (a[1] - cy) ** 2);
    const box = free[0];
    const world = ([px, py]) => ({ x: ox + (px + 0.5) * res, y: oy + (h - py - 0.5) * res });
    const far = (a) => (p) => Math.hypot(p[0] - a[0], p[1] - a[1]);
    spots = { blocked: world(box), candidates: free.filter((p) => far(box)(p) >= 7).sort((a, b) => far(box)(b) - far(box)(a)).map(world) };
    const copy = Buffer.from(buf);
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { copy[head + (box[1] + dy) * w + box[0] + dx] = 0; added++; }
    const mergedYaml = Buffer.from(yamlText.replace(/^image:.*$/m, 'image: map.pgm'));
    await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await admin.fill('#regUpLabel', 'vsave_ui_dm');
    await admin.selectOption('#regUpSource', 'IMPORTED_STATIC');
    await admin.selectOption('#regUpMode', 'IMPORTED');
    await until(async () => (await admin.locator('#regUpDerivedFrom option').evaluateAll((l) => l.map((o) => o.value))).includes(original), 'original selectable');
    await admin.selectOption('#regUpDerivedFrom', original);
    await admin.setInputFiles('#regUpYaml', { name: 'map.yaml', mimeType: 'text/yaml', buffer: mergedYaml });
    await admin.setInputFiles('#regUpPgm', { name: 'map.pgm', mimeType: 'image/x-portable-graymap', buffer: copy });
    await until(async () => admin.isEnabled('#regUpBtn'), 'upload enabled');
    await admin.click('#regUpBtn');
    await until(async () => { const t = await admin.textContent('#regUpResult'); if (t.includes(`점유 추가 ${added}칸`) && t.includes('주행은 원본')) return t; throw new Error((await admin.textContent('#regUpStatus')) + ' / ' + t.slice(0, 200)); }, 'merged stored', 20000);
    await admin.locator('#regUpResult').scrollIntoViewIfNeeded();
    await shot(admin, '03_merged_uploaded', true);
    await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    return `합성 점유 ${added}칸`;
  });
  await step('07 통합본 미리보기에 표시용 구분', async () => {
    await openSettings();
    merged = await until(async () => (await options()).find((v) => v.startsWith('vsave_ui_dm#')), 'merged in list');
    await admin.selectOption('#mapVersionSelect', merged);
    await closeSettings();
    await until(async () => (await admin.textContent('body')).includes('LiDAR+Depth 통합(표시용'), 'banner');
    await sleep(1000);
    await shot(admin, '04_merged_preview');
  });
  const clickWorld = async (point) => {
    await admin.locator('#map').scrollIntoViewIfNeeded();
    await admin.click('#mapFit', { timeout: 4000 }); await sleep(400);
    const box = await admin.locator('#map').boundingBox();
    const m = ready.map, size = await admin.locator('#map').evaluate((c) => [c.parentElement.clientWidth, c.parentElement.clientHeight]);
    const spanX = m.width * m.resolution, spanY = m.height * m.resolution;
    const zoom = Math.min((size[0] - 60) / spanX, (size[1] - 60) / spanY);
    const cx = m.origin_x + spanX / 2, cy = m.origin_y + spanY / 2;
    await admin.mouse.click(box.x + size[0] / 2 + zoom * (point.x - cx), box.y + size[1] / 2 - zoom * (point.y - cy));
    const text = await until(async () => { const t = await admin.textContent('#mapCursor'); return t.includes('미리보기 조회 좌표') && t; }, 'preview pick');
    const [, x, y] = /x (-?[\d.]+), y (-?[\d.]+)/.exec(text);
    const miss = Math.hypot(Number(x) - point.x, Number(y) - point.y);
    if (miss > 0.25) throw new Error(`clicked ${x},${y} wanted ${point.x},${point.y}`);
  };
  const add = async (name, point) => {
    await clickWorld(point);
    await gp('name').scrollIntoViewIfNeeded();
    await gp('name').fill(name); await gp('result').evaluate((e) => { e.textContent = ''; }); await gp('add').click();
    return until(async () => { const t = await gp('result').textContent(); return (t.includes('목적지 추가') || t.includes('거부')) && t; }, name);
  };
  await step('08 통합본 장애물 위는 거부, 다른 두 곳은 원본에 결속', async () => {
    await tab('control');
    await sleep(800);
    const no = await add('장애물 위', spots.blocked);
    if (!no.includes('거부') || !no.includes('merged map')) throw new Error(no);
    const made = [];
    const queue = spots.candidates.slice();
    while (queue.length && made.length < 2) {
      if (made.length) queue.sort((a, b) => Math.hypot(b.x - made[0].x, b.y - made[0].y) - Math.hypot(a.x - made[0].x, a.y - made[0].y));
      const point = queue.shift();
      if (made.some((p) => Math.hypot(p.x - point.x, p.y - point.y) < 0.199)) continue;
      const text = await add(`저장 지점 ${made.length + 1}`, point);
      if (text.includes('목적지 추가')) { if (!text.includes('원본 지도에 결속')) throw new Error(text); made.push(point); }
      if (rejected.seen > 12) throw new Error('too many rejected points: ' + text);
    }
    if (made.length !== 2) throw new Error('could not place two destinations');
    const table = await until(async () => { const t = await gp('dests').textContent(); return t.includes('저장 지점 2') && t; }, 'table');
    if (!table.includes('dsave_vsave_ui') || table.includes('vsave_ui_dm') || table.includes('장애물 위')) throw new Error(table.slice(0, 200));
    return `거부 응답 ${rejected.seen}회, 목적지 간격 ${Math.hypot(made[0].x - made[1].x, made[0].y - made[1].y).toFixed(2)} m`;
  });
  const published = ready.policy === 'published';
  const visitorList = async () => {
    const items = await until(async () => { const l = await phone.locator('#vList li[data-dest]').evaluateAll((x) => x.map((li) => li.dataset.available)); return l.length === 2 && l; }, 'visitor list');
    if (!items.every((a) => a === 'false')) throw new Error('availability ' + items);
  };
  const visitorShows = async () => {
    await until(async () => (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width && phone.isVisible('#vMapImg'), 'map image', 20000);
    await until(async () => (await phone.locator('#vMarkers .v-pin').count()) === 2, 'pins');
    await until(async () => (await phone.textContent('#vMapLabel')).includes('미검증 참고 지도'), 'label');
    await visitorList();
  };
  const visitorHides = async () => {
    await visitorList();
    await until(async () => { const t = await phone.textContent('#vMapNote'); if (t.includes('표시할 수 있는 지도가 없습니다')) return true; throw new Error(t); }, 'no map note', 20000);
    if (await phone.isVisible('#vMapImg')) throw new Error('unverified map visible to visitor');
    if (await phone.locator('#vMarkers .v-pin').count()) throw new Error('markers visible without a map');
  };
  if (!published) {
    await step('09 서버 기본(verified): 미검증 게시 거부 → 방문객에게 지도 없음', async () => {
      await gp('publish').scrollIntoViewIfNeeded();
      await until(async () => gp('publish').isEnabled(), 'publish enabled');
      await gp('publish').click();
      await until(async () => { const t = await gp('result').textContent(); if (t.includes('거부') && t.includes('검증(VERIFIED) 지도만')) return t; throw new Error(t); }, 'publish refused');
      await until(async () => { const t = await gp('vmap').textContent(); if (t.includes('검증 지도만') && t.includes('보이는 지도 없음')) return t; throw new Error(t); }, 'admin line');
      await shot(admin, '05_publish_refused', true);
      await phone.goto(ready.visitor_url);
      await visitorHides();
      await shot(phone, '06_visitor_no_map', true);
    });
  } else await step('09 통합본 게시 → 방문객 지도·표식·이용 불가', async () => {
    await gp('publish').scrollIntoViewIfNeeded();
    await until(async () => gp('publish').isEnabled(), 'publish enabled');
    await gp('publish').click();
    await until(async () => { const t = await gp('vmap').textContent(); if (t.includes('vsave_ui_dm') && t.includes('지도 표식 2곳')) return t; throw new Error(t); }, 'published');
    await shot(admin, '05_published', true);
    await phone.goto(ready.visitor_url);
    await until(async () => (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width, 'map image', 20000);
    await until(async () => (await phone.locator('#vMarkers .v-pin').count()) === 2, 'pins');
    await until(async () => (await phone.textContent('#vMapLabel')).includes('미검증 참고 지도'), 'label');
    const items = await phone.locator('#vList li[data-dest]').evaluateAll((l) => l.map((li) => li.dataset.available));
    if (items.length !== 2 || !items.every((a) => a === 'false')) throw new Error('availability ' + items);
    await shot(phone, '06_visitor', true);
  });
  await step('10 새로 고침 뒤에도 목록·미검증·표시용 구분·목적지·방문객 상태 유지', async () => {
    await admin.reload();
    await until(async () => (await admin.isVisible('#main')) || (await admin.isVisible('#tok')), 'page after reload');
    await sleep(800);
    const relogin = !(await admin.isVisible('#main'));
    if (relogin) { await admin.fill('#tok', token); await admin.click('#go'); await until(async () => admin.isVisible('#main'), 'dashboard'); }
    await sleep(800);
    await tab('maps');
    await openSettings();
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    const rows = await until(async () => { const l = await admin.locator('#mapVersionSelect option').evaluateAll((x) => x.map((o) => [o.value, o.textContent])); const r = l.filter(([v]) => v.includes('#')); return r.length === 2 && r; }, 'two versions after reload');
    if (!rows.every(([v, t]) => (v === original || v === merged) && t.includes('[UNVERIFIED') && !t.includes('[VERIFIED'))) throw new Error(JSON.stringify(rows));
    const banner = () => admin.textContent('body');
    await admin.selectOption('#mapVersionSelect', original);
    await until(async () => (await admin.textContent('#mapinfo')).includes('UNVERIFIED') || (await banner()).includes('미검증'), 'original unverified');
    await sleep(1200);
    if ((await banner()).includes('LiDAR+Depth 통합(표시용')) throw new Error('original shown as merged');
    await admin.selectOption('#mapVersionSelect', merged);
    await closeSettings();
    await until(async () => (await banner()).includes('LiDAR+Depth 통합(표시용'), 'merged label after reload');
    await shot(admin, '07_reload_maps', true);
    await tab('control');
    const table = await until(async () => { const t = await gp('dests').textContent(); return t.includes('저장 지점 1') && t.includes('저장 지점 2') && t; }, 'destinations after reload');
    if (!table.includes('dsave_vsave_ui') || table.includes('vsave_ui_dm')) throw new Error(table.slice(0, 200));
    const guideCells = await admin.locator('#guideAdminCard [data-gp="dests"] tr[data-dest] td:last-child').allTextContents();
    if (guideCells.length !== 2 || guideCells.includes('가능')) throw new Error('availability on admin ' + guideCells);
    await until(async () => {
      const t = await gp('vmap').textContent();
      if (published ? t.includes('vsave_ui_dm') && t.includes('미검증 참고 지도') && t.includes('지도 표식 2곳') : t.includes('보이는 지도 없음')) return true;
      throw new Error(t);
    }, 'visitor line after reload');
    await shot(admin, '08_reload_guide', true);
    await phone.reload();
    if (published) await visitorShows(); else await visitorHides();
    await shot(phone, '09_visitor_reload', true);
    return relogin ? '다시 로그인함' : '로그인 유지';
  });
  await step('11 재로그인(로그아웃 → 로그인 · 새 브라우저)에도 같은 상태', async () => {
    const check = async (page, label) => {
      await page.click('#navTabs [data-tab="maps"]', { timeout: 4000 });
      if (!(await page.isVisible('#mapVersionSelect'))) await page.click('#mapSettingsToggle', { timeout: 4000 });
      await until(async () => (await page.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), label + ' building');
      await page.selectOption('#mapBuilding', ready.building_id);
      await until(async () => (await page.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), label + ' floor');
      await page.selectOption('#mapLevel', ready.floor_id);
      const rows = await until(async () => { const l = await page.locator('#mapVersionSelect option').evaluateAll((x) => x.map((o) => [o.value, o.textContent])); const r = l.filter(([v]) => v.includes('#')); return r.length === 2 && r; }, label + ' two versions');
      if (!rows.every(([v, t]) => (v === original || v === merged) && t.includes('[UNVERIFIED'))) throw new Error(label + ' ' + JSON.stringify(rows));
      await page.selectOption('#mapVersionSelect', merged);
      await page.click('#mapSettingsToggle', { timeout: 4000 });
      await until(async () => (await page.textContent('body')).includes('LiDAR+Depth 통합(표시용'), label + ' merged banner');
      await page.click('#navTabs [data-tab="control"]', { timeout: 4000 });
      const card = (n) => page.locator(`#guideAdminCard [data-gp="${n}"]`);
      const table = await until(async () => { const t = await card('dests').textContent(); return t.includes('저장 지점 1') && t.includes('저장 지점 2') && t; }, label + ' destinations');
      if (!table.includes('dsave_vsave_ui') || table.includes('vsave_ui_dm')) throw new Error(label + ' ' + table.slice(0, 200));
      await until(async () => { const t = await card('vmap').textContent(); if (published ? t.includes('vsave_ui_dm') && t.includes('지도 표식 2곳') : t.includes('보이는 지도 없음')) return true; throw new Error(t); }, label + ' visitor line', 20000);
    };
    const signIn = async (page) => {
      await page.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
      await page.fill('#tok', token); await page.click('#go');
      await until(async () => page.isVisible('#main'), 'dashboard'); await sleep(800);
    };
    // 로그아웃 뒤 로그인 화면에 15초 머문다: 남은 패널 조회(401)를 세고, 그 뒤 바로 다시 로그인되는지(잠김 429 아님) 본다.
    const mark = errors.length, after = {};
    const count = (r) => { if (r.status() >= 400) { const k = `${r.status()} ${new URL(r.url()).pathname}`; after[k] = (after[k] || 0) + 1; } };
    await admin.click('#logout', { timeout: 4000 });
    await until(async () => (await admin.isVisible('#tok')) && !(await admin.isVisible('#main')), 'login screen after logout');
    if (await admin.evaluate(() => sessionStorage.getItem('fleet_token'))) throw new Error('token kept after logout');
    admin.on('response', count);
    await sleep(15000);
    const message = (await admin.textContent('#loginerr')).trim();
    admin.off('response', count);
    await signIn(admin);
    console.log('LOGOUT_WINDOW ' + JSON.stringify({ seconds: 15, responses: after, loginMessage: message }));
    if (Object.keys(after).some((k) => k.startsWith('429'))) throw new Error('locked out ' + JSON.stringify(after));
    // 이 구간의 401 console 줄만 예상된 것으로 뺀다(다른 오류는 남긴다).
    for (let i = errors.length - 1; i >= mark; i--) if (errors[i].includes('401 (Unauthorized)')) errors.splice(i, 1);
    await check(admin, '재로그인');
    await shot(admin, '09b_relogin', true);
    const ctx = await browser.newContext({ viewport: { width: 1440, height: 1100 } }), fresh = await ctx.newPage();
    fresh.on('pageerror', (e) => errors.push(`fresh pageerror ${e.message}`));
    fresh.on('response', (r) => { if (r.status() >= 400 && r.status() !== 401) errors.push(`fresh http ${r.status()} ${new URL(r.url()).pathname}`); });
    await fresh.goto(ready.url + '/'); await signIn(fresh); await check(fresh, '새 브라우저'); await ctx.close();
    const visit = await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true }), again = await visit.newPage();
    again.on('pageerror', (e) => errors.push(`visitor2 pageerror ${e.message}`));
    await again.goto(ready.visitor_url);
    await until(async () => (await again.locator('#vList li[data-dest]').count()) === 2, 'visitor list (new browser)');
    if (published) await until(async () => (await again.locator('#vMarkers .v-pin').count()) === 2 && (await again.textContent('#vMapLabel')).includes('미검증 참고 지도'), 'visitor map (new browser)', 20000);
    else { await until(async () => (await again.textContent('#vMapNote')).includes('표시할 수 있는 지도가 없습니다'), 'visitor no map (new browser)', 20000); if (await again.isVisible('#vMapImg')) throw new Error('map visible'); }
    await visit.close();
  });
  if (published) await step('12 게시 해제 → 방문객 지도 사라짐(새로 고침 뒤에도)', async () => {
    await gp('unpublish').scrollIntoViewIfNeeded();
    await until(async () => gp('unpublish').isEnabled(), 'unpublish enabled');
    await gp('unpublish').click();
    await until(async () => (await gp('vmap').textContent()).includes('보이는 지도 없음'), 'unpublished');
    await until(async () => !(await phone.isVisible('#vMapImg')), 'visitor hides map', 15000);
    await phone.reload();
    await visitorHides();
    await shot(phone, '10_visitor_withdrawn', true);
  });
  await step(`${published ? '13' : '12'} 예상한 거부 밖의 화면 오류 없음`, async () => { if (errors.length) throw new Error(errors.slice(0, 4).join(' / ')); });

  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS');
  console.log(`RESULT pass=${results.length - bad.length} total=${results.length}`);
  if (errors.length) console.log('errors:\n' + errors.join('\n'));
  process.exit(bad.length ? 1 : 0);
})().catch((e) => { console.log('FATAL ' + e.message); process.exit(1); });
