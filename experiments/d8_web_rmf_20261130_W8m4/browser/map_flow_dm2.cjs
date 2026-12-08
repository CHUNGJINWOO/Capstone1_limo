'use strict';
/* [D18 통합 지도 화면 2] 관제: 원본 업로드(pose graph 포함) → 잘못 바꾼 통합본 거부 → 통합본 업로드 → 미리보기 → 목적지(원본 결속) → 게시 / 방문객 표시.
   사용: node map_flow_dm.cjs <ready.json> <결과 폴더>. sandbox는 항상 켠다. 토큰은 화면·로그에 남기지 않는다. 로봇·ROS 없음. */
const fs = require('fs');
const path = require('path');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');
const [readyFile, out] = process.argv.slice(2);
const ready = JSON.parse(fs.readFileSync(readyFile, 'utf8'));
const results = [];
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, what, ms = 15000) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) { try { last = await fn(); if (last) return last; } catch (e) { last = e.message; } await sleep(200); }
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 300)})`);
}
/* PGM(P5) 머리글 뒤 첫 '미확인(205)' 칸을 '빈 칸(254)'으로 바꾼 사본(메모리에서만). */
function tamper(buf) {
  const head = /^P5\s+(?:#[^\n]*\n\s*)*\d+\s+\d+\s+\d+\s/.exec(buf.subarray(0, 200).toString('latin1'))[0].length;
  const copy = Buffer.from(buf);
  const at = copy.indexOf(205, head);
  if (at < 0) throw new Error('no unknown cell');
  copy[at] = 254;
  return copy;
}

(async () => {
  fs.mkdirSync(out, { recursive: true });
  const token = fs.readFileSync(ready.admin_token_file, 'utf8').trim();
  const visitorToken = /#t=([A-Za-z0-9_-]+)/.exec(ready.visitor_url)[1];
  const yaml = fs.readFileSync(path.join(ready.dm_dir, 'map.yaml'));
  const pgm = fs.readFileSync(path.join(ready.dm_dir, 'map.pgm'));
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const admin = await (await browser.newContext({ viewport: { width: 1440, height: 1100 } })).newPage();
  const phone = await (await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true })).newPage();
  const errors = [];
  // 이 흐름이 일부러 만드는 거부(잘못된 통합본 422, 장애물 위 목적지 409)는 오류로 세지 않는다. 각 단계에서 한 번씩만 허용한다.
  const expected = { '422 /api/v1/map-registry/maps': 1, '409 /api/v1/guide/destinations': 1 };
  const consoleExpected = { 422: 1, 409: 1 };
  for (const [name, p] of [['admin', admin], ['phone', phone]]) {
    p.on('pageerror', (e) => errors.push(`${name} pageerror ${e.message}`));
    p.on('console', (m) => {
      if (m.type() !== 'error') return;
      const code = /status of (\d{3})/.exec(m.text());
      if (code && consoleExpected[code[1]] > 0) { consoleExpected[code[1]]--; return; }
      errors.push(`${name} console ${m.text().slice(0, 200)}`);
    });
    p.on('dialog', (d) => d.accept());
    p.on('response', (r) => {
      if (r.status() < 400 || r.status() === 401) return;
      const key = `${r.status()} ${new URL(r.url()).pathname}`;
      if (expected[key] > 0) { expected[key]--; return; }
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
  const showPanel = async () => { if (!(await admin.isVisible('#regUpLabel'))) await admin.click('#regUploadPanel > summary', { timeout: 4000 }); };
  const upload = async (label, pgmBytes) => {
    await showPanel();
    await admin.fill('#regUpLabel', label);
    await admin.selectOption('#regUpSource', 'IMPORTED_STATIC');
    await admin.selectOption('#regUpMode', 'IMPORTED');
    await until(async () => (await derivedOptions()).includes(originalId), 'original selectable');
    await admin.selectOption('#regUpDerivedFrom', originalId);
    if (!(await admin.isDisabled('#regUpPg')) || (await admin.locator('#regUpPg').evaluate((i) => i.files.length)) !== 0) throw new Error('pose graph input still active');
    await admin.setInputFiles('#regUpYaml', { name: 'map.yaml', mimeType: 'text/yaml', buffer: yaml });
    await admin.setInputFiles('#regUpPgm', { name: 'map.pgm', mimeType: 'image/x-portable-graymap', buffer: pgmBytes });
    await until(async () => admin.isEnabled('#regUpBtn'), 'upload enabled');
    await admin.click('#regUpBtn');
  };
  let merged, originalId;
  const derivedOptions = () => admin.locator('#regUpDerivedFrom option').evaluateAll((l) => l.map((o) => o.value));
  const orig = (n) => path.join(ready.orig_dir, n);

  await step('01 로그인', async () => {
    await admin.goto(ready.url + '/');
    await admin.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await admin.fill('#tok', token); await admin.click('#go');
    await until(async () => admin.isVisible('#main'), 'dashboard');
    await sleep(500);
    for (let i = errors.length - 1; i >= 0; i--) if (errors[i].includes('401 (Unauthorized)')) errors.splice(i, 1);
  });
  await step('02 원본 업로드(pose graph 포함) → 미리보기', async () => {
    await tab('maps');
    await openSettings();
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    await closeSettings();
    await showPanel();
    await admin.fill('#regUpLabel', 'dp3_orig');
    await admin.selectOption('#regUpSource', 'SLAM_SAVED_BUNDLE');
    await admin.selectOption('#regUpMode', 'NEW_MAP');
    await admin.setInputFiles('#regUpYaml', orig('map.yaml'));
    await admin.setInputFiles('#regUpPgm', orig('map.pgm'));
    const graph = fs.existsSync(orig('graph.posegraph')) && fs.existsSync(orig('graph.data'));
    if (graph) { await admin.setInputFiles('#regUpPg', orig('graph.posegraph')); await admin.setInputFiles('#regUpPgData', orig('graph.data')); }
    await until(async () => admin.isEnabled('#regUpBtn'), 'upload enabled');
    await admin.click('#regUpBtn');
    await until(async () => { const t = await admin.textContent('#regUpResult'); if (t.includes('서버에 저장된 결과')) return t; throw new Error((await admin.textContent('#regUpStatus')) + ' / ' + t.slice(0, 200)); }, 'original stored', 30000);
    await admin.locator('#regUpResult').scrollIntoViewIfNeeded();
    await shot(admin, '00_original_uploaded', true);
    await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await openSettings();
    originalId = await until(async () => (await options()).find((v) => v.startsWith('dp3_orig#')), 'original in list');
    await admin.selectOption('#mapVersionSelect', originalId);
    await closeSettings();
    await sleep(1000);
    await shot(admin, '01_original');
    return graph ? 'pose graph 2파일 포함' : 'pose graph 없음';
  });
  await step('03 미확인 1칸을 빈 칸으로 바꾼 통합본은 거부', async () => {
    await upload('dp3_bad_dm', tamper(pgm));
    const text = await until(async () => { const t = await admin.textContent('#regUpStatus'); if (t.includes('통합 지도 검사 거부')) return t; throw new Error(t); }, 'refusal');
    if (!text.includes('미확인→빈 칸 1칸')) throw new Error(text);
    await openSettings();
    if ((await options()).some((v) => v.startsWith('dp3_bad_dm'))) throw new Error('refused map was stored');
    await closeSettings();
    await admin.locator('#regUpStatus').scrollIntoViewIfNeeded();
    await shot(admin, '02_refused');
    return text.slice(0, 80);
  });
  await step('04 통합본 업로드·저장 결과', async () => {
    await upload('dp3_dm', pgm);
    const text = await until(async () => { const t = await admin.textContent('#regUpResult'); if (t.includes('통합 지도') && t.includes('점유 추가')) return t; throw new Error((await admin.textContent('#regUpStatus')) + ' / ' + t.slice(0, 200)); }, 'stored', 20000);
    const count = /점유 추가 (\d+)칸/.exec(text)[1];
    if (!text.includes('주행은 원본') || !text.includes('UNVERIFIED')) throw new Error(text.slice(0, 300));
    await admin.locator('#regUpResult').scrollIntoViewIfNeeded();
    await shot(admin, '03_uploaded', true);
    return `점유 추가 ${count}칸`;
  });
  await step('05 통합본 미리보기에 표시용 구분', async () => {
    if ((await derivedOptions()).some((v) => v.startsWith('dp3_dm#'))) await sleep(1500);
    await until(async () => !(await derivedOptions()).some((v) => v.startsWith('dp3_dm#')), 'merged is not selectable as original');
    await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await openSettings();
    merged = await until(async () => (await options()).find((v) => v.startsWith('dp3_dm#')), 'merged in list');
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
  const add = async (name, point, wanted) => {
    await clickWorld(point);
    await gp('name').scrollIntoViewIfNeeded();
    await gp('name').fill(name); await gp('add').click();
    return until(async () => { const t = await gp('result').textContent(); if (t.includes(wanted)) return t; throw new Error(t); }, name);
  };
  await step('06 통합본에만 있는 장애물 위 목적지는 거부', async () => {
    await tab('control');
    await sleep(800);
    if (!ready.blocked) return '해당 지점 없음(건너뜀)';
    return (await add('장애물 위', ready.blocked, 'merged map')).slice(0, 90);
  });
  await step('07 통합본에서 고른 목적지 2곳 → 원본에 결속', async () => {
    for (const [i, name] of ['시험 지점 1', '시험 지점 2'].entries()) await add(name, ready.points[i], '원본 지도에 결속');
    const table = await until(async () => { const t = await gp('dests').textContent(); return t.includes('시험 지점 2') && t; }, 'table');
    if (!table.includes('dp3_orig') || table.includes('dp3_dm') || table.includes('장애물 위')) throw new Error(table.slice(0, 200));
  });
  await step('08 통합본 게시 → 방문객에 지도·표식', async () => {
    await gp('publish').scrollIntoViewIfNeeded();
    await until(async () => gp('publish').isEnabled(), 'publish enabled');
    await gp('publish').click();
    await until(async () => { const t = await gp('vmap').textContent(); if (t.includes('dp3_dm') && t.includes('지도 표식 2곳')) return t; throw new Error(t); }, 'published');
    await shot(admin, '05_published', true);
    await phone.goto(ready.visitor_url);
    await until(async () => (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width, 'map image', 20000);
    await until(async () => (await phone.locator('#vMarkers .v-pin').count()) === 2, 'pins');
    await until(async () => (await phone.textContent('#vMapLabel')).includes('미검증 참고 지도'), 'label');
    const items = await phone.locator('#vList li[data-dest]').evaluateAll((l) => l.map((li) => li.dataset.available));
    if (items.length !== 2 || !items.every((a) => a === 'false')) throw new Error('availability ' + items);
    await shot(phone, '06_visitor', true);
    return '표식 2, 두 목적지 이용 불가';
  });
  await step('09 예상한 거부 밖의 화면 오류 없음', async () => { if (errors.length) throw new Error(errors.slice(0, 4).join(' / ')); });

  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS');
  console.log(`RESULT pass=${results.length - bad.length} total=${results.length}`);
  if (errors.length) console.log('errors:\n' + errors.join('\n'));
  process.exit(bad.length ? 1 : 0);
})().catch((e) => { console.log('FATAL ' + e.message); process.exit(1); });
