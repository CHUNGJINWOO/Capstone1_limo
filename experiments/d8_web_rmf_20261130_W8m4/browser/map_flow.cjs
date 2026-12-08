'use strict';
/* [D18 화면 검증] 관제: 등록 지도 미리보기 → 클릭 위치로 목적지 2곳 추가 → 게시 / 방문객(휴대전화 크기): 지도·표식·선택·확대 → 게시 해제.
   사용: node map_flow.cjs <ready.json> <결과 폴더>. sandbox는 항상 켠다. 토큰은 화면·로그에 남기지 않는다. 로봇·ROS 없음. */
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

(async () => {
  fs.mkdirSync(out, { recursive: true });
  const token = fs.readFileSync(ready.admin_token_file, 'utf8').trim();
  const visitorToken = /#t=([A-Za-z0-9_-]+)/.exec(ready.visitor_url)[1];
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const admin = await (await browser.newContext({ viewport: { width: 1440, height: 1100 } })).newPage();
  const phone = await (await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true })).newPage();
  const errors = [];
  for (const [name, p] of [['admin', admin], ['phone', phone]]) {
    p.on('pageerror', (e) => errors.push(`${name} pageerror ${e.message}`));
    p.on('console', (m) => { if (m.type() === 'error') errors.push(`${name} console ${m.text().slice(0, 200)} @ ${(m.location().url || '').replace(/#.*/, '')}`); });
    p.on('dialog', (d) => d.accept());
    p.on('response', (r) => { if (r.status() >= 400 && r.status() !== 401) errors.push(`${name} http ${r.status()} ${new URL(r.url()).pathname}`); });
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
      failed = true; results.push([name, 'FAIL', e.message.split('\n')[0].slice(0, 400)]);
      await admin.screenshot({ path: path.join(out, 'fail_admin.png'), fullPage: true }).catch(() => {});
      await phone.screenshot({ path: path.join(out, 'fail_phone.png'), fullPage: true }).catch(() => {});
    }
    console.log(results.at(-1).join(' | '));
  };
  const tab = (name) => admin.click(`#navTabs [data-tab="${name}"]`, { timeout: 4000 });
  const gp = (n) => admin.locator(`#guideAdminCard [data-gp="${n}"]`);

  await step('01 로그인', async () => {
    await admin.goto(ready.url + '/');
    await admin.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await admin.fill('#tok', token); await admin.click('#go');
    await until(async () => admin.isVisible('#main'), 'dashboard');
    await sleep(500);
    // 로그인 전의 401(저장된 토큰이 없는 첫 조회)은 정상이다. 그 밖의 오류는 남긴다.
    for (let i = errors.length - 1; i >= 0; i--) if (errors[i].includes('401 (Unauthorized)')) errors.splice(i, 1);
  });
  await step('02 등록 지도 미리보기', async () => {
    await tab('maps');
    if (!(await admin.isVisible('#mapVersionSelect'))) await admin.click('#mapSettingsToggle', { timeout: 4000 });
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    await until(async () => (await admin.locator('#mapVersionSelect option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.map_version_id), 'version');
    await admin.selectOption('#mapVersionSelect', ready.map_version_id);
    await admin.click('#mapSettingsToggle', { timeout: 4000 });
    await sleep(1500);
    await shot(admin, '01_admin_preview');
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
    return `클릭 오차 ${miss.toFixed(2)} m`;
  };
  await step('03 로봇 없이 목적지 2곳 추가', async () => {
    await tab('control');                                              // 안내 카드는 Operation 탭에 있고 지도도 함께 보인다
    await sleep(800);
    const notes = [];
    for (const [i, name] of ['라운지 입구', '창가 자리'].entries()) {
      notes.push(await clickWorld(ready.points[i]));
      await gp('name').scrollIntoViewIfNeeded();
      await gp('name').fill(name); await gp('add').click();
      await until(async () => (await gp('result').textContent()).includes(`목적지 추가: ${name}`), 'added ' + name);
    }
    await until(async () => (await gp('dests').textContent()).includes('창가 자리'), 'table');
    return notes.join(', ');
  });
  await step('04 게시 전: 방문객에게 지도 없음', async () => {
    await phone.goto(ready.visitor_url);
    await until(async () => (await phone.isVisible('#vList')) && (await phone.textContent('#vList')).includes('라운지 입구'), 'list');
    await until(async () => (await phone.textContent('#vMapNote')).includes('표시할 수 있는 지도가 없습니다'), 'no map note');
    if (await phone.isVisible('#vMapImg')) throw new Error('map visible before publish');
    await shot(phone, '02_visitor_no_map');
  });
  await step('05 게시(미검증 확인)', async () => {
    await gp('publish').scrollIntoViewIfNeeded();
    await until(async () => gp('publish').isEnabled(), 'publish enabled');
    await gp('publish').click();
    await until(async () => { const t = await gp('vmap').textContent(); if (t.includes('미검증 참고 지도') && t.includes('지도 표식 2곳')) return t; throw new Error(t); }, 'published', 15000);
    await shot(admin, '03_admin_published', true);
  });
  await step('06 방문객: 지도·표식·미검증 표시', async () => {
    await until(async () => (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width, 'map image', 20000);
    await until(async () => (await phone.textContent('#vMapLabel')).includes('미검증 참고 지도'), 'label');
    await until(async () => (await phone.locator('#vMarkers .v-pin').count()) === 2, 'pins');
    const wide = await phone.evaluate(() => document.documentElement.scrollWidth);
    if (wide > 391) throw new Error('horizontal overflow ' + wide);
    const items = await phone.locator('#vList li[data-dest]').evaluateAll((l) => l.map((li) => [li.dataset.available, li.textContent]));
    if (!items.every(([a]) => a === 'false')) throw new Error('unverified destination offered as available');
    await shot(phone, '04_visitor_map', true);
    return `표식 2, 가로 ${wide}px, 두 목적지 모두 '이용 불가'`;
  });
  await step('07 표식↔목록 선택·확대', async () => {
    const pin = phone.locator('#vMarkers .v-pin').first();
    const id = await pin.getAttribute('data-pin');
    await pin.tap();
    await until(async () => (await phone.locator(`#vList li[data-dest="${id}"].sel`).count()) === 1, 'list selected');
    const other = phone.locator(`#vList li[data-dest]:not([data-dest="${id}"])`);
    await other.locator('b').tap();
    const otherId = await other.getAttribute('data-dest');
    await until(async () => (await phone.locator(`#vMarkers .v-pin.sel[data-pin="${otherId}"]`).count()) === 1, 'pin selected');
    await phone.click('#vZoomIn'); await phone.click('#vZoomIn');
    const width = await phone.locator('#vMapCanvas').evaluate((c) => c.style.width);
    if (width !== '200%') throw new Error('zoom ' + width);
    await sleep(6000);                                             // 목록 주기 갱신 뒤에도 선택·확대가 남는가
    if ((await phone.locator(`#vMarkers .v-pin.sel[data-pin="${otherId}"]`).count()) !== 1) throw new Error('selection lost after refresh');
    const seen = await phone.evaluate(() => {
      const f = document.getElementById('vMapFrame').getBoundingClientRect(), p = document.querySelector('.v-pin.sel').getBoundingClientRect();
      return p.left >= f.left && p.right <= f.right && p.top >= f.top && p.bottom <= f.bottom;
    });
    if (!seen) throw new Error('selected pin is outside the map frame after zoom');
    await shot(phone, '05_visitor_selected_zoom');
  });
  await step('08 게시 해제 → 지도 사라짐', async () => {
    await gp('unpublish').scrollIntoViewIfNeeded();
    await gp('unpublish').click();
    await until(async () => (await gp('vmap').textContent()).includes('보이는 지도 없음'), 'unpublished');
    await until(async () => !(await phone.isVisible('#vMapImg')), 'visitor hides map', 15000);
    await shot(phone, '06_visitor_after_withdraw');
  });
  await step('09 화면 오류 없음', async () => { if (errors.length) throw new Error(errors.slice(0, 4).join(' / ')); });

  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS');
  console.log(`RESULT pass=${results.length - bad.length} total=${results.length}`);
  if (errors.length) console.log('errors:\n' + errors.join('\n'));
  process.exit(bad.length ? 1 : 0);
})().catch((e) => { console.log('FATAL ' + e.message); process.exit(1); });
