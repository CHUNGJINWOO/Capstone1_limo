'use strict';
/* [D18 승인 표시 검증] 방문객 정책 기본(verified): 미검증 지도는 방문객에게 없음 → 화면의 '통과한 평가 승인' → 관제·방문객에 검증 표시 →
   새로 고침 → 화면의 '검증 폐기' → 방문객에게서 사라짐. 평가 정책은 시험 전용 합성 정책(실제 지도 승인 아님).
   사용: node map_flow_verify.cjs <ready.json> <결과 폴더>. sandbox는 항상 켠다. 토큰은 화면·로그에 남기지 않는다. 로봇·ROS 없음. */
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
    p.on('dialog', (d) => d.accept(d.type() === 'prompt' ? '합성 시험 사유' : undefined));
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
  const versions = () => admin.locator('#mapVersionSelect option').evaluateAll((l) => l.map((o) => [o.value, o.textContent]));
  const openSettings = async () => { if (!(await admin.isVisible('#mapVersionSelect'))) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  const closeSettings = async () => { if (await admin.isVisible('#mapVersionSelect')) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  const selectMap = async () => {
    await tab('maps');
    await openSettings();
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    await until(async () => (await versions()).some(([v]) => v === ready.map_version_id), 'version');
    await admin.selectOption('#mapVersionSelect', ready.map_version_id);
    await closeSettings();
    await sleep(1200);
  };
  const optionText = async () => (await versions()).find(([v]) => v === ready.map_version_id)[1];
  const adminLine = (check) => until(async () => { const t = await gp('vmap').textContent(); if (check(t)) return t; throw new Error(t); }, 'admin visitor line', 15000);
  const destCells = () => admin.locator('#guideAdminCard [data-gp="dests"] tr[data-dest] td:last-child').allTextContents();
  const visitorList = async () => {
    const items = await until(async () => { const l = await phone.locator('#vList li[data-dest]').evaluateAll((x) => x.map((li) => li.dataset.available)); return l.length === 2 && l; }, 'visitor list');
    if (!items.every((a) => a === 'false')) throw new Error('destination offered without a serving robot ' + items);
  };
  const visitorHides = async () => {
    await visitorList();
    await until(async () => { const t = await phone.textContent('#vMapNote'); if (t.includes('표시할 수 있는 지도가 없습니다')) return true; throw new Error(t); }, 'no map note', 20000);
    if (await phone.isVisible('#vMapImg')) throw new Error('map visible to visitor');
    if (await phone.locator('#vMarkers .v-pin').count()) throw new Error('markers visible without a map');
  };
  const visitorVerified = async () => {
    await until(async () => (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width && phone.isVisible('#vMapImg'), 'map image', 20000);
    await until(async () => (await phone.locator('#vMarkers .v-pin').count()) === 2, 'pins');
    const label = (await phone.textContent('#vMapLabel')).trim(), note = (await phone.textContent('#vMapNote')).trim();
    if (label || (await phone.isVisible('#vMapLabel')) || note.includes('검증되지 않은')) throw new Error(`unverified wording on a verified map: ${label} / ${note}`);
    await visitorList();
  };
  const approval = async (action) => {
    await tab('maps');
    if (!(await admin.isVisible('#regHistBtn'))) await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await admin.click('#regHistBtn');
    const button = admin.locator(`#regApproval button[data-approval="${action}"]`);
    await until(async () => button.isVisible(), action + ' button');
    await button.scrollIntoViewIfNeeded();
    await button.click();
    await until(async () => { const t = await admin.textContent('#regApproval'); if (t.includes('서버가 요청을 처리했습니다')) return true; throw new Error(t.slice(-200)); }, action + ' done');
    return admin.textContent('#regApproval');
  };
  const stale = [];
  const banner = async (want, when) => {
    const text = (await admin.textContent('body')).match(/레지스트리 미리보기 — 로봇 탑재 지도 아님 \(NavigateToPose[^\n]{0,300}/);
    const line = text ? text[0] : '(배너 없음)';
    const ok = want === 'VERIFIED' ? line.includes('검증됨(VERIFIED)') : line.includes(`(${want}`) && !line.includes('검증됨');
    if (!ok) stale.push(`${when} 배너: ${line.slice(0, 150)}`);
  };
  const history = async (status, when) => {
    await sleep(1000);
    const badge = (await admin.textContent('#regHistBody .badge')).trim();
    const rows = await admin.locator('#regHistBody table tbody tr').allTextContents();
    if (badge !== status) stale.push(`${when} 이력 배지: ${badge}`);
    if (!rows.some((r) => r.includes(`→ ${status}`))) stale.push(`${when} 이력 표에 → ${status} 없음 (${rows.length}행)`);
  };

  await step('02 미검증 지도 미리보기: 관제에 UNVERIFIED', async () => {
    await selectMap();
    const t = await optionText();
    if (!t.includes('[UNVERIFIED')) throw new Error(t);
    await shot(admin, '01_admin_unverified');
  });
  await step('03 목적지 2곳 추가 · 방문객(서버 기본)에게 지도 없음', async () => {
    await tab('control'); await sleep(800);
    for (const [i, name] of ['라운지 입구', '창가 자리'].entries()) {
      await clickWorld(ready.points[i]);
      await gp('name').scrollIntoViewIfNeeded();
      await gp('name').fill(name); await gp('add').click();
      await until(async () => (await gp('result').textContent()).includes(`목적지 추가: ${name}`), 'added ' + name);
    }
    await adminLine((t) => t.includes('검증 지도만') && t.includes('보이는 지도 없음'));
    await phone.goto(ready.visitor_url);
    await visitorHides();
    await shot(phone, '02_visitor_no_map', true);
  });
  await step('04 화면의 [통과한 평가 승인] → 서버 처리', async () => {
    const text = await approval('approve');
    if (!text.includes('VERIFIED') || !text.includes('시뮬레이션 범위의 검토 승인 있음') || !text.includes('불가')) throw new Error(text.slice(0, 400));
    await sleep(4000);
    await history('VERIFIED', '승인 뒤');
    await banner('VERIFIED', '승인 뒤');
    await admin.locator('#regApproval').scrollIntoViewIfNeeded();
    await shot(admin, '03_admin_approved', true);
    const t = await optionText();
    if (!t.includes('[VERIFIED')) stale.push(`승인 4 s 뒤에도 목록 표시: ${t}`);
    const info = (await admin.textContent('#mapinfo')).trim();
    if (!info.includes('(VERIFIED)')) stale.push(`승인 4 s 뒤에도 미리보기 정보: ${info}`);
    return `${t.includes('[VERIFIED') ? '목록 자동 갱신됨' : '목록 갱신 안 됨'} · ${info.includes('(VERIFIED)') ? '미리보기 정보 갱신됨' : '미리보기 정보 갱신 안 됨'}`;
  });
  await step('05 방문객: 지도·표식, 미검증 문구 없음 · 관제: 검증', async () => {
    await visitorVerified();
    await tab('control');
    await adminLine((t) => t.includes('(검증)') && t.includes('지도 표식 2곳') && !t.includes('미검증'));
    const cells = await destCells();
    if (cells.length !== 2 || cells.includes('가능')) throw new Error('availability without robot ' + cells);
    await shot(phone, '04_visitor_verified', true);
    return `목적지 사유: ${[...new Set(cells)].join(' / ')}`;
  });
  await step('06 새로 고침 뒤 검증 표시 유지(관제 목록·방문객)', async () => {
    await admin.reload();
    await until(async () => (await admin.isVisible('#main')) || (await admin.isVisible('#tok')), 'page after reload');
    await sleep(800);
    if (!(await admin.isVisible('#main'))) { await admin.fill('#tok', token); await admin.click('#go'); await until(async () => admin.isVisible('#main'), 'dashboard'); }
    await selectMap();
    const t = await optionText();
    if (!t.includes('[VERIFIED')) throw new Error(t);
    await tab('control');
    await adminLine((x) => x.includes('(검증)') && x.includes('지도 표식 2곳'));
    await phone.reload();
    await visitorVerified();
    await shot(admin, '05_admin_reload', true);
  });
  await step('07 화면의 [검증 폐기] → 방문객 지도 사라짐', async () => {
    await tab('maps');
    const text = await approval('revoke');
    if (!text.includes('REVOKED') || text.includes('검토 승인 있음')) throw new Error(text.slice(0, 400));
    await visitorHides();
    await sleep(4000);
    await history('REVOKED', '폐기 뒤');
    await banner('REVOKED', '폐기 뒤');
    await shot(admin, '06_admin_revoked', true);
    const t = await optionText();
    if (!t.includes('[REVOKED')) stale.push(`폐기 4 s 뒤에도 목록 표시: ${t}`);
    await tab('control');
    await adminLine((x) => x.includes('보이는 지도 없음'));
    await shot(phone, '07_visitor_revoked', true);
    const info = (await admin.textContent('#mapinfo')).trim();
    if (!info.includes('(REVOKED)')) stale.push(`폐기 4 s 뒤에도 미리보기 정보: ${info}`);
    return `${t.includes('[REVOKED') ? '목록 자동 갱신됨' : '목록 갱신 안 됨'} · ${info.includes('(REVOKED)') ? '미리보기 정보 갱신됨' : '미리보기 정보 갱신 안 됨'}`;
  });
  await step('08 새로 고침 뒤 REVOKED 유지', async () => {
    await admin.reload();
    await until(async () => (await admin.isVisible('#main')) || (await admin.isVisible('#tok')), 'page after reload');
    await sleep(800);
    if (!(await admin.isVisible('#main'))) { await admin.fill('#tok', token); await admin.click('#go'); await until(async () => admin.isVisible('#main'), 'dashboard'); }
    await selectMap();
    const t = await optionText();
    if (!t.includes('[REVOKED')) throw new Error(t);
    await banner('REVOKED', '새로 고침 뒤');
    await phone.reload();
    await visitorHides();
  });
  await step('09 화면 오류 없음', async () => { if (errors.length) throw new Error(errors.slice(0, 4).join(' / ')); });
  await step('10 승인·폐기 뒤 남은 옛 상태 표시 없음', async () => { if (stale.length) throw new Error(`${stale.length}건: ${stale.join(' / ')}`); });

  for (const s of stale) console.log('STALE ' + s);
  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS');
  console.log(`RESULT pass=${results.length - bad.length} total=${results.length}`);
  if (errors.length) console.log('errors:\n' + errors.join('\n'));
  process.exit(bad.length ? 1 : 0);
})().catch((e) => { console.log('FATAL ' + e.message); process.exit(1); });
