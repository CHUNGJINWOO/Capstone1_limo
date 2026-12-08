'use strict';
/* [안내 웹페이지 모의 시연] 방문객: 목적지 목록 → 요청 → 안내 중 → 도착, 두 번째 요청 → 취소. 관제 화면에서 같은 임무를 확인.
   사용: node guide_flow.cjs <ready.json> <결과 폴더>. sandbox는 항상 켠다. 화면 아래 띠는 시험 스크립트가 붙인 것이다.
   합성 승인·게이트 허가·mock 프로파일·모의 로봇이며 제품에서는 닫혀 있다. 토큰은 화면·로그에 남기지 않는다. */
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
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 200)})`);
}
const BAR = '시험용 합성 승인·게이트 허가 · 모의 로봇 · 제품에서는 닫혀 있음';

(async () => {
  fs.mkdirSync(out, { recursive: true });
  const token = fs.readFileSync(ready.admin_token_file, 'utf8').trim();
  const visitorToken = /#t=([A-Za-z0-9_-]+)/.exec(ready.visitor_url)[1];
  const api = async (p) => (await fetch(ready.url + '/api/v1' + p, { headers: { Authorization: 'Bearer ' + token } })).json();
  const missions = async () => (await api('/dashboard')).missions || [];
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const admin = await (await browser.newContext({ viewport: { width: 1440, height: 1000 } })).newPage();
  const phone = await (await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true })).newPage();
  const pageErrors = [];
  for (const p of [admin, phone]) { p.on('pageerror', (e) => pageErrors.push(e.message)); p.on('dialog', (d) => d.accept()); }
  const captions = [];
  const shot = async (page, name, caption) => {
    await page.evaluate((text) => {
      let bar = document.getElementById('demoNote');
      if (!bar) {
        bar = document.createElement('div'); bar.id = 'demoNote';
        bar.style.cssText = 'position:fixed;left:0;right:0;bottom:0;z-index:99999;padding:6px 10px;font:13px sans-serif;background:#8a1c1c;color:#fff;pointer-events:none';
        document.body.appendChild(bar);
      }
      bar.textContent = text;
    }, `${BAR} — ${caption}`);
    const body = await page.textContent('body');
    if (body.includes(token) || body.includes(visitorToken) || page.url().includes(visitorToken)) throw new Error('token visible');
    await page.screenshot({ path: path.join(out, name + '.png') });
    captions.push(`${name}.png — ${caption}`);
  };
  let failed = false;
  const step = async (name, fn) => {
    if (failed) { results.push([name, 'NOT_RUN', '앞 단계 실패']); console.log(results.at(-1).join(' | ')); return; }
    try { await fn(); results.push([name, 'PASS', '']); } catch (e) {
      failed = true; results.push([name, 'FAIL', e.message.split('\n')[0].slice(0, 300)]);
      await phone.screenshot({ path: path.join(out, 'fail_visitor.png') }).catch(() => {});
      await admin.screenshot({ path: path.join(out, 'fail_admin.png') }).catch(() => {});
    }
    console.log(results.at(-1).join(' | '));
  };
  const status = () => phone.getAttribute('#vReqStatus', 'data-status');
  const waitStatus = (...wanted) => until(async () => { const s = await status(); if (wanted.includes(s)) return s; throw new Error('status=' + s + ' ' + await phone.textContent('#vReqReason')); }, 'visitor ' + wanted.join('/'), 30000);
  const askFor = async (name) => {
    await until(() => phone.isEnabled(`#vList li:has-text("${name}") button[data-go]`), name + ' available');
    await phone.click(`#vList li:has-text("${name}") button[data-go]`, { timeout: 4000 });
  };
  let first = null, second = null;

  await step('01 관리자 화면 로그인(서비스는 시험 서버가 열어 둠)', async () => {
    await admin.goto(ready.url + '/');
    await admin.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await admin.fill('#tok', token); await admin.click('#go');
    await until(async () => admin.isVisible('#main'), 'dashboard');
    await admin.click('#navTabs [data-tab="control"]', { timeout: 4000 });
  });
  await step('02 방문객 목적지 목록', async () => {
    await phone.goto(ready.visitor_url);
    await until(async () => (await phone.locator('#vList li[data-available="true"]').count()) === 2, 'two destinations available');
    await until(async () => (await phone.textContent('#vService')).includes('운영 중'), 'service open');
    await shot(phone, 'v01_destinations', '방문객 페이지: 안내 가능한 목적지');
  });
  await step('03 요청 → 안내 중', async () => {
    await askFor('안내 데스크');
    await waitStatus('IN_PROGRESS');
    first = await until(async () => (await missions()).find((m) => m.status === 'EXECUTING' && String(m.note || '').includes('visitor guide')), 'guide mission executing');
    await shot(phone, 'v02_in_progress', '방문객: 요청한 안내가 진행 중');
  });
  await step('04 관제 화면에서 같은 임무', async () => {
    await until(async () => { const t = await admin.textContent('#workspaceTasks'); return t.includes(first.mission_id) && t.includes('EXECUTING'); }, 'admin list executing', 8000);
    await shot(admin, 'a01_admin_executing', '관제 화면: 방문객 요청으로 생긴 임무 EXECUTING, 주황 화살표 = 모의 로봇의 보고 위치(참고용)');
  });
  await step('05 도착', async () => {
    await waitStatus('COMPLETED');
    if ((await missions()).find((m) => m.mission_id === first.mission_id).status !== 'SUCCEEDED') throw new Error('mission not SUCCEEDED');
    await shot(phone, 'v03_completed', '방문객: 모의 로봇이 도착(게이트 결과 기준)');
  });
  await step('06 두 번째 요청 → 취소', async () => {
    await phone.click('#vAgain', { timeout: 4000 });
    await askFor('회의실');
    await waitStatus('IN_PROGRESS');
    second = await until(async () => (await missions()).find((m) => m.status === 'EXECUTING'), 'second executing');
    await phone.click('#vCancel', { timeout: 4000 });
    await waitStatus('CANCELED');
    const m = (await missions()).find((x) => x.mission_id === second.mission_id);
    if (m.status !== 'CANCELED') throw new Error('mission ' + m.status);
    await shot(phone, 'v04_canceled', '방문객: 취소 요청 뒤 CANCELED 확인(소프트웨어 요청, 물리 비상정지 아님)');
  });
  await step('07 취소 뒤 새 임무 없음·화면 오류 없음', async () => {
    const before = (await missions()).length;
    await sleep(4000);
    const after = await missions();
    if (before !== 2 || after.length !== 2) throw new Error(`missions ${before} -> ${after.length}`);
    if (pageErrors.length) throw new Error(pageErrors.slice(0, 3).join(' / '));
  });
  fs.writeFileSync(path.join(out, 'captions.txt'), captions.join('\n') + '\n');
  fs.writeFileSync(path.join(out, 'results.json'), JSON.stringify(results, null, 1));
  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS').length;
  console.log(`RESULT ${bad ? 'FAIL' : 'PASS'} steps=${results.length} not_passed=${bad} screenshots=${captions.length}`);
  process.exit(bad ? 1 : 0);
})().catch((e) => { console.error('DEMO_ABORTED ' + e.message.split('\n')[0]); process.exit(2); });
