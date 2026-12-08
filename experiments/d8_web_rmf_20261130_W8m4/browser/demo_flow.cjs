'use strict';
/* [브라우저 시연] 로그인 → 맵핑 시작·일시정지·재개·정지 → 저장(UNVERIFIED) → 승인 상태 '주행 불가' → 실시간 지도 클릭 이동 → 취소.
   사용: node demo_flow.cjs <ready.json> <결과 폴더>. PLAYWRIGHT_DIR: 이미 설치된 playwright-core. sandbox는 항상 켠다(끄는 경로 없음).
   화면 아래의 안내 띠는 이 시험 스크립트가 붙인 것이며 제품 화면 기능이 아니다. 토큰은 password 입력과 sessionStorage에만 들어간다. */
const fs = require('fs');
const path = require('path');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');
const [readyFile, out] = process.argv.slice(2);
const ready = JSON.parse(fs.readFileSync(readyFile, 'utf8'));
const results = [];
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, what, ms = 12000) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) { try { last = await fn(); if (last) return last; } catch (e) { last = e.message; } await sleep(250); }
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 200)})`);
}

(async () => {
  fs.mkdirSync(out, { recursive: true });
  const token = fs.readFileSync(ready.admin_token_file, 'utf8').trim();
  const api = async (p, body) => {
    const r = await fetch(ready.url + '/api/v1' + p, { method: body ? 'POST' : 'GET', headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' }, body: body ? JSON.stringify(body) : undefined });
    return r.json();
  };
  const robot = async () => api('/robots/R');
  const gate = async () => ((await robot()).distributed || {}).goal_gate || {};
  const missions = async () => (await api('/dashboard')).missions || [];
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
  const pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push(e.message));
  page.on('dialog', (d) => d.accept());
  const captions = [];
  const shot = async (name, caption, focus) => {
    const note = `시험 시연 · 모의 로봇/Edge/odometry/경로/Nav2/지도 저장(목록의 기존 지도는 시험 자료) · 실제 실행: 웹 화면, Fleet HTTP 서버·DB, 게이트 판정 코드, Agent 어댑터 코드 — ${caption}`;
    if (focus) await page.locator(focus).first().evaluate((n) => n.scrollIntoView({ block: 'center' }), null, { timeout: 3000 });
    await page.evaluate((text) => {
      let bar = document.getElementById('demoNote');
      if (!bar) {
        bar = document.createElement('div'); bar.id = 'demoNote';
        bar.style.cssText = 'position:fixed;left:0;right:0;bottom:0;z-index:99999;padding:6px 12px;font:14px sans-serif;background:#7a4b00;color:#fff;pointer-events:none';
        document.body.appendChild(bar);
      }
      bar.textContent = text;
    }, note);
    const body = await page.textContent('body');
    if (body.includes(token)) throw new Error('token visible on the page');
    if (focus) {                                                           // 설명하는 요소가 안내 띠에 가리지 않고 화면 안에 있어야 한다
      const box = await page.locator(focus).first().boundingBox({ timeout: 3000 });
      const barTop = (await page.locator('#demoNote').boundingBox()).y;
      if (!box || box.y < 0 || box.y >= barTop - 10) throw new Error(`${focus} not visible in ${name}: ${JSON.stringify(box)}`);
    }
    await page.screenshot({ path: path.join(out, name + '.png') });
    captions.push(`${name}.png — ${caption}`);
  };
  let failed = false;
  const step = async (name, fn) => {
    if (failed) { results.push([name, 'NOT_RUN', '앞 단계 실패']); console.log(results.at(-1).join(' | ')); return; }
    try { await fn(); results.push([name, 'PASS', '']); } catch (e) {
      failed = true; results.push([name, 'FAIL', e.message.split('\n')[0].slice(0, 300)]);
      await page.screenshot({ path: path.join(out, 'fail.png') }).catch(() => {});
    }
    console.log(results.at(-1).join(' | '));
  };
  const tab = (name) => page.click(`#navTabs [data-tab="${name}"]`, { timeout: 4000 });
  const op = async (name) => { await until(() => page.isEnabled(`[data-dist-op="${name}"]`), name + ' enabled'); await page.click(`[data-dist-op="${name}"]`, { timeout: 4000 }); };
  const mapping = (value) => until(async () => (await gate()).mapping === value, 'mapping ' + value);
  // 캡처 전에는 화면 글자가 그 상태를 보여 줄 때까지 기다린다(API 값만으로 찍지 않는다).
  const shows = (selector, text, ms = 12000) => until(async () => (await page.textContent(selector, { timeout: 2000 })).includes(text), `${selector} shows ${text}`, ms);
  // 층·지도 버전 선택은 지도 카드의 '⚙ 설정' 접힘 영역 안에 있다.
  const mapSettings = async () => {
    if (!(await page.isVisible('#mapVersionSelect'))) await page.click('#mapSettingsToggle', { timeout: 4000 });
    await page.waitForSelector('#mapVersionSelect', { state: 'visible', timeout: 4000 });
  };

  await step('01 로그인', async () => {
    await page.goto(ready.url + '/');
    await page.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await page.fill('#tok', token); await page.click('#go');
    await until(async () => (await page.isVisible('#main')) && (await robot()).online, 'dashboard');
    const lease = await api('/robots/R/lock', { action: 'acquire', ttl_s: 120 });
    if (!lease.lease_id) throw new Error('lease not acquired');
    await shot('01_logged_in', '로그인 뒤 관제 화면(토큰은 화면에 남지 않음)');
  });
  await step('02 층 선택·Arm·맵핑 시작', async () => {
    await tab('maps');
    await mapSettings();
    await until(async () => (await page.locator('#mapLevel option').evaluateAll((list) => list.map((o) => o.value))).includes(ready.floor_id), 'floor listed');
    await page.selectOption('#mapLevel', ready.floor_id, { timeout: 4000 });
    await tab('control');
    await op('arm'); await until(async () => (await gate()).armed === true, 'armed');
    await op('mapping_start'); await mapping('RUNNING');
    await shows('#distMappingState', '맵핑 진행 중'); await shows('#distOpResults', 'mapping_start: 성공', 20000);
    await shot('02_mapping_running', '맵핑 시작 요청 뒤 화면 상태 "맵핑 진행 중"(게이트 보고 RUNNING)', '#distMappingState');
  });
  await step('03 일시정지 → 재개 → 정지', async () => {
    await op('mapping_pause'); await mapping('PAUSED');
    await op('mapping_resume'); await mapping('RUNNING');
    await op('mapping_stop'); await mapping('STOPPED');
    await shows('[data-dist-op="mapping_start"]', '같은 지도 이어서 만들기'); await shows('#distMappingState', '맵핑 종료됨');
    await shows('#distOpResults', 'mapping_stop: 성공', 20000);
    await shot('03_mapping_stopped', '일시정지·재개·정지 뒤 "맵핑 종료됨"(정지 확인은 모의 odometry)', '#distMappingState');
  });
  await step('04 저장 → UNVERIFIED 등록', async () => {
    await page.fill('#distSaveName', 'demo_floor1');
    await op('save');
    await until(async () => { const t = await page.textContent('#distOpResults'); return /save: 성공.*registered .*UNVERIFIED/.test(t) || (() => { throw new Error('results=' + t); })(); }, 'save registered', 20000);
    await shot('04_saved_unverified', '저장 결과 줄: 지도 저장소에 UNVERIFIED 등록(저장 파일은 모의)', '#distOpResults');
  });
  await step('05 지도 승인 상태: 주행 불가', async () => {
    await tab('maps');
    await mapSettings();
    await page.click('#mapRegistryRefresh', { timeout: 4000 });
    const value = await until(async () => {
      const options = await page.locator('#mapVersionSelect option').evaluateAll((list) => list.map((o) => [o.value, o.textContent]));
      return (options.find(([, text]) => text.includes('dsave')) || [])[0];
    }, 'saved version listed', 20000);
    await page.selectOption('#mapVersionSelect', value);
    await page.locator('#regHistBtn').evaluate((b) => { let n = b; while (n) { if (n.tagName === 'DETAILS') n.open = true; n = n.parentElement; } });
    await page.click('#regHistBtn', { timeout: 4000 });
    await until(async () => { const t = await page.textContent('#regApproval'); return t.includes('주행 가능') && t.includes('불가') && t.includes('UNVERIFIED'); }, 'approval view');
    if ((await page.textContent('#regApproval')).includes('synthetic')) throw new Error('test policy shown');
    await shot('05_approval_not_drivable', '저장한 지도의 승인 상태: 켜진 평가 정책 없음(제품 상태), 승인 근거 없음, 게이트 확인 없음, 주행 불가', '#regApproval');
  });
  let mission = null;
  await step('06 실시간 지도 클릭 → 이동', async () => {
    await mapSettings();
    await page.selectOption('#mapVersionSelect', '__live__', { timeout: 4000 });
    await page.click('#mapSettingsToggle', { timeout: 4000 });               // 지도 클릭 전에 설정 영역을 다시 접는다
    await tab('control');
    await until(async () => (await page.textContent('#distMotionState')) === '임무 접수 가능', 'admissible', 20000)
      .catch(async (e) => { throw new Error(e.message + ' reasons=' + await page.textContent('#distMotionReasons')); });
    const box = await page.locator('#map').boundingBox({ timeout: 4000 });
    await page.mouse.click(box.x + box.width * 0.5, box.y + box.height * 0.5);
    await page.waitForSelector('#goalDrawerBackdrop:not(.hidden)', { timeout: 4000 });
    await page.fill('#mx', '-3.4'); await page.fill('#my', '-3.0');          // 클릭으로 연 창에서 모의 지도의 통로 위 좌표를 확정
    await page.check('#goalConfirmed');
    await until(() => page.isEnabled('#mcreate'), 'create enabled').catch(async (e) => { throw new Error(e.message + ' review=' + await page.textContent('#goalReview')); });
    await page.click('#mcreate', { timeout: 3000 });
    mission = await until(async () => (await missions()).find((m) => m.status === 'EXECUTING'), 'executing');
    if (await page.isVisible('#goalDrawerBackdrop')) await page.keyboard.press('Escape');
    await page.waitForSelector('#goalDrawerBackdrop', { state: 'hidden', timeout: 4000 });
    await shows('#workspaceTasks', mission.mission_id, 4000); await shows('#workspaceTasks', 'EXECUTING', 4000);
    const marker = await until(() => page.evaluate(async (t) => {
      const r = await (await fetch('/api/v1/robots/R', { headers: { Authorization: 'Bearer ' + t } })).json();
      const out = window.FleetHelpers.reportedPose && window.FleetHelpers.reportedPose(r, r.map_meta);
      return out && out.show ? out : null;
    }, token), 'reported pose drawable', 4000);
    await shot('06_executing', '실시간 지도 목표(초록 원)를 게이트가 수락, 임무 EXECUTING. 주황 속 빈 화살표 = Agent 보고 위치(모의 값 · 참고용, 정확도·주행 근거 아님)', '#workspaceTasks');
    console.log(`reported pose x=${marker.x.toFixed(2)} y=${marker.y.toFixed(2)} age=${marker.age_s.toFixed(2)}`);
  });
  await step('07 취소', async () => {
    await until(() => page.isEnabled('#quickCancel'), 'cancel enabled');
    await page.click('#quickCancel', { timeout: 3000 });
    await until(async () => (await missions()).find((m) => m.mission_id === mission.mission_id).status === 'CANCELED', 'canceled');
    await shows('#workspaceTasks', 'CANCELED');
    await sleep(1500);
    await shot('07_canceled', '취소 요청 뒤 게이트 결과로 CANCELED 확인(소프트웨어 요청, 물리 비상정지 아님). 주황 화살표 = 마지막 Agent 보고 위치(모의)', '#workspaceTasks');
  });
  await step('08 화면 스크립트 오류 없음', async () => { if (pageErrors.length) throw new Error(pageErrors.slice(0, 3).join(' / ')); });
  fs.writeFileSync(path.join(out, 'captions.txt'), captions.join('\n') + '\n');
  fs.writeFileSync(path.join(out, 'results.json'), JSON.stringify(results, null, 1));
  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS').length;
  console.log(`RESULT ${bad ? 'FAIL' : 'PASS'} steps=${results.length} not_passed=${bad} screenshots=${captions.length}`);
  process.exit(bad ? 1 : 0);
})().catch((e) => { console.error('DEMO_ABORTED ' + e.message.split('\n')[0]); process.exit(2); });
