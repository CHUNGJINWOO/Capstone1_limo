'use strict';
/* V2 변경 사항의 브라우저 흐름 시험(헤드리스 Chrome 1개). 반드시 빈 네트워크 공간에서 돈다:
     unshare -rn sh -c 'ip link set lo up; node tests/e2e_v2_browser.cjs <fleet_control> <임시 폴더> <결과 폴더>'
   PLAYWRIGHT_DIR: 이미 설치돼 있는 playwright-core 폴더(새로 설치하지 않는다).
   방문객 token은 결과·로그·화면 캡처에 남기지 않는다. */
const fs = require('node:fs');
const path = require('node:path');
const { spawn } = require('node:child_process');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');

const [fc, work, out] = process.argv.slice(2).map((p) => path.resolve(p));
const PORT = 18999, VPORT = 18998;
const base = `http://127.0.0.1:${PORT}`;
const events = [], results = [];
let server, mapVersionId;

function startServer(guide) {
  return new Promise((resolve, reject) => {
    server = spawn('python3', ['-s', '-B', path.join(__dirname, 'e2e_v2_server.py'), fc, path.join(work, 'data'), String(PORT), String(VPORT), guide ? '1' : '0'],
      { stdio: ['pipe', 'pipe', 'pipe'] });
    let buffer = '';
    server.stdout.on('data', (d) => {
      buffer += d;
      let i;
      while ((i = buffer.indexOf('\n')) >= 0) {
        const line = buffer.slice(0, i); buffer = buffer.slice(i + 1);
        try {
          const e = JSON.parse(line); events.push(e);
          if (e.event === 'map') mapVersionId = e.map_version_id;
          if (e.event === 'ready') resolve();
          if (e.event === 'agent_error' || e.event === 'apply_error') fs.appendFileSync(path.join(out, 'mock_errors.log'), line + '\n');
        } catch (_) { /* 서버의 일반 로그 */ }
      }
    });
    server.stderr.on('data', (d) => fs.appendFileSync(path.join(out, 'server_stderr.log'), d));
    server.on('exit', (code) => reject(new Error('server exit ' + code)));
  });
}
const stopServer = () => new Promise((resolve) => { server.removeAllListeners('exit'); server.once('exit', resolve); server.kill('SIGKILL'); });
const order = (o) => server.stdin.write(JSON.stringify(o) + '\n');
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, what, ms = 10000) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) { try { last = await fn(); if (last) return last; } catch (e) { last = e.message; } await sleep(200); }
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 200)})`);
}
const must = (cond, what) => { if (!cond) throw new Error(what); };
let afterFailure = null;   // 실패한 단계가 열어 둔 목표 창이 다음 단계의 클릭을 가리지 않게 닫는다(판정은 바꾸지 않는다)
async function step(name, fn) {
  try { await fn(); results.push([name, 'PASS', '']); } catch (e) {
    results.push([name, 'FAIL', e.message.split('\n')[0].slice(0, 400)]);
    if (afterFailure) await afterFailure().catch(() => {});
  }
  console.log(results.at(-1).join(' | '));
}
const count = (type, op) => events.filter((e) => e.event === 'command' && e.type === type && (op === undefined || e.op === op)).length;

(async () => {
  fs.mkdirSync(out, { recursive: true });
  await startServer(false);
  const token = fs.readFileSync(path.join(work, 'data', 'secrets', 'admin.token'), 'utf8').trim();
  const api = async (p, body) => {
    const r = await fetch(base + '/api/v1' + p, { method: body ? 'POST' : 'GET', headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' }, body: body ? JSON.stringify(body) : undefined });
    const j = await r.json(); j.http = r.status; return j;
  };
  const dash = () => api('/dashboard');
  const robot = async () => (await dash()).robots?.[0];
  const missions = async () => (await dash()).missions || [];
  const lease = async () => { const j = await api('/robots/R/lock', { action: 'acquire', ttl_s: 300 }); must(j.lease_id, 'lease: ' + JSON.stringify(j.error)); return j; };

  // 기본은 브라우저 sandbox를 켠다. Playwright는 chromiumSandbox가 true가 아니면 스스로 --no-sandbox를 붙인다(1.62.1 소스 확인).
  // 끄려면 사용자 승인 뒤 D5_CHROME_NO_SANDBOX=approved. sandbox로 시작하지 못하면 실패로 두고 자동으로 끄지 않는다.
  const browser = await chromium.launch({ executablePath: process.env.CHROME_BIN || '/usr/bin/google-chrome', headless: true, chromiumSandbox: process.env.D5_CHROME_NO_SANDBOX !== 'approved' });
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
  const pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push('dashboard: ' + e.message));
  page.on('dialog', (d) => d.accept(d.type() === 'prompt' ? 'e2e: robot stationary, evidence checked' : undefined));
  await page.addInitScript((t) => sessionStorage.setItem('fleet_token', t), token);
  await page.goto(base + '/');
  await until(async () => (await robot())?.online, 'mock robot online');
  await lease();

  const text = (sel) => page.textContent(sel, { timeout: 1000 });
  const motion = () => text('#distMotionState');
  const reasons = () => text('#distMotionReasons');
  const mapState = () => text('#distCentralMapState');
  const mapping = () => text('#distMappingState');
  const opButton = (op) => `[data-dist-op="${op}"]`;
  const openControl = async () => { await page.click('#navTabs [data-tab="control"]', { timeout: 3000 }); };
  const shot = async (n) => { await page.locator('#distributedOpsCard').scrollIntoViewIfNeeded().catch(() => {}); await page.screenshot({ path: path.join(out, n + '.png') }); };
  const pickGoal = async () => {
    await openControl();
    const box = await page.locator('#map').boundingBox({ timeout: 3000 });
    must(box, 'map canvas not visible');
    await sleep(800);
    await page.mouse.click(box.x + box.width * 0.62, box.y + box.height * 0.5);
    await page.waitForSelector('#goalDrawerBackdrop:not(.hidden)', { timeout: 3000 });
    await page.check('#goalConfirmed');
  };
  const closeDrawer = async () => { await page.keyboard.press('Escape'); await sleep(200); };
  afterFailure = closeDrawer;
  // 복구(admin) 버튼은 임무 표가 있는 Fleet / RMF 탭에만 있다.
  const recoverButton = async (id) => {
    await page.click('#navTabs [data-tab="rmf"]', { timeout: 3000 });
    return page.locator(`[data-recover-mission="${id}"]:visible`).first();
  };
  const press = async (op) => { await openControl(); await until(() => page.isEnabled(opButton(op)), op + ' enabled'); await page.click(opButton(op), { timeout: 3000 }); };
  const cancelButton = (id) => page.locator(`[data-cancel="${id}"]:visible`).first();
  const noMissionButton = async () => { await pickGoal(); await sleep(1500); const on = await page.isEnabled('#mcreate'); await closeDrawer(); return !on; };
  let first, nav0;

  await step('V01 저장 지도 선택은 적용으로 표시하지 않고 이동·arm 차단', async () => {
    await openControl();
    await page.fill('#distMapVersion', mapVersionId);
    await until(() => page.isEnabled('#distMapSelect'), 'select enabled');
    await page.click('#distMapSelect');
    await until(async () => (await mapState()).includes('적용되지 않음'), 'selected not applied');
    must((await text('#distMapInstructions')).includes('map_id:='), 'no launch instructions');
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('SAVED_MAP_SELECTED_NOT_APPLIED'), 'blocked');
    must(!(await mapState()).includes('확인됨'), 'shown as applied');
    must(await page.isDisabled(opButton('arm')) && await page.isDisabled(opButton('mapping_start')), 'arm/mapping enabled');
    must(await noMissionButton(), 'mission button enabled before apply');
    await shot('v01_selected');
  });
  await step('V02 Central 격자 불일치 → 차단과 차이 표시', async () => {
    order({ apply: { corrupt: true } });
    await until(async () => (await mapState()).includes('다름') && (await mapState()).includes('CONTENT'), 'mismatch shown');
    must((await motion()) === 'BLOCKED', 'not blocked');
    must(await noMissionButton(), 'mission button enabled on mismatch');
    await shot('v02_mismatch');
  });
  await step('V03 위치추정 미확정 → 차단', async () => {
    order({ apply: { corrupt: false, localized: false } });
    await until(async () => (await mapState()).includes('위치추정 미확정'), 'unlocalized shown');
    must((await motion()) === 'BLOCKED', 'not blocked');
    must(await noMissionButton(), 'mission button enabled while unlocalized');
    const r = await api('/missions', { robot_id: 'R', goal: { frame_id: 'map', x: 0, y: 0, yaw_rad: 0 }, idempotency_key: 'v03' });
    must(r.http >= 400 && (await missions()).length === 0, 'API accepted a mission: ' + r.http);
  });
  await step('V04 일치+위치 확정 → 확인됨, 지도 클릭 임무 1건 실행', async () => {
    order({ apply: { corrupt: false, localized: true } });
    await until(async () => (await mapState()).includes('위치추정 확인됨'), 'ready shown');
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible');
    await shot('v04_ready');
    await pickGoal(); await until(() => page.isEnabled('#mcreate'), 'create enabled'); await page.click('#mcreate');
    first = await until(async () => (await missions()).find((x) => x.status === 'EXECUTING'), 'executing');
    await closeDrawer();
    must(count('navigate_to_pose') === 1, 'nav count ' + count('navigate_to_pose'));
  });
  await step('V05 게이트 재시작 → UNKNOWN, 신규 이동·arm 차단, 증거 유실 표시', async () => {
    order({ central: { central_session: 'cs-2' }, gate: { armed: false, arm_id: null, state: 'IDLE' }, active: null, cancel_mode: 'nothing' });
    await until(async () => (await missions()).find((x) => x.mission_id === first.mission_id && x.status === 'RECONCILIATION_REQUIRED'), 'unknown');
    await openControl();
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('PREVIOUS_MISSION_OUTCOME_UNKNOWN'), 'blocked reason');
    must((await robot()).reconciliation_required === true, 'robot not flagged');
    must(await page.isDisabled(opButton('arm')), 'arm enabled while unknown');
    must(await noMissionButton(), 'mission button enabled while unknown');
    await until(async () => (await page.content()).includes('게이트 재시작'), 'evidence-loss note');
    await shot('v05_unknown');
  });
  await step('V06 UNKNOWN·정리 필요 상태에서 정지 요청 전달', async () => {
    const before = [count('distributed_op', 'disarm'), count('distributed_op', 'mapping_stop')];
    await press('disarm');
    await until(() => count('distributed_op', 'disarm') === before[0] + 1, 'disarm delivered');
    await press('mapping_stop');
    await until(() => count('distributed_op', 'mapping_stop') === before[1] + 1, 'stop delivered');
    must(count('navigate_to_pose') === 1, 'navigation delivered');
  });
  await step('V07 취소 1회 → 명령 1개, 자동 반복 없음, 결과 불명 유지', async () => {
    await openControl();
    await until(() => cancelButton(first.mission_id).isEnabled(), 'cancel button');
    await cancelButton(first.mission_id).click();
    await until(() => count('cancel_mission') === 1, 'cancel delivered');
    await until(async () => (await page.content()).includes('Agent가 추적 중인 목표 없음'), 'nothing-to-cancel note');
    await sleep(9000);
    must(count('cancel_mission') === 1, 'cancel repeated: ' + count('cancel_mission'));
    must((await missions()).find((x) => x.mission_id === first.mission_id).status === 'RECONCILIATION_REQUIRED', 'status changed');
    await shot('v07_cancel_once');
  });
  await step('V08 사람의 재시도는 가능하고 연타해도 1개만 추가', async () => {
    const button = cancelButton(first.mission_id);
    await until(() => button.isEnabled(), 'enabled again');
    await button.click().catch(() => {}); await button.click({ timeout: 800 }).catch(() => {}); await button.click({ timeout: 800 }).catch(() => {});
    await until(() => count('cancel_mission') === 2, 'second cancel');
    await sleep(3000);
    must(count('cancel_mission') === 2, 'extra cancels: ' + count('cancel_mission'));
  });
  await step('V09 종료 증거 없는 복구는 거부, 증거가 있으면 그 결과로만 종료', async () => {
    const recover = await recoverButton(first.mission_id);
    await recover.click({ timeout: 4000 });
    await until(async () => ((await text('#merr')) || '').startsWith('복구 거부'), 'refusal shown');
    must((await missions()).find((x) => x.mission_id === first.mission_id).status === 'RECONCILIATION_REQUIRED', 'closed without evidence');
    order({ evidence: 'CANCELED' });
    await sleep(1500);
    must((await missions()).find((x) => x.mission_id === first.mission_id).status === 'RECONCILIATION_REQUIRED', 'closed automatically by evidence');
    await recover.click({ timeout: 4000 });
    await until(async () => (await missions()).find((x) => x.mission_id === first.mission_id && x.status === 'CANCELED'), 'recovered');
    order({ evidence: null, cancel_mode: 'confirm' });
    nav0 = count('navigate_to_pose'); await sleep(2000);
    must(count('navigate_to_pose') === nav0, 'goal resent after recovery');
  });
  await step('V10 선택 중 맵핑 시작 잠김 → 선택 해제 → arm·START', async () => {
    await lease();
    await openControl();
    must(await page.isDisabled(opButton('mapping_start')), 'mapping start enabled with selection');
    await page.click('#distMapClear');
    await until(async () => (await mapState()).includes('선택 없음'), 'cleared');
    order({ map: 2 });
    await press('arm');
    await until(async () => (await robot()).distributed.goal_gate.armed === true, 'armed');
    await press('mapping_start');
    await until(async () => (await mapping()).includes('맵핑 진행 중'), 'running');
    await until(async () => (await reasons()).includes('MAPPING_ACTIVE:RUNNING'), 'nav blocked');
    must(await page.isDisabled(opButton('save')), 'save enabled while running');
  });
  await step('V11 PAUSE 요청≠정지 확인, PAUSED에서 이동 차단·SAVE', async () => {
    await press('mapping_pause');
    await until(async () => (await mapping()).includes('정지 확인 전'), 'pause requested shown');
    must(!(await text('#distOpResults')).match(/mapping_pause: 성공/), 'success before evidence');
    await until(async () => (await mapping()).includes('세션 유지'), 'paused', 12000);
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('MAPPING_PAUSED_SESSION_OPEN'), 'paused blocks');
    await page.fill('#distSaveName', 'e2e_floor');
    await press('save');
    await until(async () => /save: 성공/.test(await text('#distOpResults')), 'save success');
    await shot('v11_paused_saved');
  });
  await step('V12 RESUME → STOP → 이동 접수 가능', async () => {
    await press('mapping_resume');
    await until(async () => (await mapping()).includes('맵핑 진행 중'), 'resumed');
    await press('mapping_stop');
    await until(async () => (await mapping()).includes('맵핑 종료됨'), 'stopped', 12000);
    order({ map: 3 });
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible', 12000);
  });
  await step('V12b 접수 뒤 무결과 취소 → 간격 후 관리자 재요청 1건, 연타 무시, Disarm 열림, E-Stop 아님 표시', async () => {
    await lease();
    must((await text('#distStopNotice')).includes('E-Stop)를 대신하지 않으며'), 'no software-stop notice');
    await pickGoal(); await until(() => page.isEnabled('#mcreate'), 'enabled'); await page.click('#mcreate');
    const m = await until(async () => (await missions()).find((x) => x.status === 'EXECUTING'), 'executing');
    await closeDrawer();
    order({ cancel_mode: 'silent' });
    const before = count('cancel_mission');
    await openControl();
    const button = cancelButton(m.mission_id);
    await until(() => button.isEnabled(), 'cancel enabled');
    await button.click();
    await until(() => count('cancel_mission') === before + 1, 'first cancel');
    await until(async () => (await button.isDisabled()), 'locked inside interval', 3000);
    must(!(await page.isDisabled(opButton('disarm'))), 'disarm locked by pending cancel');
    await until(() => button.isEnabled(), 'manual retry opened', 12000);
    must((await page.content()).includes('관리자가 다시 요청할 수 있습니다'), 'no retry note');
    await button.click(); await button.click({ timeout: 700 }).catch(() => {}); await button.click({ timeout: 700 }).catch(() => {});
    await until(() => count('cancel_mission') === before + 2, 'second cancel');
    await sleep(3000);
    must(count('cancel_mission') === before + 2, 'extra cancels: ' + (count('cancel_mission') - before));
    must((await missions()).find((x) => x.mission_id === m.mission_id).status === 'CANCELING', 'closed without evidence');
    await shot('v12b_manual_retry');
    order({ cancel_mode: 'confirm' });
    await until(() => button.isEnabled(), 'retry again', 12000); await button.click();
    await until(async () => (await missions()).find((x) => x.mission_id === m.mission_id && x.status === 'CANCELED'), 'canceled by terminal result');
  });
  await step('V13 Agent 단절 → 결과 불명, 재접속 뒤 자동 재개 없음', async () => {
    await lease();
    await pickGoal(); await until(() => page.isEnabled('#mcreate'), 'enabled'); await page.click('#mcreate');
    const running = await until(async () => (await missions()).find((x) => x.status === 'EXECUTING'), 'executing');
    await closeDrawer();
    const before = count('navigate_to_pose');
    order({ paused: true, active: null, gate: { state: 'IDLE' } });
    await until(async () => (await missions()).find((x) => x.mission_id === running.mission_id && x.status === 'RECONCILIATION_REQUIRED'), 'unknown after silence', 15000);
    order({ paused: false });
    await until(async () => (await robot()).online, 'online again');
    await sleep(6000);
    must(count('navigate_to_pose') === before, 'goal resent');
    must((await missions()).find((x) => x.mission_id === running.mission_id).status === 'RECONCILIATION_REQUIRED', 'resumed or closed');
    must(await noMissionButton(), 'new mission allowed');
    order({ evidence: 'CANCELED' }); await sleep(1500);
    const recover = await recoverButton(running.mission_id);
    await recover.click({ timeout: 4000 });
    await until(async () => (await missions()).find((x) => x.mission_id === running.mission_id && x.status === 'CANCELED'), 'recovered');
    order({ evidence: null });
  });
  await step('V14 서버 재시작 뒤에도 임무 재전송·자동 출발 없음', async () => {
    const before = [count('navigate_to_pose'), (await missions()).length];
    await stopServer();
    await until(async () => (await motion()) === 'UNKNOWN', 'unknown while down', 12000);
    must((await page.$$eval('[data-dist-op]', (b) => b.filter((x) => !x.disabled).length)) === 0, 'buttons enabled while down');
    must(await page.isDisabled('#distMapSelect'), 'map select enabled while down');
    must((await mapState()) === '저장 지도 상태 미확인', 'stale map state shown');
    await startServer(false);
    await until(async () => (await robot())?.online, 'online');
    await sleep(6000);
    must(count('navigate_to_pose') === before[0] && (await missions()).length === before[1], 'mission created or resent');
  });

  // ---- 방문객 ----
  let vpage, destId;
  const visitorContext = await browser.newContext({ viewport: { width: 375, height: 812 }, isMobile: true, hasTouch: true });
  const guideSvc = () => page.getAttribute('[data-gp="svc"]', 'data-effective');
  const card = async (sel) => { await openControl(); await page.locator(sel).scrollIntoViewIfNeeded(); };
  const prepareSaved = async () => {
    await lease();
    // 앞 단계의 모의 Central은 선택 해제 뒤에도 저장 지도 이름을 계속 보고한다. 다른 지도를 돌리는 상태로 되돌려 '선택≠적용'부터 다시 확인한다.
    order({ central: { map_id: 'floor-a', map_version: 'v1' } });
    await openControl();
    await page.fill('#distMapVersion', mapVersionId);
    await until(() => page.isEnabled('#distMapSelect'), 'select enabled');
    await page.click('#distMapSelect');
    await until(async () => (await mapState()).includes('적용되지 않음'), 'selected');
    order({ apply: { corrupt: false, localized: true }, gate: { armed: true, arm_id: 'arm-v', mapping: 'IDLE', state: 'IDLE' } });
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible');
  };
  const destinations = async () => (await api('/guide/destinations')).destinations || [];
  await step('D01 목적지 등록(API 직접 호출, 화면 시험 아님)', async () => {
    await prepareSaved();
    const d = await api('/guide/destinations', { name: 'API desk', map_version_id: mapVersionId, x: 0.4, y: 0.1, area_id: 'ar1' });
    must(d.destination_id, 'destination: ' + JSON.stringify(d.error));
  });
  await step('D02 목적지 등록(실제 화면: 지도 클릭 → 추가 버튼)', async () => {
    await pickGoal(); await closeDrawer();
    await card('[data-gp="add"]');
    await page.fill('[data-gp="name"]', 'Screen desk'); await page.fill('[data-gp="area"]', 'ar1');
    await page.click('[data-gp="add"]');
    await until(async () => (await text('[data-gp="result"]')).includes('목적지 추가'), 'added: ' + (await text('[data-gp="result"]')));
    const found = (await destinations()).find((x) => x.name === 'Screen desk');
    must(found && found.map_version_id === mapVersionId, 'not bound to the verified map');
    destId = found.destination_id;
  });
  await step('D03 저장 지도 미확인이면 화면 목적지 추가 거부', async () => {
    order({ apply: { corrupt: false, localized: false } });
    await until(async () => (await mapState()).includes('위치추정 미확정'), 'unlocalized');
    const before = (await destinations()).length;
    await card('[data-gp="add"]'); await page.fill('[data-gp="name"]', 'Blocked desk'); await page.click('[data-gp="add"]');
    await until(async () => (await text('[data-gp="result"]')).includes('READY'), 'refusal shown');
    must((await destinations()).length === before, 'destination added while unverified');
    order({ apply: { corrupt: false, localized: true } });
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible', 12000);
  });
  await step('V15 방문객 안내 기본 OFF: 서비스를 열어도 이용 불가, 임무 0', async () => {
    await card('[data-gp="open"]'); await page.click('[data-gp="open"]');
    await until(async () => (await text('[data-gp="result"]')).includes('반영됨'), 'opened');
    await page.click('[data-gp="issue"]');
    const url = await until(() => page.textContent('[data-gp="url"]', { timeout: 500 }), 'visitor link');
    await page.evaluate(() => { document.querySelector('[data-gp="qr"]').textContent = ''; });     // 화면 캡처에 token을 남기지 않는다
    must(url.startsWith(`http://127.0.0.1:${VPORT}/visitor.html#t=`), 'unexpected visitor origin');
    vpage = await visitorContext.newPage();
    vpage.on('pageerror', (e) => pageErrors.push('visitor: ' + e.message));
    vpage.on('dialog', (x) => x.accept());
    await vpage.goto(url);
    await until(async () => (await vpage.getAttribute(`[data-dest="${destId}"]`, 'data-available', { timeout: 500 })) === 'false', 'unavailable');
    must(await vpage.isDisabled(`[data-go="${destId}"]`), 'request button enabled');
    must(!(await vpage.url()).includes('#t='), 'token left in address bar');
    await vpage.screenshot({ path: path.join(out, 'v15_visitor_off.png') });
    must((await missions()).filter((m) => !m.terminal).length === 0, 'mission created');
  });
  await step('V16 켠 구성: arm 없이는 서비스 시작 거부', async () => {
    await stopServer(); await startServer(true);
    await until(async () => (await robot())?.online, 'online');
    await lease();
    order({ gate: { armed: false, arm_id: null } });
    await until(async () => (await motion()) === 'BLOCKED', 'disarmed');
    await card('[data-gp="open"]'); await page.click('[data-gp="open"]');
    await until(async () => (await text('[data-gp="result"]')).includes('거부'), 'refused');
    await vpage.reload();
    await until(async () => (await vpage.getAttribute(`[data-dest="${destId}"]`, 'data-available', { timeout: 500 })) === 'false', 'still unavailable');
  });
  await step('V17 관리자 arm 뒤 승인 → 방문객 요청 1건 = 임무 1건 → 취소', async () => {
    order({ gate: { armed: true, arm_id: 'arm-ok', state: 'IDLE' }, apply: { corrupt: false, localized: true } });
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible', 12000);
    await card('[data-gp="open"]'); await page.click('[data-gp="open"]');
    await until(async () => (await guideSvc()) === 'true', 'service effective');
    const before = count('navigate_to_pose');
    await vpage.reload();
    await until(() => vpage.isEnabled(`[data-go="${destId}"]`), 'destination enabled', 15000);
    await vpage.tap(`[data-go="${destId}"]`);
    await until(async () => (await vpage.textContent('#vReqStatus')).includes('안내 중'), 'in progress', 15000);
    must(count('navigate_to_pose') === before + 1, 'nav count');
    must(!(await vpage.content()).includes('m_'), 'internal mission id shown');
    await vpage.screenshot({ path: path.join(out, 'v17_visitor_running.png') });
    await vpage.tap('#vCancel');
    await until(async () => (await vpage.textContent('#vReqStatus')).includes('취소됨'), 'canceled', 15000);
  });
  await step('V18 승인 뒤 disarm → 옛 화면의 요청도 거부, 다시 arm만 하면 계속 불가(재승인 필요)', async () => {
    const before = count('navigate_to_pose');
    const open = async () => (await missions()).filter((m) => !m.terminal).length;
    await vpage.tap('#vAgain');
    await until(() => vpage.isEnabled(`[data-go="${destId}"]`), 'list shown while approved', 15000);
    await lease();
    await press('disarm');
    await until(async () => (await robot()).distributed.goal_gate.armed === false, 'disarmed');
    // 화면이 갱신되기 전의 옛 버튼과 같은 요청을 직접 보낸다. 화면 상태와 무관하게 서버가 지금 상태로 거부해야 한다.
    const stale = await vpage.evaluate(async (dest) => {
      const key = Object.keys(localStorage).find((k) => k.startsWith('visitor_session:'));
      const r = await fetch('/api/v1/visitor/requests', { method: 'POST', body: JSON.stringify({ destination_id: dest }),
        headers: { Authorization: 'Visitor ' + sessionStorage.getItem('visitor_token'), 'X-Visitor-Session': localStorage.getItem(key), 'Content-Type': 'application/json' } });
      return { http: r.status, body: await r.json() };
    }, destId);
    must(stale.http >= 400 || ['UNAVAILABLE', 'FAILED'].includes(stale.body.status), 'stale request accepted: ' + stale.http + ' ' + stale.body.status);
    await sleep(2000);
    must(count('navigate_to_pose') === before && (await open()) === 0, 'mission started from stale page');
    // 목록은 새로 읽지 않아도 주기 갱신으로 '이용 불가'가 되어야 한다.
    await until(() => vpage.isDisabled(`[data-go="${destId}"]`), 'list refreshed itself', 15000);
    await vpage.reload();
    await until(() => vpage.isDisabled(`[data-go="${destId}"]`), 'unavailable after disarm', 15000);
    order({ gate: { armed: true, arm_id: 'arm-new' } });
    await until(async () => (await robot()).distributed.goal_gate.arm_id === 'arm-new', 're-armed');
    await sleep(2000); await vpage.reload(); await sleep(1500);
    must(await vpage.isDisabled(`[data-go="${destId}"]`), 'available without re-approval');
    must(count('navigate_to_pose') === before && (await open()) === 0, 'mission started');
    await vpage.screenshot({ path: path.join(out, 'v18_visitor_reapproval.png') });
  });
  await step('V20 안전 증거·위치 표시: 필수 증거 하나가 차단이면 접수 거부, 정상으로 돌아와도 임무는 생기지 않는다', async () => {
    await openControl(); await lease();
    const profile = (watchdog) => ({ profile: 'mock', drive_allowed_by_profile: true, required: ['safety', 'watchdog'], evidence: { safety: 'OK', watchdog } });
    order({ gate: { armed: true, arm_id: 'arm-ev', state: 'IDLE', safety_profile: profile('EDGE_WATCHDOG_STATUS_STALE') } });
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('NEW_GOAL_EVIDENCE:watchdog'), 'blocked by evidence', 12000);
    must((await text('#distEvidence')).includes('모터 감시기: 차단'), 'evidence row');
    must((await text('#distLocation')).includes('1F'), 'floor label');
    const count0 = (await missions()).length;
    const goal = { robot_id: 'R', goal: { frame_id: 'map', x: 0, y: 0, yaw_rad: 0 }, idempotency_key: 'v20' };
    const lk = await lease(), shown = (await robot()).distributed;
    const r = await api('/missions', { ...goal, lease_id: lk.lease_id, lease_epoch: lk.epoch, map_id: shown.map_id, map_version: shown.map_version });
    must(r.http === 409 && r.error?.code === 'safety_evidence_not_ready', 'API answer: ' + r.http + ' ' + r.error?.code);
    await shot('v20_evidence');
    order({ gate: { safety_profile: profile('OK') } });
    await until(async () => !(await reasons()).includes('NEW_GOAL_EVIDENCE'), 'evidence recovered', 12000);
    await sleep(2000);
    must((await missions()).length === count0, 'mission appeared by itself');
  });
  // ---- V21–V24: V18 수정의 재확인(기존 단계의 판정은 바꾸지 않고 뒤에 더한다) ----
  const approveGuide = async () => {
    await openControl(); await lease();
    const armId = 'arm-guide-' + Date.now();
    order({ gate: { armed: true, arm_id: armId, state: 'IDLE' } });
    // 서버가 새 승인 번호를 받은 뒤에 서비스를 연다. 화면은 이전 승인으로도 '접수 가능'일 수 있다.
    await until(async () => (await robot()).distributed.goal_gate.arm_id === armId, 'new arm reported', 12000);
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible', 12000);
    await card('[data-gp="open"]'); await page.click('[data-gp="open"]');
    await until(async () => (await guideSvc()) === 'true', 'service effective');
  };
  const go = () => `[data-go="${destId}"]`;
  const status = () => vpage.textContent('#vReqStatus', { timeout: 1000 });
  const openMissions = async () => (await missions()).filter((m) => !m.terminal).length;
  const guideRows = async () => (await api('/guide/requests?limit=200')).requests.length;
  const direct = (session) => vpage.evaluate(async ([dest, other]) => {
    const key = Object.keys(localStorage).find((k) => k.startsWith('visitor_session:'));
    const r = await fetch('/api/v1/visitor/requests', { method: 'POST', body: JSON.stringify({ destination_id: dest }),
      headers: { Authorization: 'Visitor ' + sessionStorage.getItem('visitor_token'), 'X-Visitor-Session': other || localStorage.getItem(key), 'Content-Type': 'application/json' } });
    const body = await r.json();
    return { http: r.status, code: body.error && body.error.code, status: body.status };
  }, [destId, session || null]);
  const finishRequest = async () => {
    await vpage.tap('#vCancel');
    await until(async () => (await status()).includes('취소됨'), 'canceled', 15000);
    await until(async () => (await openMissions()) === 0, 'mission closed', 15000);
    await vpage.tap('#vAgain');
  };

  await step('V21 요청 뒤 목록으로 돌아오면 버튼 복구, 같은 목록이 다시 와도 유지, 다시 요청 가능', async () => {
    await approveGuide();
    await until(() => vpage.isEnabled(go()), 'enabled by list refresh', 15000);
    const nav = count('navigate_to_pose');
    await vpage.tap(go());
    await until(async () => (await status()).includes('안내 중'), 'in progress', 15000);
    await finishRequest();
    await until(() => vpage.isEnabled(go()), 'button restored after returning to list', 15000);
    let reads = 0;
    const seen = (r) => { if (r.url().includes('/api/v1/visitor/destinations')) reads++; };
    vpage.on('response', seen);
    const samples = [];
    for (let i = 0; i < 22; i++) { await sleep(500); samples.push(await vpage.isEnabled(go())); }
    vpage.off('response', seen);
    must(reads >= 2, 'list was not re-read: ' + reads);
    must(samples.every(Boolean), 'button became disabled with unchanged data');
    await vpage.tap(go());
    await until(async () => (await status()).includes('안내 중'), 'second request in progress', 15000);
    must(count('navigate_to_pose') === nav + 2, 'nav count ' + (count('navigate_to_pose') - nav));
    await finishRequest();
    await until(() => vpage.isEnabled(go()), 'button restored again', 15000);
  });
  await step('V22 연타·같은 세션 재요청·다른 세션·새로고침에도 안내 임무는 1건', async () => {
    const nav = count('navigate_to_pose'), rows = await guideRows();
    await vpage.evaluate((dest) => { const b = document.querySelector(`[data-go="${dest}"]`); b.click(); b.click(); }, destId);
    await until(async () => (await status()).includes('안내 중'), 'in progress', 15000);
    await sleep(2000);
    must(count('navigate_to_pose') === nav + 1 && (await guideRows()) === rows + 1, 'double click made more than one request');
    const same = await direct(null);
    must(same.http === 409 && same.code === 'request_active', 'same session: ' + JSON.stringify(same));
    const other = await direct('o'.repeat(20));
    must(['UNAVAILABLE', 'FAILED'].includes(other.status) || other.http >= 400, 'other session accepted: ' + JSON.stringify(other));
    await vpage.reload();
    await until(async () => (await status()).includes('안내 중'), 'request view after reload', 15000);
    await sleep(2000);
    must(count('navigate_to_pose') === nav + 1 && (await openMissions()) === 1, 'duplicate mission');
    await finishRequest();
  });
  await step('V23 늦게 도착한 옛 목록은 disarm 뒤의 이용 불가 표시를 되돌리지 않는다', async () => {
    await until(() => vpage.isEnabled(go()), 'enabled before disarm', 15000);
    let release, fetched, held = false;
    const gate = new Promise((r) => { release = r; });
    const got = new Promise((r) => { fetched = r; });
    await vpage.route('**/api/v1/visitor/destinations?*', async (route) => {
      if (held || new URL(route.request().url()).searchParams.get('q') !== 'Scr') return route.continue();
      held = true;
      const response = await route.fetch();                       // 승인 상태에서 만든 응답을 붙잡는다
      fetched((await response.json()).destinations.some((d) => d.available));
      await gate;
      return route.fulfill({ response });
    });
    try {
      await vpage.fill('#vSearch', 'Scr');
      must(await Promise.race([got, sleep(10000).then(() => null)]) === true, 'held response was not an available list');
      await press('disarm');
      await until(async () => (await robot()).distributed.goal_gate.armed === false, 'disarmed');
      await vpage.fill('#vSearch', 'Screen');
      await until(() => vpage.isDisabled(go()), 'newer list shows unavailable', 15000);
      release();
      for (let i = 0; i < 20; i++) { await sleep(50); must(await vpage.isDisabled(go()), 'stale response re-enabled the button'); }
    } finally { release(); await vpage.unroute('**/api/v1/visitor/destinations?*'); }
    await vpage.fill('#vSearch', '');
    const stale = await direct(null);
    must(stale.http >= 400 || ['UNAVAILABLE', 'FAILED'].includes(stale.status), 'request accepted after disarm');
    must((await openMissions()) === 0, 'mission created after disarm');
  });
  await step('V24 연결 단절: 버튼 잠금·상태 미확인 표시, 재접속 뒤 자동 요청·재전송 없음', async () => {
    await vpage.reload();
    await approveGuide();
    await until(() => vpage.isEnabled(go()), 'enabled', 15000);
    const nav = count('navigate_to_pose'), rows = await guideRows();
    await vpage.route('**/api/v1/visitor/**', (route) => route.abort());
    await until(async () => (await vpage.textContent('#vService')).includes('연결 끊김'), 'disconnect shown', 15000);
    must(await vpage.isDisabled(go()), 'button enabled while disconnected');
    await vpage.evaluate((dest) => document.querySelector(`[data-go="${dest}"]`).click(), destId);
    await vpage.unroute('**/api/v1/visitor/**');
    await until(() => vpage.isEnabled(go()), 'restored from server data', 15000);
    await sleep(6000);
    must(count('navigate_to_pose') === nav && (await guideRows()) === rows, 'request sent without a visitor action');
    // 요청 전송 중 단절: 접수 여부를 모른다고 알리고 다시 보내지 않는다.
    let posts = 0;
    await vpage.route('**/api/v1/visitor/requests', (route) => { if (route.request().method() !== 'POST') return route.continue(); posts++; return route.abort(); });
    await vpage.tap(go());
    await until(async () => (await vpage.textContent('#vError')).includes('접수 여부'), 'unknown outcome message', 15000);
    await sleep(6000);
    must((await vpage.textContent('#vError')).includes('접수 여부'), 'D-a: unknown outcome message cleared by list refresh');
    await vpage.route('**/api/v1/visitor/**', (route) => route.abort());       // 목록 갱신까지 실패해도 남아야 한다
    await until(async () => (await vpage.textContent('#vService')).includes('연결 끊김'), 'disconnect shown after failed request', 15000);
    must((await vpage.textContent('#vError')).includes('접수 여부'), 'D-a: unknown outcome message replaced by list error');
    await vpage.unroute('**/api/v1/visitor/**');
    await vpage.unroute('**/api/v1/visitor/requests');
    must(posts === 1 && count('navigate_to_pose') === nav, 'resent after failure: ' + posts);
    // 안내 중 단절: 이전 상태를 현재로 보이지 않고 취소 버튼을 잠근다. 재접속해도 임무가 늘지 않는다.
    await until(() => vpage.isEnabled(go()), 'enabled again', 15000);
    await vpage.tap(go());
    await until(async () => (await status()).includes('안내 중'), 'in progress', 15000);
    must(!(await vpage.textContent('#vError')).includes('접수 여부'), 'D-a: old message kept after a new accepted request');
    await vpage.route('**/api/v1/visitor/**', (route) => route.abort());
    await until(async () => (await vpage.textContent('#vService')).includes('상태 미확인'), 'status unknown shown', 15000);
    must(await vpage.isDisabled('#vCancel'), 'cancel enabled while disconnected');
    await vpage.unroute('**/api/v1/visitor/**');
    await until(async () => await vpage.isEnabled('#vCancel'), 'cancel restored', 20000);
    await until(async () => !(await vpage.textContent('#vService')).includes('연결 끊김'), 'D-b: header still says disconnected', 15000);
    must((await status()).includes('안내 중'), 'D-b: status not refreshed after reconnect');
    must((await vpage.textContent('#vService')).includes('로봇 상태 확인 아님'), 'D-b: reconnect notice reads as robot state confirmation');
    must(count('navigate_to_pose') === nav + 1 && (await openMissions()) === 1, 'mission count changed on reconnect');
    await finishRequest();
  });
  // ---- V25·V26: 요청 전송 중 단절 → 전송 실패 → 잠금 유지, 복구 뒤에는 서버의 지금 조건으로만 다시 열린다 ----
  const listPaths = ['**/api/v1/visitor/catalog*', '**/api/v1/visitor/destinations*'];
  const cutList = async () => { for (const p of listPaths) await vpage.route(p, (route) => route.abort()); };
  const restoreList = async () => { for (const p of listPaths) await vpage.unroute(p); };
  const serviceText = () => vpage.textContent('#vService', { timeout: 1000 });
  // 요청 POST를 붙잡은 채 목록 연결을 끊고, 화면이 단절을 표시한 뒤에 POST를 실패시킨다.
  const failRequestWhileDisconnected = async (during) => {
    let hold, posts = 0;
    const held = new Promise((r) => { hold = r; });
    await vpage.route('**/api/v1/visitor/requests', (route) => { if (route.request().method() !== 'POST') return route.continue(); posts++; hold(route); });
    await vpage.tap(go());
    const pending = await Promise.race([held, sleep(10000).then(() => null)]);
    must(pending, 'setup: request was not sent');
    await cutList();
    await until(async () => (await serviceText()).includes('연결 끊김') && (await vpage.isDisabled(go())), 'setup: disconnect locked the button', 15000);
    await pending.abort();
    await until(async () => (await vpage.textContent('#vError')).includes('접수 여부'), 'unknown outcome message', 15000);
    for (let i = 0; i < 30; i++) { must(await vpage.isDisabled(go()), 'request failure re-enabled the button while disconnected'); await sleep(100); }
    must((await serviceText()).includes('연결 끊김'), 'disconnect notice lost');
    await vpage.evaluate((dest) => document.querySelector(`[data-go="${dest}"]`).click(), destId);
    if (during) await during();
    await sleep(6000);                                   // 목록 갱신이 한 번 더 실패해도 잠금과 경고가 남는다
    must(await vpage.isDisabled(go()), 'button opened while still disconnected');
    must((await vpage.textContent('#vError')).includes('접수 여부'), 'warning lost while disconnected');
    await vpage.unroute('**/api/v1/visitor/requests');
    must(posts === 1, 'request resent: ' + posts);
  };

  await step('V25 전송 중 단절·전송 실패에도 버튼 잠금 유지, 복구 뒤 조건이 유효하면 다시 활성(양성 대조)', async () => {
    await vpage.reload();
    await approveGuide();
    await until(() => vpage.isEnabled(go()), 'setup: enabled', 15000);
    const nav = count('navigate_to_pose'), rows = await guideRows();
    await failRequestWhileDisconnected();
    await restoreList();
    await until(async () => !(await serviceText()).includes('연결 끊김') && (await vpage.isEnabled(go())), 'valid conditions did not re-enable the button', 15000);
    must((await vpage.textContent('#vError')).includes('접수 여부'), 'warning cleared by reconnect');
    await sleep(3000);
    must(count('navigate_to_pose') === nav && (await guideRows()) === rows && (await openMissions()) === 0, 'request or mission created without a visitor action');
  });
  await step('V26 단절 중 disarm: 연결이 복구돼도 승인 조건이 없으면 잠금 유지, 재승인 뒤에만 활성', async () => {
    await until(() => vpage.isEnabled(go()), 'setup: enabled', 15000);
    const nav = count('navigate_to_pose'), rows = await guideRows();
    await failRequestWhileDisconnected(async () => {
      await press('disarm');
      await until(async () => (await robot()).distributed.goal_gate.armed === false, 'setup: disarmed');
    });
    await restoreList();
    await until(async () => !(await serviceText()).includes('연결 끊김'), 'list reconnected', 15000);
    await sleep(6000);
    must(await vpage.isDisabled(go()), 'reconnect alone re-enabled the button without approval');
    must((await vpage.getAttribute(`[data-dest="${destId}"]`, 'data-available')) === 'false', 'server still offers the destination');
    must((await vpage.textContent('#vError')).includes('접수 여부'), 'warning cleared by reconnect');
    await approveGuide();
    await until(() => vpage.isEnabled(go()), 'new approval did not re-enable the button', 15000);
    await sleep(2000);
    must(count('navigate_to_pose') === nav && (await guideRows()) === rows && (await openMissions()) === 0, 'request or mission created without a visitor action');
  });
  await step('V27 단절 감지 전에 보낸 목록·카탈로그 응답이 늦게 와도 잠금·단절 표시 유지, 최신 응답 뒤에만 복구', async () => {
    await vpage.reload();
    await approveGuide();
    await until(() => vpage.isEnabled(go()), 'setup: enabled', 15000);
    const nav = count('navigate_to_pose'), rows = await guideRows();
    const destPath = '**/api/v1/visitor/destinations*', catPath = '**/api/v1/visitor/catalog*';
    // 표본 사이의 깜빡임도 잡도록, 화면이 바뀔 때마다 '열린 버튼'과 상단 문구를 기록한다.
    const watch = () => vpage.evaluate((dest) => {
      window.__seen = { opened: 0, service: [] };
      const check = () => {
        const b = document.querySelector(`[data-go="${dest}"]`);
        if (b && !b.disabled) window.__seen.opened++;
        window.__seen.service.push(document.getElementById('vService').textContent);
      };
      window.__watch = new MutationObserver(check);
      window.__watch.observe(document.body, { subtree: true, childList: true, characterData: true, attributes: true });
      check();
    }, destId);
    const stayedClosed = async (what) => {
      await sleep(2000);
      const s = await vpage.evaluate(() => { window.__watch.disconnect(); return window.__seen; });
      must(s.opened === 0, what + ': late response re-enabled the button');
      const other = s.service.filter((t) => !t.includes('연결 끊김'));
      must(!other.length, what + ': late response replaced the disconnect notice: ' + other[0]);
      must(await vpage.isDisabled(go()), what + ': button enabled after late response');
    };
    const detected = async () => (await serviceText()).includes('연결 끊김') && (await vpage.isDisabled(go()));

    // ① 늦은 목록 응답: 승인 상태에서 만든 목록을 붙잡고, 그 뒤의 요청을 모두 끊어 주기 갱신이 단절을 감지하게 한다.
    let release, got, held = false;
    const gate = new Promise((r) => { release = r; });
    const listHeld = new Promise((r) => { got = r; });
    await vpage.route(destPath, async (route) => {
      if (held) return route.abort();
      if (new URL(route.request().url()).searchParams.get('q') !== 'Scr') return route.continue();
      held = true;
      const response = await route.fetch();
      got((await response.json()).destinations.some((d) => d.available));
      await gate;
      return route.fulfill({ response });
    });
    await vpage.route(catPath, (route) => (held ? route.abort() : route.continue()));
    try {
      await vpage.fill('#vSearch', 'Scr');
      must(await Promise.race([listHeld, sleep(10000).then(() => null)]) === true, 'setup: held response was not an available list');
      await until(detected, 'setup: disconnect detected', 15000);
      await watch();
      release();
      await stayedClosed('late list');
    } finally { release(); await vpage.unroute(destPath); await vpage.unroute(catPath); }
    await until(async () => !(await serviceText()).includes('연결 끊김') && (await vpage.isEnabled(go())), 'latest response did not restore after late list', 15000);

    // ② 늦은 카탈로그 응답(상단 문구를 쓰는 응답): 단절은 방문객의 검색 조회 실패로 감지된다.
    let releaseCat, gotCat, heldCat = false;
    const catGate = new Promise((r) => { releaseCat = r; });
    const catHeld = new Promise((r) => { gotCat = r; });
    await vpage.route(catPath, async (route) => {
      if (heldCat) return route.abort();
      heldCat = true;
      const response = await route.fetch();
      gotCat(true);
      await catGate;
      return route.fulfill({ response });
    });
    await vpage.route(destPath, (route) => (heldCat ? route.abort() : route.continue()));
    try {
      must(await Promise.race([catHeld, sleep(15000).then(() => null)]) === true, 'setup: catalog request was not held');
      await vpage.fill('#vSearch', 'Screen');
      await until(detected, 'setup: disconnect detected by search failure', 10000);
      await watch();
      releaseCat();
      await stayedClosed('late catalog');
    } finally { releaseCat(); await vpage.unroute(destPath); await vpage.unroute(catPath); }
    await vpage.fill('#vSearch', '');
    await until(async () => !(await serviceText()).includes('연결 끊김') && (await vpage.isEnabled(go())), 'latest response did not restore after late catalog', 15000);
    await sleep(2000);
    must(count('navigate_to_pose') === nav && (await guideRows()) === rows && (await openMissions()) === 0, 'request or mission created without a visitor action');
  });
  await step('V19 화면 스크립트 오류 없음', async () => { must(!pageErrors.length, pageErrors.slice(0, 3).join(' / ')); });

  await browser.close();
  server.removeAllListeners('exit'); server.kill('SIGTERM');
  const n = (s) => results.filter((r) => r[1] === s).length;
  const commands = events.filter((e) => e.event === 'command').map((e) => e.type + (e.op ? ':' + e.op : ''));
  fs.writeFileSync(path.join(out, 'e2e_v2_result.json'), JSON.stringify({ pass: n('PASS'), fail: n('FAIL'), results, pageErrors, commands }, null, 1));
  console.log(`PASS ${n('PASS')} FAIL ${n('FAIL')}`);
  process.exit(n('FAIL') ? 1 : 0);
})().catch((e) => { console.error(e.message); if (server) server.kill('SIGKILL'); process.exit(2); });
