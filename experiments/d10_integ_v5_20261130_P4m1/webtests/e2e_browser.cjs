'use strict';
/* 실제 대시보드를 헤드리스 Chrome으로 조작하는 흐름 시험. 반드시 빈 네트워크 공간에서 돈다:
     unshare -rn sh -c 'ip link set lo up; node tests/e2e_browser.cjs <fleet_control> <임시 폴더> <결과 폴더>'
   PLAYWRIGHT_DIR: 이미 설치돼 있는 playwright-core 폴더(새로 설치하지 않는다). */
const fs = require('node:fs');
const path = require('node:path');
const { spawn } = require('node:child_process');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');

const [fc, work, out] = process.argv.slice(2).map((p) => path.resolve(p));
const PORT = 18999;
const base = `http://127.0.0.1:${PORT}`;
const events = [], results = [];
let server;

function startServer() {
  return new Promise((resolve, reject) => {
    server = spawn('python3', ['-s', '-B', path.join(__dirname, 'e2e_server.py'), fc, path.join(work, 'data'), String(PORT)], { stdio: ['pipe', 'pipe', 'pipe'] });
    let buffer = '';
    server.stdout.on('data', (d) => {
      buffer += d;
      let i;
      while ((i = buffer.indexOf('\n')) >= 0) {
        const line = buffer.slice(0, i); buffer = buffer.slice(i + 1);
        try { const e = JSON.parse(line); events.push(e); if (e.event === 'ready') resolve(); } catch (_) { /* 서버의 일반 로그 */ }
      }
    });
    server.stderr.on('data', (d) => fs.appendFileSync(path.join(out, 'e2e_server_stderr.log'), d));
    server.on('exit', (code) => reject(new Error('server exit ' + code)));
  });
}
const order = (o) => server.stdin.write(JSON.stringify(o) + '\n');
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, what, ms = 8000) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) { try { last = await fn(); if (last) return last; } catch (e) { last = e.message; } await sleep(200); }
  throw new Error(`timeout: ${what} (last: ${String(last).slice(0, 200)})`);
}
async function step(name, fn) {
  try { await fn(); results.push([name, 'PASS', '']); } catch (e) { results.push([name, 'FAIL', e.message.split('\n')[0].slice(0, 300)]); }
  console.log(results.at(-1).join(' | '));
}

(async () => {
  fs.mkdirSync(out, { recursive: true });
  await startServer();
  const token = fs.readFileSync(path.join(work, 'data', 'secrets', 'admin.token'), 'utf8').trim();
  const api = async (p, body) => {
    const r = await fetch(base + '/api/v1' + p, { method: body ? 'POST' : 'GET', headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' }, body: body ? JSON.stringify(body) : undefined });
    return r.json();
  };
  const missions = async () => (await api('/dashboard')).missions || [];
  const navCount = () => events.filter((e) => e.event === 'command' && e.type === 'navigate_to_pose').length;
  // 기본은 브라우저 sandbox를 켠다. Playwright는 chromiumSandbox가 true가 아니면 스스로 --no-sandbox를 붙인다(1.62.1 소스 확인).
  // 끄려면 사용자 승인 뒤 D5_CHROME_NO_SANDBOX=approved. sandbox로 시작하지 못하면 실패로 두고 자동으로 끄지 않는다.
  const browser = await chromium.launch({ executablePath: process.env.CHROME_BIN || '/usr/bin/google-chrome', headless: true, chromiumSandbox: process.env.D5_CHROME_NO_SANDBOX !== 'approved' });
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
  const pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push(e.message));
  page.on('dialog', (d) => d.accept());
  let lastPost = '';              // 실패 원인 기록용: 마지막 임무 POST의 상태·오류 코드(인증값은 남기지 않는다)
  page.on('response', async (r) => {
    if (r.request().method() !== 'POST' || !r.url().endsWith('/api/v1/missions')) return;
    try { const j = await r.json(); lastPost = `${r.status()} ${j.error ? j.error.code + ' ' + j.error.message : j.status}`; } catch (_) { lastPost = String(r.status()); }
  });
  await page.addInitScript((t) => sessionStorage.setItem('fleet_token', t), token);
  await page.goto(base + '/');
  await until(async () => (await api('/dashboard')).robots?.[0]?.online, 'mock robot online');
  const locked = await api('/robots/R/lock', { action: 'acquire', ttl_s: 300 });
  if (!locked.lease_id) throw new Error('lease not acquired: ' + JSON.stringify(locked.error));

  const motion = () => page.textContent('#distMotionState', { timeout: 500 });
  const reasons = () => page.textContent('#distMotionReasons', { timeout: 500 });
  const shot = (n) => page.screenshot({ path: path.join(out, n + '.png') });
  const openControl = async () => { await page.click('#navTabs [data-tab="control"]', { timeout: 3000 }); };
  const pickGoal = async () => {
    await openControl();
    const box = await page.locator('#map').boundingBox({ timeout: 3000 });
    if (!box) throw new Error('map canvas not visible');
    await sleep(800);
    await page.mouse.click(box.x + box.width * 0.52, box.y + box.height * 0.5);
    await page.waitForSelector('#goalDrawerBackdrop:not(.hidden)', { timeout: 3000 });
    await page.check('#goalConfirmed');
  };
  const closeDrawer = async () => { await page.keyboard.press('Escape'); };

  await step('01 분산 카드: 접수 가능 표시', async () => { await until(async () => (await motion()) === '임무 접수 가능', 'admissible'); });
  await step('02a 목표 창의 점검 항목이 분산 기준(차단 0건)', async () => {
    await until(async () => (await page.textContent('#safetyReadyBadge')).startsWith('보고 조건 충족'), 'ready badge');
  });
  await step('02 지도 클릭 → 임무 생성 버튼 활성', async () => {
    await pickGoal();
    await until(() => page.isEnabled('#mcreate'), 'create button enabled').catch(async (e) => { throw new Error(e.message + ' review=' + await page.textContent('#goalReview')); });
    await shot('e2e_goal_review');
  });
  await step('03 임무 전송 → 실행 중(성공 아님)', async () => {
    await page.click('#mcreate', { timeout: 2000 });
    const m = await until(async () => (await missions()).find((x) => x.status === 'EXECUTING'), 'executing')
      .catch(async (e) => { throw new Error(`${e.message} post=${lastPost} merr=${await page.textContent('#merr')} missions=${JSON.stringify((await missions()).map((x) => x.status))}`); });
    if (m.status === 'SUCCEEDED' || navCount() !== 1) throw new Error('unexpected ' + m.status + ' nav=' + navCount());
  });
  await closeDrawer().catch(() => {});
  await step('04 임무 중 맵핑 START 버튼 비활성', async () => { await until(() => page.isDisabled('[data-dist-op="mapping_start"]'), 'mapping start disabled'); });
  await step('05 취소 → CANCELED', async () => {
    const m = (await missions()).find((x) => !x.terminal);
    if (!m) throw new Error('no active mission');
    await api(`/missions/${m.mission_id}/cancel`, {});
    await until(async () => (await missions()).find((x) => x.mission_id === m.mission_id && x.status === 'CANCELED'), 'canceled');
  });
  await step('06 맵핑 START → 결과 확인 후 이동 BLOCKED', async () => {
    await openControl();
    await page.click('[data-dist-op="mapping_start"]', { timeout: 4000 });
    await until(async () => (await page.textContent('#distOpResults')).includes('성공'), 'op success');
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('MAPPING_ACTIVE:RUNNING'), 'blocked by mapping');
    await page.locator('#distributedOpsCard').scrollIntoViewIfNeeded(); await shot('e2e_mapping_blocked');
  });
  await step('07 맵핑 중 임무 생성 버튼 비활성', async () => { await pickGoal(); await sleep(1500); if (await page.isEnabled('#mcreate')) throw new Error('enabled during mapping'); });
  await closeDrawer().catch(() => {});
  await step('08 맵핑 STOP → 다시 접수 가능', async () => {
    await page.click('[data-dist-op="mapping_stop"]', { timeout: 4000 });
    await until(async () => (await motion()) === '임무 접수 가능', 'admissible again');
  });
  await step('09 지도 이름만 바뀌고 그림이 옛것 → BLOCKED', async () => {
    order({ central: { map_version: 'v2' } });
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('MAP_VIEW_STALE'), 'stale picture');
  });
  await step('10 새 지도 그림 도착 → 접수 가능', async () => { order({ map: 2 }); await until(async () => (await motion()) === '임무 접수 가능', 'new picture'); });
  await step('11 arm 해제 → BLOCKED와 사유, 맵핑 START 비활성', async () => {
    order({ gate: { armed: false } });
    await until(async () => (await motion()) === 'BLOCKED' && (await reasons()).includes('NOT_ARMED'), 'blocked not armed');
    if (!(await page.isDisabled('[data-dist-op="mapping_start"]'))) throw new Error('mapping start enabled');
    order({ gate: { armed: true } });
    await until(async () => (await motion()) === '임무 접수 가능', 'rearmed');
  });
  let running = null;
  await step('12 서버 중단 → UNKNOWN, 버튼 전부 비활성, 임무에 미확인 표시', async () => {
    await pickGoal(); await until(() => page.isEnabled('#mcreate'), 'enabled'); await page.click('#mcreate');
    running = await until(async () => (await missions()).find((x) => x.status === 'EXECUTING'), 'executing');
    await closeDrawer().catch(() => {});
    server.removeAllListeners('exit'); server.kill('SIGKILL');
    await until(async () => (await motion()) === 'UNKNOWN', 'unknown', 12000);
    const enabled = await page.$$eval('[data-dist-op]', (b) => b.filter((x) => !x.disabled).length);
    if (enabled) throw new Error(enabled + ' buttons still enabled');
    await until(async () => (await page.content()).includes('마지막 수신값 · 현재 미확인'), 'stale mission note');
    await shot('e2e_server_down');
  });
  await step('13 서버 재시작 → 재전송 없음, 성공으로 표시하지 않음', async () => {
    const before = navCount();
    await startServer();
    await sleep(5000);
    const m = await until(async () => running && (await missions()).find((x) => x.mission_id === running.mission_id), 'mission after restart');
    if (['SUCCEEDED', 'CANCELED'].includes(m.status)) throw new Error('claimed ' + m.status);
    if (navCount() !== before) throw new Error(`goal resent ${before}->${navCount()}`);
    if ((await missions()).length !== 2) throw new Error('mission count changed');
    results.push(['13-참고 재시작 뒤 임무 상태', 'INFO', m.status]);
  });
  await step('14 화면 스크립트 오류 없음', async () => { if (pageErrors.length) throw new Error(pageErrors.slice(0, 3).join(' / ')); });
  await browser.close();
  server.removeAllListeners('exit'); server.kill('SIGTERM');
  const count = (s) => results.filter((r) => r[1] === s).length;
  fs.writeFileSync(path.join(out, 'e2e_result.json'), JSON.stringify({ pass: count('PASS'), fail: count('FAIL'), results, pageErrors }, null, 1));
  console.log(`PASS ${count('PASS')} FAIL ${count('FAIL')}`);
  process.exit(count('FAIL') ? 1 : 0);
})().catch((e) => { console.error(e.message); if (server) server.kill('SIGKILL'); process.exit(2); });
