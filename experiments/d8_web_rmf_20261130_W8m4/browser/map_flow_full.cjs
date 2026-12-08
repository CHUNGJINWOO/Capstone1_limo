'use strict';
/* [D18 통합 회귀] 원본·통합본을 화면에서 올림 → 목적지(원본 결속) → 방문객 정책(verified|published)별 표시 → 화면에서 승인 → 새로 고침·재로그인
   (로그아웃→viewer→admin, 새 브라우저 컨텍스트) → 화면에서 폐기 → 방문객·관제 표시 → 새로 고침·재로그인.
   평가 정책은 시험 전용 합성 정책(실제 지도 승인 아님). 로봇·ROS 없음. sandbox는 항상 켠다. 토큰은 화면·로그에 남기지 않는다.
   사용: node map_flow_full.cjs <ready.json> <결과 폴더> */
const fs = require('fs');
const path = require('path');
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');
const [readyFile, out] = process.argv.slice(2);
const ready = JSON.parse(fs.readFileSync(readyFile, 'utf8'));
const PUB = ready.policy === 'published';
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
  const viewerToken = fs.readFileSync(ready.viewer_token_file, 'utf8').trim();
  const visitorToken = /#t=([A-Za-z0-9_-]+)/.exec(ready.visitor_url)[1];
  const mapDir = (d, n) => fs.readFileSync(path.join(d, n));
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const errors = [];
  // 이 흐름이 일부러 만드는 거부만 허용한다(횟수까지).
  const expected = { '409 /api/v1/guide/destinations': 1, '409 /api/v1/guide/visitor-map': 0 };
  const watch = (name, p) => {
    p.on('pageerror', (e) => errors.push(`${name} pageerror ${e.message}`));
    p.on('console', (m) => { if (m.type() === 'error' && !/status of (401|409)/.test(m.text())) errors.push(`${name} console ${m.text().slice(0, 200)}`); });
    p.on('dialog', (d) => d.accept(d.type() === 'prompt' ? '합성 시험 사유' : undefined));
    p.on('response', (r) => {
      if (r.status() < 400 || r.status() === 401) return;
      const key = `${r.status()} ${new URL(r.url()).pathname}`;
      if (expected[key] > 0) { expected[key]--; return; }
      errors.push(`${name} http ${key}`);
    });
    return p;
  };
  const adminContext = () => browser.newContext({ viewport: { width: 1440, height: 1100 } });
  const phoneContext = () => browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  let admin = watch('admin', await (await adminContext()).newPage());
  let phone = watch('phone', await (await phoneContext()).newPage());
  const shot = async (page, name, full) => {
    const body = await page.textContent('body');
    if ([token, viewerToken, visitorToken].some((t) => body.includes(t)) || page.url().includes(visitorToken)) throw new Error('token visible');
    await page.screenshot({ path: path.join(out, name + '.png'), fullPage: Boolean(full) });
  };
  let failed = false;
  const step = async (name, fn, always) => {
    if (failed && !always) { results.push([name, 'NOT_RUN']); console.log(results.at(-1).join(' | ')); return; }
    try { const note = await fn(); results.push([name, 'PASS', note || '']); } catch (e) {
      failed = true; results.push([name, 'FAIL', e.message.split('\n').slice(0, 6).join(' / ').slice(0, 900)]);
      await admin.screenshot({ path: path.join(out, `fail_${results.length}_admin.png`), fullPage: true }).catch(() => {});
      await phone.screenshot({ path: path.join(out, `fail_${results.length}_phone.png`), fullPage: true }).catch(() => {});
    }
    console.log(results.at(-1).join(' | '));
  };
  const findings = [];                       // 흐름은 계속하고 마지막 단계에서 판정하는 항목
  const find = (text) => { findings.push(text); };
  const tab = (name) => admin.click(`#navTabs [data-tab="${name}"]`, { timeout: 4000 });
  const gp = (n) => admin.locator(`#guideAdminCard [data-gp="${n}"]`);
  const versions = () => admin.locator('#mapVersionSelect option').evaluateAll((l) => l.map((o) => [o.value, o.textContent]));
  const openSettings = async () => { if (!(await admin.isVisible('#mapVersionSelect'))) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  const closeSettings = async () => { if (await admin.isVisible('#mapVersionSelect')) await admin.click('#mapSettingsToggle', { timeout: 4000 }); };
  const showPanel = async () => { if (!(await admin.isVisible('#regUpLabel'))) await admin.click('#regUploadPanel > summary', { timeout: 4000 }); };
  const selectFloor = async () => {
    await tab('maps');
    await openSettings();
    await until(async () => (await admin.locator('#mapBuilding option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.building_id), 'building');
    await admin.selectOption('#mapBuilding', ready.building_id);
    await until(async () => (await admin.locator('#mapLevel option').evaluateAll((l) => l.map((o) => o.value))).includes(ready.floor_id), 'floor');
    await admin.selectOption('#mapLevel', ready.floor_id);
    await closeSettings();
  };
  let originalId, mergedId;
  const select = async (id) => {
    await tab('maps'); await openSettings();
    await until(async () => (await versions()).some(([v]) => v === id), 'version ' + id);
    await admin.selectOption('#mapVersionSelect', id);
    await closeSettings(); await sleep(1200);
  };
  const optionText = async (id) => (((await versions()).find(([v]) => v === id)) || [, '(목록에 없음)'])[1];
  const adminLine = (check, ms) => until(async () => { const t = await gp('vmap').textContent(); if (check(t)) return t; throw new Error(t); }, 'admin visitor line', ms || 20000);
  const login = async (page, secret) => {
    await page.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    await page.fill('#tok', secret); await page.click('#go');
    await until(async () => page.isVisible('#main'), 'dashboard'); await sleep(600);
  };
  const logout = async () => {
    await admin.click('#logout', { timeout: 4000 });
    await until(async () => (await admin.isVisible('#tok')) && !(await admin.isVisible('#main')), 'login screen after logout');
    if (await admin.evaluate(() => sessionStorage.getItem('fleet_token'))) throw new Error('token kept after logout');
  };
  const visitorList = async () => {
    const items = await until(async () => { const l = await phone.locator('#vList li[data-dest]').evaluateAll((x) => x.map((li) => li.dataset.available)); return l.length === 2 && l; }, 'visitor list');
    if (!items.every((a) => a === 'false')) throw new Error('destination offered without a serving robot ' + items);
  };
  const visitorState = async () => ({
    image: (await phone.isVisible('#vMapImg')) && (await phone.locator('#vMapImg').evaluate((i) => i.naturalWidth)) === ready.map.width,
    pins: await phone.locator('#vMarkers .v-pin').count(),
    label: (await phone.isVisible('#vMapLabel')) ? (await phone.textContent('#vMapLabel')).trim() : '',
    note: (await phone.textContent('#vMapNote')).trim(),
  });
  const visitorIs = async (want, ms) => {            // want: 'none' | 'verified' | 'unverified'
    await visitorList();
    await until(async () => {
      const s = await visitorState();
      const ok = want === 'none' ? !s.image && s.pins === 0 && s.note.includes('표시할 수 있는 지도가 없습니다')
        : want === 'verified' ? s.image && s.pins === 2 && !s.label && !s.note.includes('검증되지 않은')
          : s.image && s.pins === 2 && s.label === '미검증 참고 지도' && s.note.includes('검증되지 않은');
      if (!ok) throw new Error(JSON.stringify(s));
      return true;
    }, 'visitor ' + want, ms || 25000);
  };
  const upload = async (label, dir, derivedFrom) => {
    await showPanel();
    await admin.fill('#regUpLabel', label);
    await admin.selectOption('#regUpSource', derivedFrom ? 'IMPORTED_STATIC' : 'SLAM_SAVED_BUNDLE');
    await admin.selectOption('#regUpMode', derivedFrom ? 'IMPORTED' : 'NEW_MAP');
    if (derivedFrom) {
      await until(async () => (await admin.locator('#regUpDerivedFrom option').evaluateAll((l) => l.map((o) => o.value))).includes(derivedFrom), 'original selectable');
      await admin.selectOption('#regUpDerivedFrom', derivedFrom);
    }
    await admin.setInputFiles('#regUpYaml', { name: 'map.yaml', mimeType: 'text/yaml', buffer: mapDir(dir, 'map.yaml') });
    await admin.setInputFiles('#regUpPgm', { name: 'map.pgm', mimeType: 'image/x-portable-graymap', buffer: mapDir(dir, 'map.pgm') });
    let graph = false;
    if (!derivedFrom && fs.existsSync(path.join(dir, 'graph.posegraph'))) {
      await admin.setInputFiles('#regUpPg', path.join(dir, 'graph.posegraph')); await admin.setInputFiles('#regUpPgData', path.join(dir, 'graph.data')); graph = true;
    }
    await until(async () => admin.isEnabled('#regUpBtn'), 'upload enabled');
    await admin.click('#regUpBtn');
    const text = await until(async () => { const t = await admin.textContent('#regUpResult'); if (t.includes('서버에 저장된 결과') && t.includes(label + '#')) return t; throw new Error((await admin.textContent('#regUpStatus')) + ' / ' + t.slice(0, 200)); }, label + ' stored', 30000);
    await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await openSettings();
    const id = await until(async () => (await versions()).map(([v]) => v).find((v) => v.startsWith(label + '#')), label + ' in list');
    await closeSettings();
    return { id, text, graph };
  };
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
  const publishMerged = async () => {
    await select(mergedId); await tab('control'); await sleep(600);
    await gp('publish').scrollIntoViewIfNeeded();
    await until(async () => gp('publish').isEnabled(), 'publish enabled');
    await gp('publish').click();
  };
  const unpublish = async () => {
    await tab('control'); await sleep(600);
    await gp('unpublish').scrollIntoViewIfNeeded();
    await until(async () => gp('unpublish').isEnabled(), 'unpublish enabled');
    await gp('unpublish').click(); await sleep(800);
  };
  const openHistory = async () => {
    await tab('maps');
    if (!(await admin.isVisible('#regHistBtn'))) await admin.click('#regUploadPanel > summary', { timeout: 4000 });
    await admin.click('#regHistBtn');
  };
  const approval = async (action) => {
    await openHistory();
    const button = admin.locator(`#regApproval button[data-approval="${action}"]`);
    await until(async () => button.isVisible(), action + ' button');
    await button.scrollIntoViewIfNeeded();
    await button.click();
    await until(async () => { const t = await admin.textContent('#regApproval'); if (t.includes('서버가 요청을 처리했습니다')) return true; throw new Error(t.slice(-200)); }, action + ' done');
    return admin.textContent('#regApproval');
  };
  const banner = async (want, when) => {
    const text = (await admin.textContent('body')).match(/레지스트리 미리보기 — 로봇 탑재 지도 아님 \(NavigateToPose[^\n]{0,300}/);
    const line = text ? text[0] : '(배너 없음)';
    const ok = want === 'VERIFIED' ? line.includes('검증됨(VERIFIED)') : line.includes(`(${want}`) && !line.includes('검증됨');
    if (!ok) find(`${when} 배너: ${line.slice(0, 150)}`);
  };
  const staleAfter = async (status, when) => {               // 새로 고침 없이: 이력·배너·목록·미리보기 정보
    await sleep(4000);
    const badge = (await admin.textContent('#regHistBody .badge')).trim();
    const rows = await admin.locator('#regHistBody table tbody tr').allTextContents();
    if (badge !== status) find(`${when} 이력 배지: ${badge}`);
    if (!rows.some((r) => r.includes(`→ ${status}`))) find(`${when} 이력 표에 → ${status} 없음`);
    await banner(status, when);
    const t = await optionText(originalId);
    if (!t.includes('[' + status)) find(`${when} 목록 표시: ${t}`);
    const info = (await admin.textContent('#mapinfo')).trim();
    if (!info.includes(`(${status})`)) find(`${when} 미리보기 정보: ${info}`);
  };
  /* 새로 고침·재로그인 뒤 서버에서 다시 읽은 상태가 같은지. */
  const states = async (status, visitor, line, when) => {
    await selectFloor();
    await select(originalId);
    const o = await optionText(originalId), m = await optionText(mergedId);
    if (!o.includes('[' + status)) throw new Error(`${when} 원본: ${o}`);
    if (!m.includes('[UNVERIFIED')) throw new Error(`${when} 통합본: ${m}`);
    await banner(status, when);
    await openHistory();
    await until(async () => (await admin.textContent('#regHistBody .badge')).trim() === status, when + ' history badge');
    // 승인 영역은 이력 표 뒤에 따로 읽는다. 관리자에게 항상 있는 '격리' 버튼이 보인 뒤에 판정한다.
    const buttons = await until(async () => { const l = await admin.locator('#regApproval button[data-approval]').evaluateAll((x) => x.map((b) => b.dataset.approval)); return l.includes('quarantine') && l; }, when + ' approval area');
    if (buttons.includes('revoke') !== (status === 'VERIFIED')) throw new Error(`${when} revoke button ${buttons}`);
    if (buttons.includes('approve')) throw new Error(`${when} approve offered again`);
    await select(mergedId);
    if (!(await admin.textContent('body')).includes('LiDAR+Depth 통합(표시용')) throw new Error(when + ' merged banner');
    await tab('control');
    const table = await until(async () => { const t = await gp('dests').textContent(); return t.includes('시험 지점 2') && t; }, when + ' table');
    if (!table.includes('int_orig') || table.includes('int_orig_dm')) throw new Error(`${when} 목적지 결속: ${table.slice(0, 200)}`);
    await adminLine(line);
    await phone.reload();
    await visitorIs(visitor);
  };
  const reloadLogin = async () => {
    await admin.reload();
    await until(async () => (await admin.isVisible('#main')) || (await admin.isVisible('#tok')), 'page after reload');
    await sleep(800);
    if (!(await admin.isVisible('#main'))) throw new Error('reload asked for the token again (같은 탭)');
  };
  const viewerRound = async (status, when) => {            // 로그아웃 → viewer 로그인: 상태는 같고 변경 버튼은 없다
    await logout();
    await login(admin, viewerToken);
    if (!(await admin.textContent('#who')).includes('viewer')) throw new Error('not viewer: ' + (await admin.textContent('#who')));
    const leftover = await admin.locator('#regApproval button[data-approval]:visible').evaluateAll((l) => l.map((b) => b.dataset.approval));
    if (leftover.length) find(`${when} viewer 로그인 직후 admin 승인 버튼이 남음: ${leftover}`);
    await selectFloor(); await select(originalId);
    if (!(await optionText(originalId)).includes('[' + status)) throw new Error(`${when} viewer 목록: ${await optionText(originalId)}`);
    if (await admin.isVisible('#regHistBtn') || (await admin.isVisible('#regUploadPanel > summary'))) {
      await openHistory();
      await until(async () => (await admin.textContent('#regHistBody .badge')).trim() === status, when + ' viewer history');
      await until(async () => (await admin.textContent('#regApproval')).includes('별도의 모터 구동 승인'), when + ' viewer approval area');
      const offered = await admin.locator('#regApproval button:visible').evaluateAll((l) => l.map((b) => b.textContent));
      if (offered.length) find(`${when} viewer에게 승인 영역 버튼: ${offered}`);
    }
    await tab('control'); await sleep(2500);
    for (const n of ['publish', 'unpublish', 'add']) if ((await gp(n).isVisible()) && (await gp(n).isEnabled())) find(`${when} viewer에게 켜진 버튼: ${n}`);
    await shot(admin, `viewer_${when}`, true);
    await logout();
    await login(admin, token);
  };
  const freshLogin = async () => {                         // 새 브라우저 저장소(다시 접속한 것과 같음)
    const old = admin.context(), oldPhone = phone.context();
    admin = watch('admin', await (await adminContext()).newPage());
    phone = watch('phone', await (await phoneContext()).newPage());
    await old.close(); await oldPhone.close();
    await admin.goto(ready.url + '/');
    await admin.waitForSelector('#tok', { state: 'visible', timeout: 8000 });
    if (await admin.isVisible('#main')) throw new Error('new browser logged in without a token');
    await login(admin, token);
    await phone.goto(ready.visitor_url);
  };
  const lineHidden = (t) => t.includes('보이는 지도 없음');
  const lineVerified = (t) => t.includes('보이는 지도 int_orig (검증)') && t.includes('지도 표식 2곳');
  const lineMerged = (t) => t.includes('int_orig_dm') && t.includes('지도 표식 2곳');

  await step('01 로그인', async () => { await admin.goto(ready.url + '/'); await login(admin, token); return 'policy=' + ready.policy; });
  await step('02 원본 업로드 → UNVERIFIED', async () => {
    await selectFloor();
    const r = await upload('int_orig', ready.orig_dir, null); originalId = r.id;
    await select(originalId);
    if (!(await optionText(originalId)).includes('[UNVERIFIED')) throw new Error(await optionText(originalId));
    await shot(admin, '01_original');
    return r.graph ? 'pose graph 2파일 포함' : 'pose graph 없음';
  });
  await step('03 통합본 업로드 → 표시용·UNVERIFIED', async () => {
    const r = await upload('int_orig_dm', ready.dm_dir, originalId); mergedId = r.id;
    const count = /점유 추가 (\d+)칸/.exec(r.text)[1];
    await select(mergedId);
    await until(async () => (await admin.textContent('body')).includes('LiDAR+Depth 통합(표시용'), 'banner');
    if (!(await optionText(mergedId)).includes('[UNVERIFIED')) throw new Error(await optionText(mergedId));
    await shot(admin, '02_merged_preview');
    return `점유 추가 ${count}칸`;
  });
  await step('04 목적지 2곳 → 원본에 결속', async () => {
    await tab('control'); await sleep(800);
    if (ready.blocked) await add('장애물 위', ready.blocked, 'merged map');
    else expected['409 /api/v1/guide/destinations'] = 0;
    for (const [i, name] of ['시험 지점 1', '시험 지점 2'].entries()) await add(name, ready.points[i], '원본 지도에 결속');
    return ready.blocked ? '통합본 장애물 위 거부 1회' : '장애물 위 지점 없음(건너뜀)';
  });
  await step(PUB ? '05 승인 전 · 통합본 게시 → 방문객 미검증 참고 지도' : '05 승인 전 · 미검증 게시 거부, 방문객 지도 없음', async () => {
    await phone.goto(ready.visitor_url);
    await visitorIs('none');
    if (!PUB) expected['409 /api/v1/guide/visitor-map'] = 1;
    await publishMerged();
    if (PUB) { await adminLine(lineMerged); await visitorIs('unverified'); }
    else {
      await until(async () => (await gp('result').textContent()).includes('검증(VERIFIED) 지도만'), 'publish refused');
      await adminLine(lineHidden); await visitorIs('none');
    }
    await shot(phone, '03_visitor_before_approval', true);
  });
  await step('06 원본 평가(합성) → 화면의 [통과한 평가 승인] → 새로 고침 없이 관제 표시', async () => {
    const r = await admin.request.post(`${ready.url}/api/v1/map-registry/maps/${encodeURIComponent(originalId)}/evaluations`,
      { headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' }, data: ready.evaluation_body });
    const j = await r.json();
    if (r.status() !== 201 || j.verdict !== 'PASS') throw new Error(`evaluation ${r.status()} ${JSON.stringify(j).slice(0, 200)}`);
    await select(originalId);
    const text = await approval('approve');
    if (!text.includes('VERIFIED') || !text.includes('시뮬레이션 범위의 검토 승인 있음')) throw new Error(text.slice(0, 400));
    await staleAfter('VERIFIED', '승인 뒤');
    await shot(admin, '04_admin_approved', true);
  });
  await step(PUB ? '07 승인 뒤 · 게시 통합본 유지 → 해제하면 검증 원본 → 다시 게시' : '07 승인 뒤 · 방문객에 검증 원본', async () => {
    await tab('control');
    if (PUB) {
      await adminLine(lineMerged); await visitorIs('unverified');
      await unpublish(); await adminLine(lineVerified); await visitorIs('verified');
      await shot(phone, '05_visitor_verified', true);
      await publishMerged(); await adminLine(lineMerged); await visitorIs('unverified');
    } else { await adminLine(lineVerified); await visitorIs('verified'); await shot(phone, '05_visitor_verified', true); }
  });
  const approvedVisitor = PUB ? 'unverified' : 'verified', approvedLine = PUB ? lineMerged : lineVerified;
  await step('08 승인 상태: 새로 고침', async () => { await reloadLogin(); await states('VERIFIED', approvedVisitor, approvedLine, '승인-새로고침'); });
  await step('09 승인 상태: 로그아웃 → viewer → admin 재로그인', async () => {
    await viewerRound('VERIFIED', 'approved'); await states('VERIFIED', approvedVisitor, approvedLine, '승인-재로그인');
  });
  await step('10 승인 상태: 새 브라우저에서 다시 접속(관제·방문객)', async () => {
    await freshLogin(); await states('VERIFIED', approvedVisitor, approvedLine, '승인-새 브라우저'); await shot(admin, '06_admin_relogin', true);
  });
  await step('11 화면의 [검증 폐기] → 새로 고침 없이 관제 표시', async () => {
    await select(originalId);
    const text = await approval('revoke');
    if (!text.includes('REVOKED') || text.includes('검토 승인 있음')) throw new Error(text.slice(0, 400));
    await staleAfter('REVOKED', '폐기 뒤');
    await shot(admin, '07_admin_revoked', true);
  });
  await step(PUB ? '12 폐기 뒤 · 원본에서 만든 게시 통합본이 방문객에게 남지 않음' : '12 폐기 뒤 · 방문객 지도 사라짐', async () => {
    await phone.reload(); await visitorList(); await sleep(4000);
    if (!PUB) { await visitorIs('none'); await tab('control'); await adminLine(lineHidden); await shot(phone, '08_visitor_revoked', true); return ''; }
    const s = await visitorState();
    await shot(phone, '08_visitor_revoked', true);
    if (s.image) find(`폐기한 원본의 통합본이 방문객에게 계속 보임: label=${s.label} pins=${s.pins}`);
    await tab('control'); await sleep(3000);
    const line = await gp('vmap').textContent();
    if (!lineHidden(line)) find(`폐기 뒤 관제의 방문객 지도 줄: ${line.slice(0, 160)}`);
    await unpublish(); await adminLine(lineHidden); await visitorIs('none');
    expected['409 /api/v1/guide/visitor-map'] = 1;
    await publishMerged(); await sleep(2500);
    const result = (await gp('result').textContent()).trim(), after = await visitorState();
    if (after.image) find(`폐기한 원본의 통합본 다시 게시가 받아들여짐: ${result.slice(0, 120)}`);
    else expected['409 /api/v1/guide/visitor-map'] = 0;
    await shot(admin, '09_admin_republish', true);
    await unpublish(); await adminLine(lineHidden);
    return after.image ? '다시 게시 받아들여짐' : `다시 게시 거부: ${result.slice(0, 80)}`;
  });
  await step('13 폐기 상태: 새로 고침', async () => { await reloadLogin(); await states('REVOKED', 'none', lineHidden, '폐기-새로고침'); });
  await step('14 폐기 상태: 재로그인(viewer → admin) · 새 브라우저', async () => {
    await viewerRound('REVOKED', 'revoked'); await states('REVOKED', 'none', lineHidden, '폐기-재로그인');
    await freshLogin(); await states('REVOKED', 'none', lineHidden, '폐기-새 브라우저'); await shot(phone, '10_visitor_final', true);
  });
  await step('15 예상 밖 화면 오류 없음', async () => { if (errors.length) throw new Error(errors.slice(0, 5).join(' / ')); }, true);
  await step('16 옛 상태·숨겨야 할 표시 없음', async () => { if (findings.length) throw new Error(`${findings.length}건: ${findings.join(' / ')}`); }, true);

  for (const s of findings) console.log('FINDING ' + s);
  await browser.close();
  const bad = results.filter((r) => r[1] !== 'PASS');
  console.log(`RESULT policy=${ready.policy} pass=${results.length - bad.length} total=${results.length}`);
  if (errors.length) console.log('errors:\n' + errors.join('\n'));
  process.exit(bad.length ? 1 : 0);
})().catch((e) => { console.log('FATAL ' + e.message); process.exit(1); });
