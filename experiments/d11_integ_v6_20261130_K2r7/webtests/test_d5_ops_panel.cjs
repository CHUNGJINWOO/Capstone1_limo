'use strict';
/* 분산 운영 카드와 지도 짝짓기의 순수 로직 시험(node, DOM·네트워크 없음).
   사용: node tests/test_d5_ops_panel.cjs <static 폴더> */
const assert = require('node:assert/strict');
const path = require('node:path');
const dir = path.resolve(process.argv[2]);
const P = require(path.join(dir, 'distributed_ops_panel.js'));

const robot = (over = {}, gate = {}) => Object.assign({
  robot_id: 'R', online: true, lease: { owner: 'admin', epoch: 4 },
  distributed: {
    goal_gate_connected: true, central: 'ONLINE', motion_allowed: true, block_reasons: [], map_view: { ok: true, reason: null },
    goal_gate: Object.assign({ state: 'IDLE', armed: true, mapping: 'IDLE' }, gate),
  },
}, over);
const admin = { name: 'admin', role: 'admin' };
const ev = (args) => P.evaluate(Object.assign({ robot: robot(), me: admin, connected: true, missions: [], pending: new Set() }, args));
const tests = [];
const test = (name, fn) => tests.push([name, fn]);

test('서버 단절: 상태 UNKNOWN, 모든 버튼 비활성(정지 방향 포함)', () => {
  assert.equal(P.motionSummary(robot(), false).state, 'UNKNOWN');
  for (const [op, r] of Object.entries(ev({ connected: false }))) assert.equal(r.enabled, false, op);
});
test('차단 상태는 BLOCKED와 서버가 준 사유를 보인다', () => {
  const r = robot(); r.distributed.motion_allowed = false; r.distributed.block_reasons = ['NOT_ARMED', 'MAPPING_ACTIVE:RUNNING'];
  const s = P.motionSummary(r, true);
  assert.deepEqual([s.state, s.reasons], ['BLOCKED', ['NOT_ARMED', 'MAPPING_ACTIVE:RUNNING']]);
});
test('옛 지도 그림도 BLOCKED', () => {
  const r = robot(); r.distributed.map_view = { ok: false, reason: 'MAP_VIEW_STALE' };
  assert.deepEqual(P.motionSummary(r, true).reasons, ['MAP_VIEW_STALE']);
});
test('정보가 없으면 접수 가능으로 보이지 않는다', () => {
  assert.equal(P.motionSummary({ robot_id: 'R', online: true }, true).state, 'UNKNOWN');
  assert.equal(P.motionSummary(robot({ online: false }), true).state, 'BLOCKED');
});
test('관리자가 아니면 전부 비활성', () => {
  for (const r of Object.values(ev({ me: { name: 'op', role: 'operator' } }))) assert.equal(r.enabled, false);
});
test('Lease가 없으면 이동을 여는 요청만 막고 정지 방향은 연다', () => {
  const out = ev({ robot: robot({ lease: null }) });
  for (const op of ['arm', 'mapping_start', 'mapping_resume', 'save', 'confirm_localization']) assert.equal(out[op].enabled, false, op);
  for (const op of P.STOP_OPS) assert.equal(out[op].enabled, true, op);
});
test('[D16 A] 내가 RMF에 지정한 Lease는 Arm만 연다. 다른 관리자·지정 기록 없음은 막는다', () => {
  const r = robot({ lease: { owner: 'rmf-R', epoch: 5 } }, { armed: false });
  assert.equal(ev({ robot: r }).arm.enabled, false);
  r.distributed.operating_authority = { delegated: { owner: 'rmf-R', assigned_by: 'admin' } };
  const out = ev({ robot: r });
  assert.equal(out.arm.enabled, true, out.arm.reasons.join());
  for (const op of ['mapping_start', 'mapping_resume', 'save', 'confirm_localization']) assert.equal(out[op].enabled, false, op);
  assert.equal(ev({ robot: r, me: { name: 'admin2', role: 'admin' } }).arm.enabled, false);
  r.distributed.operating_authority.delegated.owner = 'rmf-other';
  assert.equal(ev({ robot: r }).arm.enabled, false);
});
test('맵핑 START: arm, 맵핑 정지 상태, 진행 임무 없음이 모두 필요', () => {
  assert.equal(ev({}).mapping_start.enabled, true);
  assert.equal(ev({ robot: robot({}, { armed: false }) }).mapping_start.enabled, false);
  assert.equal(ev({ robot: robot({}, { mapping: 'PAUSED' }) }).mapping_start.enabled, false);
  assert.equal(ev({ missions: [{ robot_id: 'R', terminal: false }] }).mapping_start.enabled, false);
  assert.equal(ev({ robot: robot({}, { mapping: undefined }) }).mapping_start.enabled, false);
});
test('RESUME은 일시 정지에서만, SAVE는 RUNNING에서 막힘', () => {
  assert.equal(ev({}).mapping_resume.enabled, false);
  assert.equal(ev({ robot: robot({}, { mapping: 'PAUSED' }) }).mapping_resume.enabled, true);
  assert.equal(ev({ robot: robot({}, { mapping: 'RUNNING' }) }).save.enabled, false);
});
test('결과를 기다리는 요청은 다시 누를 수 없다(정지 방향 제외)', () => {
  const out = ev({ pending: new Set(['arm', 'mapping_stop']), robot: robot({}, { armed: false }) });
  assert.equal(out.arm.enabled, false); assert.equal(out.mapping_stop.enabled, true);
});
test('SUCCEEDED만 성공으로 표시', () => {
  for (const s of ['PENDING', 'SENT', 'ACCEPTED', 'EXECUTING', undefined]) assert.deepEqual([P.describe(s).ok, P.describe(s).done], [false, false], String(s));
  for (const s of ['FAILED', 'REJECTED', 'EXPIRED', 'CANCELED', 'RECONCILIATION_REQUIRED']) assert.deepEqual([P.describe(s).ok, P.describe(s).done], [false, true], s);
  assert.equal(P.describe('SUCCEEDED').ok, true);
});

test('점검 항목: 모두 맞을 때만 준비, 단절되면 전부 UNKNOWN', () => {
  assert.equal(P.readiness(robot(), admin, true).readyForMission, false);          // edge 보고가 없으면 준비 아님
  const r = robot(); r.distributed.edge = 'ONLINE';
  assert.equal(P.readiness(r, admin, true).readyForMission, true);
  assert.ok(P.readiness(r, admin, false).checks.every((c) => !c.ok && c.detail === 'UNKNOWN'));
  assert.equal(P.readiness(Object.assign(r, { lease: null }), admin, true).readyForMission, false);
});

test('일시 정지와 종료를 다른 문구로 보이고, 단절 때는 미확인', () => {
  const label = (m, up = true) => P.mappingLabel(robot({}, { mapping: m }), up);
  assert.match(label('PAUSED'), /일시 정지.*세션 유지.*차단/); assert.equal(label('STOPPED'), '맵핑 종료됨');
  assert.notEqual(label('PAUSED'), label('RUNNING')); assert.equal(label('PAUSED', false), '맵핑 상태 미확인');
  assert.equal(label(undefined), '맵핑 상태 미확인');
});

function fake(handler) {
  const calls = [];
  const request = async (url, opt = {}) => { calls.push([opt.method || 'GET', url]); return handler(url, opt, calls.length); };
  return { calls, request };
}
const reply = (ok, body, status = ok ? 200 : 409) => ({ ok, status, json: async () => body });
const posts = (f) => f.calls.filter(([m]) => m === 'POST').length;

test('전송 실패는 결과 불명으로 남고 재전송하지 않는다', async () => {
  const f = fake(() => { throw new Error('network'); });
  const t = P.createTracker({ request: f.request });
  await t.send('R', 'arm', { op: 'arm' }, 'b1'); await t.poll(true, 'b1'); await t.poll(true, 'b1');
  assert.equal(posts(f), 1); assert.equal(f.calls.length, 1);
  assert.match(t.entries.get('arm').text, /결과 불명/); assert.equal(t.entries.get('arm').ok, false);
});
test('접수 후 단절 → 재접속해도 조회만 하고 다시 보내지 않는다', async () => {
  const f = fake((url, o) => o.method === 'POST' ? reply(true, { command_id: 'c_1' }, 202) : reply(true, { status: 'SUCCEEDED', detail: 'armed' }));
  const t = P.createTracker({ request: f.request });
  await t.send('R', 'arm', { op: 'arm' }, 'b1');
  assert.equal(t.entries.get('arm').ok, false);                 // 202는 성공이 아니다
  await t.poll(false, 'b1');
  assert.match(t.entries.get('arm').text, /미확인/); assert.equal(f.calls.length, 1);
  await t.poll(true, 'b1');
  assert.equal(t.entries.get('arm').ok, true); assert.equal(posts(f), 1);
});
test('서버 재시작·시간 초과는 미확인으로 끝난다', async () => {
  let clock = 0;
  const f = fake((url, o) => o.method === 'POST' ? reply(true, { command_id: 'c_1' }, 202) : reply(true, { status: 'PENDING' }));
  const t = P.createTracker({ request: f.request, now: () => clock });
  await t.send('R', 'arm', {}, 'b1'); await t.poll(true, 'b2');
  assert.match(t.entries.get('arm').text, /재시작/);
  await t.send('R', 'save', {}, 'b2'); clock = 60000; await t.poll(true, 'b2');
  assert.match(t.entries.get('save').text, /시간 초과/); assert.equal(posts(f), 2);
});
test('서버 거부는 사유를 그대로 보인다', async () => {
  const f = fake(() => reply(false, { error: { code: 'drive_blocked', message: 'BLOCKED: NOT_ARMED' } }));
  const t = P.createTracker({ request: f.request });
  await t.send('R', 'mapping_start', {}, 'b1');
  assert.match(t.entries.get('mapping_start').text, /drive_blocked.*NOT_ARMED/); assert.equal(t.pending().size, 0);
});

test('지도 그림은 같이 받은 meta로 그린다(새 meta가 먼저 와도 옛 원점 유지)', () => {
  require(path.join(dir, 'state_helpers.js'));
  globalThis.window = globalThis;
  require(path.join(dir, 'map_view.js'));
  const View = globalThis.FleetMapView;
  const v = Object.create(View.prototype);
  v.cache = {}; v.robot = { robot_id: 'R', map_meta: { origin_x: 9 } }; v.registryPreview = null; v.request = () => {}; v.fit = () => {};
  v.setMapImage('R', 'k1', {}, { origin_x: 1 });
  assert.equal(v.liveMeta(v.robot).origin_x, 1);
  v.robot = { robot_id: 'R', map_meta: { origin_x: 5 } };
  assert.equal(v.liveMeta(v.robot).origin_x, 1);
});

test('취소 버튼: 결과 대기 중에는 잠기고 결과 불명 임무에는 다시 누를 수 있다', () => {
  const m = (cancel, over) => P.cancelState(Object.assign({ status: 'RECONCILIATION_REQUIRED', terminal: false, cancel }, over));
  assert.deepEqual([m({ state: 'PENDING' }).enabled, m({ state: 'NOTHING_TO_CANCEL' }).enabled, m({ state: 'UNCONFIRMED' }).enabled], [false, true, true]);
  assert.match(m({ state: 'NOTHING_TO_CANCEL' }).note, /종료 증거 아님/);
  assert.match(m({ state: 'PENDING' }).note, /정지 완료가 아닙니다/);
  assert.match(m({ state: 'NONE' }, { central_session_changed: true }).note, /게이트 재시작/);
  assert.equal(P.cancelState({ status: 'CANCELED', terminal: true }).show, false);
  assert.equal(P.cancelState(null).show, false);
});
test('취소 버튼: 분산이 아닌 임무는 기존 규칙', () => {
  assert.equal(P.cancelState({ status: 'CANCELING', terminal: false }).enabled, false);
  assert.equal(P.cancelState({ status: 'EXECUTING', terminal: false }).enabled, true);
});
test('저장 지도: 선택만으로는 적용됨으로 보이지 않고 끊기면 지난 값을 숨긴다', () => {
  const r = (state, extra) => robot({ distributed: Object.assign({ central_map: Object.assign({ state, selected: { map_version_id: 'mv_1' }, differences: [] }, extra) }) });
  assert.match(P.centralMapLabel(r('SELECTED_NOT_APPLIED'), true), /적용되지 않음/);
  assert.match(P.centralMapLabel(r('CONTENT_MISMATCH', { differences: ['ORIGIN'] }), true), /다름.*ORIGIN/);
  assert.match(P.centralMapLabel(r('LOCALIZATION_UNCONFIRMED'), true), /미확정\(이동 차단\)/);
  assert.match(P.centralMapLabel(r('READY'), true), /확인됨.*mv_1/);
  assert.equal(P.centralMapLabel(r('READY'), false), '저장 지도 상태 미확인');
  assert.equal(P.centralMapLabel(r('SOMETHING_NEW'), true), '저장 지도 상태 미확인');
});
test('결과 불명·저장 지도 미확인이면 arm과 맵핑 시작이 잠기고 정지 요청은 열려 있다', () => {
  const base = robot();
  const blocked = Object.assign({}, base, { distributed: Object.assign({}, base.distributed, { unresolved: 'PREVIOUS_MISSION_OUTCOME_UNKNOWN',
    central_map: { state: 'SELECTED_NOT_APPLIED' }, goal_gate: { state: 'IDLE', armed: false, mapping: 'IDLE' } }) });
  const out = ev({ robot: blocked });
  for (const op of ['arm', 'mapping_start', 'mapping_resume']) assert.equal(out[op].enabled, false, op);
  assert.match(out.arm.reasons.join(), /결과 불명.*저장 지도/);
  for (const op of ['disarm', 'mapping_pause', 'mapping_stop']) assert.equal(out[op].enabled, true, op);
});

test('취소 버튼: 접수 뒤 결과가 없고 추적 중이면 관리자 재요청만 열린다', () => {
  const m = (cancel) => P.cancelState({ status: 'CANCELING', terminal: false, cancel });
  assert.equal(m({ state: 'PENDING', manual_retry_allowed: false }).enabled, false);
  const open = m({ state: 'PENDING', manual_retry_allowed: true, goal_tracked: true });
  assert.equal(open.enabled, true); assert.match(open.note, /다시 요청할 수 있습니다/); assert.match(open.note, /정지 완료가 아닙니다/);
});
test('취소 요청 ID: 응답이 없으면 같은 ID, 서버가 답한 뒤에는 새 ID, 자동 재전송 없음', async () => {
  let n = 0, mode = 'lost';
  const sent = [];
  const request = async (_p, o) => { sent.push(JSON.parse(o.body).request_id); if (mode === 'lost') throw new Error('timeout'); return { ok: mode === 'ok', status: mode === 'ok' ? 202 : (mode === 'busy' ? 503 : 409) }; };
  const c = P.createCancelRequester({ request, newId: () => 'id' + (++n) });
  await assert.rejects(c.send('m_1'));
  await new Promise((r) => setTimeout(r, 20));
  assert.equal(sent.length, 1);
  mode = 'busy'; await c.send('m_1'); mode = 'ok'; await c.send('m_1'); await c.send('m_1'); mode = 'refused'; await c.send('m_1'); mode = 'ok'; await c.send('m_1');
  assert.deepEqual(sent, ['id1', 'id1', 'id1', 'id2', 'id3', 'id4']);
});
test('취소 요청 ID: 응답을 기다리는 동안의 연타는 보내지 않고 임무별로 따로 센다', async () => {
  const sent = []; let release;
  const request = (p) => { sent.push(p); return new Promise((r) => { release = () => r({ ok: true, status: 202 }); }); };
  let n = 0;
  const c = P.createCancelRequester({ request, newId: () => 'id' + (++n) });
  const first = c.send('m_1');
  assert.equal(await c.send('m_1'), null);
  release(); await first;
  const second = c.send('m_2'); release(); await second;
  assert.equal(sent.length, 2);
});
test('취소 요청 ID는 매번 다르고 취소·Disarm은 E-Stop이 아니라고 알린다', () => {
  assert.notEqual(P.newCancelId(), P.newCancelId());
  assert.match(P.newCancelId(), /^web-cancel:[0-9a-f]{24}$/);
  assert.match(P.SOFTWARE_STOP_NOTICE, /E-Stop\)를 대신하지 않으며/);
});
test('Disarm은 앞 요청이 대기 중이어도 잠기지 않는다', () => {
  const out = ev({ pending: new Set(['disarm', 'mapping_stop', 'arm']) });
  assert.equal(out.disarm.enabled, true); assert.equal(out.mapping_stop.enabled, true); assert.equal(out.arm.enabled, false);
});
test('목적지 추가: 분산은 확인된 지도에서 클릭한 좌표만, 분산이 아니면 기존 규칙', () => {
  require(path.join(dir, 'guide_panel.js'));
  const G = globalThis.GuidePanel;
  const sel = { map_version_id: 'mv_1', central_map_id: 'mv_1', central_map_version: 'abc' };
  const r = (state, extra) => ({ robot_id: 'R', online: true, distributed: Object.assign({ central_map: { state, selected: sel }, map_view: { ok: true } }, extra) });
  const ref = { rid: 'R', map_id: 'mv_1', map_version: 'abc' };
  assert.deepEqual(G.destinationMap(r('READY'), false, ref), { map_version_id: 'mv_1' });
  for (const bad of [[r('SELECTED_NOT_APPLIED'), false, ref], [r('LOCALIZATION_UNCONFIRMED'), false, ref], [r('NONE'), false, ref],
    [r('READY', { map_view: { ok: false } }), false, ref], [r('READY'), true, ref], [r('READY'), false, null],
    [r('READY'), false, Object.assign({}, ref, { map_version: 'old' })], [r('READY'), false, Object.assign({}, ref, { rid: 'X' })],
    [Object.assign(r('READY'), { online: false }), false, ref]]) {
    const out = G.destinationMap(...bad);
    assert.equal(out.map_version_id, undefined); assert.ok(out.why);
  }
  assert.deepEqual(G.destinationMap({ navigation: { map_version_id: 'mv_9' } }), { map_version_id: 'mv_9' });
  assert.ok(G.destinationMap({ navigation: null }).why);
});

(async () => {
  let failed = 0;
  for (const [name, fn] of tests) {
    try { await fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message.split('\n')[0]); }
  }
  console.log(`Ran ${tests.length}, failed ${failed}`);
  process.exit(failed ? 1 : 0);
})();
