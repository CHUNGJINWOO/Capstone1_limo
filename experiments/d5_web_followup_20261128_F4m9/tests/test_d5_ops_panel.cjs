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

(async () => {
  let failed = 0;
  for (const [name, fn] of tests) {
    try { await fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message.split('\n')[0]); }
  }
  console.log(`Ran ${tests.length}, failed ${failed}`);
  process.exit(failed ? 1 : 0);
})();
