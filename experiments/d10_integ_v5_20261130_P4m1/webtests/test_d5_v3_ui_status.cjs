'use strict';
// UI 수정안의 화면 논리 시험(브라우저 없음). 사용: node test_ui_status.cjs <static 폴더>
const assert = require('assert/strict');
const path = require('path');
const dir = path.resolve(process.argv[2]);
const P = require(path.join(dir, 'distributed_ops_panel.js'));
const H = require(path.join(dir, 'state_helpers.js'));
let failed = 0, ran = 0;
const test = (name, fn) => { ran++; try { fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message); } };

const sp = (safety = 'OK', over = {}) => ({ profile: 'mock', drive_allowed_by_profile: true, required: ['safety', 'watchdog'], evidence: { safety, watchdog: 'OK' }, ...over });
const robot = (d = {}, top = {}) => ({ robot_id: 'R', online: true, distributed: { central: 'ONLINE', edge: 'ONLINE', safety_gate: 'NORMAL', safety_profile: sp(),
  goal_gate_connected: true, motion_allowed: true, map_view: { ok: true }, drive_authority: false, central_map: { state: 'NONE' },
  sensors: { lidar: { status: 'FRESH', data_age_s: 0.1 } }, ...d }, ...top });

test('두 출처가 모두 정상일 때만 NORMAL', () => {
  assert.equal(H.classifySafetyGate(robot()).category, 'NORMAL');
  for (const r of [robot({ safety_gate: null }), robot({ safety_gate: 'NOT_CONNECTED' }), robot({ safety_gate: 'STALL_PENDING' }), robot({ safety_profile: null }),
    robot({ safety_profile: sp('EDGE_SAFETY_STATUS_STALE') }), robot({ safety_profile: sp('OK', { required: ['watchdog'] }) }),
    robot({ edge: 'STALE' }), robot({ central: 'OFFLINE' }), robot({}, { online: false })]) {
    const c = H.classifySafetyGate(r);
    assert.notEqual(c.category, 'NORMAL', JSON.stringify(r.distributed)); assert.notEqual(c.tone, 'ok', c.label);
  }
});
test('래치·FAILSAFE는 어느 출처든 고장', () => {
  assert.equal(H.classifySafetyGate(robot({ safety_gate: 'STALL_LATCHED' })).category, 'FAULT');
  assert.equal(H.classifySafetyGate(robot({ safety_profile: sp('EDGE_SAFETY_BLOCKED:FAILSAFE_ICP_DEGRADED') })).category, 'FAULT');
});
test('출처가 다르면 불일치를 적는다', () => {
  assert.ok(H.classifySafetyGate(robot({ safety_gate: 'STALL_PENDING' })).label.includes('불일치'));
  assert.ok(H.classifySafetyGate(robot({ safety_gate: null })).label.includes('미보고'));
});
test('단일 구성 로봇의 판정은 그대로다', () => {
  assert.equal(H.classifySafetyGate({ online: true, state: { safety_gate: { status: 'NORMAL' } } }).category, 'NORMAL');
  assert.equal(H.classifySafetyGate({ online: true, state: {} }).category, 'UNKNOWN');
});
test('네 상태 줄은 서로를 정상으로 만들지 않는다', () => {
  const rows = P.statusRows(robot({ sensors: { lidar: { status: 'STALE', data_age_s: 4 } }, new_goal_block: 'NEW_GOAL_EVIDENCE:safety:X', safety_profile: sp('X') }), true);
  assert.deepEqual(rows.map((r) => [r.label, r.ok]), [['연결', true], ['센서', false], ['안전 증거', false], ['구동 가능', false]]);
  assert.ok(P.statusRows(robot({ sensors: {} }), true)[1].ok === false);
});
test('접수 가능이어도 구동 허가와 구분한다', () => {
  const row = P.statusRows(robot(), true)[3];
  assert.ok(row.text.includes('접수 가능') && row.text.includes('지금 구동 허가 없음'), row.text);
});
test('끊기면 네 줄·네 지도 상태가 모두 UNKNOWN', () => {
  for (const list of [P.statusRows(robot(), false), P.mapStages(robot(), false)]) {
    assert.equal(list.length, 4); for (const r of list) { assert.ok(r.text.startsWith('UNKNOWN'), r.text); assert.equal(r.ok, false); }
  }
});
test('선택·적용·위치추정을 구분한다', () => {
  const at = (state, extra = {}) => P.mapStages(robot({ central_map: { state, selected: { map_version_id: 'm#1', verification_status: 'VERIFIED' } }, localization: 'CONFIRMED', map_id: 'floor-a', ...extra }), true);
  const notApplied = at('SELECTED_NOT_APPLIED');
  assert.deepEqual(notApplied.map((r) => r.ok), [true, true, false, false]);
  assert.ok(notApplied[3].text.includes('선택한 지도에 대한 값 아님'));
  assert.equal(at('CONTENT_MISMATCH')[2].ok, false);
  assert.deepEqual(at('LOCALIZATION_UNCONFIRMED', { localization: 'UNCONFIRMED' }).map((r) => r.ok), [true, true, true, false]);
  assert.deepEqual(at('READY').map((r) => r.ok), [true, true, true, true]);
  assert.equal(at('REGISTRY_MAP_QUARANTINED')[0].ok, false);
});
console.log(`Ran ${ran}, failed ${failed}`);
process.exit(failed ? 1 : 0);
