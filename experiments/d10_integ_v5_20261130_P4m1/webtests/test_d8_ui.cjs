'use strict';
// [D8] 화면 논리 시험(브라우저 없음). 사용: node test_d8_ui.cjs <static 폴더>
const assert = require('assert/strict');
const path = require('path');
const dir = path.resolve(process.argv[2]);
const P = require(path.join(dir, 'distributed_ops_panel.js'));
const H = require(path.join(dir, 'state_helpers.js'));
let failed = 0, ran = 0;
const test = (name, fn) => { ran++; try { fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message); } };

const robot = (d = {}) => ({ robot_id: 'R', online: true, lease: { owner: 'admin', epoch: 3 }, distributed: { central: 'ONLINE', edge: 'ONLINE', goal_gate_connected: true,
  goal_gate: { armed: true, mapping: 'IDLE', state: 'IDLE' }, central_map: { state: 'NONE' }, ...d } });
const evaluate = (d) => P.evaluate({ robot: robot(d), me: { name: 'admin', role: 'admin' }, connected: true, missions: [], pending: new Set() });

test('재개 버튼은 정지가 확인된 PAUSED에서만', () => {
  for (const mapping of ['IDLE', 'RUNNING', 'PAUSE_REQUESTED', 'STOP_REQUESTED', 'STOPPED', undefined]) {
    assert.equal(evaluate({ goal_gate: { armed: true, mapping, state: 'IDLE' } }).mapping_resume.enabled, false, String(mapping));
  }
  assert.equal(evaluate({ goal_gate: { armed: true, mapping: 'PAUSED', state: 'IDLE' } }).mapping_resume.enabled, true);
});
test('PAUSE·STOP은 새 차단과 무관하게 보낼 수 있다', () => {
  const ev = evaluate({ central_map: { state: 'MAP_UNVERIFIED' }, goal_gate: { armed: false, mapping: 'RUNNING', state: 'ACTIVE' } });
  assert.ok(ev.mapping_pause.enabled && ev.mapping_stop.enabled && ev.disarm.enabled);
});
test('미검증·폐기·선택 필요 지도에서는 Arm 버튼을 막고 위치 확정은 남긴다', () => {
  for (const state of ['MAP_UNVERIFIED', 'REGISTRY_MAP_REVOKED', 'SELECTION_REQUIRED']) {
    const ev = evaluate({ central_map: { state }, goal_gate: { armed: false, mapping: 'IDLE', state: 'IDLE' } });
    assert.equal(ev.arm.enabled, false, state); assert.equal(ev.confirm_localization.enabled, true, state);
  }
});
test('새 지도 상태 문구와 차단 사유 설명', () => {
  const view = { state: 'MAP_UNVERIFIED', selected: { map_version_id: 'mv_1', current_verification_status: 'UNVERIFIED' }, differences: [] };
  const label = P.centralMapLabel(robot({ central_map: view }), true);
  assert.ok(label.includes('검증되지 않은') && label.includes('UNVERIFIED') && label.includes('mv_1'), label);
  assert.ok(P.explainReason('SAVED_MAP_MAP_UNVERIFIED').includes('VERIFIED'));
  assert.ok(P.explainReason('SAVED_MAP_REGISTRY_MAP_REVOKED').includes('폐기'));
  assert.ok(P.explainReason('SAVED_MAP_SELECTION_REQUIRED').includes('선택'));
  assert.ok(P.explainReason('MAPPING_NOT_PAUSED:PAUSE_REQUESTED').includes('재개'));
  const stages = P.mapStages(robot({ central_map: view, localization: 'CONFIRMED' }), true);
  // 미검증 지도는 적용을 확인한 상태가 아니므로 적용·위치추정을 통과로 표시하지 않는다.
  assert.deepEqual(stages.map((s) => s.ok), [false, true, false, false], JSON.stringify(stages));
  assert.ok(stages[0].text.includes('UNVERIFIED'));
  assert.ok(stages[2].text.includes('확인 불가') && stages[3].text.includes('선택한 지도에 대한 값 아님'), JSON.stringify(stages));
});
test('SAVE 대상: 층이 없으면 등록하지 않는다고 표시', () => {
  assert.deepEqual(P.saveTarget(null).body, {}); assert.ok(P.saveTarget({}).note.includes('등록하지 않습니다'));
  assert.deepEqual(P.saveTarget({ floorId: 'f1' }).body, { floor_id: 'f1' });
  assert.deepEqual(P.saveTarget({ floorId: 'f1', areaId: 'a1' }).body, { floor_id: 'f1', area_id: 'a1' });
});
test('SAVE 결과: 저장 성공과 등록 실패를 구분한다', () => {
  assert.ok(P.describe('FAILED', 'SAVED_NOT_REGISTERED: HTTP 422; files /x').text.includes('등록 실패'));
  assert.ok(P.describe('FAILED', 'SAVED_REGISTRATION_UNCONFIRMED: no server answer').text.includes('미확인'));
  assert.equal(P.describe('FAILED', 'SAVE_FAILED').ok, false);
});
test('목표 멱등 키: 응답 없는 같은 목표만 같은 키', () => {
  let n = 0; const keys = H.createGoalKeys(() => String(++n));
  const body = (x = 1, over = {}) => ({ robot_id: 'R', goal: { frame_id: 'map', x, y: 2, yaw_rad: 0 }, note: '', map_id: 'm', map_version: 'v', lease_id: 'lease_3', lease_epoch: 3, ...over });
  const a = body(); a.idempotency_key = keys.keyFor(a);
  keys.unanswered(a);
  assert.equal(keys.keyFor(body()), a.idempotency_key);
  for (const other of [body(1.5), body(1, { map_version: 'v2' }), body(1, { lease_epoch: 4 }), body(1, { robot_id: 'S' })]) assert.notEqual(keys.keyFor(other), a.idempotency_key);
  keys.answered();
  assert.notEqual(keys.keyFor(body()), a.idempotency_key);
});

test('지도 승인 표시: 승인돼도 게이트 확인 전에는 주행 불가, 버튼은 admin과 서버 PASS에만', () => {
  const R = require(path.join(dir, 'registry_upload.js'));
  const view = { map_version_id: 'mv_1', integrity: 'OK', quarantine: 'CLEAR', verification_status: 'VERIFIED', approval: 'APPROVED_SIMULATION',
    latest_evaluation: { verdict: 'PASS', reviewed: false, reasons: [], policy_id: 'p', evaluation_id: 'ev_1' }, active_policies: ['p'], drivable: false };
  const rows = Object.fromEntries(R.approvalRows(view));
  assert.ok(rows['주행 가능'].startsWith('불가') && rows['게이트 확인'].startsWith('없음'), JSON.stringify(rows));
  assert.ok(Object.fromEntries(R.approvalRows(null))['승인 상태'].includes('확인 불가'));
  assert.equal(R.approvalActions(view, true).approve, true);
  assert.deepEqual(R.approvalActions(view, false), { approve: false, revoke: false, quarantine: false, clear: false });
  for (const over of [{ latest_evaluation: null }, { latest_evaluation: { ...view.latest_evaluation, verdict: 'INCONCLUSIVE' } },
    { latest_evaluation: { ...view.latest_evaluation, reviewed: true } }, { quarantine: 'UNKNOWN' }, { integrity: 'FAILED' }]) {
    assert.equal(R.approvalActions({ ...view, ...over }, true).approve, false, JSON.stringify(over));
  }
});
test('맵핑 시작 문구: STOPPED는 같은 지도 이어서 만들기, IDLE은 새 지도라고 하지 않는다', () => {
  const at = (mapping) => P.mappingStartText(robot({ goal_gate: { armed: true, mapping, state: 'IDLE' } }), true);
  assert.equal(at('STOPPED').label, '같은 지도 이어서 만들기'); assert.ok(at('STOPPED').note.includes('새 지도'));
  assert.deepEqual(at('IDLE'), { label: '맵핑 시작', note: '' });
  assert.equal(P.mappingStartText(robot(), false).label, '맵핑 START');
});

console.log(`${ran - failed}/${ran} passed`);
process.exit(failed ? 1 : 0);
