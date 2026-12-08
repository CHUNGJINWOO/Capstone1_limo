'use strict';
// 화면 논리(브라우저 없음): 차단 설명, 안전 증거 표, 건물·층 문구, 새 목표 차단. 사용: node test_d5_v3_ui.cjs <static 폴더>
const assert = require('assert/strict');
const path = require('path');
const P = require(path.resolve(process.argv[2], 'distributed_ops_panel.js'));
let failed = 0, ran = 0;
const test = (name, fn) => { ran++; try { fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message); } };

const sp = (over = {}) => ({ profile: 'mock', drive_allowed_by_profile: true, required: ['safety', 'watchdog'], evidence: { safety: 'OK', watchdog: 'OK', clock: 'NOT_REQUIRED' }, ...over });
const robot = (d = {}) => ({ robot_id: 'R', online: true, lease: { owner: 'admin', epoch: 1 }, distributed: { goal_gate_connected: true, central: 'ONLINE', edge: 'ONLINE',
  motion_allowed: true, map_view: { ok: true }, goal_gate: { armed: true, mapping: 'IDLE', state: 'IDLE' }, central_map: { state: 'NONE' }, ...d } });

test('설명에는 원래 코드가 남고 모르는 코드는 그대로 보인다', () => {
  const text = P.explainReason('EDGE_WATCHDOG_STATUS_STALE');
  assert.ok(text.includes('감시기') && text.includes('(EDGE_WATCHDOG_STATUS_STALE)'), text);
  assert.equal(P.explainReason('SOMETHING_NEW:1'), 'SOMETHING_NEW:1');
  assert.ok(P.explainReason('NEW_GOAL_EVIDENCE:safety:EDGE_SAFETY_BLOCKED:STALL_PENDING').includes('정체 판정'));
  // 접두어가 겹치는 코드는 더 구체적인 설명이 먼저다.
  assert.ok(P.explainReason('MAPPING_NOT_READY:LOCALIZATION_INVALID:TF_STALE').includes('시작할 조건'));
  assert.ok(P.explainReason('MAPPING_ACTIVE:RUNNING').includes('맵핑 중'));
});
test('필수 증거만 표시하고 빠진 항목은 정상이 아니다', () => {
  const view = P.safetyEvidence(robot({ safety_profile: sp({ required: ['safety', 'watchdog', 'declared'] }) }), true);
  assert.deepEqual(view.items.map((i) => [i.name, i.ok]), [['safety', true], ['watchdog', true], ['declared', false]]);
  assert.ok(view.note.includes('2/3'), view.note);
});
test('연결 끊김·보고 없음은 정상으로 보이지 않는다', () => {
  for (const view of [P.safetyEvidence(robot({ safety_profile: sp() }), false), P.safetyEvidence(robot(), true), P.safetyEvidence({ robot_id: 'R', online: false, distributed: { safety_profile: sp() } }, true)]) {
    assert.equal(view.items.length, 0); assert.ok(view.note.includes('미수신'), view.note);
  }
});
test('구동 없는 프로파일을 알린다', () => {
  assert.ok(P.safetyEvidence(robot({ safety_profile: sp({ profile: 'real_no_drive', drive_allowed_by_profile: false }) }), true).note.includes('승인하지 않습니다'));
});
test('새 목표 차단이면 접수 가능·준비 완료·맵핑 시작으로 보이지 않고 정지 요청은 열린다', () => {
  const r = robot({ new_goal_block: 'NEW_GOAL_EVIDENCE:safety:EDGE_SAFETY_BLOCKED:STALL_PENDING' });
  assert.equal(P.motionSummary(r, true).state, 'BLOCKED');
  assert.equal(P.readiness(r, { name: 'admin', role: 'admin' }, true).readyForMission, false);
  const out = P.evaluate({ robot: r, me: { name: 'admin', role: 'admin' }, connected: true, missions: [], pending: new Set() });
  assert.equal(out.mapping_start.enabled, false);
  for (const op of P.STOP_OPS) assert.equal(out[op].enabled, true, op);
});
test('새 목표 차단이 없으면 기존 판정과 같다', () => {
  assert.equal(P.motionSummary(robot(), true).state, 'ADMISSIBLE');
});
test('건물·층: 선택과 적용 확인을 구분하고 로봇 층을 지어내지 않는다', () => {
  const loc = { facility: 'Campus', building: 'H', level_name: '1F', area: null };
  const at = (state) => P.locationLabel(robot({ central_map: { state, location: loc } }), true);
  assert.ok(at('READY').startsWith('현재 지도: Campus · H · 1F'), at('READY'));
  assert.ok(at('SELECTED_NOT_APPLIED').includes('선택한 지도') && at('SELECTED_NOT_APPLIED').includes('확인 전'));
  assert.ok(at('CONTENT_MISMATCH').includes('확인 전'));
  assert.ok(at('LOCALIZATION_UNCONFIRMED').includes('위치 미확정'));
  assert.ok(P.locationLabel(robot(), true).includes('미지정'));
  assert.equal(P.locationLabel(robot({ central_map: { state: 'READY', location: loc } }), false), '건물·층 미확인');
});
console.log(`Ran ${ran}, failed ${failed}`);
process.exit(failed ? 1 : 0);
