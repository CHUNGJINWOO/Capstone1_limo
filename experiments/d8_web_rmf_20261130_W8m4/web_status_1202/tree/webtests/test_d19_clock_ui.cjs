'use strict';
// [Claude-04 D19] 시계 게이트 표시 문장. 사용: node test_d19_clock_ui.cjs <static 폴더>
const assert = require('assert/strict');
const path = require('path');
const dir = path.resolve(process.argv[2]);
const P = require(path.join(dir, 'distributed_ops_panel.js'));
const E = require(path.join(dir, 'edge_panel.js'));
let failed = 0, ran = 0;
const test = (name, fn) => { ran++; try { fn(); console.log('ok   ' + name); } catch (e) { failed++; console.log('FAIL ' + name + ' :: ' + e.message); } };
const robot = (clock, top = {}) => ({ robot_id: 'R', online: true, ...top, distributed: { central: 'ONLINE', edge: 'ONLINE', safety_gate: 'NORMAL', motion_allowed: false,
  block_reasons: ['X'], goal_gate_connected: true, sensors: { lidar: { status: 'STALE', data_age_s: 190 } }, ...(clock === undefined ? {} : { clock_gate: clock }) } });
const shut = { ok: false, reason: 'CLOCK_OFFSET_EXCEEDS_LIMIT', latched: false };
test('닫힘: 연결 줄은 정상이 아니고 센서 전달 차단을 적는다', () => {
  const rows = P.statusRows(robot(shut), true);
  assert.equal(rows.length, 5); assert.equal(rows[0].ok, false); assert.ok(rows[0].text.includes('센서 전달 차단'));
  assert.equal(rows[4].label, '시계 게이트'); assert.equal(rows[4].ok, false); assert.ok(rows[4].text.includes('CLOCK_OFFSET_EXCEEDS_LIMIT'));
  assert.ok(!rows[4].text.includes('유지'));
  assert.ok(P.statusRows(robot({ ...shut, latched: true }), true)[4].text.includes('다시 시작할 때까지 유지'));
});
test('열림: 주행 허가가 아니라고 적는다', () => {
  const rows = P.statusRows(robot({ ok: true, reason: 'OK', latched: false }), true);
  assert.equal(rows[0].ok, true); assert.ok(rows[4].text.includes('주행 허가 아님'));
});
test('보고 없음: 줄을 만들지 않고 기존 네 줄 그대로', () => {
  for (const c of [undefined, null, {}, { ok: 'false' }]) assert.equal(P.statusRows(robot(c), true).length, 4);
});
test('서버 단절·OFFLINE이면 지난 시계 상태를 보이지 않는다', () => {
  for (const rows of [P.statusRows(robot(shut), false), P.statusRows(robot(shut, { online: false }), true)]) {
    assert.equal(rows.length, 4); assert.ok(!JSON.stringify(rows).includes('CLOCK'));
  }
});
test('Edge 카드: 닫힘은 경고와 사유, 열림·없음은 기존 문장', () => {
  const v = E.view({}, robot(shut).distributed);
  assert.equal(v.level, 'warn'); assert.ok(v.title.includes('센서 전달 차단')); assert.ok(v.lines.some((l) => l.includes('CLOCK_OFFSET_EXCEEDS_LIMIT')));
  for (const c of [undefined, { ok: true }]) assert.equal(E.view({}, robot(c).distributed).title, 'Edge 연결 보고 수신');
  assert.ok(!JSON.stringify(E.view({}, { ...robot(shut).distributed, edge: 'STALE' })).includes('CLOCK'));
});
test('복구 대기는 닫힘과 구분해 적고 자동 재개가 없다고 적는다', () => {
  const t = P.statusRows(robot({ ok: false, reason: 'CLOCK_REPROVING:CLOCK_OFFSET_EXCEEDS_LIMIT', latched: false }), true)[4].text;
  assert.ok(t.includes('복구 대기') && t.includes('자동 재개 없음'), t);
  assert.ok(!P.statusRows(robot(shut), true)[4].text.includes('복구 대기'));
});
test('통신 지연·끊김 줄은 보고가 있을 때만, 정상만 정상으로', () => {
  const row = (edge_link) => { const r = robot(); Object.assign(r.distributed, { edge_link }); return P.statusRows(r, true).find((v) => v.label === '통신'); };
  assert.equal(row(null), undefined);
  assert.equal(row({ state: 'NORMAL', heartbeat_age_s: 0.02 }).ok, true);
  const d = row({ state: 'DELAYED', heartbeat_age_s: 1.4 }); assert.equal(d.ok, false); assert.ok(d.text.includes('지연') && d.text.includes('1.4 s'), d.text);
  assert.ok(row({ state: 'LINK_DOWN', heartbeat_age_s: null }).text.includes('끊김'));
  assert.equal(row({ state: 'ELSE' }).ok, false);
});
test('승인 무효 안내는 사유가 있고 arm 전일 때만', () => {
  const row = (goal_gate) => { const r = robot(); r.distributed.goal_gate = goal_gate; return P.statusRows(r, true).find((v) => v.label === '승인'); };
  const v = row({ armed: false, last_invalidation: 'EDGE_LINK_LOST' });
  assert.equal(v.ok, false); assert.ok(v.text.includes('EDGE_LINK_LOST') && v.text.includes('다시 실행하지 않음'));
  for (const g of [{ armed: true, last_invalidation: 'X' }, { armed: false, last_invalidation: null }, {}]) assert.equal(row(g), undefined);
});
console.log(`Ran ${ran}, failed ${failed}`);
process.exit(failed ? 1 : 0);
