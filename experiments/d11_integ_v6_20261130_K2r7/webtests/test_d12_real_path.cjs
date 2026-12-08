'use strict';
/* [D12] 안내 Lease 연장 조건, 현장 평가 요청 본문, 현장 승인 표시(node). 사용: node webtests/test_d12_real_path.cjs <static 폴더> */
const assert = require('node:assert/strict');
const path = require('node:path');
const dir = path.resolve(process.argv[2]);
const G = require(path.join(dir, 'guide_panel.js'));
const R = require(path.join(dir, 'registry_upload.js'));
let n = 0;
const base = () => ({ visible: true, me: { name: 'admin', role: 'admin' }, service: { enabled: true, operator: 'admin', lease_epoch: 3 },
  lease: { owner: 'admin', epoch: 3, ttl_s: 60, remaining_s: 30 } });
const ttl = (change) => { const a = base(); change(a); n += 1; return G.renewTtl(a); };
assert.equal(ttl(() => {}), 60);
for (const change of [(a) => { a.visible = false; }, (a) => { a.me = null; }, (a) => { a.me.role = 'operator'; }, (a) => { a.service.enabled = false; },
  (a) => { a.service.operator = 'other'; }, (a) => { a.lease.owner = 'rmf-R'; }, (a) => { a.lease.epoch = 4; }, (a) => { a.lease = null; },
  (a) => { a.lease.remaining_s = 50; }, (a) => { a.lease.remaining_s = 0; }, (a) => { a.lease.ttl_s = undefined; }]) assert.equal(ttl(change), null);
const body = R.siteEvaluationBody('QQ==', 'ab', 'r1'); n += 1;
assert.deepEqual([body.policy_id, body.scope, body.items[0].kind, body.items[0].used_for_mapping], ['capstone1-real-site-v1', 'REAL_SITE', 'real_site_check_v1', false]);
const rows = Object.fromEntries(R.approvalRows({ map_version_id: 'mv', integrity: 'OK', quarantine: 'CLEAR', verification_status: 'VERIFIED',
  approval: 'APPROVED_REAL_SITE', approved_robot_id: 'limo1', gate_check: 'PER_ARM', drivable: false, active_policies: ['capstone1-real-site-v1'] }));
n += 1; assert.ok(rows['승인 근거'].includes('limo1') && rows['주행 가능'].startsWith('불가') && rows['게이트 확인'].includes('게이트'), JSON.stringify(rows));
console.log(`Ran ${n}, failed 0`);
const H = require(path.join(dir, 'state_helpers.js'));
const op = { role: 'operator', robot_id: 'R' }, mine = { robot_id: 'R', created_by: 'admin' };
assert.deepEqual([H.mayCancel(op, mine), H.mayCancel(op, { robot_id: 'X' }), H.mayCancel({ role: 'operator' }, mine), H.mayCancel(op, { robot_id: 'R', created_by: 'rmf-R' }),
  H.mayCancel({ role: 'viewer', robot_id: 'R' }, mine), H.mayCancel({ role: 'admin' }, { robot_id: 'X', created_by: 'rmf-X' })], [true, false, false, false, false, true]);
assert.deepEqual([H.mayStop(op, { robot_id: 'R', distributed: {} }), H.mayStop(op, { robot_id: 'X', distributed: {} }), H.mayStop(op, { robot_id: 'R' }),
  H.mayStop({ role: 'operator' }, { robot_id: 'R', distributed: {} })], [true, false, false, false]);
assert.ok(H.STOP_TEXT.UNCONFIRMED.includes('비상정지'));
console.log('operator buttons ok');
