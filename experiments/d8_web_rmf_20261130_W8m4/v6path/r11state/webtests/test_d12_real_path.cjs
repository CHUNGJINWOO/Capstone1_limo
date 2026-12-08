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
