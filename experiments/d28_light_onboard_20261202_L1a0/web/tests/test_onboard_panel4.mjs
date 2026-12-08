// [Claude-04 D28 v2] 온보드 화면 순수 함수(브라우저 렌더링 확인 아님). 실행: node tests/test_onboard_panel2.mjs
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
const M = createRequire(import.meta.url)('../fleet_control_v4/server/fleet_server/static/mapping_panel.js');
const agent = { mode: 'real', simulated: false, mapping_worker: true, mapping_profile: 'onboard' };
const ok = (output = 'LOCKED') => ({ online: true, agent, state: { battery: { voltage_v: 11.6 }, errors: [], onboard: {
  motor: { output, problem: null, allow_motion: output === 'ARMED', base_guarded: output === 'ARMED' ? true : null, cmd_vel_subscribers: output === 'ARMED' ? 1 : 0, authority: false },
  safety: { state: 'NORMAL', latched: false, reason: '', motor_output: output, age_s: 0.1, authority: false, stall_suspect: false }, pkg_temp_c: 55, throttle_count: 0 } } });
const line = (r, label) => M.onboardLines(r).find((l) => l.label === label);
assert.equal(M.motorOutput(ok()), 'LOCKED'); assert.equal(M.motorOutput(ok('ARMED')), 'ARMED'); assert.equal(M.motorOutput({ state: {} }), 'UNKNOWN');
assert.equal(line(ok(), '모터 출력').tone, 'ok'); assert.match(line(ok(), '모터 출력').text, /^LOCKED/);
assert.equal(line(ok('ARMED'), '모터 출력').tone, 'warn'); assert.match(line(ok('ARMED'), '모터 출력').text, /^ARMED/);
const bad = ok(); bad.state.onboard.motor.problem = 'CMD_VEL_HAS_PUBLISHER'; assert.equal(line(bad, '모터 출력').tone, 'bad');
const noprob = ok(); delete noprob.state.onboard.motor.problem; assert.equal(line(noprob, '모터 출력').tone, 'bad');
assert.equal(line(ok(), '하위 드라이버 보호').tone, 'warn'); assert.equal(line(ok('ARMED'), '하위 드라이버 보호').tone, 'ok');
const ung = ok('ARMED'); ung.state.onboard.motor.base_guarded = false; assert.equal(line(ung, '하위 드라이버 보호').tone, 'bad');
const auth = ok('ARMED'); auth.state.onboard.motor.authority = true; assert.equal(line(auth, '임무 권한').tone, 'warn');
assert.match(line(ok(), '임무 권한').text, /보류/);
const mism = ok(); mism.state.onboard.safety.motor_output = 'ARMED'; assert.equal(line(mism, '안전 계층').tone, 'bad');
const off = ok(); off.online = false; assert.ok(M.onboardLines(off).every((l) => l.tone === 'bad'));
const empty = ok(); delete empty.state.onboard.motor; assert.equal(line(empty, '모터 출력').tone, 'bad');
assert.equal(M.realRobotBlocks(ok()), null);
console.log('ONBOARD_PANEL_V2_PURE_TESTS_PASS');
// v3: LiDAR OK 전 START·RESUME 비활성
const sess = (state) => ({ state, command: null });
const ctx = (r) => ({ canControl: true, online: true, workerEnabled: true, realAgent: true, leaseOwned: true, busy: false, missionActive: false, operatingMode: null, lidarWait: M.lidarWait(r) });
const withLidar = (status) => { const r = ok(); if (status === undefined) delete r.state.lidar; else r.state.lidar = { status }; return r; };
for (const bad of [undefined, 'NO_DATA', 'STALE']) {
  const a = M.allowedActions(sess('IDLE'), ctx(withLidar(bad)));
  assert.equal(a.START.enabled, false); assert.match(a.START.why, /LiDAR/);
  assert.equal(M.allowedActions(sess('PAUSED'), ctx(withLidar(bad))).RESUME.enabled, false);
  for (const [s, k] of [['MAPPING', 'PAUSE'], ['MAPPING', 'STOP'], ['PAUSED', 'STOP'], ['PAUSED', 'SAVE'], ['UNKNOWN', 'RECONCILE']]) assert.equal(M.allowedActions(sess(s), ctx(withLidar(bad)))[k].enabled, true, k);
}
assert.equal(M.allowedActions(sess('IDLE'), ctx(withLidar('OK'))).START.enabled, true);
assert.equal(M.lidarWait({ agent: { mode: 'mock', simulated: true }, state: {} }), null);
console.log('ONBOARD_PANEL_V3_LIDAR_PASS');
// v4: 초기화(RESET) 버튼 허용 상태
const ctx4 = (r, over = {}) => ({ ...ctx(r), onboard: M.isOnboard(r), ...over });
for (const s of ['IDLE', 'STOPPED', 'PAUSED']) assert.equal(M.allowedActions(sess(s), ctx4(ok())).RESET.enabled, true, s);
for (const s of ['MAPPING', 'STARTING', 'PAUSING', 'SAVING', 'STOPPING', 'RESETTING', 'UNKNOWN', 'RECONCILING']) {
  const a = M.allowedActions(sess(s), ctx4(ok())).RESET; assert.equal(a.enabled, false, s); assert.ok(a.why, s);
}
assert.equal(M.allowedActions(sess('PAUSED'), ctx4(ok(), { canControl: false })).RESET.enabled, false);
assert.equal(M.allowedActions(sess('PAUSED'), ctx4(ok(), { leaseOwned: false })).RESET.enabled, false);
assert.equal(M.allowedActions(sess('PAUSED'), ctx4(ok(), { busy: true })).RESET.enabled, false);
const notOnboard = { agent: { mode: 'sim', simulated: true, mapping_worker: true }, state: {} };
assert.equal(M.allowedActions(sess('PAUSED'), ctx4(notOnboard)).RESET.enabled, false); assert.match(M.allowedActions(sess('PAUSED'), ctx4(notOnboard)).RESET.why, /온보드/);
// 초기화는 LiDAR 대기와 무관(이동하지 않는 동작), START·RESUME은 여전히 LiDAR OK 필요
const noLidar = ctx4(withLidar('NO_DATA'));
assert.equal(M.allowedActions(sess('PAUSED'), noLidar).RESET.enabled, true); assert.equal(M.allowedActions(sess('PAUSED'), noLidar).RESUME.enabled, false);
assert.equal(M.needsLeaseRenewal({ state: 'RESETTING', epoch: 3 }, { owner: 'op', epoch: 3, remaining_s: 5 }, { name: 'op' }), true);
console.log('ONBOARD_PANEL_V4_RESET_PASS');
