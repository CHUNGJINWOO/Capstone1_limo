// [Claude-04 D28] 온보드 화면 순수 함수 확인(브라우저 렌더링 확인이 아니다). 실행: node tests/test_onboard_panel.mjs
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
const M = createRequire(import.meta.url)('../fleet_control/server/fleet_server/static/mapping_panel.js');
const agent = { mode: 'real', simulated: false, mapping_worker: true, mapping_profile: 'onboard_motor_locked' };
const ok = () => ({ online: true, agent, state: { battery: { voltage_v: 11.6 }, errors: [], onboard: { motor_path: 'LOCKED', cmd_vel_subscribers: 0,
  safety: { state: 'NORMAL', latched: false, reason: '', motor_output: 'LOCKED', age_s: 0.1, stall_suspect: false }, pkg_temp_c: 55, throttle_count: 0 } } });
const tone = (r, label) => M.onboardLines(r).find((l) => l.label === label)?.tone;
assert.equal(M.isOnboard(ok()), true);
assert.equal(M.realRobotBlocks(ok()), null);
assert.equal(tone(ok(), '모터 출력'), 'ok'); assert.equal(tone(ok(), '안전 계층'), 'ok');
const off = ok(); off.online = false;
assert.ok(M.onboardLines(off).every((l) => l.tone === 'bad')); assert.equal(M.onboardLines(off)[0].label, '연결');
const armed = ok(); armed.state.onboard.motor_path = 'ARMED'; assert.equal(tone(armed, '모터 출력'), 'bad');
const subs = ok(); subs.state.onboard.cmd_vel_subscribers = 1; assert.equal(tone(subs, '모터 출력'), 'bad');
const stale = ok(); stale.state.onboard.safety.age_s = 9; assert.equal(tone(stale, '안전 계층'), 'bad');
const latched = ok(); latched.state.onboard.safety.latched = true; assert.equal(tone(latched, '안전 계층'), 'bad');
const nosafe = ok(); nosafe.state.onboard.safety = null; assert.equal(tone(nosafe, '안전 계층'), 'bad');
const novolt = ok(); novolt.state.battery.voltage_v = null; novolt.state.onboard.pkg_temp_c = null;
assert.equal(tone(novolt, '배터리'), 'warn'); assert.equal(tone(novolt, 'CPU 온도'), 'warn');
const none = ok(); delete none.state.onboard; assert.equal(M.onboardLines(none)[0].tone, 'bad');
const stall = ok(); stall.state.onboard.safety.stall_suspect = true; assert.equal(tone(stall, '걸림 의심'), 'warn');
const plain = { online: true, agent: { mode: 'real', simulated: false } };
assert.equal(M.isOnboard(plain), false); assert.deepEqual(M.onboardLines(plain), []); assert.equal(M.realRobotBlocks(plain).length, 3);
console.log('ONBOARD_PANEL_PURE_TESTS_PASS');
