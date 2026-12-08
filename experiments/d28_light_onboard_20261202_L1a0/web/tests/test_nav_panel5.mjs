// [Claude-04 D28 v5] 온보드 NAV 화면 함수(브라우저 확인 아님). 실행: node tests/test_nav_panel5.mjs <fleet_control 사본>
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
const dir = path.resolve(process.argv[2] || 'fleet_control_v5', 'server/fleet_server/static');
const NP = createRequire(import.meta.url)(path.join(dir, 'navigation_panel.js'));
const me = { name: 'op', role: 'operator' };
const robot = (profile, over = {}) => ({ robot_id: 'limo', online: true, lease: { owner: 'op', epoch: 1 }, agent: { navigation_localization: true, navigation_profile: profile, mode: 'real' },
  operating_mode: null, navigation: null, state: { localization: {} }, ...over });
// 온보드 NAV: 운용 모드 없이 지도 로딩 가능
assert.equal(NP.steps(robot('onboard_nav'), me).load, '');
assert.match(NP.steps(robot(undefined), me).load, /NAVIGATION/);          // 다른 Agent는 기존 규칙 그대로
assert.match(NP.steps(robot('onboard_nav', { lease: null }), me).load, /Lease/);
assert.match(NP.steps(robot('onboard_nav'), { name: 'v', role: 'viewer' }).load, /권한/);
// 지도 로딩 전에는 초기 위치 불가, 위치 확인 전에는 목표 불가, UNVERIFIED는 임무 불가 문구
assert.match(NP.steps(robot('onboard_nav'), me).pose, /지도를 로딩/);
const loaded = robot('onboard_nav', { navigation: { map_version_id: 'm1', localized: false, map_verified: true }, state: { localization: { status: 'CONVERGING' } } });
assert.equal(NP.steps(loaded, me).pose, ''); assert.match(NP.steps(loaded, me).goal, /CONFIRMED/);
const ok = robot('onboard_nav', { navigation: { map_version_id: 'm1', localized: true, map_verified: true }, state: { localization: { status: 'CONFIRMED' } } });
assert.equal(NP.steps(ok, me).goal, '');
console.log('NAV_PANEL_V5_PASS');
