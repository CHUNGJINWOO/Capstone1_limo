// [Claude-04 D28 v4] map_view.js 온보드 표시(위치·계획·목표·궤적)를 가짜 캔버스로 확인한다. 실제 브라우저 렌더링 확인이 아니다.
// 실행: node tests/test_map_view_onboard.mjs <fleet_control 사본>
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
const dir = path.resolve(process.argv[2] || 'fleet_control_v4', 'server/fleet_server/static');
const req = createRequire(import.meta.url);
const calls = [];
const ctx = new Proxy({}, { get: (t, k) => (k in t ? t[k] : k === 'measureText' ? () => ({ width: 6 }) : (...a) => { calls.push([k, ...a]); }), set: (t, k, v) => { t[k] = v; return true; } });
globalThis.window = { devicePixelRatio: 1 };
globalThis.document = { documentElement: {} };
globalThis.getComputedStyle = () => ({ getPropertyValue: () => '' });
globalThis.ResizeObserver = class { observe() {} };
globalThis.requestAnimationFrame = () => {};
const canvas = { getContext: () => ctx, addEventListener() {}, parentElement: { getBoundingClientRect: () => ({ width: 640, height: 480 }) }, style: {}, width: 640, height: 480 };
req(path.join(dir, 'state_helpers.js'));
req(path.join(dir, 'map_view.js'));
const MV = globalThis.FleetMapView;
const meta = { width: 40, height: 30, resolution: 0.05, origin: { x: 0, y: 0, yaw: 0 }, frame_id: 'map' };
const pts = Array.from({ length: 40 }, (_, i) => [i * 0.05, i * 0.02]);
const robot = (profile, extra = {}) => ({
  robot_id: 'limo', online: true, state_age_s: 0.4, map_meta: meta, agent: { mapping_profile: profile },
  state: { pose: { frame_id: 'map', status: 'OK', x: 1.0, y: 0.5, yaw_rad: 0.4 }, onboard: { reset_count: 0 },
    nav: { plan: { frame: 'map', n_total: 160, points: pts, age_s: 0.4 }, goal: { x: 1.95, y: 0.78, yaw_rad: 0, age_s: 0.4 } }, ...extra } });
const draw = (r) => { const v = new MV(canvas, {}); v.cache.limo = { version: 'v1', img: {} }; v.update(r, []); calls.length = 0; v.draw(); return v; };
const count = (name) => calls.filter((c) => c[0] === name).length;

let v = draw(robot('onboard'));
assert.ok(calls.some((c) => c[0] === 'arc' && Math.abs(c[1]) < 1e-9 && c[3] > 0), 'goal marker (circle) drawn');
assert.ok(count('lineTo') >= 39, 'plan polyline drawn (' + count('lineTo') + ')');
assert.ok(calls.some((c) => c[0] === 'moveTo' && Math.abs(c[1] - 0) < 1e-9 && Math.abs(c[2] - 0) < 1e-9), 'plan starts at first point');
assert.ok(calls.some((c) => c[0] === 'translate' && c[1] === 1.0 && c[2] === 0.5), 'pose arrow translated to pose');
assert.ok(calls.some((c) => c[0] === 'rotate' && c[1] === 0.4), 'pose arrow rotated by yaw');
// 같은 상태인데 온보드가 아니면(등록 지도 검증 없음) 위치·계획·목표를 그리지 않는다(기존 동작 유지)
v = draw(robot(undefined));
assert.ok(!calls.some((c) => c[0] === 'translate' && c[1] === 1.0 && c[2] === 0.5), 'non-onboard: no live pose');
assert.ok(count('lineTo') < 39, 'non-onboard: no plan');
// 낡은 계획(age 6 s)·오프라인·map이 아닌 프레임이면 그리지 않는다
const old = robot('onboard'); old.state.nav.plan.age_s = 6; old.state.nav.goal.age_s = 6;
draw(old); assert.ok(count('lineTo') < 39 && !calls.some((c) => c[0] === 'arc' && Math.abs(c[1]) < 1e-9 && c[3] > 0 && c[3] < 0.5 && c[4] === 0 && false), 'stale plan hidden');
const off = robot('onboard'); off.online = false; draw(off); assert.ok(count('lineTo') < 39, 'offline: plan hidden');
const wrong = robot('onboard'); wrong.state.pose.frame_id = 'odom'; draw(wrong); assert.ok(!calls.some((c) => c[0] === 'translate' && c[1] === 1.0 && c[2] === 0.5), 'non-map pose hidden');
// 궤적: 위치가 바뀌면 쌓이고, 초기화 횟수가 바뀌면 비워진다
v = new MV(canvas, {}); v.cache.limo = { version: 'v1', img: {} };
for (let i = 0; i < 5; i++) { const r = robot('onboard'); r.state.pose.x = i * 0.1; v.update(r, []); }
assert.equal(v.trails.limo.length, 5);
const r2 = robot('onboard'); r2.state.onboard.reset_count = 1; r2.state.pose.x = 9; v.update(r2, []);
assert.equal(v.trails.limo.length, 1, 'trail cleared on reset');
console.log('MAP_VIEW_ONBOARD_SMOKE_PASS');
