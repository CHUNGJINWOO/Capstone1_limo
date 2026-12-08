// [Claude-06 12-04] 화면 계산부: 위치 확인·복구 요청은 운영자에게만, 서버가 세션을 줄 때만.
const assert = require('assert');
const P = require(process.env.CAPSTONE45_SNAPSHOT + '/fleet_control/server/fleet_server/static/navigation_panel.js');
const rc = { session_id: 'abc', sent: false, request: { seq: 3, boot: 'gb1', loc_epoch: 2, stamp: '1000', request_id: 7, map_version_id: 'mapA' }, stages: [{ key: 'link', label: 'L', state: 'ok', text: 't' }] };
const robot = o => ({ navigation: { map_version_id: 'mapA', recovery: Object.assign({}, rc, o) }, state: { localization: { amcl_pose: { x: 1, y: 2, yaw: 0 }, initial_pose_seq: 3 } } });
const op = { role: 'operator', name: 'operator' };
const c = P.checkView(robot(), op);
assert.deepStrictEqual([c.session_id, c.map_version_id, c.seq, c.stamp], ['abc', 'mapA', 3, '1000']);
assert.ok(P.checkView(robot(), { role: 'admin' }));
for (const me of [null, { role: 'viewer' }, { role: 'agent' }]) { assert.strictEqual(P.checkView(robot(), me), null); assert.deepStrictEqual(P.stageView(robot(), me), []); }
assert.strictEqual(P.checkView(robot({ session_id: null }), op), null);
assert.strictEqual(P.checkView(robot({ sent: true }), op), null);
assert.strictEqual(P.checkView({ navigation: {}, state: {} }, op), null);
assert.deepStrictEqual(P.stageView({ navigation: null }, op), []);
assert.strictEqual(P.stageView(robot(), op).length, 1);
console.log('panel logic OK');
