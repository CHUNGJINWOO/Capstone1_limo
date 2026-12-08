'use strict';
/* 분산 구성의 참고용 로봇 위치 표시 판정(node, DOM·네트워크 없음). 사용: node webtests/test_d10_reported_pose.cjs <static 폴더> */
const assert = require('node:assert/strict');
const path = require('node:path');
const H = require(path.join(path.resolve(process.argv[2]), 'state_helpers.js'));

const meta = { bound_map_id: 'slam-c1', bound_map_version: 'live' };
const robot = (over = {}, dist = {}, pose = {}, central = {}) => Object.assign({
  robot_id: 'R', online: true, state_age_s: 0.4,
  distributed: Object.assign({ central: 'ONLINE', localization: 'CONFIRMED', map_id: 'slam-c1', map_version: 'live' }, dist),
  state: { pose: Object.assign({ x: -2.4, y: -5.5, yaw: 1.0, frame_id: 'map', age_s: 0.1 }, pose),
    distributed: { central: Object.assign({ report_age_s: 0.2 }, central) } },
}, over);

const fresh = H.reportedPose(robot(), meta);
assert.deepEqual([fresh.show, fresh.x, fresh.y, fresh.yaw], [true, -2.4, -5.5, 1.0]);
assert.ok(Math.abs(fresh.age_s - 0.7) < 1e-9);

const hidden = [
  ['오래됨(서버 수신 뒤 경과)', robot({ state_age_s: 1.9 }), meta, '오래됨'],
  ['오래됨(TF 나이)', robot({}, {}, { age_s: 5 }), meta, '오래됨'],
  ['게이트의 위치 없음 표시값', robot({}, {}, { age_s: 1e9 }), meta, '오래됨'],
  ['TF 나이 없음', robot({}, {}, { age_s: null }), meta, '나이 확인 불가'],
  ['음수 나이', robot({}, {}, { age_s: -1 }), meta, '나이 확인 불가'],
  ['Central 표본 나이 없음', robot({}, {}, {}, { report_age_s: undefined }), meta, '나이 확인 불가'],
  ['서버 나이 없음', robot({ state_age_s: null }), meta, '나이 확인 불가'],
  ['위치추정 미확정', robot({}, { localization: 'UNCONFIRMED' }), meta, '미확정'],
  ['Central 오래됨', robot({}, { central: 'STALE' }), meta, '끊김'],
  ['오프라인(서버 연결 끊김 때 화면이 만드는 값)', robot({ online: false }), meta, '끊김'],
  ['다른 지도 그림', robot(), { bound_map_id: 'other', bound_map_version: 'live' }, '지도'],
  ['다른 지도 버전', robot(), { bound_map_id: 'slam-c1', bound_map_version: 'v2' }, '지도'],
  ['지도 결속 없는 그림', robot(), {}, '지도'],
  ['그림 없음', robot(), null, '지도'],
  ['map이 아닌 좌표계', robot({}, {}, { frame_id: 'odom' }), meta, '형식'],
  ['숫자가 아닌 좌표', robot({}, {}, { x: '1' }), meta, '형식'],
  ['방향 없음', robot({}, {}, { yaw: undefined }), meta, '형식'],
];
for (const [name, r, m, word] of hidden) {
  const out = H.reportedPose(r, m);
  assert.equal(out.show, false, name);
  assert.ok(out.reason.includes(word), `${name}: ${out.reason}`);
  assert.equal(out.x, undefined, name);
}
// 단일 구성과 위치값이 없는 보고는 기존 표시 규칙을 건드리지 않는다.
assert.equal(H.reportedPose(robot({ distributed: null }), meta), null);
assert.equal(H.reportedPose(Object.assign(robot(), { state: {} }), meta), null);
assert.equal(H.reportedPose(null, meta), null);
console.log(`Ran ${1 + hidden.length + 3}, failed 0`);
