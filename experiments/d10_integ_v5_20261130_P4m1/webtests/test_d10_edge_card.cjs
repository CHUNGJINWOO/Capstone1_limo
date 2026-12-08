'use strict';
/* 분산 구성의 'Edge 링크' 카드(node, DOM·네트워크 없음). 사용: node webtests/test_d10_edge_card.cjs <static 폴더> */
const assert = require('node:assert/strict');
const path = require('node:path');
const E = require(path.join(path.resolve(process.argv[2]), 'edge_panel.js'));
const state = (edge) => ({ distributed: { edge: Object.assign({ connected: true, boot_id: '7', epoch: 1, block_reasons: [] }, edge) } });
const server = (edge) => ({ edge, safety_gate: 'NOT_CONNECTED', watchdog: 'NOT_CONNECTED' });
let n = 0;
const check = (v, level, words) => { n += 1; assert.equal(v.level, level, v.title); for (const w of words) assert.ok(JSON.stringify(v).includes(w), `${w}: ${JSON.stringify(v)}`); };

check(E.view(state(), server('ONLINE')), 'none', ['Edge 연결 보고 수신', 'NOT_CONNECTED', '주행 허가가 아닙니다']);
check(E.view(state({ block_reasons: ['EDGE_TIMEOUT'] }), server('ONLINE')), 'warn', ['EDGE_TIMEOUT']);
for (const [status, level] of [['STALE', 'bad'], ['OFFLINE', 'bad'], ['UNRECEIVED', 'warn'], ['UNKNOWN', 'warn'], ['??', 'warn'], [undefined, 'warn']]) {
  const v = E.view(state({ boot_id: 'old-boot' }), server(status));
  check(v, level, ['서버 판정']);
  assert.ok(!JSON.stringify(v).includes('old-boot'), 'old values shown for ' + status);
}
// 서버 판정이 없으면(단일 구성) 기존 표시를 바꾸지 않는다. state.edge가 있으면 그 표시가 우선이다.
check(E.view(state(), null), 'none', ['분산 Edge 미구성']);
check(E.view({ edge: { status: 'ACTIVE', edge_state: 'ARMED' } }, server('STALE')), 'ok', ['Edge 링크 정상']);
// 서버와 끊기면 지난 ONLINE을 보이지 않는다.
const host = { dataset: {}, innerHTML: '' };
clearInterval(E.mount(host, { isConnected: () => false, getRobot: () => ({ state: state(), distributed: server('ONLINE') }) }));
n += 1; assert.ok(host.innerHTML.includes('확인 불가') && !host.innerHTML.includes('연결 보고 수신'), host.innerHTML);
console.log(`Ran ${n}, failed 0`);
