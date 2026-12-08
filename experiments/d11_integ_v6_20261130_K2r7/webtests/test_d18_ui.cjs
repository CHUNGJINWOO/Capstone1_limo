'use strict';
/* [D18] 관제 화면의 순수 로직: 미리보기 목적지 선택, 실행 구분 표시, 방문객 지도 상태 문구. 사용: node test_d18_ui.cjs <static 폴더> */
const assert = require('node:assert/strict');
const path = require('node:path');
const dir = path.resolve(process.argv[2]);
const G = require(path.join(dir, 'guide_panel.js'));
const H = require(path.join(dir, 'state_helpers.js'));
const D = require(path.join(dir, 'distributed_ops_panel.js'));
const R = require(path.join(dir, 'registry_upload.js'));
const tests = [];
const test = (name, fn) => tests.push([name, fn]);
const pick = { map_version_id: 'mv#1', x: 1.5, y: -2 };

test('미리보기에서 누른 위치는 로봇 없이도 목적지가 된다', () => {
  assert.deepEqual(G.destinationMap(undefined, true, null, pick), pick);
  assert.deepEqual(G.destinationMap({ distributed: { central_map: {} }, online: false }, true, null, pick), pick);
});
test('미리보기가 아니거나 위치가 없으면 기존 조건 그대로', () => {
  assert.ok(G.destinationMap({ distributed: {}, online: true }, true, null, null).why.includes('미리보기'));
  assert.ok(G.destinationMap({ distributed: {}, online: true }, false, null, pick).why.includes('READY'));
  assert.ok(!('x' in G.destinationMap({ navigation: { map_version_id: 'n' } }, false, null, pick)));
  assert.equal(G.destinationMap(undefined, true, null, { map_version_id: 'mv', x: NaN, y: 0 }).x, undefined);
});
test('분산 구성의 실행 구분은 Agent 값이 아니라 게이트 프로파일', () => {
  const agent = { mode: 'simulation', simulated: true };
  const real = { online: true, agent, distributed: { safety_profile: { profile: 'real_no_drive' } } };
  assert.equal(H.modeLabel(real).text, '실차 · real_no_drive');
  assert.equal(H.modeLabel(real).short, '실차');
  const sim = { online: true, agent, distributed: { safety_profile: { profile: 'gazebo' } } };
  assert.equal(H.modeLabel(sim).cls, 'sim');
  assert.equal(H.modeLabel({ online: true, agent, distributed: { safety_profile: null } }).text, '구분 미확인');
  assert.equal(H.modeLabel({ online: false, agent, distributed: { safety_profile: { profile: 'real_drive' } } }).text, '구분 미확인');
  assert.equal(H.modeLabel({ agent }).text, 'SIMULATED');
  assert.equal(H.modeLabel({ agent: { mode: 'real', simulated: false } }).text, 'real');
});
test('방문객 지도 상태 문구: 미검증 표시와 표식 수', () => {
  const text = G.visitorMapText({ policy: 'published', shown_map_version_id: 'a#b', shown_verified: false, markers: 2, unmapped: 1, destinations: 3 });
  assert.ok(text.includes('미검증 참고 지도') && text.includes('표식 2곳') && text.includes('지도에 없는 목적지 1곳') && !text.includes('#b'));
  assert.ok(G.visitorMapText({ policy: 'verified', shown_map_version_id: null, destinations: 3 }).includes('보이는 지도 없음'));
});

test('통합 지도의 저장 결과에는 원본·추가 칸·표시용이 보인다', () => {
  const rows = R.evidenceRows({ verification_evidence: { derivation: { source_map_version_id: 'a#b', added_occupied_from_free: 3, added_occupied_from_unknown: 1 } } });
  const row = rows.find((r) => r[0] === '통합 지도');
  assert.ok(row[1].includes('a#b') && row[1].includes('4칸') && row[1].includes('주행은 원본'), String(row));
  assert.ok(!R.evidenceRows({ verification_evidence: {} }).some((r) => r[0] === '통합 지도'));
});
test('원본 선택 목록은 통합본·거부·폐기를 빼고 상태를 보여 준다', () => {
  const got = R.sourceOptions([{ map_version_id: 'o#1', verification_status: 'UNVERIFIED', verification_evidence: {} },
    { map_version_id: 'm#2', verification_status: 'UNVERIFIED', verification_evidence: { derivation: { kind: 'lidar_depth_merge' } } },
    { map_version_id: 'r#3', verification_status: 'REVOKED' }]);
  assert.deepEqual(got, [{ id: 'o#1', text: 'o#1 (UNVERIFIED)' }]);
  assert.deepEqual(R.sourceOptions(undefined), []);
});
test('통합 지도 거부는 바뀐 칸을 알려 준다', () => {
  const text = R.describeError(422, { error: { code: 'policy_violation', message: 'x', detail: { code: 'derived_cells_refused', cells: { unknown_to_free: 2 } } } });
  assert.ok(text.includes('미확인→빈 칸 2칸') && text.includes('저장하지 않았습니다'), text);
  assert.ok(R.describeError(422, { error: { detail: { code: 'derived_grid_mismatch', differs: ['origin'] } } }).includes('원점'));
});
test('SAVE 결과가 정해지면 한 번만 알린다(대기 중에는 알리지 않는다)', async () => {
  const answers = [{ command_id: 'c1' }, { status: 'EXECUTING' }, { status: 'SUCCEEDED', detail: 'saved' }];
  const done = [];
  const t = D.createTracker({ request: async () => { const j = answers.shift(); return { ok: true, json: async () => j }; }, onDone: (op) => done.push(op) });
  await t.send('limo-01', 'save', {}, 'b');
  await t.poll(true, 'b');
  assert.deepEqual(done, []);
  await t.poll(true, 'b'); await t.poll(true, 'b');
  assert.deepEqual(done, ['save']);
});
test('보내지 못했거나 거부돼도 끝으로 알린다', async () => {
  const done = [];
  const t = D.createTracker({ request: async () => { throw new Error('net'); }, onDone: (op) => done.push(op) });
  await t.send('limo-01', 'save', {}, 'b');
  assert.deepEqual(done, ['save']);
});

test('폐기·격리·모르는 상태의 지도는 검증됨으로 표시하지 않는다', () => {
  assert.deepEqual(H.mapStatusLabel('VERIFIED'), { text: '검증됨(VERIFIED)', bad: false });
  assert.deepEqual(H.mapStatusLabel('VERIFIED', { is_quarantined: false }), { text: '검증됨(VERIFIED)', bad: false });
  assert.equal(H.mapStatusLabel('UNVERIFIED').bad, false);
  for (const status of ['REVOKED', 'REJECTED', 'UNKNOWN', 'toString', '', undefined]) {
    const label = H.mapStatusLabel(status);
    assert.ok(label.bad && !label.text.includes('검증됨'), `${status}: ${label.text}`);
  }
  assert.ok(H.mapStatusLabel('REVOKED').text.includes('REVOKED'));
  const q = H.mapStatusLabel('VERIFIED', { is_quarantined: true });
  assert.ok(q.bad && q.text.includes('격리') && !q.text.includes('검증됨'));
});

(async () => {
  let failed = 0;
  for (const [name, fn] of tests) { try { await fn(); console.log('ok', name); } catch (e) { failed++; console.log('FAIL', name, e.message); } }
  console.log(`Ran ${tests.length}, failed ${failed}`);
  process.exit(failed ? 1 : 0);
})();
