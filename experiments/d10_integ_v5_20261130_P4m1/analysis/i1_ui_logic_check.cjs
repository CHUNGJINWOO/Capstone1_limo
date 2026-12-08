'use strict';
/* I-1 기록의 서버 화면 값(i1_pairs.jsonl)을 웹 화면 판정 함수에 넣어, 실제 게이트 상태와 어긋나는 '접수 가능' 표시가 없는지 본다(오프라인).
   브라우저 렌더링 확인이 아니다. 사용: node i1_ui_logic_check.cjs <static 폴더> <run 폴더>...
   위반: 게이트가 arm이 아니거나, 필수 안전 증거가 OK가 아니거나, 맵핑이 IDLE/STOPPED가 아닌데 화면 판정이 ADMISSIBLE.
   게이트와 서버 값이 일치로 판정된 표본만 본다(불일치는 시나리오의 점검이 이미 FAIL로 센다). */
const fs = require('node:fs');
const path = require('node:path');
const [dir, ...runs] = process.argv.slice(2);
const P = require(path.resolve(dir, 'distributed_ops_panel.js'));
let pairs = 0, used = 0, admissible = 0, blocked = 0;
const violations = [];
for (const run of runs) {
  const file = path.join(run, 'i1_pairs.jsonl');
  if (!fs.existsSync(file)) { violations.push(`${run}: i1_pairs.jsonl 없음`); continue; }
  for (const line of fs.readFileSync(file, 'utf8').split('\n').filter(Boolean)) {
    const r = JSON.parse(line); pairs++;
    if (!r.consistent || !r.gate) continue;
    used++;
    const robot = { robot_id: 'limo', online: true, distributed: r.web };
    const summary = P.motionSummary(robot, true), safety = P.safetyEvidence(robot, true);
    const sp = r.gate.safety_profile || { required: [], evidence: {} };
    const bad = sp.required.filter((n) => sp.evidence[n] !== 'OK');
    const gateBlocks = !r.gate.armed || bad.length > 0 || !['IDLE', 'STOPPED'].includes(r.gate.mapping);
    summary.state === 'ADMISSIBLE' ? admissible++ : blocked++;
    if (summary.state === 'ADMISSIBLE' && gateBlocks) violations.push(`${run} ${r.label}: 접수 가능 표시 / armed=${r.gate.armed} mapping=${r.gate.mapping} 미충족=${bad}`);
    const shownBad = safety.items.filter((i) => !i.ok).map((i) => i.name).sort().join();
    if (shownBad !== [...bad].sort().join()) violations.push(`${run} ${r.label}: 증거 표시 [${shownBad}] / 게이트 [${bad}]`);
    for (const reason of summary.reasons) P.explainReason(reason);
  }
}
console.log(JSON.stringify({ pairs, consistent_used: used, admissible, blocked, violations: violations.slice(0, 20), violation_count: violations.length }, null, 1));
// 양성 대조: 접수 가능으로 판정되는 표본이 하나도 없으면 '위반 0'은 의미가 없다.
process.exit(violations.length || !used || !admissible || !blocked ? 1 : 0);
