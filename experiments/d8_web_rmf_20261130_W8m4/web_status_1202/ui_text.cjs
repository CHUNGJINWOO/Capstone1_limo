// [Claude-04] replay 결과(jsonl)를 실제 화면 함수에 넣어 보이는 문장을 만든다. 사용: node ui_text.cjs <static 폴더> <views.jsonl> [t_s ...]
'use strict';
const fs = require('fs'), path = require('path');
const [dir, file, ...picks] = process.argv.slice(2);
const load = (f) => require(path.resolve(dir, f));
const H = load('state_helpers.js'), O = load('distributed_ops_panel.js'), E = load('edge_panel.js');
const rows = fs.readFileSync(file, 'utf8').trim().split('\n').map(JSON.parse);
function screen(x) {
  const r = x.robot, d = r.distributed;
  const edge = E.view(r.state, d);
  return {
    mode: H.modeLabel(r).text, topGate: H.classifySafetyGate(r).label,
    motion: O.motionSummary(r, true), rows: O.statusRows(r, true).map((v) => `${v.label}: ${v.text}`),
    evidence: O.safetyEvidence(r, true).items.map((i) => `${i.label}: ${i.ok ? '정상' : '차단 · ' + O.explainReason(i.code)}`),
    mapping: O.mappingLabel(r, true), edgePanel: [edge.title, ...edge.lines], recording: (r.state.recording || {}).status || 'UNKNOWN',
  };
}
const count = new Map(); const add = (k) => count.set(k, (count.get(k) || 0) + 1);
for (const x of rows) {
  const s = screen(x), all = JSON.stringify(s);
  add('총 표본');
  if (/Edge ONLINE · Central ONLINE/.test(s.rows[0])) add('연결 줄이 "Edge ONLINE · Central ONLINE"');
  if (/CLOCK|시계/.test(all)) add('화면 어딘가에 시계 사유 있음');
  if (s.motion.reasons.some((v) => /CLOCK/.test(v))) add('상단 차단 사유(motion)에 시계 있음');
  if (/CLOCK|시계/.test(s.rows.join(' '))) add('요약 4줄(연결·센서·증거·구동)에 시계 있음');
  if (/CLOCK|시계/.test(s.edgePanel.join(' '))) add('Edge 카드에 시계 있음');
  if (/CLOCK|시계/.test(s.topGate)) add('상단 Gate 표시에 시계 있음');
  if (/STALE/.test(s.rows[1])) add('센서 줄 STALE');
  if (s.recording === 'UNKNOWN') add('녹화 상태 UNKNOWN');
}
console.log(Object.fromEntries(count));
for (const p of picks) { const x = rows.find((v) => v.t_s === Number(p)); console.log('--- t_s', p, JSON.stringify(x.truth.clock_gate)); console.log(JSON.stringify(screen(x), null, 1)); }
