// [Claude-04] 가상망에서 기록한 표시 값(web_views.jsonl)을 화면 함수에 넣어 대표 시점의 문장을 출력한다.
'use strict';
const fs = require('fs'), path = require('path');
const [dir, file, ...picks] = process.argv.slice(2);
const O = require(path.resolve(dir, 'distributed_ops_panel.js'));
const rows = fs.readFileSync(file, 'utf8').trim().split('\n').map(JSON.parse).filter((r) => r.view);
const t0 = rows[0].t;
for (const p of picks) {
  const r = rows.find((x) => x.t - t0 >= Number(p));
  const out = O.statusRows({ robot_id: r.robot, online: r.online, distributed: r.view }, true);
  console.log('--- t=%s\n%s', p, out.filter((v) => ['연결', '시계 게이트', '통신', '승인'].includes(v.label)).map((v) => `${v.ok ? '정상' : '주의'} | ${v.label}: ${v.text}`).join('\n'));
}
