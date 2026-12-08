// 사용: node test_drive_notice.js  — 패널 구동 구분 문구 판정 시험(브라우저 없음)
const m = require('../../server/fleet_server/static/mapping_panel.js');
const P = m && m.driveNotice ? m : globalThis.MappingPanel;
let ok = 0, n = 0; const check = (name, c) => { n++; if (c) ok++; console.log((c ? 'PASS ' : 'FAIL ') + name); };
const d = (agent) => P.driveNotice(agent === undefined ? null : { agent });
check('정보 없음 → 위험 표시', d().danger);
check('sim → SIM', d({ mode: 'sim', simulated: true }).title === 'SIM/격리' && !d({ mode: 'mock', simulated: true }).danger);
check('실차·웹맵핑 차단', d({ mode: 'real' }).title.includes('차단'));
check('실차·모터 허용 → 경고', d({ mode: 'real', real_web_mapping: true, real_web_mapping_allow_motor: true }).danger && d({ mode: 'real', real_web_mapping: true, real_web_mapping_allow_motor: true }).note.includes('자율주행'));
check('실차·잠금 설정', d({ mode: 'real', real_web_mapping: true }).title.includes('잠금') && !d({ mode: 'real', real_web_mapping: true }).danger);
check('simulated=false 는 실차', d({ simulated: false, real_web_mapping: true, real_web_mapping_allow_motor: true }).danger);
check('문자열 "true" 는 허용으로 보지 않음', d({ mode: 'real', real_web_mapping: 'true' }).title.includes('차단'));
console.log(`${ok}/${n} PASS`); process.exit(ok === n ? 0 : 1);
