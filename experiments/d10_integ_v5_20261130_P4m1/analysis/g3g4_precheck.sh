#!/usr/bin/env bash
# G3·G4 실행 **전** 사전 검사(정적. 가상망·ROS 노드를 시작하지 않는다). 실행 사본 안에서: analysis/g3g4_precheck.sh <새 기록 파일>
# 확인: preflight(해시·산출물·외부 경로·잠금·잔류), i1/restart 입력 해시, 실행기·판정기 존재와 실행 권한, 시나리오 파일, 디스크 여유.
set -u
cd "$(dirname "$0")/.." || exit 2
OUT="${1:?새 기록 파일}"; [ ! -e "$OUT" ] || { echo "기록이 이미 있음: $OUT" >&2; exit 3; }
rc=0
say() { echo "$*" | tee -a "$OUT"; }
need() { if [ -e "$1" ] && { [ "${2:-}" != x ] || [ -x "$1" ]; }; then say "OK   $1"; else say "FAIL $1 ${2:+(실행 권한 필요)}"; rc=1; fi; }
say "G3G4_PRECHECK $(date -Is) tree=$(basename "$PWD")"
python3 -I -B tests/vnet/preflight.py "$PWD" >> "$OUT" 2>&1 && say "OK   preflight" || { say "FAIL preflight (위 PREFLIGHT_PROBLEM)"; rc=1; }
for f in baseline/i1_inputs.sha256 baseline/reg_inputs.sha256; do
  if [ -s "$f" ] && sha256sum -c --quiet "$f" >> "$OUT" 2>&1; then say "OK   $f ($(wc -l < "$f"))"; else say "FAIL $f"; rc=1; fi
done
for f in analysis/i1_vrun.sh analysis/reg_vrun.sh tools/g3g4_run.sh tests/vnet/run_vnet.sh; do need "$f" x; done
for f in tools/g3g4_verify_run.py analysis/i1_report.py analysis/diag_timeline.py analysis/verify_raw.py; do need "$f"; done
for s in i1_scenario.py i1d_scenario.py i1r_scenario.py driver.py local_side.sh wd_observer.py mock_edge.py; do need "tests/vnet/$s"; done
# g3g4_run.sh가 부르는 12개 시나리오가 실제 분배표에 있는가(소스를 읽기만 한다)
python3 -I -B - >> "$OUT" 2>&1 <<'PY' && say "OK   scenarios (i1 4 + fleet + i1r 7)" || { say "FAIL scenario dispatch"; rc=1; }
import ast, re, sys
from pathlib import Path
def runners(name):
    for node in ast.parse(Path('tests/vnet/%s.py' % name).read_text()).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'RUNNERS':
            return {k.value for k in node.value.keys}
    return set()
runner = Path('tools/g3g4_run.sh').read_text()
wanted = [w for line in re.findall(r'LIST="([^"]+)"', runner) for w in line.split()]
have = {'i1_' + k for k in runners('i1_scenario')} | {'i1r_' + k for k in runners('i1r_scenario')}
if "SCEN == 'fleet'" in Path('tests/vnet/driver.py').read_text():
    have.add('fleet')
missing = [w for w in wanted if w not in have]
print('scenarios wanted=%d missing=%s' % (len(wanted), missing))
sys.exit(1 if missing or len(wanted) != 12 else 0)
PY
free="$(df -BG --output=avail . | tail -1 | tr -dc 0-9)"; [ "${free:-0}" -ge 5 ] && say "OK   disk free ${free}G" || { say "FAIL disk free ${free}G < 5G"; rc=1; }
say "G3G4_PRECHECK_RESULT=$([ $rc = 0 ] && echo OK || echo FAILED) (실행 승인과 무관한 준비 상태)"
exit $rc
