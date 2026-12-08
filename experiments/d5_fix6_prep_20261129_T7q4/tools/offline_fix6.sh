#!/usr/bin/env bash
# 수정 6건 후보의 오프라인 단위·결함 주입 시험(ROS 노드·가상망·Gazebo·빌드 없음). M6c4와 기존 기록은 읽기만 한다.
# 사용: offline_fix6.sh <접미사(영숫자)> <자원 반환 기록 파일>
# 만드는 폴더: experiments/d5_fix6_unit_<접미사>(패치 적용 사본·로그), experiments/d5_fix6_repro_<접미사>(수정 전 코드 + 새 시험).
# 단계마다 공용 flock을 잡는다. 시험 하나가 실패해도 나머지 결과를 남기고 마지막에 종료 1.
set -u
ID="${1:?접미사}"; RETURN="${2:?자원 반환 기록 파일}"; ARM="${3:-}"     # 셋째 인자: 함께 확인할 arm 패치(선택)
[ -z "$ARM" ] || ARM="$(realpath -e "$ARM")" || exit 2
case "$ID" in *[!A-Za-z0-9_]*) echo "접미사는 영숫자" >&2; exit 2;; esac
PREP="$(cd "$(dirname "$0")/.." && pwd)"; EXPS="$(cd "$PREP/.." && pwd)"; REPO="$(cd "$EXPS/.." && pwd)"
M="$EXPS/d5_integ_v2_20261129_M6c4"; U="$EXPS/d5_fix6_unit_$ID"; R="$EXPS/d5_fix6_repro_$ID"
DIST="$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
LOCK="/tmp/d5-testbench-$(id -u).lock"
[ -s "$RETURN" ] || { echo "자원 반환 기록이 없음: $RETURN" >&2; exit 30; }
[ ! -e "$U" ] && [ ! -e "$R" ] || { echo "이미 있는 시험 폴더(덮어쓰기 금지)" >&2; exit 26; }
flock -n "$LOCK" true || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" >&2; exit 27; }
busy="$(pgrep -af 'run_gazebo|run_a3|gzserver|ign gazebo|gz sim|run_vnet\.sh|slam_toolbox' | grep -v shell-snapshots || true)"
[ -z "$busy" ] || { echo "다른 시험 프로세스가 있어 시작하지 않음: $busy" >&2; exit 28; }
(cd "$M" && sha256sum -c --quiet baseline/candidate.sha256 && sha256sum -c --quiet baseline/analysis.sha256) || { echo "M6c4 기준선 불일치" >&2; exit 22; }
mkdir "$U" "$R" "$U/logs" "$U/build_ingest" "$R/logs" "$R/build_ingest" || exit 26
cp "$RETURN" "$U/logs/resource_return.txt"
set -C
log() { echo "$*" | tee -a "$U/logs/summary.txt"; }
copy() {      # M6c4의 시험에 필요한 폴더를 수정 시각까지 보존해 복사(C++ 결과의 '원본보다 새것' 판정 때문)
  (cd "$M" && tar --exclude=__pycache__ --exclude=candidate/central/runs -cf - analysis tests candidate security tools clock_ingest webtests webtools baseline) \
    | tar -C "$1" -xf - && chmod -R u+w "$1"
}
copy "$U" && copy "$R" || exit 3
python3 -I -B "$PREP/tools/make_patches.py" "$M" "$U/patches" > "$U/logs/make_patches.log" 2>&1 || { log "MAKE_PATCHES_FAILED"; exit 4; }
for p in "$U"/patches/*.patch; do patch -d "$U" -p1 --no-backup-if-mismatch -f -i "$p" >> "$U/logs/patch.log" 2>&1 || { log "PATCH_FAILED $(basename "$p")"; exit 4; }; done
# 수정 전 재현 트리: 제품·도구는 M6c4 그대로, 시험 파일(과 필수 점검 목록)만 새것
for f in tests/test_fix6_gate.py tests/test_wd_binding.py tests/test_acl_verdict.py tests/test_g3g4_run.py tools/g3g4_required_checks.json; do
  cp "$PREP/files/$f" "$R/$f" || exit 4; done
log "START $(date -Is) m6c4_candidate=$(sha256sum "$M/baseline/candidate.sha256" | cut -c1-16)"
(cd "$U/patches" && sha256sum *.patch) | tee -a "$U/logs/summary.txt"
ROS="set +u; source /opt/ros/humble/setup.bash; source '$DIST/setup.bash'; export PYTHONDONTWRITEBYTECODE=1;"
rc=0
# iso <트리> <로그> <제한 s> <unshare 추가 옵션> <명령>
iso() {
  local tree="$1" name="$2" limit="$3" extra="$4"; shift 4
  ( exec 9>>"$LOCK"; flock -n 9 || exit 27
    env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 \
      nice -n 10 timeout --kill-after=10 "$limit" unshare -rnm $extra bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && mount --bind '$M/build_ingest' '$tree/build_ingest' && mount -o remount,bind,ro '$tree/build_ingest' && cd '$tree' && $*" 9>&- \
  ) > "$tree/logs/$name.log" 2>&1
  local r=$?
  log "$(basename "$tree") $name rc=$r $(grep -aE '^Ran [0-9]+ tests?|^OK|^FAILED|^UNIT_ALL|^REPLAY_DONE' "$tree/logs/$name.log" | tr '\n' ' ' | cut -c1-200) $(date +%T)"
  return $r
}
for t in test_fix6_gate test_wd_binding test_edge_connected test_gate_edge_heartbeat test_gate_arm_expiry test_acl_verdict test_clock_evidence test_clock_harness; do
  iso "$U" "$t" 600 "" "$ROS python3 -s -B tests/$t.py" || rc=1
done
iso "$U" run_unit_all 900 "" "python3 -s -B tests/run_unit_all.py" || rc=1
iso "$U" test_g3g4_run 600 "-pf --mount-proc" "D5_ISOLATED=1 python3 -s -B tests/test_g3g4_run.py" || rc=1
iso "$U" replay_verify 300 "" "python3 -I -B '$PREP/tools/replay_verify.py' '$U' '$EXPS'" || rc=1
"$U/webtools/run_unit.sh" "fix6-web" > "$U/logs/web_unit.log" 2>&1; r=$?
items="$(grep -c ' rc=' "$U/logs/fix6-web/summary.txt" 2>/dev/null || true)"; bad="$(grep ' rc=' "$U/logs/fix6-web/summary.txt" 2>/dev/null | grep -vc ' rc=0 ' || true)"
log "web_unit rc=$r items=$items nonzero=$bad"; [ "$r" = 0 ] && [ "${items:-0}" -gt 0 ] && [ "$bad" = 0 ] || rc=1
# 결함 재현: 수정 전 코드에서는 새 시험이 **실패해야** 한다(통과하면 시험이 결함을 잡지 못하는 것 → rc 1)
for t in test_fix6_gate test_wd_binding test_acl_verdict; do
  if iso "$R" "$t" 600 "" "$ROS python3 -s -B tests/$t.py"; then log "REPRO_NOT_REPRODUCED $t"; rc=1; fi
done
if iso "$R" test_g3g4_run 600 "-pf --mount-proc" "D5_ISOLATED=1 python3 -s -B tests/test_g3g4_run.py"; then log "REPRO_NOT_REPRODUCED test_g3g4_run"; rc=1; fi
# 결합 확인(통합 아님): Claude-03의 arm 결속 후보를 먼저 얹은 사본에 같은 4패치 → 게이트·링크 시험과 단위 전체
if [ -n "$ARM" ]; then
  C="$EXPS/d5_fix6_arm_$ID"
  if mkdir "$C" "$C/logs" "$C/build_ingest" && copy "$C" && sha256sum "$ARM" | tee -a "$U/logs/summary.txt" \
      && patch -d "$C" -p1 --no-backup-if-mismatch -f -i "$ARM" > "$C/logs/patch.log" 2>&1; then
    ok=1; for p in "$U"/patches/*.patch; do patch -d "$C" -p1 --no-backup-if-mismatch -f -i "$p" >> "$C/logs/patch.log" 2>&1 || ok=0; done
    if [ "$ok" = 1 ]; then
      for t in test_fix6_gate test_gate_arm_binding test_gate_arm_expiry test_gate_edge_heartbeat test_wd_binding; do
        iso "$C" "$t" 600 "" "$ROS python3 -s -B tests/$t.py" || rc=1
      done
      iso "$C" run_unit_all 900 "" "python3 -s -B tests/run_unit_all.py" || rc=1
    else log "COMBINED_PATCH_FAILED"; rc=1; fi
  else log "COMBINED_SETUP_FAILED"; rc=1; fi
fi
(cd "$M" && sha256sum -c --quiet baseline/candidate.sha256 && sha256sum -c --quiet baseline/analysis.sha256) && log "M6c4_baseline_after OK" || { log "M6c4_baseline_after CHANGED"; rc=1; }
log "leftover: $(pgrep -fc -- "d5_fix6_[a-z]*_$ID/" || true)"
log "DONE rc=$rc $(date -Is)"
exit "$rc"
