#!/usr/bin/env bash
# ACL 수정안과 g3g4 실행기의 오프라인 시험(ROS 노드·DDS·Gazebo 없음). 통합 사본(U5r8)·f8·기존 기록은 읽기만 한다.
# 사용: offline_unit.sh <새 폴더 이름 d5_acl_unit_...> <자원 반환 기록 파일>
# 순서: 공용 flock 획득(끝까지 유지) → 잔류 확인 → G1 기준선 → 새 폴더에 사본+패치 → 수정 전(읽기 전용)·후 같은 시험 → 새 ACL 시험
#       → g3g4 실행기 시험 → 기존 기록 대조(읽기 전용) → 기준선 재확인. 시험 하나가 실패해도 나머지 결과를 남기고 종료 1.
set -u
NAME="${1:?새 폴더 이름}"; RETURN="${2:?자원 반환 기록 파일}"
PREP="$(cd "$(dirname "$0")/.." && pwd)"; EXPS="$(cd "$PREP/.." && pwd)"; REPO="$(cd "$EXPS/.." && pwd)"
U="$EXPS/d5_integ_v1_20261129_U5r8"; F8="$EXPS/d5_clk_4c_fix_20261129_F8n6"; R7="$EXPS/d5_integ_prep_20261129_R7m3"
C9="$EXPS/d5_wd_reg_run_20261129_C9w4"; PATCH="$PREP/patches/acl_verdict_v3.patch"; DEST="$EXPS/$NAME"
F8RAW="$REPO/local_data/raw_results/d5_vnet_raw/d5_clk_4c_fix_20261129_F8n6"
DIST="$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
case "$NAME" in d5_acl_unit_*) ;; *) echo "새 폴더 이름은 d5_acl_unit_ 로 시작해야 함" >&2; exit 2;; esac
[ -s "$RETURN" ] || { echo "자원 반환 기록이 없음: $RETURN" >&2; exit 30; }
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 26; }
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" >&2; exit 27; }
busy="$(pgrep -af 'run_gazebo|run_a3|gzserver|ign gazebo|gz sim|run_vnet\.sh' | grep -v shell-snapshots || true)"
[ -z "$busy" ] || { echo "다른 시험 프로세스가 있어 시작하지 않음: $busy" >&2; exit 28; }
(cd "$U" && sha256sum -c --quiet baseline/candidate.sha256) || { echo "U5r8 기준선 불일치" >&2; exit 22; }
mkdir "$DEST" "$DEST/logs" "$DEST/tree" || exit 26
cp "$RETURN" "$DEST/logs/resource_return.txt"
set -C
log() { echo "$*" | tee -a "$DEST/logs/summary.txt"; }
log "START $(date -Is) patch=$(sha256sum "$PATCH" | cut -c1-16) base_candidate=$(sha256sum "$U/baseline/candidate.sha256" | cut -c1-16)"
(cd "$U" && tar --exclude=__pycache__ -cf - analysis tests candidate security tools clock_ingest) | tar -C "$DEST/tree" -xf - || exit 3
patch -d "$DEST/tree" -p1 --no-backup-if-mismatch -f -i "$PATCH" > "$DEST/logs/patch.log" 2>&1 || { log "PATCH_FAILED"; exit 4; }
ROSDIST="set +u; source /opt/ros/humble/setup.bash; source '$DIST/setup.bash'; export PYTHONDONTWRITEBYTECODE=1;"
rc=0
# iso <로그> <제한 s> <추가 unshare 옵션> <명령>: 새 tmpfs /tmp + 빈 네트워크(loopback만)
# tmpfs 크기는 제한하지 않는다(기본 = 메모리의 절반). 판정기의 디스크 하한 5 GB가 /tmp의 대역 폴더에도 적용되기 때문이다.
iso() {
  local name="$1" limit="$2" extra="$3"; shift 3
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 \
    nice -n 10 timeout --kill-after=10 "$limit" unshare -rnm $extra bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $*" \
    > "$DEST/logs/$name.log" 2>&1 9>&-
  local r=$?
  log "$name rc=$r $(grep -aE '^Ran [0-9]+ tests?|^OK|^FAILED' "$DEST/logs/$name.log" | tr '\n' ' ') $(date +%T)"
  return $r
}
ro() { printf "mount --bind '%s' '%s' && mount -o remount,bind,ro '%s' && " "$1" "$1" "$1"; }
for t in test_clock_evidence test_clock_harness test_preserve_rules; do
  iso "base_$t" 600 "" "$(ro "$U") cd '$U' && $ROSDIST python3 -s -B tests/$t.py" || rc=1
  iso "patched_$t" 600 "" "cd '$DEST/tree' && $ROSDIST python3 -s -B tests/$t.py" || rc=1
done
iso patched_test_acl_verdict 600 "" "cd '$DEST/tree' && $ROSDIST python3 -s -B tests/test_acl_verdict.py" || rc=1
iso g3g4_runner 600 "-pf --mount-proc" "cd '$R7' && D5_ISOLATED=1 python3 -s -B tests/test_g3g4_run.py" || rc=1
iso replay_acl_gate 300 "" "$(ro "$F8") $(ro "$F8RAW") cd '$DEST/tree' && $ROSDIST python3 -s -B '$PREP/tools/replay_records.py' gate '$DEST/tree' '$F8'" || rc=1
iso replay_g3g4_verify 120 "" "$(ro "$C9") python3 -s -B '$PREP/tools/replay_records.py' g3g4 '$R7/tools' '$EXPS'" || rc=1
(cd "$DEST/tree" && for f in tests/vnet/evidence_rules.py tests/vnet/preserve_raw.py analysis/verify_raw.py tests/test_preserve_rules.py; do
   cmp -s "$f" "$U/$f" && cmp -s "$f" "$F8/$f" || { echo "preservation file changed: $f"; exit 1; }; done && echo "preservation v2 files identical to U5r8 and f8") \
   > "$DEST/logs/preservation_identity.log" 2>&1; r=$?; log "preservation_identity rc=$r"; [ "$r" = 0 ] || rc=1
(cd "$U" && sha256sum -c --quiet baseline/candidate.sha256) && log "U5r8_baseline_after OK" || { log "U5r8_baseline_after CHANGED"; rc=1; }
(cd "$F8" && sha256sum -c --quiet baseline/candidate.sha256) && log "f8_baseline_after OK" || { log "f8_baseline_after CHANGED"; rc=1; }
log "leftover: $(pgrep -fc -- "$NAME/tree" || true)"
log "DONE rc=$rc $(date -Is)"
exit "$rc"
