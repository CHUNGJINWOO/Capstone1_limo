#!/usr/bin/env bash
# 새 통합 사본 M6c4 구성(U5r8 동결본 + ACL 판정 v3 + g3g4 도구 + 산출물). 한 번만 실행. 시험·빌드 없음.
set -euo pipefail
EXP=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments
U="$EXP/d5_integ_v1_20261129_U5r8"; F8="$EXP/d5_clk_4c_fix_20261129_F8n6"; M="$EXP/d5_integ_v2_20261129_M6c4"
A="$EXP/d5_acl_verdict_prep_20261129_V4k9"; R="$EXP/d5_integ_prep_20261129_R7m3"
chk() { [ "$(sha256sum "$1" | cut -c1-16)" = "$2" ] || { echo "HASH_MISMATCH $1 want $2"; exit 2; }; }
test ! -e "$M" || { echo "EXISTS $M"; exit 2; }
(cd "$U" && sha256sum -c --quiet baseline/candidate.sha256 && sha256sum -c --quiet baseline/analysis.sha256 && (cd baseline/freeze_u5b && sha256sum -c --quiet SHA256SUMS))
echo "U5r8 frozen intact"
chk "$A/patches/acl_verdict_v3.patch" b4dfcd0cc9ecdbcb
chk "$A/baseline/expected_result_v3.sha256" 6c190f80d559e519
chk "$R/tools/g3g4_run.sh" 4415c2314cd9dd09
chk "$R/tools/g3g4_verify_run.py" 8d968d4e20ab6a58
chk "$R/tests/test_g3g4_run.py" df6da0ed148bfc1b
mkdir -p "$M/baseline" "$M/docs" "$M/fixtures"
(cd "$U" && { awk '{print $2}' baseline/candidate.sha256; awk '{print $2}' baseline/analysis.sha256; } | xargs -d '\n' cp -a --parents -t "$M")
cp -p "$U/.gitignore" "$M/.gitignore"
(cd "$M" && sha256sum -c --quiet "$U/baseline/candidate.sha256" && sha256sum -c --quiet "$U/baseline/analysis.sha256")
echo "copy matches U5r8 ($(cat "$U/baseline/candidate.sha256" "$U/baseline/analysis.sha256" | wc -l) files)"
patch -d "$M" -p1 --forward --no-backup-if-mismatch --dry-run -i "$A/patches/acl_verdict_v3.patch" > /dev/null
patch -d "$M" -p1 --forward --no-backup-if-mismatch -i "$A/patches/acl_verdict_v3.patch"
(cd "$M" && sha256sum -c --quiet "$A/baseline/expected_result_v3.sha256"); echo "acl v3 expected hashes: $(wc -l < "$A/baseline/expected_result_v3.sha256")/$(wc -l < "$A/baseline/expected_result_v3.sha256") match"
cp -p "$R/tools/g3g4_run.sh" "$R/tools/g3g4_verify_run.py" "$M/tools/"
cp -p "$R/tests/test_g3g4_run.py" "$M/tests/"
chk "$M/tools/g3g4_run.sh" 4415c2314cd9dd09; chk "$M/tools/g3g4_verify_run.py" 8d968d4e20ab6a58; chk "$M/tests/test_g3g4_run.py" df6da0ed148bfc1b
# 수신부 산출물(U5r8에서 확인한 것)과 압축기 설치본(f8 목록 41개)
mkdir -p "$M/build_ingest/build/clock_ingest" "$M/build_edge"
cp -a "$U/build_ingest/install" "$U/build_ingest/w3-cpp.bin" "$M/build_ingest/"
cp -a "$U/build_ingest/build/clock_ingest/test_results" "$M/build_ingest/build/clock_ingest/"
(cd "$M/build_ingest" && sha256sum -c --quiet "$U/baseline/ingest_outputs.sha256")
cp -a "$F8/build_edge/install" "$M/build_edge/install"
(cd "$M/build_edge/install" && sha256sum -c --quiet "$F8/baseline/edge_install_f8_after.sha256")
chk "$M/build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec" 673f5dad9d2239c2
echo "receiver and codec outputs match"
# 만료 arm 재현용 수정 전 트리(g2_run 1단계의 입력). 실행 사본의 logs/로 복사해 쓴다.
cp -a "$U/logs/arm_prefix_tree" "$M/fixtures/arm_prefix_tree"
find "$M/fixtures" -name __pycache__ | grep -q . && { echo "pycache in fixture"; exit 2; }
for f in ingest_binary.sha256 ingest_outputs.sha256 edge_install_f8_after.sha256 codex_4c_hardened_files.sha256 f8_candidate.sha256 f8_analysis.sha256; do cp -p "$U/baseline/$f" "$M/baseline/$f"; done
cp -p "$U/baseline/candidate.sha256" "$M/baseline/u5r8_candidate.sha256"; cp -p "$U/baseline/analysis.sha256" "$M/baseline/u5r8_analysis.sha256"
echo "BUILD_DONE rejects=$(find "$M" -name '*.rej' -o -name '*.orig' | wc -l) $(date -Is)"
