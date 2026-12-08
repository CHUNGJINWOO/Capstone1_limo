#!/usr/bin/env bash
# 단계별 제출 트리의 가벼운 단위시험(ROS 노드·DDS 없음, 공용 잠금 없음: SLOT_QUEUE 규칙 4). nice 19·2코어, 빈 network namespace.
# 사용: tools/run_steps.sh <submit/rN> <V3e 폴더>
#   <단계>/logs/after_new.log       그 단계까지의 새 시험을 단계 트리에(모두 통과해야 함)
#   <단계>/logs/before_v3e_new.log  이 단계가 더한 새 시험을 수정 전 V3e에(불통과가 있어야 구분력이 있음)
#   <단계>/logs/after_existing.log  기존 웹·게이트·Agent 단위시험을 단계 트리에
set -u
R=$(cd "${1:?}" && pwd); V=$(cd "${2:?}" && pwd)
NODE_DIR=$(dirname "$(command -v node)")
iso() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 \
  nice -n 19 ionice -c3 taskset -c 0-1 timeout --kill-after=10 300 unshare -rnm bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $1"; }
# one <트리> <이름...>: 파이썬 모듈(또는 모듈.클래스)과 *.cjs를 실행하고 실패가 있으면 1
one() { local tree=$1; shift; local rc=0 py="" ; for t in "$@"; do
    case $t in
      *.cjs) echo "== node $t"; iso "cd '$tree' && node webtests/$t candidate/fleet_control/server/fleet_server/static" 2>&1 || rc=1 ;;
      tests/*) echo "== $t"; iso "cd '$tree' && set +u; source /opt/ros/humble/setup.bash; export PYTHONDONTWRITEBYTECODE=1; python3 -s -B $t" 2>&1 || rc=1 ;;
      *) echo "== $t"; iso "cd '$tree' && D5_TREE='$tree/candidate' webtests/run.sh candidate/fleet_control $t" 2>&1 || rc=1 ;;
    esac; done; return $rc; }
EXISTING="test_d5_web_contract test_d5_followup test_d5_v2_cancel test_d5_v2_guide test_d5_v2_map test_d5_proposal_merged test_d5_v2_mapping_chain probe_recancel test_d5_v3_evidence test_d5_v3_profile test_d8_heartbeat tests/test_d5_unit.py tests/test_sp1.py tests/test_depth_start.py tests/test_adapter_reconcile.py test_d5_ops_panel.cjs test_d5_v3_ui.cjs"
declare -A ADD=( [S1_map_boundary]="test_d8_s1_map_boundary test_d8_boundaries.Unverified test_d8_s1_repro" [S1b_agent_live_type]="test_d8_s1b_agent_live"
  [S3_resume_conditions]="test_d8_boundaries.MappingState test_d8_s3_repro"
  [S5_op_attribution]="test_d8_boundaries.Attribution" [S4_distributed_save]="test_d8_boundaries.SaveRegistration"
  [S6_ui_status]="test_d5_v3_ui_status.cjs" [S7_goal_retry_rmf_bid]="test_d8_boundaries.RmfAvailability test_d8_ui.cjs" )
done_new=""
for s in S1_map_boundary S1b_agent_live_type S3_resume_conditions S5_op_attribution S4_distributed_save S6_ui_status S7_goal_retry_rmf_bid; do
  d="$R/$s"; mkdir "$d/logs" || exit 2
  done_new="$done_new ${ADD[$s]}"
  one "$d/tree" $done_new > "$d/logs/after_new.log" 2>&1; a=$?
  one "$d/tree" $EXISTING > "$d/logs/after_existing.log" 2>&1; e=$?
  # V3e 재현 근거: V3e 인터페이스만 쓰는 *_repro 시험이 있는 단계만, 수정 전 V3e에서 실행한다(접수 tests에는 넣지 않는다).
  b=-; repro=$(printf '%s\n' ${ADD[$s]} | grep '_repro$')
  if [ -n "$repro" ]; then
    if [ ! -d "$R/before_tree" ]; then mkdir "$R/before_tree" && cp -a "$V/candidate" "$V/tests" "$R/before_tree/" && cp -a "$d/tree/webtests" "$R/before_tree/" && chmod -R u+w "$R/before_tree"; fi
    mkdir "$d/evidence" || exit 2
    one "$R/before_tree" $repro > "$d/evidence/v3e_repro.log" 2>&1; b=$?
  fi
  echo "$s after_new=$a after_existing=$e v3e_repro_rc=$b $(date +%H:%M:%S)" | tee -a "$R/summary.txt"
done
