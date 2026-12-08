#!/usr/bin/env bash
# 1단계 통합용: **이 명령 하나에만** ACL 수정 rmw(rmw_fastrtps 6.2.11 + PR #697)를 적용한다. 사용: with_acl_rmw.sh <명령> [인자...]
# 왜 래퍼인가: launch 전체나 셸에 LD_LIBRARY_PATH를 export하면 자식인 clock_ingest·spawn_clock_pair가 물려받아 신원 검사에 걸린다(설계대로 거부).
#   프로세스 단위로만 적용한다 — launch에서는 대상 ExecuteProcess의 cmd 맨 앞(또는 Node의 prefix=)에 이 스크립트를 둔다.
# 금지: clock_ingest_node, spawn_clock_pair.py, 그리고 그 자식(central_net)을 이 래퍼로 감싸지 않는다(2단계 전까지 기존 라이브러리·기존 검사 유지).
# D5_ACL_RMW=1 표시는 tools/rmw_scope_check.py가 '적용 의도'와 '실제 적재'를 대조하는 데 쓴다. 이 프로세스가 다시 띄우는 자식도 물려받는다는 점에 주의.
set -euo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)/build_iso/install_r1/lib"
[ -r "$R/librmw_fastrtps_cpp.so" ] && [ -r "$R/librmw_fastrtps_shared_cpp.so" ] || { echo "ACL_RMW_MISSING $R" >&2; exit 78; }
case "$(basename "${1:?명령}") ${2:-} ${3:-} ${4:-}" in
  *clock_ingest_node*|*spawn_clock_pair*) echo "ACL_RMW_REFUSED: 시계 수신부 쌍에는 1단계에서 적용하지 않는다" >&2; exit 78;;
esac
export LD_LIBRARY_PATH="$R:${LD_LIBRARY_PATH:-}" D5_ACL_RMW=1
exec "$@"
