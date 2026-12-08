# 사용: source scripts/agent_harness/agent_env.sh <agent-id> [client]
# Hook이 없는 에이전트(Codex·Antigravity 등)나 같은 worktree에서 두 인스턴스를 쓰는 경우, 셸에서 한 번 source하면
# HARNESS_AGENT_ID·HARNESS_CLIENT가 이 셸에만 설정되고 `harness` 함수가 생긴다. 셸 설정 파일은 고치지 않는다.
# Agent ID는 협업용 꼬리표일 뿐 인증 수단이 아니다.
if [ -z "${1:-}" ]; then echo "usage: source agent_env.sh <claude-01|claude-02|codex-01|antigravity-01> [client]"; return 2 2>/dev/null || exit 2; fi
export HARNESS_AGENT_ID="$1"
[ -n "${2:-}" ] && export HARNESS_CLIENT="$2"
HARNESS_PY="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/harness.py"
harness() { python3 "$HARNESS_PY" --repo "$(git rev-parse --show-toplevel 2>/dev/null || pwd)" "$@"; }
echo "HARNESS_AGENT_ID=$HARNESS_AGENT_ID (this shell only). Next: harness start"
