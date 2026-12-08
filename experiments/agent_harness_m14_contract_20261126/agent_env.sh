# 격리 후보용 셸 어댑터. 인수는 기존 agent-id/client 뒤에 격리 controller root를 추가한다.
if [ -z "${1:-}" ] || [ -z "${2:-}" ] || [ -z "${3:-}" ]; then
    echo "usage: source agent_env.sh AGENT CLIENT ISOLATED_CONTROLLER" >&2
    return 2 2>/dev/null || exit 2
fi
export HARNESS_AGENT_ID="$1" HARNESS_CLIENT="$2" HARNESS_CUTOVER_ROOT="$3"
unset HARNESS_SESSION_ID
HARNESS_CUTOVER_PY="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/cutover.py"
_harness_route() {
    local repo
    repo="$(git rev-parse --show-toplevel)" || return
    python3 -B "$HARNESS_CUTOVER_PY" --root "$HARNESS_CUTOVER_ROOT" --repo "$repo" route "$@"
}
harness_start() {
    local started session
    started="$(_harness_route start "$@")" || return
    session="$(python3 -c 'import json,sys; print(json.load(sys.stdin)["session_id"])' <<< "$started")" || return
    export HARNESS_SESSION_ID="$session"
    printf '%s\n' "$started"
}
harness() {
    local arg
    for arg in "$@"; do
        case "$arg" in
            --hook|--hook=*) _harness_route "$@"; return ;;
        esac
    done
    if [ "${1:-}" = start ]; then
        shift
        harness_start "$@"
    else
        _harness_route "$@"
    fi
}
