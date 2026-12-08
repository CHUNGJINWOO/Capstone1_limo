#!/usr/bin/env bash
# 보안 필수 실행: SROS2 설정이 완전하지 않으면 프로세스를 시작하지 않는다(비보안 자동 폴백 금지).
# 사용: secure_exec.sh <명령> [인자...]   — 환경: ROS_SECURITY_ENABLE=true, ROS_SECURITY_STRATEGY=Enforce, keystore·enclave 필수.
# 왜: ROS 2는 보안 변수가 없으면 아무 경고 없이 비보안으로 참가한다. 다른 참가자는 거부하더라도, 그런 프로세스가 도는 것 자체를
# 막아야 설정 실수를 바로 알 수 있다. 어떤 검사도 통과하지 못하면 종료 코드 78(설정 오류).
set -u
fail() { echo "SECURE_EXEC_REFUSED: $*" >&2; exit 78; }
[ "${ROS_SECURITY_ENABLE:-}" = true ] || fail "ROS_SECURITY_ENABLE!=true"
[ "${ROS_SECURITY_STRATEGY:-}" = Enforce ] || fail "ROS_SECURITY_STRATEGY!=Enforce"
ks="${ROS_SECURITY_KEYSTORE:-}"; e="${ROS_SECURITY_ENCLAVE_OVERRIDE:-}"
[ -n "$ks" ] && [ -d "$ks" ] || fail "keystore missing"
[ -n "$e" ] || fail "enclave not set"
d="$ks/enclaves$e"
for f in cert.pem key.pem identity_ca.cert.pem permissions_ca.cert.pem governance.p7s permissions.p7s; do
  [ -s "$d/$f" ] || fail "enclave file missing: $e/$f"
done
[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] && [ -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ] || fail "link transport profile missing"
[ -z "${ROS_DISCOVERY_SERVER:-}" ] || fail "ROS_DISCOVERY_SERVER set (secure candidate uses static peers)"
exec "$@"
