#!/usr/bin/env bash
# [노트북, 사용자 승인 필요: 새 묶음 배포·드라이버 새 빌드] 통합 묶음 nav_1202_2115를 LIMO 새 폴더에 풀고 해시 확인·드라이버 빌드·체크섬 갱신까지 한다.
# 기존 폴더(afternoon_1202_1530, 오늘 성공한 맵핑 구성)는 건드리지 않는다. 기존 빌드를 복사하지 않고 새로 빌드한다(몇 분).
# 사용: dec3_deploy_limo.sh
# 2026-12-08 공개 사본 수정(MODIFIED_20261208.md): 전송·원격 단계 실패를 확인하고 실패하면 완료 문구를 내지 않는다.
# 종료 코드: 2 필요한 파일·도구 없음·묶음 이름 오류, 3 묶음 해시 불일치, 4 대상 미설정·잘못됨, 5 접속·전송 실패, 6 풀기·해시 확인 실패, 7 드라이버 빌드·체크섬 갱신 실패, 8 DRY_RUN 값 오류
set -euo pipefail
fail() { echo "배포 실패: $2" >&2; exit "$1"; }
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "$HERE/env.sh" ] || fail 2 "파일 없음: $HERE/env.sh"
. "$HERE/env.sh"
BUNDLE=${BUNDLE:-nav_1202_2115}; TAR="$D3_HERE/deploy/dist/$BUNDLE.tar.gz"; WANT=${WANT_SHA:-1b8371ecc78eed64dec7cc0bd333babd54b8957417bd7532a98bd98537b2b556}
[[ "$BUNDLE" =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*$ ]] || fail 2 "묶음 이름에 허용하지 않는 문자"
[ -f "$TAR" ] || fail 2 "묶음 없음: $TAR"
for c in ssh scp sha256sum; do command -v "$c" >/dev/null || fail 2 "$c 없음"; done
got=$(sha256sum "$TAR" | cut -d' ' -f1); [ "$got" = "$WANT" ] || fail 3 "묶음 해시 불일치: $got"; echo "묶음 해시 확인 ${got:0:12}…"
limo_target_ok || fail 4 "LIMO 대상이 없거나 형식이 잘못됨: LIMO=[계정@]호스트 (env.sh의 limo_target_ok 참고)"
run scp -q -o BatchMode=yes "$TAR" "$LIMO:limo_clean_1202/" || fail 5 "묶음 전송 실패"
run ssh -n -o BatchMode=yes "$LIMO" "cd ~/limo_clean_1202 && test ! -e $BUNDLE && tar xzf $BUNDLE.tar.gz && cd $BUNDLE && sha256sum -c --quiet SHA256SUMS && echo BUNDLE_OK" \
  || fail 6 "원격에서 풀기 또는 해시 확인 실패(같은 이름의 폴더가 이미 있어도 중단합니다)"
run ssh -o BatchMode=yes "$LIMO" "set -o pipefail; cd ~/limo_clean_1202/$BUNDLE && bash deploy/build_base.sh ~/Capstone1_limo/robot_ws/src/limo_base 2>&1 | tail -n 3 && bash deploy/after_build_update_sums.sh" \
  || fail 7 "드라이버 빌드 또는 체크섬 갱신 실패"
if [ "$DRY_RUN" = 1 ]; then echo "DRY_RUN: 실제 전송·배포는 하지 않았습니다."; else echo "배포 완료. 확인: SAME(현장 소스) 3줄, SHA_OK."; fi
