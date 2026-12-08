#!/usr/bin/env bash
# [노트북] 깊이 기울기 보정 배포(LIMO 전원 켜짐 + 사용자 승인 뒤에만). nav_1205_tilt 를 nav_1205_tilt2 로 복사해 거기에만 패치한다.
# 학습 메모: 기존 두 묶음은 고치지 않는다. 해시 목록을 갱신하지 않으면 run_nav.sh 가 시작을 거부한다.
# 2026-12-08 공개 사본 수정(MODIFIED_20261208.md): 저장소 루트 계산, 전송 전 확인, 단계별 실패 코드.
# 종료 코드: 2 필요한 파일·도구 없음, 4 대상 미설정·잘못됨, 5 접속·원본 확인·복사 실패, 6 전송 실패, 7 원격 패치·해시 확인 실패, 8 DRY_RUN 값 오류
# DRY_RUN=1: 예정된 단계만 보여 주고 ssh·scp를 한 번도 부르지 않는다.
set -euo pipefail
fail() { echo "배포 실패: $2" >&2; exit "$1"; }
H="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; ROOT="$(cd "$H/../../.." && pwd)"
ENV_SH="$ROOT/experiments/d28_light_onboard_20261202_L1a0/deploy/dec3/env.sh"
for f in "$ENV_SH" "$H/patch_depth.py"; do [ -f "$f" ] || fail 2 "파일 없음: $f"; done
for c in ssh scp; do command -v "$c" >/dev/null || fail 2 "$c 없음"; done
. "$ENV_SH"
limo_target_ok || fail 4 "LIMO 대상이 없거나 형식이 잘못됨: LIMO=[계정@]호스트 (env.sh의 limo_target_ok 참고)"
SRC=limo_clean_1202/nav_1205_tilt; DST=limo_clean_1202/nav_1205_tilt2
if [ "$DRY_RUN" = 1 ]; then
  echo "DRY: ssh $LIMO — $SRC 의 파일 확인 후 $DST 로 복사"
  echo "DRY: scp $H/patch_depth.py $LIMO:$DST/"
  echo "DRY: ssh $LIMO — $DST 에 패치, SHA256SUMS 백업·갱신·확인, $SRC 변경 없음 확인"
  echo "DRY_RUN: 접속·전송·원격 변경을 하지 않았습니다."
  exit 0
fi
need="SHA256SUMS perception/light_depth/core.py perception/light_depth/node.py localization/tilt_filter/tilt_filter_node.py config/nav2_light_nav.yaml"
ssh -n -o BatchMode=yes "$LIMO" "for f in $need; do test -f $SRC/\$f || { echo \"원본 묶음에 없음: \$f\" >&2; exit 1; }; done; command -v python3 sha256sum >/dev/null && test ! -e $DST && cp -a $SRC $DST" \
  || fail 5 "접속, 원본 묶음 확인 또는 복사 실패($DST 가 이미 있으면 중단합니다)"
scp -q -o BatchMode=yes "$H/patch_depth.py" "$LIMO:$DST/patch_depth.py" || fail 6 "patch_depth.py 전송 실패(LIMO의 $DST 는 패치 전 상태로 남음)"
ssh -n -o BatchMode=yes "$LIMO" "set -e
cd $DST
python3 -I -B patch_depth.py .
python3 -I -B - <<'PY'
import hashlib, shutil
shutil.copy2('SHA256SUMS', 'SHA256SUMS.before_depth')
changed = ['perception/light_depth/core.py', 'perception/light_depth/node.py', 'localization/tilt_filter/tilt_filter_node.py', 'config/nav2_light_nav.yaml']
h = lambda p: hashlib.sha256(open(p, 'rb').read()).hexdigest()
lines, seen = [], set()
for line in open('SHA256SUMS').read().splitlines():
    d, name = line.split(None, 1); key = name.lstrip('*'); key = key[2:] if key.startswith('./') else key
    if key in changed:
        line = f'{h(key)}  {name}'; seen.add(key)
    lines.append(line)
lines += [f'{h(p)}  ./{p}' for p in changed if p not in seen]
open('SHA256SUMS', 'w').write(chr(10).join(lines) + chr(10))
PY
sha256sum -c --quiet SHA256SUMS
echo HASH_OK
cd ../nav_1205_tilt
sha256sum -c --quiet SHA256SUMS
echo SOURCE_UNCHANGED" || fail 7 "원격 패치 또는 해시 확인 실패($DST 를 사용하지 마세요)"
echo "배포 완료. 스택 시작: NAV_LIMO_DIR=$DST ... capstone.sh robot field1205a nav"
