#!/usr/bin/env bash
# 신규 분산 패키지만 빌드한다(기존 패키지는 건드리지 않음): --packages-select + 전용 build/install 하위 폴더.
set -eo pipefail
source "$(dirname "$0")/common.sh"
cd "$WS"
SEL=""; for p in $PKGS; do [ -d "src/$p" ] && SEL="$SEL $p"; done
colcon build --base-paths src --packages-select $SEL --build-base build/dist --install-base install/dist --event-handlers console_direct-
