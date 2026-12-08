#!/usr/bin/env bash
# 노트북의 격리 prefix에 SDK와 ROS 패키지를 빌드한다. 센서·로봇을 실행하지 않는다.
set -euo pipefail
if [ "$#" -ne 3 ]; then
  echo "사용법: $0 <Git 복제본> <SDK 소스> <새 출력 디렉터리>" >&2
  exit 2
fi
repo=$(realpath "$1")
sdk=$(realpath "$2")
out=$(realpath -m "$3")
# 원본이나 설치물을 덮지 않도록 기존 경로 및 소스 내부 출력을 거부한다.
if [ -e "$out" ] || [ -L "$out" ]; then echo "출력 경로가 이미 존재합니다: $out" >&2; exit 2; fi
case "$out/" in "$repo/"*|"$sdk/"*) echo '소스 내부에는 결과를 쓸 수 없습니다.' >&2; exit 2;; esac
if [ ! -f "$repo/capstone_ws/src/limo_capstone/package.xml" ] || [ ! -f "$sdk/CMakeLists.txt" ]; then
  echo '입력 소스 경로를 확인하세요.' >&2; exit 2
fi
# 작업공간 소스에 추적 변경이나 미추적 패키지가 있으면 빌드 대상을 확정할 수 없다.
test -z "$(git -C "$repo" status --porcelain --untracked-files=all -- capstone_ws/src)" || { echo 'ROS 소스에 미커밋 변경이 있습니다.' >&2; exit 2; }
# HEAD 외의 수정·미추적 파일이 빌드에 섞이면 동일 commit이라도 재현되지 않는다.
test "$(git -C "$sdk" rev-parse HEAD)" = e008f32ed7477c6351b49e2215f8fc5a797b8959 || { echo 'SDK commit 불일치' >&2; exit 2; }
test -z "$(git -C "$sdk" status --porcelain --untracked-files=all)" || { echo 'SDK 소스에 미커밋 변경이 있습니다.' >&2; exit 2; }
# 충돌 시 실패하는 mkdir로 새 디렉터리만 생성한다.
mkdir "$out"
out=$(realpath "$out")
# 상위 셸의 ROS overlay를 배제한다. 실제 실차 SDK와의 동등성은 미확인이다.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH LIBRARY_PATH
cmake -S "$sdk" -B "$out/sdk-build" -DCMAKE_INSTALL_PREFIX="$out/sdk" -DBUILD_TEST=OFF -DBUILD_EXAMPLES=OFF
CCACHE_DISABLE=1 cmake --build "$out/sdk-build" -j 2
cmake --install "$out/sdk-build"
# SDK가 빈 라이브러리 검색 경로를 export하므로 빌드 셸에만 경로를 지정한다.
set +u
source /opt/ros/humble/setup.bash
set -u
export CMAKE_PREFIX_PATH="$out/sdk:${CMAKE_PREFIX_PATH:-}"
export LIBRARY_PATH="$out/sdk/lib:${LIBRARY_PATH:-}"
export CCACHE_DISABLE=1 MAKEFLAGS=-j2
cd "$repo"
# map_merge의 configure가 외부 시험 데이터를 받으므로 빌드에서는 시험을 끈다.
# CMake 시험은 별도의 데이터 준비 후 실행해야 한다.
colcon --log-base "$out/log" build --base-paths capstone_ws/src --build-base "$out/build" --install-base "$out/install" --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
