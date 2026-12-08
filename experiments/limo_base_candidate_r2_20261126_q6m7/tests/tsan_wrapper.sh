#!/usr/bin/env bash
# TSan 빌드를 ASLR 끈 상태로 실행(커널 6.x의 높은 mmap 엔트로피에서 TSan이 "unexpected memory mapping"으로 죽는 것 회피)
exec setarch -R "$(dirname "$0")/../build/tsan/limo_base" "$@"
