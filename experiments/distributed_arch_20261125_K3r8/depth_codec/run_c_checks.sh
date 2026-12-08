#!/usr/bin/env bash
# C verification for rvl.c: warnings-as-errors build, ASan+UBSan fuzz, cppcheck, clang-tidy (analyzer checks).
# Writes only into ./build/checks. Exit non-zero on any failure.
set -euo pipefail
cd "$(dirname "$0")"
OUT=build/checks
mkdir -p "$OUT"
echo "== gcc -Wall -Wextra -Werror (O2)"
gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -Wconversion -Werror -c rvl.c -o "$OUT/rvl.o"
echo "== ASan+UBSan fuzz (gcc)"
gcc -O1 -g -std=c11 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer \
    rvl.c fuzz_rvl.c -o "$OUT/fuzz_rvl_asan"
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 "$OUT/fuzz_rvl_asan" 3000
echo "== cppcheck"
cppcheck --enable=warning,performance,portability --error-exitcode=1 --inline-suppr --quiet rvl.c
# insecureAPI.DeprecatedOrUnsafeBufferHandling excluded: it flags every memset (memset_s is not in glibc); the memset length is bounds-checked on the line above.
echo "== clang-tidy (clang-analyzer-*, bugprone-*)"
clang-tidy rvl.c --checks='-*,clang-analyzer-*,bugprone-*,-bugprone-easily-swappable-parameters,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling' --warnings-as-errors='*' -- -std=c11 2>&1 | grep -v "warnings generated" || true
clang-tidy rvl.c --checks='-*,clang-analyzer-*,bugprone-*,-bugprone-easily-swappable-parameters,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling' --warnings-as-errors='*' --quiet -- -std=c11 >/dev/null 2>&1
echo "ALL_C_CHECKS_PASS"
