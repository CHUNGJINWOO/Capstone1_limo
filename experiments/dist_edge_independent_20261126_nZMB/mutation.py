"""임시 코어의 단일 변경을 계약·회귀 gtest가 각각 탐지하는지 확인."""
import json, subprocess, sys
from pathlib import Path

pkg, lab = map(Path, sys.argv[1:3])
src = (pkg / "src/edge_gate_core.cpp").read_text()
mutants = [
    ("token_expiry_inclusive", "age >= cfg_.max_cmd_age_ns", "age > cfg_.max_cmd_age_ns"),
    ("drop_token_budget", "deadline_ns_ = std::min(now_ns + ttl_ns, token_issued_ns_ + cfg_.max_cmd_age_ns);",
     "deadline_ns_ = now_ns + ttl_ns;"),
    ("command_deadline_inclusive", "else if (now >= deadline_ns_)", "else if (now > deadline_ns_)"),
    ("revoke_noop", 'last_reason_ = "APPROVAL_REVOKED";', 'approved_ = true; last_reason_ = "APPROVAL_REVOKED";'),
    ("revoke_keeps_authority",
     '  clear_approval();\n  if (state_ == State::DRIVING) {\n    state_ = State::ARMED;',
     '  return true;\n  if (state_ == State::DRIVING) {\n    state_ = State::ARMED;'),
]
lab.mkdir()
if not mutants:
    raise SystemExit("no mutations")
killed = 0
for label, before, after in mutants:
    if src.count(before) != 1:
        raise SystemExit(f"source anchor mismatch: {label}")
    source = lab / (label + ".cpp")
    binary = lab / label
    source.write_text(src.replace(before, after))
    compile = subprocess.run(["g++", "-std=c++17", "-O1", "-I" + str(pkg / "include"), str(source),
                              str(pkg / "test/test_edge_gate_contract.cpp"),
                              str(pkg / "test/test_edge_gate_regression.cpp"), "-lgtest_main", "-lgtest",
                              "-pthread", "-o", str(binary)], capture_output=True, text=True)
    if compile.returncode:
        print(compile.stderr)
        raise SystemExit(f"invalid mutant: {label}")
    result = subprocess.run([str(binary)], text=True, capture_output=True)
    failures = [line for line in result.stdout.splitlines() if line.startswith("[  FAILED  ] ")]
    print(json.dumps(dict(mutant=label, rc=result.returncode, failed=failures)), flush=True)
    if result.returncode == 1 and failures:
        killed += 1
    elif result.returncode != 0:
        raise SystemExit(f"mutant process failed without a gtest assertion: {label}")
print(f"killed={killed}/{len(mutants)} survived={len(mutants)-killed}")

