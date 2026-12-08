#!/usr/bin/env python3
"""[Claude-04] 시험 도구 검증용 결함 주입: 코어 사본에 하나씩 심는다. 각 치환은 정확히 1곳."""
import sys
from pathlib import Path
src = Path(sys.argv[1]).read_text(); out = Path(sys.argv[2]); out.mkdir()
M = {
 'm1_no_seq_check': ('if (env.seq <= last_seq_) {', 'if (false) {'),
 'm2_token_age_gt': ('if (age >= cfg_.max_cmd_age_ns) {', 'if (age > cfg_.max_cmd_age_ns) {'),
 'm3_stop_keeps_approval': ('  clear_approval();\n  ++fault_epoch_;', '  ++fault_epoch_;'),
 'm4_no_token_before_session': ('if (now_ns - age < session_opened_ns_) {', 'if (false) {'),
 'm5_no_finite_check': ('if (!finite_twist(env.twist)) {', 'if (false) {'),
 'm6_no_generation_check': ('if (env.session_id != session_id_ || env.generation != generation_) {', 'if (env.session_id != session_id_) {'),
 'm7_no_fault_epoch_check': ('if (fault_epoch != fault_epoch_) {return {false, "STALE_FAULT_EPOCH"};}', '(void)fault_epoch;'),
 'm8_decel_condition_flipped': ('if (std::fabs(target) <= std::fabs(cur)) {', 'if (std::fabs(target) >= std::fabs(cur)) {'),
 'm9_close_ignores_generation': ('if (session_id != session_id_ || generation != generation_) {return {false, "STALE_SESSION"};}', 'if (session_id != session_id_) {return {false, "STALE_SESSION"};}'),
}
for name, (a, b) in M.items():
    assert src.count(a) == 1, (name, src.count(a))
    (out / (name + '.cpp')).write_text(src.replace(a, b))
print(len(M))
