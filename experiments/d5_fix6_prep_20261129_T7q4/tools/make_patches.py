"""M6c4(읽기만) 대비 수정 후보의 diff를 주제별로 만든다. 사용: make_patches.py <M6c4 폴더> <새 출력 폴더>
files/ 아래의 모든 파일이 정확히 한 묶음에 들어가야 하고, 원본 해시(baseline/m6c4_originals.sha256)가 그대로여야 한다."""
import difflib
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
GROUPS = {
    'p1_watchdog_writer_binding': [
        'candidate/gate/watchdog_bridge.py', 'candidate/edge_link/edge_watchdog_relay.py', 'candidate/gate/nav_status_source.py',
        'candidate/gate/nav_status_ingest/CMakeLists.txt', 'candidate/gate/nav_status_ingest/package.xml',
        'candidate/gate/nav_status_ingest/src/nav_status_ingest_node.cpp', 'tests/test_wd_binding.py'],
    'p2_gate_resume_odom': [
        'candidate/gate/goal_gate_core.py', 'candidate/gate/goal_gate_node.py',
        'candidate/fleet_control/server/fleet_server/static/distributed_ops_panel.js', 'tests/test_fix6_gate.py'],
    'p3_acl_attempt_delivery': [
        'tests/vnet/acl_verdict.py', 'tests/vnet/acl_supervise.py', 'tests/vnet/clock_acl_probe.py', 'tests/vnet/run_vnet.sh',
        'tests/test_acl_verdict.py'],
    'p4_g3g4_required_safety': [
        'tools/g3g4_verify_run.py', 'tools/g3g4_required_checks.json', 'tests/test_g3g4_run.py'],
}
UNCHANGED = ['analysis/s4c_gate.py', 'tools/g3g4_run.sh']       # 사본을 두었지만 바꾸지 않은 파일


def main(base, out):
    for line in (HERE / 'baseline/m6c4_originals.sha256').read_text().splitlines():
        digest, rel = line.split(None, 1)
        assert hashlib.sha256((base / rel).read_bytes()).hexdigest() == digest, ('base changed', rel)
    listed = [f for files in GROUPS.values() for f in files]
    present = sorted(str(p.relative_to(HERE / 'files')) for p in (HERE / 'files').rglob('*') if p.is_file())
    assert sorted(listed + UNCHANGED) == present, ('file set differs', sorted(set(present) ^ set(listed + UNCHANGED)))
    for rel in UNCHANGED:
        assert (HERE / 'files' / rel).read_bytes() == (base / rel).read_bytes(), ('expected unchanged', rel)
    out.mkdir()
    for name, files in GROUPS.items():
        chunks = []
        for rel in files:
            new = (HERE / 'files' / rel).read_text().splitlines(True)
            exists = (base / rel).exists()
            old = (base / rel).read_text().splitlines(True) if exists else []
            assert old != new, ('no change', rel)
            diff = list(difflib.unified_diff(old, new, 'a/' + rel if exists else '/dev/null', 'b/' + rel))
            assert all(line.endswith('\n') for line in diff), ('missing newline at end of file', rel)
            chunks += diff
        with open(out / (name + '.patch'), 'x') as f:
            f.write(''.join(chunks))
        print(name, len(files), 'files')


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
