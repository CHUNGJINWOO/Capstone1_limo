"""4C 가상망 시험의 **실행 전 검사**(읽기 전용). 하나라도 없거나 다르면 실행하지 않는다.

사용: preflight.py <실험 폴더> [--allow-busy]   — 통과 0, 아니면 1(무엇이 문제인지 전부 출력).
왜: 첫 smoke는 단위 시험이 보지 않는 빌드 산출물(압축기)이 없어 실행기 준비 단계에서 끝났다. run_vnet.sh가 참조하는 모든 경로와
고정 해시, 필수 실행기·판정기, 잠금·잔류 프로세스·디스크를 시작 전에 확인한다. --allow-busy는 경로·해시만 볼 때 쓴다(잠금·프로세스
확인을 건너뛰며, 시험 실행기는 쓰지 않는다).
"""
import fcntl
import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

MIN_FREE_GB = 5
BUSY = ('run_vnet.sh', 'guarded.sh', 'ns_init.sh', 'driver.py', 'run_unit_all.py', 'colcon', 'clock_ingest_node')
# 시험의 필수 기록을 만드는 파일들(하나라도 없으면 판정이 성립하지 않는다)
REQUIRED_SOURCES = (
    'tests/vnet/run_vnet.sh', 'tests/vnet/driver.py', 'tests/vnet/mock_edge.py', 'tests/vnet/local_side.sh', 'tests/vnet/clock_scenario.py',
    'tests/vnet/clock_evidence.py', 'tests/vnet/recover_scenario.py', 'tests/vnet/preserve_raw.py', 'tests/vnet/evidence_rules.py',
    'tests/vnet/replay_scenario.py', 'tests/vnet/fleet_scenario.py', 'tests/vnet/wd_scenario.py',
    'tests/vnet/pcap_meta.py', 'tests/vnet/wd_observer.py', 'tests/vnet/clock_fd_audit.py', 'tests/vnet/clock_acl_probe.py',
    'tests/vnet/clock_rogue.py', 'tests/vnet/clock_frame_relay.py', 'analysis/vrun.sh', 'analysis/s4c_run.sh', 'analysis/s4c_gate.py',
    'analysis/regress_gate.py', 'analysis/timeline_check.py', 'analysis/verify_raw.py', 'analysis/libwatch.py', 'tools/guarded.sh',
    'tools/ns_init.sh', 'tools/clean_env.sh', 'security/make_policy.py', 'security/link_roles.py', 'security/secure_exec.sh',
    'security/sign_governance.py', 'security/static_peer_xml.py', 'candidate/central/run_isolated.sh', 'candidate/launch/d5_central.launch.py',
    'candidate/config/fastdds_d2_combined_mtu1200.xml', 'tests/vnet/edge_gate_d5.yaml')
EXECUTABLE = ('tests/vnet/run_vnet.sh', 'analysis/vrun.sh', 'tests/vnet/clock_frame_relay.py', 'tools/guarded.sh', 'tools/ns_init.sh',
              'tools/clean_env.sh', 'security/secure_exec.sh', 'candidate/central/run_isolated.sh')
MANIFESTS = (('.', 'baseline/candidate.sha256'), ('.', 'baseline/analysis.sha256'), ('.', 'baseline/ingest_binary.sha256'),
             ('build_edge/install', 'baseline/edge_install_f8_after.sha256'),
             ('build_close/install', 'baseline/close_install.sha256'))   # [V3] close_session Edge Gate·메시지(K2c8 b2 사본)


def external_paths(repo):
    """run_vnet.sh가 실험 폴더 밖에서 읽는 것. (경로, 실행 파일이어야 하는가)"""
    dist = repo.parent / 'Capstone1_limo_distributed_20261126/capstone_ws/install/dist'
    d3 = repo / 'local_data/temporary/d3_central_audit_20261127/repo/evidence/d3-final-runtime-verify--9030ee2e26fa42549d5d4a6d5743bcc5'
    cfg = repo / 'capstone_ws/src/limo_capstone/config'
    return [(dist / 'setup.bash', False), (dist / 'limo_dist_edge/lib/limo_dist_edge/edge_command_gate', True),
            (dist / 'limo_depth_codec/lib/limo_depth_codec/depth_codec', True), (d3 / 'build/tf_audit', True),
            (repo / 'local_data/raw_results/limo_runs/20261127T085244_session_v3b_static_record_chair_wardrobe_static_03/'
                    'run_v3_static_record_chair_wardrobe_static_03_20261127T085244/bag', False),
            (repo / 'experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/'
                    'scan_normalizer_core.py', False),
            (cfg / 'integrated_nav2_lidar_only_slow_params.yaml', False), (cfg / 'integrated_slam_params.yaml', False),
            (repo / 'capstone_ws/install/setup.bash', False), (dist / 'limo_robot_agent/lib/python3.10/site-packages/limo_robot_agent/'
                                                                      'motion_watchdog.py', False),
            (repo / 'experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py', False)]


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def manifest_problems(folder, manifest):
    """manifest의 모든 파일이 있고 해시가 같은가."""
    try:
        lines = [x for x in manifest.read_text().splitlines() if x]
    except OSError:
        return ['MANIFEST_MISSING:%s' % manifest.name]
    if not lines:
        return ['MANIFEST_EMPTY:%s' % manifest.name]
    out = []
    for line in lines:
        digest, _, rel = line.partition('  ')
        p = folder / rel
        if not p.is_file():
            out.append('MISSING:%s' % rel)
        elif sha(p) != digest:
            out.append('HASH_MISMATCH:%s' % rel)
    return out


def artifact_problems(exp, repo):
    out = []
    for rel in REQUIRED_SOURCES:
        if not (exp / rel).is_file():
            out.append('MISSING:%s' % rel)
    for rel in EXECUTABLE:
        if (exp / rel).is_file() and not os.access(exp / rel, os.X_OK):
            out.append('NOT_EXECUTABLE:%s' % rel)
    for rel in ('build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec',
                'build_ingest/install/clock_ingest/lib/clock_ingest/clock_ingest_node'):
        if not os.access(exp / rel, os.X_OK):
            out.append('MISSING_BINARY:%s' % rel)
    for folder, manifest in MANIFESTS:
        out += manifest_problems(exp / folder, exp / manifest)
    for p, executable in external_paths(repo):
        if not p.exists() or (executable and not os.access(p, os.X_OK)):
            out.append('EXTERNAL_MISSING:%s' % p.name)
    if subprocess.run(['git', '-C', str(repo), 'check-ignore', '-q', str(repo / 'local_data/raw_results/x')]).returncode != 0:
        out.append('RAW_ARCHIVE_NOT_GIT_IGNORED')
    return out


def environment_problems(exp):
    out = []
    if shutil.disk_usage(exp).free / 1e9 < MIN_FREE_GB:
        out.append('DISK_LOW')
    with open('/tmp/d5-testbench-%d.lock' % os.getuid(), 'a') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(f, fcntl.LOCK_UN)
        except OSError:
            out.append('BENCH_LOCK_BUSY')
    for pid in os.listdir('/proc'):
        if pid.isdigit() and int(pid) != os.getpid():
            try:
                with open('/proc/%s/cmdline' % pid, 'rb') as f:
                    args = [os.path.basename(a.decode(errors='replace')) for a in f.read().split(b'\0')[:4] if a]
            except OSError:
                continue
            hit = [b for b in BUSY if b in args]
            if hit:
                out.append('TEST_PROCESS_RUNNING:%s' % hit[0])
    return out


def main(argv):
    exp = Path(argv[0]).resolve()
    repo = exp.parents[1]
    problems = artifact_problems(exp, repo)
    if '--allow-busy' not in argv:
        problems += environment_problems(exp)
    for p in problems:
        print('PREFLIGHT_PROBLEM ' + p)
    print('PREFLIGHT=%s problems=%d environment_checked=%s' % ('OK' if not problems else 'FAILED', len(problems),
                                                               '--allow-busy' not in argv))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
