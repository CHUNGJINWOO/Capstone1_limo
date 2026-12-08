#!/usr/bin/env python3
"""G2의 **필수 시험이 실제로 모두 실행됐는가**. 실행기의 종료값만 믿지 않는다.

사용: g2_coverage.py <실행 사본> <G2 접두사>     종료 0 = 필수 시험 전부 실행(1건 이상, 건너뜀 0, 실패 0), 1 = 하나라도 아님.
또 tests/·webtests/의 시험 파일이 어느 실행기에도 속하지 않으면 실패한다(새 시험이 목록에서 빠지는 것을 막는다).
필수 밖의 시험 파일은 사유와 함께 따로 보여 준다(통과로 세지 않는다).
"""
import ast
import re
import sys
from pathlib import Path

REG = ('test_wd_binding', 'test_edge_connected', 'test_gate_edge_heartbeat', 'test_preserve_rules')
WEB_PY = ('test_d5_web_contract', 'test_d5_followup', 'test_d5_v2_cancel', 'test_d5_v2_guide', 'test_d5_v2_map', 'test_d5_proposal_merged',
          'test_d5_v2_mapping_chain', 'probe_recancel', 'test_d5_unit', 'test_sp1', 'test_depth_start', 'test_adapter_reconcile')


def text(path):
    try:
        return path.read_text(errors='replace')
    except OSError:
        return None


def unittest_problem(body):
    """unittest 출력 하나: 'Ran N'(N>0), 마지막 판정 OK, 건너뜀 0. 문제 문자열 또는 (None, N)."""
    if body is None:
        return 'NO_LOG', 0
    ran = re.findall(r'^Ran (\d+) tests? in', body, re.M)
    if not ran or int(ran[-1]) == 0:
        return 'NO_TESTS_RAN', 0
    tail = body[body.rfind('Ran '):]
    if not re.search(r'^OK\b', tail, re.M):
        return 'NOT_OK', int(ran[-1])
    if re.search(r'skipped=[1-9]', tail):
        return 'SKIPPED', int(ran[-1])
    return None, int(ran[-1])


def suites_of(path):
    for node in ast.parse(path.read_text()).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'SUITES':
            return ast.literal_eval(node.value)
    return []


def main(root, prefix):
    root = Path(root)
    g2, reg, web = root / 'logs' / (prefix + '-g2'), root / 'logs' / (prefix + '-reg-unit'), root / 'logs' / (prefix + '-web-unit')
    rows = []                                                    # (실행기, 시험, 건수, 문제)
    suites = suites_of(root / 'tests/run_unit_all.py')
    whole = text(g2 / 'run_unit_all.log') or ''
    blocks = {m.group(1): (m.group(2), m.group(3)) for m in re.finditer(r'^== (test_\S+\.py) (.*)$\n((?:(?!^== ).*\n?)*)', whole, re.M)}
    for name in suites:
        head, body = blocks.get(name, ('', None))
        why, n = unittest_problem(body)
        rows.append(('run_unit_all', name[:-3], n, why or (None if head.endswith(' OK') else 'HEADER:%s' % head)))
    rows.append(('run_unit_all', 'cpp-ctest(재사용 기록)', 0, None if '== C++ ctest result: OK' in whole else 'CTEST_NOT_OK'))
    for name in REG:
        why, n = unittest_problem(text(reg / (name + '.log')))
        rows.append(('reg_unit_v3', name, n, why))
    v3 = sorted(p.stem for p in (root / 'webtests').glob('test_d5_v3_*.py'))
    for name in WEB_PY + tuple(v3):
        why, n = unittest_problem(text(web / (name + '.log')))
        rows.append(('web_unit', name, n, why))
    screens = sorted(p.stem for p in (root / 'webtests').glob('*.cjs') if not p.name.startswith('e2e'))
    for name in screens:
        body = text(web / (name + '.log'))
        m = re.findall(r'Ran (\d+), failed (\d+)', body or '')
        why = 'NO_LOG' if body is None else 'NO_TESTS_RAN' if not m or int(m[-1][0]) == 0 else 'FAILED' if int(m[-1][1]) else None
        rows.append(('web_unit', name, int(m[-1][0]) if m else 0, why))
    for runner, log, name in (('arm_fixed', 'arm_fixed.log', 'test_gate_arm_expiry'), ('automap', 'automap.log', 'test_automap_v1'),
                              ('g3g4_test', 'g3g4_test.log', 'test_g3g4_run'), ('g3g4_inject', 'g3g4_inject.log', 'test_g3g4_inject'),
                              ('lifecycle', 'lifecycle.log', 'test_lifecycle_policy')):
        why, n = unittest_problem(text(g2 / log))
        rows.append((runner, name, n, why))
    # [V3d] g3g4_inject.log에는 결함 주입 다음 pid 재사용 시험이 이어서 실행된다(두 번째 Ran 줄)
    body = text(g2 / 'g3g4_inject.log')
    runs = re.findall(r'^Ran (\d+) tests? in', body or '', re.M)
    n = int(runs[1]) if len(runs) > 1 else 0
    rows.append(('g3g4_inject', 'test_proc_watch_reuse', n, 'NO_LOG' if body is None else 'NO_TESTS_RAN' if n == 0 else
                 ('FAILED' if re.search(r'^FAILED', body, re.M) else None)))
    # [V3b] lifecycle.log에는 수명 정책 다음 TF 대기 시험이 이어서 실행된다(두 번째 Ran 줄)
    body = text(g2 / 'lifecycle.log')
    runs = re.findall(r'^Ran (\d+) tests? in', body or '', re.M)
    n = int(runs[1]) if len(runs) > 1 else 0
    rows.append(('lifecycle', 'test_wait_for_tf', n, 'NO_LOG' if body is None else 'NO_TESTS_RAN' if n == 0 else
                 ('FAILED' if re.search(r'^FAILED', body, re.M) else None)))
    # [V3] 지도 체크포인트 fix1: 한 로그에 두 시험 파일(test_map_checkpoint 다음 test_node_attrs)이 차례로 실행된다
    body = text(g2 / 'map_checkpoint.log')
    runs = re.findall(r'^Ran (\d+) tests? in', body or '', re.M)
    for k, name in enumerate(('test_map_checkpoint', 'test_node_attrs')):
        n = int(runs[k]) if len(runs) > k else 0
        why = 'NO_LOG' if body is None else 'NO_TESTS_RAN' if n == 0 else ('FAILED' if re.search(r'^FAILED', body, re.M) else None)
        rows.append(('map_checkpoint', name, n, why))
    pre = text(g2 / 'arm_prefix.log') or ''
    m = re.findall(r'^Ran (\d+) tests? in', pre, re.M)
    rows.append(('arm_prefix(수정 전, 4건 FAIL이 기대)', 'test_gate_arm_expiry', int(m[-1]) if m else 0,
                 None if m and len(re.findall(r'^FAIL: ', pre, re.M)) == 4 and not re.search(r'^ERROR: ', pre, re.M) else 'REPRO_NOT_AS_EXPECTED'))
    covered = {name for _, name, _, _ in rows}
    present = {p.stem for p in (root / 'tests').glob('test_*.py')} | {p.stem for p in (root / 'webtests').glob('test_*.py')} \
        | {p.stem for p in (root / 'webtests').glob('probe_*.py')} | set(screens)
    for name in sorted(present - covered):
        rows.append(('(없음)', name, 0, 'TEST_FILE_NOT_IN_ANY_RUNNER'))
    for runner, name, n, why in rows:
        print('%-4s %-38s %-32s ran=%d %s' % ('OK' if why is None else 'FAIL', runner, name, n, why or ''))
    print('--- 필수 밖(실행하지 않음, 통과로 세지 않음)')
    fleet = list((root / 'candidate/fleet_control/tests').glob('test_*.py'))
    print('candidate/fleet_control/tests: Python %d파일(기존 Fleet 시험, 별도 비교 회귀 대상)' % len(fleet))
    print('candidate/fleet_control/{rmf_adapter/tests, tests/dist_web_edge, tests/web_mapping_isolated}: 기존·런타임 시험')
    print('candidate/edge/limo_depth_codec/test (C++): 압축기 설치본 재사용, 재빌드 없음')
    print('webtests/e2e_*: 브라우저 시험(승인 밖) · analysis/t0_*_test.py: 이전 T0 분석기 시험 · tools/test_guarded.sh: 보호기 자체 시험')
    bad = [r for r in rows if r[3] is not None]
    total = sum(n for runner, _, n, _ in rows if not runner.startswith('arm_prefix'))
    print('COVERAGE=%s required=%d failed=%d tests=%d' % ('OK' if not bad else 'FAILED', len(rows), len(bad), total))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))
