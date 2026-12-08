#!/usr/bin/env python3
"""real_admission_error 의 허가 대기 유예 단위 시험(ROS 노드 없음). 원본(deployed)과 후보를 같은 입력으로 비교한다.
사용: test_grant_grace.py <mapping_worker.py 경로들...>"""
import importlib.util, sys, time, types
from pathlib import Path


def load(path):
    pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(Path(path).parent)]
    sys.modules['limo_robot_agent'] = pkg
    src_dir = Path(__file__).resolve().parents[1] / 'ws/src/limo_robot_agent/limo_robot_agent'
    pkg.__path__.append(str(src_dir))
    spec = importlib.util.spec_from_file_location('limo_robot_agent.mw_under_test', path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


def worker(m, mode, reject, extra=None):
    w = m.MappingWorker.__new__(m.MappingWorker)
    sess = {'lease': {'owner': 'op', 'epoch': 1, 'expires_at': time.time() + 30}, 'operating_mode': {'mode': 'MAPPING'}}
    w.agent = types.SimpleNamespace(is_execution_allowed=lambda: True, session_snapshot=lambda: sess)
    mp = {'enabled': True, 'mode': mode, 'last_reject': reject, 'nav_input_ok': True, 'manual_input_ok': True}
    mp.update(extra or {})
    gate = {'rx_fresh': True, 'source_fresh': True, 'status': 'NORMAL', 'fault_latched': False, 'cmd_blocked': False}
    w.robot = types.SimpleNamespace(watchdog_ok=lambda: True, motion_watchdog=(0, {'mode_policy': mp}), _gate_evaluation=lambda: gate, _age=lambda k: 0.05)
    w.require_memory = False; w.real_mode = True; w.allow_motor = False; w.locked = lambda: True
    return w, mp


def run(path):
    m = load(path); res = {}
    base = lambda w: w.real_admission_error()
    w, _ = worker(m, 'MAPPING', None); res['confirmed'] = base(w)
    w, _ = worker(m, None, 'GRANT_AWAITING_SECOND_MESSAGE'); res['pending_now'] = base(w)
    time.sleep(1.1); res['pending_over_1s'] = base(w)
    w, mp = worker(m, None, 'GRANT_AWAITING_SECOND_MESSAGE'); base(w); mp.update(mode='MAPPING'); base(w); mp.update(mode=None); res['pending_again_after_confirm'] = base(w)
    w, _ = worker(m, None, 'MALFORMED_OR_MISSING_MODE'); res['narrow_bad_message'] = base(w)
    w, _ = worker(m, None, 'PUBLISHER_OR_BOOT_MISMATCH'); res['narrow_publisher'] = base(w)
    w, _ = worker(m, 'IDLE', 'GRANT_AWAITING_SECOND_MESSAGE'); res['idle_mode'] = base(w)
    w, _ = worker(m, None, 'GRANT_AWAITING_SECOND_MESSAGE', {'nav_input_ok': False}); res['pending_but_input_not_exclusive'] = base(w)
    w, _ = worker(m, None, 'GRANT_AWAITING_SECOND_MESSAGE'); w.robot.watchdog_ok = lambda: False; res['pending_but_watchdog_not_ok'] = base(w)
    return res


expect = {'confirmed': None, 'pending_now': None, 'pending_over_1s': 'WATCHDOG_MODE_NOT_MAPPING', 'pending_again_after_confirm': None,
          'narrow_bad_message': 'WATCHDOG_MODE_NOT_MAPPING', 'narrow_publisher': 'WATCHDOG_MODE_NOT_MAPPING', 'idle_mode': 'WATCHDOG_MODE_NOT_MAPPING',
          'pending_but_input_not_exclusive': 'WATCHDOG_INPUT_NOT_EXCLUSIVE', 'pending_but_watchdog_not_ok': 'WATCHDOG_NOT_AUTHORIZED'}
for p in sys.argv[1:]:
    r = run(p); bad = {k: (r[k], v) for k, v in expect.items() if r[k] != v}
    print(Path(p).name, 'PASS' if not bad else 'FAIL', len(expect) - len(bad), '/', len(expect), bad)
