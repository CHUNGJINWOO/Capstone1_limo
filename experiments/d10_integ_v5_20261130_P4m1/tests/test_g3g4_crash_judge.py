"""G3·G4 조건부 '나'안 충돌 시점 판정(tools/g3g4_crash_judge.py)의 단위 시험. 합성 기록, 커널·apport 읽기는 대역(ROS 없음).
실행: python3 -s -B tests/test_g3g4_crash_judge.py"""
import contextlib
import io
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import g3g4_crash_judge as J                                    # noqa: E402

TB = 'Traceback (most recent call last):'


def died(pid, code, name='python3-3', cmd='/usr/bin/python3 -s -B /x/central_local.py'):
    return "[ERROR] [%s]: process has died [pid %d, exit code %d, cmd '%s']." % (name, pid, code, cmd)


def alive_essential(edge, skip=()):
    rows = []
    for i, name in enumerate(n for n in J.ESSENTIAL if n not in skip):
        cmd = '/b/%s --ros-args' % name if '.py' not in name else 'python3 -s -u /x/%s' % name
        rows.append({'pid': 100 + i, 'nspid': [100 + i, 200 + i], 'cmd': cmd, 'last_wall': edge + 1.0})
    return rows


class JudgeTest(unittest.TestCase):
    def case(self, *, central=(), edge=(), apport=(), kernel=(), armed=False, nonzero_after=False, watch=True, procs=None, essential=True,
             name='p-i1-ok', extra=None):
        run = Path(tempfile.mkdtemp(prefix='g3g4-judge-')) / 'runs' / name
        run.mkdir(parents=True)
        for fname, text in (extra or {}).items():
            (run / fname).write_text(text)
        judged = time.time() - 100
        marks = {'judged': judged, 'edge': judged + 2.0}
        for name, t in (('result.json', judged), ('resources.txt', marks['edge'])):
            (run / name).write_text('{}')
            os.utime(run / name, (t, t))
        rows = ['%.3f,%s,0' % (judged - 5 + i * 0.02, '0.1' if nonzero_after and i == 300 else '0') for i in range(400)]
        (run / 'edge_out.csv').write_text('\n'.join(rows) + '\n')
        (run / 'driver_topics.jsonl').write_text(json.dumps({'t': judged - 0.5, 'topic': 'gate', 'data': {'armed': armed}}) + '\n')
        seen = []
        logs = {'central.log': ['[INFO] [launch]: [python3-3]: process started with pid [50]', '[INFO] [x]: [controller_server-9]: process started with pid [55]']}
        for line, after in central:
            logs['central.log'].append(line)
            seen.append({'file': 'central.log', 't_seen': judged + after, 'text': line})
        for name, line, after in edge:
            logs.setdefault(name, []).append(line)
            seen.append({'file': name, 't_seen': marks['edge'] + after, 'text': line})
        for name, lines in logs.items():
            (run / name).write_text('\n'.join(lines) + '\n')
        default = [{'pid': 11, 'nspid': [11, 2], 'cmd': 'python3 /x/stall_detector_node.py', 'last_wall': marks['edge'] + 1.0},
                   {'pid': 12, 'nspid': [12, 50], 'cmd': '/usr/bin/python3 -s -B /x/central_local.py python3', 'last_wall': judged + 0.5},
                   {'pid': 13, 'nspid': [13, 55], 'cmd': '/opt/ros/lib/controller_server controller_server', 'last_wall': judged + 0.5},
                   {'pid': 14, 'nspid': [14, 9], 'cmd': 'python3 /x/pcap_meta.py', 'last_wall': marks['edge'] + 1.0}]
        default += alive_essential(marks['edge'], skip=('stall_detector_node.py',))
        if procs is not None and essential:         # 일부만 바꾼 목록에도 나머지 필수 프로세스는 살아 있다고 둔다
            procs = procs + alive_essential(marks['edge'])
        w = run.parent / 'w.json'
        if watch:
            w.write_text(json.dumps({'processes': procs or default, 'log_lines': seen, 'stopped_by_file': True}))
        J.apport_events = lambda s, e: [{'source': 'apport', 't': judged + 0.2, 'host_pid': p, 'text': 'crashed'} for p in apport]
        J.kernel_events = lambda s, e: [{'source': 'kernel', 't': judged + 0.2, 'host_pid': p, 'text': 'segfault'} for p in kernel]
        with contextlib.redirect_stdout(io.StringIO()):
            return J.main(run, judged - 60, judged + 30, w)

    def test_no_abnormal_exit_is_zero(self):
        self.assertEqual(self.case(), 0)

    def test_cleanup_stage_crashes_and_exceptions_are_continuable(self):
        self.assertEqual(self.case(central=[(died(50, 1), 0.4)], edge=[('safety.log', TB, 0.2)]), 11)
        abort = "[ERROR] [controller_server-9]: process has died [pid 55, exit code -6, cmd '/opt/ros/lib/controller_server']."
        self.assertEqual(self.case(central=[('[controller_server-9] terminate called without an active exception', 0.4), (abort, 0.4)], apport=[13]), 11)
        self.assertEqual(self.case(kernel=[11]), 11)                       # Edge 프로세스가 Edge 종료 신호 뒤까지 살아 있었다

    def test_crash_not_proven_cleanup_stops(self):
        early = [{'pid': 13, 'nspid': [13, 55], 'cmd': 'controller_server', 'last_wall': time.time() - 101.0}]
        self.assertEqual(self.case(apport=[13], procs=early), 10)          # 판정 전에 사라짐 = 시험 중
        self.assertEqual(self.case(apport=[999]), 10)                      # 대응 불가
        self.assertEqual(self.case(kernel=[14]), 10)                       # 원자료 수집기 충돌
        abort = died(55, -11, 'controller_server-9', '/opt/ros/lib/controller_server')
        self.assertEqual(self.case(central=[(abort, -3.0)], procs=early), 10)
        self.assertEqual(self.case(edge=[('wd_observer.log', 'tcache_thread_shutdown(): unaligned tcache chunk detected', 0.1)]), 10)

    def test_exception_not_proven_cleanup_or_preconditions_stop(self):
        self.assertEqual(self.case(edge=[('safety.log', TB, -0.5)]), 13)
        self.assertEqual(self.case(central=[(died(50, 1), -1.0)]), 13)
        self.assertEqual(self.case(edge=[('safety.log', TB, 0.2)], armed=True), 13)
        self.assertEqual(self.case(nonzero_after=True), 13)

    def test_names_in_arguments_do_not_attribute_a_crash(self):
        wd = "python3 -s -u /x/watchdog_distributed.py -p input_publisher_nodes:=['edge_command_gate']"
        self.assertFalse(J.runs_script({'cmd': wd}, 'edge_command_gate'))
        self.assertFalse(J.runs_script({'cmd': 'sha256sum /b/edge_command_gate'}, 'edge_command_gate'))
        self.assertFalse(J.runs_script({'cmd': 'timeout -s INT 600 python3 /x/pcap_meta.py'}, 'pcap_meta.py'))
        self.assertTrue(J.runs_script({'cmd': wd}, 'watchdog_distributed.py'))
        self.assertTrue(J.runs_script({'cmd': '/b/edge_command_gate --ros-args'}, 'edge_command_gate'))

    def test_central_traceback_or_crash_text_during_test_stops(self):
        late = [{'pid': 12, 'nspid': [12, 50], 'cmd': '/usr/bin/python3 -s -B /x/central_local.py python3', 'last_wall': time.time() - 99.0}]
        self.assertEqual(self.case(central=[('[python3-3] ' + TB, -3.0)], procs=late), 13)       # 프로세스는 살아남았다
        self.assertEqual(self.case(central=[('[python3-3] ' + TB, -3.0), (died(50, 1), 0.4)]), 13)  # 종료만 정리 단계
        self.assertEqual(self.case(central=[('[python3-3] Fatal Python error: x', -3.0)], procs=late), 10)
        self.assertEqual(self.case(central=[(TB, 0.4)]), 13)                                      # 누구의 것인지 모른다
        self.assertEqual(self.case(central=[('[python3-3] ' + TB, 0.4), (died(50, 1), 0.4)]), 11)

    def test_essential_process_gone_before_cleanup_stops_even_without_a_log(self):
        rows = alive_essential(time.time())
        gone = [p for p in rows if 'stall_detector_node.py' not in p['cmd']]
        early = {'pid': 11, 'nspid': [11, 2], 'cmd': 'python3 /x/stall_detector_node.py', 'last_wall': time.time() - 110.0}
        self.assertEqual(self.case(procs=gone + [early], essential=False), 13)
        self.assertEqual(self.case(procs=gone, essential=False), 12)                              # 관측되지 않았다

    def test_designed_ikill_close_needs_both_records_and_timing(self):
        # [V3c] central_net이 Edge 경계보다 훨씬 전에 사라졌다(ESSENTIAL 위반 꼴). ikill 설계 종료 기록이 둘 다 맞을 때만 면제한다.
        def run(name, events, netlog):
            rows = alive_essential(time.time())
            gone = [p for p in rows if 'central_net.py' not in p['cmd']] + [
                {'pid': 31, 'nspid': [31, 8], 'cmd': 'python3 -s -u /x/central_net.py', 'last_wall': time.time() - 130.0}]
            return self.case(procs=gone, essential=False, name=name, extra={'events.txt': events, 'net.log': netlog})
        t = time.time() - 120.0
        ok_events = '%.6f ingest_kill\n' % t
        ok_net = 'clock_pair: ingest exited rc=-9, closing central_net after 0.50 s t_wall=%.4f t_mono=1.0\n' % (t + 0.5)
        self.assertEqual(run('p-clk-ikill', ok_events, ok_net), 0)
        self.assertEqual(run('p-i1-ok', ok_events, ok_net), 13)                       # 다른 시험에는 적용하지 않는다
        self.assertEqual(run('p-clk-ikill', ok_events, ''), 13)                       # 닫힘 기록 없음
        late = 'clock_pair: ingest exited rc=-9, closing central_net after 0.50 s t_wall=%.4f t_mono=1.0\n' % (t + 3.0)
        self.assertEqual(run('p-clk-ikill', ok_events, late), 13)                     # 시각이 어긋남

    def test_missing_evidence_is_not_a_pass(self):
        self.assertEqual(self.case(watch=False), 12)

        def broken(s, e):
            raise OSError('x')
        saved = J.kernel_events
        try:
            run_code = None
            J.apport_events = lambda s, e: []
            d = Path(tempfile.mkdtemp(prefix='g3g4-judge-')) / 'runs' / 'r'
            d.mkdir(parents=True)
            J.kernel_events = broken
            with contextlib.redirect_stdout(io.StringIO()):
                run_code = J.main(d, 0, 1, d / 'none.json')
            self.assertEqual(run_code, 12)
        finally:
            J.kernel_events = saved


if __name__ == '__main__':
    unittest.main(verbosity=2)
