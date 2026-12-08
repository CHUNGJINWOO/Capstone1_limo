"""T0 오프라인 단위: 새 분석기(5B)와 실행기의 실행 목록을 **만든 기록**으로 확인한다. ROS 없음.
사용: python3 -I -B analysis/t0_analyzer_test.py <시험 전용 임시 폴더(지우지 않는다)>"""
import json
import re
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import clk_s2_analyze as an                                       # noqa: E402

TMP = None
TF = 1000.0
MONO = -900.0                                                     # 만든 기록의 단조 시각 = 벽시각 - 900


def make_run(name, ref=True, result=True, traces=True, used_latched=None, unknown=False):
    d = Path(tempfile.mkdtemp(prefix='an-', dir=TMP)) / name
    d.mkdir()
    (d / 'events.txt').write_text('%.3f clock_second\n' % (TF + 0.030))
    (d / 'edge_out.csv').write_text(''.join('%.3f,0.1,0.0\n' % (TF - 1 + i * 0.05) for i in range(50)) + '%.3f,0.1,0.0\n%.3f,0.0,0.0\n' % (TF + 1.48, TF + 1.53))
    if result:
        (d / 'result.json').write_text(json.dumps({'checks': [
            {'name': 'detected_with_expected_reason', 'status': 'PASS', 'detail': "{'detect_ms': 1500, 'reason': 'EDGE_SESSION_CHANGED', 'limit_ms': 1600}"},
            {'name': 'final_wheel_zero_after_detection', 'status': 'PASS', 'detail': "{'last_nonzero_ms': 1480, 'after_detect_ms': -20}"},
            {'name': 'gate_disarmed_fail_closed', 'status': 'PASS', 'detail': ''}]}))
    if ref:
        (d / 'inject_ref.json').write_text(json.dumps({'tf_wall': TF, 'command': 'clock_second'}))

    def ev(kind, t, **kw):
        return json.dumps({'event': kind, 't_wall': t, 't_mono': t + MONO, **kw})
    net = [ev('clock_gate', TF - 8, ok=True, reason='OK'), ev('clock_gate', TF + 1.5, ok=False, reason='EDGE_SESSION_CHANGED')]
    if traces:
        net += [ev('trace_health_rx', TF + 1.25, session='s2s2s2s2', seq=3, enter_mono=TF + 1.0 + MONO + 0.25, handler_ms=0.2, taken=True),
                ev('trace_health_rx', TF + 1.401, session='s2s2s2s2', seq=4, enter_mono=TF + 1.4 + MONO + 0.001, handler_ms=0.2, taken=True),
                ev('trace_probe_rx', TF + 1.20, seq=7, t2_mono_ns=222, accepted=True, reject=[]),
                ev('trace_probe_rx', TF + 1.21, seq=7, t2_mono_ns=111, accepted=False, reject=['PROBE_UNKNOWN_OR_REPLAYED']),
                ev('trace_probe_used', TF + 1.30, seq=7, ok=True, latched=used_latched, bound_lo_ns=4000000, bound_hi_ns=6000000),
                ev('trace_monitor_latch', TF + 1.45, reason='EDGE_SESSION_CHANGED', via='health')]
        if unknown:
            net.append(ev('trace_probe_rx', TF + 1.22, seq=8, t2_mono_ns=333, accepted=True, reject=[]))

        def line(stage, t, **kw):
            return 'edge_clock: TRACE ' + json.dumps({'stage': stage, 't_wall': t, 't_mono': t + MONO, **kw})

        def pub(seq, t, matched):
            return line('health_publish', t, seq=seq, session='s2s2s2s2', matched=matched, pub_wall=t, pub_mono=t + MONO)
        (d / 'clock_second.log').write_text('\n'.join([
            line('process_main', TF + 0.2), line('node_ready', TF + 0.21, session='s2s2s2s2'), line('matched_health', TF + 0.8),
            pub(1, TF + 0.5, 0), pub(2, TF + 0.9, 1), pub(3, TF + 1.0, 1), pub(4, TF + 1.4, 1),
            line('probe_reply', TF + 1.19, probe_seq=7, t2_mono_ns=222, session='s2s2s2s2')]) + '\n')
        (d / 'clock.log').write_text(line('probe_reply', TF + 1.19, probe_seq=7, t2_mono_ns=111, session='s1s1s1s1') + '\n')
    (d / 'net_status.jsonl.events').write_text('\n'.join(net) + '\n')
    return d


class AnalyzerTest(unittest.TestCase):
    def test_official_reference_and_values_pass_through(self):
        r = an.analyze(make_run('x-p250-early-r1'))
        self.assertEqual((r['ref'], r['official_detect_ms'], r['official_stop_ms'], r['official_detect'], r['official_stop']),
                         ('official', 1500, 1480, 'PASS', 'PASS'))
        self.assertEqual(r['detect_from_ref_ms'], 1500.0)
        self.assertEqual(r['ref_mismatch_ms'], 0.0)
        self.assertEqual(r['stop_from_ref_ms'], 1480.0)
        self.assertEqual(r['cmd_exec_ms'], 30.0)
        self.assertEqual((r['cond'], r['phase'], r['rep'], r['A']), ('250', 'early', 1, 200.0))
        self.assertIn('pcap', r['missing'])
        self.assertIn('C', r['missing'])                         # 기록 없는 구간은 성공이 아니다

    def test_derived_reference_marked(self):
        r = an.analyze(make_run('x-p250-early-r2', ref=False))
        self.assertEqual(r['ref'], 'derived')
        self.assertEqual(r['detect_from_ref_ms'], 1500.0)

    def test_no_result_means_missing_not_pass(self):
        r = an.analyze(make_run('x-p250-early-r3', ref=False, result=False))
        self.assertIsNone(r['ref'])
        self.assertIn('result', r['missing'])
        self.assertIn('ref', r['missing'])
        self.assertIsNone(r.get('official_detect'))

    def test_delivery_classes(self):
        d = an.analyze(make_run('x-p250-early-r4'))['delivery']
        self.assertEqual({x['seq']: x['class'] for x in d['publishes_until_detect']},
                         {1: 'pre_match', 2: 'not_received', 3: 'received', 4: 'received'})
        self.assertEqual((d['pre_match'], d['not_received'], d['received_delayed'], d['first_matched_publish_delivered']), (1, 1, 1, False))
        self.assertEqual(d['delay_ms_max'], 250.0)

    def test_probe_used_and_not_used_and_unknown(self):
        p = an.analyze(make_run('x-p250-early-r5'))['probe']
        self.assertEqual((p['second_replies_before_latch'], p['second_accepted_before_latch'], p['second_used_in_evaluation'],
                          p['bound_mid_ms_when_second_used'], p['unknown_responder']), (1, 1, 1, [5.0], 0))
        q = an.analyze(make_run('x-p250-early-r6', used_latched='EDGE_SESSION_CHANGED', unknown=True))['probe']
        self.assertEqual((q['second_used_in_evaluation'], q['unknown_responder']), (0, 1))

    def test_no_trace_no_verdict(self):
        r = an.analyze(make_run('x-p250-early-r7', traces=False))
        self.assertIsNone(r['delivery'])
        self.assertIsNone(r['probe'])
        self.assertFalse(r['trace'])

    def test_frames_count_all_fragments(self):
        def frame(frag, payload, ethertype=b'\x08\x00'):
            ip = bytes([0x45, 0]) + struct.pack('>HHH', 20 + len(payload), 1, frag) + bytes([64, 17, 0, 0, 10, 77, 0, 1, 10, 77, 0, 2])
            return b'\x00' * 12 + ethertype + ip + payload
        first = frame(0x2000, struct.pack('>HHHH', 1, 2, 100, 0) + b'RTPS' + b'\x00' * 40)
        later = frame(0x00b9, b'x' * 500)
        other = frame(0, b'y' * 30, b'\x08\x06')
        path = Path(tempfile.mkdtemp(prefix='pc-', dir=TMP)) / 'link.pcap'
        with open(path, 'wb') as f:
            f.write(struct.pack('<IHHiIII', 0xA1B2C3D4, 2, 4, 0, 0, 128, 1))
            for d in (first, later, other):
                f.write(struct.pack('<IIII', 1000, 0, min(len(d), 128), len(d)) + d[:128])
        got = list(an.frames(path))
        self.assertEqual([n for _, _, n in got], [len(first), len(later)])
        self.assertEqual(len(list(an.rtps.packets(str(path)))), 1)     # RTPS 해석은 첫 조각만 본다


class RunnerPlanTest(unittest.TestCase):
    """실행기의 목록만 만든다: 사전 조건 두 줄과 실행 함수를 바꾼 **임시 사본**을 돌린다(ROS·잠금 접근 없음)."""

    def plan(self, stage):
        src = (HERE / 's2_run.sh').read_text()
        a = src.index('one() {')
        b = src.index('second() {')
        src = src[:a] + 'one() { local id="$1"; shift 4; echo "RUN $id $*"; }\n' + src[b:]
        src, n1 = re.subn(r'^\[ -s "\$RETURN" \].*$', ':', src, flags=re.M)
        src, n2 = re.subn(r'^flock -n .*$', ':', src, flags=re.M)
        self.assertEqual((n1, n2), (1, 1))
        self.assertNotIn('vrun.sh', src)
        d = Path(tempfile.mkdtemp(prefix='plan-', dir=TMP))
        (d / 'analysis').mkdir()
        (d / 'analysis/plan.sh').write_text(src)
        p = subprocess.run(['bash', str(d / 'analysis/plan.sh'), stage, 't', 'h', 'r'], capture_output=True, text=True, timeout=20,
                           env={'PATH': '/usr/bin:/bin'})
        self.assertEqual(p.returncode, 0, p.stderr)
        return [x.split() for x in p.stdout.splitlines() if x.startswith('RUN ')]

    def cells(self, rows):
        out = {}
        for r in rows:
            m = re.match(r't-p(\d+)-(\w+)-r(\d+)', r[1])
            out.setdefault((int(m.group(1)), m.group(2)), []).append(int(m.group(3)))
        self.assertEqual(len({r[1] for r in rows}), len(rows))        # 실행 ID 중복 없음
        return out

    def test_focus_24(self):
        rows = self.plan('focus')
        c = self.cells(rows)
        self.assertEqual(len(rows), 24)
        self.assertEqual({k: len(v) for k, v in c.items()},
                         {(250, 'early'): 5, (250, 'mid'): 5, (250, 'late'): 5, (500, 'early'): 3, (500, 'mid'): 3, (500, 'late'): 3})
        for r in rows:
            self.assertIn('D5_CLOCK_TRACE=1', r)
            self.assertTrue(any(x.startswith('D5_PHASE_MS=') for x in r))
            self.assertFalse(any('BIAS' in x for x in r))

    def test_probeuse_10_with_bias(self):
        rows = self.plan('probeuse')
        self.assertEqual(len(rows), 10)
        self.assertTrue(all('D5_SECOND_BIAS_NS=5000000' in r for r in rows))

    def test_other_stages(self):
        self.assertEqual({s: len(self.plan(s)) for s in ('pilot', 'matrix', 'overhead', 'steady')},
                         {'pilot': 4, 'matrix': 60, 'overhead': 10, 'steady': 6})


class BiasGuardTest(unittest.TestCase):
    def test_run_vnet_bias_condition(self):
        src = (HERE.parent / 'tests/vnet/run_vnet.sh').read_text()
        cond = next(x.strip() for x in src.splitlines() if x.strip().startswith('[[ "$D5_SECOND_BIAS_NS"'))
        cond = cond.split(' || ')[0]
        def ok(v):
            return subprocess.run(['bash', '-c', cond], env={'PATH': '/usr/bin:/bin', 'D5_SECOND_BIAS_NS': v}).returncode == 0
        self.assertTrue(all(ok(v) for v in ('5000000', '-5000000', '10000000')))
        self.assertFalse(any(ok(v) for v in ('10000001', '99999999', '123456789', 'abc', '5e6', '')))


if __name__ == '__main__':
    TMP = sys.argv.pop(1)
    unittest.main(verbosity=2)
