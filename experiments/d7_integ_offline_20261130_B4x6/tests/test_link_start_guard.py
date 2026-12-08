"""[2026-11-30 Claude-03] link_start_guard 판정 시험(순수 함수 + 실패 경로, 네트워크 변경 없음)."""
import contextlib, io, itertools, json, re, subprocess, sys, tempfile, unittest
from pathlib import Path
from unittest import mock
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'edge'))
import link_start_guard as g
IP = 'TAILSCALE_IP'


def o(addrs=(IP,), up=True, idx=7, boot='b1', ok=True, **k):
    return dict(dict(iface='tailscale0', expect=IP, ok=ok, addrs=list(addrs), up=up, ifindex=idx, boot=boot), **k)


class T(unittest.TestCase):
    def d(self, s, n): return g.decide(s, n)[0]

    def test_before_start(self):
        self.assertEqual(self.d(None, o()), 'LINK_READY'); self.assertEqual(self.d(None, o(addrs=())), 'LOCAL_ONLY')
        self.assertEqual(self.d(None, o(up=False)), 'LOCAL_ONLY'); self.assertEqual(self.d(None, o(addrs=('TAILSCALE_IP',))), 'ADDRESS_MISMATCH')

    def test_cold_start_then_address_needs_restart(self):              # 격리 q4 cold_start
        self.assertEqual(self.d(o(addrs=(), up=False, idx=None), o()), 'RESTART_REQUIRED')
        self.assertEqual(self.d(o(addrs=()), o(addrs=())), 'LOCAL_ONLY')

    def test_loss_and_recovery(self):                                  # 격리 q4 addr_loss
        self.assertEqual(self.d(o(), o(addrs=())), 'ADDRESS_LOST'); self.assertEqual(self.d(o(), o()), 'LINK_READY')

    def test_recreated_interface_is_review(self):
        self.assertEqual(self.d(o(idx=7), o(idx=9)), 'RESTART_REVIEW')

    def test_uncertain_inputs_never_ready(self):
        for s, n in ((None, o(ok=False)), (o(), o(ok=False)), (o(ok=False), o()), (o(boot='b0'), o()), (o(expect='TAILSCALE_IP'), o()), (o(iface='ts1'), o())):
            self.assertEqual(self.d(s, n), 'UNKNOWN')

    def test_ready_only_when_address_usable_at_both_times(self):       # 조합 전수: 준비됨은 시작 때와 지금 모두 쓸 수 있을 때만
        V = [o(a, u, i) for a, u, i in itertools.product(((), (IP,), ('TAILSCALE_IP',)), (True, False), (7, 9))]
        n = 0
        for s, x in itertools.product(V, V):
            if self.d(s, x) == 'LINK_READY':
                n += 1; self.assertTrue(g.usable(s) and g.usable(x) and s['ifindex'] == x['ifindex'])
        self.assertEqual(n, 2)

    def test_parse_and_command_failure(self):
        txt = json.dumps([{'ifname': 'wlan0', 'ifindex': 2, 'flags': ['UP'], 'addr_info': [{'family': 'inet', 'local': IP}]},
                          {'ifname': 'tailscale0', 'ifindex': 5, 'flags': ['POINTOPOINT', 'UP'], 'addr_info': [{'family': 'inet', 'local': IP}]}])
        self.assertEqual(g.parse_ip_json(txt, 'tailscale0'), {'ifindex': 5, 'up': True, 'addrs': [IP]})
        self.assertEqual(g.parse_ip_json(txt, 'none0')['addrs'], [])
        for r in (subprocess.CompletedProcess([], 1, '', ''), subprocess.CompletedProcess([], 0, 'not json', ''), subprocess.CompletedProcess([], 0, '', '')):
            with mock.patch.object(g.subprocess, 'run', return_value=r):
                self.assertEqual(self.d(None, g.observe('tailscale0', IP)), 'UNKNOWN')

    def test_bad_snapshot_file_is_unknown_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as t, contextlib.redirect_stdout(io.StringIO()):
            for i, txt in enumerate(('', '{}', '[]', '{"iface":"lo","expect":"1.1.1.1"}')):
                p = Path(t, 's%d' % i); p.write_text(txt); self.assertEqual(g.main(['check', '--start', str(p)]), 20, txt)
            p = Path(t, 'keep'); p.write_text('x')
            with self.assertRaises(FileExistsError): g.main(['snapshot', '--expect', IP, '--out', str(p)])
            self.assertEqual(p.read_text(), 'x')

    def test_source_has_no_mutating_command(self):
        src = (ROOT / 'edge/link_start_guard.py').read_text()
        self.assertEqual(re.findall(r"subprocess\.\w+\((\[[^\]]*\])", src), ["['ip', '-j', '-4', 'addr', 'show']"])
        self.assertNotRegex(src, r'os\.(kill|system|exec|popen)')


if __name__ == '__main__':
    unittest.main(verbosity=1)
