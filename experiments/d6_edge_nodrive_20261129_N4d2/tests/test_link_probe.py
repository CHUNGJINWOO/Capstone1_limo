"""[D6 2026-11-30] link_probe.py 해석 함수 단위 시험(고정 자료, 네트워크 없음). 실행: python3 -s -B tests/test_link_probe.py"""
import sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import link_probe as lp

ST = {'Peer': {'k1': {'TailscaleIPs': ['TAILSCALE_IP'], 'CurAddr': '192.0.2.7:41641', 'Relay': 'tok', 'Online': True, 'RxBytes': 5, 'TxBytes': 6},
               'k2': {'TailscaleIPs': ['100.1.1.1'], 'CurAddr': '', 'Relay': 'sea', 'Online': True}}}


class T(unittest.TestCase):
    def test_peer_direct_and_derp(self):
        self.assertEqual(lp.peer_state(ST, 'TAILSCALE_IP')['path'], 'direct')
        d = lp.peer_state(ST, '100.1.1.1'); self.assertEqual((d['path'], d['relay']), ('derp', 'sea'))
        self.assertFalse(lp.peer_state(ST, '100.9.9.9')['found'])

    def test_tsping(self):
        self.assertEqual(lp.parse_tsping('pong from limo (TAILSCALE_IP) via 192.0.2.7:41641 in 4ms'), {'ok': True, 'path': 'direct', 'derp': '', 'rtt_ms': 4.0})
        r = lp.parse_tsping('pong from limo (TAILSCALE_IP) via DERP(tok) in 38ms'); self.assertEqual((r['path'], r['derp'], r['rtt_ms']), ('derp', 'tok', 38.0))
        self.assertFalse(lp.parse_tsping('timeout waiting for ping reply')['ok'])

    def test_ping_loss_jitter(self):
        lines = ['64 bytes from 10.0.0.1: icmp_seq=1 ttl=64 time=1.0 ms', '64 bytes from 10.0.0.1: icmp_seq=2 ttl=64 time=3.0 ms',
                 '64 bytes from 10.0.0.1: icmp_seq=4 ttl=64 time=2.0 ms', '4 packets transmitted, 3 received, 25% packet loss, time 600ms']
        rtts, sent = lp.parse_ping(lines); s = lp.summarize(rtts, sent, [], [])
        self.assertEqual((sent, s['icmp']['received'], s['icmp']['loss_ratio'], s['icmp']['jitter_ms']), (4, 3, 0.25, 1.5))   # |3-1|,|2-3| → 1.5

    def test_no_samples_is_none_not_zero(self):
        s = lp.summarize({}, None, [], []); self.assertIsNone(s['icmp']['loss_ratio']); self.assertIsNone(s['direct_ratio'])


if __name__ == '__main__':
    unittest.main(verbosity=1)
