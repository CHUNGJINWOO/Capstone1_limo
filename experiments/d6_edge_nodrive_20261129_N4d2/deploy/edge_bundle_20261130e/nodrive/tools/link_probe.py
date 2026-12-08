"""[D6 2026-11-30 Claude-03] Tailscale 링크 상태 기록기(관측만 — 설정을 바꾸지 않는다, root 불필요).

기록하는 것
  1) 경로: 주기마다 `tailscale status --json`의 상대 장치 항목(CurAddr가 있으면 direct, 없고 Relay만 있으면 DERP) + `tailscale ping -c 1`
     응답의 'via DERP(..)' / 'via <ip:port>' 와 RTT.
  2) ICMP: `ping -n -i 0.2` 를 측정 시간 동안 돌려 RTT 표본·손실을 얻는다. 지터 = 연속 RTT 차의 절댓값 평균(RFC 3550 방식의 단순형).
  3) 요약 summary.json: direct 비율, DERP 지역, RTT p50/p95/max, 지터, 손실, tailscale ping 실패 수.
처리량(throughput)은 이 도구가 재지 않는다: 수집 중 실제 사용량은 host_metrics.sh의 인터페이스 바이트로, 한계 처리량은 iperf3(양쪽 승인 필요)로 따로 잰다.
도구가 없거나 응답이 없으면 그 사실을 기록한다(성공으로 바꾸지 않는다).
사용: python3 -I link_probe.py --peer <상대 Tailscale IP> --dur <초> --out <새 폴더> [--interval 5]
"""
import argparse
import json
import re
import statistics
import subprocess
import sys
import time
from pathlib import Path


def peer_state(status, peer_ip):
    """[학습 주석] tailscale status --json → 상대 장치 하나의 경로 상태. CurAddr(직접 연결 주소)가 비어 있으면 DERP 중계로 본다."""
    for p in (status.get('Peer') or {}).values():
        if peer_ip in (p.get('TailscaleIPs') or []):
            cur = p.get('CurAddr') or ''
            return {'found': True, 'online': p.get('Online'), 'path': 'direct' if cur else ('derp' if p.get('Relay') else 'unknown'),
                    'cur_addr_present': bool(cur), 'relay': p.get('Relay') or '', 'rx_bytes': p.get('RxBytes'), 'tx_bytes': p.get('TxBytes'),
                    'last_handshake': p.get('LastHandshake')}
    return {'found': False}


TSPING = re.compile(r'pong from \S+ \([^)]*\) via (?P<via>DERP\((?P<derp>[^)]+)\)|\S+) in (?P<ms>[0-9.]+)ms')


def parse_tsping(text):
    m = TSPING.search(text)
    if not m:
        return {'ok': False, 'detail': text.strip()[-160:]}
    return {'ok': True, 'path': 'derp' if m.group('derp') else 'direct', 'derp': m.group('derp') or '', 'rtt_ms': float(m.group('ms'))}


PING = re.compile(r'icmp_seq=(\d+) .*time=([0-9.]+) ms')


def parse_ping(lines):
    """[학습 주석] ping 출력 줄 → (seq→rtt). 보낸 수는 마지막 seq로 추정하지 않고 요약 줄('N packets transmitted')을 쓴다."""
    rtts, sent = {}, None
    for ln in lines:
        m = PING.search(ln)
        if m:
            rtts[int(m.group(1))] = float(m.group(2))
        m2 = re.search(r'(\d+) packets transmitted', ln)
        if m2:
            sent = int(m2.group(1))
    return rtts, sent


def summarize(rtts, sent, samples, tspings):
    vals = [rtts[k] for k in sorted(rtts)]
    q = lambda p: round(sorted(vals)[min(len(vals) - 1, int(round(p / 100 * (len(vals) - 1))))], 3) if vals else None
    jit = round(statistics.mean(abs(a - b) for a, b in zip(vals[1:], vals[:-1])), 3) if len(vals) > 1 else None
    paths = [s['peer'].get('path') for s in samples if s['peer'].get('found')]
    return {'icmp': {'sent': sent, 'received': len(vals), 'loss_ratio': round(1 - len(vals) / sent, 4) if sent else None,
                     'rtt_ms': {'p50': q(50), 'p95': q(95), 'max': max(vals) if vals else None}, 'jitter_ms': jit},
            'path_samples': len(samples), 'peer_found_samples': len(paths),
            'direct_ratio': round(paths.count('direct') / len(paths), 3) if paths else None,
            'derp_regions': sorted({s['peer'].get('relay') for s in samples if s['peer'].get('path') == 'derp'}),
            'tsping': {'n': len(tspings), 'ok': sum(1 for t in tspings if t['ok']), 'derp': sum(1 for t in tspings if t.get('path') == 'derp'),
                       'rtt_ms_p50': (sorted(t['rtt_ms'] for t in tspings if t['ok'])[len([t for t in tspings if t['ok']]) // 2]
                                      if any(t['ok'] for t in tspings) else None)}}


def run(cmd, timeout):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout + r.stderr
    except (OSError, subprocess.TimeoutExpired) as e:
        return None, 'ERROR %s' % type(e).__name__


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--peer', required=True); ap.add_argument('--dur', type=int, required=True)
    ap.add_argument('--out', required=True); ap.add_argument('--interval', type=float, default=5.0)
    a = ap.parse_args(argv)
    out = Path(a.out)
    if out.exists():
        sys.exit('이미 있음(덮어쓰기 금지): %s' % out)
    out.mkdir(parents=True)
    ping = subprocess.Popen(['ping', '-n', '-i', '0.2', '-w', str(a.dur), a.peer], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    samples, tspings, end = [], [], time.time() + a.dur
    with open(out / 'path_samples.jsonl', 'w') as f:
        while time.time() < end:
            t = time.time()
            rc, txt = run(['tailscale', 'status', '--json'], 5)
            try:
                peer = peer_state(json.loads(txt), a.peer) if rc == 0 else {'found': False, 'error': 'status_rc_%s' % rc}
            except ValueError:
                peer = {'found': False, 'error': 'status_not_json'}
            rc2, txt2 = run(['tailscale', 'ping', '-c', '1', '--timeout', '3s', a.peer], 6)
            tp = parse_tsping(txt2); tspings.append(tp)
            s = {'t': t, 'peer': peer, 'tsping': tp}; samples.append(s); f.write(json.dumps(s) + '\n'); f.flush()
            time.sleep(max(0.0, a.interval - (time.time() - t)))
    lines = ping.communicate(timeout=a.dur + 10)[0].splitlines()
    (out / 'icmp_ping.txt').write_text('\n'.join(lines) + '\n')
    rtts, sent = parse_ping(lines)
    summ = summarize(rtts, sent, samples, tspings); summ.update({'peer': a.peer, 'dur_s': a.dur})
    (out / 'summary.json').write_text(json.dumps(summ, indent=1))
    print('LINK_PROBE_DONE', json.dumps(summ))


if __name__ == '__main__':
    main()
