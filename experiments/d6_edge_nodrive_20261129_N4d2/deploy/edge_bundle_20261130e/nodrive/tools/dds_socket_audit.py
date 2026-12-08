"""[D6 2026-11-30 Claude-03] DDS 소켓 주소 감사(관측만, root 불필요 — 같은 사용자 프로세스만 본다).

왜: 'Tailscale을 우회하는 LAN DDS 통신이 없는지'를 실차에서 패킷 캡처(root 필요) 없이 확인하는 근거.
방법: Fast DDS 라이브러리(libfastrtps)를 올린 프로세스를 /proc/<pid>/maps로 찾고, 그 프로세스의 소켓 inode(/proc/<pid>/fd)를
     그 프로세스 netns의 /proc/<pid>/net/udp 표와 맞대어 **바인드된 지역 주소**를 얻는다. 허용 주소(--allow) 밖이면 위반.
     0.0.0.0 바인드는 모든 인터페이스에서 받을 수 있으므로 위반으로 센다.
한계: 송신 경로(라우팅)는 보지 않는다 — 송신은 바인드 주소를 출발지로 쓰므로 간접 근거다. 다른 사용자 프로세스는 못 본다.
      간접 근거를 보완하려면 수집 중 비Tailscale 인터페이스 바이트(host_metrics)를 같이 본다.
사용: python3 -I dds_socket_audit.py --allow TAILSCALE_IP,127.0.0.1 [--out 결과.json]  → 마지막 줄 RESULT DDS_SOCKETS_OK|VIOLATION|NO_DDS
"""
import argparse
import json
import os
import socket
import struct


def hex_addr(h):
    """[학습 주석] /proc/net/udp의 '0100007F:1F90' → ('127.0.0.1', 8080). 주소는 리틀엔디언 32비트."""
    ip, port = h.split(':')
    return socket.inet_ntoa(struct.pack('<I', int(ip, 16))), int(port, 16)


def udp_table(pid):
    rows = {}
    try:
        with open('/proc/%s/net/udp' % pid) as f:
            next(f)
            for ln in f:
                p = ln.split()
                rows[p[9]] = hex_addr(p[1])
    except OSError:
        pass
    return rows


def dds_pids():
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            if 'libfastrtps' in open('/proc/%s/maps' % pid).read():
                yield pid
        except OSError:
            continue


def audit(allow):
    res = []
    for pid in dds_pids():
        try:
            inodes = {os.readlink('/proc/%s/fd/%s' % (pid, fd))[8:-1] for fd in os.listdir('/proc/%s/fd' % pid)
                      if os.readlink('/proc/%s/fd/%s' % (pid, fd)).startswith('socket:[')}
            cmd = open('/proc/%s/cmdline' % pid, 'rb').read().replace(b'\0', b' ').decode(errors='replace')[:160]
        except OSError:
            continue
        tab = udp_table(pid)
        socks = sorted({tab[i] for i in inodes if i in tab})
        bad = [s for s in socks if s[0] not in allow]
        res.append({'pid': int(pid), 'cmd': cmd, 'udp': ['%s:%d' % s for s in socks], 'violations': ['%s:%d' % s for s in bad]})
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--allow', required=True); ap.add_argument('--out')
    a = ap.parse_args(argv)
    allow = {x.strip() for x in a.allow.split(',') if x.strip()}
    res = audit(allow)
    nv = sum(len(r['violations']) for r in res)
    verdict = 'NO_DDS' if not res else ('DDS_SOCKETS_OK' if nv == 0 else 'VIOLATION')
    if a.out:
        with open(a.out, 'w') as f:
            json.dump({'allow': sorted(allow), 'processes': res, 'violations': nv, 'verdict': verdict}, f, indent=1)
    for r in res:
        print('pid=%d udp=%s violations=%s cmd=%s' % (r['pid'], ','.join(r['udp']), ','.join(r['violations']) or '-', r['cmd'][:90]))
    print('RESULT %s processes=%d violations=%d' % (verdict, len(res), nv))
    return 0 if verdict == 'DDS_SOCKETS_OK' else 1


if __name__ == '__main__':
    raise SystemExit(main())
