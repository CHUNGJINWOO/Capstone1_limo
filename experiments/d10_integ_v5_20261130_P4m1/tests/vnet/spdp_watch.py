#!/usr/bin/env python3
"""Central 참가자의 주기 공지(SPDP) 시각을 실행 중에 알려 주는 관측기(AF_PACKET, 발행 없음). 주입 시점을 맞추는 데만 쓴다.

주기 공지의 식별: Central 주소에서 온 RTPS 메시지 중 평문 참가자 공지 DATA(writer 000100c2)가 있고 INFO_DST가 없는 것
(특정 상대에게 보내는 응답은 INFO_DST를 단다). 한 번의 공지는 여러 포트로 흩어져 나가므로 20 ms 안의 것은 하나로 본다.
출력: <파일>에 커널 수신 벽시각[s]을 한 줄씩. 패킷 내용은 저장·출력하지 않는다.
사용: spdp_watch.py <인터페이스> <Central IP> <출력 파일>
"""
import signal
import socket
import struct
import sys
import time

SO_TIMESTAMPNS = 35
SPDP_WRITER = b'\x00\x01\x00\xc2'


def is_periodic_announcement(rtps):
    """RTPS 본문(머리 20 B 뒤)의 하위 메시지를 훑는다."""
    i, spdp = 20, False
    while i + 4 <= len(rtps):
        kind, flags = rtps[i], rtps[i + 1]
        size = struct.unpack('<H' if flags & 1 else '>H', rtps[i + 2:i + 4])[0]
        if kind == 0x0e:                               # INFO_DST: 특정 상대 응답
            return False
        if kind == 0x15 and rtps[i + 12:i + 16] == SPDP_WRITER:
            spdp = True
        if size == 0 and kind not in (0x01, 0x09):
            break
        i += 4 + size
    return spdp


def main():
    iface, central, out = sys.argv[1], socket.inet_aton(sys.argv[2]), sys.argv[3]
    s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(3))
    s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
    s.bind((iface, 0))
    s.settimeout(0.2)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    last = 0.0
    with open(out, 'a', buffering=1) as f:
        while not stop:
            try:
                d, anc, _, _ = s.recvmsg(65535, socket.CMSG_SPACE(16))
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.05)
                continue
            # 이더넷 14 + IPv4(UDP, 첫 조각) + UDP 8
            if len(d) < 62 or d[12:14] != b'\x08\x00' or d[23] != 17 or d[26:30] != central or (struct.unpack('>H', d[20:22])[0] & 0x1fff):
                continue
            u = d[14 + (d[14] & 15) * 4 + 8:]
            if u[:4] != b'RTPS' or not is_periodic_announcement(u):
                continue
            t = next((sec + ns * 1e-9 for level, kind, data in anc if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS
                      for sec, ns in [struct.unpack('<qq', data[:16])]), time.time())
            if t - last > 0.02:
                f.write('%.6f\n' % t)
                last = t


if __name__ == '__main__':
    main()
