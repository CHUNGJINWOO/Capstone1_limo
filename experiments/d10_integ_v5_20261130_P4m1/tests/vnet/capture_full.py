"""링크 프레임 전체 캡처(재생 시험용, 격리 veth 전용). 사용: capture_full.py <인터페이스> <송신 IP> <출력>
송신 IP에서 온 IPv4 프레임만 길이 접두(4 byte) + 수신 단조 시각(8 byte, ns) + 프레임 전체로 저장한다. SIGINT/SIGTERM에 닫는다.
내용은 DDS 보안으로 보호된 바이트이며 이 도구는 해석하지 않는다. 파일은 실행의 임시 폴더에 두고 증거에는 넣지 않는다."""
import signal
import socket
import struct
import sys
import time

iface, src, out = sys.argv[1], socket.inet_aton(sys.argv[2]), sys.argv[3]
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(3))
s.bind((iface, 0))
s.settimeout(0.2)
stop = []
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
n = 0
with open(out, 'wb') as f:
    while not stop:
        try:
            d = s.recv(65535)
        except socket.timeout:
            continue
        if len(d) >= 34 and d[12:14] == b'\x08\x00' and d[26:30] == src:
            f.write(struct.pack('<IQ', len(d), time.monotonic_ns()) + d)
            n += 1
print('captured_frames', n, flush=True)
