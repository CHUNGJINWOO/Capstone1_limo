#!/usr/bin/env python3
"""구간 분석용 패킷 기록기(AF_PACKET, 읽기 전용). D1 pcap_lite.py(앞 96 B, 사용자 공간 시각)를 바탕으로 두 가지만 바꾼다.

1) 저장 길이: D5_PCAP_SNAP[B](기본 128). 왜: INFO_DST+INFO_TS가 앞서면 96 B로는 내장 writer ID(인증 핸드셰이크 구분)가 잘린다.
2) 시각: 커널 수신 시각(SO_TIMESTAMPNS)을 pcap에 쓴다. 왜: 사용자 공간 시각은 이 프로세스의 스케줄 지연만큼 늦다.
   종료할 때 (사용자 공간 - 커널) 차이의 분포를 한 줄로 남긴다 → 계측 시각 오차의 근거.
저장 내용에는 DDS 보안으로 보호된 바이트와 핸드셰이크의 앞부분이 들어간다. 원자료와 같은 민감 자료로 취급한다.
사용: pcap_meta.py <인터페이스> <출력.pcap>  (SIGINT/SIGTERM에 닫는다)
"""
import os
import signal
import socket
import struct
import sys
import time

SO_TIMESTAMPNS = 35                                    # Linux x86_64 값(파이썬 socket 모듈에 상수가 없다)
iface, out = sys.argv[1], sys.argv[2]
snap = int(os.environ.get('D5_PCAP_SNAP', '128') or 128)
if not 96 <= snap <= 160:
    sys.exit('D5_PCAP_SNAP out of range 96..160')
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(3))
s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
s.bind((iface, 0))
s.settimeout(0.2)
f = open(out, 'wb')
f.write(struct.pack('<IHHiIII', 0xA1B2C3D4, 2, 4, 0, 0, snap, 1))
stop = []
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
n = missing = 0
lag = []                                               # [s] 사용자 공간 처리 시각 - 커널 수신 시각
while not stop:
    try:
        d, anc, _, _ = s.recvmsg(65535, socket.CMSG_SPACE(16))
    except socket.timeout:
        continue
    except OSError:
        time.sleep(0.05)                               # 링크 down 구간에도 기록기를 유지한다
        continue
    now = time.time()
    t = None
    for level, kind, data in anc:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(data) >= 16:
            sec, nsec = struct.unpack('<qq', data[:16])
            t = sec + nsec * 1e-9
    if t is None:
        t, missing = now, missing + 1
    elif len(lag) < 2000000:
        lag.append(now - t)
    f.write(struct.pack('<IIII', int(t), int((t % 1) * 1e6), min(len(d), snap), len(d)) + d[:snap])
    n += 1
    if n % 500 == 0:
        f.flush()
f.close()
lag.sort()
pick = (lambda q: lag[min(len(lag) - 1, int(q * len(lag)))] * 1000) if lag else (lambda q: -1.0)
print('PCAP_META_DONE packets %d snap %d no_kernel_time %d lag_ms median %.3f p99 %.3f max %.3f' % (
    n, snap, missing, pick(0.5), pick(0.99), pick(1.0)), flush=True)
