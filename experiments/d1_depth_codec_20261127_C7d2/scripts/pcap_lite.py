#!/usr/bin/env python3
"""tcpdump 대용 최소 패킷 기록기(AF_PACKET). 이유: 비특권 user namespace 안에서 tcpdump 는 권한 낮추기·소유권 변경에서 실패한다
("Couldn't change ownership/uid"). 이 기록기는 **헤더만**(이더넷+IP+UDP 앞 96 B) 표준 pcap 형식으로 저장해 d1_analyze2.py 의 pcap_stats 가 읽는다.
사용: pcap_lite.py <인터페이스> <출력.pcap>  (SIGTERM 으로 종료·flush). 읽기 전용 수신(패킷을 보내거나 바꾸지 않음)."""
import signal, socket, struct, sys, time
iface, out = sys.argv[1], sys.argv[2]
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(3)); s.bind((iface, 0)); s.settimeout(0.2)
f = open(out, 'wb'); f.write(struct.pack('<IHHiIII', 0xA1B2C3D4, 2, 4, 0, 0, 96, 1)); stop = []
signal.signal(signal.SIGTERM, lambda *_: stop.append(1)); signal.signal(signal.SIGINT, lambda *_: stop.append(1))
n = 0
while not stop:
    try: d, a = s.recvfrom(65535)
    except socket.timeout: continue
    except OSError: time.sleep(0.05); continue   # 링크 down(ENETDOWN) 구간에서도 기록기를 유지한다(단절 시험)
    if a[2] == socket.PACKET_OUTGOING and False: continue
    t = time.time(); f.write(struct.pack('<IIII', int(t), int((t % 1) * 1e6), min(len(d), 96), len(d)) + d[:96]); n += 1
    if n % 500 == 0: f.flush()
f.close(); print('PCAP_LITE_DONE packets', n, flush=True)
