"""capture_full.py 파일의 프레임을 원래 간격대로 다시 내보낸다(격리 veth 전용). 사용: replay_send.py <인터페이스> <파일> <결과 JSON>
바이트를 바꾸지 않는다(주소·포트·체크섬 그대로) — 순수한 패킷 재생이다. 보낸 수와 시작·끝 벽시각을 남긴다."""
import json
import socket
import struct
import sys
import time

iface, path, out = sys.argv[1], sys.argv[2], sys.argv[3]
frames = []
with open(path, 'rb') as f:
    while True:
        h = f.read(12)
        if len(h) < 12:
            break
        n, t = struct.unpack('<IQ', h)
        frames.append((t, f.read(n)))
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW)
s.bind((iface, 0))
start_wall, t0 = time.time(), time.monotonic_ns()
sent = 0
for t, d in frames:
    wait = (t - frames[0][0] - (time.monotonic_ns() - t0)) * 1e-9
    if wait > 0:
        time.sleep(wait)
    try:
        s.send(d)
        sent += 1
    except OSError:
        pass
json.dump({'frames': len(frames), 'sent': sent, 'start': start_wall, 'end': time.time()}, open(out, 'w'))
