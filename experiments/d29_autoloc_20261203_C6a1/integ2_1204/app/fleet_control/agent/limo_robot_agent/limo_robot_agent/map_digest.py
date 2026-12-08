"""[Claude-06 12-04] 지금 /map으로 나오는 지도의 '내용 지문'. 관문(ekf_gate)과 웹 Agent가 같은 계산을 쓴다.

학습 메모: 지도 '버전 이름'은 보내는 쪽이 적는 글자라서 그대로 믿을 수 없다. 관문은 map_server가 실제로 내보내는 격자를
직접 읽어 지문을 만들고, 확인 알림에 적힌 지문과 같을 때만 증거로 받는다. 레지스트리의 버전 이름 ↔ 파일 내용의 연결은
서버(번들 무결성)와 Agent(SHA-256 대조 후 그 파일로 map_server 기동)가 맡는다.
"""
import hashlib
import struct


def digest(msg):
    i = msg.info
    o = i.origin.position
    q = i.origin.orientation
    h = hashlib.sha256(struct.pack('<IIfffffff', i.width, i.height, i.resolution, o.x, o.y, q.x, q.y, q.z, q.w))
    h.update(bytes(memoryview(msg.data).cast('B')) if hasattr(msg.data, 'typecode') else bytes((v & 0xFF) for v in msg.data))
    return h.hexdigest()[:20]
