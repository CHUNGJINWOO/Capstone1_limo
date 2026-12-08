#!/usr/bin/env python3
"""화면 없는 확인용: Qt 의 vnc 플랫폼(127.0.0.1)에 붙어 화면 한 장을 PNG 로 저장. 사용: vnc_shot.py <port> <새 png> [x,y | ctrl+글자]…"""
import socket
import struct
import sys
import time

from PIL import Image


def recv(s, n):
    b = b''
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            raise SystemExit('FAIL 연결 끊김')
        b += c
    return b


def main():
    port, out, actions = int(sys.argv[1]), sys.argv[2], sys.argv[3:]
    s = socket.create_connection(('127.0.0.1', port), timeout=15)
    ver = recv(s, 12)
    s.sendall(ver)
    if ver >= b'RFB 003.007':
        n = recv(s, 1)[0]
        recv(s, n)
        s.sendall(b'\x01')
        if ver >= b'RFB 003.008':
            recv(s, 4)
    else:
        recv(s, 4)
    s.sendall(b'\x01')
    w, h = struct.unpack('>HH', recv(s, 4))
    recv(s, 16)
    recv(s, struct.unpack('>I', recv(s, 4))[0])
    # 32bpp, little endian, true color, B G R X
    s.sendall(struct.pack('>B3xBBBBHHHBBB3x', 0, 32, 24, 0, 1, 255, 255, 255, 16, 8, 0))
    s.sendall(struct.pack('>BxHi', 2, 1, 0))
    for a in actions:
        if a.startswith('ctrl+'):
            for down, key in ((1, 0xffe3), (1, ord(a[5])), (0, ord(a[5])), (0, 0xffe3)):
                s.sendall(struct.pack('>BB2xI', 4, down, key))
                time.sleep(0.1)
        else:
            x, y = (int(v) for v in a.split(','))
            for mask in (0, 1, 0):
                s.sendall(struct.pack('>BBHH', 5, mask, x, y))
                time.sleep(0.2)
        time.sleep(3)
    img = Image.new('RGB', (w, h))
    s.sendall(struct.pack('>BBHHHH', 3, 0, 0, 0, w, h))
    got = 0
    while got < w * h:
        kind = recv(s, 1)[0]
        if kind != 0:
            raise SystemExit('FAIL 예상 밖 메시지 %d' % kind)
        _, n = struct.unpack('>BH', recv(s, 3))
        for _ in range(n):
            x, y, rw, rh, enc = struct.unpack('>HHHHi', recv(s, 12))
            if enc != 0:
                raise SystemExit('FAIL 인코딩 %d' % enc)
            img.paste(Image.frombytes('RGB', (rw, rh), recv(s, rw * rh * 4), 'raw', 'BGRX'), (x, y))
            got += rw * rh
        if got < w * h:
            s.sendall(struct.pack('>BBHHHH', 3, 1, 0, 0, w, h))
    img.save(out)
    print('SHOT', out, w, h)


main()
