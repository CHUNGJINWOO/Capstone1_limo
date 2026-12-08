#!/usr/bin/env python3
"""[V6] 격리 namespace 안의 Fleet Agent와 호스트의 웹 서버를 잇는 unix 소켓 중계. 실차에서 실행한 적 없다.

왜 필요한가: Central 그래프는 loopback만 있는 별도 네트워크 namespace에서 돈다(ROS 그래프 격리). Agent는 게이트 토픽 때문에 그 안에
있어야 하고, 웹 서버는 브라우저가 닿는 호스트에 있어야 한다. 네트워크 namespace가 달라도 파일 시스템의 unix 소켓은 함께 보이므로,
  (namespace 안) Agent → 127.0.0.1:<포트> ──inside──▶ unix 소켓 ──outside──▶ 127.0.0.1:<포트> (호스트의 웹 서버)
로 TCP 바이트만 그대로 옮긴다. 내용(HTTP·토큰)은 읽거나 기록하지 않는다. 인증은 웹 서버가 그대로 한다.

범위 제한: TCP 쪽 주소는 127.0.0.1만 받는다(범용 프록시가 되지 않게). unix 소켓은 권한 0600이며, 이미 있는 경로는 덮어쓰지 않는다.
사용
  호스트:          uds_relay.py outside --uds <소켓 경로> --port 8080
  namespace 안:    uds_relay.py inside  --uds <소켓 경로> --port 8080
단위: 시간 [s].
"""
import argparse
import asyncio
import os
import signal
import sys

HOST = '127.0.0.1'          # TCP 쪽은 항상 loopback
CHUNK = 65536
MAX_SOCKET_PATH = 100       # AF_UNIX 경로 한도(107)보다 여유를 둔다


async def pipe(reader, writer):
    try:
        while True:
            data = await reader.read(CHUNK)
            if not data:
                break
            writer.write(data)
            await writer.drain()
    except (ConnectionError, OSError):
        pass
    finally:
        try:
            writer.close()
        except (ConnectionError, OSError):
            pass


async def bridge(client_reader, client_writer, connect):
    try:
        server_reader, server_writer = await connect()
    except (ConnectionError, OSError) as exc:
        # 상대가 없으면 연결을 바로 닫는다. 요청을 쌓아 두었다가 나중에 보내지 않는다(오래된 요청의 지연 전달 방지).
        print('uds_relay: upstream unavailable (%s)' % type(exc).__name__, file=sys.stderr, flush=True)
        client_writer.close()
        return
    await asyncio.gather(pipe(client_reader, server_writer), pipe(server_reader, client_writer))


async def serve(mode, uds, port, ready=None):
    if mode == 'outside':
        if os.path.lexists(uds):
            raise FileExistsError('uds_relay: socket path already exists (not overwriting): %s' % uds)
        old = os.umask(0o177)
        try:
            server = await asyncio.start_unix_server(
                lambda r, w: bridge(r, w, lambda: asyncio.open_connection(HOST, port)), path=uds)
        finally:
            os.umask(old)
    else:
        server = await asyncio.start_server(
            lambda r, w: bridge(r, w, lambda: asyncio.open_unix_connection(uds)), host=HOST, port=port)
    print('uds_relay: %s ready uds=%s port=%d' % (mode, uds, port), flush=True)
    if ready is not None:
        ready.set_result(server)
    stop = asyncio.get_running_loop().create_future()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            asyncio.get_running_loop().add_signal_handler(sig, lambda: stop.done() or stop.set_result(None))
        except (NotImplementedError, RuntimeError, ValueError):
            pass
    async with server:
        await stop


def parse(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=('inside', 'outside'))
    ap.add_argument('--uds', required=True)
    ap.add_argument('--port', type=int, default=8080)
    a = ap.parse_args(argv)
    if not os.path.isabs(a.uds) or len(a.uds.encode()) > MAX_SOCKET_PATH:
        ap.error('--uds는 %d바이트 이하의 절대 경로' % MAX_SOCKET_PATH)
    if not 1024 <= a.port <= 65535:
        ap.error('--port는 1024..65535')
    return a


if __name__ == '__main__':
    args = parse(sys.argv[1:])
    asyncio.run(serve(args.mode, args.uds, args.port))
