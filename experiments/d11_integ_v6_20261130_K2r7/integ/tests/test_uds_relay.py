"""[V6] unix 소켓 중계: 왕복 전달, 상대 없음이면 닫기, 인자 제한, 소켓 권한·덮어쓰기 금지. 사용: test_uds_relay.py <V6 루트>

격리 namespace(loopback만)에서 한 프로세스의 asyncio로 돌린다. 실제 웹 서버·Agent·namespace 간 전달은 NOT_RUN.
"""
import asyncio
import contextlib
import importlib.util
import io
import os
import stat
import sys
import tempfile
import unittest
from pathlib import Path

TREE = Path(sys.argv.pop(1)).resolve()
spec = importlib.util.spec_from_file_location('uds_relay', TREE / 'integ/field/uds_relay.py')
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)


class Relay(unittest.TestCase):
    def run_async(self, coro):
        return asyncio.run(asyncio.wait_for(coro, 10))

    def test_round_trip_and_socket_mode(self):
        async def body(uds):
            async def echo(r, w):
                data = await r.read(1 << 20)
                w.write(b'OK:' + data)
                await w.drain()
                w.close()
            web = await asyncio.start_server(echo, '127.0.0.1', 18080)
            loop = asyncio.get_running_loop()
            ready = [loop.create_future(), loop.create_future()]
            tasks = [asyncio.create_task(R.serve('outside', uds, 18080, ready[0]))]
            await ready[0]
            tasks.append(asyncio.create_task(R.serve('inside', uds, 18081, ready[1])))
            await ready[1]
            mode = stat.S_IMODE(os.stat(uds).st_mode)
            r, w = await asyncio.open_connection('127.0.0.1', 18081)
            payload = b'x' * 200000
            w.write(payload)
            await w.drain()
            got = b''
            while len(got) < 3:
                got += await r.read(1 << 20)
            w.close()
            for t in tasks:
                t.cancel()
            web.close()
            return mode, got[:3]
        with tempfile.TemporaryDirectory() as d:
            mode, head = self.run_async(body(d + '/s'))
        self.assertEqual((mode, head), (0o600, b'OK:'))

    def test_upstream_down_closes_connection(self):
        async def body(uds):
            ready = asyncio.get_running_loop().create_future()
            t = asyncio.create_task(R.serve('inside', uds, 18082, ready))
            await ready
            r, w = await asyncio.open_connection('127.0.0.1', 18082)
            data = await r.read(10)
            w.close()
            t.cancel()
            return data
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(self.run_async(body(d + '/missing')), b'')

    def test_existing_path_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 's'
            p.write_text('keep')
            with self.assertRaises(FileExistsError):
                self.run_async(R.serve('outside', str(p), 18083))
            self.assertEqual(p.read_text(), 'keep')

    def test_argument_limits(self):
        for argv in (['inside', '--uds', 'relative'], ['inside', '--uds', '/' + 'a' * 120],
                     ['inside', '--uds', '/tmp/s', '--port', '80']):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit, msg=str(argv)):
                R.parse(argv)
        self.assertEqual(R.HOST, '127.0.0.1')


if __name__ == '__main__':
    unittest.main()
