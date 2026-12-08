"""Gazebo Local ns에서 Fleet Server와 분산 Robot Agent만 띄워 두는 배경 실행기. Watchdog가 요구하는 Agent 하트비트의 정당한 출처다.
(목표·승인은 기존 Gazebo 드라이버가 Central 게이트에 직접 요청한다 — 웹 임무 경로는 vnet `fleet` 시험에서 확인.)
$OUT/ctl_local/agent_kill · agent_start 파일로 Agent 장애를 주입한다. 사용: fleet_bg.py <OUT>"""
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'vnet'))
import fleet_scenario                           # noqa: E402


class Idle:
    def spin(self, s):
        time.sleep(s)


def main():
    out = sys.argv[1]
    ctl = Path(out) / 'ctl_local'
    ctl.mkdir(exist_ok=True)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    f = fleet_scenario.Fleet(Idle(), out)
    print('fleet_bg: server and agent started', flush=True)
    try:
        while not stop:
            for p in sorted(ctl.glob('*.cmd')):
                cmd = p.stem
                if cmd.startswith('agent_kill'):
                    os.killpg(f.agent.pid, signal.SIGKILL)
                elif cmd.startswith('agent_start'):
                    f.agent = f.spawn('agent', f.agent_cmd)
                print('fleet_bg:', cmd, time.time(), flush=True)
                p.rename(p.with_suffix('.done'))
            if f.server.poll() is not None:
                print('fleet_bg: SERVER_EXITED', f.server.returncode, flush=True)
                break
            time.sleep(0.05)
    finally:
        f.close()


if __name__ == '__main__':
    main()
