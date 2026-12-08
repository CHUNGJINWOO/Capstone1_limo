"""[격리] 계측 드라이버(/limo_base/cmd_diag) 확인: 실제 바이너리 + 실제 light_safety + 모의 UART(PTY). tests/uart_integration.py의 Rig 재사용.
사용: test_cmd_diag.py <limo_base 바이너리> <결과 폴더>
학습 메모: '계측이 말하는 값'을 UART로 실제 나간 프레임과 대조한다. 계측이 틀리면 현장 분석이 틀어지므로."""
import struct
from pathlib import Path

U = Path(__file__).resolve().parent.parent
src = (U / 'tests/uart_integration.py').read_text()
end = src.index('rclpy.try_shutdown()', src.index('\ndef scenario(')) + len('rclpy.try_shutdown()')
G = {'__name__': 'rig', '__file__': str(U / 'tests/uart_integration.py')}
exec(compile(src[:end], 'uart_integration.py', 'exec'), G)
import json
import time
from std_msgs.msg import String
drive, check, scenario = G['drive'], G['check'], G['scenario']
RESULT = []


def note(name, ok, detail):
    RESULT.append((name, bool(ok)))
    print(('PASS ' if ok else 'FAIL ') + name + ' ' + str(detail)[:300], flush=True)


def tx(frame):
    v, w = struct.unpack('>hh', frame[:4])
    return v, w


def body(r):
    got = []
    r.node.create_subscription(String, '/limo_base/cmd_diag', lambda m: got.append((time.monotonic(), json.loads(m.data))), 50)
    r.gate('gate_diag')
    got.clear()
    r.run(2.0, cmd=drive(.11))
    rate = len(got) / 2.0
    d = got[-1][1]
    note('rate_about_20hz', 14 <= rate <= 24, rate)
    note('rx_matches_command', d['rx_vx_mm'] in (109, 110) and d['verdict'] == 2 and d['expected'] == 1, d)
    note('tx_matches_uart_frame', tx(r.port.frames[-1][1])[0] == d['tx_vx_mm'] and d['tx_vx_mm'] > 0, (tx(r.port.frames[-1][1]), d))
    n_sub = r.node.count_subscribers('/cmd_vel')
    note('no_extra_cmd_vel_subscriber', n_sub == 1, n_sub)
    before = got[-1][1]
    r.run(1.5, cmd=drive(.11), auth=False)                        # 권한 상실: light_safety가 0을 낸다
    d = got[-1][1]
    note('authority_loss_shows_zero_rx_and_tx', d['rx_vx_mm'] == 0 and d['tx_vx_mm'] == 0 and d['rx_n'] > before['rx_n'], d)
    r.run(.1)
    end = time.monotonic() + 2.5                                   # MCU 상태 프레임 중단 → MCU 상태 창 만료
    while time.monotonic() < end:
        r.feed(cmd=drive(.11))
        r.port.step(feedback=False)
        G['rclpy'].spin_once(r.node, timeout_sec=0.005)
    d = got[-1][1]
    note('mcu_silence_visible', d['tx_vx_mm'] == 0 and (d['mcu_ready_age_ms'] is None or d['mcu_ready_age_ms'] > 1500), d)
    r.port.step(error=0)
    with (G['OUT'] / 'diag_samples.jsonl').open('w') as f:
        f.writelines(json.dumps(dict(t=t, **x)) + '\n' for t, x in got)


scenario('diag', body)
print('SUMMARY %d/%d' % (sum(ok for _, ok in RESULT), len(RESULT)))
raise SystemExit(0 if RESULT and all(ok for _, ok in RESULT) else 1)
