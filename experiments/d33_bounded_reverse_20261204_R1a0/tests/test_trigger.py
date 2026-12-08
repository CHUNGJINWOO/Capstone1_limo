"""막힘 감지(순수 논리) + 실제 SafetyCore 와의 연결: PolygonStop 모양(조종기는 원함, 최종 입력은 0, odom 정지)에서 후진 한 번."""
import math, sys
from pathlib import Path
C = Path(__file__).resolve().parents[1] / 'cand' / 'safety'
sys.path.insert(0, str(C))
import backoff_trigger as T
import safety_core as S
n = bad = 0
def check(name, ok):
    global n, bad
    n += 1; bad += not ok; print(('ok   ' if ok else 'FAIL ') + name)

def run(d, seconds, want=(0.05, 0.17), odom=(0.0, 0.0), state='NORMAL', skip=()):
    asks, t = [], 0.0
    while t < seconds:
        if 'want' not in skip: d.command(t, *want)
        if 'odom' not in skip: d.odom(t, *odom)
        if 'status' not in skip: d.status(t, state)
        if d.should_ask(t): asks.append(round(t, 2))
        t = round(t + 0.05, 3)
    return asks

a = run(T.StuckDetector(), 7.9); check('7.9 s 는 아직 아님', a == [])
a = run(T.StuckDetector(), 9.0); check('8 s 막힘 → 1회', len(a) == 1 and 7.99 <= a[0] <= 8.1)
a = run(T.StuckDetector(), 30.0); check('재요청 간격 10 s 이상', all(y - x >= 10 for x, y in zip(a, a[1:])))
check('목표 없음(명령 0) → 요청 없음', run(T.StuckDetector(), 30, want=(0.0, 0.0)) == [])
check('움직이는 중 → 요청 없음', run(T.StuckDetector(), 30, odom=(0.05, 0.0)) == [])
check('제자리 회전 중 → 요청 없음', run(T.StuckDetector(), 30, odom=(0.0, 0.3)) == [])
check('odom NaN → 요청 없음', run(T.StuckDetector(), 30, odom=(float('nan'), 0.0)) == [])
check('odom 끊김 → 요청 없음', run(T.StuckDetector(), 30, skip=('odom',)) == [])
check('안전 상태 끊김 → 요청 없음', run(T.StuckDetector(), 30, skip=('status',)) == [])
check('LATCHED → 요청 없음', run(T.StuckDetector(), 30, state='LATCHED') == [])

# SafetyCore 연결: 1 m 넘게 전진해 지나온 뒤 막힘(상위 관문 출력은 계속 0, 조종기는 움직이려 함, 바퀴는 최종 출력대로)
core = S.SafetyCore(S.Limits(required=('scan', 'odom'), allow_backoff=True))
d = T.StuckDetector()
t, x, out, asked, outs = 100.0, 0.0, (0.0, 0.0), [], []
def feed(cmd, want, seconds):
    global t, x, out
    for _ in range(int(round(seconds / 0.02))):
        t += 0.02
        x += out[0] * 0.02
        for name in ('scan', 'odom'):
            core.sensor(name, t, t, 0.0)
        core.odom_pose(t, x, 0.0, 0.0)
        core.authority(t, True); core.origin(t)
        core.command(t, cmd, 0, 0, 0, 0, 0)
        out = core.step(t); outs.append(out)
        d.command(t, *want); d.odom(t, *out); d.status(t, core.state)
        if d.should_ask(t):
            asked.append(core.request_backoff(t))
feed(0.0, (0, 0), 2)
feed(0.1, (0.1, 0), 10)
start = x
check('전진 확인 %.2f m' % start, start > 0.5 and asked == [])
outs.clear()
feed(0.0, (0.05, 0.17), 18)          # PolygonStop 모양
back = [v for v, _ in outs if v < 0]
check('막힘 → 후진 요청 1회 수락 %s' % asked, asked[:1] == [(True, 'ACCEPTED')])
check('후진 속도 -0.05 직선만', back and all(abs(v + 0.05) < 1e-9 for v in back) and all(w == 0 for v, w in outs if v < 0))
check('후진 거리 0.10~0.16 m (%.3f)' % (start - x), 0.10 <= start - x <= 0.16)
check('이어지는 막힘에는 추가 후진 없음 %s' % asked[1:], all(not ok for ok, _ in asked[1:]))
print(f'{n - bad}/{n}')
sys.exit(1 if bad else 0)
