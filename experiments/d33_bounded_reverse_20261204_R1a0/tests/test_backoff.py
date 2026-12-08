"""[노트북 단위] 제한 후진: 기본 꺼짐, 지나온 자리로만, 시간·거리 상한, 고장·권한 상실 시 즉시 0. 학습 메모: 시간은 가짜 단조 시계."""
import math, os, random, sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.environ['SAFETY_DIR'])
from safety_core import Limits, SafetyCore, NORMAL, LATCHED
total = fails = 0
def check(c, m):
    global total, fails
    total += 1; fails += 0 if c else 1; print(('ok   ' if c else 'FAIL ') + m)

class Sim:
    def __init__(self, allow=True):
        self.c = SafetyCore(Limits(required=('scan', 'odom', 'depth'), allow_backoff=allow))
        self.t, self.x, self.y, self.yaw, self.auth, self.cmd, self.out, self.stale = 10.0, 0.0, 0.0, 0.0, True, (0.0, 0.0), (0.0, 0.0), False
        self.slip = False
    def run(self, sec):
        outs = []
        for _ in range(int(round(sec / 0.02))):
            self.t += 0.02
            vx, wz = self.out
            if not self.slip:
                self.x += vx * math.cos(self.yaw) * 0.02; self.y += vx * math.sin(self.yaw) * 0.02; self.yaw += wz * 0.02
            for n in ('scan', 'odom', 'depth'):
                if not (self.stale and n == 'scan'):
                    self.c.sensor(n, self.t, self.t, 0.0)
            self.c.odom_pose(self.t, self.x, self.y, self.yaw)
            self.c.authority(self.t, self.auth); self.c.origin(self.t)
            if self.cmd is not None:
                self.c.command(self.t, self.cmd[0], 0, 0, 0, 0, self.cmd[1])
            self.out = self.c.step(self.t); outs.append(self.out)
        return outs
    def forward(self, sec=4.0):
        self.cmd = (0.0, 0.0); self.run(1.0); self.cmd = (0.1, 0.0); self.run(sec); self.cmd = (0.0, 0.0); self.run(0.5); self.cmd = None; self.run(0.5)

s = Sim(allow=False); s.forward(); check(s.c.request_backoff(s.t) == (False, 'BACKOFF_DISABLED'), 'disabled by default path')
s.cmd = (-0.1, 0.0); check(all(o[0] >= 0 for o in s.run(1.0)), 'upstream negative vx still zeroed')
s = Sim(); s.cmd = (0.0, 0.0); s.run(1.0); check(s.c.request_backoff(s.t)[1] == 'BEHIND_NOT_TRAVERSED', 'no trail -> rejected')
s = Sim(); s.forward(); x0 = s.x; ok = s.c.request_backoff(s.t); outs = s.run(5.0)
check(ok == (True, 'ACCEPTED'), 'accepted after forward travel')
check(min(o[0] for o in outs) == -0.05 and all(o[1] == 0 for o in outs), 'output exactly -0.05 straight')
check(0.14 <= x0 - s.x <= 0.17 and s.c.backoff is None and s.c.backoff_result == 'DONE', 'stops at 0.15 m (%.3f)' % (x0 - s.x))
check(s.c.request_backoff(s.t)[1] == 'COOLDOWN', 'cooldown'); s.run(25); check(s.c.request_backoff(s.t)[1] == 'NO_FORWARD_SINCE_LAST', 'needs forward travel again')
s = Sim(); s.forward(); s.yaw += math.pi / 2; s.run(0.1); check(s.c.request_backoff(s.t)[0] is False, 'rotated 90 deg -> behind not traversed')
s = Sim(); s.forward(); s.slip = True; s.c.request_backoff(s.t); outs = s.run(6.0); n = sum(o[0] < 0 for o in outs)
check(s.c.backoff_result == 'TIME_LIMIT' and n * 0.02 <= 3.52, 'odom not moving -> time limit %.2f s' % (n * 0.02))
for name, fn in (('authority false', lambda s: setattr(s, 'auth', False)), ('estop', lambda s: s.c.set_estop(s.t, True)), ('scan stale', lambda s: setattr(s, 'stale', True))):
    s = Sim(); s.forward(); s.c.request_backoff(s.t); s.run(0.5); fn(s); s.run(0.6); check(s.out == (0.0, 0.0) and s.c.backoff is None, name + ' cancels')
s = Sim(); s.forward(); s.c.request_backoff(s.t); s.cmd = (0.1, 0.0); outs = s.run(6.0); k = max(i for i, o in enumerate(outs) if o[0] < 0)
check(all(o == (0.0, 0.0) for o in outs[k + 1:k + 50]), 'continuous upstream command held at zero during 1 s settle')
check(outs[-1] == (0.1, 0.0) and s.c.state == NORMAL, 'continuous upstream command resumes after settle')
s = Sim(); s.cmd = (0.0, 0.0); s.run(1.0); s.cmd = (0.1, 0.0); s.run(3.0); check(s.c.request_backoff(s.t)[1] == 'MOTION_COMMAND_PRESENT', 'moving command -> rejected')
random.seed(1); bad = 0
for _ in range(150):
    s = Sim(allow=random.random() < 0.5); s.forward(random.uniform(0.5, 3))
    for _ in range(25):
        s.cmd = random.choice([None, (0.0, 0.0), (0.1, 0.2), (-0.1, 0.0), (0.0, 0.4)]); s.auth = random.random() > 0.15; s.stale = random.random() < 0.05
        if random.random() < 0.4: s.c.request_backoff(s.t)
        if s.c.state == LATCHED and random.random() < 0.5: s.c.reset(s.t)
        for _ in range(random.randint(1, 20)):
            o = s.run(0.02)[0]
            if o[0] < 0 and not (s.c.lim.allow_backoff and s.c.backoff is not None and o == (-0.05, 0.0) and s.auth and s.c.state == NORMAL): bad += 1
check(bad == 0, 'random property: reverse only inside an accepted, authorised, healthy backoff (%d bad)' % bad)
s = Sim(); n = []
for _ in range(8):
    s.forward(5.0); r = s.c.request_backoff(s.t); n.append(r[1]); s.run(25.0)
check(s.c.backoff_total <= 0.45 + 0.011 and 'DISTANCE_BUDGET' in n and n.count('ACCEPTED') == 3, 'cumulative budget %.3f m %s' % (s.c.backoff_total, n))
s.c.latch('x'); s.cmd = None; s.run(0.5); s.c.reset(s.t); s.forward(5.0); check(s.c.request_backoff(s.t)[1] == 'DISTANCE_BUDGET', 'reset keeps budget')
s = Sim(); s.forward(); s.slip = True; s.c.request_backoff(s.t); s.run(6.0); r = s.c.backoff_report
check(r['result'] == 'TIME_LIMIT' and r['odom_m'] == 0.0 and r['total_m'] >= 0.149, 'slipping odom still charges commanded distance')
s = Sim(); s.forward(); s.c.request_backoff(s.t); s.run(1.0); s.auth = False; s.run(0.1); r = s.c.backoff_report
check(r['result'] == 'AUTHORITY_WITHDRAWN' and 0.03 < r['odom_m'] < 0.07, 'report on stop during reverse %s' % r['odom_m'])
s = Sim(); s.forward(); s.c.request_backoff(s.t); s.run(5.0); s.cmd = (0.0, 0.0); s.run(1.5); s.cmd = (0.1, 0.0); s.run(5.0)
check(s.c.backoff_report['forward_again_s'] is not None, 'forward-again recorded')
print('%d/%d passed' % (total - fails, total)); sys.exit(1 if fails else 0)
