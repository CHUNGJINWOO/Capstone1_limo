"""변경하지 않은 light_safety의 입력 계약에서 남는 재생/시계 한계를 기록한다."""
from safety_core import Limits, NORMAL, SafetyCore

c = SafetyCore(Limits(required=('scan', 'odom')))
for i in range(8):
    t = 10 + i * .1
    c.sensor('scan', t, t, 0.)
    c.sensor('odom', t, t, 0.)
    c.command(t, 0., 0., 0., 0., 0., 0.)
    c.step(t)
assert c.state == NORMAL
# on_cmd는 Twist 원본 발행 시각을 전달하지 않는다. 오래된 원본이 바로 도착한 것처럼 보이는 경우.
c.command(10.71, .1, 0., 0., 0., 0., 0.)
assert c.step(10.72) == (.1, 0.)
print("GAP: upstream Twist receives a new age from callback receipt and can be republished")
# 스캔 stamp가 0.9초 미래여도 현재 기본 max_stamp_age=1.0 내에서는 신선도로 기록한다.
c.sensor('scan', 10.73, 11.63, -.9)
assert c.sensors['scan'] == (10.73, 11.63)
print("GAP: default light_safety stamp window accepts +0.9 s future sensor stamp")
