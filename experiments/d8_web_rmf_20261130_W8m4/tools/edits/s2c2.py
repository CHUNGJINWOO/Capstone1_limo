"""[D8 S2c2/R2] 요청 뒤에 관측한 정지만 확인 근거로 쓴다. 코어와 노드를 따로 적용·검증한다.
사용: s2c2.py <candidate 폴더> core|node|merged   (merged: S2 + S2b(R1) + 코어 R2 + 노드)"""
import sys
from pathlib import Path

root, what = Path(sys.argv[1]), sys.argv[2]


def sub(rel, old, new):
    p = root / rel
    text = p.read_text()
    assert text.count(old) == 1, (rel, text.count(old), old[:70])
    p.write_text(text.replace(old, new))


C, N = 'gate/goal_gate_core.py', 'gate/goal_gate_node.py'
SET = """            self.mapping_requested_at = now          # 새 요청마다 확인 시간을 다시 센다(확인이 늦어지는 쪽)
            self.mapping = 'PAUSE_REQUESTED' if op == 'pause' else 'STOP_REQUESTED'
"""
SET_MERGED = """            # 종료 요청이 확인되기 전의 PAUSE는 받되(끄는 방향) 일시 정지로 낮추지 않는다. 낮추면 확인 뒤 RESUME이 열려 종료한 맵핑이 재개된다.
            if not (op == 'pause' and self.mapping == 'STOP_REQUESTED'):
                self.mapping_requested_at = now      # 새 요청마다 확인 시간을 다시 센다(확인이 늦어지는 쪽)
                self.mapping = 'PAUSE_REQUESTED' if op == 'pause' else 'STOP_REQUESTED'
"""
if what in ('core', 'merged'):
    sub(C, """        self.mapping = 'IDLE'              # IDLE / RUNNING / PAUSE_REQUESTED / PAUSED / STOP_REQUESTED / STOPPED
""", """        self.mapping = 'IDLE'              # IDLE / RUNNING / PAUSE_REQUESTED / PAUSED / STOP_REQUESTED / STOPPED
        self.mapping_requested_at = 0.0    # 지금의 정지 요청을 받은 시각
""")
    sub(C, """            self.mapping = 'PAUSE_REQUESTED'
            actions.append(('explore', False))
""", """            self.mapping = 'PAUSE_REQUESTED'
            self.mapping_requested_at = now
            actions.append(('explore', False))
""")
    sub(C, """            self.mapping = 'PAUSE_REQUESTED' if op == 'pause' else 'STOP_REQUESTED'
""", SET_MERGED if what == 'merged' else SET)
    sub(C, """        if still and self.goal is None and self.mapping in ('PAUSE_REQUESTED', 'STOP_REQUESTED'):
""", """        if (still and self.goal is None and self.mapping in ('PAUSE_REQUESTED', 'STOP_REQUESTED')
                and self._observed_stop_since_request(motion, now)):
""")
    sub(C, """    def save_allowed(self) -> Optional[str]:""", """    def _observed_stop_since_request(self, motion: Dict[str, Any], now: float) -> bool:
        \"\"\"요청 뒤에 **관측한** 정지가 1.0 s 이상인가. 마지막 odometry를 받은 시각까지만 센다(시계만 흘러서는 확인되지 않는다).

        한계: 노드는 측정 시각이 아니라 받은 시각을 쓰므로, 요청 전에 측정되고 늦게 받은 값은 구분하지 못한다.\"\"\"
        age, stationary = motion.get('odom_age_s'), motion.get('stationary_s')
        if not all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in (age, stationary)):
            return False
        last = now - age
        start = max(now - stationary, self.mapping_requested_at)
        return last - start >= 1.0

    def save_allowed(self) -> Optional[str]:""")
if what in ('node', 'merged'):
    sub(N, """    def on_odom(self, m):
        now = time.monotonic()
        self.odom_rx = now
""", """    def on_odom(self, m):
        now = time.monotonic()
        # 수신 공백(1.0 s 초과: 게이트의 odometry 신선도 기준) 동안의 움직임은 알 수 없으므로 정지 시간을 새로 센다.
        if self.odom_rx and now - self.odom_rx > 1.0:
            self.still_since = None
        self.odom_rx = now
""")
if what == 'merged':
    sub(C, """            if op == 'resume' and self.mapping not in ('PAUSED', 'PAUSE_REQUESTED'):
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'NOT_PAUSED'})]
""", """            # RESUME은 정지가 **확인된** PAUSED에서만. PAUSE_REQUESTED는 아직 정지 증거가 없으므로 재개하지 않는다.
            if op == 'resume' and self.mapping != 'PAUSED':
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'NOT_PAUSED'})]
            # 같은 이유로 START도 정지 요청이 확인되기 전에는 받지 않는다(RESUME 금지를 START로 우회하지 못하게).
            if op == 'start' and self.mapping in ('PAUSE_REQUESTED', 'STOP_REQUESTED'):
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'STOP_NOT_CONFIRMED'})]
""")
print('applied', what)
