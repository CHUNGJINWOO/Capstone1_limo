"""[Claude-06 12-04] 보호 모드 limo_base의 /limo_base/state(5 Hz) 감시. ROS 비의존.

값: 'OK' | 'MCU_NOT_READY' | 'INHIBITED <사유>'. 부팅 ID·stamp가 없어 수신 시각으로만 신선도를 판단한다.
한 번도 못 받았으면 UNKNOWN(None)이며 정상으로 보지 않는다(이 알림이 없는 옛 드라이버).
epoch는 '정상 → 비정상(값 또는 끊김)'이 일어날 때마다 +1: 그 전에 화면에 보였던 확인 요청을 무효로 한다.
"""
STALE_S = 1.5


class UartWatch:
    def __init__(self):
        self.at = None
        self.text = None
        self.was_ok = None
        self.epoch = 0

    def _mark(self, ok):
        if self.was_ok is True and not ok:
            self.epoch += 1
        self.was_ok = ok

    def feed(self, now, text):
        if self.at is not None and now - self.at > STALE_S:
            self._mark(False)                          # 사이에 아무도 보지 않았어도 끊김은 센다
        self.at, self.text = now, str(text)[:120]
        self._mark(self.text == 'OK')

    def view(self, now):
        if self.at is None:
            return {'seen': False, 'state': None, 'age_s': None, 'ok': None, 'epoch': self.epoch}
        age = now - self.at
        ok = self.text == 'OK' and 0 <= age <= STALE_S
        if not ok:
            self._mark(False)
        return {'seen': True, 'state': self.text, 'age_s': round(age, 2), 'ok': ok, 'epoch': self.epoch}
