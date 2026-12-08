"""Nav2 상태의 **실제 수신 writer** 증거를 받는다. C++ 수신부(nav_status_ingest)를 자식으로 띄우고, 그 표준 출력(이 프로세스만 읽는
파이프)의 기록만 믿는다.

왜: rclpy(Humble 3.3.22)는 수신 메시지의 publisher GID를 콜백에 주지 않는다(`_take_subscription`이 메시지만 넘기고, 확장 모듈의 메시지
정보에는 시각뿐). 그래프의 발행자 GID는 '지금 보이는 발행자'일 뿐, 받은 메시지를 보낸 writer의 증거가 아니다. rclcpp의
MessageInfo.publisher_gid는 Humble에 있다(clock_ingest가 같은 방식으로 쓴다).
실패 처리: 미설정·시작 실패·종료·침묵·형식 오류 → 증거 없음(fail-closed). 자동 재시작·그래프 GID 대체는 없다.
한 줄 형식(JSON): {"v":1,"kind":"alive"} 또는
  {"v":1,"kind":"status","writer":"<48 hex>","active":[["<32 hex>",1|2|3],...]}
"""
import collections
import json
import re
import subprocess
import threading
import time

ENV = 'D5_NAV_STATUS_INGEST'       # 수신부 실행 파일 경로. 없으면 증거 없음
ALIVE_MAX_S = 0.5                  # [s] 수신부의 마지막 기록이 이보다 오래되면 채널을 믿지 않는다(수신부는 0.1 s마다 alive)
MAX_LINE = 8192
MAX_ACTIVE = 64
HEX48 = re.compile(r'[0-9a-f]{48}')
HEX32 = re.compile(r'[0-9a-f]{32}')


def parse_line(raw):
    """기록 한 줄. 형식이 조금이라도 다르면 None."""
    if len(raw) > MAX_LINE or not raw.endswith(b'\n'):
        return None
    try:
        d = json.loads(raw)
    except ValueError:
        return None
    if not isinstance(d, dict) or type(d.get('v')) is not int or d['v'] != 1:
        return None
    if d.get('kind') == 'alive':
        return {'kind': 'alive'}
    writer, active = d.get('writer'), d.get('active')
    if d.get('kind') != 'status' or not isinstance(writer, str) or not HEX48.fullmatch(writer) or set(writer) == {'0'}:
        return None
    if not isinstance(active, list) or len(active) > MAX_ACTIVE:
        return None
    for item in active:
        if not (isinstance(item, list) and len(item) == 2 and isinstance(item[0], str) and HEX32.fullmatch(item[0])
                and type(item[1]) is int and item[1] in (1, 2, 3)):
            return None
    return {'kind': 'status', 'writer': writer, 'active': [list(item) for item in active]}


class WriterStatusSource:
    def __init__(self, command, clock=time.monotonic):
        self.clock, self.lock = clock, threading.Lock()
        self.records = collections.deque(maxlen=256)
        self.alive_t, self.fault, self.child = None, None, None
        if not command:
            self.fault = 'NAV_STATUS_INGEST_NOT_CONFIGURED'
            return
        try:
            self.child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)
        except OSError:
            self.fault = 'NAV_STATUS_INGEST_NOT_STARTED'
            return
        threading.Thread(target=self.read, args=(self.child.stdout,), daemon=True).start()

    @staticmethod
    def command_from_env(environ):
        path = environ.get(ENV)
        return [path] if path else None

    def read(self, stream):
        for raw in iter(lambda: stream.readline(MAX_LINE + 1), b''):
            record = parse_line(raw)
            if record is None:
                self.fail('NAV_STATUS_INGEST_BAD_LINE')
                return
            with self.lock:
                self.alive_t = self.clock()
                if record['kind'] == 'status':
                    if len(self.records) == self.records.maxlen:
                        self.fault = self.fault or 'NAV_STATUS_INGEST_BACKLOG'     # 기록을 잃었으면 최신 상태를 안다고 하지 않는다
                    self.records.append(record)
        self.fail('NAV_STATUS_INGEST_ENDED')

    def fail(self, why):
        with self.lock:
            self.fault = self.fault or why

    def drain(self):
        with self.lock:
            out = list(self.records)
            self.records.clear()
        return out

    def healthy(self, now):
        with self.lock:
            return self.fault is None and self.alive_t is not None and 0 <= now - self.alive_t <= ALIVE_MAX_S

    def close(self):
        if self.child is not None and self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.child.kill()
