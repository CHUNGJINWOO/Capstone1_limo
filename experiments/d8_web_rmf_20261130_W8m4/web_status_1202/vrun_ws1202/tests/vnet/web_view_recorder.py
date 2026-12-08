"""[Claude-04] 시나리오 중 웹 API(/robots)의 표시 값을 0.5 s마다 적는 관찰 도구. 판정·명령 없음(GET만)."""
import json
import threading
import time


def start(f, out):
    stop = threading.Event()

    def loop():
        with open(out + '/web_views.jsonl', 'a') as w:
            while not stop.wait(0.5):
                try:
                    st, body = f.api('GET', '/robots', 'admin')
                    for r in (body.get('robots') if isinstance(body, dict) else body) or []:
                        d = r.get('distributed') or {}
                        w.write(json.dumps({'t': time.time(), 'robot': r.get('robot_id'), 'http': st, 'online': r.get('online'),
                                            'view': {k: d.get(k) for k in ('edge', 'central', 'clock_gate', 'edge_link', 'goal_gate', 'sensors', 'motion_allowed',
                                                                           'drive_authority', 'block_reasons', 'safety_profile', 'operating_authority')}}) + '\n')
                    w.flush()
                except Exception as error:                 # 서버가 내려간 구간도 기록한다
                    w.write(json.dumps({'t': time.time(), 'error': type(error).__name__}) + '\n'); w.flush()

    t = threading.Thread(target=loop, daemon=True)
    t.start()

    def close():
        stop.set(); t.join(5)
    return close
