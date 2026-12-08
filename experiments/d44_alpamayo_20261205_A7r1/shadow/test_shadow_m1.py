"""[d44 shadow M1] 가짜 입력 시험(노트북 CPU, 모델·GPU·LIMO·ROS 없음).

실제 d31 녹화기를 --fake 로 돌려 같은 파일 형식을 만들고, 127.0.0.1 의 가짜 웹 서버(포트 자동)를 쓴다.
사용: nice -n 10 /usr/bin/python3 -B test_shadow_m1.py <local_data 아래의 새 작업 폴더>
"""
import json
import math
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RECORDER = ROOT / 'experiments/d31_final_integration_20261204_F1n0/record/limo_cam_record.py'
sys.path.insert(0, str(HERE))
import shadow_m1 as S  # noqa: E402

TOKEN = 'test-token-not-secret-7f3a'


class Fake:
    mode, started, methods = 'move', time.time(), []


def robot():
    t = time.time() - Fake.started
    x, yaw = 0.14 * t, 0.0
    if Fake.mode == 'still':
        x = 0.0
    if Fake.mode == 'jump' and t > 5:
        x += 3.0
    safety = {'state': 'NORMAL', 'latched': False, 'reason': ''}
    if Fake.mode == 'latch' and t > 3:
        safety = {'state': 'LATCHED', 'latched': True, 'reason': 'test latch'}
    state = {'pose': {'status': 'OK', 'x': x, 'y': 0.0, 'yaw_rad': yaw, 'age_s': 0.02}, 'onboard': {'safety': safety},
             'depth_camera': {'status': 'OK'}, 'battery': {'control_mode': 1}, 'map_epoch': 1, 'localization_epoch': 1}
    if Fake.mode == 'unknown':
        del state['onboard']
    return {'online': not (Fake.mode == 'offline' and t > 3), 'state': state, 'state_age_s': 0.0}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        Fake.methods.append('GET')
        if self.headers.get('Authorization') != 'Bearer ' + TOKEN:
            self.send_response(401)
            self.end_headers()
            return
        if Fake.mode == 'slow' and time.time() - Fake.started > 3:
            time.sleep(1.3)
        body = json.dumps({'robots': [robot()]}).encode()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        Fake.methods.append('POST')


results = []


def check(name, ok, detail=''):
    results.append({'name': name, 'pass': bool(ok), 'detail': str(detail)[:300]})
    print('PASS' if ok else 'FAIL', name, detail if not ok else '', flush=True)


def records(out):
    return [json.loads(x) for x in (out / 'records.jsonl').read_text().splitlines()]


def recorder(work, name):
    jpg = work / 'fake.jpg'
    if not jpg.exists():
        jpg.write_bytes(b'\xff\xd8' + os.urandom(60000).replace(b'\xff', b'\x00') + b'\xff\xd9')
    out = work / name
    p = subprocess.Popen([sys.executable, '-I', '-B', str(RECORDER), str(out), '--fake', str(jpg), '--fps', '15', '--max-min', '2',
                          '--segment-min', '0.1', '--min-free-gb', '1'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(4)
    return p, out


def run(work, name, port, rec, mode, extra=(), kill_recorder_after=None, proc=None):
    Fake.mode, Fake.started = mode, time.time()
    out = work / ('out_' + name)
    if kill_recorder_after:
        threading.Timer(kill_recorder_after, proc.terminate).start()
    argv = ['--config', str(work / 'config.json'), '--out', str(out), '--port', str(port), '--token-file', str(work / 'viewer.token'),
            '--local-rec', str(rec), '--model', 'fake', '--min-mem-gib', '2'] + list(extra)
    rc = S.main(argv)
    rows = records(out)
    return rc, rows, rows[-1]['reason'], out


def refused(argv, env=None):
    try:
        S.main(argv)
    except S.Refuse as exc:
        return str(exc)
    return None


def main(work):
    work = Path(work).resolve()
    work.mkdir(parents=True, exist_ok=False)
    (work / 'viewer.token').write_text(TOKEN)
    (work / 'config.json').write_text(json.dumps({'goal': 'Walk forward.', 'seeds': [0]}))
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    port = server.server_address[1]

    # 1. 정상: 움직이는 pose, segment 6 s 마다 교체
    p, rec = recorder(work, 'rec_a')
    rc, rows, reason, out = run(work, 'move', port, rec, 'move', ['--max-s', '16', '--every', '0'])
    frames = [r for r in rows if r['kind'] == 'frame']
    infers = [r for r in rows if r['kind'] == 'infer']
    steps = max((r['steps'] for r in frames), default=0)
    check('normal ends by max_s', rc == 0 and reason == 'max_s', (rc, reason))
    # 녹화기의 2 s flush 때문에 16 s 에 새 프레임은 약 8장(첫 시험의 12장 기대는 틀렸음)
    check('frames received across segment rotation', len(frames) >= 7 and len({r['name'][:6] for r in frames}) >= 2, [r['name'] for r in frames][:20])
    check('no fetch errors', not [r for r in rows if r['kind'] == 'fetch_error'], [r for r in rows if r['kind'] == 'fetch_error'][:3])
    ages = [r['age_s'] for r in frames]
    check('frame age within 3 s', ages and max(ages) <= 3.0, ages)
    check('steps follow distance (0.14 m/s, 0.25 m step)', 6 <= steps <= 10, steps)
    official = S.official_history_indices()
    check('history indices are official, at most 8, current frame last',
          infers and all(r['frame_indices'] == official(r['frame_indices'][-1]) and len(r['frames']) == len(r['frame_indices']) <= 8 for r in infers))
    check('saved JPEG equals source bytes', all((out / 'frames' / r['name']).read_bytes() == (work / 'fake.jpg').read_bytes() for r in frames))
    check('only GET requests', set(Fake.methods) == {'GET'}, set(Fake.methods))
    check('token not written', TOKEN not in (out / 'records.jsonl').read_text())
    ages_o = [r['frame_age_at_output_s'] for r in infers]
    print('   frame age at output: min %.2f max %.2f s' % (min(ages_o), max(ages_o)))

    # 2. 정지 pose: 단계 1개, 주기 재추론
    rc, rows, reason, _ = run(work, 'still', port, rec, 'still', ['--max-s', '9', '--every', '3'])
    inf = [r for r in rows if r['kind'] == 'infer']
    check('stationary: one step, periodic re-inference', reason == 'max_s' and 2 <= len(inf) <= 4 and all(r['frame_indices'] == [0] for r in inf), (reason, len(inf)))
    # 3~6. 중단 조건
    for mode, expect in (('latch', 'safety_latched'), ('offline', 'robot_offline'), ('slow', 'web_slow'), ('unknown', 'not_started')):
        rc, rows, reason, _ = run(work, mode, port, rec, mode, ['--max-s', '20'])
        check('abort on ' + mode, rc != 0 and reason.startswith(expect), (rc, reason))
        if mode == 'unknown':
            check('unknown safety: no model, no inference', not [r for r in rows if r['kind'] in ('policy', 'infer')])
    # 7. pose 도약 → 이력 초기화
    rc, rows, reason, _ = run(work, 'jump', port, rec, 'jump', ['--max-s', '11', '--every', '0'])
    seq = [r['steps'] for r in rows if r['kind'] == 'frame']
    check('pose jump resets history', any(r['kind'] == 'event' and r['event'] == 'pose_jump' for r in rows) and any(b < a for a, b in zip(seq, seq[1:])), seq)
    # 8. 녹화기 중단 → 오래된 프레임으로 추론하지 않고 종료
    rc, rows, reason, _ = run(work, 'recstop', port, rec, 'move', ['--max-s', '40', '--stale-s', '3', '--stale-abort-s', '8'], kill_recorder_after=4, proc=p)
    stop_t = next(r['t'] for r in rows if r['kind'] == 'meta') + 4
    late = [r for r in rows if r['kind'] == 'infer' and r['t'] > stop_t + 5]
    check('stale source aborts, no late inference', reason.startswith('no_fresh_frame') and not late, (reason, len(late)))
    p.wait(timeout=10)

    # 9. 원격 읽기 스크립트: 쓰는 중인 행, 빈 새 segment, 잘린 JPEG
    d = work / 'rec_b'
    d.mkdir()
    one = (work / 'fake.jpg').read_bytes()
    n = len(one)
    (d / 'seg001.mjpeg').write_bytes(one * 3)
    head = 'frame,wall_epoch,monotonic,offset,bytes\r\n'
    full = ''.join('%d,%d.0,1.0,%d,%d\r\n' % (i + 1, 100 + i, i * n, n) for i in range(3))
    (d / 'seg001.frames.csv').write_text(head + full + '4,103.0,1.0,%d,6' % (3 * n), newline='')
    command = ['bash', '-c', S.REMOTE.replace('"$HOME_REC"', "'%s'" % d)]
    f = S.fetch_frame(command, 4)
    check('partial last row skipped', f['frame'] in (2, 3) and f['jpeg'] == one, f['frame'])
    (d / 'seg002.mjpeg').write_bytes(b'')
    (d / 'seg002.frames.csv').write_text(head, newline='')
    f = S.fetch_frame(command, 4)
    check('empty new segment falls back', f['seg'] == 'seg001', f['seg'])
    (d / 'seg001.mjpeg').write_bytes(one + one[: n // 2])
    try:
        S.fetch_frame(command, 4)
        check('truncated JPEG rejected', False)
    except ValueError as exc:
        check('truncated JPEG rejected', True, exc)
    try:
        S.fetch_frame(['bash', '-c', S.REMOTE.replace('"$HOME_REC"', "'%s'" % (work / 'nope'))], 4)
        check('missing folder rejected', False)
    except ValueError:
        check('missing folder rejected', True)

    # 10. 승인 문
    base = ['--config', str(work / 'config.json'), '--port', str(port), '--token-file', str(work / 'viewer.token')]
    os.environ.pop('ROBOT_OK', None)
    os.environ.pop('GPU_OK', None)
    why = refused(base + ['--out', str(work / 'x1'), '--ssh', 'nobody@invalid', '--rec-name', 'a', '--clock-offset', '0', '--model', 'fake'])
    check('ssh refused without ROBOT_OK', why and 'ROBOT_OK' in why and not (work / 'x1').exists(), why)
    why = refused(base + ['--out', '/tmp/d44shadow_outside', '--local-rec', str(rec), '--model', 'fake'])
    check('output outside local_data refused', why and 'local_data' in why and not Path('/tmp/d44shadow_outside').exists(), why)
    Fake.mode, Fake.started = 'move', time.time()
    why = refused(base + ['--out', str(work / 'x2'), '--local-rec', str(rec), '--model', 'b0', '--min-mem-gib', '2'])
    check('real model refused without GPU_OK, nothing created', why and 'GPU_OK' in why and not (work / 'x2').exists(), why)
    check('torch and model package never imported', 'torch' not in sys.modules and 'alpamayo2_edge_robotics' not in sys.modules)

    server.shutdown()
    passed = sum(r['pass'] for r in results)
    (work / 'result.json').write_text(json.dumps({'passed': passed, 'total': len(results), 'checks': results}, ensure_ascii=False, indent=1))
    print('%d/%d' % (passed, len(results)))
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
