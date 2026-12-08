"""[d44 shadow M1 예행] 실제 B0 모델 + 가짜 녹화기·가짜 웹(127.0.0.1)로 실시간 경로의 지연·자원을 노트북에서 잰다.

LIMO·SSH·ROS 없음. 카메라 영상은 12-05 녹화의 JPEG 한 장을 반복하므로 모델 출력 품질은 보지 않는다.
test_shadow_m1 의 가짜 웹(0.14 m/s 직진 pose)을 그대로 쓴다.
사용: scripts/env.sh 뒤 HF_HUB_OFFLINE=1 GPU_OK=1 venv python rehearse_b0.py <local_data 새 폴더> <jpg> [초]
"""
import json
import shutil
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import test_shadow_m1 as T


def main(work, jpg, seconds='70'):
    work = Path(work).resolve()
    work.mkdir(parents=True, exist_ok=False)
    shutil.copy(jpg, work / 'fake.jpg')
    (work / 'viewer.token').write_text(T.TOKEN)
    (work / 'config.json').write_text(json.dumps({'goal': 'Walk forward through the room and avoid the tables and chairs.', 'seeds': [0]}))
    server = ThreadingHTTPServer(('127.0.0.1', 0), T.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    proc, rec = T.recorder(work, 'rec')
    try:
        T.Fake.mode, T.Fake.started = 'move', T.time.time()
        out = work / 'out'
        rc = T.S.main(['--config', str(work / 'config.json'), '--out', str(out), '--port', str(server.server_address[1]),
                       '--token-file', str(work / 'viewer.token'), '--local-rec', str(rec), '--model', 'b0',
                       '--max-s', seconds, '--web-slow-s', '1.0'])
    finally:
        proc.terminate()
        proc.wait(timeout=10)
    rows = [json.loads(x) for x in (out / 'records.jsonl').read_text().splitlines()]
    infer = [r for r in rows if r['kind'] == 'infer']
    res = [r for r in rows if r['kind'] == 'resources']
    q = lambda v: {'n': len(v), 'median': sorted(v)[len(v) // 2], 'max': max(v)} if v else None
    key = next((k for k in ('took_s', 'infer_s') if infer and k in infer[0]), None)
    print(json.dumps({'rc': rc, 'end': rows[-1].get('reason'), 'infer_s': q([r[key] for r in infer]) if key else sorted(infer[0]) if infer else None,
                      'frame_age_at_output_s': q([r['frame_age_at_output_s'] for r in infer]),
                      'mem_available_min_gib': min((r['mem_available_gib'] for r in res), default=None),
                      'gpu_mem_max_mib': max((r.get('gpu_mem_mib', 0) for r in res), default=None),
                      'gpu_temp_max_c': max((r.get('gpu_temp_c', 0) for r in res), default=None)}))


if __name__ == '__main__':
    main(*sys.argv[1:])
