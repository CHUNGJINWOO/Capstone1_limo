"""[D8 조사] 기존 Registry의 서버 내부 폴더 등록(register_map_bundle_from_dir)으로 체크포인트 파일을 분리 저장할 수 있는지 확인한다.

임시 Registry를 만들고 기록된 체크포인트(합성 센서, 실제 slam_toolbox 출력)를 읽기 전용으로 등록한 뒤 저장 바이트를 대조한다.
HTTP·ROS·네트워크를 쓰지 않으며 원본과 운영 DB는 바꾸지 않는다.
사용: python3 -s -B tools/probe_dir_import.py <fleet_control 폴더> <체크포인트 폴더>
"""
import base64
import hashlib
import json
import os
import sys
import tempfile
import time
import tracemalloc
from pathlib import Path

fc, ckpt = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
sys.path.insert(0, str(fc / 'server'))
from fleet_server.map_registry import MapRegistry  # noqa: E402

NAMES = {'map.yaml': 'map.yaml', 'map.pgm': 'map.pgm', 'graph.posegraph': 'map.posegraph', 'graph.data': 'map.posegraph.data'}
sha = lambda b: hashlib.sha256(b).hexdigest()
source = {n: (ckpt / n).read_bytes() for n in NAMES}
manifest = json.loads((ckpt / 'manifest.json').read_text())

with tempfile.TemporaryDirectory() as tmp:
    reg = MapRegistry(os.path.join(tmp, 'registry.db'), os.path.join(tmp, 'map_store'))
    reg.create_facility('probe_fac', 'probe', actor='probe'); reg.create_building('probe_bld', 'probe_fac', 'probe', actor='probe')
    reg.create_floor('probe_f1', 'probe_bld', 'L1', actor='probe')
    tracemalloc.start()
    started = time.perf_counter()
    result = reg.register_map_bundle_from_dir(
        floor_id='probe_f1', label='probe_ckpt', bundle_dir=str(ckpt), pgm_filename='map.pgm',
        posegraph_filename='graph.posegraph', posegraph_data_filename='graph.data', source_mode='SLAM_SAVED_BUNDLE',
        verification_evidence={'method': 'dir_import_probe', 'checkpoint_manifest_sha256': sha((ckpt / 'manifest.json').read_bytes()),
                               'consistency': manifest.get('consistency'), 'restore_policy': manifest.get('restore_policy')},
        expected_checksums={k: sha(source[n]) for k, n in (('yaml_sha256', 'map.yaml'), ('pgm_sha256', 'map.pgm'),
                                                          ('posegraph_sha256', 'graph.posegraph'), ('posegraph_data_sha256', 'graph.data'))},
        actor='probe', actor_role='admin')
    elapsed = time.perf_counter() - started
    peak = tracemalloc.get_traced_memory()[1]
    version = result['map_version']
    mvid = version['map_version_id']
    same = {n: sha(reg.read_bundle_file(mvid, stored)) == sha(source[n]) for n, stored in NAMES.items()}
    integrity = reg.verify_bundle_integrity(mvid)
    raw = sum(len(b) for b in source.values())
    body = sum(len(base64.b64encode(b)) for b in source.values())
    print(json.dumps({'raw_bytes': raw, 'json_base64_bytes': body, 'http_limit_bytes': reg.max_http_write_bytes,
                      'status': version['verification_status'], 'stored_equals_source': same, 'integrity_ok': integrity.get('ok'),
                      'seconds': round(elapsed, 3), 'python_peak_bytes': peak}, indent=1))
    reg.close() if hasattr(reg, 'close') else None
    sys.exit(0 if all(same.values()) and integrity.get('ok') and version['verification_status'] == 'UNVERIFIED' else 1)
