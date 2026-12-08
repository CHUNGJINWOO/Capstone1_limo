"""[D18] Claude-05의 통합 지도 예시를 새 임시 Registry에 등록해 보는 점검. 원본 파일은 읽기만 한다. ROS·서버·실차 없음.

사용: check_derived_example.py <트리 candidate> <원본 yaml> <통합 폴더(map.yaml, map.pgm, provenance.json)>
(실행할 때마다 /tmp에 새 임시 폴더를 만든다. 격리 namespace의 tmpfs /tmp에서 돌린다.)
"""
import hashlib
import json
import re
import sys
import tempfile
from pathlib import Path

cand, original, merged = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve()
sys.path.insert(0, str(cand / 'fleet_control/server'))
from fleet_server.map_registry import MapRegistry   # noqa: E402

sha = lambda b: hashlib.sha256(b).hexdigest()
o_yaml, o_pgm = original.read_bytes(), original.with_suffix('.pgm').read_bytes()
m_yaml, m_pgm = (merged / 'map.yaml').read_bytes(), (merged / 'map.pgm').read_bytes()
prov = json.loads((merged / 'provenance.json').read_text())
checks = {
    'original_files_match_provenance': (sha(o_yaml), sha(o_pgm)) == (prov['original']['yaml_sha256'], prov['original']['pgm_sha256']),
    'merged_files_match_provenance': (sha(m_yaml), sha(m_pgm)) == (prov['merged_yaml_sha256'], prov['merged_pgm_sha256']),
}
tmp = Path(tempfile.mkdtemp())
reg = MapRegistry(str(tmp / 'r.db'), str(tmp / 'store'))
reg.create_facility('f', 'F', actor='t'); reg.create_building('b', 'f', 'B', actor='t'); reg.create_floor('fl', 'b', 'L1', actor='t')
# 원본은 분산 SAVE 등록과 같이 image 줄만 map.pgm으로 바꾼다.
normalized = re.sub(rb'(?m)^image:.*$', b'image: map.pgm', o_yaml, count=1)
source = reg.register_map_bundle(floor_id='fl', label='original', yaml_bytes=normalized, pgm_bytes=o_pgm,
                                 source_mode='SLAM_SAVED_BUNDLE', actor='t', actor_role='admin')['map_version']['map_version_id']
mv = reg.register_map_bundle(floor_id='fl', label='merged_dm', yaml_bytes=m_yaml, pgm_bytes=m_pgm, actor='t', actor_role='admin',
                             verification_evidence={'method': 'check', 'derivation': {'kind': 'lidar_depth_merge',
                                                                                      'source_map_version_id': source}})['map_version']
got = mv['verification_evidence']['derivation']
checks['server_accepts_merged'] = True
checks['added_cells_equal_provenance'] = (got['added_occupied_from_free'], got['added_occupied_from_unknown']) == (
    prov['counts']['added_from_free'], prov['counts']['added_from_unknown'])
print(json.dumps({'checks': checks, 'server_counts': [got['added_occupied_from_free'], got['added_occupied_from_unknown']],
                  'size': [mv['width'], mv['height']], 'source': source, 'merged': mv['map_version_id']}, ensure_ascii=False))
reg.close()
sys.exit(0 if all(checks.values()) else 1)
