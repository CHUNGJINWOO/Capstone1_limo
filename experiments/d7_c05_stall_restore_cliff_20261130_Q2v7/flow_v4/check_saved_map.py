#!/usr/bin/env python3
"""저장 지도 파일 점검(2026-11-30 Claude-05, 읽기만): PGM·YAML 구조와 칸 수, 웹 지도 저장소의 실제 검증기로 UNVERIFIED 등록이
되는 형식인지를 **임시 저장소**(인자로 준 빈 폴더)에서 확인한다. 서버·ROS·지도 불러오기 없음. 지도 정확도 판정이 아니다.
사용: check_saved_map.py <V4 candidate> <maps 폴더> <이름(확장자 없음)> <빈 임시 폴더>
"""
import hashlib
import json
import sys
from pathlib import Path


def main(argv):
    candidate, maps, name, tmp = Path(argv[1]), Path(argv[2]), argv[3], Path(argv[4])
    sys.path.insert(0, str(candidate / 'fleet_control/server'))
    from fleet_server import map_registry as mr
    yml, pgm = (maps / (name + '.yaml')).read_bytes(), (maps / (name + '.pgm')).read_bytes()
    out = {'files': {name + '.yaml': [len(yml), hashlib.sha256(yml).hexdigest()],
                     name + '.pgm': [len(pgm), hashlib.sha256(pgm).hexdigest()]}}
    info = mr.parse_pgm_p5(pgm)
    px = info['pixel_bytes']
    cells = {'occupied_0': px.count(b'\x00'), 'unknown_205': px.count(bytes([205])), 'free_254': px.count(bytes([254]))}
    out['pgm'] = {'width': info.get('width'), 'height': info.get('height'), 'pixels': len(px), 'cells': cells,
                  'only_trinary': sum(cells.values()) == len(px),
                  'size_matches': len(px) == info.get('width', 0) * info.get('height', 0)}
    # 저장 YAML은 image 이름이 d5_final_map.pgm이다. 저장소는 map.pgm 이름을 쓰므로 사본의 image 줄만 바꿔 등록해 본다(원본 불변).
    renamed = yml.replace(('image: %s.pgm' % name).encode(), b'image: map.pgm')
    out['yaml_image_line_renamed_for_registry'] = renamed != yml
    reg = mr.MapRegistry(str(tmp / 'registry.db'), str(tmp / 'bundles_root'))
    reg.create_facility('f-check', 'check')
    reg.create_building('b-check', 'f-check', 'check')
    reg.create_floor('floor-check', 'b-check', 'L1')
    res = reg.register_map_bundle(floor_id='floor-check', label='m3-final-check', yaml_bytes=renamed, pgm_bytes=pgm,
                                  verification_status='UNVERIFIED', frame_id='map')
    version = res.get('map_version', res)
    vid = version.get('map_version_id')
    check = reg.verify_bundle_integrity(vid)
    out['registry'] = {'created': res.get('created'), 'verification_status': version.get('verification_status'),
                       'resolution': version.get('resolution'), 'origin': [version.get(k) for k in ('origin_x', 'origin_y', 'origin_yaw')],
                       'integrity': {k: check.get(k) for k in ('ok', 'valid', 'status') if k in check}}
    out['unknown_threshold_issue'] = mr.unknown_threshold_issue(
        {'free_thresh': 0.196, 'occupied_thresh': 0.65, 'negate': 0} if b'free_thresh: 0.196' in yml else {}, info) \
        if b'free_thresh: 0.196' in yml else 'FREE_THRESH_NOT_0.196'
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
