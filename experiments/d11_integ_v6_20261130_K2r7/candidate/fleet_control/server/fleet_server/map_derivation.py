"""[D18 S1] 파생(통합) 저장 지도: SLAM 원본에 Depth 장애물을 더한 **표시용** 지도 버전.

학습 주석
  - 원본과 통합본은 Registry의 서로 다른 버전이다. 원본은 바꾸지 않는다. 주행(AMCL·static layer)과 목적지는 원본을 쓴다.
  - 서버는 등록할 때 직접 대조한다: 같은 층·같은 격자(크기·해상도·원점·좌표계), 칸은 **점유로만** 바뀜.
    점유→자유/미지, 미지→자유, 자유→미지가 하나라도 있으면 거부한다(못 본 곳이 빈 곳이 되지 않게).
  - 증거에 남는 값은 서버가 계산한 것이다. 호출자는 종류(kind)와 원본 버전 ID만 말한다.
  - 파생 정보는 등록 기록(map_verification_history의 첫 줄, 추가만 되는 표)에서 읽는다. 검증 상태를 바꿔도 남는다.
  - sensors의 'depth'는 올린 쪽의 선언이다. 서버는 추가된 칸이 실제 Depth 관측인지는 알 수 없다.
"""
import json
import math
from collections import Counter

KIND = 'lidar_depth_merge'
PIXELS = frozenset({0, 205, 254, 255})        # trinary 저장 지도의 값. 다른 값은 ROS 해석과 Registry 해석이 갈릴 수 있다.


def derivation_of(reg, map_version_id):
    """등록할 때 서버가 확인한 파생 정보(dict) 또는 None."""
    row = reg.one("SELECT evidence_json FROM map_verification_history WHERE map_version_id=? AND from_status='NONE' ORDER BY ts LIMIT 1",
                  (map_version_id,))
    try:
        found = json.loads(row['evidence_json']).get('derivation') if row else None
    except (ValueError, AttributeError):
        return None
    if isinstance(found, dict) and found.get('kind') == KIND and isinstance(found.get('source_map_version_id'), str):
        return found
    return None


def derived_evidence(reg, floor_id, evidence, yaml_bytes, pgm_bytes, has_posegraph, frame_id=None):
    """evidence['derivation'] 요청을 원본과 대조해, 서버가 계산한 값으로 바꾼 증거를 돌려준다. 어긋나면 예외."""
    from .map_registry import (CANON_FREE, CANON_OCCUPIED, CANON_UNKNOWN, ConflictError, NotFoundError, PolicyError, ValidationError,
                               parse_pgm_p5, parse_ros_map_yaml, unknown_threshold_issue)
    asked = evidence.get('derivation')
    if not isinstance(asked, dict) or set(asked) != {'kind', 'source_map_version_id'} or asked['kind'] != KIND \
            or not isinstance(asked['source_map_version_id'], str):
        raise ValidationError('derivation must be {"kind": "%s", "source_map_version_id": <id>}' % KIND)
    if has_posegraph:
        raise PolicyError('a merged map cannot carry a pose graph (the graph belongs to the original SLAM map)')
    source_id = asked['source_map_version_id']
    source = reg.one('SELECT * FROM map_versions WHERE map_version_id=?', (source_id,))
    if source is None:
        raise NotFoundError('source map version not found', {'source_map_version_id': source_id})
    if source['floor_id'] != floor_id:
        raise ConflictError('source map belongs to a different floor', {'source_floor_id': source['floor_id'], 'floor_id': floor_id})
    quarantine = reg.one('SELECT status FROM map_quarantines WHERE map_version_id=?', (source_id,))
    if source['verification_status'] not in ('UNVERIFIED', 'VERIFIED') or (quarantine and quarantine['status'] == 'ACTIVE'):
        raise PolicyError('source map is rejected, revoked or quarantined')
    if derivation_of(reg, source_id) is not None:
        raise PolicyError('source map is itself a merged map; use the original SLAM map')
    old_meta = parse_ros_map_yaml(reg.read_bundle_file(source_id, 'map.yaml'), expected_image_name='map.pgm')   # 해시 확인 후 읽는다
    old = parse_pgm_p5(reg.read_bundle_file(source_id, 'map.pgm'))
    new_meta, new = parse_ros_map_yaml(yaml_bytes, expected_image_name='map.pgm'), parse_pgm_p5(pgm_bytes)

    differences = []
    if (new['width'], new['height']) != (old['width'], old['height']):
        differences.append('size')
    if not math.isclose(new_meta['resolution'], old_meta['resolution'], rel_tol=1e-9):
        differences.append('resolution')
    if any(abs(new_meta[k] - old_meta[k]) > 1e-6 for k in ('origin_x', 'origin_y', 'origin_yaw')):
        differences.append('origin')
    if str(frame_id or new_meta.get('frame_id') or 'map') != str(source['frame_id'] or 'map'):
        differences.append('frame_id')
    if differences:
        raise PolicyError('merged map must use the same grid as the source', {'code': 'derived_grid_mismatch', 'differs': differences})
    if new_meta['negate'] or old_meta['negate'] or unknown_threshold_issue(new_meta, new) is not None \
            or set(new['pixel_bytes']) - PIXELS or set(old['pixel_bytes']) - PIXELS:
        raise PolicyError('merged and source maps must be trinary (negate 0, pixels 0/205/254, unknown not read as free)',
                          {'code': 'derived_format'})
    changed = Counter(zip(old['canonical_bytes'], new['canonical_bytes']))
    refused = {name: changed[pair] for name, pair in (
        ('occupied_to_free', (CANON_OCCUPIED, CANON_FREE)), ('occupied_to_unknown', (CANON_OCCUPIED, CANON_UNKNOWN)),
        ('unknown_to_free', (CANON_UNKNOWN, CANON_FREE)), ('free_to_unknown', (CANON_FREE, CANON_UNKNOWN))) if changed[pair]}
    if refused:
        raise PolicyError('merged map may only turn cells into occupied', {'code': 'derived_cells_refused', 'cells': refused})
    checked = {'kind': KIND, 'source_map_version_id': source_id, 'source_content_sha256': source['content_sha256'],
               'added_occupied_from_free': changed[(CANON_FREE, CANON_OCCUPIED)],
               'added_occupied_from_unknown': changed[(CANON_UNKNOWN, CANON_OCCUPIED)],
               'server_check': 'same grid as source; cells only changed to occupied', 'use': 'display only; drive on the source map'}
    sensors = dict(evidence.get('sensors') or {}, slam_raster={'lidar': True, 'depth': True}, declared_by_uploader=True)
    return dict(evidence, derivation=checked, sensors=sensors)
