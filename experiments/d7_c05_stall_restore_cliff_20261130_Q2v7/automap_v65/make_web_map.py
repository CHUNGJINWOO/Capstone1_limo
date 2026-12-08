#!/usr/bin/env python3
"""[Claude-05 2026-11-30] Gazebo 맵핑 실행에서 저장한 지도를 웹 관제에 올릴 묶음으로 만든다(ROS·네트워크 없음).

[만드는 것] <출력 폴더>/map.pgm · map.yaml(image: map.pgm으로 고친 사본, 그 밖의 값은 원본 그대로) · preview.png(사람 확인용) ·
  provenance.json(출처·실행 ID·원본/사본 SHA-256·크기·해상도·원점·**시뮬 지도 표시**·실행 판정).
[원칙] 원본 실행 폴더는 읽기만 한다. 기존 출력 폴더를 덮어쓰지 않는다. 시뮬 지도를 실차 지도로 보이게 하지 않는다.
[좌표·단위] map 좌표 [m], 해상도 [m/칸]. PGM 값: 자유 254, 점유 0, 미탐색 205(trinary).
사용: python3 -B make_web_map.py <실행 폴더> <새 출력 폴더>
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def pose_error(run: Path):
    """맵핑 중 게이트가 본 map 자세(SLAM)와 Gazebo 참값의 위치 차이 [m]: 최대·95%·마지막. 크면 지도 형상이 어긋난 것이다."""
    gt = np.array([[float(v) for v in l.split(',')[:3]] for l in (run / 'gt.csv').read_text().split()])
    errors = []
    for line in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(line)
        p = ((d.get('data') or {}).get('localization') or {}).get('pose') if d.get('topic') == 'gate' else None
        if p:
            k = min(int(np.searchsorted(gt[:, 0], d['t'])), len(gt) - 1)
            errors.append(float(np.hypot(p[0] - gt[k, 1], p[1] - gt[k, 2])))
    if not errors:
        return None
    return {'max_m': round(max(errors), 3), 'p95_m': round(float(np.percentile(errors, 95)), 3), 'end_m': round(errors[-1], 3),
            'samples': len(errors), 'note': 'Gazebo 참값 대비 SLAM 자세. 지도 형상 정확도의 간접 지표(격자 대조가 아니다)'}


def main() -> int:
    run, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    src_yaml = run / 'maps' / 'd5_final_map.yaml'
    if not src_yaml.is_file():
        print('WEB_MAP_FAIL 저장 지도 없음: %s' % src_yaml)
        return 1
    meta = yaml.safe_load(src_yaml.read_text())
    src_pgm = Path(meta['image'])
    src_pgm = src_pgm if src_pgm.is_absolute() else src_yaml.parent / src_pgm
    if out.exists():
        print('WEB_MAP_FAIL 이미 있음(덮어쓰지 않는다): %s' % out)
        return 1
    result = json.loads((run / 'result_automap.json').read_text())
    summary = json.loads((run / 'automap_summary.json').read_text())
    failed = [c['name'] for c in result['checks'] if c['status'] != 'PASS']
    save_ok = all(c['status'] == 'PASS' for c in result['checks'] if c['name'] in ('gate_save_ok', 'final_pause_stationary'))
    if not save_ok:
        print('WEB_MAP_FAIL 저장 점검이 통과가 아님: %s' % failed)
        return 1
    if float(meta.get('free_thresh', 1)) > 50 / 255:
        print('WEB_MAP_FAIL free_thresh %r: 미탐색이 자유 공간으로 읽힌다' % meta.get('free_thresh'))
        return 1
    out.mkdir(parents=True)
    (out / 'map.pgm').write_bytes(src_pgm.read_bytes())
    meta_out = dict(meta, image='map.pgm')
    (out / 'map.yaml').write_text(yaml.safe_dump(meta_out, sort_keys=False, default_flow_style=None))
    pixels = np.asarray(Image.open(out / 'map.pgm').convert('L')).copy()
    Image.fromarray(pixels).resize((pixels.shape[1] * 3, pixels.shape[0] * 3), Image.NEAREST).save(out / 'preview.png')
    res = float(meta['resolution'])
    provenance = {
        'source': 'GAZEBO_SIMULATION', 'real_site': False,
        'note': '시뮬레이션(Ignition office world) 지도. 실차 지도가 아니며 실측·현장 승인 근거로 쓰지 않는다.',
        'run_id': run.name, 'run_dir': str(run), 'baseline': 'd15 v6_source_65 (사본 automap_v65)',
        'world': 'experiments/office_limo_sim_20261113/office_limo.world', 'spawn_world_xyyaw': [10.09, -6.98, 0.0],
        'map_frame_origin': '맵핑 시작 때 로봇 스폰 위치 = map (0,0,0)',
        'resolution_m': res, 'width': int(pixels.shape[1]), 'height': int(pixels.shape[0]), 'origin': meta['origin'],
        'size_m': [round(pixels.shape[1] * res, 2), round(pixels.shape[0] * res, 2)],
        'cells': {'free': int((pixels == 254).sum()), 'occupied': int((pixels == 0).sum()), 'unknown': int((pixels == 205).sum())},
        'sha256': {'map.pgm': sha(out / 'map.pgm'), 'map.yaml': sha(out / 'map.yaml'), 'source_pgm': sha(src_pgm),
                   'source_yaml': sha(src_yaml)},
        'run_checks': result['summary'], 'failed_checks': failed, 'slam_pose_error': pose_error(run),
        'mapping': {k: summary.get(k) for k in ('mapping_seconds', 'gt_distance_m', 'frontier_succeeded', 'known_area_m2', 'end_reason')},
    }
    (out / 'provenance.json').write_text(json.dumps(provenance, ensure_ascii=False, indent=1))
    with open(out / 'SHA256SUMS', 'x') as f:
        for p in sorted(out.iterdir()):
            if p.name != 'SHA256SUMS':
                f.write('%s  %s\n' % (sha(p), p.name))
    print('WEB_MAP_OK %s size=%dx%d res=%.3f failed_checks=%d pose_error=%s' % (out, pixels.shape[1], pixels.shape[0], res, len(failed),
          provenance['slam_pose_error']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
