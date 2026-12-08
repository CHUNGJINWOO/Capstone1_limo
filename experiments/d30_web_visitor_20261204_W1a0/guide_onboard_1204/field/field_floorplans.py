#!/usr/bin/env python3
"""[2026-12-04] 현장 데이터 폴더(사본)에 비공개 평면도·3D·캠퍼스 자료를 설치한다. 원본은 읽기만. 사용: field_floorplans.py <data_dir>

학습 메모: 원본 catalog 에는 다른 레지스트리의 SLAM 지도 연결(slam_versions)·정합(alignment)이 들어 있어 현장 폴더에는 없다.
그 항목만 뺀 임시 catalog 로 기존 설치 도구(register_floorplans.install)를 그대로 쓴다. 공개 승인 파일은 만들지 않는다(전부 비공개).
"""
import json
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
APP = HERE.parent / 'app' / 'fleet_control'
ROOT = HERE.parents[3]
SOURCE = ROOT / 'local-only/floorplans_20261202/integrated_3d/codex_takeover/data/floorplans'
sys.path.insert(0, str(APP / 'server'))
sys.path.insert(0, str(APP / 'tools'))
from register_floorplans import install          # noqa: E402


def main():
    data = Path(sys.argv[1]).expanduser()
    if not (data / 'map_registry.db').is_file():
        sys.exit(f'레지스트리 없음: {data}')
    if (data / 'floorplans').exists():
        sys.exit(f'이미 설치돼 있다(덮어쓰지 않음): {data / "floorplans"}')
    source = json.loads((SOURCE / 'catalog.json').read_text(encoding='utf-8'))
    for item in source['floors'].values():
        for key in ('slam_versions', 'slam_display_version', 'alignment'):
            item.pop(key, None)
    import sqlite3
    db = sqlite3.connect(f'file:{data / "map_registry.db"}?mode=ro', uri=True)
    have_b = {r[0] for r in db.execute('SELECT building_id FROM buildings')}
    have_f = {r[0] for r in db.execute('SELECT floor_id FROM floors')}
    db.close()
    # 원본 설치 때 다른 경로로 만든 층·건물은 catalog 에 정의가 없다. 원본 레지스트리(읽기 전용)에서 가져와 같은 ID 로 만든다.
    src = sqlite3.connect(f'file:{SOURCE.parent / "map_registry.db"}?mode=ro', uri=True)
    src_f = {r[0]: (r[1], r[2]) for r in src.execute('SELECT floor_id, building_id, level_name FROM floors')}
    src_b = {r[0]: (r[1], r[2]) for r in src.execute('SELECT building_id, facility_id, name FROM buildings')}
    src.close()
    db = sqlite3.connect(f'file:{data / "map_registry.db"}?mode=ro', uri=True)
    facilities = [r[0] for r in db.execute('SELECT facility_id FROM facilities')]
    db.close()
    buildings = {b['building_id']: b for b in source.get('new_buildings', []) if b.get('building_id') not in have_b}
    for fid, item in source['floors'].items():
        if fid in have_f:
            item.pop('new_floor', None)
            continue
        if 'new_floor' not in item:
            if fid not in src_f:
                sys.exit(f'원본 레지스트리에도 없는 층: {fid}')
            item['new_floor'] = {'building_id': src_f[fid][0], 'level_name': src_f[fid][1]}
        bid = item['new_floor']['building_id']
        if bid not in have_b and bid not in buildings:
            facility, name = src_b[bid]
            if facility not in facilities:
                if len(facilities) != 1:
                    sys.exit(f'건물 {bid} 를 둘 시설을 정할 수 없다')
                facility = facilities[0]
            buildings[bid] = {'building_id': bid, 'facility_id': facility, 'name': name}
    source['new_buildings'] = list(buildings.values())
    with tempfile.TemporaryDirectory(prefix='fp_') as tmp:
        work = Path(tmp) / 'src'
        shutil.copytree(SOURCE, work, ignore=shutil.ignore_patterns('visitor_publication.json', 'catalog.json'))
        (work / 'catalog.json').write_text(json.dumps(source, ensure_ascii=False), encoding='utf-8')
        install(data, work / 'catalog.json')
    # 캠퍼스 지도 파일은 설치 도구 범위 밖이라 그대로 복사한다(없는 것만).
    for p in SOURCE.iterdir():
        if p.name.startswith('campus') and not (data / 'floorplans' / p.name).exists():
            shutil.copy2(p, data / 'floorplans' / p.name)
    print('설치 완료(모든 층 비공개 상태):', len(source['floors']), '층')


if __name__ == '__main__':
    main()
