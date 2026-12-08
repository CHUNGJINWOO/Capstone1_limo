#!/usr/bin/env python3
"""Add display floor records to an offline Map Registry and install a reviewed catalog."""

import argparse
import json
import os
import tempfile
from pathlib import Path

from fleet_server.floorplans import FLOOR_ID, fit_alignment, plan_image, plan_model
from fleet_server.map_registry import MapRegistry


def install(data_dir, catalog_file):
    source = json.loads(catalog_file.read_text(encoding='utf-8'))
    if source['schema_version'] != 1 or not isinstance(source['floors'], dict):
        raise ValueError('unsupported display catalog')
    registry = MapRegistry(str(data_dir / 'map_registry.db'), str(data_dir / 'map_store'))
    items = source['floors']
    try:
        for fid, entry in items.items():
            if not FLOOR_ID.fullmatch(fid):
                raise ValueError(f'invalid floor ID: {fid}')
            if entry.get('image_sha256'):
                _, size = plan_image(catalog_file.parent, fid, entry['image_sha256'])
            else:
                size = None
            if 'model3d' in entry:
                plan_model(catalog_file.parent, fid, entry['model3d']['sha256'])
            links = entry.get('slam_versions', [])
            for mid in links:
                registry.get_map_version(mid)
                if not registry.verify_bundle_integrity(mid)['ok']:
                    raise ValueError(f'linked bundle checksum failed: {mid}')
            if entry.get('slam_display_version') and entry['slam_display_version'] not in links:
                raise ValueError(f'display SLAM version must also be linked: {fid}')
            alignment = entry.get('alignment')
            if alignment and alignment.get('reviewed') is True:
                if not size or alignment['image_sha256'] != entry.get('image_sha256'):
                    raise ValueError(f'alignment is bound to a different floorplan: {fid}')
                mv = registry.get_map_version(alignment['map_version_id'])
                if mv['map_version_id'] not in links or mv['bundle_sha256'] != alignment['bundle_sha256']:
                    raise ValueError(f'alignment is bound to a different SLAM bundle: {fid}')
                fit_alignment(alignment, size)
        with registry.transaction():
            for building in source.get('new_buildings', []):
                registry.create_building(**building, actor='floorplan-import')
            for fid, entry in items.items():
                if 'new_floor' in entry:
                    registry.create_floor(fid, **entry['new_floor'], actor='floorplan-import')
                if not registry.one('SELECT floor_id FROM floors WHERE floor_id=?', (fid,)):
                    raise ValueError(f'unknown registry floor: {fid}')
        target = data_dir / 'floorplans'
        target.mkdir(mode=0o700, exist_ok=True)

        def put(path, data):
            with tempfile.NamedTemporaryFile(dir=target, delete=False) as stream:
                stream.write(data)
            os.replace(stream.name, target / path)

        for fid, entry in items.items():
            if entry.get('image_sha256'):
                png, _ = plan_image(catalog_file.parent, fid, entry['image_sha256'])
                put(fid + '.png', png)
            if 'model3d' in entry:
                model, _ = plan_model(catalog_file.parent, fid, entry['model3d']['sha256'])
                put(fid + '.3d.json', model)
        out_cat = {'schema_version': 1, 'floors': items}
        if isinstance(source.get('complex'), dict):
            out_cat['complex'] = source['complex']
        put('catalog.json', json.dumps(out_cat, ensure_ascii=False, indent=2).encode())
    finally:
        registry.close()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('data_dir', type=Path, help='offline Fleet Server data directory')
    p.add_argument('catalog', type=Path, help='reviewed catalog with adjacent PNG files')
    a = p.parse_args()
    install(a.data_dir, a.catalog)
