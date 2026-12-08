"""Read-only display layers beside the immutable Map Registry."""

import hashlib
import json
import math
import re
import struct
from pathlib import Path

from . import publication
from .map_registry import MapRegistryError

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
MAX_IMAGE = 8 * 1024 * 1024
MAX_CATALOG = 256 * 1024
MAX_MODEL = 128 * 1024
FLOOR_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}')
OPTIONAL_MODEL_KEYS = {
    'schema_version', 'building_id', 'floor_id', 'floor_number', 'level_name',
    'elevation_z_m', 'floor_to_floor_m', 'outline', 'corridors', 'rooms',
    'doors', 'stairs', 'elevators', 'exits', 'furniture', 'campus_pose',
    'verification_status', 'sources', 'measurements',
}


def _read(path, cap):
    with path.open('rb') as stream:
        data = stream.read(cap + 1)
    if len(data) > cap:
        raise ValueError('display file exceeds size limit')
    return data


def plan_image(root, floor_id, expected_hash):
    path = root / f'{floor_id}.png'
    if path.resolve().parent != root.resolve():
        raise ValueError('display asset is outside the catalog directory')
    data = _read(path, MAX_IMAGE)
    if len(data) < 33 or data[:8] != PNG_SIGNATURE or data[12:16] != b'IHDR':
        raise ValueError('display asset must be PNG')
    if not isinstance(expected_hash, str) or hashlib.sha256(data).hexdigest() != expected_hash:
        raise ValueError('display asset checksum mismatch')
    size = struct.unpack('>II', data[16:24])
    if not all(0 < n <= 4096 for n in size):
        raise ValueError('display image dimensions out of range')
    return data, size


def _valid_nums(values, count=None, low=-2000, high=2000):
    if not isinstance(values, list) or (count is not None and len(values) != count):
        return False
    return all(type(v) in (int, float) and low <= v <= high for v in values)


def _valid_text(value, cap=120):
    return isinstance(value, str) and len(value) <= cap and '<' not in value and 'http://' not in value.lower() and 'https://' not in value.lower()


def plan_model(root, floor_id, expected_hash):
    """Load bounded display geometry. Scene data contains no scripts, URLs, or goal coordinates."""
    path = root / f'{floor_id}.3d.json'
    if path.resolve().parent != root.resolve():
        raise ValueError('model is outside the catalog directory')
    data = _read(path, MAX_MODEL)
    if hashlib.sha256(data).hexdigest() != expected_hash:
        raise ValueError('model checksum mismatch')
    model = json.loads(data)

    required = {'label', 'basis', 'height_m', 'floor', 'walls'}
    if not isinstance(model, dict) or not required.issubset(model.keys()):
        raise ValueError('invalid display geometry')
    if not set(model.keys()).issubset(required | OPTIONAL_MODEL_KEYS):
        raise ValueError('unexpected display geometry field')
    if (not _valid_text(model['label'], 120) or not model['label'] or
            model['basis'] not in ('drawing', 'slam', 'synthetic') or
            not _valid_nums([model['height_m']], 1, 0.1, 12) or
            not _valid_nums(model['floor'], 4) or
            not (model['floor'][0] < model['floor'][2] and model['floor'][1] < model['floor'][3]) or
            not isinstance(model['walls'], list) or not 1 <= len(model['walls']) <= 1024):
        raise ValueError('invalid model metadata')
    if any(not _valid_nums(w, 4) or w[:2] == w[2:] for w in model['walls']):
        raise ValueError('invalid wall geometry')
    for key, limits in {'elevation_z_m': (-2000, 2000), 'floor_number': (-200, 200),
                        'floor_to_floor_m': (0.1, 40)}.items():
        if key in model and not _valid_nums([model[key]], 1, *limits):
            raise ValueError(f'invalid {key}')
    for key in ('outline', 'corridors', 'rooms', 'doors', 'stairs', 'elevators', 'exits', 'furniture', 'sources'):
        items = model.get(key, [])
        if not isinstance(items, list) or len(items) > 384:
            raise ValueError(f'invalid {key}')
    for key in ('rooms', 'stairs', 'elevators', 'furniture'):
        for item in model.get(key, []):
            if not isinstance(item, dict) or not _valid_text(item.get('name', ''), 100) or not _valid_nums(item.get('rect'), 4):
                raise ValueError(f'invalid {key} geometry')
            for attr in ('id', 'kind', 'color'):
                if attr in item and not _valid_text(item[attr]):
                    raise ValueError(f'invalid {key} {attr}')
            for attr in ('z0', 'h'):
                if attr in item and not _valid_nums([item[attr]], 1, -40, 40):
                    raise ValueError(f'invalid {key} {attr}')
    if any(not _valid_nums(rect, 4) for rect in model.get('corridors', [])):
        raise ValueError('invalid corridors geometry')
    if any(not isinstance(door, list) or len(door) not in (5, 6) or
           not _valid_nums(door[:4], 4) or not all(_valid_text(value) for value in door[4:]) for door in model.get('doors', [])):
        raise ValueError('invalid doors geometry')
    if any(not _valid_text(source, 240) for source in model.get('sources', [])):
        raise ValueError('invalid sources')
    return data, model


def _point(value):
    if not isinstance(value, list) or len(value) != 2 or any(
        type(n) not in (int, float) or not math.isfinite(n) or abs(n) > 1e6 for n in value
    ):
        raise ValueError('invalid control point')
    return value


def fit_alignment(record, size):
    """Fit a 2D similarity, with a final independent validation point.

    Input is ROS map metres (+Y up). Output is image pixels (+Y down).
    """
    points = record['points']
    if not isinstance(points, list) or not 4 <= len(points) <= 64:
        raise ValueError('need at least three fit points and one check point')
    pairs = [(_point(p['map']), _point(p['pixel'])) for p in points]
    if len({tuple(p) for p, _ in pairs}) != len(pairs) or len({tuple(q) for _, q in pairs}) != len(pairs):
        raise ValueError('control points must be distinct')
    if any(not (0 <= q[0] < size[0] and 0 <= q[1] < size[1]) for _, q in pairs):
        raise ValueError('control point outside display image')
    fit = pairs[:-1]
    x0, y0 = (sum(p[i] for p, _ in fit) / len(fit) for i in range(2))
    u0, v0 = (sum(q[i] for _, q in fit) / len(fit) for i in range(2))
    centered = [(x-x0, y-y0, u-u0, v-v0) for (x, y), (u, v) in fit]
    xx = sum(x*x for x, _, _, _ in centered)
    yy = sum(y*y for _, y, _, _ in centered)
    xy = sum(x*y for x, y, _, _ in centered)
    spread = xx + yy
    if spread == 0 or (xx*yy - xy*xy) <= 1e-8 * spread**2:
        raise ValueError('collinear alignment points')
    a = sum(x*u - y*v for x, y, u, v in centered) / spread
    b = sum(y*u + x*v for x, y, u, v in centered) / spread
    scale = math.hypot(a, b)
    if not scale:
        raise ValueError('invalid alignment scale')
    tx, ty = u0 - a*x0 - b*y0, v0 - b*x0 + a*y0
    errors = [math.hypot(a*x+b*y+tx-u, b*x-a*y+ty-v) / scale for (x, y), (u, v) in pairs]
    tolerance = record['max_error_m']
    if type(tolerance) not in (int, float) or not math.isfinite(tolerance) or not 0 < tolerance or max(errors) > tolerance:
        raise ValueError('alignment exceeds reviewed tolerance')
    return {'matrix': [a, b, tx, b, -a, ty], 'pixels_per_m': scale,
            'rotation_rad': math.atan2(-b, a), 'rms_error_m': math.sqrt(sum(e*e for e in errors) / len(errors)),
            'max_error_m': max(errors), 'check_error_m': errors[-1]}


class Floorplans:
    def __init__(self, registry):
        self.registry = registry
        self.root = Path(registry.bundle_root).parent / 'floorplans'

    def _raw_catalog(self):
        try:
            catalog = json.loads(_read(self.root / 'catalog.json', MAX_CATALOG))
            if catalog.get('schema_version') == 1 and isinstance(catalog.get('floors'), dict):
                return catalog
        except (OSError, ValueError, AttributeError):
            pass
        return {'schema_version': 1, 'floors': {}}

    def catalog(self):
        return self._raw_catalog().get('floors', {})

    def complex_meta(self):
        comp = self._raw_catalog().get('complex')
        return comp if isinstance(comp, dict) else {}

    def published(self, floor_id):
        """운영자가 공개 승인한 층인가(기본 비공개). 승인 파일은 요청마다 다시 읽어 철회가 바로 반영된다."""
        if not isinstance(floor_id, str) or not FLOOR_ID.fullmatch(floor_id):
            return False
        row = self.registry.one('SELECT building_id, level_name FROM floors WHERE floor_id=?', (floor_id,))
        return bool(row) and publication.floor_published(
            publication.load(self.root), floor_id, row['building_id'], row['level_name'], self.catalog().get(floor_id))

    def visitor_floors(self):
        return {fid for fid, item in self.catalog().items()
                if isinstance(item, dict) and item.get('visitor_visible') is True and self.published(fid)}

    def campus_scope(self):
        """방문자 캠퍼스 지도에 허용되는 범위."""
        campus = publication.load(self.root)['campus']
        floors = self.visitor_floors()
        buildings = {r['building_id'] for r in self._rows('SELECT floor_id, building_id FROM floors') if r['floor_id'] in floors}
        return {'campus': campus.get('public') is True, 'illustration': campus.get('illustration') is True,
                'floors': floors, 'buildings': buildings}

    def _floor_scene(self, floor_id, item, *, visitor=False):
        if not FLOOR_ID.fullmatch(floor_id) or not isinstance(item, dict):
            return None
        if visitor and (item.get('visitor_visible') is not True or not self.published(floor_id)):
            return None
        if not self.registry.one('SELECT floor_id FROM floors WHERE floor_id=?', (floor_id,)):
            return None
        model = item.get('model3d')
        if not isinstance(model, dict) or (visitor and model.get('visitor_visible') is not True):
            return None
        try:
            _, scene = plan_model(self.root, floor_id, model.get('sha256'))
            return self._visitor_scene(scene) if visitor else scene
        except (OSError, ValueError):
            return None

    @staticmethod
    def _visitor_scene(scene):
        return {key: value for key, value in scene.items() if key not in ('sources', 'measurements')}

    @staticmethod
    def _connections(comp, visible):
        """Only return bridges with both endpoints in the visible scope."""
        connections = comp.get('connections')
        if not isinstance(connections, list):
            return []
        return [c for c in connections if isinstance(c, dict)
                and isinstance(c.get('from_floor'), str) and isinstance(c.get('to_floor'), str)
                and visible.get(c['from_floor']) == c.get('from_building')
                and visible.get(c['to_floor']) == c.get('to_building')
                and c['from_floor'] in visible and c['to_floor'] in visible
                and _valid_nums(c.get('from_local'), 2) and _valid_nums(c.get('to_local'), 2)
                and _valid_nums([c.get('elevation_z_m')], 1)
                and _valid_text(c.get('label'))]

    @staticmethod
    def _datum(comp, connections):
        datum = comp.get('datum')
        if not connections or not isinstance(datum, dict):
            return {}
        return {key: datum[key] for key in ('connection_elevation_z_m',)
                if key in datum and _valid_nums([datum[key]], 1)}

    def _rows(self, sql, params=()):
        with self.registry.lock:
            return [dict(r) for r in self.registry.c.execute(sql, params).fetchall()]

    def read_building_3d(self, building_id, *, visitor=False):
        if not FLOOR_ID.fullmatch(building_id):
            return None
        row = self.registry.one('SELECT building_id, name FROM buildings WHERE building_id=?', (building_id,))
        if not row:
            return None
        floor_rows = self._rows('SELECT floor_id, level_name, elevation_m FROM floors WHERE building_id=?', (building_id,))
        floor_lookup = {r['floor_id']: r for r in floor_rows}
        cat = self.catalog()
        scenes = []
        for fid, item in cat.items():
            if fid not in floor_lookup:
                continue
            scene = self._floor_scene(fid, item, visitor=visitor)
            if scene is not None:
                scenes.append(dict(scene, floor_id=fid))
        if not scenes:
            return None
        scenes.sort(key=lambda s: (s.get('elevation_z_m', 0.0), s.get('floor_number', 0), s.get('floor_id', '')))
        comp = self.complex_meta()
        bmap = comp.get('buildings')
        bmeta = bmap.get(building_id, {}) if isinstance(bmap, dict) else {}
        bmeta = bmeta if isinstance(bmeta, dict) else {}
        connection_floor = bmeta.get('connection_floor_id')
        visible = {scene['floor_id']: building_id for scene in scenes}
        conns = self._connections(comp, visible)
        if visitor:                                  # 방문자에게는 원자료 출처를 내보내지 않는다(통합 3D와 같은 규칙)
            conns = [{k: v for k, v in c.items() if k != 'sources'} for c in conns]
        payload = {
            'mode': 'building',
            'label': f"{bmeta.get('name') or row['name']} 전체 3D",
            'building_id': building_id,
            'building_name': bmeta.get('name') or row['name'],
            'building_code': bmeta.get('code') or building_id.upper(),
            'campus_pose': bmeta.get('campus_pose'),
            'datum': self._datum(comp, conns),
            'connection_floor_id': connection_floor if isinstance(connection_floor, str) and connection_floor in visible else None,
            'floors': scenes,
            'connections': conns,
        }
        return json.dumps(payload, ensure_ascii=False, separators=(',', ':')).encode()

    def read_complex_3d(self, *, visitor=False):
        comp = self.complex_meta()
        bmap = comp.get('buildings')
        if not isinstance(bmap, dict) or not bmap:
            return None
        cat = self.catalog()
        floor_rows = {r['floor_id']: r['building_id']
                      for r in self._rows('SELECT floor_id, building_id FROM floors')}
        buildings_out = []
        for bid, bmeta in bmap.items():
            if not isinstance(bmeta, dict):
                continue
            scenes = []
            for fid, item in cat.items():
                if floor_rows.get(fid) != bid:
                    continue
                scene = self._floor_scene(fid, item, visitor=visitor)
                if scene is not None:
                    scenes.append(dict(scene, floor_id=fid))
            if not scenes:
                continue
            scenes.sort(key=lambda s: (s.get('elevation_z_m', 0.0), s.get('floor_number', 0), s.get('floor_id', '')))
            buildings_out.append({
                'building_id': bid,
                'code': bmeta.get('code', bid.upper()),
                'name': bmeta.get('name', bid),
                'color': bmeta.get('color', '#4f6d9a'),
                'campus_pose': bmeta.get('campus_pose'),
                'connection_floor_id': (bmeta.get('connection_floor_id')
                                        if any(f['floor_id'] == bmeta.get('connection_floor_id') for f in scenes)
                                        else None),
                'floors': scenes,
            })
        if not buildings_out:
            return None
        visible = {f['floor_id']: b['building_id'] for b in buildings_out for f in b['floors']}
        conns = self._connections(comp, visible)
        if visitor:
            conns = [{k: v for k, v in c.items() if k != 'sources'} for c in conns]
        payload = {
            'mode': 'complex',
            'label': '건물 통합 3D 지도',
            'datum': self._datum(comp, conns),
            'buildings': buildings_out,
            'connections': conns,
        }
        return json.dumps(payload, ensure_ascii=False, separators=(',', ':')).encode()

    def read(self, floor_id, *, visitor=False, asset=None):
        if not FLOOR_ID.fullmatch(floor_id):
            return None
        item = self.catalog().get(floor_id)
        if not isinstance(item, dict) or (visitor and (item.get('visitor_visible') is not True or not self.published(floor_id))):
            return None
        floor_row = self.registry.one('SELECT floor_id, building_id FROM floors WHERE floor_id=?', (floor_id,))
        if not floor_row:
            return None

        model_meta = None
        model = item.get('model3d')
        if isinstance(model, dict) and (not visitor or model.get('visitor_visible') is True):
            try:
                raw, scene = plan_model(self.root, floor_id, model.get('sha256'))
                if asset == 'model3d':
                    return json.dumps(self._visitor_scene(scene), ensure_ascii=False).encode() if visitor else raw
                model_meta = {key: scene[key] for key in ('label', 'basis', 'height_m')}
                if 'elevation_z_m' in scene:
                    model_meta['elevation_z_m'] = scene['elevation_z_m']
            except (OSError, ValueError):
                pass
        if asset == 'model3d':
            return None

        links = item.get('slam_versions', [])
        maps = []
        if isinstance(links, list) and (not visitor or (item.get('visitor_slam_visible') is True
                                                        and publication.slam_published(publication.load(self.root), floor_id))):
            for mid in dict.fromkeys(i for i in links[:64] if isinstance(i, str)):
                try:
                    mv = self.registry.get_map_version(mid)
                    if not mv['quarantine']['is_quarantined']:
                        fields = ('map_version_id', 'label', 'frame_id', 'floor_id', 'origin',
                                  'resolution', 'verification_status', 'width', 'height', 'bundle_sha256')
                        maps.append({k: mv[k] for k in fields})
                except MapRegistryError:
                    continue

        fallback = item.get('slam_display_version')
        selected = next((m for m in maps if m['map_version_id'] == fallback), None)
        expected_hash = item.get('image_sha256')
        image, size = None, None
        if expected_hash:
            try:
                image, size = plan_image(self.root, floor_id, expected_hash)
            except (OSError, ValueError):
                pass

        if asset == 'display':
            if image is not None:
                return image
            asset = f'slam/{fallback}' if selected else None
            if asset is None:
                return None
        if asset is not None:
            mid = asset.removeprefix('slam/')
            if not asset.startswith('slam/') or not any(m['map_version_id'] == mid for m in maps):
                return None
            try:
                return self.registry.render_preview_png(mid)
            except MapRegistryError:
                return None

        alignment = None
        a = item.get('alignment')
        if not visitor and size and isinstance(a, dict) and a.get('reviewed') is True and a.get('image_sha256') == expected_hash:
            for mv in maps:
                if mv['map_version_id'] == a.get('map_version_id') and mv['bundle_sha256'] == a.get('bundle_sha256'):
                    try:
                        alignment = fit_alignment(a, size)
                        alignment.update({k: mv[k] for k in ('map_version_id', 'bundle_sha256', 'frame_id')})
                    except (ValueError, KeyError, TypeError, OverflowError):
                        pass
                    break
        rooms = item.get('rooms', [])
        safe_rooms = [name for name in rooms[:64] if isinstance(name, str) and len(name) <= 80] if isinstance(rooms, list) else []
        comp = self.complex_meta()
        bid = floor_row['building_id']
        has_building3d = bool(model_meta and bid)
        has_complex3d = bool(comp.get('buildings') and comp.get('connections'))
        return {'floor_id': floor_id, 'building_id': bid,
                'display': 'floorplan' if image else ('slam' if selected else None),
                'size': size, 'rooms': safe_rooms, 'maps': maps, 'alignment': alignment,
                'model3d': model_meta, 'building3d': has_building3d, 'complex3d': has_complex3d}
