"""Read-only display layers beside the immutable Map Registry."""

import hashlib
import json
import math
import re
import struct
from pathlib import Path

from .map_registry import MapRegistryError

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
MAX_IMAGE = 8 * 1024 * 1024
MAX_CATALOG = 256 * 1024
MAX_MODEL = 48 * 1024
FLOOR_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}')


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


def plan_model(root, floor_id, expected_hash):
    """Load bounded display geometry. Scene data contains no scripts, URLs, or goal coordinates."""
    path = root / f'{floor_id}.3d.json'
    if path.resolve().parent != root.resolve():
        raise ValueError('model is outside the catalog directory')
    data = _read(path, MAX_MODEL)
    if hashlib.sha256(data).hexdigest() != expected_hash:
        raise ValueError('model checksum mismatch')
    model = json.loads(data)

    def numbers(values, count):
        return isinstance(values, list) and len(values) == count and all(
            type(v) in (int, float) and -1000 <= v <= 1000 for v in values
        )

    if not isinstance(model, dict) or model.keys() != {'label', 'basis', 'height_m', 'floor', 'walls'}:
        raise ValueError('invalid display geometry')
    if (not isinstance(model['label'], str) or not 1 <= len(model['label']) <= 80 or
            model['basis'] not in ('drawing', 'slam', 'synthetic') or
            not numbers([model['height_m']], 1) or not 0.1 <= model['height_m'] <= 12 or
            not numbers(model['floor'], 4) or
            not (model['floor'][0] < model['floor'][2] and model['floor'][1] < model['floor'][3]) or
            not isinstance(model['walls'], list) or not 1 <= len(model['walls']) <= 384):
        raise ValueError('invalid model metadata')
    if any(not numbers(w, 4) or w[:2] == w[2:] for w in model['walls']):
        raise ValueError('invalid wall geometry')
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

    def catalog(self):
        try:
            catalog = json.loads(_read(self.root / 'catalog.json', MAX_CATALOG))
            if catalog.get('schema_version') == 1 and isinstance(catalog.get('floors'), dict):
                return catalog['floors']
        except (OSError, ValueError, AttributeError):
            pass
        return {}

    def visitor_floors(self):
        return {fid for fid, item in self.catalog().items()
                if FLOOR_ID.fullmatch(fid) and isinstance(item, dict) and item.get('visitor_visible') is True}

    def read(self, floor_id, *, visitor=False, asset=None):
        if not FLOOR_ID.fullmatch(floor_id):
            return None
        item = self.catalog().get(floor_id)
        if not isinstance(item, dict) or (visitor and item.get('visitor_visible') is not True):
            return None
        if not self.registry.one('SELECT floor_id FROM floors WHERE floor_id=?', (floor_id,)):
            return None

        model_meta = None
        model = item.get('model3d')
        if isinstance(model, dict) and (not visitor or model.get('visitor_visible') is True):
            try:
                raw, scene = plan_model(self.root, floor_id, model.get('sha256'))
                if asset == 'model3d':
                    return raw
                model_meta = {key: scene[key] for key in ('label', 'basis', 'height_m')}
            except (OSError, ValueError):
                pass
        if asset == 'model3d':
            return None

        links = item.get('slam_versions', [])
        maps = []
        if isinstance(links, list) and (not visitor or item.get('visitor_slam_visible') is True):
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
        return {'floor_id': floor_id, 'display': 'floorplan' if image else ('slam' if selected else None),
                'size': size, 'rooms': safe_rooms, 'maps': maps, 'alignment': alignment, 'model3d': model_meta}
