"""Read-only campus display data next to the existing Floorplan Catalog."""

import json

from .floorplans import FLOOR_ID, MAX_CATALOG, _read, plan_image


def _point(value):
    if (isinstance(value, list) and len(value) == 2
            and all(type(n) in (int, float) and 0 <= n <= 1 for n in value)):
        return value
    return None


def read_campus(root, *, visitor=False, image=False, scope=None):
    if visitor and not (scope and scope['campus']):      # 방문자: 캠퍼스 공개 승인이 없으면 아무것도 주지 않는다
        return None
    try:
        data = json.loads(_read(root / 'campus.json', MAX_CATALOG))
        if data.get('schema_version') != 1:
            return None
        buildings = data['buildings']
        if not isinstance(buildings, list) or not 1 <= len(buildings) <= 200:
            return None
        places = []
        identifiers = set()
        for record in buildings:
            code, name = record['code'], record['name']
            point = _point(record.get('point'))
            if (not isinstance(code, str) or not 1 <= len(code) <= 12 or code in identifiers
                    or not isinstance(name, str) or not 1 <= len(name) <= 100 or point is None):
                return None
            identifiers.add(code)
            place = dict(code=code, name=name, point=point)
            for field in ('building_id', 'entry_floor_id'):
                value = record.get(field)
                if isinstance(value, str) and FLOOR_ID.fullmatch(value):
                    place[field] = value
            if visitor:                                  # 공개 승인이 없는 건물·층으로 가는 연결은 빼고 이름과 위치만 남긴다
                if place.get('building_id') not in scope['buildings']:
                    place.pop('building_id', None)
                    place.pop('entry_floor_id', None)
                elif place.get('entry_floor_id') not in scope['floors']:
                    place.pop('entry_floor_id', None)
            offset = record.get('label_offset')
            if (isinstance(offset, list) and len(offset) == 2
                    and all(type(v) in (int, float) and -.12 <= v <= .12 for v in offset)):
                place['label_offset'] = offset
            if point_on_image := _point(record.get('image_point')):
                place['image_point'] = point_on_image
            places.append(place)
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None

    illustration = data.get('illustration')
    size = None
    if isinstance(illustration, dict) and (not visitor or (illustration.get('visitor_visible') is True and scope['illustration'])):
        try:
            raw, size = plan_image(root, 'campus', illustration.get('sha256'))
            if image:
                return raw
        except (OSError, ValueError):
            pass
    if image:
        return None
    if size is None:
        for place in places:
            place.pop('image_point', None)
    return {'buildings': places, 'illustration_size': size}
