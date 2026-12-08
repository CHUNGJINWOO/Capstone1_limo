"""방문자 공개 승인(2026-12-04 후보). 기본은 **비공개**다: 승인 파일에 적힌 건물·층·캠퍼스만 방문자에게 보인다.

파일: <data>/floorplans/visitor_publication.json — 운영자가 tools/visitor_publication.py 로 관리한다.
catalog.json 은 지도 생성 과정에서 다시 만들어질 수 있어 승인은 따로 둔다. catalog 의 visitor_visible 은 그대로 필요조건이다.
- 층: 건물 승인 + 층 승인이 모두 있어야 한다.
- 지하·옥탑·옥상: 위에 더해 restricted_approved 가 있어야 한다.
- 원본 SLAM 지도: 층이 공개이고 slam 승인이 있어야 한다(Gateway 는 승인과 무관하게 원본 SLAM 을 넘기지 않는다).
파일이 없거나 읽을 수 없거나 형식이 틀리면 아무것도 공개하지 않는다.

학습 메모: 'is True' 로 비교하는 이유 — "false" 같은 문자열도 파이썬에서는 참이라, 정확히 참(bool)일 때만 승인으로 본다.
"""
import json
import re

PUBLICATION_FILE = 'visitor_publication.json'
MAX_FILE = 64 * 1024
RESTRICTED_ID = re.compile(r'(?:^|[_.-])(?:b\d+|roof|rooftop|ph)(?:$|[_.-])', re.I)
RESTRICTED_NAME = re.compile(r'^\s*(?:B\d|지하|옥탑|옥상|PH|ROOF)', re.I)


def empty():
    return {'schema_version': 1, 'campus': {}, 'buildings': {}, 'floors': {}}


def is_restricted(floor_id, level_name='', item=None):
    """지하·옥탑·옥상인가. 번호(<0), 층 ID, 층 이름 중 하나라도 해당하면 제한 구역으로 본다."""
    number = item.get('floor_number') if isinstance(item, dict) else None
    names = [level_name or '', str(item.get('level_name', '')) if isinstance(item, dict) else '']
    return bool((type(number) in (int, float) and number < 0) or RESTRICTED_ID.search(floor_id)
                or any(RESTRICTED_NAME.search(n) for n in names))


def load(root):
    try:
        with (root / PUBLICATION_FILE).open('rb') as stream:
            data = stream.read(MAX_FILE + 1)
        if len(data) > MAX_FILE:
            return empty()
        doc = json.loads(data)
        if doc.get('schema_version') != 1 or not all(isinstance(doc.get(k), dict) for k in ('campus', 'buildings', 'floors')):
            return empty()
        return doc
    except (OSError, ValueError, AttributeError):
        return empty()


def _record(doc, section, key):
    value = doc[section].get(key)
    return value if isinstance(value, dict) else {}


def floor_published(doc, floor_id, building_id, level_name='', item=None):
    if isinstance(item, dict) and item.get('visitor_visible') is False:
        return False
    record = _record(doc, 'floors', floor_id)
    if record.get('public') is not True or _record(doc, 'buildings', building_id).get('public') is not True:
        return False
    return not is_restricted(floor_id, level_name, item) or record.get('restricted_approved') is True


def slam_published(doc, floor_id):
    return _record(doc, 'floors', floor_id).get('slam') is True
