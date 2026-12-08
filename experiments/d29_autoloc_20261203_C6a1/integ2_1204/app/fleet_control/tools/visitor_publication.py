#!/usr/bin/env python3
"""방문자 공개 승인 관리(운영자용, 서버 PC의 파일을 직접 고친다. 웹에는 쓰기 API를 만들지 않는다).

  visitor_publication.py <data_dir> show
  visitor_publication.py <data_dir> campus allow|deny [--illustration] --by 이름
  visitor_publication.py <data_dir> building <building_id> allow|deny --by 이름
  visitor_publication.py <data_dir> floor <floor_id> allow|deny [--slam] [--restricted] --by 이름

기본은 비공개다. 지하·옥탑·옥상 층은 --restricted 를 함께 줘야 공개된다. SLAM 지도는 --slam 을 줘야 한다.
서버는 요청마다 파일을 다시 읽으므로 재시작 없이 반영된다.
"""
import argparse
import json
import os
import sqlite3
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
from fleet_server import publication                       # noqa: E402


def registry_floors(data):
    """등록된 층 목록(읽기 전용으로 연다)."""
    db = sqlite3.connect(f'file:{data / "map_registry.db"}?mode=ro', uri=True)
    try:
        return {f: (b, n) for f, b, n in db.execute('SELECT floor_id, building_id, level_name FROM floors')}
    finally:
        db.close()


def catalog(data):
    try:
        return json.loads((data / 'floorplans' / 'catalog.json').read_text())['floors']
    except (OSError, ValueError, KeyError):
        return {}


def save(root, doc):
    """임시 파일에 쓴 뒤 바꿔 끼운다. 학습 메모: 서버가 쓰다 만 파일을 읽는 순간이 없게 하려는 것."""
    root.mkdir(mode=0o700, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=root, delete=False, encoding='utf-8') as stream:
        json.dump(doc, stream, ensure_ascii=False, indent=2)
    os.replace(stream.name, root / publication.PUBLICATION_FILE)


def change(data, kind, ident, allow, *, by, slam=False, restricted=False, illustration=False):
    data = Path(data)
    root = data / 'floorplans'
    doc = publication.load(root)
    if (root / publication.PUBLICATION_FILE).exists() and doc == publication.empty():
        raw = (root / publication.PUBLICATION_FILE).read_text(encoding='utf-8')
        if json.loads(raw) != doc:                         # 읽을 수 없는 기존 파일을 빈 값으로 덮어쓰지 않는다
            raise ValueError('existing publication file is invalid; fix or move it first')
    stamp = {'by': by, 'at': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    if kind == 'campus':
        doc['campus'] = dict(public=allow, illustration=allow and illustration, **stamp)
    elif kind == 'building':
        if ident not in {b for b, _ in registry_floors(data).values()}:
            raise ValueError(f'unknown building: {ident}')
        doc['buildings'][ident] = dict(public=allow, **stamp)
    else:
        floors = registry_floors(data)
        if ident not in floors:
            raise ValueError(f'unknown floor: {ident}')
        item = catalog(data).get(ident)
        special = publication.is_restricted(ident, floors[ident][1], item)
        if allow and special and not restricted:
            raise ValueError(f'{ident} is a basement/roof floor: repeat with --restricted after explicit approval')
        doc['floors'][ident] = dict(public=allow, slam=allow and slam, restricted_approved=allow and special and restricted, **stamp)
    save(root, doc)
    return doc


def show(data):
    data = Path(data)
    doc, items = publication.load(data / 'floorplans'), catalog(data)
    print('campus   public=%s illustration=%s' % (doc['campus'].get('public') is True, doc['campus'].get('illustration') is True))
    for floor, (building, level) in sorted(registry_floors(data).items()):
        item = items.get(floor)
        ok = publication.floor_published(doc, floor, building, level, item)
        print('%-8s %-12s %-10s %s%s%s' % (building, floor, level[:10], 'PUBLIC ' if ok else 'private',
              ' [지하·옥탑]' if publication.is_restricted(floor, level, item) else '', ' [SLAM 승인]' if ok and publication.slam_published(doc, floor) else ''))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data_dir', type=Path)
    ap.add_argument('kind', choices=('show', 'campus', 'building', 'floor'))
    ap.add_argument('rest', nargs='*')
    ap.add_argument('--by')
    ap.add_argument('--slam', action='store_true')
    ap.add_argument('--restricted', action='store_true')
    ap.add_argument('--illustration', action='store_true')
    a = ap.parse_args()
    if a.kind == 'show':
        return show(a.data_dir)
    want = 1 if a.kind == 'campus' else 2
    if len(a.rest) != want or a.rest[-1] not in ('allow', 'deny') or not a.by:
        ap.error('need: [id] allow|deny --by NAME')
    try:
        change(a.data_dir, a.kind, None if want == 1 else a.rest[0], a.rest[-1] == 'allow', by=a.by[:60],
               slam=a.slam, restricted=a.restricted, illustration=a.illustration)
    except (ValueError, sqlite3.Error) as error:
        sys.exit(str(error))
    show(a.data_dir)


if __name__ == '__main__':
    main()
