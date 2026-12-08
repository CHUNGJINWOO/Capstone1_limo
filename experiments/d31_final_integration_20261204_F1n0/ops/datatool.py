#!/usr/bin/env python3
"""[Claude-03 12-04] 통합 실행 스크립트의 데이터 폴더 도우미. 원본 폴더는 읽기 전용으로만 연다. 인증 파일은 읽지도 복사하지도 않는다.

  datatool.py import <원본 data> <새 data>   # 지도 등록부·지도 파일·평면도만 복사(fleet.db=임무·요청, auth.json=토큰은 제외)
  datatool.py backup <data> <새 백업 폴더>    # DB 는 sqlite backup(켜져 있어도 일관), 파일은 복사, 해시 목록 작성

학습 메모: 환경을 옮길 때 fleet.db 를 가져가지 않으므로, 발표용·시험용 임무나 방문자 요청이 실차 환경에서 되살아날 수 없다.
"""
import hashlib
import shutil
import sqlite3
import sys
from pathlib import Path

PUBLICATION = 'visitor_publication.json'          # 방문자 공개 승인은 환경마다 새로 받는다(기본 거부)


def snapshot(src, dst):
    s = sqlite3.connect(f'file:{src}?mode=ro', uri=True)
    d = sqlite3.connect(dst)
    with d:
        s.backup(d)
    d.close(); s.close()


def do_import(src, dst):
    if not (src / 'map_registry.db').is_file():
        sys.exit(f'원본에 map_registry.db 가 없다: {src}')
    if (dst / 'map_registry.db').exists():
        sys.exit(f'대상에 이미 지도 등록부가 있다(덮어쓰지 않음): {dst}')
    snapshot(src / 'map_registry.db', dst / 'map_registry.db')
    for name in ('map_store', 'floorplans'):
        if (src / name).is_dir():
            shutil.copytree(src / name, dst / name, ignore=shutil.ignore_patterns(PUBLICATION))
    n = sqlite3.connect(dst / 'map_registry.db').execute('SELECT COUNT(*) FROM map_versions').fetchone()[0]
    print(f'가져옴: 지도 버전 {n}건, 평면도 {"있음" if (dst / "floorplans").is_dir() else "없음"} (임무 DB·토큰·공개 승인은 가져오지 않음)')


def do_backup(data, out):
    if not (data / 'map_registry.db').is_file() and not (data / 'fleet.db').is_file():
        sys.exit(f'백업할 DB 가 없다: {data}')
    out.mkdir(parents=True, exist_ok=False)
    for db in ('map_registry.db', 'fleet.db'):
        if (data / db).is_file():
            snapshot(data / db, out / db)
    for name in ('map_store', 'floorplans'):
        if (data / name).is_dir():
            shutil.copytree(data / name, out / name)
    files = sorted(p for p in out.rglob('*') if p.is_file())
    if not files:
        sys.exit('백업 파일 0건(성공으로 세지 않음)')
    lines = [f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(out)}' for p in files]
    (out / 'SHA256SUMS').write_text('\n'.join(lines) + '\n')
    for db in out.glob('*.db'):
        ok = sqlite3.connect(f'file:{db}?mode=ro', uri=True).execute('PRAGMA integrity_check').fetchone()[0]
        if ok != 'ok':
            sys.exit(f'DB 무결성 실패: {db.name}: {ok}')
    print(f'백업 {len(files)}개 파일 → {out}')


if __name__ == '__main__':
    if len(sys.argv) != 4 or sys.argv[1] not in ('import', 'backup'):
        sys.exit(__doc__)
    (do_import if sys.argv[1] == 'import' else do_backup)(Path(sys.argv[2]).expanduser(), Path(sys.argv[3]).expanduser())
