#!/usr/bin/env python3
"""[V6] 보고서 자료: 웹 서버의 DB·감사 기록·등록 지도를 노트북 안의 새 폴더로 복사한다. 원본은 읽기만. 업로드하지 않는다.
토큰·키 파일, auth.json(토큰 해시)은 가져오지 않고, DB 사본의 방문객 링크 토큰 해시는 지운다. 화면 캡처는 따로 저장한다(--screens).
사용: python3 -I collect_web_evidence.py --data-dir <서버 data 폴더> --out <새 폴더> [--screens <캡처 폴더>]
"""
import argparse
import csv
import hashlib
import shutil
import sqlite3
import sys
from pathlib import Path

BLOCKED = ('auth.json', '.token', '.pem', '.key', '.hmac', '.p7s')
TABLES = ('events', 'commands', 'missions', 'robots', 'locks', 'guide_requests', 'guide_destinations')


def backup(src, dst):
    """실행 중인 DB도 일관되게 복사한다(원본은 읽기 전용으로 연다)."""
    a = sqlite3.connect('file:%s?mode=ro' % src, uri=True, timeout=15)
    b = sqlite3.connect(dst)
    with b:
        a.backup(b)
    a.close()
    return b


def export(db, table, path):
    if not db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (table,)).fetchone():
        return None
    columns = [r[1] for r in db.execute('PRAGMA table_info(%s)' % table) if r[1] not in ('map_png', 'token_sha256')]
    rows = db.execute('SELECT %s FROM %s' % (','.join(columns), table)).fetchall()
    with open(path, 'x', newline='', encoding='utf-8') as f:
        w = csv.writer(f); w.writerow(columns); w.writerows(rows)
    return len(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data-dir', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--screens')
    a = ap.parse_args()
    data, out = Path(a.data_dir).resolve(), Path(a.out).resolve()
    if not (data / 'fleet.db').is_file():
        sys.exit('fleet.db가 없다: %s' % data)
    if out.exists():
        sys.exit('이미 있는 폴더(덮어쓰지 않는다): %s' % out)
    out.mkdir(parents=True, mode=0o700)
    summary = []
    fleet = backup(data / 'fleet.db', out / 'fleet_copy.db')
    if fleet.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='visitor_links'").fetchone():
        with fleet:
            fleet.execute("UPDATE visitor_links SET token_sha256 = 'redacted-' || link_id")
        fleet.execute('VACUUM')
    for table in TABLES:
        n = export(fleet, table, out / (table + '.csv'))
        summary.append('%s rows=%s' % (table, n))
    fleet.close()
    if (data / 'map_registry.db').is_file():
        reg = backup(data / 'map_registry.db', out / 'map_registry_copy.db')
        for table in ('map_versions', 'map_verification_history', 'map_approval_evaluations', 'map_approval_reviews', 'map_registry_events'):
            summary.append('%s rows=%s' % (table, export(reg, table, out / (table + '.csv'))))
        reg.close()
    for source, name in ((data / 'map_store', 'map_store'), (Path(a.screens).resolve() if a.screens else None, 'screens')):
        if source and source.is_dir():
            shutil.copytree(source, out / name, symlinks=True,
                            ignore=lambda d, names: [n for n in names if n.endswith(BLOCKED) or (Path(d) / n).is_symlink()])
    lines = []
    for f in sorted(p for p in out.rglob('*') if p.is_file()):
        if f.name.endswith(BLOCKED):
            sys.exit('제외해야 할 파일이 복사됨: %s' % f)
        lines.append('%s  %s' % (hashlib.sha256(f.read_bytes()).hexdigest(), f.relative_to(out)))
    (out / 'SHA256SUMS').write_text('\n'.join(lines) + '\n')
    (out / 'summary.txt').write_text('\n'.join(summary) + '\n')
    print('COLLECTED files=%d -> %s' % (len(lines), out))
    print('\n'.join(summary))


if __name__ == '__main__':
    main()
