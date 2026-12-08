#!/usr/bin/env python3
"""[Claude-04 D28] 같은 서버 데이터 폴더를 bundle4(맵핑)와 bundle5(NAV) 서버가 번갈아 쓸 때의 호환 확인. 원본은 읽기 전용(SQLite 백업 API + 파일 복사), 토큰·secrets는 복사하지 않는다.
사용: data_compat.py <원본 data 폴더> <새 작업 폴더> <bundle4 폴더> <bundle5 폴더>"""
import hashlib, json, os, shutil, signal, sqlite3, subprocess, sys, time, urllib.request
from pathlib import Path

src, work, b4, b5 = (Path(sys.argv[i]).expanduser().resolve() if i != 2 else Path(sys.argv[i]).expanduser().resolve() for i in (1, 2, 3, 4))
subprocess.run([sys.executable, '-s', str(b5 / 'scripts/web_mapping_tokens.py'), 'issue', str(work), 'limo', '30'], check=True, capture_output=True)   # 새 토큰(원본 토큰 아님)
data = work / 'data'
for name in ('fleet.db', 'map_registry.db'):
    s = sqlite3.connect(f'file:{src / name}?mode=ro', uri=True); d = sqlite3.connect(data / name); s.backup(d); d.close(); s.close()
shutil.copytree(src / 'map_store', data / 'map_store')
res = []


def check(name, ok, detail=''):
    res.append(bool(ok)); print('[%s] %s %s' % ('PASS' if ok else 'FAIL', name, str(detail)[:260]), flush=True)


def schema(dbname):
    c = sqlite3.connect(f'file:{data / dbname}?mode=ro', uri=True)
    rows = sorted(c.execute("SELECT type,name,sql FROM sqlite_master WHERE name NOT LIKE 'sqlite_%'").fetchall())
    uv = c.execute('PRAGMA user_version').fetchone()[0]; c.close()
    return hashlib.sha256(json.dumps(rows).encode()).hexdigest()[:12], len(rows), uv


def tables(dbname):
    c = sqlite3.connect(f'file:{data / dbname}?mode=ro', uri=True)
    n = {r[0]: c.execute(f'SELECT COUNT(*) FROM "{r[0]}"').fetchone()[0] for r in c.execute("SELECT name FROM sqlite_master WHERE type='table'")}
    c.close(); return n


def api(path):
    tok = (work / 'secrets/viewer.token').read_text().strip()
    req = urllib.request.Request('http://127.0.0.1:18597/api/v1' + path, headers={'Authorization': 'Bearer ' + tok})
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def run_server(bundle, flags):
    log = open(work / (bundle.name + '.log'), 'a')
    env = dict(os.environ, PYTHONPATH=str(bundle / 'server'), PYTHONDONTWRITEBYTECODE='1')
    p = subprocess.Popen([sys.executable, '-s', '-m', 'fleet_server', 'serve', '--data-dir', str(data), '--port', '18597', '--bind', '127.0.0.1'] + flags, env=env, stdout=log, stderr=log, start_new_session=True)
    for _ in range(80):
        try:
            api('/health'); break
        except Exception:
            time.sleep(0.1)
    else:
        os.killpg(p.pid, signal.SIGKILL); raise RuntimeError('server did not start: ' + bundle.name)
    return p


def stop_server(p):
    os.killpg(p.pid, signal.SIGINT)
    try: p.wait(10)
    except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait(5)


def integrity_and_maps(label):
    sys.path.insert(0, str(Path(label[1]) / 'server'))
    from fleet_server.map_registry import MapRegistry
    reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
    maps = api('/map-registry/maps').get('map_versions') or api('/map-registry/maps').get('maps') or []
    oks = [(m['map_version_id'], reg.verify_bundle_integrity(m['map_version_id']).get('ok')) for m in maps]
    reg.close(); sys.path.pop(0)
    for k in [k for k in sys.modules if k.startswith('fleet_server')]: del sys.modules[k]
    return maps, oks


before = {n: schema(n) for n in ('fleet.db', 'map_registry.db')}; before_rows = {n: tables(n) for n in ('fleet.db', 'map_registry.db')}
print('SCHEMA_ORIGINAL_COPY', before, flush=True)
history = []
for i, (name, bundle, flags) in enumerate((('bundle4', b4, ['--onboard-locked-mapping']), ('bundle5', b5, ['--onboard-navigation']), ('bundle4', b4, ['--onboard-locked-mapping']),
                                           ('bundle5+unverified', b5, ['--onboard-navigation', '--onboard-navigation-unverified-maps']), ('bundle4', b4, ['--onboard-locked-mapping']))):
    p = run_server(bundle, flags)
    try:
        robots = api('/robots'); maps = api('/map-registry/maps')
        lst = maps.get('map_versions') or maps.get('maps') or []
        sys.path.insert(0, str(bundle / 'server'))
        from fleet_server.map_registry import MapRegistry
        reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
        oks = [(m['map_version_id'], reg.verify_bundle_integrity(m['map_version_id']).get('ok')) for m in lst]
        reg.close(); sys.path.pop(0)
        for k in [k for k in sys.modules if k.startswith('fleet_server')]: del sys.modules[k]
        check(f'{i + 1}_{name}_starts_and_lists_maps', len(lst) >= 1 and api('/health').get('status') == 'ok', {'maps': len(lst), 'robots_key': sorted(robots)[:3]})
        check(f'{i + 1}_{name}_integrity_all_ok', oks and all(ok for _, ok in oks), oks)
        history.append((name, len(lst)))
    finally:
        stop_server(p)
    after = {n: schema(n) for n in ('fleet.db', 'map_registry.db')}
    check(f'{i + 1}_{name}_schema_vs_original', after == before, {'before': before, 'after': after})
after_rows = {n: tables(n) for n in ('fleet.db', 'map_registry.db')}
check('map_count_stable_across_alternation', len({n for _, n in history}) == 1, history)
print('ROW_COUNTS_BEFORE', json.dumps(before_rows)[:400]); print('ROW_COUNTS_AFTER', json.dumps(after_rows)[:400])
logs = ''.join((work / f).read_text() for f in os.listdir(work) if f.endswith('.log'))
check('no_traceback_in_server_logs', 'Traceback' not in logs, logs[-200:])
print('SUMMARY pass=%d fail=%d' % (sum(res), len(res) - sum(res))); sys.exit(0 if all(res) else 1)
