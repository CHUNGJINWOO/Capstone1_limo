"""[D18] SAVE → 층 지도 → 목적지 → 방문객 지도 연결 시험 (가상망 Local ns, API 수준).

실제: Fleet 서버 + 분산 Robot Agent + 목표 게이트 + slam_toolbox + map_saver_cli + Map Registry.
모의·기록: Mock 로봇 + 기록 LiDAR bag. 브라우저·실차 아님. 로봇을 움직이지 않는다(arm 하지 않음).

학습 주석: 화면이 하는 요청을 같은 API로 순서대로 보낸다. 각 단계가 앞 단계의 결과(지도 버전 ID → 목적지 → 방문객 표식)를 그대로 쓰므로,
어느 한 연결이 끊기면 뒤 항목이 실패한다.
"""
import hashlib
import json
import re
import urllib.error
import urllib.request
from pathlib import Path

import fleet_scenario as fs

SESSION = 'vsave-visitor-session-000001'


class Fleet(fs.Fleet):
    def start_server(self, gate=True):
        import time
        cmd = ['python3', '-s', '-m', 'fleet_server', 'serve', '--data-dir', str(self.tmp / 'data'), '--bind', '127.0.0.1',
               '--port', str(fs.PORT), '--visitor-port', str(fs.VPORT), '--visitor-map-policy', 'published', '--central-goal-gate']
        self.server = self.spawn('server', cmd)
        end = time.time() + 15
        while time.time() < end:
            if self.api('GET', '/health', None)[0] == 200:
                return True
            time.sleep(0.2)
        return False

    def save(self, lease, map_name, floor=None, timeout=60):
        """SAVE 요청과 결과 대기. 기존 op()는 첫 인자 이름이 name이라 지도 이름(name)을 함께 넘길 수 없다."""
        body = {'op': 'save', 'lease_epoch': lease['epoch'], 'name': map_name, **({'floor_id': floor} if floor else {})}
        st, r = self.api('POST', '/robots/limo/distributed-op', 'admin', body)
        if st != 202:
            return st, r
        cid = r['command_id']
        done = self.wait(lambda: (lambda c: c if c.get('status') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'EXPIRED') else None)(
            self.api('GET', f'/robots/limo/distributed-op/{cid}', 'admin')[1]), timeout)
        return st, done or {'status': 'TIMEOUT'}

    def visitor(self, method, path, token, body=None):
        req = urllib.request.Request(f'http://127.0.0.1:{fs.VPORT}/api/v1{path}', method=method,
                                     data=None if body is None else json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json', 'Authorization': 'Visitor ' + token,
                                              'X-Visitor-Session': SESSION})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                data = r.read()
                return r.status, (json.loads(data) if r.headers.get('Content-Type', '').startswith('application/json') else data)
        except urllib.error.HTTPError as e:
            try:
                return e.code, json.loads(e.read())
            except ValueError:
                return e.code, {}


def read_pgm(path):
    data = Path(path).read_bytes()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', data)
    w, h = int(m.group(1)), int(m.group(2))
    return w, h, data[m.end():m.end() + w * h], hashlib.sha256(data).hexdigest()


def free_candidates(w, h, pixels, margin=5):
    """주변이 모두 빈 칸(>=250)인 화소를 빈 칸의 무게중심에서 가까운 순으로."""
    free = [(i % w, i // w) for i in range(w * h) if pixels[i] >= 250]
    if not free:
        return []
    cx, cy = sum(p[0] for p in free) / len(free), sum(p[1] for p in free) / len(free)
    out = []
    for px, py in sorted(free[::3], key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2):
        if margin <= px < w - margin and margin <= py < h - margin and all(
                pixels[(py + dy) * w + px + dx] >= 250 for dy in range(-margin, margin + 1) for dx in range(-margin, margin + 1)):
            out.append((px, py))
        if len(out) >= 40:
            break
    return out


def maps_of(f, floor):
    st, body = f.api('GET', f'/map-registry/maps?floor_id={floor}', 'admin')
    return st, body.get('maps', [])


def run(d, out):
    f = Fleet(d, out)
    try:
        import time
        if not (d.ready() and fs.processes_running(d, f)):
            return
        view = f.wait(lambda: (lambda r: r if r.get('distributed', {}) and r['distributed'].get('central') == 'ONLINE'
                               and r['distributed'].get('edge') == 'ONLINE' else None)(f.robot()), 40)
        if not d.check('fleet_distributed_view_online', bool(view), view and view['distributed'].get('block_reasons')):
            return
        t0 = time.time()
        made = [f.api('POST', f'/map-registry/{kind}', 'admin', body) for kind, body in (
            ('facilities', {'facility_id': 'fac', 'name': 'Test Campus'}),
            ('buildings', {'building_id': 'bld', 'facility_id': 'fac', 'name': 'Test Hall'}),
            ('floors', {'floor_id': 'fl1', 'building_id': 'bld', 'level_name': 'L1'}))]
        if not d.check('building_and_floor_registered_by_api', all(st in (200, 201) for st, _ in made), made):
            return
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        if not d.check('lease_acquired', st == 200 and lease.get('epoch'), lease):
            return
        st, link = f.api('POST', '/visitor-links', 'admin', {'label': 'vsave', 'ttl_s': 600})
        token = link.get('token', '')
        d.check('visitor_link_issued', st in (200, 201) and bool(token), st)     # 토큰 값은 기록하지 않는다

        # 1) 층 없이 SAVE: Central 파일만, 등록하지 않는다
        gate_ok = f.wait(lambda: (d.gate or {}).get('state') == 'IDLE' and (d.gate or {}).get('mapping') in ('IDLE', 'STOPPED', 'PAUSED'), 20)
        d.check('gate_ready_for_save', bool(gate_ok), {k: (d.gate or {}).get(k) for k in ('state', 'mapping', 'block_reasons')})
        st, r = f.save(lease, 'vsave_nofloor')
        d.check('save_without_floor_succeeds', st == 202 and r.get('status') == 'SUCCEEDED', (st, r))
        d.check('save_without_floor_registers_nothing', maps_of(f, 'fl1') == (200, []), maps_of(f, 'fl1'))
        d.check('visitor_has_no_map_yet', f.visitor('GET', '/visitor/floors/fl1/map', token)[1].get('map', 'missing') is None,
                f.visitor('GET', '/visitor/floors/fl1/map', token))

        # 2) 층을 골라 SAVE: Agent가 올려 UNVERIFIED로 등록
        st, r = f.save(lease, 'vsave_fl1', 'fl1')
        detail = str(r.get('detail', ''))
        found = re.search(r'saved (\S+) · registered (\S+) ', detail)
        if not d.check('save_with_floor_registered', st == 202 and r.get('status') == 'SUCCEEDED' and bool(found), (st, r)):
            return
        base, mvid = found.group(1), found.group(2)
        st, maps = maps_of(f, 'fl1')
        row = next((m for m in maps if m.get('map_version_id') == mvid), {})
        d.check('floor_list_shows_new_unverified_version', st == 200 and len(maps) == 1 and row.get('verification_status') == 'UNVERIFIED'
                and row.get('source_mode') == 'SLAM_SAVED_BUNDLE', (st, len(maps), row.get('verification_status'), row.get('source_mode')))
        enc = mvid.replace('#', '%23')
        st, png = f.api('GET', f'/map-registry/maps/{enc}/preview.png', 'admin', raw=True)
        d.check('registered_preview_png', st == 200 and bytes(png)[:4] == b'\x89PNG', st)
        st, meta = f.api('GET', f'/map-registry/maps/{enc}', 'admin')
        meta = meta.get('map', meta)
        pgm_path = Path(base if base.endswith('.pgm') else base + '.pgm')
        if not d.check('saved_files_on_central', pgm_path.is_file() and pgm_path.with_suffix('.yaml').is_file(), str(pgm_path)):
            return
        w, h, pixels, sha = read_pgm(pgm_path)
        # 조회 API는 파일 해시를 내보내지 않으므로 서버 저장소의 번들 파일을 직접 비교한다.
        stored = [hashlib.sha256(p.read_bytes()).hexdigest() for p in (f.tmp / 'data/map_store/bundles').glob('*/map.pgm')]
        d.check('registry_holds_the_gate_saved_raster', stored == [sha] and meta.get('width') == w and meta.get('height') == h,
                {'file': [sha[:12], w, h], 'registry': [[s[:12] for s in stored], meta.get('width'), meta.get('height')]})

        # 3) 로봇 없이 등록 지도 좌표로 목적지 추가
        origin = meta.get('origin') or [meta.get('origin_x'), meta.get('origin_y')]
        if not d.check('registry_metadata_complete', meta.get('resolution') and None not in origin[:2], {k: meta.get(k) for k in ('resolution', 'origin', 'origin_x', 'origin_y')}):
            return
        res, ox, oy = float(meta['resolution']), float(origin[0]), float(origin[1])
        chosen = dest = last = None
        for px, py in free_candidates(w, h, pixels):
            x, y = ox + (px + 0.5) * res, oy + (h - py - 0.5) * res
            st, last = f.api('POST', '/guide/destinations', 'admin', {'name': '시험 목적지', 'map_version_id': mvid, 'x': round(x, 3), 'y': round(y, 3)})
            if st == 201:
                chosen, dest = (px, py), last
                break
        if not d.check('destination_added_on_saved_map', bool(dest), {'size': [w, h], 'last': last}):
            return

        # 4) 게시 → 방문객 지도와 표식
        d.check('visitor_map_hidden_before_publish', f.visitor('GET', '/visitor/floors/fl1/map', token)[1].get('map', 'missing') is None, None)
        st, admin = f.api('POST', '/guide/visitor-map', 'admin', {'floor_id': 'fl1', 'map_version_id': mvid})
        d.check('admin_published_saved_map', st == 200 and admin.get('shown_map_version_id') == mvid and admin.get('shown_verified') is False, (st, admin))
        st, seen = f.visitor('GET', '/visitor/floors/fl1/map', token)
        marks = seen.get('markers', [])
        d.check('visitor_sees_labelled_map', st == 200 and (seen.get('map') or {}).get('label') == '미검증 참고 지도'
                and (seen['map']['width'], seen['map']['height']) == (w, h), (st, seen.get('map')))
        ok = len(marks) == 1 and abs(marks[0]['px'] - (chosen[0] + 0.5)) <= 1.0 and abs(marks[0]['py'] - (chosen[1] + 0.5)) <= 1.0
        d.check('marker_at_chosen_pixel_on_free_cell', ok and pixels[int(marks[0]['py']) * w + int(marks[0]['px'])] >= 250,
                {'chosen': chosen, 'marker': marks[:1]})
        st, png = f.visitor('GET', '/visitor/floors/fl1/map.png', token)
        d.check('visitor_map_png', st == 200 and bytes(png)[:4] == b'\x89PNG', st)

        # 5) 이동 조건은 그대로
        st, items = f.visitor('GET', '/visitor/destinations?floor_id=fl1', token)
        item = (items.get('destinations') or [{}])[0]
        d.check('destination_listed_but_unavailable', item.get('available') is False, item)
        before = f.api('GET', '/missions', 'admin')
        st, req = f.visitor('POST', '/visitor/requests', token, {'destination_id': item.get('destination_id')})
        after = f.api('GET', '/missions', 'admin')
        d.check('visitor_request_unavailable_and_no_mission', req.get('status') == 'UNAVAILABLE' and before == after and before[0] == 200,
                (st, req.get('status'), before[0], after[0]))

        # 6) 같은 이름 SAVE는 덮어쓰지 않는다
        st, r = f.save(lease, 'vsave_fl1', 'fl1')
        d.check('same_name_save_rejected_and_list_unchanged', r.get('status') != 'SUCCEEDED' and len(maps_of(f, 'fl1')[1]) == 1
                and read_pgm(pgm_path)[3] == sha, r)
        st, admin = f.api('POST', '/guide/visitor-map', 'admin', {'floor_id': 'fl1', 'map_version_id': None})
        d.check('withdraw_hides_map', st == 200 and f.visitor('GET', '/visitor/floors/fl1/map', token)[1].get('map', 'missing') is None, st)
        d.check('no_wheel_motion_during_whole_scenario', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    finally:
        f.close()
