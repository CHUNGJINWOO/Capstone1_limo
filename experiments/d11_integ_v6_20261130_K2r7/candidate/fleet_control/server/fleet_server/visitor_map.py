"""[D18] 방문자 안내 페이지에 보여 줄 층 지도와 목적지 표식. 표시만 한다 — 이동 조건(VERIFIED·승인·위치·Lease)은 바꾸지 않는다.

학습 주석
  - 방문자에게는 지도 그림, 그림 크기, 목적지의 **그림 위 화소 위치**만 보낸다. 지도 좌표·해상도·원점·지도 ID·로봇 정보는 보내지 않는다.
  - 표시 정책(서버 시작 옵션 `--visitor-map-policy`):
      verified (기본)  서버가 승인 근거까지 확인한 VERIFIED 지도만
      published        위에 더해, 관리자가 층에 '게시'한 미검증 지도를 '미검증 참고 지도' 표시와 함께
  - 폐기·거부·격리·파일 변조·확인 실패인 지도는 어느 정책에서도 보여 주지 않는다(모르면 숨김).
    원본이 그런 상태인 통합(표시용) 지도도 보여 주지 않고 게시하지 않는다.
  - 어느 지도를 보이나: 게시된 지도(published) → 없으면 그 층의 켜진 목적지가 가장 많이 묶인 검증 지도(같으면 최근 수정).
    지도 버전이 다른 목적지는 그 그림에 표시하지 않는다(다른 지도의 좌표를 겹치면 위치가 틀린다).
"""
import hashlib
import json
import math
import re
import time

POLICIES = ('verified', 'published')
FLOOR_RE = re.compile(r'[A-Za-z0-9_.:-]{1,64}')
UNVERIFIED_LABEL = '미검증 참고 지도'
MAX_SIDE = 8192          # 이보다 큰 지도는 방문자 화면에 내보내지 않는다(휴대전화 메모리)


class VisitorMapMixin:
    def visitor_map_policy(self):
        policy = getattr(self.cfg, 'visitor_map_policy', 'verified')
        return policy if policy in POLICIES else 'verified'

    def _showable_map(self, floor_id, mvid):
        """(지도 행, 검증 여부) 또는 None. 지금 보여 줘도 되는 지도만."""
        reg = self.map_registry
        if reg is None or not isinstance(mvid, str):
            return None
        try:
            row = reg.one('SELECT map_version_id, floor_id, verification_status, content_sha256, pgm_sha256, width, height, resolution, '
                          'origin_x, origin_y, origin_yaw FROM map_versions WHERE map_version_id=?', (mvid,))
            if not row or row['floor_id'] != floor_id or row['verification_status'] not in ('VERIFIED', 'UNVERIFIED'):
                return None
            if self._map_quarantined(mvid) is not False or not self._map_integrity_ok(mvid):
                return None
            if not (0 < row['width'] <= MAX_SIDE and 0 < row['height'] <= MAX_SIDE and row['resolution'] > 0):
                return None
            from .map_derivation import derivation_of
            if derivation_of(reg, mvid) and not self._derivation_source(floor_id, mvid):
                return None                             # 통합 지도는 원본의 그림이다: 원본을 못 보여 주면 통합본도 숨긴다
            verified = row['verification_status'] == 'VERIFIED' and not self._guide_proof_problem(mvid)
        except Exception as e:                          # noqa: BLE001 — 확인 실패는 '보여 주지 않음'
            self._guide_warn('visitor_map', 'map check failed for %s: %s' % (mvid, type(e).__name__))
            return None
        return dict(row), verified

    def _derivation_source(self, floor_id, mvid):
        """mvid가 확인된 통합 지도이고 원본이 지금도 보여 줄 수 있으면 (원본 ID, 원본 내용 해시), 아니면 None."""
        from .map_derivation import derivation_of
        try:
            found = derivation_of(self.map_registry, mvid)
        except Exception as e:                          # noqa: BLE001
            self._guide_warn('visitor_map', 'derivation check failed: %s' % type(e).__name__)
            return None
        shown = found and self._showable_map(floor_id, found['source_map_version_id'])
        if shown and shown[0]['content_sha256'] == found.get('source_content_sha256'):
            return found['source_map_version_id'], found['source_content_sha256']
        return None

    def _published_map(self, floor_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', ('visitor_map:' + floor_id,))
        try:
            record = json.loads(row['v']) if row else None
        except ValueError:
            return None
        return record if isinstance(record, dict) else None

    def _floor_map(self, floor_id):
        """(지도 행, 검증 여부, 그 층의 켜진 목적지) — 보여 줄 지도가 없으면 (None, False, 목적지)."""
        self._ensure_guide_schema()
        dests = self.db.q('SELECT * FROM guide_destinations WHERE enabled=1 AND floor_id=? ORDER BY name', (floor_id,))
        if self.visitor_map_policy() == 'published':
            record = self._published_map(floor_id)
            if record:
                shown = self._showable_map(floor_id, record.get('map_version_id'))
                # 게시한 뒤 같은 ID의 내용이 달라졌으면 게시는 효력이 없다.
                if shown and shown[0]['content_sha256'] == record.get('content_sha256'):
                    return shown[0], shown[1], dests
        counts = {}
        for d in dests:
            count, newest = counts.get(d['map_version_id'], (0, 0.0))
            counts[d['map_version_id']] = (count + 1, max(newest, d['updated_at'] or 0.0))
        for mvid, _ in sorted(counts.items(), key=lambda kv: (kv[1][0], kv[1][1], kv[0]), reverse=True):
            shown = self._showable_map(floor_id, mvid)
            if shown and shown[1]:
                return shown[0], True, dests
        return None, False, dests

    @staticmethod
    def _pixel(row, x, y):
        """map 좌표 [m] → 그림 화소(왼쪽 위 원점). 원점의 회전(yaw)을 반영한다. 그림 밖이면 None."""
        dx, dy = x - row['origin_x'], y - row['origin_y']
        c, s = math.cos(row['origin_yaw']), math.sin(row['origin_yaw'])
        u, v = (c * dx + s * dy) / row['resolution'], (-s * dx + c * dy) / row['resolution']
        px, py = u, row['height'] - v
        tol = 1e-6                                      # 가장자리 칸의 부동소수 오차로 표식이 사라지지 않게
        if not (-tol <= px <= row['width'] + tol and -tol <= py <= row['height'] + tol):
            return None
        return round(min(max(px, 0.0), row['width']), 1), round(min(max(py, 0.0), row['height']), 1)

    def visitor_floor_map(self, floor_id):
        from .service import ApiError
        if not isinstance(floor_id, str) or not FLOOR_RE.fullmatch(floor_id):
            raise ApiError(404, 'unknown_floor', 'no such floor')
        row, verified, dests = self._floor_map(floor_id)
        if row is None:
            return {'floor_id': floor_id, 'map': None, 'markers': [], 'unmapped': len(dests),
                    'notice': '이 층은 표시할 수 있는 지도가 없습니다. 아래 목록에서 목적지를 선택하세요.'}
        markers = []
        bound = {(row['map_version_id'], row['content_sha256'])}
        source = self._derivation_source(floor_id, row['map_version_id'])
        if source:
            bound.add(source)                       # 통합 지도는 원본과 같은 격자: 원본에 결속한 목적지를 함께 표시한다
        for d in dests:
            if (d['map_version_id'], d['map_content_sha256']) not in bound:
                continue
            at = self._pixel(row, d['x'], d['y'])
            if at:
                markers.append({'destination_id': d['destination_id'], 'name': d['name'], 'area_id': d['area_id'], 'px': at[0], 'py': at[1]})
        revision = hashlib.sha256((row['map_version_id'] + '|' + row['pgm_sha256']).encode()).hexdigest()[:16]
        return {'floor_id': floor_id, 'markers': markers, 'unmapped': len(dests) - len(markers),
                'map': {'revision': revision, 'width': row['width'], 'height': row['height'], 'verified': verified,
                        'label': None if verified else UNVERIFIED_LABEL},
                'notice': None if verified else '검증되지 않은 참고 지도입니다. 실제 통로와 다를 수 있습니다.'}

    def visitor_floor_png(self, floor_id):
        from .service import ApiError
        if not isinstance(floor_id, str) or not FLOOR_RE.fullmatch(floor_id):
            raise ApiError(404, 'unknown_floor', 'no such floor')
        row, _, _ = self._floor_map(floor_id)
        if row is None:
            raise ApiError(404, 'no_visitor_map', 'no map to show for this floor')
        try:
            return self.map_registry.render_preview_png(row['map_version_id'])
        except Exception as e:                          # noqa: BLE001
            self._guide_warn('visitor_map', 'render failed: %s' % type(e).__name__)
            raise ApiError(404, 'no_visitor_map', 'no map to show for this floor')

    # ------------------------------------------------------------ 관리자: 게시
    def set_visitor_map(self, principal, body):
        from .service import ApiError
        self._ensure_guide_schema()
        if principal.role != 'admin':
            raise ApiError(403, 'forbidden', 'only an admin may publish a visitor map')
        if not isinstance(body, dict) or set(body) != {'floor_id', 'map_version_id'}:
            raise ApiError(400, 'bad_visitor_map', 'floor_id and map_version_id (or null) required')
        floor_id, mvid = body['floor_id'], body['map_version_id']
        if not isinstance(floor_id, str) or not FLOOR_RE.fullmatch(floor_id):
            raise ApiError(400, 'bad_visitor_map', 'invalid floor_id')
        key = 'visitor_map:' + floor_id
        if mvid is None:
            self.db.x('DELETE FROM meta WHERE k=?', (key,))
            self.db.event('visitor_map', '%s withdrew the published visitor map of %s' % (principal.name, floor_id))
            return self.visitor_map_admin(floor_id)
        if self.visitor_map_policy() != 'published':
            raise ApiError(409, 'visitor_map_policy_verified',
                           '지금 서버는 검증(VERIFIED) 지도만 방문자에게 보여 줍니다. 미검증 지도 게시는 --visitor-map-policy published 에서만 됩니다')
        shown = self._showable_map(floor_id, mvid)
        if not shown:
            raise ApiError(409, 'map_not_showable', '그 층의 지도가 아니거나 폐기·거부·격리·파일 확인 실패인 지도입니다(통합 지도는 원본 지도 포함)')
        self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)',
                  (key, json.dumps({'map_version_id': mvid, 'content_sha256': shown[0]['content_sha256'], 'by': principal.name, 'at': time.time()})))
        self.db.event('visitor_map', '%s published %s to visitors of %s (%s)' % (principal.name, mvid, floor_id,
                                                                                'VERIFIED' if shown[1] else UNVERIFIED_LABEL))
        return self.visitor_map_admin(floor_id)

    def visitor_map_admin(self, floor_id):
        """관리 화면용: 정책, 게시 기록, 지금 방문자에게 보이는 지도(ID 포함)."""
        from .service import ApiError
        if not isinstance(floor_id, str) or not FLOOR_RE.fullmatch(floor_id):
            raise ApiError(400, 'bad_visitor_map', 'invalid floor_id')
        row, verified, dests = self._floor_map(floor_id)
        record = self._published_map(floor_id)
        view = self.visitor_floor_map(floor_id)
        return {'floor_id': floor_id, 'policy': self.visitor_map_policy(), 'published': record and record.get('map_version_id'),
                'shown_map_version_id': row and row['map_version_id'], 'shown_verified': bool(row) and verified,
                'markers': len(view['markers']), 'unmapped': view['unmapped'], 'destinations': len(dests)}
