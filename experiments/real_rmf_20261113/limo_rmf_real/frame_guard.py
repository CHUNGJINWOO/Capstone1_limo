"""Frame / map identity guard for the read-only real-LIMO RMF adapter.

The RMF graph is valid ONLY in the coordinate frame of the saved map_002 (run_010 session). A robot must be treated as "in that frame"
only when ALL of these hold (each one alone is NOT enough):

 1. meta      live map meta (resolution/origin/size/frame) == expected_map            (cheap, necessary, NOT sufficient: a different
                                                                                      map of the same size passes it)
 2. content   SHA-256 of the canonical live map CONTENT (free/occupied/unknown cells, from the Mission Manager's map.png) ==
              expected_map.content_sha256 (saved-map identity). Same meta + different content => BLOCKED.
 3. localization confirmation (operator): a confirmation file written by tools/confirm_localization.py after the operator checked in
              RViz that the live scan overlays the saved map at the robot's pose. Equal metadata and equal hash do NOT prove that the
              robot was initialised at the right place on the map (AMCL can sit at a wrong, symmetric pose of the right map), so this
              condition is separate. The confirmation is bound to: map_id + content hash, the Agent's boot_id (a robot/Agent restart
              invalidates it), and a maximum age. A pose jump (see ReadOnlyRunner) latches the guard until a NEWER confirmation exists.

Nothing here writes to the robot or the Mission Manager (only GET with the viewer token).
"""
import json
import os
import time
import urllib.error
import urllib.request

from . import map_identity as mi

CONFIRM_SCHEMA = 1
DEFAULT_MAX_CONFIRM_AGE_S = 4 * 3600


def meta_matches(meta, exp):
    """meta: Mission Manager map.json['meta']; exp: config['expected_map']. Returns (ok, reason)."""
    if not isinstance(meta, dict):
        return False, 'no map meta'
    try:
        if abs(float(meta['resolution']) - exp['resolution']) > 1e-6:
            return False, f"resolution {meta['resolution']} != {exp['resolution']}"
        if int(meta['width']) != exp['width'] or int(meta['height']) != exp['height']:
            return False, f"size {meta['width']}x{meta['height']} != {exp['width']}x{exp['height']}"
        tol = exp.get('origin_tol_m', 0.026)
        if abs(float(meta['origin_x']) - exp['origin'][0]) > tol or abs(float(meta['origin_y']) - exp['origin'][1]) > tol:
            return False, f"origin ({meta['origin_x']:.3f},{meta['origin_y']:.3f}) != ({exp['origin'][0]},{exp['origin'][1]})"
        if abs(float(meta.get('origin_yaw', 0.0))) > 1e-6:
            return False, f"origin yaw {meta.get('origin_yaw')} != 0"
        if meta.get('frame_id', 'map') != 'map':
            return False, f"frame_id {meta.get('frame_id')} != map"
    except (KeyError, TypeError, ValueError) as e:
        return False, f'unparsable map meta: {type(e).__name__}'
    return True, ''


def evaluate_confirmation(conf, exp, boot_id, now, max_age_s=DEFAULT_MAX_CONFIRM_AGE_S, trip_t=0.0):
    """Pure function. conf: parsed confirmation JSON or None. Returns (ok, reason)."""
    if not isinstance(conf, dict):
        return False, 'no localization confirmation (run tools/confirm_localization.py after checking the scan overlay in RViz)'
    try:
        if conf.get('schema') != CONFIRM_SCHEMA:
            return False, 'confirmation schema mismatch'
        if conf.get('content_sha256') != exp.get('content_sha256') or conf.get('map_id') != exp.get('map_id'):
            return False, 'confirmation is for a different map (map_id/content hash differ)'
        if not boot_id or conf.get('agent_boot_id') != boot_id:
            return False, 'confirmation belongs to a previous Agent boot (robot/Agent restarted: localization must be confirmed again)'
        t = float(conf['confirmed_at'])
    except (KeyError, TypeError, ValueError):
        return False, 'unparsable confirmation'
    if t > now + 60:
        return False, 'confirmation is dated in the future'
    if now - t > max_age_s:
        return False, f'confirmation older than {max_age_s / 3600:.1f} h'
    if t <= trip_t:
        return False, 'pose-jump guard tripped after the last confirmation: confirm localization again'
    return True, ''


def load_confirmation(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_confirmation(path, exp, boot_id, pose, operator_note, now=None, method='rviz_scan_overlay'):
    """Used by tools/confirm_localization.py only. pose: dict(x,y,yaw_rad) at confirmation time (informational + jump reference)."""
    rec = {'schema': CONFIRM_SCHEMA, 'map_id': exp['map_id'], 'content_sha256': exp['content_sha256'], 'agent_boot_id': boot_id,
           'confirmed_at': time.time() if now is None else now, 'method': method, 'operator_note': operator_note,
           'pose_at_confirmation': pose}
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(rec, f, indent=1)
    os.chmod(tmp, 0o600)
    os.replace(tmp, path)
    return rec


class FrameGuard:
    """Stateful wrapper around the checks. `check(client, robot_id, robot)` -> (ok, reason); read-only network access."""

    def __init__(self, expected_map, confirmation_path, max_confirm_age_s=DEFAULT_MAX_CONFIRM_AGE_S, png_poll_s=15.0, log=print):
        for k in ('content_sha256', 'map_id'):
            if not expected_map.get(k):
                raise ValueError(f'expected_map.{k} is required (content-based map identity must not be disabled)')
        self.exp, self.conf_path, self.max_age, self.png_poll_s, self.log = expected_map, confirmation_path, max_confirm_age_s, png_poll_s, log
        self._png_ver, self._png_t, self._png_ok, self._png_reason = None, 0.0, False, 'map content not checked yet'
        self.trip_t = 0.0
        self.live_hash = None

    def trip(self, why):
        """Latch: pose jump or similar. Requires a confirmation dated AFTER this moment."""
        self.trip_t = time.time()
        self.log(f'frame guard LATCHED: {why}')

    def _fetch_png(self, client, robot_id):
        req = urllib.request.Request(f'{client.base}/api/v1/robots/{robot_id}/map.png', headers={'Authorization': 'Bearer ' + client._token()})
        with urllib.request.urlopen(req, timeout=client.timeout) as r:
            return r.read(), r.headers.get('X-Map-Version')

    def _content(self, client, robot_id, version):
        now = time.monotonic()
        if version == self._png_ver and now - self._png_t < self.png_poll_s and self._png_ver is not None:
            return self._png_ok, self._png_reason
        try:
            raw, hv = self._fetch_png(client, robot_id)
            canon = mi.canonical_from_png_bytes(raw)
            h = mi.content_sha256(canon)
            self.live_hash = h
            if h == self.exp['content_sha256']:
                self._png_ok, self._png_reason = True, ''
            else:
                exp_shape = tuple(self.exp.get('shape') or ())
                n = 'shape differs' if exp_shape and tuple(canon.shape) != exp_shape else 'cells differ'
                self._png_ok, self._png_reason = False, f'map CONTENT differs from saved {self.exp["map_id"]} (live sha {h[:12]}, {n})'
        except (urllib.error.URLError, OSError, ValueError, Exception) as e:   # unknown => not verified => block
            self._png_ok, self._png_reason = False, f'map content unverifiable: {type(e).__name__}'
        self._png_ver, self._png_t = version, now
        return self._png_ok, self._png_reason

    def check(self, client, robot_id, robot, meta, version):
        ok, why = meta_matches(meta, self.exp)
        if not ok:
            return False, f'meta: {why}'
        ok, why = self._content(client, robot_id, version)
        if not ok:
            return False, why
        boot = ((robot or {}).get('agent') or {}).get('boot_id')
        return evaluate_confirmation(load_confirmation(self.conf_path), self.exp, boot, time.time(), self.max_age, self.trip_t)
