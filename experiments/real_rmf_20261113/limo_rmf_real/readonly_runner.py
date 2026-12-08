"""Read-only runner for the real LIMO. Subclass of the existing MissionRunner: same interface the fleet adapter uses, but it can NEVER
create/cancel a mission, take a control lease, or move the robot. It only polls the Mission Manager robot state (viewer token) and
checks that the robot's SLAM frame is the frame of the saved map the RMF graph was built on.

Frame guard: the real Agent reports poses in the SLAM `map` frame of the CURRENT session; every fresh mapping session starts a new frame
at the robot start pose. The graph is valid only for the frame of map_002. The live map meta (resolution, origin, width, height) equals
the saved map only when the robot is localized ON that saved map. Otherwise the pose is withheld from the adapter (status FRAME_MISMATCH)
and the link is RECONCILIATION_REQUIRED, so the robot is never registered or tracked in a wrong frame.
"""
import copy
import time

from limo_rmf_adapter.runner import MissionRunner, LINK_RECONCILE, LINK_OK, LINK_ROBOT_OFFLINE, LINK_OFFLINE
from limo_rmf_adapter.mission_client import MissionApiError
from .frame_guard import FrameGuard, meta_matches   # meta_matches re-exported for callers/tests

READ_ONLY_REASON = 'read-only real profile: RMF tasks are rejected and no mission/lease/motion is ever issued'


class ReadOnlyRunner(MissionRunner):
    JUMP_M = 0.75            # pose change between two consecutive samples that a stationary/slow (<=0.15 m/s) robot cannot make
    JUMP_MIN_DT = 0.0

    def __init__(self, client, robot_id, state_path, log=print, expected_map=None, map_poll_s=3.0, confirmation_path=None, guard=None, **kw):
        kw['use_lease'] = False
        super().__init__(client, robot_id, state_path, log=log, **kw)
        if not expected_map:
            raise ValueError('expected_map is required (the frame guard must not be disabled)')
        self.expected_map, self.map_poll_s = expected_map, map_poll_s
        if guard is None:
            if not confirmation_path:
                raise ValueError('confirmation_path is required (localization confirmation must not be disabled)')
            guard = FrameGuard(expected_map, confirmation_path, log=log)
        self.guard, self._last_pose = guard, None
        self.frame_ok, self.frame_reason, self._map_t, self._frame_logged = False, 'not checked yet', 0.0, None

    # ---- the only network activity: GET robot, GET map.json (both viewer-level)
    def _check_frame(self):
        if time.monotonic() - self._map_t < self.map_poll_s:
            return
        self._map_t = time.monotonic()
        ok, d = self._comm(self.c._req, 'GET', f'/robots/{self.robot_id}/map.json')
        if not ok:
            return
        try:
            meta, ver = (d[1] or {}).get('meta'), (d[1] or {}).get('version')
        except Exception:
            meta, ver = None, None
        self.frame_ok, self.frame_reason = self.guard.check(self.c, self.robot_id, self.robot, meta, ver)

    def _jump_check(self, robot):
        """A pose that teleports (AMCL re-localised elsewhere / SLAM loop closure / new frame) invalidates the localization confirmation."""
        pose = ((robot.get('state') or {}).get('pose')) or {}
        if pose.get('status') != 'OK' or 'x' not in pose:
            return
        cur = (float(pose['x']), float(pose['y']))
        if self._last_pose is not None and ((cur[0] - self._last_pose[0]) ** 2 + (cur[1] - self._last_pose[1]) ** 2) ** 0.5 > self.JUMP_M:
            self.guard.trip(f'pose jump {((cur[0] - self._last_pose[0]) ** 2 + (cur[1] - self._last_pose[1]) ** 2) ** 0.5:.2f} m between samples')
            self._map_t = 0.0                                       # re-evaluate immediately
        self._last_pose = cur

    def _tick(self):
        ok, robot = self._comm(self.c.get_robot, self.robot_id)
        if not ok:
            return
        self.robot = robot
        self._jump_check(robot)
        try:
            self._check_frame()
        except MissionApiError as e:       # e.g. 404 no map uploaded yet
            self.frame_ok, self.frame_reason = False, f'map unavailable: {e.code}'
        with self.lock:
            prev = self.link
            self.robot = robot
            if not robot.get('online'):
                self.link = LINK_ROBOT_OFFLINE
            elif not self.frame_ok or robot.get('reconciliation_required') or not robot.get('reconciled', True):
                self.link = LINK_RECONCILE
            else:
                self.link = LINK_OK
            if prev != self.link:
                self._ev('link', f'{prev} -> {self.link}' + ('' if self.frame_ok else f' (frame guard: {self.frame_reason})'))
            key = (self.frame_ok, self.frame_reason)
            if key != self._frame_logged:
                self._frame_logged = key
                self._ev('frame', 'frame guard OK: map content == saved map AND localization confirmed' if self.frame_ok else f'frame guard BLOCKING: {self.frame_reason}')

    def snapshot(self):
        s = super().snapshot()
        s['frame_ok'], s['frame_reason'] = self.frame_ok, self.frame_reason
        if not self.frame_ok and s.get('robot'):
            r = copy.deepcopy(s['robot'])
            pose = ((r.get('state') or {}).get('pose'))
            if isinstance(pose, dict):
                pose['status'] = 'FRAME_MISMATCH'          # LimoCommandHandle.current_nav2_pose() only accepts status == 'OK'
            s['robot'] = r
        return s

    # ---- everything that could move the robot is disabled
    def check_available_now(self):
        return False, READ_ONLY_REASON

    def follow_path(self, goals, cb):
        self.last_error = READ_ONLY_REASON
        self._ev('refused', f'follow_path refused ({len(goals)} goals): {READ_ONLY_REASON}')
        cb.done(self.gen, False, READ_ONLY_REASON)

    def stop(self):
        pass                                                # no mission can exist, nothing to cancel
