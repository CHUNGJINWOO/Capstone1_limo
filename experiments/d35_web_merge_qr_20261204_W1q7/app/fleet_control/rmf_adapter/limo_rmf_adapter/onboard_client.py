"""Bundle5 client for a separately verified graph, using the existing Fleet HTTP API."""
import math
from urllib.parse import quote, urlencode

from .mission_client import MissionApiError, MissionApiUnavailable, MissionClient


def value_is_finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def confirmed_pose(robot, map_version):
    state = robot.get('state') or {}
    pose = state.get('pose') or {}
    nav = robot.get('navigation') or {}
    age = robot.get('state_age_s')
    pose_age = pose.get('age_s')
    if (robot.get('online') is True and robot.get('reconciled') is True
            and not robot.get('reconciliation_required')
            and value_is_finite(age) and value_is_finite(pose_age)
            and min(age, pose_age) >= 0 and age + pose_age <= 2.0
            and nav.get('localized') is True and nav.get('map_version_id') == map_version
            and nav.get('map_verified') is True and state.get('localization_status') == 'CONFIRMED'
            and state.get('localization_map_version_id') == map_version
            and pose.get('frame_id') == 'map' and pose.get('status') == 'OK'
            and all(value_is_finite(pose.get(k)) for k in ('x', 'y', 'yaw_rad'))):
        return pose['x'], pose['y'], pose['yaw_rad']
    return None


class OnboardMissionClient(MissionClient):
    def __init__(self, base_url, token_file, map_version, bundle_sha256, *, test_admission_fence=False):
        super().__init__(base_url, token_file)
        if not isinstance(map_version, str) or not map_version or not isinstance(bundle_sha256, str) or len(bundle_sha256) != 64:
            raise ValueError('a reviewed graph requires an exact map version and bundle hash')
        self.map_version = map_version
        self.bundle_sha256 = bundle_sha256
        self.uncertain_key = None
        self.test_admission_fence = test_admission_fence

    def check_bundle(self):
        path = '/map-registry/maps/' + quote(self.map_version, safe='')
        data = self._req('GET', path)[1]['map']
        if (data['map_version_id'] != self.map_version or data['bundle_sha256'] != self.bundle_sha256
                or data['verification_status'] != 'VERIFIED' or data['quarantine']['is_quarantined']):
            raise MissionApiError(409, 'rmf_graph_bundle_mismatch', 'requested graph is not bound to a verified bundle')
        return data

    def ready(self, robot_id, principal, epoch):
        robot = self.get_robot(robot_id)
        agent = robot.get('agent') or {}
        if agent.get('navigation_profile') != 'onboard_nav':
            raise MissionApiError(409, 'navigation_not_enabled', 'onboard NAV profile is unavailable')
        if confirmed_pose(robot, self.map_version) is None:
            raise MissionApiError(409, 'rmf_map_or_pose_unconfirmed', 'exact verified map and fresh confirmed pose required')
        state = robot['state']
        nav2 = state.get('nav2') or {}
        execution = state.get('execution') or {}
        goals = execution.get('nav2_goals') or {}
        if (nav2.get('action_server_ready') is not True or nav2.get('status') != 'READY'
                or goals.get('known') is not True or goals.get('active_count') != 0 or execution.get('active') is not None):
            raise MissionApiError(409, 'rmf_nav2_not_ready', 'fresh, ready and idle Nav2 required')
        lease = robot.get('lease') or {}
        if type(epoch) is not int or lease.get('epoch') != epoch or lease.get('owner') != principal:
            raise MissionApiError(409, 'lease_required', 'runner lease epoch and owner must match server')
        self.check_bundle()
        return robot['navigation']['request_id']

    def create_bound_mission(self, robot_id, goal, key, note, principal, epoch):
        if self.uncertain_key:
            if self.uncertain_key != key:
                raise MissionApiUnavailable('an earlier mission outcome is unknown')
            found = next((m for m in self.list_missions(robot_id, limit=200) if
                          m.get('idempotency_key') == key and m.get('created_by') == principal), None)
            if found is None:
                raise MissionApiUnavailable('mission receipt not reconciled')
            self.uncertain_key = None
            return found, False
        request_id = self.ready(robot_id, principal, epoch)
        qs = urlencode({'x': goal['x'], 'y': goal['y']})
        checked = self._req('GET', f'/robots/{quote(robot_id,safe="")}/goal-check?{qs}')[1]
        if checked.get('map_version_id') != self.map_version or checked.get('localized') is not True or checked.get('ok') is not True:
            raise MissionApiError(409, 'rmf_goal_check_refused', 'goal did not pass on the graph map version')
        if self.ready(robot_id, principal, epoch) != request_id:
            raise MissionApiError(409, 'rmf_navigation_request_changed', 'navigation changed during goal check')
        body = {'robot_id': robot_id, 'type': 'navigate_to_pose', 'goal': goal, 'idempotency_key': key,
                'note': note, 'lease_epoch': epoch}
        if self.test_admission_fence:
            body.update(expected_map_version_id=self.map_version, expected_navigation_request_id=request_id)
        try:
            status, view = self._req('POST', '/missions', body)
        except MissionApiUnavailable:
            self.uncertain_key = key
            raise
        return view, status == 201
