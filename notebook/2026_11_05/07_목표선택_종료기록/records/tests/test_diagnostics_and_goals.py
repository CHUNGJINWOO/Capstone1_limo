"""실제 메서드를 주입 데이터로 검사한다. Gazebo·실물 주행 시험과 구분한다."""
import json
from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from limo_auto_mapping.server import MappingServer, MappingFailure
from limo_auto_mapping.explorer import FrontierExplorer
import limo_auto_mapping.server as server_module


class Logger:
    def __init__(self):
        self.entries = []

    def info(self, value):
        self.entries.append(value)

    warning = warn = error = info


def stamp(seconds):
    sec = int(seconds)
    return Time(sec=sec, nanosec=int(round((seconds-sec)*1e9)))


def health_node(monkeypatch):
    monkeypatch.setattr(server_module.time, 'monotonic', lambda: 100.)
    node = NS()
    logger = Logger()
    node.get_logger = lambda: logger
    node.param = lambda name: {'data_timeout_sec': 5., 'base_frame': 'base_link'}[name]
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=100_000_000_000))
    node.samples = {
        k: (NS(header=NS(frame_id='map' if k != 'scan' else 'laser_link', stamp=stamp(100.)),
               ranges=[1.], range_min=.1, range_max=10.), 100.)
        for k in ('map', 'costmap', 'scan')
    }
    node.health_log_code = None
    node.health_log_at = float('-inf')
    node.last_health_issue = 'NOT_CHECKED'
    node.health_failure = lambda *a: MappingServer.health_failure(node, *a)
    node.robot_pose = lambda frame: (0., 0.)
    node.tf = NS(lookup_transform=lambda *a: None)
    return node, logger


@pytest.mark.parametrize('failure,code,detail', [
    ('missing', 'INPUT_MISSING', '/scan'),
    ('receipt', 'INPUT_STALE', 'receipt_age=6.000'),
    ('stamp', 'STAMP_OUT_OF_RANGE', 'age=6.000'),
    ('future', 'STAMP_OUT_OF_RANGE', 'age=-1.000'),
    ('invalid', 'SCAN_INVALID', '/scan'),
    ('robot_tf', 'ROBOT_TF_UNAVAILABLE', 'source=base_link'),
    ('scan_tf', 'SCAN_TF_UNAVAILABLE', 'source=laser_link'),
    ('frame', 'FRAME_MISMATCH', 'costmap=odom'),
])
def test_ready_reports_actual_failed_check(monkeypatch, failure, code, detail):
    node, logger = health_node(monkeypatch)
    msg = node.samples['scan'][0]
    if failure == 'missing':
        del node.samples['scan']
    elif failure == 'receipt':
        node.samples['scan'] = (msg, 94.)
    elif failure == 'stamp':
        msg.header.stamp = stamp(94.)
    elif failure == 'future':
        msg.header.stamp = stamp(101.)
    elif failure == 'invalid':
        msg.ranges = [float('inf'), float('nan'), 20.]
    elif failure == 'robot_tf':
        def fail(_):
            raise RuntimeError('Stale robot TF age=6')
        node.robot_pose = fail
    elif failure == 'scan_tf':
        def fail(*_):
            raise RuntimeError('extrapolation into the past')
        node.tf.lookup_transform = fail
    else:
        node.samples['costmap'][0].header.frame_id = 'odom'
    assert not MappingServer.ready(node)
    assert node.last_health_issue.startswith(code + ':')
    assert detail in node.last_health_issue
    assert node.last_health_issue in logger.entries
    if failure == 'scan_tf':
        assert 'request=100.000000000' in node.last_health_issue
        assert 'extrapolation into the past' in node.last_health_issue


def test_health_warning_throttles_but_recovery_is_logged(monkeypatch):
    node, logger = health_node(monkeypatch)
    msg, received = node.samples.pop('scan')
    assert not MappingServer.ready(node)
    assert not MappingServer.ready(node)
    assert len(logger.entries) == 1
    node.samples['scan'] = (msg, received)
    assert MappingServer.ready(node)
    assert node.last_health_issue == ''
    assert logger.entries[-1].startswith('INPUTS_READY')


def test_readiness_timeout_preserves_reason(monkeypatch):
    node, _ = health_node(monkeypatch)
    node.ready = MappingServer.ready.__get__(node)
    del node.samples['scan']
    node.check = lambda: None
    # timeout < 0은 실제 대기 없이 timeout 분기를 재현하기 위한 시험 입력이다.
    with pytest.raises(MappingFailure, match='Input readiness timeout: INPUT_MISSING'):
        MappingServer.until(node, node.ready, -1)


def explorer_node(pose):
    logger = Logger()
    n = NS(token=7, finished=False, target=(.1, 0.), goal_start_robot=(0., 0.),
           goal_history={}, nav_goal=object(), canceling=False,
           total_dispatched_goals=1, status=NS(publish=lambda msg: None),
           timer=NS(cancel=lambda: None), started_at=0., probe_handle=None)
    n.get_logger = lambda: logger
    n.param = lambda key: {'min_progress_distance': .05, 'cooldown_sec': 10.,
                          'max_goal_retries': 3, 'blacklist_radius': .2}[key]
    n.pose = lambda: pose
    for method in ('event', 'exclude_goal', 'finish', 'is_goal_excluded'):
        setattr(n, method, getattr(FrontierExplorer, method).__get__(n))
    return n, logger


def response(status):
    return NS(result=lambda: NS(status=status))


def test_success_with_failed_tf_is_unmeasured_not_zero_displacement():
    node, logger = explorer_node(None)
    def fail():
        raise RuntimeError('missing map TF')
    node.pose = fail
    FrontierExplorer.on_result(node, response(GoalStatus.STATUS_SUCCEEDED))
    assert node.finished
    assert not node.goal_history
    events = [json.loads(s.split('EXPLORE_EVENT ', 1)[1])
              for s in logger.entries if s.startswith('EXPLORE_EVENT ')]
    assert events[0]['displacement_m'] is None
    assert 'missing map TF' in events[0]['pose_error']
    assert events[-1]['status'] == 'exploration_error'


def test_real_on_result_zero_displacement_counts_failure_and_cooldown():
    node, _ = explorer_node((0., 0.))
    FrontierExplorer.on_result(node, response(GoalStatus.STATUS_SUCCEEDED))
    info = node.goal_history[(.1, 0.)]
    assert info['fails'] == 1 and info['cooldown'] == 15.
    assert not info['retry_limit_reached']
    assert not node.finished and node.target is None


def test_success_exclusion_is_distinct_from_retry_limit():
    node, _ = explorer_node((.1, 0.))
    FrontierExplorer.on_result(node, response(GoalStatus.STATUS_SUCCEEDED))
    info = node.goal_history[(.1, 0.)]
    assert info['completed'] and not info['retry_limit_reached']
    assert node.is_goal_excluded((.1, 0.), .2)


def test_execute_preserves_specific_health_failure_in_result_and_log():
    from test_session import Backend, Handle
    node, handle = Backend(), Handle(retry=False)
    reason = 'Sensor/map/costmap/TF health lost; stopping exploration; SCAN_TF_UNAVAILABLE: source=laser_link'
    def fail(_):
        raise RuntimeError(reason)
    node.explore = fail
    result = MappingServer.execute(node, handle)
    assert handle.state == 'aborted' and not result.success
    assert result.message == reason
    assert node.logs == ['AUTO_MAPPING_FAILED: ' + reason]
