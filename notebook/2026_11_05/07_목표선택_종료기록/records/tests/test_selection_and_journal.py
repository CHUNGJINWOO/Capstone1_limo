import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from limo_auto_mapping.frontier import Frontier, choose_frontiers, RobotInInflationError
from limo_auto_mapping.policy import cost
from limo_auto_mapping.journal import SessionJournal
from limo_auto_mapping.selection import rank_candidates, checked_path
from limo_auto_mapping.server import MappingServer, MappingFailure, SessionCancelled
from test_policy import grid, world
from test_session import Backend, Handle


def test_ranking_prefers_forward_and_less_failed_alternative():
    front, back = Frontier((1., 0.), 5, 1.), Frontier((-1., 0.), 5, 1.)
    rank = lambda history, yaw=0: rank_candidates(
        [back, front], (0., 0.), yaw, history, .2, .3, 2., 3.)
    assert rank({})[0][0] == front
    assert rank({}, math.pi)[0][0] == back
    assert rank({front.point: {'fails': 3}})[0][0] == back
    assert rank_candidates([Frontier((.1, 0.), 9, -10)], (0., 0.), 0, {}, .2, .3, 2, 3) == []


def test_same_frontier_provides_distinct_free_alternatives_without_relaxing_start_guard():
    rows = [[-1]*8] + [[-1]+[0]*6+[-1] for _ in range(6)] + [[-1]*8]
    g = grid(rows)
    robot = world(g, 3*8+3)
    one = choose_frontiers(g, robot)
    multiple = choose_frontiers(g, robot, target_count=3, target_separation=.2)
    assert len(one) == 1 and len(multiple) == 3
    assert all(cost(g, f.point) == 0 for f in multiple)
    assert all(math.dist(a.point, b.point) >= .2 for i, a in enumerate(multiple) for b in multiple[i+1:])
    g.data[3*8+3] = 99
    with pytest.raises(RobotInInflationError):
        choose_frontiers(g, robot, target_count=3)


def test_path_checks_end_and_obstacles_and_arrival_direction():
    g = grid([[0, 0, 0], [0, 0, 0], [0, 0, 0]])
    path = [NS(pose=NS(position=NS(x=world(g, i)[0], y=world(g, i)[1]))) for i in (1, 4, 7)]
    valid, yaw, _ = checked_path(path, world(g, 7), g)
    assert valid and math.isclose(yaw, math.pi/2)
    g.data[4] = 99
    assert checked_path(path, world(g, 7), g)[2] == 'path_unknown_or_inscribed'
    g.data[4] = 0
    assert checked_path(path[:1], world(g, 7), g)[2] == 'path_stops_short'


def test_journal_is_exclusive_and_persists_running_and_terminal_states(tmp_path):
    prefix = tmp_path/'session'
    journal = SessionJournal(prefix)
    assert json.loads(Path(journal.summary_path).read_text())['state'] == 'running'
    with pytest.raises(FileExistsError):
        SessionJournal(prefix)
    journal.event('example', detail='한글 오류 설명')
    assert json.loads(Path(journal.event_path).read_text())['detail'] == '한글 오류 설명'
    journal.finish({'state': 'ABORTED', 'termination_reason': 'HEALTH_LOST'})
    assert json.loads(Path(journal.summary_path).read_text())['termination_reason'] == 'HEALTH_LOST'


def test_late_callback_cannot_append_after_terminal_event(tmp_path):
    journal = SessionJournal(tmp_path/'ordered')
    journal.event('session_finished', state='ABORTED')
    journal.event('ros_warning_or_error', message='late callback')
    journal.finish({'state': 'ABORTED'})
    events = [json.loads(line) for line in Path(journal.event_path).read_text().splitlines()]
    assert [e['event'] for e in events] == ['session_finished']


@pytest.mark.parametrize('reason', ['HEALTH_LOST', 'NODE_SHUTDOWN', 'SESSION_TIMEOUT', 'EXPLORER_ERROR'])
def test_failure_reason_result_matches_persisted_summary(reason):
    backend, handle = Backend(), Handle(retry=False)
    def fail(_):
        raise MappingFailure(reason, 'specific failure detail')
    backend.explore = fail
    result = MappingServer.execute(backend, handle)
    assert handle.state == 'aborted' and not result.success
    assert result.termination_reason == reason
    summary = json.loads(Path(result.summary_path).read_text())
    assert summary['termination_reason'] == reason and summary['state'] == 'ABORTED'
    events = [json.loads(line) for line in Path(result.event_log_path).read_text().splitlines()]
    assert any(e['event'] == 'session_error' and 'specific failure detail' in e['traceback'] for e in events)
    assert events[-1]['event'] == 'session_finished'


def test_cancel_result_has_logs_even_without_map():
    backend, handle = Backend(), Handle(retry=False)
    handle.is_cancel_requested = True
    backend.explore = lambda _: (_ for _ in ()).throw(SessionCancelled('user cancel'))
    result = MappingServer.execute(backend, handle)
    assert result.termination_reason == 'USER_CANCELLED' and handle.state == 'canceled'
    assert result.posegraph_prefix == '' and Path(result.summary_path).is_file()
    assert json.loads(Path(result.summary_path).read_text())['state'] == 'CANCELED'


def test_save_failure_and_cleanup_failure_are_distinct():
    backend, handle = Backend(), Handle(retry=False)
    backend.save = lambda _: (_ for _ in ()).throw(RuntimeError('disk or service failure'))
    result = MappingServer.execute(backend, handle)
    assert result.termination_reason == 'SAVE_FAILED'
    backend, handle = Backend(), Handle(retry=False)
    backend.restore = lambda: (_ for _ in ()).throw(RuntimeError('restore failed'))
    result = MappingServer.execute(backend, handle)
    assert result.termination_reason == 'CLEANUP_FAILED' and not backend.healthy
    assert json.loads(Path(result.summary_path).read_text())['cleanup_errors']


def test_recording_failure_prevents_success(monkeypatch):
    backend, handle = Backend(), Handle(retry=False)
    monkeypatch.setattr(SessionJournal, 'event', lambda *a, **k: (_ for _ in ()).throw(OSError('disk full')))
    result = MappingServer.execute(backend, handle)
    assert not result.success and result.termination_reason == 'LOG_WRITE_FAILED'
    assert not backend.busy


def test_log_creation_failure_does_not_leave_busy_latched(monkeypatch):
    backend, handle = Backend(), Handle(retry=False)
    import limo_auto_mapping.server as server
    monkeypatch.setattr(server, 'SessionJournal', lambda _: (_ for _ in ()).throw(PermissionError('read only')))
    result = MappingServer.execute(backend, handle)
    assert result.termination_reason == 'LOG_WRITE_FAILED'
    assert result.event_log_path == '' and not backend.busy


def test_only_final_event_write_failure_also_prevents_success(monkeypatch):
    backend, handle = Backend(), Handle(retry=False)
    original = SessionJournal.event
    def write(self, kind, **fields):
        if kind == 'session_finished':
            raise OSError('final write failed')
        return original(self, kind, **fields)
    monkeypatch.setattr(SessionJournal, 'event', write)
    result = MappingServer.execute(backend, handle)
    assert result.termination_reason == 'LOG_WRITE_FAILED' and handle.state == 'aborted'
    assert json.loads(Path(result.summary_path).read_text())['state'] == 'ABORTED'


@pytest.mark.parametrize('level,recorded', [(10, False), (20, False), (30, True), (40, True), (50, True)])
def test_rosout_warning_threshold_uses_real_humble_message_type(level, recorded):
    from rcl_interfaces.msg import Log
    events = []
    node = NS(record=lambda *a, **kw: events.append((a, kw)))
    MappingServer.on_rosout(node, Log(name='controller_server', level=level, msg='obstacle warning'))
    assert bool(events) == recorded
    if recorded:
        assert events[0][1]['message'] == 'obstacle warning'
