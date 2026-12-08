import math
import threading
from types import SimpleNamespace as NS
import pytest
from rclpy.action import GoalResponse
import limo_auto_mapping.server as server
from test_session import Backend, Handle


@pytest.mark.parametrize('duration,accepted', [
    (0.0, True), (10.0, True), (86400.0, True),
    (-1.0, False), (1.0, False), (86401.0, False),
    (float('inf'), False), (float('nan'), False),
])
def test_duration_acceptance(tmp_path, duration, accepted):
    backend = NS(lock=threading.Lock(), busy=False, stop_requested=False,
                 healthy=True, nav_busy=lambda: False)
    request = NS(output_prefix=str(tmp_path/'fresh'), max_duration_sec=duration)
    response = server.MappingServer.accept(backend, request)
    assert (response == GoalResponse.ACCEPT) == accepted


@pytest.mark.parametrize('duration', [0.0, 60.0])
def test_deadline_with_elapsed_time_and_cancel(monkeypatch, duration):
    now = [100.0]
    monkeypatch.setattr(server.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(server.rclpy, 'ok', lambda: True)
    backend, handle = Backend(), Handle(retry=False)
    handle.request.max_duration_sec = duration
    backend.stop_requested = False
    def explore(_):
        now[0] = 3700.0
        assert math.isinf(backend.deadline) == (duration == 0)
        server.MappingServer.check(backend)
        return 'exploration_complete'
    backend.explore = explore
    result = server.MappingServer.execute(backend, handle)
    if duration == 0:
        assert result.success and handle.state == 'succeeded'
    else:
        assert not result.success and 'deadline' in result.message
        assert 'saved' not in backend.events
    # An unlimited session must still honour user cancellation.
    backend.goal = NS(is_cancel_requested=True)
    backend.deadline = float('inf')
    with pytest.raises(server.SessionCancelled):
        server.MappingServer.check(backend)
