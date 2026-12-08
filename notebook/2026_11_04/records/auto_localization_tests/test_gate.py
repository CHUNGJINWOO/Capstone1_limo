from types import SimpleNamespace as NS
import threading

import pytest
from rclpy.action import GoalResponse
from limo_auto_mapping.server import MappingServer
import limo_auto_mapping.server as server


def fake():
    return NS(require_localization_ready=True, localization_ready_at=float('-inf'),
              lock=threading.Lock(), busy=False, stop_requested=False, healthy=True,
              nav_busy=lambda: False, get_logger=lambda: NS(warning=lambda _: None))


def test_gate_rejects_until_ready_and_blocks_stale_heartbeat(tmp_path, monkeypatch):
    now = [100.]
    monkeypatch.setattr(server.time, 'monotonic', lambda: now[0])
    node = fake()
    req = NS(output_prefix=str(tmp_path/'new'), max_duration_sec=0.)
    assert MappingServer.accept(node, req) == GoalResponse.REJECT
    MappingServer.on_localization_ready(node, NS(data=True))
    assert MappingServer.accept(node, req) == GoalResponse.ACCEPT
    node.busy = False
    now[0] += 6
    assert MappingServer.accept(node, req) == GoalResponse.REJECT
    node.goal, node.deadline = None, float('inf')
    monkeypatch.setattr(server.rclpy, 'ok', lambda: True)
    with pytest.raises(RuntimeError, match='heartbeat'):
        MappingServer.check(node)
    MappingServer.on_localization_ready(node, NS(data=False))
    assert not MappingServer.localization_allowed(node)


def test_manual_mode_keeps_existing_acceptance(tmp_path):
    node = fake()
    node.require_localization_ready = False
    request = NS(output_prefix=str(tmp_path/'manual'), max_duration_sec=600.)
    assert MappingServer.accept(node, request) == GoalResponse.ACCEPT
