"""실제 Action의 카메라 오류 중단. SLAM 준비와 Nav2 취소 서비스만 모의한다."""
import json
import os
from pathlib import Path
import threading
import time
import uuid

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from limo_mapping_interfaces.action import AutoMapping
from limo_auto_mapping.server import MappingServer
from limo_auto_mapping.depth_gate import depth_issue
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String


@pytest.mark.skipif(os.environ.get('DEPTH_TRANSPORT_TEST') != '1', reason='isolated ROS sockets required')
def test_real_action_aborts_and_saves_depth_failure_reason():
    class MockBaseInputs(MappingServer):
        def ready(self):
            issue = depth_issue(self.depth_status, self.depth_received_at, time.monotonic(),
                                self.get_clock().now().nanoseconds/1e9, self.param('depth_timeout_sec'))
            return self.health_failure(*issue) if issue else True

    out = Path(__file__).resolve().parents[1]/'live_runs'/uuid.uuid4().hex[:10]
    out.mkdir(parents=True)
    rclpy.init(args=['--ros-args', '-p', 'require_depth_ready:=true'])
    server, helper = MockBaseInputs(), Node('depth_action_source')
    publisher = helper.create_publisher(String, '/auto_mapping/depth_status', 10)
    failed = [False]
    def camera():
        payload = ({'state': 'error', 'code': 'DEPTH_STALE', 'message': 'test camera disconnected'}
                   if failed[0] else {'state': 'ready', 'code': 'DEPTH_READY',
                                     'source_stamp_sec': helper.get_clock().now().nanoseconds/1e9})
        publisher.publish(String(data=json.dumps(payload)))
    helper.create_timer(.1, camera)
    helper.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', lambda req, res: res)
    client = ActionClient(helper, AutoMapping, '/auto_mapping')
    executor = MultiThreadedExecutor(num_threads=4)
    for node in (server, helper):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True);thread.start()
    def wait(predicate, seconds=15):
        deadline = time.monotonic()+seconds
        while not predicate():
            assert time.monotonic() < deadline, 'Action test timeout'
            time.sleep(.05)
    handle = None
    try:
        wait(lambda: server.depth_status is not None and server.depth_status.get('state') == 'ready')
        assert client.wait_for_server(timeout_sec=5)
        goal = AutoMapping.Goal(output_prefix=str(out/'session'), max_duration_sec=30., allow_margin_retry=False)
        accepted = client.send_goal_async(goal);wait(accepted.done)
        handle = accepted.result();assert handle.accepted
        future = handle.get_result_async()
        wait(lambda: server.process is not None)
        failed[0] = True
        wait(future.done)
        result = future.result()
        assert result.status == GoalStatus.STATUS_ABORTED
        assert result.result.termination_reason == 'HEALTH_LOST'
        assert 'DEPTH_STALE' in result.result.message
        summary = json.loads(Path(result.result.summary_path).read_text())
        assert summary['termination_reason'] == 'HEALTH_LOST'
        assert 'DEPTH_STALE' in summary['last_health_issue']
        assert not result.result.posegraph_prefix
        (out/'observation.json').write_text(json.dumps({
            'backend': 'mock base inputs/cancel service, actual Action + explorer process',
            'status': result.status, 'reason': result.result.termination_reason,
            'message': result.result.message, 'summary_path': result.result.summary_path}, indent=2)+'\n')
    finally:
        server.stop_requested = True
        if handle is not None and handle.accepted and server.busy:
            cancel = handle.cancel_goal_async()
            wait(cancel.done)
            wait(lambda: not server.busy)
        executor.shutdown(timeout_sec=8);thread.join(timeout=5)
        client.destroy();server.destroy_node();helper.destroy_node();rclpy.shutdown()
