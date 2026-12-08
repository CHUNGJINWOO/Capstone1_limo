"""DDS 없이 통합된 종료·진단 및 Frontier remap 계약을 검사한다."""
from collections import Counter
from importlib.util import module_from_spec, spec_from_file_location
import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from sensor_msgs.msg import LaserScan

import central_ingress
from central_core import Fence
from central_ingress import Ingress


def check_ingress():
    # 의도적으로 여러 오류를 밀어 넣고 첫 차단과 후속 stale이 따로 남는지 확인한다.
    messages = []
    now = 9_000_000_000
    node = SimpleNamespace(fence=Fence(), first_input_rejections={}, last_wall=None,
                           stop_reason=None, last_rejected_scan_frame=None, stats=Counter(),
                           config={'limits_ms': dict.fromkeys(('scan', 'odom', 'tf', 'depth', 'heartbeat'), 500)},
                           mode='offline_replay', central_session='fixture-central', get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now)),
                           pub={'state': SimpleNamespace(publish=lambda msg: messages.append(json.loads(msg.data)))},
                           get_logger=lambda: SimpleNamespace(error=lambda _: None))
    node.fence.edge_state({'session_id': 'fixture', 'epoch': 1, 'since_ns': 1, 'connected': True})
    scan = LaserScan()
    scan.header.frame_id = 'laser_link'
    scan.header.stamp.sec = 1
    assert not Ingress.gated(node, 'scan', scan.header)
    scan.header.stamp.sec = 10
    assert not Ingress.gated(node, 'scan', scan.header)
    assert node.first_input_rejections['scan'] == 'STALE'
    # 잘못된 프레임은 TF를 위조하지 않고 폐기하며 첫 차단으로 남는다.
    scan.header.frame_id = 'wrong_laser'
    Ingress.on_scan(node, scan)
    node.fence.last['scan'] = 1
    node.fence.stop('TF_AUTHORITY_CONFLICT')
    with patch.object(central_ingress.rclpy, 'try_shutdown', side_effect=AssertionError('콜백에서 shutdown')):
        Ingress.status(node)
    result = messages[-1]
    assert node.stop_reason == result['primary_block_reason'] == 'SCAN_FRAME_ID_MISMATCH'
    assert result['last_rejected_scan_frame_id'] == 'wrong_laser'
    assert result['first_input_rejections'] == {'scan': 'STALE'}
    assert 'SCAN_MISSING_OR_STALE' in result['block_reasons'] and result['motion_allowed'] is False
    print('PASS R01/R04 콜백 밖 종료 예약 및 최초 차단 진단')


def check_main():
    # ROS executor 대신 1회 콜백 반환을 모사해 종료 순서와 오류 종료 코드를 확인한다.
    order = []
    node = SimpleNamespace(stop_reason=None, destroy_node=lambda: order.append('destroy'))

    def spin_once(n, timeout_sec):
        n.stop_reason = 'TEST'
        order.append('callback-returned')

    with patch.multiple(central_ingress.rclpy, init=lambda **_: None, ok=lambda: True,
                        spin_once=spin_once, shutdown=lambda: order.append('shutdown')), \
            patch.object(central_ingress, 'Ingress', return_value=node), \
            patch.object(central_ingress, 'normalizer'), \
            patch.object(central_ingress.signal, 'signal'), \
            patch('sys.argv', ['central_ingress.py', '--mode', 'offline_replay', '--scan-core', 'fixture']):
        try:
            central_ingress.main()
        except SystemExit as exc:
            assert exc.code == 3
        else:
            raise AssertionError('차단 종료 코드 누락')
    assert order == ['callback-returned', 'destroy', 'shutdown']
    print('PASS R01 spin 반환 → destroy → shutdown, rc=3')


def check_frontier():
    path = Path(__file__).with_name('central_replay.launch.py')
    spec = spec_from_file_location('d3_launch', path)
    mod = module_from_spec(spec)
    spec.loader.exec_module(mod)
    rules = dict(mod.frontier_action_remaps('navigate_to_pose', '/d3/preview/navigate_to_pose'))
    leaves = {'send_goal', 'get_result', 'cancel_goal', 'feedback', 'status'}
    assert set(rules) == {f'navigate_to_pose/_action/{part}' for part in leaves}
    assert all(value == f'/d3/preview/{key}' for key, value in rules.items())
    print('PASS R02 preview Action의 서비스 3개 및 토픽 2개 remap')
    return mod


def check_shm_guard(launch):
    # 모의 mountinfo를 사용해 SHM 파일시스템 이름과 격리 정책을 점검한다. 실제 mount는 runner만 담당한다.
    env = {'ROS_LOCALHOST_ONLY': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
           'FASTRTPS_DEFAULT_PROFILES_FILE': str(launch.HERE / 'fastdds_shm_local.xml')}
    marker = 'private'
    def read(path):
        if path.name == 'dev':
            return 'headers\nheaders\n lo: samples'
        return f'1 2 0:3 / /dev/shm rw - tmpfs {marker} rw'
    with patch.dict(os.environ, env, clear=True), patch.object(Path, 'read_text', read), \
            patch.object(launch.socket, 'socket') as opened:
        try:
            launch.require_isolation()
        except RuntimeError as exc:
            assert '전용 /dev/shm' in str(exc)
        else:
            raise AssertionError('공유 SHM 마운트 허용')
        opened.assert_not_called()
        marker = 'd3-local-shm'
        launch.require_isolation()
        assert opened.called
    print('PASS R03 Central 전용 /dev/shm 거부/허용 조건')


if __name__ == '__main__':
    check_ingress()
    check_main()
    check_shm_guard(check_frontier())
