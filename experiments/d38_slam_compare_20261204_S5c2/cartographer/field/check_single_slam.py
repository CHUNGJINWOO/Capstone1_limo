#!/usr/bin/env python3
"""[d38 후보] SLAM/map 발행자가 하나뿐인지 확인한다(읽기 전용: 구독·그래프 조회만, 발행 없음).

사용
  check_single_slam.py pre --procs-only   기동 전: 이 컴퓨터의 프로세스 표만 본다(ROS 불필요).
  check_single_slam.py pre                센서가 떠 있고 SLAM 은 없는 상태: /map 발행자·map->odom 수신이 하나라도 있으면 실패.
  check_single_slam.py run                Cartographer 프로파일 실행 중: 아래가 모두 맞아야 통과.
종료 코드: 0 PASS, 1 FAIL, 2 UNCERTAIN(양성 대조인 /scan 발행자가 안 보여 '없음'을 증명할 수 없음).

학습 메모
  * DDS 발견이 비어 있는 것은 '없음'의 증거가 아니다. 그래서 /scan 발행자가 보일 때만 '없음' 판정을 믿는다.
  * rclpy(Humble)는 TF 메시지를 누가 냈는지 알려 주지 않는다. 그래서 프로세스 표(개수), 노드 이름, /map 발행자, map->odom 수신을 함께 본다.
    다른 컴퓨터의 발행자는 실차의 ROS_LOCALHOST_ONLY=1 을 전제로 본다. 스택과 같은 ROS 환경 변수로 실행해야 한다.
"""
import os
import sys
import time

FORBIDDEN = ('async_slam_toolbox_node', 'sync_slam_toolbox_node', 'localization_slam_toolbox_node', 'map_and_localization_slam_toolbox_node',
             'amcl', 'map_server', 'slam_gmapping', 'rtabmap', 'cartographer_offline_node', 'cartographer_pbstream_map_publisher')
OURS = ('cartographer_node', 'cartographer_occupancy_grid_node', 'carto_map_adapter.py')
FORBIDDEN_NODES = ('slam_toolbox', 'amcl', 'map_server', 'rtabmap')


def processes():
    """실행 파일(또는 파이썬 스크립트) 이름 -> pid 목록."""
    found = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            argv = open('/proc/%s/cmdline' % pid, 'rb').read().split(b'\0')
        except OSError:
            continue
        argv = [a.decode(errors='replace') for a in argv if a]
        if not argv:
            continue
        first = os.path.basename(argv[0])
        names = {first}
        if first.startswith('python'):              # 파이썬 노드는 첫 비옵션 인자가 스크립트
            names |= {os.path.basename(a) for a in argv[1:4] if not a.startswith('-')}
        for n in names & set(FORBIDDEN + OURS):
            found.setdefault(n, []).append(int(pid))
    return found


def main():
    args = sys.argv[1:]
    if not args or args[0] not in ('pre', 'run'):
        print(__doc__)
        return 1
    phase, bad = args[0], []
    p = processes()
    print('프로세스:', {k: len(v) for k, v in p.items()} or '해당 없음')
    bad += ['금지 프로세스 %s %d개' % (k, len(p[k])) for k in FORBIDDEN if k in p]
    for k in OURS:
        n = len(p.get(k, []))
        if phase == 'pre' and n:
            bad.append('이미 실행 중 %s %d개' % (k, n))
        if phase == 'run' and n != 1:
            bad.append('%s %d개(1개여야 함)' % (k, n))
    if phase == 'pre' and '--procs-only' in args:
        return verdict(bad, None)
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('check_single_slam_%d' % os.getpid())
    seen = {'mo': 0, 'map': None}

    def on_tf(m):
        seen['mo'] += sum(1 for t in m.transforms if t.header.frame_id.lstrip('/') == 'map' and t.child_frame_id.lstrip('/') == 'odom')
    node.create_subscription(TFMessage, '/tf', on_tf, 200)
    node.create_subscription(OccupancyGrid, '/map', lambda m: seen.update(map=m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + float(os.environ.get('CHECK_S', '10'))
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    names = [n for n, _ in node.get_node_names_and_namespaces()]
    map_pub = [i.node_name for i in node.get_publishers_info_by_topic('/map')]
    tf_pub = sorted(i.node_name for i in node.get_publishers_info_by_topic('/tf'))
    scan_pub = node.count_publishers('/scan')
    print('/scan 발행자 %d · /map 발행자 %s · /tf 발행 노드 %s · map->odom 수신 %d' % (scan_pub, map_pub, tf_pub, seen['mo']))
    bad += ['금지 노드 %s' % n for n in names if n in FORBIDDEN_NODES]
    if phase == 'pre':
        if map_pub:
            bad.append('/map 발행자가 이미 있음 %s' % map_pub)
        if seen['mo']:
            bad.append('map->odom 이 이미 발행됨(%d)' % seen['mo'])
    else:
        if names.count('cartographer_node') != 1:
            bad.append('cartographer_node 노드 %d개' % names.count('cartographer_node'))
        if map_pub != ['carto_map_adapter']:
            bad.append('/map 발행자는 carto_map_adapter 하나여야 함: %s' % map_pub)
        if not seen['mo']:
            bad.append('map->odom 미수신')
        m = seen['map']
        if m is None:
            bad.append('/map 미수신')
        else:
            occ, free = sum(1 for v in m.data if v == 100), sum(1 for v in m.data if v == 0)
            print('/map %dx%d 점유 %d 빈 곳 %d' % (m.info.width, m.info.height, occ, free))
            if occ < 50 or free < 500:
                bad.append('지도가 비어 있음(점유 %d, 빈 곳 %d)' % (occ, free))
    node.destroy_node()
    rclpy.shutdown()
    return verdict(bad, scan_pub)


def verdict(bad, scan_pub):
    if bad:
        print('FAIL ' + ' / '.join(bad))
        return 1
    if scan_pub == 0:
        print('UNCERTAIN /scan 발행자가 보이지 않아 그래프 조회를 믿을 수 없습니다(ROS 환경 변수·센서 기동 확인)')
        return 2
    print('PASS' + (' (프로세스 표만)' if scan_pub is None else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
