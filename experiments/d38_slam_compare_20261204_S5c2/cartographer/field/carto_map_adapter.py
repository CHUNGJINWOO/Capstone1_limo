#!/usr/bin/env python3
"""[d38 후보] Cartographer 의 확률 지도(/map_carto, 0~100 연속값)를 SLAM Toolbox 와 같은 3값 /map(-1/0/100)으로 바꾼다.

학습 메모
  * cartographer_occupancy_grid_node 는 칸마다 '점유 확률'을 낸다. Nav2 StaticLayer(Humble 기본 trinary, lethal_cost_threshold=100)는
    100 미만 값을 장애물로 보지 않으므로 그대로 연결하면 벽이 '빈 곳'이 된다. 그래서 문턱값으로 3값으로 바꿔 /map 을 낸다.
  * 이 노드는 지도만 바꾼다. TF(map->odom)는 cartographer_node 하나만 낸다.
  * 점유 칸이 하나도 없어도 입력이 오면 그대로 내보낸다. '성공' 판정은 check_single_slam.py·save_carto_map.sh 가 따로 한다.
"""
import array
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def trinary(data, occupied_min, free_max):
    """확률 배열 -> -1(모름)/0(빈 곳)/100(점유). free_max < 값 < occupied_min 과 입력 -1 은 모름."""
    a = np.asarray(data, np.int16)
    out = np.full(a.shape, -1, np.int8)
    out[(a >= 0) & (a <= free_max)] = 0
    out[a >= occupied_min] = 100
    return out


class Adapter(Node):
    def __init__(self):
        super().__init__('carto_map_adapter')
        self.occ = int(self.declare_parameter('occupied_min', 55).value)
        self.free = int(self.declare_parameter('free_max', 49).value)
        if not 0 <= self.free < self.occ <= 100:
            raise ValueError('0 <= free_max < occupied_min <= 100 이어야 합니다')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.create_subscription(OccupancyGrid, '/map_carto', self.on_map, latched)
        self.get_logger().info('map_carto -> map 3값 변환 occupied_min=%d free_max=%d' % (self.occ, self.free))

    def on_map(self, m):
        # array('b') 로 넣는다: 파이썬 list 로 넣으면 rclpy 가 칸마다 검사해 큰 지도에서 CPU 를 많이 쓴다.
        m.data = array.array('b', trinary(m.data, self.occ, self.free).tobytes())
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
