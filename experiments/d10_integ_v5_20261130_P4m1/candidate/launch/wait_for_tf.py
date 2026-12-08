#!/usr/bin/env python3
"""[V3b 2026-11-30] Nav2 기동 전 조건: odom→base_footprint TF가 실제로 들어올 때까지 기다린 뒤 종료값 0으로 끝난다.

왜: smoke 4회(V3 2·M6c4 2)에서 Nav2 controller_server abort(-6)는 SIGINT가 **Nav2 활성화 도중**(local costmap이 이 TF를 기다리며
Activating에 멈춰 있을 때) 왔을 때만 생겼다. TF가 생긴 뒤에 Nav2를 띄우면 'TF 없이 활성화에 들어가 멈춘' 상태가 생기지 않는다.
TF가 없는 동안 Nav2가 없으므로 주행 명령도 없다(닫히는 방향). 종료 신호를 받으면 종료값 1(=Nav2를 띄우지 않음)로 끝난다.
이것은 abort를 숨기는 처리가 아니다: Nav2가 활성화된 뒤의 종료는 그대로 정상 종료여야 하고, 활성화 중 종료가 남으면 여전히 결함으로 기록된다.
사용: wait_for_tf.py <parent> <child> <준비 파일> [--use-sim-time true|false]
[V3c] 종료값은 늘 0이다(종료 신호 = 정상 종료). TF를 받았을 때만 준비 파일을 만든다. launch는 그 파일이 있을 때만 Nav2를 포함한다.
(V3b는 종료 신호 때 1을 돌려줘 정리 단계 비정상 종료로 집계됐다: k9a-fdaudit)
"""
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    sim = '--use-sim-time' in argv and argv[argv.index('--use-sim-time') + 1] == 'true'
    parent, child, ready = argv[0], argv[1], argv[2]
    rclpy.init()
    node = Node('d5_wait_for_tf', parameter_overrides=[Parameter('use_sim_time', value=sim)])
    buf = Buffer()
    TransformListener(buf, node)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if buf.can_transform(parent, child, rclpy.time.Time()):
                node.get_logger().info('TF %s→%s 수신 — Nav2 기동' % (parent, child))
                with open(ready, 'x') as f:            # 이미 있으면 실패(이전 실행의 흔적을 준비로 쓰지 않는다)
                    f.write('tf_ready\n')
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
