"""Edge(LIMO) 쪽 명령 나이 측정(구독 전용). $OUT/cmd_age.csv: 벽시각[s], 나이[ms], 비영 여부.

나이 = 명령이 Edge에 도착한 시각 - 그 명령이 되돌려 준 토큰(echo_token)의 heartbeat를 Edge에서 받은 시각. 모두 이 프로세스의 단조 시계다
(호스트 간 시계 비교 없음). Edge Gate의 신선도 검사와 같은 구간: LIMO→Central heartbeat + Central 처리 + Central→LIMO 명령.
한계: Gate와 별도 구독자라 도착 시각이 같지는 않고, 이 구독 때문에 명령 스트림이 링크에 한 벌 더 흐른다(모든 비교 구성에 동일)."""
import sys
import time

import rclpy
from limo_dist_msgs.msg import CmdEnvelope, EdgeHeartbeat
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

BE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def main():
    rclpy.init()
    n = Node('d5_cmd_age_probe', start_parameter_services=False, enable_rosout=False)
    f = open(sys.argv[1] + '/cmd_age.csv', 'a', buffering=1)
    seen = {}

    boots = []

    def on_hb(m):
        if m.boot_id not in boots[-1:]:                       # Gate 재시작: 토큰 번호가 다시 시작하므로 boot_id로 구분한다
            boots.append(m.boot_id)
        seen[(m.boot_id, m.token)] = time.monotonic()
        if len(seen) > 2000:
            for k in list(seen)[:500]:
                del seen[k]

    def on_cmd(m):
        t = seen.get((boots[-1], m.echo_token)) if boots else None
        if t is not None:
            nz = abs(m.twist.linear.x) > 1e-4 or abs(m.twist.angular.z) > 1e-4
            f.write('%.4f,%.2f,%d\n' % (time.time(), (time.monotonic() - t) * 1000.0, nz))
    n.create_subscription(EdgeHeartbeat, '/edge/heartbeat', on_hb, BE)
    n.create_subscription(CmdEnvelope, '/edge/cmd_envelope', on_cmd, BE)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
