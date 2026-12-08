"""LIMO 앞 운영자의 로컬 해제 한 번(시뮬레이션): /d5/operator_local 신원으로 reset_latch를 호출한다. 해제 여부는 받는 Gate가 판단한다.
인자 없음 = Edge Gate. 인자 /stall_detector/reset_latch = Safety Gate(같은 운영자 역할의 기존 권한, security/link_roles.py).
Central·웹에는 이 권한이 없다. 매개변수 서비스·rosout 없이 노드를 만든다(권한 밖 DataReader 생성은 이 설치본에서 SIGSEGV)."""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


SERVICES = ('/edge/reset_latch', '/stall_detector/reset_latch')


def main():
    service = sys.argv[1] if len(sys.argv) > 1 else SERVICES[0]
    if service not in SERVICES:                       # 두 해제 서비스 외에는 호출하지 않는다
        raise SystemExit('허용하지 않는 해제 서비스: ' + service)
    rclpy.init()
    n = Node('d5_operator_local', start_parameter_services=False, enable_rosout=False)
    cli = n.create_client(Trigger, service)
    res = {'t': time.time(), 'service': service, 'success': None, 'message': 'service unavailable'}
    if cli.wait_for_service(timeout_sec=8.0):
        f = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
        if f.done():
            res.update(success=f.result().success, message=f.result().message)
        else:
            res['message'] = 'no response'
    print(json.dumps(res), flush=True)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
