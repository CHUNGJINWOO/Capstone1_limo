"""실행 중 카메라 파라미터를 읽기만 한다."""
import json
import sys
import rclpy
from rcl_interfaces.srv import GetParameters

names = ['enable_depth', 'enable_color', 'uvc_camera.enable', 'depth_align',
         'depth_width', 'depth_height', 'depth_fps', 'publish_tf', 'tf_publish_rate']
rclpy.init()
node = rclpy.create_node('astra_ab_params_readonly')
try:
    client = node.create_client(GetParameters, '/camera/camera/get_parameters')
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('카메라 파라미터 서비스 없음')
    request = GetParameters.Request()
    request.names = names
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if not future.done() or future.result() is None:
        raise RuntimeError('카메라 파라미터 응답 없음')
    result = {}
    for name, value in zip(names, future.result().values):
        result[name] = {1: value.bool_value, 2: value.integer_value, 3: value.double_value}.get(value.type)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if any(result.get(k) != v for k, v in {'enable_depth': True, 'enable_color': False,
           'uvc_camera.enable': False, 'depth_align': False, 'depth_width': 640,
           'depth_height': 400, 'depth_fps': 15, 'publish_tf': True, 'tf_publish_rate': 0.0}.items()):
        sys.exit(2)
finally:
    node.destroy_node()
    rclpy.shutdown()
