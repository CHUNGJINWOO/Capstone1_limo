"""A5 검증: 신규 ROS 2 실행 프로파일의 Python 환경(PYTHONNOUSERSITE=1)에서 NumPy·OpenCV·cv_bridge·rclpy가 함께 동작하는지 확인.

배경: 노트북 ~/.local 의 numpy 2.x가 시스템 numpy 1.21(=시스템 OpenCV·cv_bridge 빌드 기준 ABI)을 가려 import가 실패한다.
PYTHONNOUSERSITE=1은 이 프로세스에서만 사용자 site-packages를 검색 경로에서 빼므로 다른 환경(YOLO venv 등)에는 영향이 없다.
검사: (1) 버전·경로 (2) cv_bridge 16UC1 Depth 왕복 비트 일치 (3) rclpy 노드 1개로 publish→subscribe 1회.
"""
import os
import sys
import time

print("PYTHONNOUSERSITE =", os.environ.get("PYTHONNOUSERSITE"))
import numpy as np  # noqa: E402
print("numpy", np.__version__, np.__file__)
import cv2  # noqa: E402
print("cv2", cv2.__version__)
from cv_bridge import CvBridge  # noqa: E402
img = (np.arange(640 * 400, dtype=np.uint32) % 65536).astype(np.uint16).reshape(400, 640)
b = CvBridge()
msg = b.cv2_to_imgmsg(img, encoding="16UC1")
back = b.imgmsg_to_cv2(msg, desired_encoding="passthrough")
assert back.dtype == np.uint16 and np.array_equal(back, img), "cv_bridge roundtrip mismatch"
print("cv_bridge 16UC1 roundtrip: bit-exact")
import rclpy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
rclpy.init()
n = rclpy.create_node("a5_env_check")
got = []
n.create_subscription(String, "/a5_check", lambda m: got.append(m.data), 10)
pub = n.create_publisher(String, "/a5_check", 10)
t0 = time.time()
while not got and time.time() - t0 < 5:
    pub.publish(String(data="ok"))
    rclpy.spin_once(n, timeout_sec=0.1)
print("rclpy pub/sub:", "ok" if got else "FAILED")
n.destroy_node()
rclpy.shutdown()
print("A5_ENV_RESULT", "PASS" if got else "FAIL")
sys.exit(0 if got else 1)
