"""[V3b 2026-11-30] wait_for_tf.py 실제 동작(격리 이름공간, ROS 로컬 통신만): TF가 오면 0, 오기 전 SIGINT면 1(Nav2를 띄우지 않음).
실행: D5_ISOLATED=1 python3 -s -B tests/test_wait_for_tf.py (ROS source, unshare -rn 안)"""
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WAIT = ROOT / 'candidate/launch/wait_for_tf.py'
PUB = '''
import sys, time, rclpy
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
rclpy.init(); n = rclpy.create_node('fake_odom_tf'); b = TransformBroadcaster(n)
end = time.time() + 8
while time.time() < end:
    t = TransformStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = 'odom'; t.child_frame_id = 'base_footprint'
    b.sendTransform(t); rclpy.spin_once(n, timeout_sec=0.05)
n.destroy_node(); rclpy.try_shutdown()
'''


@unittest.skipUnless(os.environ.get('D5_ISOLATED') == '1', '전용 이름공간에서만')
class WaitForTf(unittest.TestCase):
    def start(self):
        env = dict(os.environ, ROS_DOMAIN_ID='199', ROS_LOCALHOST_ONLY='1')
        self.ready = Path(tempfile.mkdtemp(prefix='wft-')) / 'nav2_tf_ready'
        p = subprocess.Popen([sys.executable, '-s', '-B', str(WAIT), 'odom', 'base_footprint', str(self.ready), '--use-sim-time', 'false'], env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        return p, env

    def test_exits_zero_only_after_tf_arrives(self):
        p, env = self.start()
        time.sleep(2.0)
        self.assertIsNone(p.poll())                                   # TF 없음: 계속 기다린다(Nav2 미기동)
        pub = subprocess.Popen([sys.executable, '-s', '-B', '-c', PUB], env=env)
        try:
            self.assertEqual(p.wait(20), 0, p.stdout.read().decode(errors='replace')[-800:])
            self.assertTrue(self.ready.is_file())                    # [V3c] 준비 파일 = Nav2 기동 조건
        finally:
            pub.wait(20)

    def test_sigint_before_tf_means_no_nav2(self):
        p, _ = self.start()
        time.sleep(2.0)
        p.send_signal(signal.SIGINT)
        self.assertEqual(p.wait(15), 0)                               # [V3c] 종료 신호 = 정상 종료(0)
        self.assertFalse(self.ready.exists())                         # 준비 파일 없음 = Nav2를 띄우지 않는다


if __name__ == '__main__':
    unittest.main(verbosity=2)
