"""노트북 격리 도메인에서 manual_rec.sh 를 '진짜' record_relay·record_field.sh·ros2 bag 과 함께 한 번 돌린다.

가짜 카메라·odom·상태 발행자와 이름만 light_safety 인 노드(출력 파라미터 /cmd_vel_locked)를 이 프로세스가 맡는다.
속도 명령은 발행하지 않는다. LIMO 에 접속하지 않는다. 결과는 --out 새 폴더에 남긴다.

실행:  source ROS·capstone_ws; ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -B ros_smoke.py --out <새 폴더>
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from limo_msgs.msg import LimoStatus
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ROOT = EXP.parents[1]


class Fake(Node):
    def __init__(self):
        super().__init__('light_safety')
        self.declare_parameter('output_topic', '/cmd_vel_locked')
        q = qos_profile_sensor_data
        self.rgb = self.create_publisher(Image, '/camera/color/image_raw', q)
        self.depth = self.create_publisher(Image, '/camera/depth/image_raw', q)
        self.info = self.create_publisher(CameraInfo, '/camera/color/camera_info', q)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.status = self.create_publisher(String, '/safety/status', 10)
        self.limo = self.create_publisher(LimoStatus, '/limo_status', 10)
        self.n = 0
        self.create_timer(0.02, self.tick)

    def tick(self):
        self.n += 1
        now = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = now
        o.pose.pose.orientation.w = 1.0
        self.odom.publish(o)
        if self.n % 5 == 0:
            self.status.publish(String(data=json.dumps({'state': 'NORMAL', 'reason': '', 'motor_output': 'LOCKED', 'estop': False})))
            for pub, enc, bpp, h in ((self.rgb, 'rgb8', 3, 480), (self.depth, '16UC1', 2, 400)):
                m = Image(height=h, width=640, encoding=enc, step=640 * bpp, data=np.zeros(h * 640 * bpp, np.uint8).tobytes())
                m.header.stamp = now
                pub.publish(m)
            i = CameraInfo(height=480, width=640)
            i.header.stamp = now
            self.info.publish(i)
        if self.n % 25 == 0:
            self.limo.publish(LimoStatus(control_mode=3, battery_voltage=11.4))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') in (None, '', '0', '40') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        sys.exit('격리 도메인(0·40 이 아닌 값)과 ROS_LOCALHOST_ONLY=1 에서만')
    a.out.mkdir(parents=True)
    app, rec = a.out / 'app', a.out / 'rec'
    app.mkdir()
    rec.mkdir()
    for src in (EXP / 'field/manual_rec.sh', EXP / 'field/topics_manual.txt', ROOT / 'experiments/d37_rtabmap_trial_20261204_M3p8/tools/record_relay.py'):
        shutil.copy(src, app)
    shutil.copy(ROOT / 'experiments/d28_light_onboard_20261202_L1a0/uart_recovery_1203/field_rec/record_field.sh', rec)
    rclpy.init()
    node = Fake()

    def spin():
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, RuntimeError):
            pass
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    env = dict(os.environ, REC_ROOT=str(rec), NO_SOURCE='1', MIN_FREE_GB='10')
    log = []

    def sh(*args):
        t = time.time()
        r = subprocess.run(['bash', str(app / 'manual_rec.sh'), *args], env=env, capture_output=True, text=True, timeout=150)
        log.append({'cmd': ' '.join(args), 'rc': r.returncode, 'seconds': round(time.time() - t, 1), 'out': r.stdout[-600:], 'err': r.stderr[-600:]})
        print(json.dumps(log[-1], ensure_ascii=False), flush=True)
        return r.returncode
    try:
        rc = sh('start', 'smoke')
        if rc == 0:
            time.sleep(20)
            sh('check', 'smoke')
    finally:
        sh('stop', 'smoke')
        (a.out / 'smoke_log.json').write_text(json.dumps(log, ensure_ascii=False, indent=1))
        node.destroy_node()
        rclpy.shutdown()
        th.join(5)                                   # 수신 스레드가 끝난 뒤 인터프리터를 닫는다(첫 실행의 종료 시 abort 방지)
    return 0 if all(x['rc'] == 0 for x in log) else 1


if __name__ == '__main__':
    sys.exit(main())
