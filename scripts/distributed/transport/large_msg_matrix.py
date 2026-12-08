"""큰 Image 메시지 전달 진단 행렬 (같은 호스트, 격리 netns loopback).

축: 메시지 크기 {0.5, 1, 2 MB} × QoS {BestEffort, Reliable} × Fast DDS 전송 {default, udp_only, shm_large} × 구독자 {Python, C++}.
발행: Python rclpy, 10 Hz × 20개(발행자와 구독자 QoS 동일). 각 조합은 새 프로세스(새 participant)로 실행해 설정이 섞이지 않게 한다.
출력: 조합별 수신 개수/20. 원인 해석은 결과표를 보고 사람이 한다(이 스크립트는 관측만).
"""
import itertools
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, "../../../capstone_ws"))
PROBE = os.path.join(WS, "build/dist/limo_depth_codec/image_probe")
PUB = r'''
import sys,time,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image
size,rel=int(sys.argv[1]),sys.argv[2]=="1"
rclpy.init();n=rclpy.create_node("probe_pub")
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE if rel else ReliabilityPolicy.BEST_EFFORT)
p=n.create_publisher(Image,"/probe/image",q)
m=Image();m.height=1;m.width=size//2;m.encoding="16UC1";m.step=size;m.data=bytes(size)
time.sleep(1.5)
for i in range(20):
    p.publish(m);rclpy.spin_once(n,timeout_sec=0.0);time.sleep(0.1)
time.sleep(1.0)
'''
SUB_PY = r'''
import sys,time,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image
rel=sys.argv[1]=="1";rclpy.init();n=rclpy.create_node("probe_sub_py");c=[0]
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE if rel else ReliabilityPolicy.BEST_EFFORT)
n.create_subscription(Image,"/probe/image",lambda m:c.__setitem__(0,c[0]+1),q)
e=time.time()+float(sys.argv[2])
while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)
print("PY_RECEIVED",c[0])
'''
profiles = {"default": None, "udp_only": os.path.join(HERE, "fastdds_udp_only.xml"), "shm_large": os.path.join(HERE, "fastdds_shm_large.xml")}
rows = []
for size, rel, prof, sub in itertools.product((512_000, 1_024_000, 2_048_000), ("0", "1"), profiles, ("py", "cpp")):
    env = dict(os.environ)
    env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
    if profiles[prof]:
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = profiles[prof]
    subcmd = [sys.executable, "-c", SUB_PY, rel, "5.5"] if sub == "py" else [PROBE, "/probe/image", rel, "5.5"]
    s = subprocess.Popen(subcmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    time.sleep(0.5)
    subprocess.run([sys.executable, "-c", PUB, str(size), rel], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
    out = s.communicate(timeout=30)[0]
    got = int(out.split()[1]) if out.split() else -1
    rows.append({"size": size, "qos": "reliable" if rel == "1" else "best_effort", "transport": prof, "sub": sub, "received": got})
    print(f"{size:>8} {rows[-1]['qos']:<11} {prof:<9} {sub:<3} {got}/20", flush=True)
print("MATRIX_JSON " + json.dumps(rows))
