# [d46] 격리 시험: 실제 explore 실행 파일 + 합성/저장 지도 costmap + 모의 NavigateToPose 서버. 로봇·LIMO 와 연결하지 않는다.
# 학습 메모: costmap은 Nav2 팽창식(252*exp(-7.5*(d-0.18)), 0.28 m)을 OccupancyGrid 값(1..98, 99=내접, 100=장애)으로 바꿔 만든다.
# 사용: python3 mock_explore_test.py <시나리오> <explore 실행 파일> <search_max_cost> <empty_confirm_s> <기록 파일>
import json, math, subprocess, sys, time, threading
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from explore_lite_msgs.msg import ExploreStatus

scen, binary, max_cost, confirm, outpath = sys.argv[1:6]
RES = 0.05

def costmap(occ, unk):
    d = distance_transform_edt(~occ) * RES
    g = np.zeros(occ.shape, np.int8)
    band = (d > 0.18) & (d <= 0.28)
    c = 252.0 * np.exp(-7.5 * (d - 0.18))
    g[band] = np.clip(1 + (c[band] - 1) * 97 / 251, 1, 98).astype(np.int8)
    g[unk] = -1
    g[(d <= 0.18)] = 99
    g[occ] = 100
    return g

def room(gap, closed=False):
    # 6 x 4 m 격자: x 0..2.5 m 방, 오른쪽 벽에 폭 gap 의 틈, 그 너머 x 2.5..3.5 m 통로 뒤는 미탐색
    h, w = 80, 120
    occ = np.zeros((h, w), bool); unk = np.ones((h, w), bool)
    unk[10:71, 10:61] = False
    occ[10, 10:61] = occ[70, 10:61] = occ[10:71, 10] = occ[10:71, 60] = True
    if not closed:                      # 문(폭 gap) 너머에 알려진 둘째 방, 그 오른쪽 끝(91열~)이 미탐색
        n = int(round(gap / RES)); lo = 40 - n // 2
        unk[10:71, 61:91] = False
        occ[10, 61:91] = occ[70, 61:91] = True
        occ[lo:lo + n, 60] = False
    return costmap(occ, unk), (-0.0, 0.0), (1.75, 2.0)          # 원점, 로봇 위치

def saved():
    base = '/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/field_video/field1205_b3/map/'
    a = np.array(Image.open(base + 'map.pgm'))[::-1]
    return costmap(a < 100, (a >= 100) & (a <= 230)), (-9.91, -1.67), (-1.0, 3.05)

if scen in ('gap045', 'saved', 'resume'):
    grid, origin, robot = saved() if scen == 'saved' else room(0.45)
elif scen == 'narrow030':
    grid, origin, robot = room(0.30)
else:                                    # closed, pause_return, pause_confirm, pause_after_return, transient
    grid, origin, robot = room(1.0, closed=True)

events = []
t0 = time.time()
def ev(kind, **kw):
    events.append(dict(t=round(time.time() - t0, 2), kind=kind, **kw))

rclpy.init()
node = rclpy.create_node('d46_mock')
cbg = ReentrantCallbackGroup()
count = [0]
def execute(gh):
    count[0] += 1; n = count[0]
    p = gh.request.pose.pose.position
    ix, iy = int((p.x - origin[0]) / RES), int((p.y - origin[1]) / RES)
    ev('goal', n=n, x=round(p.x, 2), y=round(p.y, 2), cell=int(state['grid'][iy, ix]))
    end = time.time() + 60
    while time.time() < end and not state['stop']:
        if gh.is_cancel_requested:
            gh.canceled(); ev('canceled', n=n)
            return NavigateToPose.Result()
        time.sleep(0.02)
    gh.abort()
    return NavigateToPose.Result()
def on_cancel(_):
    return CancelResponse.ACCEPT
state = {'grid': grid, 'stop': False}
server = ActionServer(node, NavigateToPose, 'navigate_to_pose', execute, goal_callback=lambda g: GoalResponse.ACCEPT,
                      cancel_callback=on_cancel, callback_group=cbg)
pub = node.create_publisher(OccupancyGrid, '/global_costmap/costmap', 10)
resume = node.create_publisher(Bool, '/explore/resume', 10)
tfb = TransformBroadcaster(node)
def send_map():
    g = state['grid']
    m = OccupancyGrid(); m.header.frame_id = 'map'; m.header.stamp = node.get_clock().now().to_msg()
    m.info.resolution = RES; m.info.height, m.info.width = g.shape
    m.info.origin.position.x, m.info.origin.position.y = origin; m.info.origin.orientation.w = 1.0
    m.data = g.flatten().tolist(); pub.publish(m)
def send_tf():
    t = TransformStamped(); t.header.frame_id = 'map'; t.child_frame_id = 'base_footprint'
    t.header.stamp = node.get_clock().now().to_msg()
    t.transform.translation.x, t.transform.translation.y = float(robot[0]), float(robot[1]); t.transform.rotation.w = 1.0
    tfb.sendTransform(t)
node.create_timer(1.0, send_map, callback_group=cbg)
node.create_timer(0.05, send_tf, callback_group=cbg)
node.create_subscription(ExploreStatus, '/explore/status', lambda m: ev('status', s=m.status), 
                         rclpy.qos.QoSProfile(depth=20, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL), callback_group=cbg)
ex = MultiThreadedExecutor(8); ex.add_node(node)
th = threading.Thread(target=ex.spin, daemon=True); th.start()
log = open(outpath + '.explore.log', 'x')
args = [binary, '--ros-args', '-r', '__node:=explore_node', '-p', 'robot_base_frame:=base_footprint',
        '-p', 'costmap_topic:=/global_costmap/costmap', '-p', 'costmap_updates_topic:=/global_costmap/costmap_updates',
        '-p', 'planner_frequency:=0.5', '-p', 'progress_timeout:=30.0', '-p', 'min_frontier_size:=0.35',
        '-p', 'potential_scale:=3.0', '-p', 'orientation_scale:=0.0', '-p', 'gain_scale:=1.0',
        '-p', 'transform_tolerance:=0.6', '-p', 'return_to_init:=true',
        '-p', f'search_max_cost:={max_cost}', '-p', f'empty_confirm_s:={float(confirm)}']
proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)

def say(v):
    ev('resume_pub', v=v); resume.publish(Bool(data=v))
def wait_log(text, limit):
    end = time.time() + limit
    while time.time() < end:
        if text in open(outpath + '.explore.log').read():
            ev('log_seen', text=text); return True
        time.sleep(0.05)
    ev('log_missing', text=text); return False

dur = 25
if scen == 'pause_return':          # 완료 직후, 복귀를 보내기 전 2초 안에 일시정지
    wait_log('Exploration stopped.', 30); time.sleep(0.5); say(False); time.sleep(10)
elif scen == 'pause_confirm':       # 프런티어 0 확인 중 일시정지
    wait_log('confirming', 30); time.sleep(1.0); say(False); time.sleep(float(confirm) + 8)
elif scen == 'pause_after_return':  # 복귀 주행 중 일시정지 → 복귀 목표가 취소돼야 한다
    wait_log('Returning to initial pose', 30); time.sleep(2.0); say(False); time.sleep(6)
elif scen == 'transient':           # 확인 시간 안에 미탐색이 나타남
    wait_log('confirming', 30); time.sleep(2.0); state['grid'] = room(1.0)[0]; time.sleep(float(confirm) + 6)
elif scen == 'resume':              # 탐색 중 일시정지 후 재개 → 다시 목표를 보내야 한다
    time.sleep(5); say(False); time.sleep(4); say(True); time.sleep(8)
else:
    time.sleep(dur)
ev('end', explorer_alive=proc.poll() is None)
state['stop'] = True
proc.send_signal(2)
try:
    proc.wait(8)
except subprocess.TimeoutExpired:
    proc.kill()
time.sleep(0.5)
json.dump(events, open(outpath, 'x'), indent=0)
goals = [e for e in events if e['kind'] == 'goal']
print(scen, 'max_cost', max_cost, 'confirm', confirm, '| goals', [(g['t'], g['x'], g['y'], g['cell']) for g in goals][:6], 'total', len(goals),
      '| canceled', [(e['t'], e['n']) for e in events if e['kind'] == 'canceled'][:6],
      '| status', [(e['t'], e['s']) for e in events if e['kind'] == 'status'],
      '| pause', [e['t'] for e in events if e['kind'] == 'resume_pub'], '| end', events[-1]['t'])
ex.shutdown(timeout_sec=2.0)
rclpy.shutdown()
