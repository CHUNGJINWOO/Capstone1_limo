"""Read actual ROS sensor/TF/action state. No velocity or gate-reset publisher."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan, Imu, PointCloud2
from std_msgs.msg import String, Bool
from explore_lite_msgs.msg import ExploreStatus
from tf2_ros import Buffer, TransformListener

from common import write_json


class Monitor(Node):
    def __init__(self, directory, *, simulation=False, drive=False):
        super().__init__('real_mapping_session_monitor', parameter_overrides=[Parameter('use_sim_time', value=simulation)])
        self.directory = directory
        self.simulation = simulation
        self.output = '/cmd_vel' if drive or simulation else '/cmd_vel_locked'
        self.values = {}
        self.arrivals = {}
        self.counts = {}
        self.stamps = {}
        self.goals = {}
        self.safety_events = []
        self.maps = {}
        self.lifecycle = {}
        self.pending = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.journal = (directory / 'monitor.jsonl').open('a')
        sensor = qos_profile_sensor_data
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        for key, topic in [('scan', '/scan'), ('scan_slam', '/scan_slam')]:
            self.create_subscription(LaserScan, topic, lambda m, k=key: self.scan(k, m), sensor)
        for key, topic in [('odom', '/odom'), ('odom_nav2', '/odom_nav2')]:
            self.create_subscription(Odometry, topic, lambda m, k=key: self.odom(k, m), sensor)
        self.create_subscription(Imu, '/imu', lambda m: self.received('imu', m), sensor)
        self.create_subscription(PointCloud2, '/camera/depth/points', lambda m: self.received('depth_cloud', m), sensor)
        self.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: self.received('depth_obstacles', m), sensor)
        for key, topic in [('gate', '/stall_detector/status_json'), ('depth_status', '/auto_mapping/depth_status')]:
            self.create_subscription(String, topic, lambda m, k=key: self.status(k, m), 10)
        for key, topic in [('map', '/map'), ('global_costmap', '/global_costmap/costmap'), ('local_costmap', '/local_costmap/costmap')]:
            self.create_subscription(OccupancyGrid, topic, lambda m, k=key: self.grid(k, m), latched)
        self.create_subscription(Twist, self.output, lambda m: self.velocity(m), 20)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.goal_status, latched)
        self.create_subscription(ExploreStatus, '/explore/status', lambda m: self.values.update(explore_status=m.status), latched)
        self.create_subscription(Path, '/plan', self.plan, 10)
        if simulation:
            self.create_subscription(Odometry, '/ground_truth/world_odom', lambda m: self.odom('native_gt', m), 10)
        else:
            from limo_msgs.msg import LimoStatus
            self.create_subscription(LimoStatus, '/limo_status', self.limo_status, sensor)
        self.pause_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.cancel = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.state_clients = {name: self.create_client(GetState, f'/{name}/get_state')
                              for name in ['controller_server', 'planner_server', 'bt_navigator']}
        self.create_timer(1, self.poll_lifecycle)
        self.create_timer(.5, self.record)

    def received(self, key, message=None):
        self.arrivals[key] = time.monotonic()
        self.counts[key] = self.counts.get(key, 0) + 1
        if message is not None and hasattr(message, 'header'):
            self.stamps[key] = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if key == 'depth_cloud':
                self.values['depth_frame'] = message.header.frame_id

    def scan(self, key, message):
        self.received(key, message)
        self.values[key + '_beams'] = len(message.ranges)

    def odom(self, key, message):
        self.received(key, message)
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.values[key] = {'x': p.x, 'y': p.y, 'yaw': math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                            'vx': message.twist.twist.linear.x, 'wz': message.twist.twist.angular.z}

    def status(self, key, message):
        self.received(key)
        try:
            self.values[key] = json.loads(message.data)
        except ValueError:
            self.values[key] = {'state': 'INVALID_JSON'}
        if key == 'gate' and self.values[key].get('state') not in ('NORMAL','STALL_PENDING','INITIALIZING'):
            self.safety_events.append({'wall':time.time(),'state':self.values[key].get('state','UNKNOWN')})

    def grid(self, key, message):
        self.received(key, message)
        self.maps[key] = message
        self.values[key] = {'width': message.info.width, 'height': message.info.height,
                            'resolution': message.info.resolution,
                            'known': sum(v >= 0 for v in message.data),
                            'free': sum(v == 0 for v in message.data)}

    def velocity(self, message):
        self.received('cmd_output')
        self.values['output_velocity'] = {'vx': message.linear.x, 'wz': message.angular.z}

    def limo_status(self, message):
        self.received('limo_status')
        self.values.update(motion_mode=message.motion_mode, robot_error_code=message.error_code,
                           battery_voltage=message.battery_voltage)

    def goal_status(self, message):
        self.received('goal_status')
        for goal in message.status_list:
            key = bytes(goal.goal_info.goal_id.uuid).hex()
            self.goals[key] = goal.status

    def plan(self, message):
        self.received('plan')
        if message.poses:
            p = message.poses[-1].pose.position
            self.values['plan_endpoint'] = {'x': p.x, 'y': p.y, 'frame': message.header.frame_id,
                                            'meaning': 'plan endpoint, not an independently observed Frontier request'}

    def poll_lifecycle(self):
        for name, client in self.state_clients.items():
            if name in self.pending or not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            self.pending[name] = future
            def done(f, key=name):
                self.pending.pop(key, None)
                try:
                    self.lifecycle[key] = (f.result().current_state.id, time.monotonic())
                except Exception:
                    self.lifecycle.pop(key, None)
            future.add_done_callback(done)

    def snapshot(self):
        now = time.monotonic()
        result = dict(self.values, wall=time.time(), ros_time=self.get_clock().now().nanoseconds/1e9,
                      age={k: round(now-v, 3) for k, v in self.arrivals.items()},
                      counts=dict(self.counts), goals=dict(self.goals))
        result['stamp_age'] = {k: round(result['ros_time']-v, 3) for k, v in self.stamps.items()}
        result['nav2_active'] = all(self.lifecycle.get(k, (0, 0))[0] == 3 and
                                     now-self.lifecycle[k][1] < 4 for k in self.state_clients)
        result['tf'] = {}
        for parent, child in [('map','odom'), ('odom','base_footprint'), ('base_footprint','laser_link')]:
            try:
                transform = self.buffer.lookup_transform(parent, child, rclpy.time.Time())
                result['tf'][parent+'->'+child] = True
            except Exception:
                result['tf'][parent+'->'+child] = False
        try:
            t = self.buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
            result['map_pose'] = [t.transform.translation.x, t.transform.translation.y]
        except Exception:
            pass
        if result.get('depth_frame'):
            try:
                self.buffer.lookup_transform('base_footprint', result['depth_frame'], rclpy.time.Time())
                result['depth_tf'] = True
            except Exception:
                result['depth_tf'] = False
        def endpoints(topic):
            return sorted([{'name': p.node_name, 'namespace': p.node_namespace}
                           for p in self.get_publishers_info_by_topic(topic)], key=lambda p:(p['namespace'],p['name']))
        result['output_publishers'] = endpoints(self.output)
        result['cmd_vel_publishers'] = endpoints('/cmd_vel')
        return result

    def record(self):
        self.journal.write(json.dumps(self.snapshot())+'\n')
        self.journal.flush()

    def dump_maps(self, tag):
        directory = self.directory / 'diagnostics'
        directory.mkdir(exist_ok=True)
        for key, message in self.maps.items():
            write_json(directory/f'{tag}_{key}.json', {'width': message.info.width, 'height': message.info.height,
                       'resolution': message.info.resolution,
                       'origin': [message.info.origin.position.x,message.info.origin.position.y],
                       'data': list(message.data)})

    def active_goals(self):
        return {key for key, status in self.goals.items() if status in (1,2,3)}

    def pause(self):
        self.pause_pub.publish(Bool(data=False))

    def close(self):
        self.journal.close()
        self.destroy_node()
