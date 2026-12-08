#!/usr/bin/env python3
"""
depth_obstacle_filter_node.py
Integrated DaBai Depth Camera Obstacle Filter for Nav2 Costmap:
- Subscribes to /camera/depth/points.
- Transforms points into height_frame (base_footprint).
- Filters points in vertical window [0.025m, 0.35m] to capture low crossbars / sled rails / hurdles.
- Publishes /depth_obstacles/points with RELIABLE QoS (compatible with Nav2 ObstacleLayer).
- Publishes /depth_obstacles/clearing_points and /auto_mapping/depth_status.
"""
import json
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, ExtrapolationException, TransformListener

from limo_depth_obstacles.filtering import filter_points, stamp_age

TF_WAIT_SEC = 0.15


class DepthObstacleFilterNode(Node):
    def __init__(self):
        super().__init__('depth_obstacle_filter', automatically_declare_parameters_from_overrides=True)
        defaults = {
            'use_sim_time': False,
            'input_topic': '/camera/depth/points',
            'height_frame': 'base_footprint',
            'min_range': 0.20,
            'max_range': 2.50,
            'min_height': 0.025,
            'max_height': 0.35,
            'self_radius': 0.19,
            'processing_hz': 10.0,
            'data_timeout_sec': 0.38,
            'point_stride': 1,
            'latest_frame_policy': True
        }
        for name, value in defaults.items():
            if not self.has_parameter(name):
                self.declare_parameter(name, value)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

        # Use RELIABLE QoS so Nav2 Costmap ObstacleLayer (which requests RELIABLE) connects without rejection
        qos_pub = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.latest_frame_policy = bool(self.p('latest_frame_policy'))
        qos_sub = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1 if self.latest_frame_policy else 10,
                             reliability=ReliabilityPolicy.BEST_EFFORT)

        self.obstacles = self.create_publisher(PointCloud2, '/depth_obstacles/points', qos_pub)
        self.clearing = self.create_publisher(PointCloud2, '/depth_obstacles/clearing_points', qos_pub)
        self.status = self.create_publisher(String, '/auto_mapping/depth_status', 10)

        # Allow subscribing to either best-effort or reliable
        self.create_subscription(PointCloud2, self.p('input_topic'), self.on_cloud, qos_sub)

        self.last_processed = float('-inf')
        self.last_valid = float('-inf')
        self.last_stamp = None
        self.pending_cloud = None
        self.latest_cloud = None
        self.tf_samples = dict(received=0, attempted=0, future=0, expired=0, resolved=0, superseded=0)
        self.tf_wait_ms_histogram = [0] * 16
        self.state = {'state': 'error', 'code': 'DEPTH_MISSING', 'message': 'No validated cloud yet'}
        self.previous_code = None
        self.create_timer(0.05, self.publish_status)
        self.create_timer(0.01, self.retry_pending_cloud)

        self.get_logger().info("DepthObstacleFilterNode initialized with RELIABLE publisher for Nav2 costmaps.")

    def p(self, name):
        return self.get_parameter(name).value

    def set_error(self, code, message):
        self.state = {'state': 'error', 'code': code, 'message': message}

    def on_cloud(self, message):
        self.tf_samples['received'] += 1
        if not self.latest_frame_policy:
            now = time.monotonic()
            if self.pending_cloud is None and now - self.last_processed >= 1.0 / self.p('processing_hz'):
                self.start_cloud(message, now)
            return
        if self.latest_cloud is not None:
            self.tf_samples['superseded'] += 1
        self.latest_cloud = message

    def retry_pending_cloud(self):
        if self.pending_cloud is not None:
            self.process_cloud(*self.pending_cloud)
            return
        now = time.monotonic()
        if self.latest_cloud is None or now - self.last_processed < 1.0 / self.p('processing_hz'):
            return
        message, self.latest_cloud = self.latest_cloud, None
        self.start_cloud(message, now)

    def start_cloud(self, message, now):
        self.last_processed = now
        self.tf_samples['attempted'] += 1
        self.process_cloud(message, now + TF_WAIT_SEC)

    def process_cloud(self, message, deadline):
        retrying = self.pending_cloud is not None
        self.pending_cloud = None
        processing_start = time.monotonic()
        try:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            age = stamp_age(self.get_clock().now().nanoseconds / 1e9, stamp)
            if not message.header.frame_id or stamp <= 0 or age < -0.2:
                self.set_error('DEPTH_INVALID_STAMP', f'Invalid frame/capture stamp: age={age:.3f}s')
                return
            if age > self.p('data_timeout_sec'):
                self.set_error('DEPTH_STALE', f'Cloud expired before processing: age={age:.3f}s')
                return

            if self.last_stamp is not None and stamp <= self.last_stamp:
                self.set_error('DEPTH_REPEATED_STAMP', 'Camera stamp is not advancing')
                return

            target, source = self.p('height_frame'), message.header.frame_id
            try:
                transform = self.tf.lookup_transform(
                    target, source, rclpy.time.Time.from_msg(message.header.stamp)
                )
            except ExtrapolationException:
                # A newer camera TF can arrive after this cloud. Wait without
                # blocking the listener or changing the observation timestamp.
                latest = self.tf.lookup_transform(target, source, rclpy.time.Time())
                latest_stamp = latest.header.stamp.sec + latest.header.stamp.nanosec / 1e9
                if latest_stamp != 0 and latest_stamp < stamp:
                    if not retrying:
                        self.tf_samples['future'] += 1
                    if time.monotonic() < deadline:
                        self.pending_cloud = (message, deadline)
                        return
                    self.tf_samples['expired'] += 1
                raise

            if retrying:
                self.tf_samples['resolved'] += 1
                wait_sec = time.monotonic() - (deadline - TF_WAIT_SEC)
                bucket = max(0, min(15, int(wait_sec * 100)))
                self.tf_wait_ms_histogram[bucket] += 1

            raw = point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=False)
            stride = self.p('point_stride')
            points = np.column_stack([raw[name].ravel()[::stride] for name in ('x', 'y', 'z')])
            marked, clear, counts = filter_points(
                points, transform.transform,
                self.p('min_range'), self.p('max_range'),
                self.p('min_height'), self.p('max_height'),
                self.p('self_radius')
            )

            if counts['valid_points'] == 0:
                self.set_error('DEPTH_NO_VALID_POINTS', 'No finite in-range camera observations')
                return

            marked_count = counts.get('marked_points', 0)
            if marked_count > 10:
                now_t = time.monotonic()
                if not hasattr(self, '_last_warn_t') or (now_t - self._last_warn_t > 1.5):
                    self._last_warn_t = now_t
                    self.get_logger().warn(
                        f"[3D OBSTACLE DETECTED] DaBai Depth marked {marked_count} low obstacle points in window [{self.p('min_height')}, {self.p('max_height')}]m"
                    )

            obstacle_cloud = point_cloud2.create_cloud_xyz32(message.header, marked)
            clearing_cloud = point_cloud2.create_cloud_xyz32(message.header, clear)
            # Processing and serialization may consume the remaining freshness budget.
            output_age = stamp_age(self.get_clock().now().nanoseconds / 1e9, stamp)
            if self.latest_frame_policy and not (-0.2 <= output_age <= self.p('data_timeout_sec')):
                self.set_error('DEPTH_STALE', f'Cloud expired before publish: age={output_age:.3f}s')
                return
            self.obstacles.publish(obstacle_cloud)
            self.clearing.publish(clearing_cloud)
            self.last_valid = time.monotonic()
            self.last_stamp = stamp
            self.state = {
                'state': 'ready', 'code': 'DEPTH_READY', 'message': '', **counts,
                'source_frame': message.header.frame_id, 'source_stamp_sec': stamp,
                'input_age_sec': age, 'output_age_sec': output_age,
                'processing_sec': time.monotonic() - processing_start,
                'tf_wait_sec': max(0.0, processing_start - (deadline - TF_WAIT_SEC)) if retrying else 0.0
            }
        except Exception as exc:
            self.get_logger().error(f"[DEPTH FILTER/TF ERROR] {type(exc).__name__}: {exc}")
            self.set_error('DEPTH_FILTER_OR_TF_ERROR', f'{type(exc).__name__}: {exc}')

    def publish_status(self):
        payload = dict(self.state)
        payload['tf_timing'] = dict(self.tf_samples, resolved_wait_10ms_bins=self.tf_wait_ms_histogram)
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if payload['state'] == 'ready':
            if self.last_stamp is not None:
                age = stamp_age(now_sec, self.last_stamp)
                if not (-0.2 <= age <= self.p('data_timeout_sec')):
                    payload.update(state='error', code='DEPTH_STALE', message=f'Depth age={age:.3f}s')
                    self.state = payload
                    self.get_logger().error(f"[DEPTH SENSOR STALE] PointCloud age={age:.3f}s exceeds {self.p('data_timeout_sec')}s")
        if payload['code'] != self.previous_code:
            self.get_logger().info('DEPTH_STATUS ' + json.dumps(payload, ensure_ascii=False))
            self.previous_code = payload['code']

        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DepthObstacleFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
