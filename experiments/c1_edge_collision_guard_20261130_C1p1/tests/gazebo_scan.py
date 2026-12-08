#!/usr/bin/env python3
"""기존 LIMO Fortress 모델의 LiDAR SDF를 정지 시험대에서 재사용한다."""

import copy
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as xml

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from c1_guard.geometry import Trial, assess, prepare_scan
from c1_guard.node import SENSOR
from isolated_ros import Process
from test_core import FRONT, LASER

TRIAL = Trial()
HERE = Path(__file__).resolve()
MODEL = HERE.parents[3] / "capstone_ws/src/limo_capstone/models/limo_eval_diff/model.sdf"
TOPICS = ("/c1_gazebo_open", "/c1_gazebo_obstacle")


def add(parent, element, text=None, **attributes):
    child = xml.SubElement(parent, element, **attributes)
    child.text = text
    return child


def box(world, name, x, y, dimensions):
    model = add(world, "model", name=name)
    add(model, "static", "true")
    add(model, "pose", f"{x} {y} 0.25 0 0 0")
    link = add(model, "link", name="link")
    for tag in ("collision", "visual"):
        child = add(link, tag, name=tag)
        add(add(add(child, "geometry"), "box"), "size", dimensions)


def make_world(path):
    sdf = xml.Element("sdf", version="1.8")
    world = add(sdf, "world", name="c1_lidar")
    add(world, "plugin", filename="ignition-gazebo-physics-system",
        name="ignition::gazebo::systems::Physics")
    plugin = add(world, "plugin", filename="ignition-gazebo-sensors-system",
                 name="ignition::gazebo::systems::Sensors")
    add(plugin, "render_engine", "ogre2")
    original = xml.parse(MODEL).find(".//sensor[@name='lidar']")
    assert original is not None
    for index, topic in enumerate(TOPICS):
        model = add(world, "model", name=f"stand_{index}")
        add(model, "static", "true")
        add(model, "pose", f"{index * 3} 0 0 0 0 0")
        sensor = copy.deepcopy(original)
        sensor.find("topic").text = topic
        add(model, "link", name="link").append(sensor)
    box(world, "north", 2.5, 2.0, "9 0.10 0.5")
    box(world, "south", 2.5, -2.0, "9 0.10 0.5")
    box(world, "west", -2.0, 0.0, "0.10 4 0.5")
    box(world, "east", 7.0, 0.0, "0.10 4 0.5")
    box(world, "panel", 3.33, 0.0, "0.04 0.18 0.5")
    xml.ElementTree(sdf).write(path, encoding="unicode")


def main(log_dir):
    assert MODEL.is_file()
    os.environ["IGN_PARTITION"] = f"limo_c1_{os.getpid()}"
    os.environ["XDG_RUNTIME_DIR"] = str(log_dir)
    os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
    path = log_dir / "c1_lidar.sdf"
    make_world(path)
    gazebo = Process(["ign", "gazebo", "-s", "-r", "--headless-rendering", str(path)], log_dir / "gazebo.log")
    bridge = Process(["/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge",
                      *[topic + "@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" for topic in TOPICS]],
                     log_dir / "gazebo_bridge.log")
    rclpy.init()
    node = Node("c1_gazebo_scan_fixture")
    received = {}
    for topic in TOPICS:
        node.create_subscription(LaserScan, topic, lambda msg, key=topic: received.__setitem__(key, msg), SENSOR)
    try:
        gazebo.start()
        bridge.start()
        end = time.monotonic() + 25.0
        while len(received) < len(TOPICS) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(received) == len(TOPICS), ("missing Gazebo scans", tuple(received))
        for topic, expected in zip(TOPICS, ("COVERAGE_UNKNOWN", "OBSTACLE")):
            msg = received[topic]
            rays = prepare_scan(msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
                                msg.range_min, msg.range_max, TRIAL)
            result = assess(rays, LASER, FRONT, 0.0, 0.0, TRIAL)
            finite = np.asarray(msg.ranges)
            finite = finite[np.isfinite(finite)]
            print(f"Gazebo {topic} result={result} frame={msg.header.frame_id} beams={len(msg.ranges)} "
                  f"min_range={msg.range_min:.3f} min_return={min(finite, default=math.inf):.3f} "
                  f"scan_time={msg.scan_time:.3f} time_increment={msg.time_increment:.6f}", flush=True)
            assert result == expected
    finally:
        bridge.stop()
        gazebo.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    import sys
    main(Path(sys.argv[1]))
