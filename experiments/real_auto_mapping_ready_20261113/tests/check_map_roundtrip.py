"""Verify a real map roundtrip using copied field artifacts in an isolated ROS domain."""

from collections import Counter
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from PIL import Image
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from session import MAP_SAVE_TOPIC, preserve_map_metadata, raster_save_command


def request(node, kind, path, message):
    client = node.create_client(kind, path)
    try:
        assert client.wait_for_service(5), path
        future = client.call_async(message)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        result = future.result()
        assert result is not None, path
        return result
    finally:
        node.destroy_client(client)


def reload_map(node, path, output):
    executable = Path(get_package_prefix('nav2_map_server')) / 'lib/nav2_map_server/map_server'
    with (output / (path.stem + '.log')).open('w') as log:
        server = subprocess.Popen(
            [str(executable), '--ros-args', '-p', f'yaml_filename:={path}',
             '-p', 'topic_name:=/reloaded_test_map'], stdout=log, stderr=log)
        try:
            for step in (1, 3):
                transition = ChangeState.Request()
                transition.transition.id = step
                assert request(node, ChangeState, '/map_server/change_state', transition).success
            return request(node, GetMap, '/map_server/map', GetMap.Request()).map
        finally:
            server.send_signal(signal.SIGINT)
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()


def compare(label, reference, grid):
    assert len(reference) == len(grid.data)
    changes = Counter((before, after) for before, after in zip(reference, grid.data)
                      if before != after)
    count = sum(changes.values())
    print(label, {'counts': dict(Counter(grid.data)), 'changes': dict(changes),
                  'mismatch_ratio': count / len(reference), 'info': str(grid.info)}, flush=True)
    return count


def main(directory):
    original = directory / 'map_001.yaml'
    output = Path(tempfile.mkdtemp(prefix='map_roundtrip_', dir=directory))
    print('Artifacts:', output, flush=True)
    threshold_copy = output / 'threshold_only.yaml'
    metadata = yaml.safe_load(original.read_text())
    metadata.update(image=str(directory / 'map_001.pgm'), free_thresh=0.196)
    threshold_copy.write_text(yaml.safe_dump(metadata))
    with Image.open(directory / 'map_001.pgm') as image:
        print('PGM histogram', dict(Counter(image.getdata())), flush=True)

    with sqlite3.connect((directory / 'field.db3').as_uri() + '?mode=ro', uri=True) as db:
        data, = db.execute(
            "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/map') "
            "ORDER BY timestamp LIMIT 1").fetchone()
    grid = deserialize_message(data, OccupancyGrid)
    snapshot = json.loads((directory / 'saved_snapshot.json').read_text())
    print('Saved diagnostic', dict(Counter(snapshot['data'])), snapshot['origin'], flush=True)
    print('Frozen grid', dict(Counter(grid.data)), grid.info, flush=True)

    rclpy.init()
    node = rclpy.create_node('frozen_map_fixture')
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(OccupancyGrid, MAP_SAVE_TOPIC, qos)
        publisher.publish(grid)
        saved = output / 'new_save'
        with (output / 'saver.log').open('w') as log:
            subprocess.run(raster_save_command(saved, False), stdout=log, stderr=log,
                           check=True, timeout=20)
        preserve_map_metadata(saved.with_suffix('.yaml'), grid)

        old = reload_map(node, original, output)
        assert compare('original', snapshot['data'], old) > 0
        patched = reload_map(node, threshold_copy, output)
        assert compare('threshold copy', snapshot['data'], patched) == 0
        restored = reload_map(node, saved.with_suffix('.yaml'), output)
        assert compare('new CLI frozen snapshot', grid.data, restored) == 0
        assert (restored.info.width, restored.info.height) == (grid.info.width, grid.info.height)
        assert restored.info.resolution == grid.info.resolution
        assert restored.info.origin == grid.info.origin
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '77') == '77':
        raise SystemExit('Set a dedicated local ROS domain distinct from domain 77')
    main(Path(sys.argv[1]).resolve())
