#!/usr/bin/env python3
"""통합 지도 도구(Claude-05, 2026-11-30). Central(노트북) 쪽에서 돌린다. 판정 규칙은 depth_map_core.py.

사용
  관측(맵핑하는 동안 계속, Central과 같은 ROS_DOMAIN_ID·DDS 프로파일에서):
    python3 depth_map_tool.py observe --out <새 폴더> [--sim-time]
    → <폴더>/depth_obs.json 을 2 s마다 갱신(Ctrl-C로 끝낼 때도 저장). 구독만 하며 아무 명령도 내지 않는다.
  병합(맵핑 일시정지·SAVE 뒤, ROS 불필요):
    python3 depth_map_tool.py merge --obs <폴더>/depth_obs.json --map <원본 map.yaml> --out <결과 폴더> --site sim|real
    → <결과 폴더>/merged/<원본 이름>_dm/{map.pgm,map.yaml,provenance.json,preview.png}
원본 지도(pgm·yaml·pose graph)는 읽기만 한다. 같은 결과 폴더가 있으면 덮지 않고 실패한다.
주행·위치추정(AMCL·static layer)에는 **원본**을 쓴다. 통합본은 사람이 낮은 장애물 위치를 보기 위한 표시용이다.
"""
import argparse
import hashlib
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import depth_map_core as core  # noqa: E402

TF_WAIT_S = 0.4
ALIGN_WARN_M = 0.15            # 관측 중 map→odom 한 번 보정이 이보다 크면 병합 결과에 어긋남 경고(지도 3칸)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_atomic(path, data):
    tmp = Path(str(path) + '.tmp')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def observe(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from tf2_ros import Buffer, TransformException, TransformListener
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)

    def rt(transform):
        q, t = transform.rotation, transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return R, np.array([t.x, t.y, t.z])

    class Observer(Node):
        def __init__(self):
            super().__init__('depth_map_observer', parameter_overrides=[Parameter('use_sim_time', value=bool(args.sim_time))])
            self.obs = core.Observations()
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.pending = {}                      # stamp_ns → {'mark': msg, 'clear': msg, 'since': wall}
            self.stats = {'paired': 0, 'processed': 0, 'tf_dropped': 0, 'unpaired_dropped': 0, 'see_through': 0,
                          'map_to_odom_max_step_m': 0.0, 'map_to_odom_max_step_rad': 0.0}
            self.prev_correction = None
            q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: self.on_cloud('mark', m), q)
            self.create_subscription(PointCloud2, '/depth_obstacles/clearing_points', lambda m: self.on_cloud('clear', m), q)
            self.create_timer(0.05, self.process)
            self.create_timer(0.2, self.track_robot)

        def on_cloud(self, kind, msg):
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            self.pending.setdefault(key, {'since': time.monotonic()})[kind] = msg

        def process(self):
            for key in sorted(self.pending):
                item = self.pending[key]
                age = time.monotonic() - item['since']
                if 'mark' not in item or 'clear' not in item:
                    if age > 1.0:
                        del self.pending[key]
                        self.stats['unpaired_dropped'] += 1
                    continue
                header = item['mark'].header
                try:
                    tr = self.tf.lookup_transform('map', header.frame_id, rclpy.time.Time.from_msg(header.stamp))
                except TransformException:
                    if age > TF_WAIT_S + 0.6:          # map→odom은 SLAM이 늦게 낸다: 잠시 기다린 뒤 버린다
                        del self.pending[key]
                        self.stats['tf_dropped'] += 1
                    continue
                del self.pending[key]
                self.stats['paired'] += 1
                self.frame(header, tr.transform, item['mark'], item['clear'])

        def frame(self, header, transform, mark, clear):
            R, t = rt(transform)
            read = lambda m: point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3).astype(float)
            marked, cleared = read(mark), read(clear)
            stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
            seen = self.obs.add_frame(stamp, marked @ R.T + t, np.linalg.norm(marked, axis=1))
            self.stats['see_through'] += self.obs.see_through((R.T, -R.T @ t), cleared, seen)
            self.stats['processed'] += 1

        def track_robot(self):
            try:
                base = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
                corr = self.tf.lookup_transform('map', 'odom', rclpy.time.Time()).transform
            except TransformException:
                return
            self.obs.robot_at(base.translation.x, base.translation.y)
            yaw = math.atan2(2 * (corr.rotation.w * corr.rotation.z), 1 - 2 * corr.rotation.z ** 2)
            now = (corr.translation.x, corr.translation.y, yaw)
            if self.prev_correction is not None:
                # SLAM 보정의 한 번 크기. 크면 그 전에 모은 점이 지금 지도와 어긋날 수 있다.
                step = math.hypot(now[0] - self.prev_correction[0], now[1] - self.prev_correction[1])
                dyaw = abs(math.atan2(math.sin(yaw - self.prev_correction[2]), math.cos(yaw - self.prev_correction[2])))
                self.stats['map_to_odom_max_step_m'] = max(self.stats['map_to_odom_max_step_m'], round(step, 3))
                self.stats['map_to_odom_max_step_rad'] = max(self.stats['map_to_odom_max_step_rad'], round(dyaw, 3))
            self.prev_correction = now

        def save(self):
            data = dict(self.obs.to_json(), stats=self.stats, sim_time=bool(args.sim_time), saved_wall=time.time())
            write_atomic(out / 'depth_obs.json', json.dumps(data).encode())

    stop = []
    rclpy.init()
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    node = Observer()
    last_save, last_print = 0.0, 0.0
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_save > 2.0:
                node.save()
                last_save = now
            if now - last_print > 10.0:
                v = list(node.obs.verdicts().values())
                print('DEPTH_OBS frames=%d cells=%d accept=%d %s' % (node.stats['processed'], len(v), v.count('accept'),
                                                                    json.dumps(node.stats)), flush=True)
                last_print = now
    finally:
        node.save()
        print('DEPTH_OBS_SAVED %s frames=%d' % (out / 'depth_obs.json', node.stats['processed']), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def merge(args):
    yaml_path = Path(args.map).resolve(strict=True)
    meta = yaml.safe_load(yaml_path.read_text())
    pgm_path = (yaml_path.parent / meta['image']).resolve(strict=True)
    if meta.get('negate', 0) or meta.get('mode', 'trinary') != 'trinary':
        raise SystemExit('MERGE_REJECTED: negate 0·trinary 원본만 지원합니다')
    obs_data = json.loads(Path(args.obs).read_text())
    obs = core.Observations.from_json(obs_data)
    if obs.frames == 0:
        raise SystemExit('MERGE_REJECTED: 관측한 Depth 영상이 없습니다(통합 지도를 만들지 않음)')
    if bool(obs_data.get('sim_time')) != (args.site == 'sim'):
        raise SystemExit('MERGE_REJECTED: 관측 파일의 sim_time과 --site가 맞지 않습니다')
    original = core.read_pgm(pgm_path.read_bytes())
    origin = [float(v) for v in meta['origin']]
    res = float(meta['resolution'])
    if abs(origin[2]) > 1e-6:
        raise SystemExit('MERGE_REJECTED: 회전한 원점(yaw≠0)은 지원하지 않습니다')
    merged, counts, added = core.merge(original, origin[:2], res, obs)
    name = pgm_path.stem + '_dm'
    out = Path(args.out).resolve() / 'merged' / name
    out.mkdir(parents=True, exist_ok=False)
    (out / 'map.pgm').write_bytes(core.write_pgm(merged))
    (out / 'map.yaml').write_text('image: map.pgm\nmode: trinary\nresolution: %r\norigin: [%r, %r, %r]\nnegate: 0\n'
                                  'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % (res, origin[0], origin[1], origin[2]))
    # 관측 중 SLAM이 지도를 크게 보정했으면 그 전에 모은 점은 지금 지도와 어긋나 있을 수 있다(Gazebo에서 최대 2.4 m).
    step = float((obs_data.get('stats') or {}).get('map_to_odom_max_step_m') or 0.0)
    warning = step > ALIGN_WARN_M
    provenance = {
        'alignment_warning': warning, 'map_to_odom_max_step_m': step,
        'kind': 'lidar_depth_merge', 'site': args.site, 'real_site': args.site == 'real', 'created_wall': time.time(),
        'use': '표시용. 주행·위치추정에는 원본 지도를 쓴다.',
        'original': {'yaml': str(yaml_path), 'yaml_sha256': sha(yaml_path), 'pgm': str(pgm_path), 'pgm_sha256': sha(pgm_path)},
        'observations': {'file': str(Path(args.obs).resolve()), 'sha256': sha(args.obs), 'stats': obs_data.get('stats')},
        'width': int(merged.shape[1]), 'height': int(merged.shape[0]), 'resolution': res, 'origin': origin,
        'added_cells': len(added), 'counts': counts,
        'criteria': {k: getattr(core, k) for k in ('CELL', 'MIN_POINTS_PER_FRAME', 'MARK_MAX_RANGE', 'MIN_HITS', 'MIN_SPAN_S',
                                                   'MISS_LIMIT', 'SEE_THROUGH_MARGIN', 'ROBOT_PASS_RADIUS', 'NEAR_OCCUPIED_M')},
        'limits': ['오래 머문 일시 장애물을 다시 보지 않으면 남을 수 있음', '관측 뒤 SLAM 보정만큼 어긋날 수 있음',
                   '카메라가 보지 못한 낮은 장애물은 없음', '미관측 영역을 자유로 바꾸지 않음'],
        'merged_pgm_sha256': sha(out / 'map.pgm'), 'merged_yaml_sha256': sha(out / 'map.yaml')}
    (out / 'provenance.json').write_text(json.dumps(provenance, ensure_ascii=False, indent=1))
    try:
        from PIL import Image
        rgb = np.repeat(merged[:, :, None], 3, axis=2)
        for r, c in added:
            rgb[r, c] = (220, 30, 30)                       # 빨강 = Depth로 더한 칸
        Image.fromarray(rgb).resize((merged.shape[1] * 3, merged.shape[0] * 3), Image.NEAREST).save(out / 'preview.png')
    except ImportError:
        print('PIL이 없어 preview.png를 만들지 않았습니다', flush=True)
    if warning:
        print('MERGE_WARNING 관측 중 SLAM 보정 최대 %.2f m(> %.2f m): 추가 칸의 위치를 preview.png와 현장에서 확인하세요' % (step, ALIGN_WARN_M), flush=True)
    print('MERGE_OK %s added=%d %s' % (out, len(added), json.dumps(counts)), flush=True)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    o = sub.add_parser('observe')
    o.add_argument('--out', required=True)
    o.add_argument('--sim-time', action='store_true')
    m = sub.add_parser('merge')
    m.add_argument('--obs', required=True)
    m.add_argument('--map', required=True)
    m.add_argument('--out', required=True)
    m.add_argument('--site', required=True, choices=('sim', 'real'))
    args = ap.parse_args(argv)
    return observe(args) if args.cmd == 'observe' else merge(args)


if __name__ == '__main__':
    sys.exit(main())
