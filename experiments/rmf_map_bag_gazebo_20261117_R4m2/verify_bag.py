#!/usr/bin/env python3
"""Verify the rosbag written by the web recording session of a run_e2e.py run. READS the bag only (works on a decompressed COPY in a temp dir).
PASS only for messages actually present in the SQLite file with the right type and non-trivial content; a topic that merely exists is not a PASS.
Then replays the bag on a second isolated ROS domain and compares what comes back with the recorded messages.
usage: verify_bag.py <run output dir>   exit 0 = all REQUIRED checks PASS"""
import hashlib, json, os, sqlite3, subprocess, sys, tempfile, time
from pathlib import Path
import numpy as np, rclpy, yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d = Path(sys.argv[1]); mode = json.loads((d / 'mode.json').read_text())
bags = sorted(d.glob('recordings/*/*/bag')); R = []; out = {'run': str(d), 'mode': mode, 'checks': R}


def chk(name, ok, detail, required=True):
    R.append({'check': name, 'result': 'PASS' if ok else ('FAIL' if required else 'INFO-MISSING'), 'required': required, 'detail': detail}); print(R[-1]['result'], name, '-', detail, flush=True)


if len(bags) != 1: chk('bag directory found', False, f'{len(bags)} bags under recordings/'); (d / 'verify.json').write_text(json.dumps(out, indent=1)); sys.exit(1)
bag = bags[0]; meta = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
tmp = Path(tempfile.mkdtemp(prefix='bagverify-')); files = [bag / f['path'] for f in meta['files']]
dbs = []
for f in files:
    if not f.exists() and (f.parent / (f.name + '.zstd')).exists(): f = f.parent / (f.name + '.zstd')      # metadata lists bag_0.db3; compression_mode=file stores bag_0.db3.zstd
    if f.suffix == '.zstd': subprocess.run(['zstd', '-q', '-d', str(f), '-o', str(tmp / f.stem)], check=True); dbs.append(tmp / f.stem)
    else: dbs.append(f)
con = [sqlite3.connect(f'file:{p}?mode=ro', uri=True) for p in dbs]
types = {}; counts = {}
for c in con:
    for tid, name, typ in c.execute('select id,name,type from topics'): types.setdefault(name, set()).add(typ)
topic_rows = {}
for c in con:
    for tid, name in c.execute('select id,name from topics'):
        n = c.execute('select count(*) from messages where topic_id=?', (tid,)).fetchone()[0]; counts[name] = counts.get(name, 0) + n; topic_rows.setdefault(name, []).append((c, tid))
out['topics'] = {k: {'types': sorted(types[k]), 'messages': counts[k]} for k in sorted(types)}
mi = {t['topic_metadata']['name']: (t['topic_metadata']['type'], t['message_count']) for t in meta['topics_with_message_count']}
chk('metadata.yaml topics agree with SQLite (type and count)', all(mi.get(k, (None, None)) == (sorted(types[k])[0], counts[k]) for k in types) and set(mi) == set(types), f'{len(types)} topics, metadata {len(mi)}')
chk('no topic has more than one type', all(len(v) == 1 for v in types.values()), {k: sorted(v) for k, v in types.items() if len(v) > 1} or 'all single-type')


def msgs(topic):
    typ = get_message(sorted(types[topic])[0]); res = []
    for c, tid in topic_rows.get(topic, []):
        for ts, data in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid,)): res.append((ts, deserialize_message(bytes(data), typ)))
    return res


m = msgs('/map') if '/map' in types else []
chk('/map recorded as nav_msgs/msg/OccupancyGrid with messages', '/map' in types and sorted(types['/map']) == ['nav_msgs/msg/OccupancyGrid'] and len(m) > 0, f'types={sorted(types.get("/map", []))} messages={len(m)}')
mapinfo = None
if m:
    g = m[-1][1]; a = np.array(g.data, dtype=np.int16); mapinfo = dict(width=g.info.width, height=g.info.height, res=g.info.resolution, frame=g.header.frame_id, known=int((a >= 0).sum()), occupied=int((a > 50).sum()), sha=hashlib.sha256(bytes(g.data)).hexdigest()[:16])
    chk('/map last message holds real SLAM content (known cells>0, occupied>0, size>1x1)', mapinfo['known'] > 100 and mapinfo['occupied'] > 0 and mapinfo['width'] > 1, mapinfo)
bmm = msgs('/rmf/building_map') if '/rmf/building_map' in types else []
chk('/rmf/building_map recorded as rmf_building_map_msgs/msg/BuildingMap with messages', '/rmf/building_map' in types and sorted(types['/rmf/building_map']) == ['rmf_building_map_msgs/msg/BuildingMap'] and len(bmm) > 0, f'types={sorted(types.get("/rmf/building_map", []))} messages={len(bmm)}', required=not mode['shim'] or True)
bminfo = None
if bmm:
    b = bmm[-1][1]; bminfo = dict(name=b.name, levels=[l.name for l in b.levels], nav_graph_counts=[len(l.nav_graphs) for l in b.levels], sha=hashlib.sha256(bytes(json.dumps([b.name] + [l.name for l in b.levels]), 'utf8')).hexdigest()[:16])
    chk('BuildingMap content has levels', len(bminfo['levels']) > 0, bminfo)
chk('/map is not also present under BuildingMap type in the bag', not any('BuildingMap' in t for t in types.get('/map', [])), sorted(types.get('/map', [])))
for t, req in (('/scan', True), ('/tf', True), ('/tf_static', True), ('/odom', True), ('/odom_nav2', True), ('/odometry/lidar_odom', True), ('/scan_slam', True)):
    chk(f'{t} has recorded messages', counts.get(t, 0) > 0, {'types': sorted(types.get(t, [])), 'messages': counts.get(t, 0)}, required=req)
cam = [t for t in types if 'camera_info' in t.lower() or 'image' in t.lower()]
chk('CameraInfo / raw image topics recorded', bool(cam), {'recorded': cam, 'note': 'not in the fixed recorder profile (CORE_TOPICS + /scan_slam + /rmf/building_map) and not published by this sim graph (see graph-*.log)'}, required=False)
tf = msgs('/tf') if '/tf' in types else []
edges = {(t.header.frame_id, t.child_frame_id) for _, m_ in tf for t in m_.transforms}
chk('/tf contains map->odom (SLAM) and odom->base_footprint', ('map', 'odom') in edges and ('odom', 'base_footprint') in edges, sorted(edges)[:12])
# ---------------- replay on a second isolated domain
dom2 = str((int(os.environ['ROS_DOMAIN_ID']) + 37) % 230 + 1); env = dict(os.environ, ROS_DOMAIN_ID=dom2, ROS_LOCALHOST_ONLY='1')
got = {}
if m and bmm:
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from rmf_building_map_msgs.msg import BuildingMap
    os.environ['ROS_DOMAIN_ID'] = dom2; rclpy.init(); n = rclpy.create_node('bag_replay_probe'); q = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(OccupancyGrid, '/map', lambda x: got.setdefault('map', []).append(x), q); n.create_subscription(BuildingMap, '/rmf/building_map', lambda x: got.setdefault('bm', []).append(x), q)
    pl = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--topics', '/map', '/rmf/building_map', '--clock'], env=env, stdout=(d / 'replay.log').open('w'), stderr=subprocess.STDOUT)
    t0 = time.time()
    while time.time() - t0 < 90 and pl.poll() is None: rclpy.spin_once(n, timeout_sec=0.1)
    for _ in range(20): rclpy.spin_once(n, timeout_sec=0.1)
    if pl.poll() is None: pl.terminate()
    chk('replay restores OccupancyGrid /map messages', len(got.get('map', [])) > 0, f'{len(got.get("map", []))} of {len(m)} recorded')
    if got.get('map') and mapinfo: chk('replayed OccupancyGrid data identical to a recorded message', any(hashlib.sha256(bytes(x.data)).hexdigest()[:16] == hashlib.sha256(bytes(y.data)).hexdigest()[:16] and x.info.width == y.info.width for x in got['map'] for _, y in m), {'replayed': len(got['map'])})
    chk('replay restores BuildingMap /rmf/building_map messages', len(got.get('bm', [])) > 0, f'{len(got.get("bm", []))} of {len(bmm)} recorded')
    if got.get('bm') and bminfo: chk('replayed BuildingMap levels equal recorded', [l.name for l in got['bm'][-1].levels] == bminfo['levels'], [l.name for l in got['bm'][-1].levels])
    n.destroy_node(); rclpy.shutdown()
else: chk('replay restores map messages', False, 'nothing to replay (a map topic has no recorded messages)')
out['summary'] = {'required_fail': [c['check'] for c in R if c['required'] and c['result'] == 'FAIL'], 'info_missing': [c['check'] for c in R if c['result'] == 'INFO-MISSING']}
out['bag'] = str(bag); out['topics_total'] = len(types); (d / 'verify.json').write_text(json.dumps(out, indent=1, default=str)); print('SUMMARY', json.dumps(out['summary']))
sys.exit(1 if out['summary']['required_fail'] else 0)
