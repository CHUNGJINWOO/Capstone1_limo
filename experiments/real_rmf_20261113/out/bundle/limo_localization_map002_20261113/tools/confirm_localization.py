#!/usr/bin/env python3
"""Operator step: record that the real LIMO is localized on the SAVED map_002 (scan overlays the map in RViz at the pose below).
Read-only towards the robot/Mission Manager (viewer token, GET only); writes ONLY the local confirmation file.

  python3 tools/confirm_localization.py --config config/fleet_real.json --server-url URL --token-file VIEWER_TOKEN \
          --state-dir DIR --note "RViz: scan matches walls at start pose" --i-checked-rviz

Refuses unless: map meta + map CONTENT hash equal the saved map, the robot is online, the pose is OK in frame 'map' and lies on a FREE
cell of the saved map. The confirmation is bound to the Agent's current boot_id (restart => confirm again) and expires (default 4 h)."""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True); ap.add_argument('--server-url', required=True); ap.add_argument('--token-file', required=True)
    ap.add_argument('--state-dir', required=True); ap.add_argument('--confirmation-file'); ap.add_argument('--map-yaml', help='saved map_002.yaml on THIS machine (default: nav2_map_yaml of the config)'); ap.add_argument('--note', required=True)
    ap.add_argument('--i-checked-rviz', action='store_true', help='required: you looked at the scan overlay on the saved map in RViz')
    a = ap.parse_args(argv)
    from limo_rmf_adapter.mission_client import MissionClient
    from limo_rmf_real.frame_guard import FrameGuard, write_confirmation
    import map_tools as mt
    cfg = json.load(open(a.config))
    exp = cfg['expected_map']
    if not a.i_checked_rviz:
        print('REFUSED: add --i-checked-rviz only after the live /scan overlays the saved map at the robot pose in RViz'); return 2
    c = MissionClient(a.server_url, a.token_file)
    if c.get_me().get('role') != 'viewer':
        print('REFUSED: use the viewer token (this tool never needs more)'); return 2
    rid = cfg['mission_robot_id']
    robot = c.get_robot(rid)
    mj = c._req('GET', f'/robots/{rid}/map.json')[1] or {}
    g = FrameGuard(exp, os.path.join(a.state_dir, 'unused'), log=print)
    from limo_rmf_real.frame_guard import meta_matches
    ok, why = meta_matches(mj.get('meta'), exp)
    if not ok:
        print('REFUSED: map meta:', why); return 3
    ok, why = g._content(c, rid, mj.get('version'))
    if not ok:
        print('REFUSED:', why); return 3
    pose = ((robot.get('state') or {}).get('pose')) or {}
    if not robot.get('online') or pose.get('status') != 'OK' or pose.get('frame_id') != 'map':
        print('REFUSED: robot offline or pose not OK in frame map'); return 3
    m = mt.SavedMap(a.map_yaml or cfg['nav2_map_yaml'])
    if not m.is_free_at(pose['x'], pose['y']):
        print(f"REFUSED: pose ({pose['x']:.2f},{pose['y']:.2f}) is not on a free cell of the saved map: localization is wrong"); return 3
    boot = (robot.get('agent') or {}).get('boot_id')
    if not boot:
        print('REFUSED: Agent boot_id unknown'); return 3
    path = a.confirmation_file or os.path.join(a.state_dir, 'localization_confirmation.json')
    rec = write_confirmation(path, exp, boot, {'x': pose['x'], 'y': pose['y'], 'yaw_rad': pose.get('yaw_rad')}, a.note)
    print(f"CONFIRMED {rec['map_id']} at pose ({pose['x']:.2f},{pose['y']:.2f}) bound to agent boot {boot[:8]}.. -> {path}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
