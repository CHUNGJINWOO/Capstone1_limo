#!/usr/bin/env python3
"""STATIC validation of the prepared map_002 localization configuration (nothing is started, no ROS graph, no robot).
Checks AMCL params, RViz config, the launch composition (loads the REAL bundle's reference launch and applies the same filter the new launch
uses: exactly one SLAM include removed, no remaining map->odom authority, exactly one AMCL + one /map publisher, motor/explore locked off),
map round trip (saved map -> OccupancyGrid data -> canonical -> same content hash) and the bundle manifest.
  source /opt/ros/humble/setup.bash; source <real bundle>/env.sh; PYTHONNOUSERSITE=1 python3 tools/validate_localization_config.py [--bundle DIR]"""
import argparse
import ast
import glob
import hashlib
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'localization'))
RES = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok))); print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--bundle'); ap.add_argument('--reference-launch')
    a = ap.parse_args()
    import yaml
    import numpy as np
    from limo_rmf_real import map_identity as mi
    P = yaml.safe_load(open(os.path.join(ROOT, 'localization', 'amcl_real_map002.yaml')))['amcl']['ros__parameters']
    print('== AMCL parameters')
    check('scan from the normalized /scan_slam (same input as SLAM in the real bundle)', P['scan_topic'] == '/scan_slam')
    check('frames: map / odom / base_footprint (matches the real TF tree)', (P['global_frame_id'], P['odom_frame_id'], P['base_frame_id']) == ('map', 'odom', 'base_footprint'))
    check('AMCL broadcasts map->odom (the only authority once SLAM is removed)', P['tf_broadcast'] is True)
    check('initial pose is set by parameter (overridden by launch args), not left at RViz-only', P['set_initial_pose'] is True and set(P['initial_pose']) >= {'x', 'y', 'yaw'})
    check('differential motion model (real launch default drive_mode=diff)', 'Differential' in P['robot_model_type'])
    check('use_sim_time false (real robot)', P['use_sim_time'] is False)
    print('== RViz')
    rv = yaml.safe_load(open(os.path.join(ROOT, 'localization', 'localization.rviz')))
    tools = [t['Class'] for t in rv['Visualization Manager']['Tools']]
    check('RViz has the 2D Pose Estimate tool (/initialpose) and fixed frame map', 'rviz_default_plugins/SetInitialPose' in tools and rv['Visualization Manager']['Global Options']['Fixed Frame'] == 'map')
    print('== map round trip (static_map_publisher)')
    import static_map_publisher as smp
    yml = os.path.expanduser('~/.local/share/robot-sim-projects/limo_field_20261113/results/maps_run010/map_002.yaml')
    y, canon, pgm_sha, chash = smp.load_map(yml)
    og = smp.to_occupancy(canon)
    back = np.full(og.shape, 128, np.uint8); back[og == 0] = 255; back[og == 100] = 0; back = back[::-1, :]
    check('saved map -> OccupancyGrid data -> canonical keeps the content hash', mi.content_sha256(back) == chash == json.load(open(os.path.join(ROOT, 'config', 'fleet_real.json')))['expected_map']['content_sha256'], chash[:12])
    print('== launch composition')
    src = open(os.path.join(ROOT, 'localization', 'real_localized_map002.launch.py')).read()
    tree = ast.parse(src)
    check('launch file parses; refuses to start unless exactly one SLAM include was removed', 'assert slam == 1' in src)
    check('launch forces start_explore=false, allow_motor_drive=false, scan_normalizer=true', all(f"'{k}': '{v}'" in src for k, v in [('start_explore', 'false'), ('allow_motor_drive', 'false'), ('scan_normalizer', 'true')]))
    ref = a.reference_launch or os.environ.get('LIMO_REAL_LAUNCH')
    if ref and os.path.exists(ref):
        # The real workspaces are not installed on the laptop: map package share dirs of the SOURCE bundle (read-only) for packages missing here.
        import ament_index_python.packages as aip
        bundle_src = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(ref))))
        _orig = aip.get_package_share_directory

        def _share(name, *args, **kw):
            try:
                return _orig(name, *args, **kw)
            except Exception:
                for base in (bundle_src, os.path.join(ROOT, '..', '..', 'src', 'limo_ros2')):
                    cand = os.path.join(base, name)
                    if os.path.isdir(cand):
                        return cand
                import tempfile
                return os.path.join(tempfile.gettempdir(), 'absent_pkg_' + name)      # paths are only joined, never opened by this validator
        aip.get_package_share_directory = _share
        import launch_ros  # noqa: F401  (launch file imports get_package_share_directory by name at import time)
        sys.path.insert(0, os.path.join(ROOT, 'localization'))
        import importlib.util
        spec = importlib.util.spec_from_file_location('loc_launch', os.path.join(ROOT, 'localization', 'real_localized_map002.launch.py'))
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        ref_ld = mod._reference()
        kept, slam, explore = mod.filter_reference(ref_ld.entities)
        check('real reference launch: exactly one SLAM Toolbox include removed', slam == 1, f'slam={slam} explore_nodes_removed={explore}')
        from launch.actions import IncludeLaunchDescription
        from launch_ros.actions import Node
        from launch import LaunchContext
        left = [e for e in kept if isinstance(e, IncludeLaunchDescription) and 'slam' in mod._source_path(e.launch_description_source).lower()]
        check('no SLAM include remains', not left)
        nodes = [e for e in kept if isinstance(e, Node)]
        tf_authors = [n for n in nodes if getattr(n, 'node_executable', '') == 'static_transform_publisher' and 'map' in [str(x) for x in getattr(n, '_Node__arguments', [])] ]
        check('no other node publishes map->odom', not tf_authors)
        ld = mod.generate_launch_description()
        names = [str(getattr(e, 'node_executable', '') or '') for e in ld.entities]
        check('generated description: one AMCL (via OpaqueFunction) and one static_map_publisher process, no map_server/slam_toolbox executables',
              'map_server' not in names and 'async_slam_toolbox_node' not in names and sum(1 for e in ld.entities if e.__class__.__name__ == 'ExecuteProcess' and ''.join(getattr(x, 'text', '') for x in (e.name or [])) == 'static_map_publisher') == 1
              and sum(1 for e in ld.entities if e.__class__.__name__ == 'OpaqueFunction') == 1)
        defaults = {e.name: e.default_value for e in ld.entities if e.__class__.__name__ == 'DeclareLaunchArgument'}
        flat = {k: ''.join(getattr(t, 'text', str(t)) for t in v) if isinstance(v, (list, tuple)) else str(v) for k, v in defaults.items()}
        check('effective defaults: allow_motor_drive=false start_explore=false scan_normalizer=true',
              (flat.get('allow_motor_drive'), flat.get('start_explore'), flat.get('scan_normalizer')) == ('false', 'false', 'true'), str({k: flat.get(k) for k in ('allow_motor_drive', 'start_explore', 'scan_normalizer')}))
    else:
        print('  [SKIP] dynamic launch checks: set LIMO_REAL_LAUNCH to the real bundle launch file (sourced real env needed)')
    print('== bundle')
    if a.bundle:
        r = subprocess.run(['sha256sum', '-c', 'MANIFEST.sha256'], cwd=a.bundle, capture_output=True, text=True)
        check('bundle files match MANIFEST.sha256', r.returncode == 0, r.stdout.count('OK'), )
        r2 = subprocess.run(['bash', os.path.join(a.bundle, 'start_localization_map002.sh'), '--dry-run'], capture_output=True, text=True)
        check('start script dry-run prints commands and starts nothing', r2.returncode == 0 and 'dry run only' in r2.stdout)
        idj = json.load(open(os.path.join(a.bundle, 'identity.json')))
        check('bundle identity == config expected_map', idj['content_sha256'] == json.load(open(os.path.join(ROOT, 'config', 'fleet_real.json')))['expected_map']['content_sha256'])
    bad = [n for n, ok in RES if not ok]
    print(f'\nRESULT: {len(RES) - len(bad)}/{len(RES)} checks passed' + (f'; FAILED: {bad}' if bad else ''))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main())
