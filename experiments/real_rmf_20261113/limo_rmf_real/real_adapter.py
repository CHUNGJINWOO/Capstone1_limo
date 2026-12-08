#!/usr/bin/env python3
"""Real-LIMO read-only Open-RMF fleet adapter entry point.  python3 -m limo_rmf_real.real_adapter --config fleet_real.json --server-url URL --token-file VIEWER_TOKEN --state-dir DIR [--rmf-api-uri ws://..]

Refuses to start unless: config.profile == 'real_readonly' and config.read_only is true, and the token's Mission Manager role is 'viewer'.
Then runs the ORIGINAL limo_rmf_adapter.adapter_node.main() with MissionRunner replaced by ReadOnlyRunner (position tracking only)."""
import argparse
import json
import os
import sys
import time


def preflight(argv):
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--config'); p.add_argument('--server-url'); p.add_argument('--token-file'); p.add_argument('--confirmation-file'); p.add_argument('--state-dir')
    known, _ = p.parse_known_args(argv)
    if not (known.config and known.server_url and known.token_file):
        print('ABORT: --config, --server-url and --token-file are required'); return None, 2
    cfg = json.load(open(known.config))
    if not (cfg.get('read_only') is True and cfg.get('profile') == 'real_readonly'):
        print('ABORT: config is not a read-only real profile (profile=real_readonly, read_only=true required)'); return None, 4
    from limo_rmf_adapter.mission_client import MissionClient, MissionApiUnavailable
    client = MissionClient(known.server_url, known.token_file)
    me = None
    for _ in range(20):
        try:
            me = client.get_me(); break
        except MissionApiUnavailable:
            time.sleep(1.0)
    if me is None:
        print('ABORT: Mission Manager not reachable'); return None, 3
    if me.get('role') != 'viewer':
        print(f"ABORT: the read-only profile requires a VIEWER token; this token has role '{me.get('role')}'"); return None, 5
    return cfg, 0


OBSERVATION_ONLY_MSG = ('OBSERVATION-ONLY real LIMO (read-only profile): Open-RMF can see this robot but CANNOT command it. '
                        'Tasks are rejected; no mission, lease or motion is ever issued. The charging waypoint is an UNVERIFIED placeholder required by RMF.')


def make_observation_only_handle(base):
    """Open-RMF 2.1.8 keeps sending an idle robot to a waypoint ('responsive wait') when it is not exactly on one; with a read-only
    runner every such path is refused and the robot ends up in RMF status 'error'. Disable responsive wait for this robot and publish a
    clear warning instead of hiding anything: tasks stay rejected (consider callbacks), path requests that still arrive stay refused."""
    class ObservationOnlyHandle(base):
        _upd = None

        @property
        def updater(self):
            return self._upd

        @updater.setter
        def updater(self, u):
            self._upd = u
            if u is not None and not getattr(self, '_obs_done', False):
                self._obs_done = True
                try:
                    u.enable_responsive_wait(False)
                    self.log('observation-only: responsive wait disabled for this robot (RMF will not move it onto a waypoint)')
                except Exception as e:
                    self.log(f'WARNING: could not disable responsive wait: {type(e).__name__}: {e}')
                try:
                    u.log_warning(OBSERVATION_ONLY_MSG)
                except Exception as e:
                    self.log(f'WARNING: could not publish the observation-only notice to RMF: {type(e).__name__}: {e}')
        def on_path_failed(self, reason):
            # A refused path request is the EXPECTED answer of an observation-only robot, not a fault of the robot: do not put it in RMF
            # status 'error' (which would also persist until the next outage). It is logged here and published as an RMF warning.
            self.failures += 1
            self.log(f'RMF path request refused (observation-only): {reason}')
            u = self.updater
            if u is not None:
                try:
                    u.log_warning(f'RMF requested a path; refused by the read-only profile: {reason}')
                except Exception:
                    pass
    return ObservationOnlyHandle


def arg_value(argv, name):
    for i, a in enumerate(argv):
        if a == name and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith(name + '='):
            return a.split('=', 1)[1]
    return None


def confirmation_path(argv):
    """Where the operator's localization confirmation lives (written by tools/confirm_localization.py)."""
    return arg_value(argv, '--confirmation-file') or os.path.join(arg_value(argv, '--state-dir'), 'localization_confirmation.json')


def runtime_config(cfg, argv, log=print):
    """Wait until the robot's SLAM frame == the saved map (frame guard) and its pose is valid, then flag the waypoint that RMF itself
    picks as the robot's START waypoint as the (placeholder) charger. Why: Open-RMF needs >= 1 charging waypoint and otherwise sends
    an idle robot to it on its own ('RMF path' every 10 s, seen in the offline test). The real charger position is unknown and this
    profile never docks or moves; with the charger at the start waypoint RMF has nothing to do. Returns the new config path or None."""
    import datetime
    import numpy as np
    import rmf_adapter.plan as plan
    from limo_rmf_adapter import adapter_node as an
    from limo_rmf_adapter.mission_client import MissionClient, MissionApiError, MissionApiUnavailable
    from .frame_guard import FrameGuard
    guard = FrameGuard(cfg['expected_map'], confirmation_path(argv), log=log)
    client = MissionClient(arg_value(argv, '--server-url'), arg_value(argv, '--token-file'))
    rid = cfg['mission_robot_id']
    last = 0.0
    while True:
        try:
            robot = client.get_robot(rid)
            mj = client._req('GET', f'/robots/{rid}/map.json')[1] or {}
            ok, why = guard.check(client, rid, robot, mj.get('meta'), mj.get('version'))
            pose = ((robot.get('state') or {}).get('pose')) or {}
            if robot.get('online') and ok and pose.get('status') == 'OK' and pose.get('frame_id') == 'map':
                break
            reason = 'robot offline' if not robot.get('online') else (f'frame guard: {why}' if not ok else 'pose not OK')
        except (MissionApiError, MissionApiUnavailable) as e:
            reason = f'Mission Manager: {type(e).__name__}'
        if time.time() - last > 10:
            log(f'waiting for a valid robot pose in the saved-map frame ({reason})'); last = time.time()
        time.sleep(1.0)
    g, _ = an.build_graph(cfg, None)
    tf = cfg['transform_rmf_from_nav2']
    assert tf['rotation_rad'] == 0.0 and tf['translation'] == [0.0, 0.0]          # identity: RMF == map
    starts = plan.compute_plan_starts(g, cfg['map_name'], np.array([pose['x'], pose['y'], pose.get('yaw_rad', 0.0)]), datetime.datetime.now(),
                                      cfg['initial_waypoint_snap_m'], 1.0, 1e-8)
    if not starts:
        log(f"robot at ({pose['x']:.2f},{pose['y']:.2f}) is not on/near the graph: not registering"); return None
    sw = cfg['waypoints'][starts[0].waypoint]['name']
    cfg2 = json.loads(json.dumps(cfg))
    for w in cfg2['waypoints']:
        w['charger'] = (w['name'] == sw)
    cfg2['charger_placeholder'] = {'waypoint': sw, 'unverified': True, 'reason': 'runtime: RMF start waypoint of the robot; real charger unknown; no docking'}
    out = os.path.join(arg_value(argv, '--state-dir'), 'fleet_real.runtime.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(cfg2, open(out, 'w'), indent=1)
    log(f'charger placeholder := {sw} (RMF start waypoint of the robot); runtime config {out}')
    return out


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    cfg, rc = preflight(argv)
    if cfg is None:
        return rc
    from limo_rmf_adapter import adapter_node as an
    from .readonly_runner import ReadOnlyRunner
    if '--dry-graph' not in argv:
        new_cfg = runtime_config(cfg, argv, log=lambda m: print(f'{time.strftime("%H:%M:%S")} {m}', flush=True))
        if new_cfg is None:
            return 3
        i = argv.index('--config') if '--config' in argv else None
        if i is not None:
            argv[i + 1] = new_cfg
        else:
            argv = [a if not a.startswith('--config=') else f'--config={new_cfg}' for a in argv]
    conf_path = confirmation_path(argv)
    cleaned, skip = [], False
    for a in argv:                                       # the original adapter's argparse does not know --confirmation-file
        if skip:
            skip = False; continue
        if a == '--confirmation-file':
            skip = True; continue
        if a.startswith('--confirmation-file='):
            continue
        cleaned.append(a)
    argv = cleaned
    an.MissionRunner = lambda client, robot_id, state_path, log=print, **kw: ReadOnlyRunner(client, robot_id, state_path, log=log, expected_map=cfg['expected_map'], confirmation_path=conf_path, **kw)
    if os.environ.get('REAL_RMF_REPRO_LEGACY') == '1':
        # EVIDENCE ONLY (tools/repro_error_state.py): keep the original handle (responsive wait on, refused path => RMF status 'error')
        print('REPRO_LEGACY: observation-only handle NOT installed', flush=True)
    else:
        an.LimoCommandHandle = make_observation_only_handle(an.LimoCommandHandle)
    return an.main(argv)


if __name__ == '__main__':
    sys.exit(main())
