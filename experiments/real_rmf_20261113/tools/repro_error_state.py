#!/usr/bin/env python3
"""Evidence for item 1: reproduce the RMF 'error' state of an unmodified read-only robot (REAL_RMF_REPRO_LEGACY=1: original command handle,
responsive wait on) and show the observation-only handle keeps it 'idle'. Isolated Mission Manager (18390) + mock robot on map_002 + RMF (domain 151).
usage: source /opt/ros/humble/setup.bash && source ~/rmf_isolated/env.sh && python3 tools/repro_error_state.py"""
import json, os, sys, time
sys.argv = [sys.argv[0]]
import offline_registration_test as t                       # noqa: E402  (same helpers/isolation; main() is not executed on import)
from rmf_env import *                                        # noqa: E402,F401


def statuses(sink):
    return [(m['data']['robots'].get('ROBOT_USER') or {}).get('status') for _, m in list(sink.msgs) if m.get('type') == 'fleet_state_update' and 'robots' in (m.get('data') or {})]


def main():
    os.environ.update(ROS_DOMAIN_ID=ENV_RMF['ROS_DOMAIN_ID'], ROS_LOCALHOST_ONLY='1')
    t.rclpy.init(); sink = t.WsSink(WS_PORT, os.path.join(T, 'rmf_ws.jsonl'))
    try:
        init_server(); check('isolated Mission Manager starts', start_server(offline_after=4)); start_rmf_base(); time.sleep(3); t.RmfClient(); time.sleep(1)
        t.start_mock(t.MAP002, 0.0, 0.0); wait(lambda: (robot() or {}).get('online') and t.rob_pose(), 25)
        os.makedirs(f'{T}/adapter_state', exist_ok=True)
        section('A. LEGACY behaviour (original handle: responsive wait on, refused path -> RMF error)')
        t.ADAPTER_ENV['REAL_RMF_REPRO_LEGACY'] = '1'; t.start_real_adapter()
        wait(lambda: 'no localization confirmation' in t.adapter_log(), 45); t.confirm('repro')
        wait(lambda: 'registered; start waypoint index' in t.adapter_log(), 40)
        err = wait(lambda: 'error' in statuses(sink), 60); time.sleep(12); lg = t.adapter_log()
        check("REPRODUCED: RMF robot status reaches 'error' with the original handle", bool(err), str(sorted({s for s in statuses(sink) if s})))
        n_leg = lg.count('RMF path:')
        check('REPRODUCED: RMF keeps requesting paths (>= 2 requests, all refused)', n_leg >= 2 and n_leg == lg.count('follow_path refused'), f'{n_leg} requests')
        t.kill('adapter'); time.sleep(3); mark = len(sink.msgs)
        section('B. FIX (observation-only handle)')
        t.ADAPTER_ENV.pop('REAL_RMF_REPRO_LEGACY'); os.rename(f'{T}/adapter.log', f'{T}/adapter_legacy.log'); t.start_real_adapter()
        wait(lambda: 'registered; start waypoint index' in t.adapter_log(), 60); time.sleep(30); lg = t.adapter_log()
        new = [(m['data']['robots'].get('ROBOT_USER') or {}).get('status') for _, m in list(sink.msgs)[mark:] if m.get('type') == 'fleet_state_update' and 'robots' in (m.get('data') or {})]
        check("FIXED: status never 'error' after the restart with the fix", 'error' not in new and 'idle' in new, str(sorted({s for s in new if s})))
        check('FIXED: at most one (refused) path request in 30 s', lg.count('RMF path:') <= 1, f"{lg.count('RMF path:')} requests")
        check('still no mission and no goal', len(missions()) == 0)
    finally:
        failed = [n for n, ok in RES if not ok]
        say(f'RESULT: {len(RES) - len(failed)}/{len(RES)} checks passed' + (f'; FAILED: {failed}' if failed else '')); say(f'logs in {T}')
        for n in list(PROCS): kill(n)
        sink.close()
    os._exit(0 if not failed else 1)


if __name__ == '__main__':
    main()
