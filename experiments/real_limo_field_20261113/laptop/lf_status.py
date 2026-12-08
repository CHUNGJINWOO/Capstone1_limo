#!/usr/bin/env python3
"""Laptop: one-shot status of the field Mission Manager (robots, missions) and the AI host. Reads tokens from files; prints no token. Exit 0 only if a REAL ROBOT_USER is ONLINE."""
import json, os, sys, urllib.request
conf = os.environ['CONF']; ks = os.environ['SECRETS_DIR']; dp, ap = os.environ['DASH_PORT'], os.environ['AI_HTTP_PORT']
def get(url, tokf):
    try:
        r = urllib.request.Request(url, headers={'Authorization': 'Bearer ' + open(tokf).read().strip()}); return json.load(urllib.request.urlopen(r, timeout=4))
    except Exception as e: return {'_error': str(e)[:100]}
ok = False
rb = get(f'http://127.0.0.1:{dp}/api/v1/robots', f'{ks}/fleet_viewer.token')
print('== Mission Manager 127.0.0.1:%s' % dp)
if '_error' in rb: print('  UNREACHABLE:', rb['_error'])
else:
    robots = rb.get('robots', [])
    if not robots: print('  no robot has connected yet (Agent not running or token/URL wrong)')
    for r in robots:
        a = r.get('agent') or {}; st = r.get('state') or {}
        real = r['online'] and a.get('mode') == 'real' and a.get('simulated') is False and r['robot_id'] == 'ROBOT_USER'
        ok = ok or real
        print(f"  robot={r['robot_id']} online={r['online']} last_seen_age_s={r.get('last_seen_age_s')} agent.mode={a.get('mode')} simulated={a.get('simulated')} missions_enabled={a.get('missions_enabled')} host={a.get('host')}")
        print('  ->', 'REAL LIMO ONLINE' if real else 'NOT a confirmed real LIMO (offline, simulated, or mode != real)')
        g = lambda *ks: [(st.get(k) or {}) for k in ks]
        pose, mp, nav, bat, lid, dep, gate = g('pose', 'map', 'nav2', 'battery', 'lidar', 'depth_camera', 'safety_gate')
        mot = gate.get('motor_path') or {}
        print(f"    pose   {pose.get('status')} frame={pose.get('frame_id')} x={pose.get('x')} y={pose.get('y')} yaw={pose.get('yaw_rad')} age_s={pose.get('age_s')} src={pose.get('source')}")
        print(f"    map    {mp.get('status')} known_cells={mp.get('known_cells')} {mp.get('width')}x{mp.get('height')}   nav2 {nav.get('status')} (action_server_ready={nav.get('action_server_ready')})")
        print(f"    lidar  {lid.get('status')} rate_hz={lid.get('rate_hz')} beams={lid.get('beams_min')}-{lid.get('beams_max')}   depth_camera {dep.get('status')}")
        print(f"    gate   {gate.get('status')} cmd_blocked={gate.get('cmd_blocked')} age_s={gate.get('age_s')}   MOTOR PATH {mot.get('status')} (/cmd_vel publishers={mot.get('cmd_vel_publishers')} locked-topic publishers={mot.get('cmd_vel_locked_publishers')})")
        print(f"    battery {bat.get('status')} voltage_v={bat.get('voltage_v')} motion_mode={bat.get('motion_mode')} error_code={bat.get('error_code')}   errors={st.get('errors')}")
        print('    reconciliation_required=%s lease=%s' % (r.get('reconciliation_required'), r.get('lease')))
ms = get(f'http://127.0.0.1:{dp}/api/v1/missions', f'{ks}/fleet_viewer.token')
print('  missions:', ms.get('_error') or [(m.get('mission_id'), m.get('status'), m.get('created_by')) for m in ms.get('missions', [])][:5] or 'none')
ai = get(f"http://{os.environ['AI_BIND_HOST']}:{ap}/api/v1/status", f'{ks}/video_viewer.token')
print("== AI host (tailscale-bound) :%s" % ap)
if '_error' in ai: print('  UNREACHABLE (not started, or token):', ai['_error'])
else:
    lr = ai.get('last_result') or {}; rt = ai.get('robot_telemetry') or {}
    print(f"  ai_state={ai.get('ai_state')} frames_total={ai.get('frames_total')} results_ok={ai.get('results_ok')} errors={ai.get('errors')} last_result_age_s={lr.get('age_s')} detections={lr.get('n')}")
    print(f"  robot_telemetry age_s={rt.get('age_s')} robot_ai_link={rt.get('robot_ai_link')} result_fps={rt.get('result_fps')}")
sys.exit(0 if ok else 1)
