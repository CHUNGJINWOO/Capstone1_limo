#!/usr/bin/env python3
"""Timeline of one run (office.py / web_office.py output): web/REST submit -> Fleet accept -> Agent journal UUID -> Nav2 accept -> FollowPath child ->
Agent classification -> reconciliation/AUTHORITY_LOST -> cancel -> terminal -> Gate output / GT stop. Read-only. usage: analyze.py <run_dir/office_r8_fleet_agent_kill>
Times are seconds on the driver's monotonic clock (events.jsonl t). Server DB timestamps are wall clock and are mapped with the first Fleet dispatch event (+-0.3 s)."""
import json, sqlite3, sys, os
R = sys.argv[1]
ev = [json.loads(l) for l in open(f'{R}/events.jsonl')]
post = next((e for e in ev if e['k'] in ('mission_post', 'browser_mission_submission')), None)
T0 = ev[0]['mono'] - ev[0]['t']
rel = lambda m: round(m - T0, 3)
out = []
def add(t, _kind, **kw):
    kw = {('detail' if k == 'what' else k): v for k, v in kw.items()}
    out.append(dict(t=round(t, 3), what=_kind, **kw))
for e in ev:
    if e['k'] in ('mission_post', 'browser_mission_submission', 'nav2_goal', 'supervisor', 'CHECK') or e['k'].startswith('fault') or e['k'] in ('sigkill', 'inject', 'agent_restart'):
        add(e['t'], e['k'], **{k: v for k, v in e.items() if k not in ('t', 'mono', 'k')})
db = sqlite3.connect(f'{R}/fleet/db'); db.row_factory = sqlite3.Row
rows = list(db.execute('select * from events order by id'))
disp = next((r for r in rows if 'QUEUED -> DISPATCHED' in (r['message'] or '')), None)
if disp and post:
    off = (post['t']) - disp['ts']                       # wall -> driver time (approx)
    for r in rows:
        if r['kind'] in ('mission_status', 'command_status') or 'RECON' in (r['message'] or '') or 'cancel' in (r['message'] or '').lower():
            add(r['ts'] + off, 'server_' + r['kind'], message=r['message'][:160])
gs = [json.loads(l) for l in open(f'{R}/gate_status.jsonl')]
seen_state = None; fp_seen = set()
for g in gs:
    d = g['d']; t = rel(g['mono']); st = (d.get('state'), d.get('safety_state'), tuple(d.get('fault_reasons') or d.get('reasons') or []))
    if st != seen_state: add(t, 'gate_state', state=d.get('state'), safety=d.get('safety_state'), fault_reasons=list(st[2])); seen_state = st
    s = ((d.get('nav_evidence') or {}).get('servers') or {}).get('follow_path') or {}
    for u in s.get('active_uuids') or []:
        if u not in fp_seen: fp_seen.add(u); add(t, 'gate_evidence_follow_path_active', uuid=u)
last = None
for l in open(f'{R}/agent_snap.jsonl'):
    s = json.loads(l)
    if 'snap' not in s: continue
    ng = (s['snap'].get('execution') or {}).get('nav2_goals') or {}
    sg = s['snap'].get('safety_gate') or {}
    key = (tuple(ng.get('foreign_active_goal_uuids') or []), tuple(ng.get('subordinate_active_goal_uuids') or []), ng.get('subordinate_basis'), ng.get('known'), bool(ng.get('owned_pending_evidence')), tuple(s['snap'].get('movement_block_reasons') or sg.get('movement_block_reasons') or []))
    if key != last:
        last = key; add(rel(s['mono']), 'agent_nav2_view', foreign=list(key[0]), subordinate=list(key[1]), basis=key[2], known=key[3], pending_evidence=key[4], block=list(key[5]), active=s.get('active'))
go = [(e['t'], e['v'], e['w']) for e in ev if e['k'] == 'gate_out']
gt = [tuple(map(float, l.strip().split(',')[:8])) for l in list(open(f'{R}/gt.csv'))[1:]]
term = [e for e in out if e['what'] == 'nav2_goal' and e.get('status') in (4, 5, 6)]
summary = {'gate_out_samples': len(go), 'gt_samples': len(gt)}
if term:
    tt = term[0]['t']; summary['nav2_terminal'] = term[0]
    after = [x for x in go if x[0] >= tt]; nz = [x for x in after if abs(x[1]) > 1e-6 or abs(x[2]) > 1e-6]
    summary['gate_out_nonzero_after_terminal'] = len(nz); summary['gate_out_last_nonzero_t'] = nz[-1][0] if nz else None
    # GT stop: first time after which |v|,|w| stay < 0.005 until the end
    moving = [g for g in gt if abs(g[5]) > 0.005 or abs(g[6]) > 0.005]
    summary['gt_last_moving_t'] = round(moving[-1][0], 3) if moving else None
    summary['gt_end_t'] = gt[-1][0]; summary['gt_rest_after_stop_s'] = round(gt[-1][0] - moving[-1][0], 3) if moving else None
    summary['gt_path_m'] = gt[-1][7]; summary['gt_final_pose'] = gt[-1][2:5]
out.sort(key=lambda x: x['t'])
json.dump(dict(timeline=out, summary=summary), open(f'{R}/timeline.json', 'w'), indent=1)
for x in out: print(f"{x['t']:8.3f} {x['what']:34s} {json.dumps({k: v for k, v in x.items() if k not in ('t', 'what')}, default=str)[:230]}")
print('SUMMARY', json.dumps(summary))
