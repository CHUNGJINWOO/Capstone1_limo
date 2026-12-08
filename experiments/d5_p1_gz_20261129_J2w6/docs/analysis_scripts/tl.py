import json, sys, datetime
run,a,b=sys.argv[1],float(sys.argv[2]),float(sys.argv[3])
def hm(t): return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]
ev=[]
def trans(src, seq):
    prev=None
    for t,k in seq:
        if k!=prev:
            if a<=t<=b: ev.append((t,src,k))
            prev=k
def tsv(n):
    for l in open(run+'/'+n+'.csv'):
        t,js=l.rstrip('\n').split('\t',1); yield float(t),json.loads(js)
trans('SafetyGate',((t,f"{d['state']} latched={d['fault_latched']} not_ready={d.get('not_ready')} inl={d.get('icp_inliers') if d['state']!='NORMAL' else ''}") for t,d in tsv('gate_status') if d['state']!='INITIALIZING' or True) if False else ((t,f"{d['state']} latched={d['fault_latched']} not_ready={d.get('not_ready')}") for t,d in tsv('gate_status')))
trans('Watchdog',((t,f"{d.get('state')} {d.get('reason')} nav_active={d.get('nav_active')}") for t,d in tsv('wd_status')))
D=[json.loads(l) for l in open(run+'/driver_topics.jsonl')]
trans('Central',((d['t'],f"blocks={d['data'].get('block_reasons')} fresh={d['data'].get('sensor_input_fresh')}") for d in D if d['topic']=='central'))
trans('GoalGate',((d['t'],f"armed={d['data']['armed']} state={d['data']['state']} mapping={d['data']['mapping']} blocks={d['data']['block_reasons']} loc={(d['data'].get('localization') or {}).get('reason')}") for d in D if d['topic']=='gate'))
trans('EdgeCmd',((d['t'],f"binder={d['data']['binder'].get('binder_state')} edge={d['data']['binder'].get('edge_state')} safety={(d['data'].get('safety') or {}).get('state')}") for d in D if d['topic']=='edge'))
for d in D:
    if d['topic'] in ('result','event') and a<=d['t']<=b:
        x=d['data']; ev.append((d['t'],d['topic'], f"{x.get('request_id','')} {x.get('outcome',x.get('type'))} {x.get('code','')}"))
for t,s,k in sorted(ev): print(hm(t),f'{s:10s}',k[:230])
