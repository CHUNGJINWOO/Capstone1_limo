import json, sys, datetime, math, glob
def hm(t): return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]
run=sys.argv[1]
gt=[[float(x) for x in l.split(',')] for l in open(run+'/gt.csv')]
def gtat(t):
    r=None
    for v in gt:
        if v[0]>t: break
        r=v
    return r
T=[json.loads(l) for l in open(run+'/driver_topics.jsonl')]
prev=None; first=None; rid_active=None
for d in T:
    t=d['t']
    if d['topic']=='result':
        x=d['data']; print(hm(t),'RESULT',x['request_id'],x['outcome'],x['code'])
    if d['topic']=='event': print(hm(t),'EVENT',d['data'].get('type'))
    if d['topic']=='gate':
        g=d['data']; lo=g['localization'] or {}
        key=(lo.get('ok'),lo.get('reason'),g['armed'],json.dumps(g.get('active'))[:40] if g.get('active') else None)
        if key!=prev:
            G=gtat(t); P=lo.get('pose')
            print(hm(t),'loc',lo.get('reason'),'armed',g['armed'],'est',P,'gt',[round(v,3) for v in G[1:]] if G else None,'inval',g.get('last_invalidation'))
            prev=key
