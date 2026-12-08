import json, sys, datetime
run,a,b,th=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4])
def hm(t): return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]
for n in ('gt','locked','raw','nav','gate_status','wd_status'):
    prev=None; g=[]; cnt=0
    try: f=open(run+'/'+n+'.csv')
    except OSError: continue
    for l in f:
        t=float(l.split(',' if n in ('gt','locked','raw','nav') else '\t',1)[0])
        if a<=t<=b:
            cnt+=1
            if prev and t-prev>th: g.append((hm(prev),round(t-prev,3)))
            prev=t
    print(f'{n:12s} n={cnt} gaps>{th}s: {g[:12]}')
