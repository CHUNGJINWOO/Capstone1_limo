import json, sys, datetime, math
run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); step=float(sys.argv[4])
def hm(t): return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4]
def csv(n):
    out=[]
    for l in open(run+'/'+n+'.csv'):
        v=[float(x) for x in l.strip().split(',')]
        if t0-1<=v[0]<=t1+1: out.append(v)
    return out
gt,raw,lk,nav=csv('gt'),csv('raw'),csv('locked'),csv('nav')
gs=[]
for l in open(run+'/gate_status.csv'):
    t,js=l.rstrip('\n').split('\t',1); t=float(t)
    if t0-1<=t<=t1+1: gs.append((t,json.loads(js)))
t=t0
print('time        | GT x      y     yaw    v      w   | nav(vx,wz)   raw(vx,wz)  locked(vx,wz) | gate state cmd_in wheel lidar minscan inl err | gtdisp')
prevg=None
while t<=t1:
    def last(a):
        r=[v for v in a if v[0]<=t]; return r[-1] if r else None
    g=last(gt); r=last(raw); l=last(lk); n=last(nav); s=[x for x in gs if x[0]<=t]
    s=s[-1][1] if s else {}
    disp=''
    if g and prevg: disp=f"{math.hypot(g[1]-prevg[1],g[2]-prevg[2])/step:.3f}"
    prevg=g
    print(hm(t),'|', ' '.join(f'{v:6.3f}' for v in g[1:]) if g else '-', '|', *[f'({a[1]:.3f},{a[2]:.3f})' if a else '-' for a in (n,r,l)], '|', s.get('state'), s.get('cmd_vx_in'), s.get('wheel_vx'), s.get('lidar_speed'), s.get('min_front_scan_m'), s.get('icp_inliers'), s.get('icp_error_m'), '|', disp)
    t+=step
