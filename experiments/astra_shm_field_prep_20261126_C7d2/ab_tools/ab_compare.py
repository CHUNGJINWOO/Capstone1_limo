import csv, sys, statistics as st, json
def q(a,p): a=sorted(a); return a[min(len(a)-1,int(p*len(a)))]
def load(run):
    xyz=[]
    for l in open(f'{run}/launch.log',errors='replace'):
        if '] XYZ,' in l:
            f=l.strip().split('XYZ,')[1].split(',')
            xyz.append((int(f[0])*10**9+int(f[1]), int(f[2])/1e3, int(f[3])/1e3))
    cpp=[(int(r['recv_ros_ns']),int(r['stamp_ns'])) for r in csv.DictReader(open(f'{run}/cpp.csv'))]
    rows=list(csv.DictReader(open(f'{run}/samples.csv')))
    by={}
    for r in rows: by.setdefault(r['topic'],[]).append(r)
    sysr=list(csv.DictReader(open(f'{run}/system_1hz.csv')))
    return xyz,cpp,by,sysr
def analyse(name,run):
    xyz,cpp,by,sysr=load(run); out={}
    lo,hi=min(s for _,s in cpp),max(s for _,s in cpp)
    win=(hi-lo)/1e9; out['window_s']=round(win,3)
    xw=[x for x in xyz if lo<=x[0]<=hi]; out['xyz_pub_in_window']=len(xw); out['xyz_pub_total']=len(xyz)
    out['cpp_recv']=len(cpp); out['cpp_recv_pct_of_pub']=round(100*len(cpp)/len(xw),2); out['cpp_rate_hz']=round((len(cpp)-1)/win,3)
    xs={x[0] for x in xw}; out['cpp_stamps_match_pub']=sum(1 for _,s in cpp if s in xs)
    rs=sorted(r for r,_ in cpp); g=[(b-a)/1e9 for a,b in zip(rs,rs[1:])]; out['cpp_max_gap_s']=round(max(g),3); out['cpp_gap_p50_s']=round(q(g,.5),3)
    ag=[(r-s)/1e6 for r,s in cpp]; out['cpp_age_ms_p50/p99/max']=[round(q(ag,.5),2),round(q(ag,.99),2),round(max(ag),2)]
    py=[r for r in by.get('cloud',[])] if 'cloud' in by else []
    for t,v in by.items():
        s=[int(r['stamp_ns']) for r in v]; rc=[int(r['recv_ros_ns']) for r in v]; sd=[int(r['steady_ns']) for r in v]
        if t=='cloud' or 'point' in t:
            w2=(max(s)-min(s))/1e9; n2=sum(1 for x in xw if min(s)<=x[0]<=max(s))
            gp=[(b-a)/1e9 for a,b in zip(sorted(sd),sorted(sd)[1:])]; a2=[(r-x)/1e6 for r,x in zip(rc,s)]
            out['py_'+t]={'n':len(v),'pub_in_its_window':n2,'pct':round(100*len(v)/n2,2),'rate_hz':round((len(v)-1)/w2,3),'max_gap_s':round(max(gp),3),'age_ms_p50/p99/max':[round(q(a2,.5),2),round(q(a2,.99),2),round(max(a2),2)]}
        else:
            w2=(sd[-1]-sd[0])/1e9; a2=[(r-x)/1e6 for r,x in zip(rc,s)]; gp=[(b-a)/1e9 for a,b in zip(sd,sd[1:])]
            out['in_'+t]={'n':len(v),'rate_hz':round((len(v)-1)/w2,3),'max_gap_s':round(max(gp),3),'age_ms_p50/p99/max':[round(q(a2,.5),2),round(q(a2,.99),2),round(max(a2),2)]}
    cv=[x[1] for x in xw]; tt=[x[2] for x in xw]
    out['convert_ms_p50/p99/max']=[round(q(cv,.5),3),round(q(cv,.99),3),round(max(cv),3)]; out['callback_to_publish_return_ms_p50/p99/max']=[round(q(tt,.5),3),round(q(tt,.99),3),round(max(tt),3)]
    t0=min(rs)/1e9; t1=max(rs)/1e9
    sw=[r for r in sysr if t0-1<=float(r['epoch'])<=t1+1]
    cpu=[int(r['cpu_pct']) for r in sw]; mem=[int(r['mem_avail_kb'])//1024 for r in sw]; tp=[max(int(t) for t in r['temps_mC'].split('|') if t)/1000 for r in sw]
    out['sys_in_window']={'n':len(sw),'cpu_mean':round(st.mean(cpu),2),'cpu_max':max(cpu),'mem_avail_MiB_min/max':[min(mem),max(mem)],'temp_max_C_min/max':[min(tp),max(tp)]}
    # RSS of component container from threads.log: sum per timestamp is complex; take comm component rss max
    rss={}
    for l in open(f'{run}/threads.log',errors='replace'):
        p=l.split()
        if len(p)==5 and p[0].isdigit() and p[4].startswith(('component','astra_cloud','python')): rss[(p[0],p[4])]=max(rss.get((p[0],p[4]),0),int(p[3]))
    out['rss_max_MiB_by_proc']={f'{k[1]}:{k[0]}':v//1024 for k,v in rss.items()}
    return out
for n,r in (('A','20261126_astra_AB_A_01/run_AB_A_20261126_01'),('B','20261126_astra_AB_B_01/run_AB_B_20261126_01')):
    print('=====',n); print(json.dumps(analyse(n,r),ensure_ascii=False,indent=1))
