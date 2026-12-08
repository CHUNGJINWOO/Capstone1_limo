import json, sys
r=json.load(open(sys.argv[1]))
print('depth features floor/other', r.get('depth_features_floor_vs_other_p50'))
for v,d in r.items():
    if not v.startswith(('lk','orb')): continue
    print('==',v)
    for m,e in d.items():
        p=e.get('planar'); s=e.get('motion6')
        if not p: print('  %-10s lost %.2f %s'%(m,e['lost_fraction'],e['reasons'])); continue
        print('  %-10s lost %.2f | 3dof mm %s yaw %s wrong %s ratio %s | 6dof mm %s wrong %s'%(m,e['lost_fraction'],p['trans_err_mm_p50_p95_max'],p['yaw_err_deg_p50_p95_max'],p['confident_but_wrong'],p['trans_est_over_true_p50'],s['trans_err_mm_p50_p95_max'],s['confident_but_wrong']))
