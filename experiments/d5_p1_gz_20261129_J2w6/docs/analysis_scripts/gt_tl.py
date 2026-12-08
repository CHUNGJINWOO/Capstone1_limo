import json, sys, datetime
run = sys.argv[1]
def hm(t): return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]
prev=None; rows=[]
for line in open(run+'/gate_status.csv'):
    t, js = line.rstrip('\n').split('\t',1); rows.append((float(t), json.loads(js)))
K=['cmd_vx_in','cmd_vx_out','wheel_vx','lidar_speed','min_front_scan_m','icp_inliers','icp_error_m','icp_valid_beams','icp_inlier_ratio','icp_residual_p90_m']
for t,d in rows:
    key=(d['state'],d.get('fault_latched'),d.get('safety_state'),d.get('operator_unlatch_count'))
    if key!=prev:
        print(hm(t), f"{t:.3f}", key, 'ep', d.get('fault_epoch'), 'reasons', d.get('last_fault_reasons'), {k:d.get(k) for k in K}, 'not_ready', d.get('not_ready'))
        prev=key
print('rows',len(rows), hm(rows[0][0]), hm(rows[-1][0]))
print('final reset_readiness', rows[-1][1].get('reset_readiness'), 'refusals', rows[-1][1].get('reset_refusals'), 'last_reset', rows[-1][1].get('last_reset'))
