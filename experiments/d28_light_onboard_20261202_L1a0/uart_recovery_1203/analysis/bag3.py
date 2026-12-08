exec(open(__file__.rsplit('/',1)[0]+'/bag.py').read().split('# 데이터 공백')[0])
st=list(rd('/limo_status')); od=list(rd('/odom')); im=list(rd('/imu'))
prev=None
for t,m in st:
    k=(m.vehicle_state,m.control_mode,m.error_code,m.motion_mode)
    if k!=prev: print('STATUS',f(t),'veh/ctl/err/mode',k,'batt',round(m.battery_voltage,1)); prev=k
# limo_status 간격
g=[(f(a[0]),round(b[0]-a[0],2)) for a,b in zip(st,st[1:]) if b[0]-a[0]>0.75]
print('status gaps>0.75',g[:20])
def win(t0,L,sec=1.0): return sum(1 for t,_ in L if t0<=t<t0+sec)
import datetime
for epoch in (1796276739.29,1796277340.90,1796277831.39,1796278216.28,1796279067.13):
    if epoch<st[-1][0]+5:
        print('FAULT',f(epoch),'odom/imu/status per s before:',win(epoch-3,od,3)/3,win(epoch-3,im,3)/3,win(epoch-3,st,3)/3,'after(0.2~3s):',win(epoch+.2,od,3)/3,win(epoch+.2,im,3)/3,win(epoch+.2,st,3)/3)
        for t,m in st:
            if epoch-1.2<t<epoch+0.4: print('    ',f(t),m.vehicle_state,m.control_mode,m.error_code)
