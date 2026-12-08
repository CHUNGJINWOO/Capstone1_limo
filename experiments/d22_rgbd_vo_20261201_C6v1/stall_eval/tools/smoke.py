import sys; sys.path.insert(0,'tools')
import harness as H
H.init_worker()
scan=(-1.0,0.1,0.1,12.0,[2.0]*21)
for v in H.VARIANTS:
    ev=[]
    for k in range(100):
        t=100+k*0.1; on=t>=102
        ev+=[(t,0,'lid',(0.0,0.0)),(t,0,'scan',scan),(t,0,'wheel',(0.14 if on else 0,0)),(t,0,'imu',0.0)]
        ev+=[(t+j*0.05,1,'cmd',(0.14 if on else 0,0)) for j in range(2)]
        ev+=[(t+j*0.02,0,'wheel',(0.14 if on else 0,0)) for j in range(1,5)]+[(t+j*0.02,0,'imu',0.0) for j in range(1,5)]
    ev.sort(key=lambda e:(e[0],e[1]))
    import time; a=time.time()
    print(v,H.run_case(v,ev,109.9,102.0),round(time.time()-a,2))
