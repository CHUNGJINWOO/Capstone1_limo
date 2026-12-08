exec(open(__file__.rsplit('/',1)[0]+'/bag.py').read().split('# 데이터 공백')[0])
def load(n): return list(rd(n))
od=load('/odom'); ef=load('/odometry/filtered'); im=load('/imu')
et=[t for t,_ in ef]
def near(L,ts,t):
    i=min(len(ts)-1,max(0,bisect.bisect_left(ts,t))); return L[i][1]
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
gaps=[(a[0],b[0]) for a,b in zip(od,od[1:]) if b[0]-a[0]>0.9]
for a,b in gaps:
    last=[m for t,m in od if a-0.4<=t<=a]; li=[m for t,m in im if a-0.4<=t<=a]
    print('GAP',f(a),'~',f(b),round(b-a,1),'s | last odom vx %.3f wz %.3f | last imu wz %.4f'%(last[-1].twist.twist.linear.x,last[-1].twist.twist.angular.z,li[-1].angular_velocity.z if li else float('nan')))
    for dt in (0,1,5,11,30,60,120,159):
        if a+dt>b: break
        e=near(ef,et,a+dt); p=e.pose.pose.position; tw=e.twist.twist
        print('   +%3ds ekf x %.2f y %.2f yaw %.2f  vx %.3f vy %.3f wz %.4f  cov_x %.3g cov_yaw %.3g'%(dt,p.x,p.y,yaw(e.pose.pose.orientation),tw.linear.x,tw.linear.y,tw.angular.z,e.pose.covariance[0],e.pose.covariance[35]))
    e=near(ef,et,b+2); p=e.pose.pose.position; first=[m for t,m in od if b<=t<=b+1]
    print('   복구+2s ekf %.2f %.2f %.2f | 새 odom pose %.2f %.2f vx %.3f'%(p.x,p.y,yaw(e.pose.pose.orientation),first[0].pose.pose.position.x,first[0].pose.pose.position.y,first[0].twist.twist.linear.x))
# odom 큰 점프
for (t0,a),(t1,b) in zip(od,od[1:]):
    d=math.hypot(b.pose.pose.position.x-a.pose.pose.position.x,b.pose.pose.position.y-a.pose.pose.position.y)
    if d>0.3: print('ODOM JUMP',f(t1),round(d,2),'to',round(b.pose.pose.position.x,2),round(b.pose.pose.position.y,2),'dt',round(t1-t0,2),'vx',b.twist.twist.linear.x)
# EKF 큰 값
m=max(ef,key=lambda r:math.hypot(r[1].pose.pose.position.x,r[1].pose.pose.position.y)); print('EKF max dist at',f(m[0]),round(m[1].pose.pose.position.x,2),round(m[1].pose.pose.position.y,2))
