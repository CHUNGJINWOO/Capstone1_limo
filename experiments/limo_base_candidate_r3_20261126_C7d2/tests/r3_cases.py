import json, math, os, select, sys
from pathlib import Path
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
args = sys.argv[:]
sys.argv = [args[0], args[1], '{}']
from pty_regression import Driver, Recorder, frame, STATUS, MOTION, BAD_CHECKSUM
sys.argv = args

out=Path(sys.argv[1]); binary=sys.argv[2]
rclpy.init(); rec=Recorder(); yaw=[]
rec.node.create_subscription(Odometry, '/odom', lambda m: yaw.append(2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)), 50)
d=Driver(binary,out/'r3_extra.log')
def receive():
    result=b''
    while select.select([d.master],[],[],0)[0]:
        result+=os.read(d.master,4096)
    return result

def cmd(value=0.2):
    m=Twist(); m.linear.x=value; rec.cmd_pub.publish(m)
def run_cmd(value=0.2):
    rec.spin_for(.4,every=lambda:cmd(value),period=.03)
    return receive()
def motion_frames(data):
    return sum(data[i:i+4]==b'\x55\x0e\x01\x11' for i in range(max(0,len(data)-3)))
try:
    rec.spin_for(.8); d.drain()
    before=motion_frames(run_cmd())
    d.write(BAD_CHECKSUM); rec.spin_for(.15)
    invalid_checksum=motion_frames(run_cmd())
    d.write(frame(0x211,[0,1,0,124,0,0,255,0])); rec.spin_for(.15)
    invalid_mode=motion_frames(run_cmd())
    d.write(STATUS); rec.spin_for(.2)
    after=motion_frames(run_cmd())
    d.write(frame(0x211,[0,1,0,124,0,0,255,0])); rec.spin_for(.15)
    invalid_after_valid=motion_frames(run_cmd())
    d.write(STATUS); rec.spin_for(.15)
    nan=motion_frames(run_cmd(float('nan')))
    huge=motion_frames(run_cmd(100.0))
    d.write(frame(0x323,[0,170,0,0,0,0,0,0])+MOTION); rec.spin_for(.3)
    first=yaw[-1] if yaw else None
    d.write(frame(0x323,[0,190,0,0,0,0,0,0])+MOTION); rec.spin_for(.3)
    second=yaw[-1] if yaw else None
    exit_code,hung,elapsed=d.sigint_and_wait()
    result=dict(before=before,bad_checksum=invalid_checksum,bad_mode=invalid_mode,after=after,invalid_after_valid=invalid_after_valid,nan=nan,huge=huge,first_yaw=first,second_yaw=second,exit=exit_code,hung=hung)
    result['pass']=(before==invalid_checksum==invalid_mode==invalid_after_valid==nan==huge==0 and after>0 and first is not None and abs(first)<1e-7 and second is not None and abs(second-math.radians(.2))<1e-5 and exit_code==0 and not hung)
    (out/'r3_extra.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result),flush=True)
    if not result['pass']: sys.exit(1)
finally:
    d.close(); rec.node.destroy_node(); rclpy.shutdown()
