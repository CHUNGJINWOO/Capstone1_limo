"""Diagnostics only: first Gazebo frame, SDF/TF-model projection and GT pose."""
import json,sys,numpy as np
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from cliff_core import depth_to_points,observe
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'));out={};rot=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float);tr=np.array([.12,0.,.13]);fx=320/(2*np.tan(1.15/2))
while r.has_next():
 n,b,t=r.read_next()
 if n=='/camera/depth_image' and 'image' not in out:
  m=deserialize_message(b,Image);p=depth_to_points(m.data,m.width,m.height,m.step,m.encoding,bool(m.is_bigendian),fx,fx,160.,120.,1);body=p@rot.T+tr;roi=body[(body[:,0]>=.25)&(body[:,0]<=1)&(abs(body[:,1])<=.19)];g=roi[abs(roi[:,2])<=.06];low=roi[roi[:,2]<=-.12]
  out['image']={'frame':m.header.frame_id,'roi_points':len(roi),'ground_points':len(g),'lower_points':len(low),'ground_forward_minmax_m':([float(np.min(g[:,0])),float(np.max(g[:,0]))] if len(g) else None),'classification':observe(body)}
 if n=='/ground_truth/world_odom' and 'gt' not in out:
  m=deserialize_message(b,Odometry);p=m.pose.pose.position;out['gt']={'x':p.x,'y':p.y,'z':p.z,'linear_x':m.twist.twist.linear.x}
 if len(out)==2:break
print(json.dumps(out,indent=2))
