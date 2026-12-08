import json,math,sys
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
mo=ob=None; distances=[]
def pose(t):
 q=t.transform.rotation;return t.transform.translation.x,t.transform.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
while r.has_next():
 topic,raw,stamp=r.read_next()
 if topic!='/tf':continue
 for t in deserialize_message(raw,TFMessage).transforms:
  if t.header.frame_id=='map' and t.child_frame_id=='odom':mo=(stamp,*pose(t))
  if t.header.frame_id=='odom' and t.child_frame_id=='base_footprint':ob=(stamp,*pose(t))
  if mo and ob and abs(mo[0]-ob[0])<=500_000_000:
   _,x,y,a=mo;_,u,v,b=ob;px=x+math.cos(a)*u-math.sin(a)*v;py=y+math.sin(a)*u+math.cos(a)*v
   dx=max(.65-px,0,px-1.35);dy=max(-.45-py,0,py-.45);dist=math.hypot(dx,dy)
   distances.append((dist,px,py,stamp))
if distances:
 d=min(distances);print(json.dumps({'samples':len(distances),'minimum_center_distance_to_mask_m':round(d[0],4),'approx_circle_clearance_m':round(d[0]-.18,4),'map_center_at_min':[round(d[1],4),round(d[2],4)],'assumed_radius_m':.18,'limitation':'TF footprint-center estimate, not wheel contact or Gazebo ground truth'},indent=2))
else: print(json.dumps({'error':'no time-near map->odom and odom->base_footprint TF'}))
