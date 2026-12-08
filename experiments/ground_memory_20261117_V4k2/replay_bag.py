"""Read-only offline r10 bag evaluation. GT is used only for scoring, never mapping."""
import collections,json,math,os,sys
import numpy as np
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from ground_memory import GroundMemory
from cliff_core import depth_to_points

def sec(t):return t.sec+t.nanosec/1e9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def R(q):
 x,y,z,w=q.x,q.y,q.z,q.w;n=math.sqrt(x*x+y*y+z*z+w*w)
 if not math.isfinite(n) or n<1e-9:raise ValueError('invalid quaternion')
 x/=n;y/=n;z/=n;w/=n
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def compose(a,b):
 ar,at=a;br,bt=b;return ar@br,ar@bt+at

def obj(t):
 p=t.transform.translation;return R(t.transform.rotation),np.array([p.x,p.y,p.z])
def margin(gt,rects,wheels):
 x,y,yaw0=gt;ans=[];c,s=math.cos(yaw0),math.sin(yaw0)
 for dx,dy in wheels:
  px=x+c*dx-s*dy;py=y+s*dx+c*dy
  vals=[min(px-a,b-px,py-cy,dy0-py) for a,b,cy,dy0 in rects if a<=px<=b and cy<=py<=dy0]
  ans.append(max(vals) if vals else -min(max(a-px,0,px-b,cy-py,0,py-dy0) for a,b,cy,dy0 in rects))
 return min(ans)

run=sys.argv[1];meta=json.load(open(os.path.join(run,'meta.json')));reader=SequentialReader();reader.open(StorageOptions(uri=os.path.join(run,'bag'),storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
mem=GroundMemory();static={};odom=None;info=None;align=None;gt=None;prior_cliff=None;stats=collections.Counter();rows=[];first_risk=None
while reader.has_next():
 topic,data,bagts=reader.read_next()
 if topic in ('/tf','/tf_static'):
  msg=deserialize_message(data,TFMessage)
  for t in msg.transforms:
   key=(t.header.frame_id,t.child_frame_id)
   if topic=='/tf_static':static[key]=obj(t)
   elif key==('map','odom'):align=(sec(t.header.stamp),(t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)))
 elif topic=='/odom_nav2':odom=deserialize_message(data,Odometry)
 elif topic=='/sim/cliff/camera_info':info=deserialize_message(data,CameraInfo)
 elif topic=='/ground_truth/world_odom':gt=deserialize_message(data,Odometry)
 elif topic=='/cliff_detection/sim_observation':
  try:prior_cliff=json.loads(deserialize_message(data,String).data).get('state')
  except ValueError:pass
 elif topic=='/sim/cliff/depth_image':
  img=deserialize_message(data,Image);ts=sec(img.header.stamp);stats['images']+=1
  required=[('base_footprint','base_link'),('base_link','depth_camera_link'),('depth_camera_link','sim_depth_optical')]
  if any(k not in static for k in required) or info is None or odom is None or align is None:stats['missing_inputs']+=1;continue
  if img.header.frame_id!='sim_depth_optical' or info.header.frame_id!=img.header.frame_id or abs(ts-sec(info.header.stamp))>.4 or abs(ts-sec(odom.header.stamp))>.4 or abs(ts-align[0])>2:stats['stale_inputs']+=1;continue
  cov=odom.pose.covariance
  if any(not math.isfinite(float(cov[i])) or cov[i]<=0 for i in (0,7,35)):stats['missing_covariance']+=1;continue
  if odom.header.frame_id!='odom' or odom.child_frame_id!='base_footprint':stats['frame_mismatch']+=1;continue
  trans=compose(compose(static[required[0]],static[required[1]]),static[required[2]])
  pts=depth_to_points(img.data,img.width,img.height,img.step,img.encoding,bool(img.is_bigendian),info.k[0],info.k[4],info.k[2],info.k[5],stride=4)
  body=pts@trans[0].T+trans[1];p=odom.pose.pose.position;q=odom.pose.pose.orientation;RR=R(q);world=body@RR.T+np.array([p.x,p.y,p.z]);pose=(p.x,p.y,yaw(q));sigma=math.sqrt(max(cov[0],cov[7]));ysigma=math.sqrt(cov[35])
  below=int(np.count_nonzero(world[:,2] <= p.z-.045-mem.drop));stats['sampled_lower_points']+=below
  if below:stats['frames_with_lower_points']+=1
  n=mem.update(ts,pose,sigma,ysigma,world,p.z-.045,align[1]);stats['processed']+=1;stats['updated_cells']+=n
  if mem.invalid_reason:stats['invalid_'+mem.invalid_reason]+=1;break
  result=mem.wheel_sweep(pose,distance=.5);stats['sweep_'+result['state']]+=1
  m=None
  if gt and meta.get('support_rects') and meta.get('wheels') and abs(ts-sec(gt.header.stamp))<.5:
   gp=gt.pose.pose.position;m=margin((gp.x,gp.y,yaw(gt.pose.pose.orientation)),meta['support_rects'],meta['wheels'])
  item={'stamp':round(ts,3),'new_cells':n,'risk_cells':sum(c['risk'] for c in mem.cells.values()),'sweep':result,'existing_cliff':prior_cliff,'gt_wheel_margin_m':None if m is None else round(m,3)}
  rows.append(item)
  if first_risk is None and result['state']=='RISK_OVERLAP':first_risk=item
out={'input_run':os.path.basename(run),'method':'recorded Gazebo ROS bag replay using odom_nav2, camera info and TF; ground-truth used only for scoring','sim_floor_z_base_m':-.045,'stats':dict(stats),'memory_cells':len(mem.cells),'sticky_risk_cells':sum(c['risk'] for c in mem.cells.values()),'first_risk_overlap':first_risk,'invalid_reason':mem.invalid_reason,'last':rows[-1] if rows else None,'rows':rows}
print(json.dumps(out,indent=2,allow_nan=False))
