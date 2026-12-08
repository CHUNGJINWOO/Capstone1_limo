#!/usr/bin/env python3
import collections,json,math,sys
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag=sys.argv[1];reader=SequentialReader();reader.open(StorageOptions(uri=bag,storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
types={t.name:t.type for t in reader.get_all_topics_and_types()};names={'/camera/depth_image','/camera/depth/camera_info','/cliff_detection/sim_observation','/global_costmap/costmap','/local_costmap/costmap','/keepout_filter_mask','/plan','/tf'};cnt=collections.Counter();statuses=collections.Counter();out={'costmap':{},'plans':[],'image':None,'mask':None}
map_odom = None
while reader.has_next():
 topic,raw,stamp=reader.read_next()
 if topic not in names:continue
 cnt[topic]+=1;m=deserialize_message(raw,get_message(types[topic]))
 if topic=='/tf':
  for t in m.transforms:
   if t.header.frame_id=='map' and t.child_frame_id=='odom':
    q=t.transform.rotation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); map_odom=(stamp,t.transform.translation.x,t.transform.translation.y,yaw)
 elif topic=='/cliff_detection/sim_observation':
  try:
   d=json.loads(m.data);statuses[(d.get('state'),d.get('reason'))]+=1
  except Exception:statuses[('INVALID','')]+=1
 elif topic=='/camera/depth_image' and out['image'] is None:out['image']={'encoding':m.encoding,'width':m.width,'height':m.height,'frame_id':m.header.frame_id}
 elif topic=='/keepout_filter_mask' and out['mask'] is None:
  out['mask']={'frame':m.header.frame_id,'origin':[m.info.origin.position.x,m.info.origin.position.y], 'resolution':m.info.resolution,'width':m.info.width,'height':m.info.height,'occupied':sum(1 for a in m.data if a==100)}
 elif topic in ('/global_costmap/costmap','/local_costmap/costmap'):
  q=m.info.origin.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); cell=None
  pos = None
  if m.header.frame_id=='map': pos=(1.0,0.0)
  elif m.header.frame_id=='odom' and map_odom and 0<=stamp-map_odom[0]<=1_000_000_000:
   _, tx,ty,a=map_odom; dx,dy=1.0-tx,-ty; pos=(math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy)
  if pos is not None:
   dx=pos[0]-m.info.origin.position.x;dy=pos[1]-m.info.origin.position.y
   x=int(math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/m.info.resolution));y=int(math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/m.info.resolution))
   if 0<=x<m.info.width and 0<=y<m.info.height: cell=int(m.data[y*m.info.width+x])
  prior=out['costmap'].setdefault(topic,{'frame':m.header.frame_id,'target_cell_values':[],'message_count':0})
  prior['message_count']+=1
  if cell is not None and cell not in prior['target_cell_values']:prior['target_cell_values'].append(cell)
 elif topic=='/plan':
  pts=[(p.pose.position.x,p.pose.position.y) for p in m.poses];inside=sum(.65<=x<=1.35 and -.45<=y<=.45 for x,y in pts)
  out['plans'].append({'frame':m.header.frame_id,'count':len(pts),'inside_mask':inside})
out['counts']=dict(cnt);out['cliff_statuses']=[{'state':a,'reason':b,'count':n} for (a,b),n in statuses.items()];print(json.dumps(out,indent=2))
