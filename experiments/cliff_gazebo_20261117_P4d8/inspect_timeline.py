import json,sys
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'));last_img=None;prev=None;events=[];first=None
while r.has_next():
 topic,b,t=r.read_next()
 if first is None:first=t
 if topic=='/sim/cliff/depth_image':last_img=t
 if topic=='/cliff_detection/sim_observation':
  s=json.loads(deserialize_message(b,String).data);state=s.get('state')
  if state!=prev:events.append({'sim_bag_s':round((t-first)/1e9,3),'state':state,'reason':s.get('reason'),'last_image_age_s':None if last_img is None else round((t-last_img)/1e9,3)});prev=state
print(json.dumps(events,indent=2))
