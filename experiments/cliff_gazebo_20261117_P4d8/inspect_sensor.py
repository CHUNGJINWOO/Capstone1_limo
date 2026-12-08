import collections,json,sys
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
types={x.name:x.type for x in r.get_all_topics_and_types()};counts=collections.Counter();states=collections.Counter();samples={};wanted={'/camera/depth_image','/camera/camera_info','/sim/cliff/depth_image','/sim/cliff/camera_info','/cliff_detection/sim_observation'}
while r.has_next():
 t,b,ts=r.read_next()
 if t not in wanted:continue
 counts[t]+=1;m=deserialize_message(b,get_message(types[t]))
 if t=='/cliff_detection/sim_observation':
  d=json.loads(m.data);states[(d.get('state'),d.get('reason'),d.get('detail',''))]+=1
 elif t not in samples:
  samples[t]={'frame':m.header.frame_id,'stamp':[m.header.stamp.sec,m.header.stamp.nanosec],'width':m.width,'height':m.height}
  if hasattr(m,'encoding'):samples[t]['encoding']=m.encoding
  if hasattr(m,'k'):samples[t]['K']=list(m.k)
print(json.dumps({'counts':dict(counts),'samples':samples,'states':[{'state':a,'reason':b,'detail':c,'count':n} for (a,b,c),n in states.items()]},indent=2))
