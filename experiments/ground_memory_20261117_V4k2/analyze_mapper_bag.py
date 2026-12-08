import json,collections,sys
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'));c=collections.Counter();s=collections.Counter();values=collections.Counter();maxcells=maxrisk=0;last=None
while r.has_next():
 n,b,t=r.read_next()
 if n=='/ground_memory/status':
  d=json.loads(deserialize_message(b,String).data);c[d['state']]+=1;s[d['wheel_sweep']['state']]+=1;maxcells=max(maxcells,d['cell_count']);maxrisk=max(maxrisk,d['risk_count']);last=d
 elif n=='/ground_memory/observed_grid':values.update(set(int(x) for x in deserialize_message(b,OccupancyGrid).data))
print(json.dumps({'states':dict(c),'sweep_states':dict(s),'grid_values_message_counts':dict(values),'max_cells':maxcells,'max_risk_cells':maxrisk,'last':last},indent=2))
