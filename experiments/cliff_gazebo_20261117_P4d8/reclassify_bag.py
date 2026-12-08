"""Offline comparison of two classifiers on recorded actual Gazebo images.
The rigid optical->base pose below is the SDF/TF checked in native_model_camera.
No output is a drive permission.
"""
import collections, importlib.util, json, sys
import numpy as np
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image,CameraInfo
import cliff_core
spec=importlib.util.spec_from_file_location('old_core','experiments/cliff_gazebo_20261117_P4d8/cliff_core_stairs01_before.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
r=SequentialReader();r.open(StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'));info=None;counts=collections.Counter();skips=collections.Counter()
rot=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float);tr=np.array([.12,0.,.13])
while r.has_next():
 topic,data,_=r.read_next()
 if topic=='/camera/camera_info':info=deserialize_message(data,CameraInfo)
 if topic!='/camera/depth_image':continue
 m=deserialize_message(data,Image)
 if info is None or m.header.frame_id!='depth_camera_link' or info.header.frame_id!=m.header.frame_id or (info.width,info.height)!=(m.width,m.height):skips['info_or_frame']+=1;continue
 t=m.header.stamp.sec+m.header.stamp.nanosec/1e9; ti=info.header.stamp.sec+info.header.stamp.nanosec/1e9
 if not -.1<=t-ti<=.3:skips['stale_info']+=1;continue
 pts=cliff_core.depth_to_points(m.data,m.width,m.height,m.step,m.encoding,bool(m.is_bigendian),info.k[0],info.k[4],info.k[2],info.k[5]);body=pts@rot.T+tr
 a=old.observe(body)['state'];b=cliff_core.observe(body)['state'];counts[(a,b)]+=1
print(json.dumps({'classifier_pairs':[{'before':a,'after':b,'frames':v} for (a,b),v in counts.items()],'skipped':dict(skips),'source':'recorded Gazebo images; model-derived rigid TF; not robot safety evidence'},indent=2))
