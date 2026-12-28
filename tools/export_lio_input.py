#!/usr/bin/env python3
"""Export NarrowWide Velodyne/IMU bag to deterministic Super-LIO replay records.

Uses the current VLP16 profile: stride 3, 0..60 m range; signed point times
normalized before thinning. Run after sourcing ROS. Intermediate data is little-endian.
"""
import argparse, sqlite3, struct, json
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
p=argparse.ArgumentParser(description=__doc__);p.add_argument('database',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
c=sqlite3.connect(args.database.resolve().as_uri()+'?mode=ro',uri=True)
topics={name:i for i,name in c.execute('select id,name from topics')}
imu_id=topics['/vectornav/IMU'];lidar_id=topics['/velodyne_points']
counts={'imu':0,'scans':0,'points':0};dtype=np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4'),('offset','<f8')])
with args.output.open('wb') as f:
 for topic,data in c.execute('select topic_id,data from messages where topic_id in (?,?) order by timestamp,id',(imu_id,lidar_id)):
  if topic==imu_id:
   m=deserialize_message(data,Imu);t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   f.write(b'I'+struct.pack('<7d',t,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z));counts['imu']+=1
  else:
   m=deserialize_message(data,PointCloud2);fields={v.name:v for v in m.fields}
   a={k:np.ndarray((m.height,m.width),dtype='<f4',buffer=m.data,offset=fields[k].offset,strides=(m.row_step,m.point_step)).ravel() for k in ['x','y','z','intensity','time']}
   d=sum(a[k].astype('float64')**2 for k in ['x','y','z']);valid=np.isfinite(d)&(d>0)&(d<3600)&np.isfinite(a['time'])
   if not valid.any():continue
   lo=float(a['time'][valid].min());hi=float(a['time'][valid].max());indices=np.arange(len(d))[::3];indices=indices[valid[indices]]
   if not len(indices):continue
   points=np.empty(len(indices),dtype=dtype)
   for k in ['x','y','z','intensity']:points[k]=a[k][indices]
   points['offset']=a['time'][indices].astype('float64')-lo
   t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   f.write(b'L'+struct.pack('<ddI',t+lo,t+hi,len(points)));f.write(points.tobytes());counts['scans']+=1;counts['points']+=len(points)
c.close();args.output.with_suffix('.json').write_text(json.dumps(counts,indent=2));print(counts)
