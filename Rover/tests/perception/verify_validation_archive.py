#!/usr/bin/env python3
"""Bounded isolated archive inspection replay; never starts control/localization."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
import rosbag2_py
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker


def fingerprint(m):
    return dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,frame=m.header.frame_id,
        width=m.width,height=m.height,point_step=m.point_step,row_step=m.row_step,bigendian=m.is_bigendian,
        fields=[[f.name,f.offset,f.datatype,f.count] for f in m.fields],data_sha256=hashlib.sha256(bytes(m.data)).hexdigest())


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path)
    p.add_argument('--domain',type=int,default=228);a=p.parse_args();assert 0<=a.domain<=232
    folder=a.folder.resolve();os.environ['ROS_DOMAIN_ID']=str(a.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    stored=Counter();expected={}
    while reader.has_next():
        topic,data,_=reader.read_next();stored[topic]+=1
        if topic=='/lidar/points':
            m=deserialize_message(data,PointCloud2);f=fingerprint(m);expected[f['stamp_ns']]=f
    for topic in ['/clock','/imu/data','/lidar/points','/tf','/tf_static','/odom','/robot_description',
                  '/diagnostics','/local_costmap/costmap','/perception/nominal_ground_reference']:
        assert stored[topic]>0,'Missing archive topic: '+topic
    assert not any('cmd_vel' in t for t in stored),'Archive contains actuation commands'
    rclpy.init();node=rclpy.create_node('perception_f_archive_verifier');received=Counter();seen=set();errors=[]
    def raw(m):
        f=fingerprint(m);ns=f['stamp_ns'];received['/lidar/points']+=1;seen.add(ns)
        if ns not in expected or f!=expected[ns]:errors.append(ns)
    node.create_subscription(PointCloud2,'/lidar/points',raw,qos_profile_sensor_data)
    for cls,topic in [(Clock,'/clock'),(TFMessage,'/tf'),(Odometry,'/odom'),
                      (OccupancyGrid,'/local_costmap/costmap'),(Marker,'/perception/nominal_ground_reference')]:
        node.create_subscription(cls,topic,lambda m,t=topic:received.update([t]),qos_profile_sensor_data)
    node.create_subscription(TFMessage,'/tf_static',lambda m:received.update(['/tf_static']),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log=(folder/'replay.log').open('w');process=None;report=dict(result='INCOMPLETE',stored_counts=dict(stored))
    try:
        process=subprocess.Popen(['ros2','bag','play',str(folder/'bag'),'--rate','2','--delay','1'],
                                 stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+60
        while process.poll() is None:
            assert time.monotonic()<deadline,'Replay wall deadline exceeded'
            rclpy.spin_once(node,timeout_sec=.02)
        until=time.monotonic()+.5
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.02)
        assert process.returncode==0,'Replay process failed'
        assert not errors,'Replayed raw cloud changed or was absent from archive'
        assert len(seen)>=.95*len(expected),'More than 5% raw observer loss during replay'
        assert all(received[t]>0 for t in ['/clock','/tf','/tf_static','/odom','/local_costmap/costmap','/perception/nominal_ground_reference'])
        report['result']='PASS_ARCHIVE_INSPECTION_REPLAY'
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=3)
        log.close();report.update(received_counts=dict(received),unique_raw_stamps=len(seen),
            expected_raw_stamps=len(expected),changed_raw_stamps=errors,player_exit=process.returncode if process else None,
            limitation='Isolated inspection replay at 2x; original raw schema/frame/stamp/payload verified. No algorithm rerun, control, estimator accuracy or safety acceptance.')
        (folder/'archive-replay-summary.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
