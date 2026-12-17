#!/usr/bin/env python3
"""Keep E's failing audit intact; characterize later representation separately."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
from classification_sim_audit import xyz
from score_validation import interpolator
from test_model_geometry import ROVER,model,load
from validation_metrics import distribution


def analyze(folder):
    rows=json.loads((folder/'body-transforms.json').read_text());pose,bounds=interpolator(rows)
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',folder/'lidar.yaml')
    joints={j.find('child').get('link'):j for j in ET.fromstring(description).findall('joint')}
    sensor=load(ROVER/'launch/localization/calibration.py','delivery_calibration')._base_to_sensor(joints,'lidar_link')
    maps=[(int(p.stem),deserialize_message(p.read_bytes(),OccupancyGrid))
          for p in sorted((folder/'costmap').glob('*.cdr'),key=lambda p:int(p.stem))]
    checks=[]
    for path in sorted((folder/'obstacle').glob('*.cdr'),key=lambda p:int(p.stem)):
        ns=int(path.stem)
        if not bounds[0]<=ns<=bounds[1]:continue
        cloud=deserialize_message(path.read_bytes(),PointCloud2)
        if not cloud.width:continue
        p,r=pose(ns);points=r.apply(xyz(cloud)@sensor[:3,:3].T+sensor[:3,3])+p
        for horizon in [.05,.15,.35,.5,1.]:
            later=[(t,g) for t,g in maps if ns<t<=ns+horizon*1e9]
            checked=set();matched=set();first={}
            for t,g in later:
                data=np.asarray(g.data).reshape(g.info.height,g.info.width)
                cells=np.floor((points[:,:2]-[g.info.origin.position.x,g.info.origin.position.y])/g.info.resolution).astype(int)
                for i,(x,y) in enumerate(cells):
                    if not 2<=x<g.info.width-2 or not 2<=y<g.info.height-2:continue
                    checked.add(i)
                    if (data[y-2:y+3,x-2:x+3]==100).any():
                        matched.add(i);first.setdefault(i,(t-ns)/1e6)
            checks.append(dict(cloud_stamp_ns=ns,horizon_s=horizon,points=len(points),
                               maps=len(later),checked_points=len(checked),matched_points=len(matched),
                               first_representation_ms=list(first.values())))
    report=dict(legacy_gate='Unchanged. Later representation does not supersede its result.',
                matching='Original acquisition-time canonical TF and mount; lethal within two cells; off-window points excluded.',
                limitation='Later maps can match earlier occupied cells; this cannot prove per-cloud admission or deposition.',
                horizons=[],checks=checks)
    for h in [.05,.15,.35,.5,1.]:
        selected=[c for c in checks if c['horizon_s']==h]
        report['horizons'].append(dict(horizon_s=h,clouds=len(selected),
            checked_points=sum(c['checked_points'] for c in selected),matched_points=sum(c['matched_points'] for c in selected),
            observed_representation_ms=distribution([v for c in selected for v in c['first_representation_ms']])))
    (folder/'delivery-reanalysis.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);a=p.parse_args()
    r=analyze(a.folder.resolve());print(json.dumps(r['horizons'],indent=2))
