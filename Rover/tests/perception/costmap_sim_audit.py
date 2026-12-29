"""D-only live map observation and offline marking/rolling/load characterization."""
import json
import time

import numpy as np
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation,Slerp

from classification_sim_audit import xyz
from test_model_geometry import ROVER,load,model


def stamp(message):return message.header.stamp.sec*10**9+message.header.stamp.nanosec


class CostmapAudit:
    def __init__(self,node,folder):
        self.folder=folder;self.maps=[];self.updates=[]
        (folder/'costmap').mkdir()
        node.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.receive,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(PolygonStamped,'/local_costmap/published_footprint',
            lambda m:self.updates.append([stamp(m),time.monotonic_ns()]),10)

    def receive(self,message):
        ns=stamp(message);self.maps.append((message,time.monotonic_ns()))
        (self.folder/'costmap'/f'{ns}.cdr').write_bytes(serialize_message(message))

    def save(self):
        (self.folder/'costmap-receipts.json').write_text(json.dumps(dict(
            maps=[[stamp(m),wall] for m,wall in self.maps],updates=self.updates))+'\n')

    def score(self,lidar,obstacles,body_transforms):
        assert len(self.maps)>20 and len(self.updates)>40,'No sustained costmap updates'
        tf=sorted(body_transforms.items());times=np.array([ns for ns,_ in tf])/1e9
        positions=np.array([[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z] for _,t in tf])
        rotation=Slerp(times,Rotation.from_quat([[t.transform.rotation.x,t.transform.rotation.y,
            t.transform.rotation.z,t.transform.rotation.w] for _,t in tf]))
        description=model.robot_description(ROVER/'config/sensors/imu.yaml',lidar)
        calibration=load(ROVER/'launch/localization/calibration.py','costmap_audit_calibration')
        from xml.etree import ElementTree as ET
        joints={j.find('child').get('link'):j for j in ET.fromstring(description).findall('joint')}
        sensor=calibration._base_to_sensor(joints,'lidar_link')
        def pose(ns):
            t=ns/1e9
            return np.array([np.interp(t,times,positions[:,i]) for i in range(3)]),rotation(t)
        checked=0;matched=0;origins=[];occupancy=[];marking=[]
        for grid,_ in self.maps:
            assert grid.header.frame_id=='odom' and grid.info.width==600 and grid.info.height==600
            assert abs(grid.info.resolution-.02)<1e-8
            data=np.array(grid.data,dtype=np.int16).reshape(600,600)
            occupancy.append(dict(stamp_ns=stamp(grid),unknown=int((data==-1).sum()),
                lethal=int((data==100).sum()),inflated=int(((data>0)&(data<100)).sum()),free=int((data==0).sum())))
            if times[0]<=stamp(grid)/1e9<=times[-1]:
                p,_=pose(stamp(grid))
                center=np.array([grid.info.origin.position.x,grid.info.origin.position.y])+6
                assert np.linalg.norm(center-p[:2])<.15,'Rolling window does not follow canonical body pose'
                origins.append(center.tolist())
            # Verify recent classified marking reaches lethal cells; physical
            # truth does not enter this odom-relative contract check.
            candidates=[ns for ns,c in obstacles.items() if c.width and
                        0<(stamp(grid)-ns)/1e9<.35 and times[0]<=ns/1e9<=times[-1]]
            if not candidates:continue
            ns=max(candidates);points=xyz(obstacles[ns])@sensor[:3,:3].T+sensor[:3,3]
            p,r=pose(ns);points=r.apply(points)+p
            cells=np.floor((points[:,:2]-[grid.info.origin.position.x,grid.info.origin.position.y])/.02).astype(int)
            # Off-map points are expected given A's 10 m cap and a 12 m window.
            row=dict(map_stamp_ns=stamp(grid),cloud_stamp_ns=ns,
                     cloud_age_s=(stamp(grid)-ns)/1e9,checked=0,matched=0,missed_cells=[])
            for x,y in np.unique(cells,axis=0):
                if not 2<=x<598 or not 2<=y<598:continue
                checked+=1
                hit=bool((data[y-2:y+3,x-2:x+3]==100).any())
                matched+=hit;row['checked']+=1;row['matched']+=hit
                if not hit:row['missed_cells'].append([int(x),int(y)])
            marking.append(row)
        def cadence(values):
            unique=np.unique(np.array(values,dtype=np.int64));d=np.diff(unique)/1e9
            return dict(observed=len(values),median_interval_s=float(np.median(d)),p95_interval_s=float(np.percentile(d,95)),max_interval_s=float(d.max()))
        report=dict(maps=len(self.maps),update_observations=len(self.updates),
            recent_mark_cells_checked=checked,recent_mark_cells_matched=matched,
            map_sim_cadence=cadence([stamp(m) for m,_ in self.maps]),
            map_wall_cadence=cadence([wall for _,wall in self.maps]),
            update_wall_cadence=cadence([wall for _,wall in self.updates]),
            rolling_center_travel_m=float(np.linalg.norm(np.array(origins[-1])-origins[0])),
            occupancy=occupancy,marking_checks=marking,
            matching='Latest nonempty C cloud in preceding 350 ms, canonical interpolated acquisition pose; lethal within two cells. Not proof of host admission or update order.',
            limitations='Observer cadence is not a hard real-time/Pi guarantee or fresh-sensor health. No clearing or safety acceptance.')
        (self.folder/'costmap-summary.json').write_text(json.dumps(report,indent=2)+'\n')
        # Preserve every denominator and miss even if a gate fails.
        assert checked>20 and matched/checked>.95, f'Recent marking is not reaching the live costmap: {matched}/{checked}'
        assert max(x['lethal'] for x in occupancy)>0 and max(x['inflated'] for x in occupancy)>0
        assert all(x['unknown']==0 for x in occupancy),'Unmarked cells should default to free'
        assert any(x['free']>0 for x in occupancy)
        return report
