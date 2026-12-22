"""B-only offline oracle. Native scene pose never enters perception or ROS TF."""
import json
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

from test_model_geometry import ROVER, model
from test_ground_geometry import ground


class GroundAudit:
    def __init__(self, folder, lidar):
        self.folder, self.rows = folder, []
        description = model.robot_description(ROVER/'config/sensors/imu.yaml', lidar)
        self.height = ground.ground_parameters(description)['ground.support_height_m']
        path = folder/'ground-model.urdf'; path.write_text(description)
        sdf = subprocess.run(['gz', 'sdf', '-p', str(path)], capture_output=True, text=True, check=True).stdout
        (folder/'ground-model.sdf').write_text(sdf)
        robot = ET.fromstring(sdf).find('model')
        assert (robot.get('canonical_link') or robot.find('link').get('name')) == 'base_link'
        pose = robot.find("link[@name='base_link']/pose")
        assert pose is None or (pose.get('relative_to', '__model__') in ('', '__model__') and
                                all(float(v) == 0 for v in pose.text.split()))
        self.native = Node()
        assert self.native.subscribe(Pose_V, '/world/rover_flat/pose/info', self.receive)

    def receive(self, message):
        for pose in message.pose:
            if pose.name == 'tracked_rover':
                p, q = pose.position, pose.orientation
                self.rows.append([message.header.stamp.sec*10**9+message.header.stamp.nsec,
                                  p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def score(self, scans, commands, required_modes=('stationary','straight','turn')):
        worlds = list((self.folder/'tmp').glob('rover-sensors-*/rover_flat.sdf'))
        assert len(worlds) == 1
        text = worlds[0].read_text(); (self.folder/'ground-world.sdf').write_text(text)
        floor = ET.fromstring(text).find("world/model[@name='ground_plane']")
        assert floor.find('pose') is None
        assert floor.findtext('link/collision/geometry/plane/normal') == '0 0 1'
        rows = np.array(self.rows)
        assert len(rows) > 20 and np.isfinite(rows).all()
        # Independent native pose, not canonical odometry's imposed planar Z.
        assert np.max(np.abs(np.linalg.norm(rows[:, 4:], axis=1)-1)) < 1e-6
        verified = 0
        for scan in scans.values():
            values = scan['values']
            assert values['ground_valid'] == values['valid']
            if values['valid']:
                assert abs(values['ground_offset_m']-self.height) < 1e-9
                assert [values['ground_normal_'+a] for a in 'xyz'] == [0, 0, 1]
                verified += 1
        assert verified > 20
        transitions = []
        for message in commands:
            pair = (message.twist.linear.x, message.twist.angular.z)
            ns = message.header.stamp.sec*10**9+message.header.stamp.nanosec
            if not transitions or pair != transitions[-1][1]: transitions.append((ns, pair))
        if commands:
            last=commands[-1].header.stamp
            transitions.append((last.sec*10**9+last.nanosec+1,(0,0)))
        groups = {'stationary': [], 'straight': [], 'turn': []}
        for (start, (v, w)), (end, _) in zip(transitions, transitions[1:]):
            selected = rows[(rows[:, 0] >= start+200_000_000) & (rows[:, 0] < end)]
            if len(selected) < 2: continue
            name = 'turn' if w else ('straight' if v else 'stationary')
            groups[name].append(selected)
        report = dict(support_height_m=self.height, plane_scans_verified=verified, modes={})
        for name, parts in groups.items():
            if name in required_modes: assert parts, 'missing '+name+' truth coverage'
            if not parts: continue
            selected = np.concatenate(parts)
            rotations = Rotation.from_quat(selected[:, 4:])
            normals = rotations.inv().apply([0, 0, 1])
            errors = np.abs(selected[:, 3]-self.height)
            tilt = np.arccos(np.clip(normals[:, 2], -1, 1))
            report['modes'][name] = dict(samples=len(selected), max_support_height_error_m=float(errors.max()),
                                       max_tilt_deg=float(np.degrees(tilt).max()))
            assert errors.max() < .001, 'nominal level support disagrees with Gazebo by >1 mm'
            if name == 'straight':
                assert any(np.linalg.norm(p[-1, 1:3]-p[0, 1:3]) > .05 for p in parts), 'no actual straight travel'
            if name == 'turn':
                assert any((Rotation.from_quat(p[0, 4:]).inv()*Rotation.from_quat(p[-1, 4:])).magnitude() > .1
                           for p in parts), 'no actual turn'
        return report

    def save(self):
        (self.folder/'native-scene-poses.json').write_text(json.dumps(self.rows)+'\n')
