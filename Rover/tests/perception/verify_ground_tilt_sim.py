#!/usr/bin/env python3
"""Test-only Gazebo ground oracle: held tilts, mount edit and changed contacts.

Tilted bodies are held static over a flat floor to isolate orientation error.
Level bodies settle under physics, including the modified-contact variant.
No ROS truth publisher, controller or runtime perception compensation is added.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from gz.transport13 import Node
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_v_pb2 import Pose_V

from test_model_geometry import ROVER, load, model
from test_ground_geometry import ground


def xyz(cloud):
    order = '>' if cloud.is_bigendian else '<'
    fields = {f.name: f for f in cloud.field}
    assert all(fields[a].DESCRIPTOR.fields_by_name['datatype'].enum_type.values_by_number[fields[a].datatype].name == 'FLOAT32'
               and fields[a].count == 1 for a in 'xyz')
    data = np.ndarray((cloud.height, cloud.width), dtype=np.dtype({
        'names': list('xyz'), 'formats': [order+'f4']*3,
        'offsets': [fields[a].offset for a in 'xyz'], 'itemsize': cloud.point_step}),
        buffer=cloud.data, strides=(cloud.row_step, cloud.point_step))
    return np.stack([data[a].ravel() for a in 'xyz'], axis=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--horizontal-samples', type=int, help='Test-only sensor copy; production config is untouched')
    parser.add_argument('--cases', nargs='+', help='Run a subset of named fixture cases')
    args = parser.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=False)
    os.environ['GZ_PARTITION'] = 'perception-b-tilt-'+uuid.uuid4().hex
    os.environ['LIBGL_ALWAYS_SOFTWARE'] = '1'
    for key in ['DISPLAY', 'WAYLAND_DISPLAY']: os.environ.pop(key, None)
    native, clouds, poses, cases = Node(), {}, {}, {}
    calibration = load(ROVER/'launch/localization/calibration.py', 'tilt_calibration')
    worlds = load(ROVER/'launch/simulation/lidar_world.py', 'tilt_world')
    path = folder/'world.sdf'
    worlds.write_lidar_world(ROVER/'worlds/rover_flat.sdf', path)
    tree = ET.parse(path); world = tree.getroot().find('world')
    world.set('name', 'ground_reference_test')
    for size in world.findall("model/link/*/geometry/plane/size"): size.text = '400 100'
    definitions = [('level', 0, 0), ('pitch_05', 0, .5), ('pitch_1', 0, 1),
                   ('roll_05', .5, 0), ('roll_1', 1, 0), ('changed_mount', 0, 0), ('changed_contact', 0, 0)]
    if args.cases:
        assert set(args.cases) <= {v[0] for v in definitions}
        definitions = [v for v in definitions if v[0] in args.cases]
    for index, (name, roll, pitch) in enumerate(definitions):
        config = yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
        if args.horizontal_samples is not None:
            assert args.horizontal_samples >= 2
            config['scan']['horizontal_samples'] = args.horizontal_samples
        if name == 'changed_mount':
            config['mount'].update(x_m=.060, y_m=-.010, z_m=.0525, roll_rad=.1, pitch_rad=-.15, yaw_rad=.5)
        lidar = folder/(name+'-lidar.yaml'); lidar.write_text(yaml.safe_dump(config))
        robot = ET.fromstring(model.robot_description(ROVER/'config/sensors/imu.yaml', lidar))
        if name == 'changed_contact':
            for frame in ground.CONTACT_LINKS:
                shape = robot.find(f"link[@name='{frame}']/collision/geometry/cylinder")
                shape.set('radius', str(float(shape.get('radius'))+.003))
        description = ET.tostring(robot, encoding='unicode')
        height = ground.ground_parameters(description)['ground.support_height_m']
        joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
        body_from_sensor = calibration._base_to_sensor(joints, 'lidar_link')
        urdf = folder/(name+'.urdf'); urdf.write_text(description)
        converted = subprocess.run(['gz', 'sdf', '-p', str(urdf)], capture_output=True, text=True, check=True)
        (folder/(name+'.sdf')).write_text(converted.stdout)
        entity = ET.fromstring(converted.stdout).find('model')
        assert (entity.get('canonical_link') or entity.find('link').get('name')) == 'base_link'
        body_pose = entity.find("link[@name='base_link']/pose")
        assert body_pose is None or all(float(v) == 0 for v in body_pose.text.split())
        entity.set('name', name)
        # Strip control plugins and IMU only in this isolated test model.
        for parent in entity.iter():
            for plugin in list(parent.findall('plugin')): parent.remove(plugin)
            for sensor in list(parent.findall("sensor[@type='imu']")): parent.remove(sensor)
        fixed = bool(roll or pitch)
        static = entity.find('static')
        if static is None: static = ET.SubElement(entity, 'static')
        static.text = str(fixed).lower()
        position = [index*30., 0., height+(0 if fixed else .0025)]
        pose = ET.SubElement(entity, 'pose')
        pose.text = ' '.join(map(str, [*position, np.radians(roll), np.radians(pitch), 0.]))
        topic = f'/ground_b/{name}/scan'
        entity.find(".//sensor[@type='gpu_lidar']/topic").text = topic
        world.append(entity)
        cases[name] = dict(height=height, rotation=body_from_sensor[:3,:3].ravel().tolist(),
                           translation=body_from_sensor[:3,3].tolist(), requested_rp_deg=[roll, pitch],
                           held_static=fixed)
        clouds[name], poses[name] = [], []
        def receive(message, name=name):
            if len(clouds[name]) < 5:
                clouds[name].append(copy.deepcopy(message))
        assert native.subscribe(PointCloudPacked, topic+'/points', receive)
    def scene(message):
        for pose in message.pose:
            if pose.name in cases:
                p, q = pose.position, pose.orientation
                poses[pose.name].append([message.header.stamp.sec*10**9+message.header.stamp.nsec,
                                        p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    assert native.subscribe(Pose_V, '/world/ground_reference_test/pose/info', scene)
    tree.write(path, encoding='unicode', xml_declaration=True)
    log = (folder/'server.log').open('w')
    process = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', '--seed', '42', str(path)],
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    result = dict(result='INCOMPLETE', cases={})
    try:
        deadline = time.monotonic()+120
        while not (all(len(v) >= 5 for v in clouds.values()) and all(poses.values())):
            assert process.poll() is None, 'Gazebo exited'
            assert time.monotonic() < deadline, 'missing cloud/pose: '+str({k:len(v) for k,v in clouds.items()})
            time.sleep(.05)
        # Associate each final retained cloud with native pose within 50 ms,
        # and verify the local pose window is settled. Never use canonical odom Z.
        for name, case in cases.items():
            cloud = clouds[name][-1]
            samples = np.array(poses[name])
            ns = cloud.header.stamp.sec*10**9+cloud.header.stamp.nsec
            pose = samples[np.argmin(np.abs(samples[:,0]-ns))].tolist()
            gap_ns = abs(pose[0]-ns)
            assert gap_ns <= 50_000_000, 'unsupported cloud/pose association'
            window = samples[np.abs(samples[:,0]-ns) <= 100_000_000]
            assert np.ptp(window[:,3]) < .0001, 'unsettled body height'
            assert np.isfinite(pose).all()
            rotation = Rotation.from_quat(pose[4:])
            np.testing.assert_allclose(rotation.as_euler('xyz', degrees=True)[:2], case['requested_rp_deg'], atol=.01)
            assert abs(pose[3]-case['height']) < .001, 'contact height mismatch'
            points = xyz(cloud)
            points = points[np.isfinite(points).all(axis=1)]
            ranges = np.linalg.norm(points, axis=1)
            points = points[(ranges > .3) & (ranges < 10)]
            body = points @ np.array(case['rotation']).reshape(3,3).T+case['translation']
            world_points = rotation.apply(body)+pose[1:4]
            # In this fixture all finite returns beyond the rover and below
            # 10 m come from the sole floor (other models are 30 m apart).
            # Do not select points by their measured height: that would hide
            # renderer/range errors and bias the characterization.
            assert len(body) > 50, 'insufficient floor rays'
            errors = body[:, 2]+case['height']
            # Retain measured and ideal slopes separately. Sensor/render error
            # must remain visible; characterization is not accuracy acceptance.
            slopes = np.linalg.lstsq(np.column_stack((body[:, :2], np.ones(len(body)))), errors, rcond=None)[0]
            normal = rotation.inv().apply([0,0,1])
            result['cases'][name] = dict(plane_offset_m=case['height'], held_static=case['held_static'],
                pose=pose, pose_gap_ms=gap_ns/1e6, floor_points=len(body), max_abs_signed_floor_height_m=float(np.max(np.abs(errors))),
                p95_abs_signed_floor_height_m=float(np.percentile(np.abs(errors),95)),
                max_abs_world_floor_residual_m=float(np.max(np.abs(world_points[:,2]))),
                observed_slopes=slopes.tolist(), expected_slopes=(-normal[:2]/normal[2]).tolist(),
                angular_error_at_5m_m=float(5*np.linalg.norm(normal[:2])/normal[2]),
                measured_range_m=[float(np.linalg.norm(body[:,:2],axis=1).min()),
                                  float(np.linalg.norm(body[:,:2],axis=1).max())])
        if 'level' in cases:
            if 'changed_mount' in cases: assert cases['changed_mount']['height'] == cases['level']['height']
            if 'changed_contact' in cases: assert abs(cases['changed_contact']['height']-cases['level']['height']-.003) < 1e-12
        result['result'] = 'PASS_B_GAZEBO_CHARACTERIZATION'
    except BaseException as error:
        result['result'] = f'FAIL: {type(error).__name__}: {error}'
        raise
    finally:
        process.send_signal(signal.SIGINT) if process.poll() is None else None
        try: process.wait(timeout=15)
        except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        log.close()
        for name, messages in clouds.items():
            for i, message in enumerate(messages):
                (folder/f'{name}-{i}.pb').write_bytes(message.SerializeToString())
        (folder/'observations.json').write_text(json.dumps(dict(cases=cases,poses=poses),indent=2)+'\n')
        result['server_exit'] = process.returncode
        (folder/'measurements.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result, indent=2))
    assert process.returncode == 0


if __name__ == '__main__': main()
