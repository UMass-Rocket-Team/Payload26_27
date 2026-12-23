"""Nominal support from this rover's declared roller collisions, never sensor height.

The named rollers are the model's physical contacts; decorative belts are visuals.
Reject model changes that invalidate the level, rotation-invariant support model.
"""
import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

CONTACT_LINKS = ('left_wheel', 'left_rear_wheel', 'right_wheel', 'right_rear_wheel')


def origin(element):
    node = element.find('origin')
    xyz = np.array(list(map(float, node.get('xyz', '0 0 0').split())) if node is not None else [0.]*3)
    rpy = list(map(float, node.get('rpy', '0 0 0').split())) if node is not None else [0.]*3
    if xyz.shape != (3,) or len(rpy) != 3 or not np.isfinite([*xyz, *rpy]).all():
        raise ValueError('Invalid support geometry origin')
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyz
    return result


def ground_parameters(description):
    robot = ET.fromstring(description)
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    contacts_required = CONTACT_LINKS
    if robot.find("ros2_control/hardware/param[@name='rover_contact_count_per_side']") is not None:
        spec = importlib.util.spec_from_file_location('ground_contact_groups',
            Path(__file__).resolve().parents[1]/'drivetrain_geometry.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        groups = module.contact_groups(description)
        contacts_required = tuple(robot.find(f"joint[@name='{name}']/child").get('link')
            for names in groups.values() for name in names)
        if not set(CONTACT_LINKS).issubset(contacts_required):
            raise ValueError('Distributed contacts must retain the endpoint rollers')
    if len(links) != len(robot.findall('link')) or len(joints) != len(robot.findall('joint')):
        raise ValueError('Ambiguous model tree')
    transforms = {'base_link': np.eye(4)}

    def transform(frame, visited=()):
        if frame not in links or frame in visited:
            raise ValueError('Disconnected or cyclic support geometry')
        if frame not in transforms:
            joint = joints.get(frame)
            if joint is None or joint.get('type') not in ('fixed', 'continuous'):
                raise ValueError('Unsupported nominal support joint')
            # Only declared physical rollers may rotate in the support chains.
            if joint.get('type') == 'continuous' and frame not in contacts_required:
                raise ValueError('Moving support ancestor requires a new ground model')
            transforms[frame] = transform(joint.find('parent').get('link'), (*visited, frame)) @ origin(joint)
        return transforms[frame]

    bottoms, contacts = {}, []
    for frame, link in links.items():
        for collision in link.findall('collision'):
            pose = transform(frame) @ origin(collision)
            shape, = list(collision.find('geometry'))
            z = pose[2, :3]
            if shape.tag == 'box':
                dimensions = list(map(float, shape.get('size').split()))
                if len(dimensions) != 3:
                    raise ValueError('Invalid support box')
                extent = np.abs(z) @ np.array(dimensions)/2
            elif shape.tag == 'cylinder':
                radius, length = float(shape.get('radius')), float(shape.get('length'))
                dimensions = [radius, length]
                extent = radius*np.linalg.norm(z[:2])+length*abs(z[2])/2
            elif shape.tag == 'sphere':
                dimensions = [float(shape.get('radius'))]
                extent = dimensions[0]
            else:
                raise ValueError('Unsupported collision in support model')
            if not np.isfinite(dimensions).all() or min(dimensions) <= 0:
                raise ValueError('Invalid support dimensions')
            bottoms.setdefault(frame, []).append(float(pose[2, 3]-extent))
            if frame in contacts_required:
                if shape.tag != 'cylinder' or abs(pose[2, 2]) > 1e-9:
                    raise ValueError('Contact must be a horizontal roller cylinder')
                joint = joints[frame]
                if joint.get('type') != 'continuous':
                    raise ValueError('Contact must retain its roller joint')
                axis_node = joint.find('axis')
                axis = np.array(list(map(float, axis_node.get('xyz').split())) if axis_node is not None else [1., 0., 0.])
                local = origin(collision)
                if axis.shape != (3,) or not np.isfinite(axis).all() or np.linalg.norm(axis) < 1e-12:
                    raise ValueError('Invalid roller axis')
                axis /= np.linalg.norm(axis)
                if abs(abs(axis @ local[:3, 2])-1) > 1e-9 or np.linalg.norm(np.cross(axis, local[:3, 3])) > 1e-9:
                    raise ValueError('Roller contact changes with joint rotation')
                contacts.append([pose[0, 3], pose[1, 3], pose[2, 3]-extent])
    if any(len(bottoms.get(frame, [])) != 1 for frame in contacts_required):
        raise ValueError('Require one collision on each declared contact roller')
    contacts = np.array(contacts)
    if np.ptp(contacts[:, 2]) > 1e-9 or np.linalg.matrix_rank(contacts[:, :2]-contacts[0, :2], tol=1e-9) != 2:
        raise ValueError('Rollers must define a coplanar support footprint')
    support_z = float(contacts[0, 2])
    if support_z >= 0 or min(min(v) for v in bottoms.values()) < support_z-1e-9:
        raise ValueError('Rollers do not define the nominal lowest support surface')
    return {'ground.frame': 'base_link', 'ground.support_height_m': -support_z}
