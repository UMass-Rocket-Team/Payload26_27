"""Test-only distributed contact representation, derived from the baseline URDF."""

import copy
import math
from xml.etree import ElementTree as ET


COUNT_PARAMETER = 'rover_contact_count_per_side'
SIDE_PARAMETER = 'rover_contact_side'


def contact_groups(description):
    """Return declared joint groups or None for the original unmarked model."""
    robot = ET.fromstring(description)
    control = robot.find('ros2_control')
    count = control.find(f"hardware/param[@name='{COUNT_PARAMETER}']")
    marked = [j for j in control.findall('joint') if j.find(f"param[@name='{SIDE_PARAMETER}']") is not None]
    if count is None:
        if marked:
            raise ValueError('Contact metadata requires its declared count')
        return None
    n = int(count.text)
    if n < 3 or n > 32 or len(marked) != 2*n or len(control.findall('joint')) != 2*n:
        raise ValueError('Incomplete distributed contact declaration')
    groups = {'left': [], 'right': []}
    for node in marked:
        side = node.find(f"param[@name='{SIDE_PARAMETER}']").text
        if side not in groups or node.find("command_interface[@name='velocity']") is None:
            raise ValueError('Invalid contact side or missing velocity interface')
        joint = robot.find(f"joint[@name='{node.get('name')}']")
        if joint is None or joint.get('type') != 'continuous':
            raise ValueError('Contact declaration requires an actual continuous joint')
        groups[side].append(node.get('name'))
    if any(len(names) != n or len(set(names)) != n for names in groups.values()):
        raise ValueError('Incomplete or duplicate side declaration')
    if len(set(name for names in groups.values() for name in names)) != 2*n:
        raise ValueError('A joint cannot belong to both contact sides')
    return groups


def distributed_description(description, controller_source):
    """Six roller centers per side; retain total mass, COM and locked inertia.

    No dimensional or friction tuning. The input must retain the original
    aligned, equal-mass endpoint-roller representation. Intermediate cylinders
    are overlapping contact proxies with self-collision explicitly disabled.
    """
    robot = ET.fromstring(description)
    control = robot.find('ros2_control')
    if contact_groups(description) is not None or len(control.findall('joint')) != 4:
        raise ValueError('Distributed profile requires the original four-roller input')
    params = controller_source['/**/diff_drive_controller']['ros__parameters']
    count = 6  # Approved experiment, not a production contact-count parameter.
    originals, side_data = [], []
    parents = set()
    for side in ('left', 'right'):
        names = params[side+'_wheel_names']
        if len(names) != 1 or not names[0].endswith('_wheel_joint'):
            raise ValueError('Expected the original one-front-joint controller lists')
        front = names[0]
        stem = front.removesuffix('_wheel_joint')
        rear = stem+'_rear_wheel_joint'
        data = []
        for name in (front, rear):
            joint = robot.find(f"joint[@name='{name}']")
            interface = control.find(f"joint[@name='{name}']")
            if joint is None or interface is None or joint.get('type') != 'continuous':
                raise ValueError('Missing original contact joint')
            parents.add(joint.find('parent').get('link'))
            origin = joint.find('origin')
            xyz = list(map(float, origin.get('xyz').split()))
            rpy = list(map(float, origin.get('rpy', '0 0 0').split()))
            if len(xyz) != 3 or any(rpy) or not all(map(math.isfinite, xyz)):
                raise ValueError('Distributed profile requires aligned finite contact origins')
            link = robot.find(f"link[@name='{joint.find('child').get('link')}']")
            inertial = link.find('inertial')
            pose = inertial.find('origin')
            if pose is not None and (any(map(float, pose.get('xyz', '0 0 0').split()))
                                     or any(map(float, pose.get('rpy', '0 0 0').split()))):
                raise ValueError('Expected centered roller inertia')
            mass = float(inertial.find('mass').get('value'))
            if not math.isfinite(mass) or mass <= 0:
                raise ValueError('Invalid roller mass')
            gazebo = robot.find(f"gazebo[@reference='{link.get('name')}']")
            data.append(dict(joint=joint, interface=interface, link=link, gazebo=gazebo, xyz=xyz, mass=mass))
        first, last = data
        if (not math.isclose(first['mass'], last['mass'], abs_tol=1e-12)
                or first['xyz'][0] <= last['xyz'][0]
                or not math.isclose(first['xyz'][0], -last['xyz'][0], abs_tol=1e-12)
                or first['xyz'][1:] != last['xyz'][1:]):
            raise ValueError('Expected symmetric, equal-mass endpoint rollers')
        template = copy.deepcopy(first)
        new_mass = (first['mass']+last['mass'])/count
        for index in range(1, count-1):
            item = copy.deepcopy(template)
            name = stem+f'_support_{index}_wheel'
            item['joint'].set('name', name+'_joint')
            item['joint'].find('child').set('link', name)
            item['link'].set('name', name)
            item['interface'].set('name', name+'_joint')
            item['gazebo'].set('reference', name)
            item['xyz'][0] = last['xyz'][0]+index*(first['xyz'][0]-last['xyz'][0])/(count-1)
            item['joint'].find('origin').set('xyz', ' '.join(map(str, item['xyz'])))
            robot.extend([item['joint'], item['link'], item['gazebo']])
            control.append(item['interface'])
            data.append(item)
        for item in data:
            scale = new_mass/item['mass']
            inertial = item['link'].find('inertial')
            inertial.find('mass').set('value', str(new_mass))
            tensor = inertial.find('inertia')
            for key, value in list(tensor.attrib.items()):
                tensor.set(key, str(float(value)*scale))
            if item['interface'].find('command_interface') is None:
                item['interface'].insert(0, copy.deepcopy(template['interface'].find('command_interface')))
            ET.SubElement(item['interface'], 'param', name=SIDE_PARAMETER).text = side
            collision = item['gazebo'].find('selfCollide')
            if collision is None:
                collision = ET.SubElement(item['gazebo'], 'selfCollide')
            collision.text = 'false'
        originals.extend([(first['mass'], first['xyz'][0]), (last['mass'], last['xyz'][0])])
        side_data.extend((new_mass, item['xyz'][0]) for item in data)
    if len(parents) != 1:
        raise ValueError('Expected common chassis parent')
    chassis = robot.find(f"link[@name='{next(iter(parents))}']")
    delta = sum(m*x*x for m, x in originals)-sum(m*x*x for m, x in side_data)
    if abs(sum(m*x for m, x in originals)-sum(m*x for m, x in side_data)) > 1e-12:
        raise ValueError('Contact redistribution changed the center of mass')
    inertia = chassis.find('inertial/inertia')
    for key in ('iyy', 'izz'):
        inertia.set(key, str(float(inertia.get(key))+delta))
    ET.SubElement(control.find('hardware'), 'param', name=COUNT_PARAMETER).text = str(count)
    result = ET.tostring(robot, encoding='unicode')
    contact_groups(result)
    return result
