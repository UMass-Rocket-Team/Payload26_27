"""Conservative XY hull of A's authoritative primitives, including wheel sweep."""
import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def _module(path, name):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def footprint(description):
    here=Path(__file__).resolve().parent
    geometry=_module(here/'model_geometry.py','footprint_primitives').geometry_parameters(description)
    calibration=_module(here.parent/'localization/calibration.py','footprint_transforms')
    robot=ET.fromstring(description)
    joints={j.find('child').get('link'):j for j in robot.findall('joint')}
    moving={name:j for name,j in joints.items() if j.get('type')=='continuous'}
    # Use the shared transform convention at zero angle, then enclose each
    # moving primitive's entire axis sweep instead of assuming zero-angle bounds.
    fixed=ET.fromstring(description)
    for j in fixed.findall('joint'):
        if j.get('type')=='continuous': j.set('type','fixed')
    fixed_joints={j.find('child').get('link'):j for j in fixed.findall('joint')}
    transform=lambda frame:calibration._base_to_sensor(fixed_joints,frame)
    corners=[]
    for key in geometry['geometry.ids']:
        item=lambda field:geometry[f'geometry.{key}.{field}']
        frame=item('frame'); base=transform(frame)
        rotation=base[:3,:3]@np.array(item('rotation')).reshape(3,3)
        center=base[:3,:3]@item('translation')+base[:3,3]
        shape=item('shape'); dims=item('dimensions')
        def support(direction):
            local=direction@rotation
            if shape=='box': return np.abs(local)@(np.array(dims)/2)
            if shape=='sphere': return dims[0]*np.linalg.norm(local,axis=-1)
            return dims[0]*np.linalg.norm(local[...,:2],axis=-1)+dims[1]/2*np.abs(local[...,2])
        chain=[]; current=frame
        while current!='base_link':
            if current in moving: chain.append(current)
            current=joints[current].find('parent').get('link')
        if len(chain)>1: raise ValueError('Footprint needs a validated multi-joint sweep')
        if chain:
            child=chain[0]; joint=moving[child]; pose=transform(child)
            axis=np.array([float(v) for v in joint.find('axis').get('xyz').split()])
            if axis.shape!=(3,) or not np.isfinite(axis).all() or np.linalg.norm(axis)<1e-9:
                raise ValueError('Invalid wheel sweep axis')
            axis=pose[:3,:3]@(axis/np.linalg.norm(axis)); pivot=pose[:3,3]
            offset=center-pivot; axial=float(offset@axis)
            axial_extent=float(support(axis))
            if shape=='cylinder' and abs(float(axis@rotation[:,2]))>1-1e-9: radial_extent=dims[0]
            elif shape=='sphere': radial_extent=dims[0]
            elif shape=='box': radial_extent=np.linalg.norm(np.array(dims)/2)
            else: radial_extent=math.hypot(dims[0],dims[1]/2)
            radius=np.linalg.norm(offset-axial*axis)+radial_extent
            center=pivot+axial*axis
            extent=radius*np.sqrt(np.maximum(0,1-axis*axis))+axial_extent*np.abs(axis)
        else: extent=support(np.eye(3))
        low,high=center-extent,center+extent
        corners.extend((float(x),float(y)) for x in (low[0],high[0]) for y in (low[1],high[1]))
    points=sorted(set(corners))
    def cross(a,b,c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def half(points):
        result=[]
        for point in points:
            while len(result)>1 and cross(result[-2],result[-1],point)<=0: result.pop()
            result.append(point)
        return result
    result=half(points)[:-1]+half(list(reversed(points)))[:-1]
    if len(result)<3 or not np.isfinite(result).all(): raise ValueError('Invalid footprint hull')
    return [list(p) for p in result]
