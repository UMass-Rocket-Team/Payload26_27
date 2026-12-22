#!/usr/bin/env python3
"""Offline floor-ray audit, including Ogre2's nearest cubemap pixel model.

The pixel model diagnoses the simulator; it never corrects runtime points.
Mapping follows gz-rendering 8.3.0 Ogre2GpuRays::SampleCubemap.
Source: https://github.com/gazebosim/gz-rendering/blob/gz-rendering8_8.3.0/ogre2/src/Ogre2GpuRays.cc
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

from verify_ground_tilt_sim import xyz


def pixel_directions(directions, size):
    # Ogre's standard cubemap axes from x-forward/y-left/z-up sensor axes.
    d = directions[:, [1, 2, 0]]*[-1, 1, 1]
    a = np.abs(d)
    result = np.empty_like(d)
    for axis in (2, 1, 0):
        selected = (a[:,2] >= a[:,0]) & (a[:,2] >= a[:,1]) if axis == 2 else (
            (a[:,1] >= a[:,0]) & (a[:,1] > a[:,2]) if axis == 1 else
            (a[:,0] > a[:,1]) & (a[:,0] > a[:,2]))
        v = d[selected]; positive = v[:,axis] >= 0
        if axis == 2: uv = np.column_stack((np.where(positive,v[:,0],-v[:,0]),-v[:,1]))
        elif axis == 1: uv = np.column_stack((v[:,0],np.where(positive,v[:,2],-v[:,2])))
        else: uv = np.column_stack((np.where(positive,-v[:,2],v[:,2]),-v[:,1]))
        uv = (uv/(2*np.abs(v[:,axis,None]))+.5).astype(np.float32)
        q = (np.clip(np.floor(uv*size),0,size-1)+.5)*2/size-1
        if axis == 2: sampled = np.column_stack((np.where(positive,q[:,0],-q[:,0]),-q[:,1],np.where(positive,1.,-1.)))
        elif axis == 1: sampled = np.column_stack((q[:,0],np.where(positive,1.,-1.),np.where(positive,q[:,1],-q[:,1])))
        else: sampled = np.column_stack((np.where(positive,1.,-1.),-q[:,1],np.where(positive,-q[:,0],q[:,0])))
        result[selected] = sampled
    result = result[:,[2,0,1]]*[1,-1,1]
    return result/np.linalg.norm(result,axis=1)[:,None]


def audit(folder, body_radius_max=None):
    measured = json.loads((folder/'measurements.json').read_text())
    metadata = json.loads((folder/'observations.json').read_text())
    report = {}
    for name, case in measured['cases'].items():
        cloud = PointCloudPacked.FromString((folder/(name+'-4.pb')).read_bytes())
        points = xyz(cloud)
        ranges = np.linalg.norm(points,axis=1)
        select = np.isfinite(points).all(axis=1) & (ranges>.3) & (ranges<10)
        points, ranges = points[select], ranges[select]
        pose = case['pose']; config = metadata['cases'][name]
        body = points @ np.array(config['rotation']).reshape(3,3).T+config['translation']
        body_radius = np.linalg.norm(body[:,:2],axis=1)
        if body_radius_max is not None:
            near = body_radius<=body_radius_max
            body, body_radius = body[near], body_radius[near]
            points, ranges = points[near], ranges[near]
        if not len(points): raise ValueError(f'No floor samples in requested band for {name}')
        directions = points/ranges[:,None]
        body_rotation = Rotation.from_quat(pose[4:]).as_matrix()
        sensor_rotation = body_rotation @ np.array(config['rotation']).reshape(3,3)
        sensor_position = body_rotation @ config['translation']+pose[1:4]
        hs, vs = int(cloud.width/4), cloud.height  # This fixture spans 360 x 90 degrees.
        size = max(128,min(1024,2**int(np.ceil(np.log2(max(hs,vs))))))
        sampled = pixel_directions(directions,size)
        vertical = sampled @ sensor_rotation[2,:]
        predicted = -sensor_position[2]/vertical
        residual = points @ sensor_rotation[2,:]+sensor_position[2]
        error = ranges-predicted
        floor_model_error = error*(directions @ sensor_rotation[2,:])
        supported = (vertical<0) & (predicted<20) & (predicted>.05)
        summary = dict(points=len(points), cubemap_size=size,
            body_radius_m=[float(body_radius.min()),float(body_radius.max())],
            nominal_plane_error_mm=dict(p95=float(np.percentile(abs(body[:,2]+config['height']),95)*1000),
                                       max=float(abs(body[:,2]+config['height']).max()*1000)),
            raw_floor_error_mm=dict(p95=float(np.percentile(abs(residual),95)*1000),max=float(abs(residual).max()*1000)),
            pixel_model_supported=int(supported.sum()),
            pixel_floor_error_mm=dict(p95=float(np.percentile(abs(floor_model_error[supported]),95)*1000),
                                      max=float(abs(floor_model_error[supported]).max()*1000)),
            pixel_range_error_mm=dict(median=float(np.median(abs(error[supported]))*1000),
                                     p95=float(np.percentile(abs(error[supported]),95)*1000),
                                     max=float(abs(error[supported]).max()*1000)))
        report[name] = summary
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--body-radius-max', type=float, help='Diagnostic horizontal radius from base_link, meters')
    args = parser.parse_args()
    if args.body_radius_max is not None and (not np.isfinite(args.body_radius_max) or args.body_radius_max<=0):
        parser.error('--body-radius-max must be finite and positive')
    result = json.dumps(audit(args.folder,args.body_radius_max),indent=2)+'\n'
    if args.output: args.output.write_text(result)
    print(result)
