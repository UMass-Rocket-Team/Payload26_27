#!/usr/bin/env python3
"""Offline inertial diagnostic using Gazebo sensor attitude, not estimator output."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation, Slerp


def compare(folder):
    read = lambda name: json.loads((folder/name).read_text())
    m = read('measurements.json'); lo, hi = [m['window'][k] for k in ['start_sim_ns','end_sim_ns']]
    samples = np.asarray(read('imu-samples.json'))
    samples = samples[(samples[:,0] >= lo)&(samples[:,0] <= hi)]
    stamps = samples[:,0].astype(np.int64); t = stamps/1e9
    expected = np.arange(((lo+9_999_999)//10_000_000)*10_000_000, hi+1, 10_000_000, dtype=np.int64)
    if len(np.setdiff1d(expected, stamps)) or np.any(np.diff(stamps) != 10_000_000):
        raise ValueError('Diagnostic requires complete unmodified acquisition; missing samples are not filled')
    native = np.asarray(sorted({r[0]:r for r in read('native-scene-poses.json')}.values(),key=lambda r:r[0]))
    nt = native[:,0]/1e9
    assert nt[0] <= t[0] and nt[-1] >= t[-1]
    position = np.column_stack([np.interp(t,nt,native[:,i]) for i in [1,2,3]])
    published_attitude = Rotation.from_quat(samples[:,4:8])
    interpolated_attitude = Slerp(nt,Rotation.from_quat(native[:,4:8]))(t)
    acceleration = published_attitude.apply(samples[:,1:4])+[0,0,-9.8]
    velocity = cumulative_trapezoid(acceleration,t,axis=0,initial=0)
    displacement = cumulative_trapezoid(velocity,t,axis=0,initial=0)
    xy_error = np.linalg.norm((displacement-(position-position[0]))[:,:2],axis=1)
    initial = abs(nt-t[0]) <= .15
    initial_velocity = np.polyfit(nt[initial]-t[0], native[initial,1:4],1)[0]
    yaw = np.unwrap(published_attitude.as_euler('xyz')[:,2])
    gyro_yaw = cumulative_trapezoid(samples[:,10],t,initial=0)
    result = dict(imu_samples=len(t),duration_s=float(t[-1]-t[0]),
        peak_xy_error_m=float(xy_error.max()),end_xy_error_m=float(xy_error[-1]),
        native_initial_velocity_xyz_m_s=initial_velocity.tolist(),
        gyro_integral_native_yaw_max_error_rad=float(np.max(abs(gyro_yaw-(yaw-yaw[0])))),
        sensor_vs_interpolated_native_attitude_max_difference_deg=float(np.degrees(
            (published_attitude.inv()*interpolated_attitude).magnitude()).max()),
        assumption='Zero initial velocity during the script initial stationary hold; compare native pose slope explicitly.',
        method='Rotate recorded specific force with Gazebo-published sensor attitude, add world gravity, integrate twice at original acquisition stamps. Native pose is offline comparison only.',
        limitation='Uses true simulated attitude, not Point-LIO attitude. Not estimator replay, an integration-count proof or a runtime correction.',
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (folder/'inertial-motion-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__ == '__main__':
    p=argparse.ArgumentParser();p.add_argument('folders',nargs='+',type=Path);a=p.parse_args()
    for folder in a.folders:print(json.dumps(dict(folder=str(folder),**compare(folder.resolve())),indent=2))
