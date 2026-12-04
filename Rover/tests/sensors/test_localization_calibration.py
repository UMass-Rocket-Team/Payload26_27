"""Check Point-LIO extrinsics against expanded rover Xacro geometry."""

from importlib.util import module_from_spec, spec_from_file_location
from math import pi
from pathlib import Path

import pytest
import xacro


ROVER = Path(__file__).resolve().parents[2]


def load_launch_module(path):
    spec = spec_from_file_location(path.stem, path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


view = load_launch_module(ROVER / "launch/simulation/view_rover_launch.py")
calibration = load_launch_module(ROVER / "launch/localization/calibration.py")


def expand_model(**overrides):
    sensors = ROVER / "config/sensors"
    mappings = view.lidar_mount_mappings(sensors / "lidar.yaml", "true")
    mappings.update(view.imu_sensor_mappings(sensors / "imu.yaml", "true"))
    mappings.update({key: str(value) for key, value in overrides.items()})
    return xacro.process_file(str(ROVER / "models/test_diff_drive_xacro.urdf"), mappings=mappings).toxml()


def test_stock_model_includes_stand_and_sensor_center():
    params = calibration.point_lio_extrinsic_parameters(expand_model())
    assert params["mapping.extrinsic_est_en"] is False
    assert params["mapping.extrinsic_T"] == pytest.approx([0.075, 0, 0.0575])
    assert params["mapping.extrinsic_R"] == pytest.approx([1, 0, 0, 0, 1, 0, 0, 0, 1])


def test_rotated_mounts_express_lidar_basis_and_origin_in_imu_frame():
    description = expand_model(imu_mount_x_m=0.010, imu_mount_y_m=-0.020,
                               imu_mount_z_m=0.030, imu_mount_yaw_rad=pi / 2,
                               lidar_mount_pitch_rad=pi / 2)
    params = calibration.point_lio_extrinsic_parameters(description)
    assert params["mapping.extrinsic_T"] == pytest.approx([0.020, -0.065, 0.0275])
    # LiDAR +X points along IMU -Z, +Y along +X, and +Z along -Y.
    assert params["mapping.extrinsic_R"] == pytest.approx([0, 1, 0, 0, 0, -1, -1, 0, 0])


def test_sensor_link_requires_a_fixed_chain():
    description = expand_model(imu_enabled="false")
    with pytest.raises(ValueError, match="fixed joint chain from base_link to imu_link"):
        calibration.point_lio_extrinsic_parameters(description)


def test_body_transform_uses_same_full_rotated_translated_model():
    description = expand_model(imu_mount_x_m=.1, imu_mount_y_m=-.2,
                               imu_mount_z_m=.3, imu_mount_yaw_rad=pi/2)
    params = calibration.body_odometry_parameters(description)
    assert params["imu_to_base_translation"] == pytest.approx([.2, .1, -.3])
    assert params["imu_to_base_rotation"] == pytest.approx([0, 1, 0, -1, 0, 0, 0, 0, 1])
