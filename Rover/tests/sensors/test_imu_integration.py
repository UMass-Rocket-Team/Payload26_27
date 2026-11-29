"""IMU simulation configuration, model, bridge, and readiness contracts."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from sensor_msgs.msg import Imu

ROVER = Path(__file__).resolve().parents[2]
LAUNCH_SPEC = importlib.util.spec_from_file_location(
    "view_rover_launch", ROVER / "launch/simulation/view_rover_launch.py"
)
launch = importlib.util.module_from_spec(LAUNCH_SPEC)
LAUNCH_SPEC.loader.exec_module(launch)
WORLD_SPEC = importlib.util.spec_from_file_location(
    "sensor_world", ROVER / "launch/simulation/lidar_world.py"
)
world_module = importlib.util.module_from_spec(WORLD_SPEC)
WORLD_SPEC.loader.exec_module(world_module)
IMU_CONFIG = ROVER / "config/sensors/imu.yaml"
LIDAR_CONFIG = ROVER / "config/sensors/lidar.yaml"
MODEL = ROVER / "models/test_diff_drive_xacro.urdf"


def expand(imu_config=IMU_CONFIG, imu_enabled="config"):
    mappings = {
        **launch.lidar_mount_mappings(LIDAR_CONFIG),
        **launch.imu_sensor_mappings(imu_config, imu_enabled),
    }
    return ET.fromstring(xacro.process_file(str(MODEL), mappings=mappings).toxml())


def changed_imu_config(tmp_path, section, key, value):
    config = yaml.safe_load(IMU_CONFIG.read_text())
    config[section][key] = value
    path = tmp_path / "imu.yaml"
    path.write_text(yaml.safe_dump(config))
    return path


def test_bridge_contract():
    entry, = yaml.safe_load((ROVER / "config/sensors/imu_bridge.yaml").read_text())
    assert entry == {
        "ros_topic_name": "/imu/data",
        "gz_topic_name": "/imu/data",
        "ros_type_name": "sensor_msgs/msg/Imu",
        "gz_type_name": "gz.msgs.IMU",
        "direction": "GZ_TO_ROS",
        "qos_profile": "SENSOR_DATA",
        "publisher_queue": 5,
        "subscriber_queue": 5,
    }


def test_sensor_is_disabled_by_default_and_can_be_enabled():
    assert expand().find("link[@name='imu_link']") is None
    robot = expand(imu_enabled="true")
    assert robot.find("link[@name='imu_link']") is not None
    assert robot.find("gazebo[@reference='imu_link']/sensor") is not None


def test_mount_sensor_topic_frame_and_rate():
    robot = expand(imu_enabled="true")
    joint = robot.find("joint[@name='imu_joint']")
    assert joint.attrib["type"] == "fixed"
    assert joint.find("parent").attrib["link"] == "base_link"
    assert joint.find("child").attrib["link"] == "imu_link"
    assert joint.find("origin").attrib["xyz"] == "0.0 0.0 0.0"
    assert joint.find("origin").attrib["rpy"] == "0.0 0.0 0.0"
    sensor = robot.find("gazebo[@reference='imu_link']/sensor")
    assert sensor.attrib["type"] == "imu"
    assert sensor.find("always_on").text == "true"
    assert float(sensor.find("update_rate").text) == 100.0
    assert sensor.find("topic").text == "/imu/data"
    assert sensor.find("gz_frame_id").text == "imu_link"
    assert sensor.find("imu") is None


def test_config_changes_mount_rate_and_noise(tmp_path):
    config = yaml.safe_load(IMU_CONFIG.read_text())
    config["mount"].update(x_m=0.01, y_m=-0.02, z_m=0.03, yaw_rad=0.25)
    config["sensor"].update(
        update_rate_hz=50.0,
        angular_velocity_noise_stddev_rad_s=0.01,
        linear_acceleration_noise_stddev_m_s2=0.1,
    )
    path = tmp_path / "imu.yaml"
    path.write_text(yaml.safe_dump(config))
    robot = expand(path, "true")
    origin = robot.find("joint[@name='imu_joint']/origin")
    assert origin.attrib["xyz"] == "0.01 -0.02 0.03"
    assert origin.attrib["rpy"] == "0.0 0.0 0.25"
    sensor = robot.find("gazebo[@reference='imu_link']/sensor")
    assert float(sensor.find("update_rate").text) == 50.0
    assert float(sensor.find("imu/angular_velocity/x/noise/stddev").text) == 0.01
    assert float(sensor.find("imu/linear_acceleration/z/noise/stddev").text) == 0.1


@pytest.mark.parametrize(("section", "key", "value"), [
    ("mount", "x_m", float("nan")),
    ("mount", "roll_rad", float("inf")),
    ("sensor", "update_rate_hz", 0),
    ("sensor", "angular_velocity_noise_stddev_rad_s", -0.1),
    ("sensor", "linear_acceleration_noise_stddev_m_s2", True),
])
def test_invalid_imu_values_are_rejected(tmp_path, section, key, value):
    with pytest.raises(ValueError):
        launch.imu_sensor_mappings(changed_imu_config(tmp_path, section, key, value), "true")


@pytest.mark.parametrize("change", ["enabled", "unknown", "missing"])
def test_invalid_imu_configuration_structure_is_rejected(tmp_path, change):
    config = yaml.safe_load(IMU_CONFIG.read_text())
    if change == "enabled":
        config["enabled"] = "false"
    elif change == "unknown":
        config["sensor"]["bias"] = 0.1
    else:
        del config["mount"]["yaw_rad"]
    path = tmp_path / "imu.yaml"
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        launch.imu_sensor_mappings(path)


def test_sensor_world_adds_only_requested_systems(tmp_path):
    source = ROVER / "worlds/rover_flat.sdf"
    original = source.read_bytes()
    imu_world = tmp_path / "imu.sdf"
    world_module.write_sensor_world(source, imu_world, imu_enabled=True)
    root = ET.parse(imu_world).getroot().find("world")
    assert len(root.findall("plugin[@name='gz::sim::systems::Imu']")) == 1
    assert not root.findall("plugin[@name='gz::sim::systems::Sensors']")
    both_world = tmp_path / "both.sdf"
    world_module.write_sensor_world(
        source, both_world, lidar_enabled=True, imu_enabled=True,
    )
    root = ET.parse(both_world).getroot()
    assert len(root.findall(".//plugin[@name='gz::sim::systems::Imu']")) == 1
    assert len(root.findall(".//plugin[@name='gz::sim::systems::Sensors']")) == 1
    assert source.read_bytes() == original
    with pytest.raises(ValueError):
        world_module.write_sensor_world(source, source, imu_enabled=True)
    with pytest.raises(ValueError):
        world_module.write_sensor_world(source, tmp_path / "none.sdf")


def test_readiness_rejects_bad_imu_data():
    check_spec = importlib.util.spec_from_file_location(
        "check_imu", ROVER / "scripts/checks/check_imu.py"
    )
    check = importlib.util.module_from_spec(check_spec)
    check_spec.loader.exec_module(check)
    message = Imu()
    message.header.frame_id = "imu_link"
    message.orientation.w = 1.0
    assert check.imu_error(message) is None
    message.header.frame_id = "base_link"
    assert "frame" in check.imu_error(message)
    message.header.frame_id = "imu_link"
    message.angular_velocity.x = float("nan")
    assert "non-finite" in check.imu_error(message)
