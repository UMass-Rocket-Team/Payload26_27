"""LiDAR acquisition configuration and malformed-cloud regression checks."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

ROVER = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("lidar_world", ROVER / "launch/simulation/lidar_world.py")
world_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(world_module)


def test_bridge_contract():
    entry, = yaml.safe_load((ROVER / "config/sensors/lidar_bridge.yaml").read_text())
    assert entry['ros_topic_name'] == '/lidar/points'
    assert entry['gz_topic_name'] == '/lidar/scan/points'
    assert entry['ros_type_name'] == 'sensor_msgs/msg/PointCloud2'
    assert entry['gz_type_name'] == 'gz.msgs.PointCloudPacked'
    assert entry['direction'] == 'GZ_TO_ROS'
    assert entry['qos_profile'] == 'SENSOR_DATA'
    assert entry['publisher_queue'] == 5
    assert 'frame_id' not in entry


def test_world_preserves_original_and_has_one_sensor_system(tmp_path):
    source = ROVER / 'worlds/rover_flat.sdf'
    before = source.read_bytes()
    output = tmp_path / 'lidar.sdf'
    world_module.write_lidar_world(source,output)
    result = ET.parse(output).getroot().find('world')
    sensors = result.findall("plugin[@name='gz::sim::systems::Sensors']")
    assert len(sensors) == 1
    assert sensors[0].find('render_engine').text == 'ogre2'
    result.remove(sensors[0])
    def normalize(e):
        return e.tag, sorted(e.attrib.items()), (e.text or '').strip(), [normalize(c) for c in e]
    assert normalize(result) == normalize(ET.parse(source).getroot().find('world'))
    assert source.read_bytes() == before
    second = tmp_path / 'second.sdf'
    world_module.write_lidar_world(output,second)
    assert len(ET.parse(second).findall(".//plugin[@name='gz::sim::systems::Sensors']")) == 1
    with pytest.raises(ValueError):
        world_module.write_lidar_world(source, source)
    assert source.read_bytes() == before


@pytest.mark.parametrize('noise',[0.,.01])
def test_sensor_macro_contract(tmp_path,noise):
    # Fixture inputs exercise propagation, not approved production defaults.
    path = tmp_path/'sensor.xacro'
    path.write_text(f'''<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{ROVER / 'models/sensors/lidar_sensor.xacro'}"/>
      <xacro:lidar_sensor horizontal_samples="64" horizontal_min="-3.0" horizontal_max="3.0"
        vertical_samples="8" vertical_min="-0.5" vertical_max="0.5"
        range_min="0.1" range_max="12.0" update_rate="7.0" noise_stddev="{noise}"/>
    </robot>''')
    root = ET.fromstring(xacro.process_file(str(path)).toxml())
    gazebo = root.find('gazebo')
    assert gazebo.attrib['reference'] == 'lidar_link'
    sensor = gazebo.find('sensor')
    assert sensor.attrib['type'] == 'gpu_lidar'
    assert sensor.find('gz_frame_id').text == 'lidar_link'
    assert sensor.find('topic').text == '/lidar/scan'
    assert float(sensor.find('update_rate').text) == 7.0
    assert int(sensor.find('lidar/scan/vertical/samples').text) == 8
    assert float(sensor.find('lidar/range/max').text) == 12.0
    n = sensor.find('lidar/noise')
    if noise:
        assert float(n.find('stddev').text) == noise
    else:
        assert n is None


@pytest.mark.parametrize('key,value', [
    ('horizontal_samples', 1), ('vertical_samples', 2.5),
    ('horizontal_min_rad', 4), ('vertical_max_rad', 2),
    ('range_min_m', 0), ('range_max_m', .01),
    ('update_rate_hz', 0), ('noise_stddev_m', -1),
])
def test_invalid_scan_configuration(tmp_path, key, value):
    from test_lidar_mount import changed_config, launch
    with pytest.raises(ValueError):
        launch.lidar_mount_mappings(changed_config(tmp_path, 'scan', key, value), 'true')


def test_central_scan_configuration_propagates(tmp_path):
    from test_lidar_mount import CONFIG, expand
    config = yaml.safe_load(CONFIG.read_text())
    config['scan'].update(horizontal_samples=64, vertical_samples=8,
                          range_max_m=12., update_rate_hz=7., noise_stddev_m=.01)
    path = tmp_path / 'lidar.yaml'
    path.write_text(yaml.safe_dump(config))
    sensor = expand(path, 'true').find("gazebo[@reference='lidar_link']/sensor")
    assert int(sensor.find('lidar/scan/horizontal/samples').text) == 64
    assert int(sensor.find('lidar/scan/vertical/samples').text) == 8
    assert float(sensor.find('lidar/range/max').text) == 12.
    assert float(sensor.find('update_rate').text) == 7.
    assert float(sensor.find('lidar/noise/stddev').text) == .01


def test_readiness_rejects_bad_clouds():
    import struct
    from sensor_msgs.msg import PointCloud2, PointField
    spec = importlib.util.spec_from_file_location('check_lidar', ROVER / 'scripts/checks/check_lidar.py')
    check = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(check)
    cloud = PointCloud2(height=2, width=1, point_step=12, row_step=12)
    cloud.header.frame_id = 'lidar_link'
    cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z'))]
    cloud.data = struct.pack('<ffffff', 1, 2, 3, float('inf'), 0, 0)
    assert check.cloud_error(cloud) is None  # Invalid returns are allowed and retained.
    cloud.header.frame_id = 'base_link'
    assert 'frame' in check.cloud_error(cloud)
    cloud.header.frame_id = 'lidar_link'
    cloud.data = b''
    assert 'payload' in check.cloud_error(cloud)
    cloud.data = struct.pack('<ffffff', *([float('inf')]*6))
    assert 'no finite' in check.cloud_error(cloud)
    cloud.fields[2].offset = 12
    assert 'stride' in check.cloud_error(cloud)
