"""Controls for replay boundaries: original order, payload and sensor TF chains."""
from types import SimpleNamespace as NS

import pytest

from localization_bag import input_sequence
from verify_localization_replay import sensor_mount_edges, verify_native_receipts


def row(i, topic, ns):
    return (i, topic, 0, b"original", NS(header=NS(stamp=NS(sec=0, nanosec=ns))))


def test_interleaving_uses_acquisition_time_and_imu_before_cloud_tie():
    rows = [row(1, "/lidar/points", 20), row(2, "/imu/data", 10), row(3, "/imu/data", 20)]
    assert [r[0] for r in input_sequence(rows)] == [2, 3, 1]


@pytest.mark.parametrize("stamps", [(10, 10), (20, 10), (0, 10)])
def test_invalid_original_stream_cannot_be_hidden_by_sorting(stamps):
    rows = [row(1, "/imu/data", stamps[0]), row(2, "/imu/data", stamps[1]), row(3, "/lidar/points", 20)]
    with pytest.raises(AssertionError):
        input_sequence(rows)


def test_missing_sensor_is_rejected():
    with pytest.raises(AssertionError):
        input_sequence([row(1, "/imu/data", 10)])


def test_static_mount_follows_intermediate_fixed_link_and_excludes_body_edge():
    description = '''<robot name="test">
      <joint name="imu" type="fixed"><parent link="base_link"/><child link="imu_link"/></joint>
      <joint name="stand" type="fixed"><parent link="base_link"/><child link="stand"/>
        <origin xyz="1 2 3" rpy="0.1 0.2 0.3"/></joint>
      <joint name="lidar" type="fixed"><parent link="stand"/><child link="lidar_link"/></joint>
      <joint name="body" type="floating"><parent link="odom"/><child link="base_link"/></joint>
    </robot>'''
    edges = sensor_mount_edges(description)
    assert set(edges) == {("base_link", "imu_link"), ("base_link", "stand"), ("stand", "lidar_link")}
    assert edges[("base_link", "stand")][0] == [1, 2, 3]
    with pytest.raises(AssertionError):
        sensor_mount_edges(description.replace('name="stand" type="fixed"', 'name="stand" type="continuous"'))


def test_point_bytes_and_imu_covariance_are_part_of_sensor_identity():
    pytest.importorskip("sensor_msgs")
    from sensor_msgs.msg import Imu, PointCloud2
    from localization_bag import sensor_digest
    message = Imu()
    digest = sensor_digest(message)
    message.angular_velocity_covariance[0] = 1
    assert sensor_digest(message) != digest
    cloud = PointCloud2()
    cloud.data = [1, 2, 3, 4]
    digest = sensor_digest(cloud)
    cloud.data[2] = 5
    assert sensor_digest(cloud) != digest
    digest = sensor_digest(cloud)
    cloud.header.stamp.nanosec = 1
    assert sensor_digest(cloud) != digest


@pytest.mark.parametrize("bad", ["missing", "lost", "duplicate", "reject", "last_stamp"])
def test_native_callback_gate_rejects_incomplete_or_rejected_delivery(bad):
    log = "G4_COUNTERS 2 10 2.000000000 2.010000000\n"
    expected = {"/imu/data": 10, "/lidar/points": 2}
    final = {"/imu/data": 2.01, "/lidar/points": 2.0}
    assert verify_native_receipts(log, expected, final)[0] == expected
    if bad == "missing":
        log = "no native evidence"
    elif bad == "lost":
        log = log.replace("2 10", "2 9")
    elif bad == "duplicate":
        log += log
    elif bad == "reject":
        log += "lidar loop back, dropping scan\n"
    else:
        final["/imu/data"] = 2.02
    with pytest.raises(AssertionError):
        verify_native_receipts(log, expected, final)
