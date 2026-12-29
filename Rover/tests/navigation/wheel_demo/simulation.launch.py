"""Use the qualified loopback clock process without changing the view launch."""
import importlib.util
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('wheel_sim', ROOT/'launch/simulation/view_rover_launch.py')
sim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim)
original = sim.Node


def node(**kwargs):
    if kwargs.get('name') == 'rover_clock_bridge':
        prefix = ROOT/'artifacts/navigation/d-clock-delivery-20261224T045251393916Z/bridge-v2-install/ros_gz_bridge'
        kwargs.pop('package')
        kwargs['executable'] = str(prefix/'lib/ros_gz_bridge/parameter_bridge')
        kwargs['prefix'] = '/usr/bin/taskset -c 2'
        kwargs['additional_env'] = dict(
            LD_LIBRARY_PATH=str(prefix/'lib')+os.pathsep+os.environ['LD_LIBRARY_PATH'],
            ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
            FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT/'tests/navigation/fixtures/clock_loopback_udp.xml'),
            RMW_FASTRTPS_USE_QOS_FROM_XML='0', RMW_FASTRTPS_PUBLICATION_MODE='SYNCHRONOUS')
    return original(**kwargs)


# Keep joint transforms on their own test topic. Only the drive can
# publish /tf. No sensor frames are needed by the flat-map fixture.
description_publisher = sim.DescriptionPublisher


def description(**kwargs):
    return description_publisher(remappings=[('/tf', '/wheel_demo/joint_tf')], **kwargs)


sim.DescriptionPublisher = description
sim.Node = node
generate_launch_description = sim.generate_launch_description
