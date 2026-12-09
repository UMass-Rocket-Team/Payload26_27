"""Prepare an opt-in sensor world without editing the checked-in flat world."""
from pathlib import Path
import xml.etree.ElementTree as ET


def write_sensor_world(source, destination, *, lidar_enabled=False, imu_enabled=False):
    """Add enabled Gazebo sensor systems to a caller-owned temporary world."""
    if Path(source).resolve() == Path(destination).resolve():
        raise ValueError("Sensor world output must not replace its source")
    if not lidar_enabled and not imu_enabled:
        raise ValueError("At least one sensor system must be enabled")
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("Sensors require an SDF world")
    if lidar_enabled:
        systems = world.findall("plugin[@name='gz::sim::systems::Sensors']")
        if len(systems) > 1:
            raise ValueError("World has multiple Sensors systems")
        system = systems[0] if systems else ET.SubElement(
            world, "plugin", filename="gz-sim-sensors-system",
            name="gz::sim::systems::Sensors",
        )
        engine = system.find("render_engine")
        if engine is None:
            engine = ET.SubElement(system, "render_engine")
        engine.text = "ogre2"
    if imu_enabled:
        systems = world.findall("plugin[@name='gz::sim::systems::Imu']")
        if len(systems) > 1:
            raise ValueError("World has multiple IMU systems")
        if not systems:
            ET.SubElement(
                world, "plugin", filename="gz-sim-imu-system",
                name="gz::sim::systems::Imu",
            )
    tree.write(destination, encoding="unicode", xml_declaration=True)


def write_lidar_world(source, destination):
    """Add the approved Ogre2 Sensors system to a caller-owned temporary file."""
    write_sensor_world(source, destination, lidar_enabled=True)
