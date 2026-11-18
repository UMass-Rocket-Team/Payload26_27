"""Prepare an opt-in sensor world without editing the checked-in flat world."""
from pathlib import Path
import xml.etree.ElementTree as ET


def write_lidar_world(source, destination):
    """Add the approved Ogre2 Sensors system to a caller-owned temporary file."""
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("LiDAR requires an SDF world")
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
    if Path(source).resolve() == Path(destination).resolve():
        raise ValueError("LiDAR world output must not replace its source")
    tree.write(destination, encoding="unicode", xml_declaration=True)
