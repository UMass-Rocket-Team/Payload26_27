"""Deterministic, test-only G2 scenes and existing C&C motion scripts."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

SCENARIOS = ("smoke", "stationary", "maneuvers", "square", "long_straight")
SCENES = ("rich", "sparse", "featureless")


def motion_steps(scenario):
    if scenario == "smoke":
        values = [(0, 0, 3), (.15, 0, 4), (0, 0, 2), (0, .4, 3), (0, 0, 3)]
    elif scenario == "stationary":
        values = [(0, 0, 8)]
    elif scenario == "long_straight":
        values = [(0, 0, 3), (.15, 0, 900), (0, 0, 3)]
    elif scenario == "maneuvers":
        values = [(0, 0, 3), (.15, 0, 4), (0, 0, 2), (-.15, 0, 4),
                  (0, 0, 2), (0, .4, 3), (0, 0, 2), (0, -.4, 3),
                  (0, 0, 2), (.10, .3, 4), (0, 0, 3)]
    elif scenario == "square":
        # Nominal square REQUESTS, not a claim that time-based driving closes.
        # No geometry/slip tuning is inferred from prior measured turn errors.
        values = [(0, 0, 3)]
        for _ in range(4):
            values += [(.15, 0, 4), (0, 0, 1.5),
                       (0, .4, (math.pi/2)/.4), (0, 0, 1.5)]
        values += [(0, 0, 3)]
    else:
        raise ValueError("unknown motion scenario: "+scenario)
    return [dict(linear_mps=v, angular_radps=w, duration_sec=d) for v, w, d in values]


def write_scene(path, *, run_root, scene):
    """Modify only this run's launch-owned sensor world; never source worlds."""
    path, root = Path(path).resolve(), Path(run_root).resolve()
    if scene not in SCENES:
        raise ValueError("unknown scene: "+scene)
    if (not path.is_relative_to(root/"tmp") or path.name != "rover_flat.sdf"
            or not path.parent.name.startswith("rover-sensors-")):
        raise ValueError("scene output must be a launch-owned temporary sensor world")
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    if world is None or world.get("name") != "rover_flat":
        raise ValueError("expected rover_flat world")
    if [m.get("name") for m in world.findall("model")] != ["ground_plane"]:
        raise ValueError("scene must start from the unmodified flat-world fixture")
    # Equal floor extent keeps its edge out of the local 20 m sensor view.
    for size in world.findall("./model[@name='ground_plane']/link/*/geometry/plane/size"):
        size.text = "600 100"

    def box(name, xyz_yaw, dimensions):
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        x, y, z, angle = xyz_yaw
        ET.SubElement(model, "pose").text = f"{x} {y} {z} 0 0 {angle}"
        link = ET.SubElement(model, "link", name="landmark")
        for kind in ("visual", "collision"):
            shape = ET.SubElement(ET.SubElement(ET.SubElement(link, kind, name=kind), "geometry"), "box")
            ET.SubElement(shape, "size").text = " ".join(str(v) for v in dimensions)

    if scene == "rich":
        # Same landmark dimensions/poses as the retained D2/G1 corridor.
        for i, x in enumerate(range(-10, 151, 5)):
            for side in (-1, 1):
                box(f"g2_panel_{i}_{side}",
                    (x, side*(2.6+(i % 3)*.45), .7+(i % 2)*.15, side*(.2+(i % 4)*.15)),
                    (.25+(i % 3)*.10, 1.5+(i % 2)*.7, 1.4+(i % 2)*.3))
        for side in (-1, 1):
            box(f"g2_side_wall_{side}", (70, side*4.5, 1, 0), (180, .15, 2))
    elif scene == "sparse":
        for i, (x, y, angle) in enumerate([(4, 3, .3), (9, -4, -.5), (-6, -5, .7), (-8, 5, -.2)]):
            box(f"g2_sparse_{i}", (x, y, .6, angle), (.3, 1.2, 1.2))
    tree.write(path, encoding="unicode", xml_declaration=True)
