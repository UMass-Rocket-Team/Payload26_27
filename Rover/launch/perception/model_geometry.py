"""Extract finite visual/collision primitives from the authoritative expanded URDF.

Keep every primitive in its actual link frame, including rotating marker visuals.
No copied rover dimensions, mount extrinsics or ground-height parameters.
"""
import math
from xml.etree import ElementTree as ET


def geometry_parameters(description):
    robot = ET.fromstring(description)
    links = {link.get("name") for link in robot.findall("link")}
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    if "base_link" not in links:
        raise ValueError("Geometry requires base_link")
    result = {"geometry.ids": []}
    seen = set()
    for link in robot.findall("link"):
        frame = link.get("name")
        current, visited = frame, set()
        while current != "base_link":
            joint = joints.get(current)
            if current in visited or joint is None or joint.get("type") not in ("fixed", "continuous"):
                raise ValueError(f"Unsupported geometry chain for {frame}")
            visited.add(current)
            current = joint.find("parent").get("link")
        for element in [*link.findall("visual"), *link.findall("collision")]:
            shape, = list(element.find("geometry"))
            if shape.tag == "box":
                dims = list(map(float, shape.get("size").split()))
            elif shape.tag == "cylinder":
                dims = [float(shape.get("radius")), float(shape.get("length"))]
            elif shape.tag == "sphere":
                dims = [float(shape.get("radius"))]
            else:
                raise ValueError(f"Unsupported self-filter geometry: {shape.tag}")
            expected = {"box": 3, "cylinder": 2, "sphere": 1}[shape.tag]
            if len(dims) != expected or any(not math.isfinite(v) or v <= 0 for v in dims):
                raise ValueError("Geometry dimensions must be finite and positive")
            dims += [0.]*(3-len(dims))
            origin = element.find("origin")
            xyz = list(map(float, origin.get("xyz", "0 0 0").split())) if origin is not None else [0.]*3
            rpy = list(map(float, origin.get("rpy", "0 0 0").split())) if origin is not None else [0.]*3
            if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in xyz+rpy):
                raise ValueError("Invalid geometry origin")
            roll, pitch, yaw = rpy
            cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
            rotation = [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr,
                        sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, -sp, cp*sr, cp*cr]
            key = (frame, shape.tag, *dims, *xyz, *rotation)
            if key in seen:
                continue
            seen.add(key)
            name = f"v{len(result['geometry.ids'])}"
            result["geometry.ids"].append(name)
            for field, value in dict(frame=frame, shape=shape.tag, dimensions=dims,
                                     translation=xyz, rotation=rotation).items():
                result[f"geometry.{name}.{field}"] = value
    if not result["geometry.ids"]:
        raise ValueError("Model has no self-filter geometry")
    return result
