"""G2 fixture controls: preserve source worlds and verify meaningful coverage."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from localization_scenarios import motion_steps, write_scene

SOURCE = Path(__file__).resolve().parents[2]/"worlds/rover_flat.sdf"


@pytest.mark.parametrize("scene,count", [("rich", 68), ("sparse", 4), ("featureless", 0)])
def test_scene_is_reproducible_and_preserves_floor_and_systems(tmp_path, scene, count):
    source_bytes = SOURCE.read_bytes()
    a = tmp_path/"tmp/rover-sensors-one/rover_flat.sdf"
    b = tmp_path/"tmp/rover-sensors-two/rover_flat.sdf"
    for path in (a, b):
        path.parent.mkdir(parents=True)
        path.write_bytes(source_bytes)
        write_scene(path, run_root=tmp_path, scene=scene)
    assert a.read_bytes() == b.read_bytes()
    assert SOURCE.read_bytes() == source_bytes
    before = ET.fromstring(source_bytes).find("world")
    after = ET.parse(a).getroot().find("world")
    assert ET.tostring(before.find("physics")) == ET.tostring(after.find("physics"))
    assert ET.tostring(before.find("gravity")) == ET.tostring(after.find("gravity"))
    assert [ET.tostring(p) for p in before.findall("plugin")] == [ET.tostring(p) for p in after.findall("plugin")]
    landmarks = [m for m in after.findall("model") if m.get("name") != "ground_plane"]
    assert len(landmarks) == count
    assert len({m.get("name") for m in landmarks}) == count
    for model in landmarks:
        assert model.findtext("static") == "true"
        assert model.find("./link/visual/geometry/box") is not None
        assert model.find("./link/collision/geometry/box") is not None


def test_scene_rejects_repository_world_and_duplicate_application(tmp_path):
    source_bytes = SOURCE.read_bytes()
    with pytest.raises(ValueError, match="launch-owned"):
        write_scene(SOURCE, run_root=tmp_path, scene="rich")
    assert SOURCE.read_bytes() == source_bytes
    path = tmp_path/"tmp/rover-sensors-test/rover_flat.sdf"
    path.parent.mkdir(parents=True)
    path.write_bytes(source_bytes)
    write_scene(path, run_root=tmp_path, scene="rich")
    once = path.read_bytes()
    with pytest.raises(ValueError, match="unmodified"):
        write_scene(path, run_root=tmp_path, scene="rich")
    assert path.read_bytes() == once


def test_maneuvers_cover_both_translation_turn_signs_and_coupled_motion():
    values = {(s["linear_mps"], s["angular_radps"]) for s in motion_steps("maneuvers")}
    assert any(v > 0 and w == 0 for v, w in values)
    assert any(v < 0 and w == 0 for v, w in values)
    assert any(v == 0 and w > 0 for v, w in values)
    assert any(v == 0 and w < 0 for v, w in values)
    assert any(v and w for v, w in values)
    for scenario in ("smoke", "stationary", "maneuvers", "square"):
        steps = motion_steps(scenario)
        assert steps[0]["linear_mps"] == steps[0]["angular_radps"] == 0
        assert steps[-1]["linear_mps"] == steps[-1]["angular_radps"] == 0
        assert all(s["duration_sec"] > 0 for s in steps)


def test_square_requests_four_sides_and_four_nominal_quarter_turns():
    steps = motion_steps("square")
    sides = [s for s in steps if s["linear_mps"]]
    turns = [s for s in steps if s["angular_radps"]]
    assert len(sides) == len(turns) == 4
    assert sum(s["angular_radps"]*s["duration_sec"] for s in turns) == pytest.approx(2*math.pi)
    # This deliberately checks only the input definition; the live probe must
    # measure actual travel/closure and may not treat this assertion as truth.


def test_long_route_requests_motion_and_finishes_at_zero():
    steps = motion_steps("long_straight")
    assert len(steps) == 3
    assert steps[1] == dict(linear_mps=.15, angular_radps=0, duration_sec=900)
    assert steps[0]["linear_mps"] == steps[-1]["linear_mps"] == 0
