"""Check offline oracle boundaries, rotated shapes and acquisition interpolation."""
import numpy as np
import pytest
from validation_metrics import matches
from score_validation import interpolator
from validation_world import build


def test_collision_match_rotation_sphere_and_floor_ambiguity():
    target=dict(shape='box',size=[.2,.04,.08],center=[1,2,.04],yaw_rad=np.pi/2)
    points=np.array([[1,2,.04],[1,2.09,.04],[1.09,2,.04],[1,2,0],[1,2,.09]])
    assert matches(points,target).tolist()==[True,True,False,False,False]
    sphere=dict(shape='sphere',radius=.04,center=[0,0,.04],yaw_rad=1.)
    assert matches([[0,0,.04],[0,0,0],[.046,0,.04],[.04,0,.04]],sphere).tolist()==[True,False,False,True]


def test_native_pose_interpolation_preserves_timestamp_and_deduplicates():
    pose,bounds=interpolator([[1_000_000_000,0,0,0,0,0,0,1],
                             [2_000_000_000,2,0,0,0,0,1,0],
                             [2_000_000_000,2,0,0,0,0,1,0]])
    position,rotation=pose(1_500_000_000)
    np.testing.assert_allclose(position,[1,0,0])
    np.testing.assert_allclose(rotation.apply([1,0,0]),[0,1,0],atol=1e-12)
    with pytest.raises(ValueError):pose(3_000_000_000)


def test_known_world_has_no_sensor_truth_or_spawn_override():
    tree,manifest=build('mixed',1.)
    world=tree.getroot().find('world')
    assert world.get('name')=='rover_flat'
    assert len(world.findall('model'))==len(manifest['objects'])+1
    assert not world.findall('.//sensor')
    assert not world.findall('.//plugin[@name="gz::sim::systems::OdometryPublisher"]')
    assert all(m.findtext('static')=='true' for m in world.findall('model'))
    for entry in manifest['objects']:
        model=world.find(f"model[@name='f_{entry['name']}']")
        assert model.find('link/collision/geometry')[0].tag==entry['shape']
    assert {'sphere','box'}=={e['shape'] for e in manifest['objects']}
