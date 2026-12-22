"""Check offline oracle boundaries, rotated shapes and acquisition interpolation."""
import numpy as np
import pytest
from validation_metrics import matches
from score_validation import interpolator
from validation_world import build
from diagnose_detection import support_failure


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


@pytest.mark.parametrize('stage',['mixed','sampling'])
@pytest.mark.parametrize('phase',[0.,1.])
def test_known_world_has_no_sensor_truth_or_spawn_override(stage,phase):
    tree,manifest=build(stage,phase)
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


def test_diagnosis_distinguishes_low_hits_from_isolated_and_spaced_hits():
    points=np.array([[0,0,.02],[.06,0,.02],[0,0,.01]])
    candidate=np.array([True,True,False])
    target=np.array([True,False,False])
    reason,distance=support_failure(points,candidate,target)
    assert reason=='neighbors_beyond_40mm'
    assert distance==pytest.approx(.06)
    assert support_failure(points,candidate,np.array([False,False,True]))[0]=='no_point_above_15mm'
    # Duplicate coordinates do not provide the independent support C requires.
    assert support_failure(np.array([[0,0,.02]]*2),np.ones(2,dtype=bool),np.ones(2,dtype=bool))[0]=='isolated_candidate'
    # A candidate on a neighboring region still supplies real spatial support.
    points[1,0]=.03
    assert support_failure(points,candidate,target)[0]=='supported_candidate'
