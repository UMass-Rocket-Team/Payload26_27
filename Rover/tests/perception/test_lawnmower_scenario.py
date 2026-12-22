"""Independent checks for scene visibility and collision-free nominal route."""
import math
import numpy as np
from lawnmower_scenario import ray_entry,route,targets,visible,lane_request
from score_lawnmower import footprint_gap


def cube(name,x,h=.3,w=.3):
    return dict(name=name,shape='box',center=[x,0,h/2],size=[w,w,h],yaw_rad=0.)


def test_ray_slab_parallel_miss_and_rotated_shape():
    obj=cube('box',1)
    np.testing.assert_allclose(ray_entry([0,0,.15],[[1,0,0],[2,0,0]],obj),[.85,.425])
    assert np.isinf(ray_entry([0,1,.15],[[1,0,0]],obj)[0])
    obj.update(size=[.2,1,.3],yaw_rad=math.pi/2)
    np.testing.assert_allclose(ray_entry([0,0,.15],[[1,0,0]],obj),[.5])


def test_hidden_target_is_not_a_visibility_failure_until_revealed():
    front=cube('front',1);behind=cube('behind',2,.15,.15)
    scan=dict(range_min_m=.05,horizontal_min_rad=-math.pi,horizontal_max_rad=math.pi,
              vertical_min_rad=-math.pi/4,vertical_max_rad=math.pi/4)
    assert visible(np.array([0,0,.14]),np.eye(3),front,[front,behind],scan)
    assert not visible(np.array([0,0,.14]),np.eye(3),behind,[front,behind],scan)
    assert visible(np.array([2,1,.14]),np.eye(3),behind,[front,behind],scan)


def test_route_has_three_alternating_passes_and_clear_nominal_corridors():
    r=route();lanes=[p for p in r['phases'] if p['name'] in ['lane1','lane2','lane3']]
    assert [p['goal_xy_yaw'] for p in lanes]==[[2.4,0,0],[0,.8,math.pi],[2.4,1.6,0]]
    assert sum(s['duration_sec'] for s in r['steps'])==r['duration_sim_s']
    # A 140 mm radius exceeds the model swept footprint radius. Test a still
    # more conservative circumscribed target circle along every nominal leg.
    vertices=np.array([[0,0],[2.4,0],[2.4,.8],[0,.8],[0,1.6],[2.4,1.6]])
    for target in targets():
        p=np.array(target['center'][:2]);radius=(np.linalg.norm(target['size'][:2])/2
            if target['shape']=='box' else target['radius'])
        for a,b in zip(vertices,vertices[1:]):
            t=np.clip((p-a)@(b-a)/((b-a)@(b-a)),0,1)
            assert np.linalg.norm(p-(a+t*(b-a)))>.14+radius


def test_padded_polygon_gap_for_box_sphere_and_overlap():
    rover=np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])
    target=cube('target',1,.2,.2)
    np.testing.assert_allclose(footprint_gap(rover,target),.8)
    target=dict(shape='sphere',center=[1,0,.2],radius=.2)
    np.testing.assert_allclose(footprint_gap(rover,target),.7)
    assert footprint_gap(rover,cube('overlap',0))==0


def test_lane_endpoint_stops_without_chasing_lateral_error_and_reverses():
    assert lane_request(2.39,-.02,0,[2.4,0,0])==(0.,0.,True)
    v,w,done=lane_request(1,.02,0,[2.4,0,0])
    assert 0<v<=.12 and w<0 and not done
    v,w,done=lane_request(1,.82,math.pi,[0,.8,math.pi])
    assert 0<v<=.12 and w>0 and not done
