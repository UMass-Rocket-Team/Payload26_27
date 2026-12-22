"""Test-only three-lane motion/geometry and independent visibility oracle."""
import math
import numpy as np


def lane_request(px,py,heading,goal):
    """Follow the leg's fixed line; avoid chasing a point after deceleration."""
    theta=goal[2];c,s=math.cos(theta),math.sin(theta)
    remaining=(goal[0]-px)*c+(goal[1]-py)*s
    cross=-s*(px-goal[0])+c*(py-goal[1])
    desired=theta-math.atan2(cross,.3)
    error=math.atan2(math.sin(desired-heading),math.cos(desired-heading))
    done=remaining<=.025 and abs(cross)<=.04
    if done:return 0.,0.,True
    angular=max(-.35,min(.35,1.5*error))
    linear=min(.12,max(.015,.6*remaining)) if abs(error)<.3 else 0.
    return linear,angular,False


def targets():
    def box(name,x,y,h,w):
        return dict(name=name,shape='box',size=[w,w,h],center=[x,y,h/2],yaw_rad=0.,role='target')
    def sphere(name,x,y,r):
        return dict(name=name,shape='sphere',radius=r,center=[x,y,r],yaw_rad=0.,role='target')
    return [box('lane1_150mm',.8,-.35,.15,.15),
            box('between_lanes_80mm',1.6,.35,.08,.08),
            box('lane1_40mm',2.,-.3,.04,.08),
            box('between_lanes_300mm',1.65,1.2,.3,.3),
            box('lane2_150mm',.45,1.15,.15,.15),
            sphere('lane3_sphere80mm',.95,1.9,.04),
            sphere('lane3_pebble20mm',1.8,1.9,.01),
            box('lane3_150mm',2.15,2.05,.15,.15),
            box('occluder_300mm',.5,-.65,.3,.3),
            box('hidden_150mm',.5,-.95,.15,.15)]


def route():
    steps=[];phases=[];elapsed=0.
    def add(name,v,w,d,goal=None):
        nonlocal elapsed
        steps.append(dict(linear_mps=v,angular_radps=w,duration_sec=d))
        phases.append(dict(name=name,start_s=elapsed,end_s=elapsed+d,
                           goal_xy_yaw=goal,linear_mps=v,angular_radps=w))
        elapsed+=d
    add('settle',0,0,3)
    specifications=[('lane1',.12,0,20,[2.4,0,0]),
        ('turn1',0,.4,math.pi/2/.4,[2.4,0,math.pi/2]),
        ('connector1',.12,0,.8/.12,[2.4,.8,math.pi/2]),
        ('turn2',0,.4,math.pi/2/.4,[2.4,.8,math.pi]),
        ('lane2',.12,0,20,[0,.8,math.pi]),
        ('turn3',0,-.4,math.pi/2/.4,[0,.8,math.pi/2]),
        ('connector2',.12,0,.8/.12,[0,1.6,math.pi/2]),
        ('turn4',0,-.4,math.pi/2/.4,[0,1.6,0]),
        ('lane3',.12,0,20,[2.4,1.6,0])]
    for name,v,w,d,goal in specifications:
        add(name,v,w,d,goal);add(name+'_settle',0,0,1,goal)
    add('finish',0,0,3)
    return dict(steps=steps,phases=phases,duration_sim_s=elapsed,
                lane_length_m=2.4,lane_spacing_m=.8,nominal_distance_m=8.8,
                checkpoint_xy_tolerance_m=.25,checkpoint_yaw_tolerance_rad=.25,
                note='Timed test requests through existing C&C; actual native trajectory must verify completion. No obstacle avoidance or production planner.')


def rotation(entry):
    c,s=math.cos(entry['yaw_rad']),math.sin(entry['yaw_rad'])
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


def ray_entry(origin,directions,entry):
    """First nonnegative ray parameter, infinity for no hit; d need not be unit."""
    origin=(np.asarray(origin)-entry['center'])@rotation(entry)
    d=np.asarray(directions)@rotation(entry)
    if entry['shape']=='box':
        half=np.asarray(entry['size'])/2
        with np.errstate(divide='ignore',invalid='ignore'):
            low=(-half-origin)/d;high=(half-origin)/d
        parallel=np.abs(d)<1e-12
        low=np.where(parallel,-np.inf,np.minimum(low,high))
        # Recompute upper slab before low is overwritten.
        with np.errstate(divide='ignore',invalid='ignore'):
            upper=np.maximum((-half-origin)/d,(half-origin)/d)
        upper=np.where(parallel,np.inf,upper)
        enter=low.max(axis=1);exit=upper.min(axis=1)
        invalid=(parallel&(np.abs(origin)>half)).any(axis=1)
        return np.where((exit>=np.maximum(0,enter))&~invalid,np.maximum(0,enter),np.inf)
    aa=(d*d).sum(axis=1);bb=2*d@origin;cc=origin@origin-entry['radius']**2
    discriminant=bb*bb-4*aa*cc
    near=(-bb-np.sqrt(np.maximum(0,discriminant)))/(2*aa)
    far=(-bb+np.sqrt(np.maximum(0,discriminant)))/(2*aa)
    return np.where((discriminant>=0)&(far>=0),np.maximum(0,near),np.inf)


def surface_points(entry):
    if entry['shape']=='box':
        half=np.asarray(entry['size'])/2;points=[]
        for axis in range(3):
            other=[i for i in range(3) if i!=axis]
            for sign in [-1,1]:
                for a in np.linspace(-1,1,5):
                    for b in np.linspace(-1,1,5):
                        p=np.zeros(3);p[axis]=sign*half[axis]
                        p[other]=[a*half[other[0]],b*half[other[1]]];points.append(p)
        local=np.array(points)
    else:
        h,v=np.meshgrid(np.linspace(0,2*np.pi,16,endpoint=False),np.linspace(-np.pi/2,np.pi/2,9))
        local=entry['radius']*np.column_stack([(np.cos(v)*np.cos(h)).ravel(),(np.cos(v)*np.sin(h)).ravel(),np.sin(v).ravel()])
    return local@rotation(entry).T+entry['center']


def visible(origin,world_from_sensor,target,objects,scan):
    """Sampled surface visibility, independent of whether a beam hit the object.

    Known static occluders + sensor range/FOV, not renderer object IDs, scan-ray
    availability or rover self-occlusion. Thus visible objects can lack raw hits.
    """
    surface=surface_points(target);directions=surface-origin
    local=directions@world_from_sensor;ranges=np.linalg.norm(local,axis=1)
    h=np.arctan2(local[:,1],local[:,0]);v=np.arctan2(local[:,2],np.linalg.norm(local[:,:2],axis=1))
    keep=(surface[:,2]>.005)&(ranges>=scan['range_min_m'])&(ranges<=10.)&(
        h>=scan['horizontal_min_rad'])&(h<=scan['horizontal_max_rad'])&(
        v>=scan['vertical_min_rad'])&(v<=scan['vertical_max_rad'])
    directions=directions[keep]
    if not len(directions):return False
    own=ray_entry(origin,directions,target)
    nearer=np.full(len(directions),np.inf)
    for obj in objects:
        if obj['name']!=target['name']:nearer=np.minimum(nearer,ray_entry(origin,directions,obj))
    return bool(((own<=1+1e-8)&(own<=nearer+1e-8)&np.isfinite(own)).any())
