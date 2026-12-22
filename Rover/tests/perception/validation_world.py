"""Controlled F geometry; truth is exported for offline scoring only.

All coordinates are metres in the world. Bearing phases produce new placements,
not new independent scans. Landmarks aid the existing localization separately.
"""
import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

ROVER = Path(__file__).resolve().parents[2]


def box(name, distance, bearing, height, width, phase):
    angle = math.radians(bearing + phase)
    return dict(name=name, shape='box', size=[width, width, height],
                center=[distance*math.cos(angle), distance*math.sin(angle), height/2],
                yaw_rad=angle, role='target')


def targets(stage='mixed', phase_deg=0.):
    if stage == 'sampling':
        # Isolated placements: two pebble caps, low block, and 150/300 mm boxes.
        # Distinct bearings prevent target-to-target occlusion at the origin.
        boxes = [box(f'sampling_h{h}_d{d}', d, a, h/1000, w/1000, phase_deg)
                 for h,w,d,a in [(80,80,.5,0),(40,80,.75,50),
                                (150,150,1,-60),(150,150,2,-110),
                                (300,300,3,150),(300,300,5,100)]]
        for distance, bearing in [(.5,-20),(.75,30)]:
            angle=math.radians(bearing+phase_deg)
            boxes.append(dict(name=f'pebble20_d{distance}',shape='sphere',radius=.01,
                center=[distance*math.cos(angle),distance*math.sin(angle),.01],
                yaw_rad=angle,role='target'))
        return boxes
    if stage == 'lawnmower':
        from lawnmower_scenario import targets as lawnmower_targets
        if phase_deg != 0:raise ValueError('The lawnmower route uses fixed world placements')
        return lawnmower_targets()
    baseline = [box(f'baseline_{d}m', d, a, .3, .3, phase_deg)
                for d, a in [(.5, -160), (1, 150), (2, -60), (3, -20), (5, 25), (7, 60)]]
    borderline = [box(f'h{h}_w{w}_d{d}', d, a, h/1000, w/1000, phase_deg)
                  for h, w, d, a in [(150,150,1,-150),(150,150,2,-110),
                     (150,150,3,-70),(150,150,5,-30),(80,80,.5,10),
                     (80,80,1,50),(80,80,2,90),(40,80,.5,130),
                     (40,150,1,170),(20,80,.5,-170),(10,30,.5,-130)]]
    if stage == 'baseline': return baseline
    if stage == 'borderline': return borderline
    # Front approach route stays clear for one metre. Other shapes exercise
    # occlusion/profile inspection, without claiming object-ID segmentation.
    return [*baseline,
            dict(name='approach_cube',shape='box',size=[.08]*3,
                 center=[1.6525,0,.04],yaw_rad=0.,role='target'),
            dict(name='rock_sphere',shape='sphere',radius=.04,
                 center=[0,1,.04],yaw_rad=0.,role='target'),
            dict(name='pebble_sphere',shape='sphere',radius=.01,
                 center=[-.5,.3,.01],yaw_rad=0.,role='target'),
            dict(name='occluder',shape='box',size=[.1,.6,.5],
                 center=[-2,0,.25],yaw_rad=0.,role='target'),
            dict(name='occluded_cube',shape='box',size=[.15]*3,
                 center=[-2.5,0,.075],yaw_rad=0.,role='target')]


def landmarks():
    return [dict(name=f'landmark_{i}',shape='box',size=[.3,.5,1.5],
                 center=[x,y,.75],yaw_rad=i*.2,role='landmark')
            for i,(x,y) in enumerate([(-6,-4),(-3,4),(1,-4),(4,4),(8,-4),(10,4)])]


def build(stage='mixed', phase_deg=0.):
    if stage not in ('baseline','borderline','mixed','lawnmower','sampling') or not math.isfinite(phase_deg):
        raise ValueError('Invalid stage or phase')
    tree=ET.parse(ROVER/'worlds/rover_flat.sdf');world=tree.getroot().find('world')
    entries=targets(stage,phase_deg)+landmarks()
    for entry in entries:
        model=ET.SubElement(world,'model',name='f_'+entry['name'])
        ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text=' '.join(map(str,[*entry['center'],0,0,entry['yaw_rad']]))
        link=ET.SubElement(model,'link',name='body')
        for kind in ('collision','visual'):
            element=ET.SubElement(link,kind,name=kind);geometry=ET.SubElement(element,'geometry')
            shape=ET.SubElement(geometry,entry['shape'])
            ET.SubElement(shape,'size' if entry['shape']=='box' else 'radius').text=(
                ' '.join(map(str,entry['size'])) if entry['shape']=='box' else str(entry['radius']))
            if kind=='visual':
                material=ET.SubElement(element,'material')
                color='0.8 0.35 0.15 1' if entry['role']=='target' else '0.25 0.4 0.6 1'
                ET.SubElement(material,'ambient').text=color
                ET.SubElement(material,'diffuse').text=color
    ET.indent(tree,space='  ')
    manifest=dict(stage=stage,phase_deg=phase_deg,world_frame='world',objects=entries,
                  note='Known static collision geometry. Offline oracle only; scans are repeated observations of each placement.')
    if stage=='lawnmower':
        from lawnmower_scenario import route
        manifest['route']=route()
    return tree,manifest


def write(path,stage='mixed',phase_deg=0.):
    tree,manifest=build(stage,phase_deg)
    path=Path(path);tree.write(path,encoding='unicode',xml_declaration=True)
    path.with_suffix('.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--stage',choices=['baseline','borderline','mixed','lawnmower','sampling'],default='mixed')
    parser.add_argument('--phase-deg',type=float,default=0.)
    args=parser.parse_args();write(args.output,args.stage,args.phase_deg)
