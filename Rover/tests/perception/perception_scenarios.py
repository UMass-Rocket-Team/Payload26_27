"""Opt-in C-only near-field targets, expressed in the stationary body's XY plane."""
import math
from pathlib import Path
from xml.etree import ElementTree as ET


def targets(phase_deg=0):
    definitions = [('baseline',1.,0, .150,.150),('short_far',1.,60,.080,.080),
                   ('medium_mid',.5,120,.040,.080),('small_near',.25,180,.020,.030),
                   ('medium_near',.25,-120,.040,.080),('short_mid',.5,-60,.080,.080)]
    result=[]
    for name,distance,bearing,height,width in definitions:
        yaw=math.radians(bearing+phase_deg)
        result.append(dict(name=name,distance_m=distance,yaw_rad=yaw,height_m=height,width_m=width,
                           center=[distance*math.cos(yaw),distance*math.sin(yaw),height/2]))
    return result


def approach_target():
    # Fixture distances are chassis-front to target-near-face, not sensor range.
    # The offline audit asserts the model's 225 mm centered chassis still agrees.
    return dict(name='approach_rock',center=[1.5+.225/2+.080/2,0,.080/2],
                yaw_rad=0.,width_m=.080,height_m=.080)


def add_targets(path, run_root, phase_deg=None, *, approach=False):
    path,root=Path(path).resolve(),Path(run_root).resolve()
    if not path.is_relative_to(root/'tmp') or path.name!='rover_flat.sdf':
        raise ValueError('Targets belong only in this run\'s temporary world')
    tree=ET.parse(path); world=tree.getroot().find('world')
    if world.get('name')!='rover_flat': raise ValueError('Unexpected world')
    for target in ([approach_target()] if approach else targets(phase_deg)):
        entity=ET.SubElement(world,'model',name='c_'+target['name'])
        ET.SubElement(entity,'static').text='true'
        ET.SubElement(entity,'pose').text=' '.join(map(str,[*target['center'],0,0,target['yaw_rad']]))
        link=ET.SubElement(entity,'link',name='target')
        for kind in ['collision','visual']:
            box=ET.SubElement(ET.SubElement(ET.SubElement(link,kind,name=kind),'geometry'),'box')
            ET.SubElement(box,'size').text=f"{target['width_m']} {target['width_m']} {target['height_m']}"
    tree.write(path,encoding='unicode',xml_declaration=True)
