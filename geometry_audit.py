#!/usr/bin/env python3
"""Audit expanded URDF primitive geometry against rulebook V1.1 and mesh start boxes."""
import argparse
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parent


def rotation(rpy):
    a,b,c=rpy; ca,sa=math.cos(a),math.sin(a); cb,sb=math.cos(b),math.sin(b); cc,sc=math.cos(c),math.sin(c)
    return np.array([[cc*cb,cc*sb*sa-sc*ca,cc*sb*ca+sc*sa],[sc*cb,sc*sb*sa+cc*ca,sc*sb*ca-cc*sa],[-sb,cb*sa,cb*ca]])


def vector(element,key,default='0 0 0'):
    return np.array(list(map(float,element.get(key,default).split()))) if element is not None else np.array(list(map(float,default.split())))


def transform(origin):
    t=np.eye(4); t[:3,:3]=rotation(vector(origin,'rpy')); t[:3,3]=vector(origin,'xyz');return t


def envelope(xml, robot, joints, pose=(0.,0.,0.)):
    model=ET.fromstring(xml) if isinstance(xml,str) else xml
    world=np.eye(4); world[:3,:3]=rotation((0.,0.,pose[2]));world[:2,3]=pose[:2]
    tf={robot+'/base_footprint':world}
    pending=list(model.findall('joint'))
    while pending:
        remaining=[]
        for j in pending:
            parent=j.find('parent').get('link');child=j.find('child').get('link')
            if parent not in tf:remaining.append(j);continue
            t=transform(j.find('origin'))
            if j.get('type')=='prismatic':
                q=joints[j.get('name').split('/')[-1]]
                t[:3,3]+=t[:3,:3]@vector(j.find('axis'),'xyz')*q
            tf[child]=tf[parent]@t
        if len(remaining)==len(pending):raise ValueError('Unresolved URDF joint tree')
        pending=remaining
    lo=np.full(3,np.inf); hi=np.full(3,-np.inf)
    for link in model.findall('link'):
        for elem in (*link.findall('collision'),*link.findall('visual')):
            geom=elem.find('geometry'); t=tf[link.get('name')]@transform(elem.find('origin'))
            box=geom.find('box'); cyl=geom.find('cylinder')
            if box is not None:extent=np.abs(t[:3,:3])@(vector(box,'size')/2.)
            elif cyl is not None:
                axis=t[:3,2]; r=float(cyl.get('radius')); h=float(cyl.get('length'))/2
                extent=r*np.sqrt(np.maximum(0.,1.-axis**2))+h*np.abs(axis)
            else:raise ValueError('Unexpected geometry; audit must be updated')
            lo=np.minimum(lo,t[:3,3]-extent);hi=np.maximum(hi,t[:3,3]+extent)
    return lo,hi


def audit(xml,robot,layout):
    start={'lift_joint':.12,'gripper_slide_joint':0.,'left_finger_joint':0.,'right_finger_joint':0.}
    # Include all lift, slide and finger travel extremes in the expanded local envelope.
    lo,hi=envelope(xml,robot,start)
    world_lo,world_hi=envelope(xml,robot,start,layout[robot+'_spawn'])
    xmin,xmax,ymin,ymax=layout[robot+'_zone']
    margins=np.array([world_lo[0]-xmin,xmax-world_hi[0],world_lo[1]-ymin,ymax-world_hi[1]])
    all_lo=np.full(3,np.inf);all_hi=np.full(3,-np.inf)
    for lift in (-.10,.97):
        for slide in (0.,.73):
            for left in (-.0825,.0825):
                for right in (-.0825,.0825):
                    a,b=envelope(xml,robot,dict(lift_joint=lift,gripper_slide_joint=slide,left_finger_joint=left,right_finger_joint=right))
                    all_lo=np.minimum(all_lo,a);all_hi=np.maximum(all_hi,b)
    result={'start_dimensions_m':(hi-lo).tolist(),'start_world_bounds_m':[world_lo.tolist(),world_hi.tolist()],
            'zone_margin_m':margins.tolist(),'maximum_envelope_m':(all_hi-all_lo).tolist()}
    result['start_pass']=bool(np.all(hi-lo<=.7+1e-8) and np.all(margins>=.005) and world_lo[2]>=-1e-7 and world_hi[2]<=.7)
    result['expanded_pass']=bool(np.all(all_hi-all_lo<=np.array([1.4,1.,1.2])+1e-8) and all_hi[2]<=1.2 and all_lo[2]>=-1e-7)
    return result


def main():
    import json
    layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())['competition']
    results={}
    for robot in ('robot1','robot2'):
        xml=subprocess.check_output(['xacro',str(ROOT/'sim/competition_robot.urdf.xacro'),f'prefix:={robot}/',f'robot_ns:={robot}',f'controllers_file:={ROOT}/config/controllers_{robot}.yaml','enable_rgbd:=true'],text=True)
        results[robot]=audit(xml,robot,layout)
    print(json.dumps(results,indent=2))
    return 0 if all(r['start_pass'] and r['expanded_pass'] for r in results.values()) else 1

if __name__=='__main__':raise SystemExit(main())
