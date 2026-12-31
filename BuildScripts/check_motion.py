"""Exercise the delivered wheel corners under simultaneous bump and steering."""
from itertools import combinations, product
import json
import math
import numpy as np
from trimesh.transformations import rotation_matrix
from check_assembly import read_delivery, require, overlap
from gt10_export import PROJECT
from gt10_spec import *
from gt10_csg import cyl_y
from gt10_validation import bellcrank_for_servo, tie_pose


def rotate(mesh, degrees, axis, pivot):
    return mesh.transform(rotation_matrix(math.radians(degrees), axis, pivot)[:3])


def check_pairs(parts, label):
    for (a, u), (b, v) in combinations(parts.items(), 2):
        if u.min_gap(v, 0.02) < 0.001:
            require(overlap(u, v) < 1e-5, f'{label}: {a}/{b} {overlap(u,v)} mm3')


def main():
    parts, _ = read_delivery(PROJECT)
    car = {k:v for k,v in parts.items() if k not in ('splice','rim')}
    for ax, side in product(AXLES,(1,-1)):
        tag = ('F' if ax==XF else 'R') + ('R' if side==1 else 'L')
        wheel = parts['rim'].translate((ax,32,WHEEL_Z-13))
        bar = parts['splice'].translate((math.copysign(88,ax),5,68))
        car['wheel_'+tag] = wheel if side==1 else wheel.mirror((0,0,1))
        car['splice_'+tag] = bar if side==1 else bar.mirror((0,0,1))
    check_pairs(car,'static')
    report = {'static_pairs': len(list(combinations(car,2))), 'profiles': {}}
    for mode, (px,pz) in INPUTS.items():
        require(overlap(parts['bellcrank'],cyl_y(55,63,px,pz,1.5,48))==0,'input gauge')
        push = math.dist(HORN_BALL,(px,PUSH_Y,pz))
        results = {}
        poses = 0
        for cmd, bump in product(range(-30,31,5),range(-8,9,2)):
            beta = bellcrank_for_servo(cmd,mode=mode)
            crank = rotate(parts['bellcrank'], beta,(0,1,0),BELLCRANK)
            check_pairs({'crank':crank,'frame':parts['front_subframe']},'input')
            for tag, ax, side in [('FR',XF,1),('FL',XF,-1),('RR',XR,1),('RL',XR,-1)]:
                if ax==XR and (cmd or mode!='sport'): continue
                phi = math.radians(bump)
                shift = (0,26*math.sin(phi),side*26*(math.cos(phi)-1))
                delta = 0
                if ax == XF:
                    pose = tie_pose(side,beta,bump=bump)
                    require(pose is not None and abs(pose['tie_rod_length_error_mm'])<1e-5,'closure')
                    delta = pose['kingpin_rotation_deg']
                    if bump==0 and cmd in (-30,0,30):
                        results.setdefault(cmd,{})[tag]=pose['steer_left_deg']
                moving = {'frame':parts['front_subframe' if ax==XF else 'rear_subframe']}
                for arm,(y,z) in [('lower',LOWER_INNER),('upper',UPPER_INNER)]:
                    moving[arm] = rotate(parts[arm+'_'+tag],-side*bump,(1,0,0),(ax,y,side*z))
                for k in ('upright','wheel'):
                    moving[k] = rotate(car[k+'_'+tag],delta,(0,22,-5*side),(ax-11,20,side*74)).translate(shift)
                check_pairs(moving,(mode,tag,bump,cmd))
                poses += 1
        report['profiles'][mode] = {'pushrod_mm':round(push,3),'wheel_deg':results,'corner_poses':poses}
    print(json.dumps(report))
    (PROJECT/'Docs/GT10_motion_v12.json').write_text(json.dumps(report,indent=2),encoding='utf8')


if __name__=='__main__':
    main()
