"""Release gates and steering setup card, based on production geometry."""
from itertools import product
import json, math
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from gt10_scene import build_assembly, PROJECT
from gt10_spec import *
from gt10_csg import cyl_x, cyl_y
from gt10_hardware import cyl_between
from check_assembly import require, solid, overlap, read_delivery
from check_motion import rotate
from gt10_validation import ry_vec, bellcrank_for_servo, tie_pose, SERVO, HP0, BELL


def test():
    parts, files = read_delivery(PROJECT)
    printed, hardware = {}, {}
    for obj in build_assembly():
        (printed if obj['kind']=='print' else hardware)[obj['name']] = solid(obj['mesh'])
    require(len(printed)==24,'inventory')
    conflicts = {}
    for (k,u),(n,v) in product(printed.items(),hardware.items()):
        w = overlap(u,v)
        if w>0.001:
            conflicts[k+' / '+n]=w
    require(not conflicts, conflicts)
    gauges = {}
    for side,sign in [('R',1),('L',-1)]:
        for name,(y,z) in [('lower',LOWER_OUTER),('upper',UPPER_OUTER)]:
            pin=cyl_x(XR-21,XR+9,y,sign*z,1.5,64)
            gauges[name+side]=sum(overlap(parts[k+'_R'+side],pin) for k in (name,'upright'))
    for x,z in [*INPUTS.values(), *BELL_T, (106,0)]:
        gauges[str((x,z))]=overlap(parts['bellcrank'],cyl_y(55,63,x,z,1.5,64))
    require(not any(gauges.values()),gauges)
    layers={}
    for _,stem,*_ in PRINT_PARTS:
        mesh=trimesh.load_mesh(PROJECT/'STL'/(stem+'.stl'))
        z=mesh.vertices[:,2]; edges=mesh.edges_unique
        heights=np.arange(0.1,z.max(),0.2)
        for h in heights:
            cross=(z[edges[:,0]]<h)!=(z[edges[:,1]]<h)
            require(cross.any(),(stem,h))
        layers[stem]=len(heights)
    rows={}; errors=[]; hits={}; plunge=[]
    def probe(a,b,key):
        vol=overlap(a,b)
        if vol>0.001:hits[key]=max(hits.get(key,0),vol)
    for mode,point in INPUTS.items():
        rows[mode]=[]
        for cmd in range(-30,31,2):
            beta=bellcrank_for_servo(cmd,mode=mode)
            hp=SERVO+ry_vec(HP0-SERVO,cmd); q=BELL+ry_vec(np.array(point)-BELL,beta)
            A=(hp[0],HORN_BALL[1],hp[1]); B=(q[0],PUSH_Y,q[1])
            errors.append(abs(math.dist(A,B)-math.dist(HORN_BALL,(point[0],PUSH_Y,point[1]))))
            push=solid(cyl_between(A,B,2.25))
            crank=rotate(parts['bellcrank'],beta,(0,1,0),BELLCRANK)
            for k in ('Servo_Body','Servo_TopCap','Servo_MountEar_1','Servo_MountHead_1'):
                probe(push,hardware[k],'push/'+k)
            probe(crank,parts['front_subframe'],'crank/frame')
            probe(crank,hardware['Servo_Body'],'crank/servo')
            angles=[]
            for sign,tag in [(1,'FR'),(-1,'FL')]:
                for bump in (-8,0,8):
                    pose=tie_pose(sign,beta,bump=bump);errors.append(abs(pose['tie_rod_length_error_mm']))
                    if bump==0:angles.append(pose['steer_left_deg'])
                    rod=solid(cyl_between(pose['T'],pose['S'],1.5))
                    phi=math.radians(bump); shift=np.array([0,26*math.sin(phi),sign*26*(math.cos(phi)-1)])
                    arm=rotate(parts['upper_'+tag],-sign*bump,(1,0,0),(XF,42,43*sign))
                    probe(rod,arm,'tie/upper');probe(rod,parts['front_subframe'],'tie/frame')
                    from gt10_validation import rot_axis
                    end=rot_axis((XF,32,sign*60),(XF-11,20,sign*74),(0,22,-5*sign),pose['kingpin_rotation_deg'])+shift
                    plunge.append(math.dist((XF,32,sign*28),end))
            rows[mode].append([cmd,*angles])
    require(max(errors)<0.0001,max(errors))
    data=dict(hardware_print_pairs=len(hardware)*len(printed),static_conflicts=conflicts,extra_gauges_mm3=gauges,sections_0p2mm=layers,steering=rows,max_closure_error_mm=max(errors),link_probe_peak_overlap_mm3=hits,front_drive_center_span_mm=[min(plunge),max(plunge)],scope='Static print vs reference hardware; crank/frame, pushrod vs servo and tie shafts vs upper arms/frame sampled separately. Does not certify purchased hardware or slicing.')
    (PROJECT/'Docs/GT10_release_checks.json').write_text(json.dumps(data,indent=2),encoding='utf8')
    print('hardware checks',data['hardware_print_pairs'],'layers',sum(layers.values()),'link hits',hits,'span',min(plunge),max(plunge),'errors',max(errors),flush=True)
    return parts,rows


def card(parts,rows):
    im=Image.new('RGB',(1600,900),'#101d2a');d=ImageDraw.Draw(im)
    def label(x,y,text,size,fill='#f2f5fa'):
        try:font=ImageFont.truetype('arial.ttf',size)
        except OSError:font=ImageFont.load_default(size=size)
        d.text((x,y),text,font=font,fill=fill)
    gold='#ffb450';teal='#5ce0d6';muted='#a7bdcc'
    label(64,48,'GT10-R    /    1.2     +     STEERING LAB',25,teal)
    label(60,100,'Two ratios. One bellcrank.',58)
    label(66,192,'TOP VIEW    /    +X UP    /    M3',22,muted)
    m=parts['bellcrank'].to_mesh();v=np.asarray(m.vert_properties)
    def xy(x,z):return (int(440+z*9.3),int(370-(x-106)*9.3))
    for face in m.tri_verts:
        d.polygon([xy(v[i,0],v[i,2]) for i in face],fill='#aebac4')
    for mode,clr in [('sport',gold),('fine',teal)]:
        x,y=xy(*INPUTS[mode]);d.ellipse((x-20,y-20,x+20,y+20),outline=clr,width=6)
        y2=612 if mode=='sport' else 690
        d.line([(x,y+20),(x,y2),(243,y2)],fill=clr,width=3)
        length=math.dist(HORN_BALL,(92,PUSH_Y,INPUTS[mode][1]))
        label(256,y2-18,mode.upper()+'   /   %.3f mm'%length,27,clr)
    label(67,793,'Pushrod length measured ball centre to centre',22,muted)
    label(780,192,'MEAN FRONT WHEEL ANGLE    /    DEG',22,muted)
    for y in range(-12,13,4):
        py=465-y*16;d.line((790,py,1510,py),fill='#354655',width=2);label(732,py-12,str(y),20,muted)
    for t in [-30,-15,0,15,30]:label(1130+t*12,685,str(t),21,muted)
    for mode,clr in [('sport',gold),('fine',teal)]:
        d.line([(1150+t*12,465-(a+b)*8) for t,a,b in rows[mode]],fill=clr,width=6)
    label(1000,740,'SERVO INPUT    /    DEG',22,muted)
    label(780,793,'Ride height    |    Fixed tie rods    |    Digital model',22,muted)
    im.save(PROJECT/'Preview/07_Dual_Ratio.png')


if __name__=='__main__':
    card(*test())
