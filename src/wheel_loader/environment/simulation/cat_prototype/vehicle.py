"""Local CAT candidate: recovered CAD visuals, estimated dynamics, closed linkage.

Opt-in simulation integration. External CAD assets are not distributed.
"""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from scipy.optimize import brentq

from .paths import ASSET_ROOT as BASE, AUDIT_ROOT as AUDIT, require_assets
require_assets()
REFS = json.loads((AUDIT/'assembly_refs.json').read_text())
MESH = BASE/'meshes'
MESH.mkdir(exist_ok=True)
SCALE = .038
# Coordinates in the original saved assembly, converted to X forward/Y left/Z up.
REAR = np.array([-1.387, 0., 1.178749270082007])
P = {
    'waist':[.4085,0,1.5],
    'boom':[1.102,0,2.689663325828],
    'lift_base':[1.0355,0,2.261749270082],
    'lift_tip':[2.43257,0,1.90116],
    'curl_base':[.9481,0,3.213649270082],
    'rocker':[2.62703,0,1.96311],
    'rocker_tip':[3.50277,0,2.91303],
    'curl_tip':[3.11379,0,2.393],
    'bucket':[3.77697,0,1.45818],
    'link_tip':[4.60428,0,1.8112],
}

def fmt(v):
    return ' '.join(f'{x:.12g}' for x in np.asarray(v).flat)

def rotate(a):
    c,s=np.cos(a),np.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])

def part_points(index):
    r=REFS['CAT_Wheel_Loader_Design.SLDASM'][index]
    T=np.array(r['T']).reshape(4,4)
    return r,T

def point_on_pin(index, local_point):
    _,T=part_points(index)
    p=np.array(local_point)@T[:3,:3]+1000*T[3,:3]
    return p[[2,0,1]]*SCALE

# Use exact recovered analytical pin locations, rather than rounded chart values.
P['boom']=point_on_pin(7,[18,0,0]);P['boom'][1]=0
P['lift_tip']=point_on_pin(7,[18,-8.75,-39.75]);P['lift_tip'][1]=0
P['rocker']=point_on_pin(7,[18,-5.6,-44.1]);P['rocker'][1]=0
P['bucket']=point_on_pin(7,[18,-8.75,-77]);P['bucket'][1]=0
P['rocker_tip']=point_on_pin(14,[-17,2.625,0]);P['rocker_tip'][1]=0
P['curl_tip']=point_on_pin(14,[0,2.625,1.75]);P['curl_tip'][1]=0
P['link_tip']=point_on_pin(16,[-20.5,1,0]);P['link_tip'][1]=0
for key in ('lift_base','curl_base'):
    local=[-20.5,27.35,-33.75] if key=='lift_base' else [-20.5,52.4,-36.05]
    P[key]=point_on_pin(1,local);P[key][1]=0

def expand(assembly, parent=np.eye(4), prefix=''):
    out=[]
    for i,r in enumerate(REFS[assembly]):
        T=np.array(r['T']).reshape(4,4);T[3,:3]*=1000
        # The saved rear axle is rolled ~20.6 degrees. Start both axles neutral.
        if r['doctype']=='ASSEMBLY':
            T[:3,:3]=np.eye(3)
        T=T@parent
        if r['doctype']=='ASSEMBLY':
            out.extend(expand(r['part'],T,f'{i}/'))
        else:
            d=np.load(AUDIT/r['name']/'mesh.npz')
            v=(d['vertices']@T[:3,:3]+T[3,:3])[:,[2,0,1]]*SCALE
            out.append(dict(id=f'{prefix}{i}',part=r['name'],v=v,f=d['triangles']))
    return out

PARTS=expand('CAT_Wheel_Loader_Design.SLDASM')

def strokes(boom_angle,bucket_absolute_angle,branch=0.):
    """Kinematic reference only. Actual mechanism is force-driven by sliders."""
    a=boom_angle;b=bucket_absolute_angle-a
    R=rotate(a);B=P['boom'];C=B+R@(P['rocker']-B)
    D=B+R@(P['bucket']-B)
    end=D+rotate(a+b)@(P['link_tip']-P['bucket'])
    length=np.linalg.norm(P['link_tip']-P['rocker_tip'])
    def residual(r):
        link=C+rotate(a+r)@(P['rocker_tip']-P['rocker'])
        return np.linalg.norm(end-link)-length
    grid=np.linspace(-2.6,2.6,261);roots=[]
    for l,h in zip(grid[:-1],grid[1:]):
        if residual(l)*residual(h)<=0: roots.append(brentq(residual,l,h))
    if not roots: raise ValueError('Requested reference outside linkage closure')
    r=min(roots,key=lambda x:abs(x-branch))
    lift=B+R@(P['lift_tip']-B)
    curl=C+rotate(a+r)@(P['curl_tip']-P['rocker'])
    lengths=[np.linalg.norm(lift-P['lift_base']),np.linalg.norm(curl-P['curl_base'])]
    original=[np.linalg.norm(P['lift_tip']-P['lift_base']),np.linalg.norm(P['curl_tip']-P['curl_base'])]
    return np.array(lengths)-original,r

def build(fixed=False, material=None):
    root=ET.Element('mujoco',model='local_CAT_candidate')
    ET.SubElement(root,'compiler',angle='radian',autolimits='true')
    ET.SubElement(root,'option',timestep='.002',solver='Newton',iterations='80',
                  tolerance='1e-9',integrator='implicitfast',cone='elliptic',gravity='0 0 -9.81')
    ET.SubElement(root,'size',memory='256M')
    visual=ET.SubElement(root,'visual');ET.SubElement(visual,'global',offwidth='1280',offheight='720')
    ET.SubElement(visual,'headlight',ambient='.5 .5 .5',diffuse='.7 .7 .7')
    default=ET.SubElement(root,'default');ET.SubElement(default,'joint',damping='80',armature='.1')
    ET.SubElement(default,'geom',friction='.85 .003 .001',condim='6',solref='.008 1',solimp='.95 .99 .001')
    assets=ET.SubElement(root,'asset')
    ET.SubElement(assets,'texture',name='asphalt',type='2d',builtin='checker',rgb1='.19 .20 .21',rgb2='.22 .23 .24',width='256',height='256')
    ET.SubElement(assets,'material',name='road',texture='asphalt',texrepeat='20 20',reflectance='0')
    world=ET.SubElement(root,'worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='40 40 .1',material='road')
    ET.SubElement(world,'light',pos='2 -5 12',dir='-.2 .3 -1',diffuse='.8 .8 .8')
    pitch=np.arctan2(.0437,3.515)
    rear=ET.SubElement(world,'body',name='rear',pos='0 0 .808',quat=fmt([np.cos(pitch/2),0,np.sin(pitch/2),0]))
    if not fixed:ET.SubElement(rear,'freejoint',name='base')
    origin={'rear':REAR}
    bodies={'rear':rear}
    masses={}
    def body(name,parent,pivot,joint=None,axis='0 1 0',kind='hinge',limits='-2.6 2.6',mass=50):
        node=ET.SubElement(bodies[parent],'body',name=name,pos=fmt(pivot-origin[parent]))
        if joint:ET.SubElement(node,'joint',name=joint,type=kind,axis=axis,range=limits)
        bodies[name]=node;origin[name]=np.array(pivot);masses[name]=mass
        return node
    masses['rear']=8000
    front=body('front','rear',P['waist'],'articulation',axis='0 0 1',limits='-.65 .65',mass=4500)
    boom=body('boom','front',P['boom'],'boom_hinge',limits='-.85 .65',mass=1000)
    rocker=body('rocker','boom',P['rocker'],'rocker_hinge',mass=200)
    bucket=body('bucket','boom',P['bucket'],'bucket_hinge',limits='-2 1.2',mass=900)
    link=body('link','rocker',P['rocker_tip'],'link_hinge',mass=100)
    equality=ET.SubElement(root,'equality')
    ET.SubElement(equality,'connect',name='bucket_closure',body1='link',body2='bucket',
                  anchor=fmt(P['link_tip']-origin['link']),solref='.006 1')
    actuators=ET.SubElement(root,'actuator')
    ET.SubElement(actuators,'motor',name='steering',joint='articulation',gear='1',ctrllimited='true',ctrlrange='-180000 180000')
    assigned={}
    for part in PARTS:
        ident=part['id'];name=part['part']
        if ident=='0':target='rear'
        elif ident=='1':target='front'
        elif ident=='7':target='boom'
        elif name=='Rocker Arm':target='rocker'
        elif name=='Connecting Rod':target='link'
        elif name=='Bucket':target='bucket'
        elif name in ('Boom Cylinder','Boom Rod','Rocker Arm Cylinder','Rocker Arm Rod'):
            is_lift=name.startswith('Boom');side='L' if np.mean(part['v'][:,1])>0 else 'R'
            cname=('lift' if is_lift else 'curl')+side
            target=cname+('_rod' if name.endswith('Rod') else '_tube')
            if target not in bodies:
                base=P['lift_base' if is_lift else 'curl_base'].copy();base[1]=.646*(1 if side=='L' else -1)
                tip=P['lift_tip' if is_lift else 'curl_tip'].copy();tip[1]=base[1]
                if cname+'_tube' not in bodies:
                    body(cname+'_tube','front',base,cname+'_pivot',mass=110)
                if target.endswith('_rod'):
                    axis=fmt((tip-base)/np.linalg.norm(tip-base))
                    body(target,cname+'_tube',base,cname+'_slider',axis=axis,kind='slide',limits='-.6 .6',mass=60)
                    ET.SubElement(equality,'connect',name=cname+'_closure',body1=target,
                        body2='boom' if is_lift else 'rocker',anchor=fmt(tip-base),solref='.006 1')
                    ET.SubElement(actuators,'motor',name=cname,joint=cname+'_slider',gear='1',
                        ctrllimited='true',ctrlrange='-140000 140000')
        elif '/' in ident:
            side='L' if np.mean(part['v'][:,1])>0 else 'R'
            frontaxle=np.mean(part['v'][:,0])>0
            axle='front' if frontaxle else 'rear'
            if name=='Axle Rod':target=axle
            else:
                target=axle+'_wheel'+side
                if target not in bodies:
                    # Tyre/rim are concentric about the recovered wheel axle.
                    tyre=next(x for x in PARTS if x['part']=='Tyre' and x['id'].split('/')[0]==ident.split('/')[0]
                              and (np.mean(x['v'][:,1])>0)==(side=='L'))
                    center=(tyre['v'].min(0)+tyre['v'].max(0))/2
                    center[0]=2.128 if frontaxle else -1.387
                    center[2]=1.222449270082007 if frontaxle else REAR[2]
                    body(target,axle,center,target+'_spin',limits='-100000 100000',mass=350)
                    bodies[target].find('joint').set('limited','false')
                    bodies[target].find('joint').set('damping','2')
                    ET.SubElement(bodies[target],'geom',name=target+'_contact',type='cylinder',
                        size='.807 .275',quat='.707106781187 .707106781187 0 0',rgba='.12 .12 .12 0',group='3',mass='0')
                    ET.SubElement(actuators,'motor',name=target,joint=target+'_spin',gear='1',ctrllimited='true',ctrlrange='-7000 7000')
        elif name=='Differential':target='front' if np.mean(part['v'][:,0])>0 else 'rear'
        else:
            # Saved fasteners are rigid visual details, not extra dynamic bodies.
            center=part['v'].mean(0)
            target=min(('rear','front','boom','bucket','rocker','link'),key=lambda n:np.linalg.norm(center-origin[n]))
        assigned[ident]=target
        meshname='mesh_'+ident.replace('/','_')
        path=MESH/(meshname+'.obj')
        points=part['v']-origin[target]
        with path.open('w') as f:
            for v in points:f.write('v '+fmt(v)+'\n')
            for tri in part['f']:f.write('f '+' '.join(str(int(i)+1) for i in tri)+'\n')
        ET.SubElement(assets,'mesh',name=meshname,file=str(path))
        color='.95 .65 .055 1'
        if name in ('Tyre',):color='.075 .075 .08 1'
        elif name.endswith('Rod') and name not in ('Connecting Rod','Axle Rod'):color='.72 .75 .78 1'
        elif name.endswith('Cylinder'):color='.83 .57 .07 1'
        elif name in ('Screw','Differential'):color='.22 .23 .24 1'
        ET.SubElement(bodies[target],'geom',name=meshname,type='mesh',mesh=meshname,rgba=color,
            contype='0',conaffinity='0',group='1',mass='0')
    for name,node in bodies.items():
        points=np.concatenate([p['v']-origin[name] for p in PARTS if assigned.get(p['id'])==name])
        center=(points.min(0)+points.max(0))/2
        dims=np.maximum(np.ptp(points,axis=0),.10)
        if 'wheel' in name: center[:]=0
        inertia=masses[name]/12*np.array([dims[1]**2+dims[2]**2,dims[0]**2+dims[2]**2,dims[0]**2+dims[1]**2])
        ET.SubElement(node,'inertial',pos=fmt(center),mass=str(masses[name]),diaginertia=fmt(inertia))
    # Explicit chassis proxies: no full-CAD convex hull closing articulation gap.
    for name,size,center in [('rear',[1.10,.8,.45],[-1.20,0,1.1]),('front',[.7,.55,.25],[1.6,0,1.6])]:
        ET.SubElement(bodies[name],'geom',name=name+'_proxy',type='box',size=fmt(size),
            pos=fmt(np.array(center)-origin[name]),rgba='0 0 0 0',group='3',mass='0')
    # Concavity preserved with multiple hulls; never a single convex bucket hull.
    _,T=part_points(17)
    for i,path in enumerate(sorted((BASE/'bucket_collision_v2').glob('part_*.npz'))):
        d=np.load(path)
        v=(d['vertices']@T[:3,:3]+T[3,:3]*1000*SCALE)[:,[2,0,1]]-P['bucket']
        n=f'bucket_convex_{i}'
        ET.SubElement(assets,'mesh',name=n,vertex=fmt(v),face=' '.join(map(str,d['triangles'].flat)))
        ET.SubElement(bucket,'geom',name=n,type='mesh',mesh=n,group='3',rgba='.4 .7 .9 .15',mass='0')
    contact=ET.SubElement(root,'contact')
    names=list(bodies)
    # No self-contact in the exploratory mechanism; interference must be audited
    # independently before enabling it. Ground/soil contact remains physical.
    for i,n in enumerate(names):
        for m in names[i+1:]: ET.SubElement(contact,'exclude',body1=n,body2=m)
    if material is not None:
        from wheel_loader.terrain.bed import ScoopPile
        pile=ScoopPile(height_m=.65,width_m=2.5,crest_length_m=.4,slope_deg=30,radius_m=.10,max_particles=1000)
        xyz,radii=pile.generate()
        for i,(p,r) in enumerate(zip(xyz,radii)):
            p=p+np.array([15.0,-2.5,0])
            b=ET.SubElement(world,'body',name=f'grain_{i}',pos=fmt(p));ET.SubElement(b,'freejoint')
            ET.SubElement(b,'geom',name=f'grain_geom_{i}',type='sphere',size=str(r),density='2590',
                friction='.5 .001 .001',rgba='.61 .50 .33 1')
    path=BASE/('fixed_model.xml' if fixed else 'loaded_model.xml' if material else 'vehicle_model.xml')
    ET.indent(root);ET.ElementTree(root).write(path,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(path))
    return model,path

if __name__=='__main__':
    m,path=build(fixed=True);d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    eq=np.array(d.efc_type[:d.nefc])==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
    print('Saved-pose equality residual',np.max(abs(d.efc_pos[:d.nefc][eq])))
    print('Body mass',m.body_mass.sum(),'model',path)
    for a in [0,.15,.3]:
        for b in [0,-.3,-.6,-.9]:
            try:print('angles',a,b,'strokes',strokes(a,b))
            except ValueError: print('Unreachable',a,b)
