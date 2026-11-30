"""Isolated native contact measurements; no soil/controller parameter tuning.

Reuses multiscale fixture defaults and the local CAT bucket when requested.
Restitution is measured from approach/separation velocities, not inferred from
solref. Records actual native states for replay. Static supports do no work.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from .multiscale_terrain import build_scene,create_bank


def fixture(kind,dt=.002,diameter=.08):
    if kind not in {'ground','bucket','pair','bed'}:raise ValueError('Unknown contact fixture')
    bank=create_bank(.1)
    _,root,tool=build_scene(bank,'bucket' if kind=='bucket' else 'blade',diameter,0,dt)
    world=root.find('worldbody');world.remove(world.find("body[@name='tool']")) if kind!='bucket' else None
    root.remove(root.find('actuator'))
    if kind=='bucket':
        body=world.find("body[@name='tool']")
        # Held carry orientation, open upward: static contact fixture only.
        angle=-1.5
        bucket_body=body.find("body[@name='bucket']")
        bucket_body.set('quat',f'{np.cos(angle/2)} 0 {np.sin(angle/2)} 0')
        from .cat_prototype.paths import ASSET_ROOT
        vehicle=mujoco.MjModel.from_xml_path(str(ASSET_ROOT/'vehicle_model.xml'))
        for geom in bucket_body.findall('geom'):
            source=vehicle.geom(geom.get('name')).id
            for key in ['friction','solref','solimp']:
                geom.set(key,' '.join(map(str,getattr(vehicle,'geom_'+key)[source])))
            geom.set('condim',str(vehicle.geom_condim[source]))
        for joint in list(body.findall('joint')):body.remove(joint)
    # Plane with the exact resting-bank geom contact parameters. A separate
    # hfield is unnecessary for the flat impact/settling control experiment.
    bankgeom=world.find("geom[@name='resting_bank']");world.remove(bankgeom)
    if kind!='bucket' and kind!='pair':
        ET.SubElement(world,'geom',name='support',type='plane',size='2 2 .1',contype='1',conaffinity='4',rgba='.35 .38 .4 1')
    if kind=='pair':root.find('option').set('gravity','0 0 0')
    radius=diameter/2
    starts=[(0.,0.,radius+.15)]
    if kind=='pair':starts=[(-radius-.05,0,.2),(radius+.05,0,.2)]
    if kind=='bed':
        starts=[((i-2)*diameter*1.05,(j-2)*diameter*1.05,radius+.04+k*diameter*1.05) for k in range(2) for j in range(5) for i in range(5)]
    # Probe the original bucket shell to choose a real inner-surface impact.
    # No replacement plate, mesh edit or CAD redistribution.
    if kind=='bucket':
        probe=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));pd=mujoco.MjData(probe);mujoco.mj_forward(probe,pd)
        bucket=probe.body('bucket').id;centre=pd.xpos[bucket];hits=[]
        for x in np.linspace(centre[0]-.3,centre[0]+.7,21):
            gid=np.array([-1],np.int32);dist=mujoco.mj_ray(probe,pd,np.array([x,0.,3.]),np.array([0.,0.,-1.]),None,1,-1,gid)
            if dist>=0 and probe.geom_bodyid[gid[0]]==bucket:hits.append((3.-dist,x))
        if not hits:raise RuntimeError('No bucket shell ray hit')
        z,x=min(hits);starts=[(x,0.,z+radius+.15)]
    for i,xyz in enumerate(starts):
        body=ET.SubElement(world,'body',name=f'grain_{i}',pos=' '.join(map(str,xyz)))
        ET.SubElement(body,'freejoint',name=f'grain_joint_{i}')
        ET.SubElement(body,'geom',name=f'grain_geom_{i}',type='sphere',size=str(radius),density=str(bank.material.solid_density_kg_m3),contype='4',conaffinity='7',rgba='.72 .5 .25 1')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m)
    if kind=='pair':d.qvel[0]=1.;d.qvel[6]=-1.
    if kind=='bed':
        # Known nonzero tangential/rotational initial state; do not force rest.
        for i in range(len(starts)):d.qvel[6*i]=.1;d.qvel[6*i+4]=1.
    mujoco.mj_forward(m,d)
    return m,d,root


def energy(m,d):
    ids=np.array([i for i in range(1,m.nbody) if (m.body(i).name or '').startswith('grain_')])
    dof=m.body_dofadr[ids];velocity=d.qvel[dof[:,None]+np.arange(3)]
    omega=d.qvel[dof[:,None]+np.arange(3,6)]
    ke=.5*float((m.body_mass[ids]*np.sum(velocity**2,axis=1)+m.body_inertia[ids,0]*np.sum(omega**2,axis=1)).sum())
    pe=-float(np.sum(m.body_mass[ids]*(d.xpos[ids]@m.opt.gravity)))
    return ke,pe


def normal_speed(m,d,frame,velocity):
    a,b,point,normal=frame
    ja=np.zeros((3,m.nv));jb=np.zeros_like(ja)
    mujoco.mj_jac(m,d,ja,None,point,int(m.geom_bodyid[a]))
    mujoco.mj_jac(m,d,jb,None,point,int(m.geom_bodyid[b]))
    return float(normal@((jb-ja)@velocity))


def simulate(kind,output,*,dt=.002,duration=2.):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    m,d,root=fixture(kind,dt);mujoco.mj_saveModel(m,str(output/'compiled_model.mjb'))
    (output/'scene.xml').write_text(ET.tostring(root,encoding='unicode'))
    grain=m.geom('grain_geom_0').id;gidset={g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('grain_geom_')}
    rows=[];states=[];normal_incoming=None;normal_outgoing=None;impact_frame=None;last_qvel=None;first_contact=None;incoming=None;outgoing=None;last_incoming=None;separation_time=None
    forces=[];overlap=[];contact_params=None
    warnings=np.zeros(len(d.warning),int)
    for step in range(round(duration/dt)+1):
        mujoco.mj_forward(m,d)
        contacts=[(ci,c) for ci,c in enumerate(d.contact) if int(c.geom1) in gidset or int(c.geom2) in gidset]
        relevant=[(ci,c) for ci,c in contacts if grain in (int(c.geom1),int(c.geom2))]
        ke,pe=energy(m,d);maxforce=0.
        for ci,c in contacts:
            f=np.zeros(6);mujoco.mj_contactForce(m,d,ci,f);maxforce=max(maxforce,float(np.linalg.norm(f[:3])))
        if relevant:
            _,c=relevant[0]
            if first_contact is None:
                first_contact=d.time;incoming=last_incoming
                impact_frame=(int(c.geom1),int(c.geom2),c.pos.copy(),c.frame[:3].copy())
                normal_incoming=max(0.,-normal_speed(m,d,impact_frame,d.qvel if last_qvel is None else last_qvel))
                contact_params=dict(friction=c.friction.tolist(),solref=c.solref.tolist(),solimp=c.solimp.tolist(),dim=int(c.dim))
        elif first_contact is None:
            last_incoming=abs(float(d.qvel[6]-d.qvel[0])) if kind=='pair' else max(0.,-float(d.qvel[2]))
        if first_contact is not None and not relevant and separation_time is None:
            separation_time=d.time
            normal_outgoing=max(0.,normal_speed(m,d,impact_frame,d.qvel))
            outgoing=max(0.,float(d.qvel[6]-d.qvel[0])) if kind=='pair' else max(0.,float(d.qvel[2]))
        forces.append(maxforce);overlap.append(max([max(0.,-float(c.dist)) for _,c in contacts],default=0.))
        rows.append([d.time,ke,pe,ke+pe,len(contacts),maxforce,overlap[-1],float(d.qpos[2]),float(d.qvel[2])])
        states.append(d.qpos.copy());warnings=np.maximum(warnings,[w.number for w in d.warning])
        last_qvel=d.qvel.copy()
        if step<round(duration/dt):mujoco.mj_step(m,d)
    a=np.asarray(rows);states=np.asarray(states);dofs=np.array([m.body_dofadr[i] for i in range(1,m.nbody) if (m.body(i).name or '').startswith('grain_')])
    speeds=np.linalg.norm(d.qvel[dofs[:,None]+np.arange(3)],axis=1)
    # First impact rebound uses vertical speed on supports, relative speed in
    # free two-body collision. Angled bucket normals require a separate vector
    # contact-normal measure; vertical ratio is explicitly only a proxy there.
    result=dict(kind=kind,dt_s=dt,duration_s=duration,particle_count=len(dofs),particle_diameter_m=.08,
        first_contact_s=first_contact,first_separation_s=separation_time,incoming_speed_m_s=incoming,outgoing_speed_m_s=outgoing,
        normal_restitution_ratio=(0. if separation_time is None else normal_outgoing/normal_incoming) if normal_incoming and normal_incoming>0 else None,
        normal_approach_speed_m_s=normal_incoming,normal_separation_speed_m_s=normal_outgoing,
        sustained_contact_without_separation=first_contact is not None and separation_time is None,
        restitution_ratio=None if incoming is None or incoming<=0 or outgoing is None else outgoing/incoming,
        restitution_definition='Relative X speed ratio' if kind=='pair' else 'Vertical rebound/approach ratio; oblique bucket is a proxy',
        peak_contact_force_N=max(forces),max_overlap_m=max(overlap),initial_energy_J=float(a[0,3]),final_energy_J=float(a[-1,3]),
        maximum_energy_above_initial_J=float(max(0.,(a[:,3]-a[0,3]).max())),largest_step_energy_increase_J=float(max(0.,np.diff(a[:,3]).max())),
        final_kinetic_J=float(a[-1,1]),final_max_speed_m_s=float(speeds.max()),
        max_vertical_velocity_m_s=float(a[:,8].max()),contact_parameters=contact_params,solver_warning_counts=warnings.tolist(),
        physical_calibration=False)
    np.savez_compressed(output/'motion.npz',rows=a,qpos=states)
    (output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def summarize_transitions(folder):
    folder=Path(folder);events=json.loads((folder/'transition_events.json').read_text());births=json.loads((folder/'births.json').read_text())
    result={}
    for label in sorted({e['transition'] for e in events}):
        group=[e for e in events if e['transition']==label]
        result[label]=dict(count=len(group),sum_delta_kinetic_J=sum(e['delta']['kinetic_J'] for e in group),
            positive_kinetic_increments_J=sum(max(0.,e['delta']['kinetic_J']) for e in group),
            sum_delta_potential_J=sum(e['delta']['potential_J'] for e in group),
            max_potential_increment_J=max(e['delta']['potential_J'] for e in group))
    return dict(transitions=result,births=len(births),
        min_native_vertical_clearance_m=min((b['native_vertical_clearance_m'] for b in births),default=None),
        births_with_native_overlap=sum(b.get('birth_collision_probe',{}).get('penetrating_contacts',0)>0 for b in births),
        birth_collision_probe_available=bool(births) and all('birth_collision_probe' in b for b in births),
        interpretation='Instantaneous representation-transfer changes, not continuous actuator work or collision dissipation; potential relocation remains unclosed.')
