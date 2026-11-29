"""Matched no-loader settling audit of the existing CAT pile. No parameter tuning."""
import argparse, copy, hashlib, json, time
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

from .paths import ASSET_ROOT as BASE

def prepare(out,radius=.10):
    source=BASE/'loaded_model.xml'
    root=ET.parse(source).getroot()
    for tag in ('actuator','equality','contact'):
        node=root.find(tag)
        if node is not None:root.remove(node)
    world=root.find('worldbody')
    for node in list(world):
        if node.tag=='body' and not node.get('name','').startswith('grain_'):world.remove(node)
    if radius!=.10:
        from wheel_loader.terrain.bed import ScoopPile
        original_grains=world.findall('body')
        template=copy.deepcopy(original_grains[0])
        target=sum(4/3*np.pi*float(b.find('geom').get('size'))**3*2590 for b in original_grains)
        base=ScoopPile(height_m=.65,width_m=2.5,crest_length_m=.4,slope_deg=30,radius_m=.10,max_particles=2000)
        bulk=target/base.volume_m3
        pile=ScoopPile(height_m=.65,width_m=2.5,crest_length_m=.4,slope_deg=30,radius_m=radius,max_particles=2000,
            target_bulk_density_kg_m3=bulk,target_packing_fraction=bulk/2590)
        xyz,radii=pile.generate()
        for node in original_grains:world.remove(node)
        for i,(pos,r) in enumerate(zip(xyz,radii)):
            body=copy.deepcopy(template);body.set('name',f'grain_{i}')
            body.set('pos',' '.join(f'{x:.12g}' for x in pos+[15.,-2.5,0.]))
            body.find('geom').set('name',f'grain_geom_{i}');body.find('geom').set('size',str(r));world.append(body)
    assets=root.find('asset')
    for node in list(assets):
        if node.tag=='mesh':assets.remove(node)
    path=out/'soil_only.xml';ET.indent(root);ET.ElementTree(root).write(path,encoding='unicode')
    original=mujoco.MjModel.from_xml_path(str(source));model=mujoco.MjModel.from_xml_path(str(path))
    count=sum(b.get('name','').startswith('grain_') for b in world.findall('body'))
    for i in range(count):
        name=f'grain_geom_{i}';a=mujoco.mj_name2id(original,mujoco.mjtObj.mjOBJ_GEOM,name if radius==.10 else 'grain_geom_0');b=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name)
        assert min(a,b)>=0
        for field in (('geom_size',) if radius==.10 else ())+('geom_friction','geom_solref','geom_solimp','geom_condim'):
            assert np.array_equal(getattr(original,field)[a],getattr(model,field)[b]),field
        if radius==.10:
            assert np.array_equal(original.body_pos[original.geom_bodyid[a]],model.body_pos[model.geom_bodyid[b]])
            assert original.body_mass[original.geom_bodyid[a]]==model.body_mass[model.geom_bodyid[b]]
    return model,hashlib.sha256(source.read_bytes()).hexdigest()

def run(out,duration=20,radius=.10):
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    m,source_hash=prepare(out,radius);d=mujoco.MjData(m)
    bodies=np.arange(1,m.nbody);geoms=np.array([np.flatnonzero(m.geom_bodyid==b)[0] for b in bodies])
    q=m.jnt_qposadr[m.body_jntadr[bodies]];v=m.jnt_dofadr[m.body_jntadr[bodies]]
    radii=m.geom_size[geoms,0];mass=m.body_mass[bodies]
    geom_index={int(g):i for i,g in enumerate(geoms)}
    rows=[];xyz=[];vel=[];qpos=[];qvel=[];friction={};start=time.monotonic();warnings=np.zeros(len(d.warning),int)
    steps=round(duration/m.opt.timestep)
    for step in range(steps+1):
        mujoco.mj_forward(m,d)
        warnings=np.maximum(warnings,[w.number for w in d.warning])
        if step%1000==0:print(f'physical t={d.time:.2f}s',flush=True)
        if step%20==0:
            pos=d.qpos[q[:,None]+np.arange(3)];linear=d.qvel[v[:,None]+np.arange(3)];angular=d.qvel[v[:,None]+np.arange(3,6)]
            speed=np.linalg.norm(linear,axis=1);degree=np.zeros(len(bodies),int);gg=gf=0;fmax=0.;penetration=0.;force=np.zeros(6)
            for index,c in enumerate(d.contact):
                a=geom_index.get(int(c.geom1));b=geom_index.get(int(c.geom2))
                mujoco.mj_contactForce(m,d,index,force)
                fn=max(0.,float(force[0]));fmax=max(fmax,fn);penetration=max(penetration,max(0.,-float(c.dist)))
                kind='grain_grain' if a is not None and b is not None else 'grain_floor'
                friction[kind]=c.friction.tolist()
                if fn<=1e-6:continue
                if a is not None and b is not None:degree[a]+=1;degree[b]+=1;gg+=1
                elif a is not None or b is not None:gf+=1
            ke=float((.5*mass*(linear**2).sum(1)).sum()+(.5*m.body_inertia[bodies]*(angular**2)).sum())
            rows.append([d.time,np.max(pos[:,2]+radii),np.quantile(speed,.95),mass[speed>.01].sum()/mass.sum(),gg,gf,np.mean(degree==0),np.mean(degree),ke,fmax,penetration])
            xyz.append(pos.copy());vel.append(linear.copy());qpos.append(d.qpos.copy());qvel.append(d.qvel.copy())
        if step<steps:mujoco.mj_step(m,d)
    wall=time.monotonic()-start;rows=np.array(rows);xyz=np.array(xyz)
    initial=xyz[0];delta=initial[:,None,:]-initial[None,:,:];gaps=np.linalg.norm(delta,axis=2)-radii[:,None]-radii[None,:];np.fill_diagonal(gaps,np.inf)
    nn=gaps.min(1)
    result={'source':'Existing CAT loaded_model.xml; vehicle, actuators, equalities and vehicle exclusions removed; floor/contact settings unchanged; baseline grains exact, optional resolution release regenerated',
        'source_sha256':source_hash,'nominal_radius_m':radius,'resolution_status':'Exact baseline release' if radius==.10 else 'Same release envelope and target bulk mass; nearest whole-particle mass, no contact tuning','duration_s':duration,'wall_s':wall,'particles':len(bodies),'mass_kg':float(mass.sum()),
        'solid_volume_m3':float((4/3*np.pi*radii**3).sum()),'initial_height_m':float(rows[0,1]),'final_height_m':float(rows[-1,1]),
        'final_speed_p95_m_s':float(rows[-1,2]),'final_moving_mass_fraction_above_10mm_s':float(rows[-1,3]),
        'final_grain_grain_loadbearing_contacts':int(rows[-1,4]),'final_grain_floor_loadbearing_contacts':int(rows[-1,5]),
        'final_no_loadbearing_grain_neighbor_fraction':float(rows[-1,6]),'final_mean_grain_neighbors':float(rows[-1,7]),
        'initial_nearest_surface_gap_min_m':float(nn.min()),'initial_nearest_surface_gap_median_m':float(np.median(nn)),
        'initial_overlap_pairs':int(np.count_nonzero(np.triu(gaps<0,1))),
        'peak_contact_overlap_m':float(rows[:,10].max()),'effective_contact_friction':friction,'solver_warning_counts':warnings.tolist(),
        'initial_xy_span_m':np.ptp(initial[:,:2],axis=0).tolist(),'final_xy_span_m':np.ptp(xyz[-1,:,:2],axis=0).tolist(),
        'status':'Uncalibrated settling diagnostic, not material acceptance',
        'mass_accounting':'All free bodies retained; no culling, assigned payload or boundary deletion',
        'columns':['time_s','height_m','speed_p95_m_s','moving_mass_fraction','grain_grain_loadbearing_contacts','grain_floor_loadbearing_contacts','isolated_grain_fraction','mean_grain_degree','kinetic_energy_J','max_normal_force_N','max_contact_overlap_m']}
    np.savez_compressed(out/'motion.npz',rows=rows,xyz=xyz,linear_velocity=vel,qpos=qpos,qvel=qvel,radii=radii,mass=mass)
    mujoco.mj_saveModel(m,str(out/'compiled_model.mjb'),None)
    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--duration',type=float,default=20);p.add_argument('--radius',type=float,default=.10);a=p.parse_args();run(a.output,a.duration,a.radius)
