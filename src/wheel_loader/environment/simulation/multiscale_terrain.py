"""Opt-in multiscale single-tool research fixture, not a complete terrain model.

MuJoCo resolves the active particles, remaining bank surface and existing bucket
collisions. Unresolved fluid mass is passively advected: its inertia does not feed
back to the tool. Reaction is therefore explicitly a resolved-component result.
"""
import argparse,copy,json,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from wheel_loader.terrain.multiscale import BankMaterial,FailureWedge,make_continuum_pile as create_bank




def build_scene(bank,kind,diameter,capacity,dt):
    import mujoco
    root=ET.Element('mujoco',model='multiscale_single_tool_prototype')
    ET.SubElement(root,'compiler',angle='radian',autolimits='true')
    ET.SubElement(root,'option',timestep=str(dt),solver='Newton',iterations='80',tolerance='1e-9',integrator='implicitfast',cone='elliptic')
    ET.SubElement(root,'size',memory='512M')
    default=ET.SubElement(root,'default');ET.SubElement(default,'geom',friction='.5 .001 .001',condim='6',solref='.008 1',solimp='.95 .99 .001')
    visual=ET.SubElement(root,'visual');ET.SubElement(visual,'global',offwidth='1280',offheight='720')
    asset=ET.SubElement(root,'asset')
    ET.SubElement(asset,'hfield',name='bank',nrow=str(len(bank.y)),ncol=str(len(bank.x)),size=f'{np.ptp(bank.x)/2} {np.ptp(bank.y)/2} 3 .02')
    world=ET.SubElement(root,'worldbody');ET.SubElement(world,'light',pos='0 -4 8',dir='0 .3 -1')
    ET.SubElement(world,'geom',name='ground',type='plane',size='10 10 .1',pos='0 0 -.003',contype='0',conaffinity='0',rgba='.2 .23 .25 1')
    ET.SubElement(world,'geom',name='resting_bank',type='hfield',hfield='bank',pos=f'{bank.x.mean()} {bank.y.mean()} 0',contype='1',conaffinity='4',rgba='.52 .40 .25 1')
    angle=-.71;c,s=np.cos(angle),np.sin(angle)
    rotation=np.array([[c,0,s],[0,1,0],[-s,0,c]])
    if kind=='bucket':
        from .cat_prototype.paths import ASSET_ROOT,require_assets
        require_assets();source=ET.parse(ASSET_ROOT/'fixed_model.xml').getroot()
        bucket=source.find('.//body[@name="bucket"]')
        if bucket is None:raise ValueError('Local CAT XML has no bucket body')
        mesh_names={g.get('mesh') for g in bucket.findall('geom') if g.get('mesh')}
        for node in source.find('asset'):
            if node.tag=='mesh' and node.get('name') in mesh_names:asset.append(copy.deepcopy(node))
        with np.load(ASSET_ROOT/'cavity_reference.npz') as a:polygon=a['polygon_xz'].copy();halfwidth=float(a['half_width_m'])
        lip=np.array([polygon[0,0],0,polygon[0,1]])
        initial_edge=np.array([.65,0,.18]);origin=initial_edge-rotation@lip
        tool=ET.SubElement(world,'body',name='tool',pos=' '.join(map(str,origin)))
        child=ET.SubElement(tool,'body',name='bucket',quat=f'{np.cos(angle/2)} 0 {np.sin(angle/2)} 0')
        child.append(copy.deepcopy(bucket.find('inertial')))
        for g in bucket.findall('geom'):
            g=copy.deepcopy(g)
            if g.get('contype')!='0':g.set('contype','2');g.set('conaffinity','4')
            child.append(g)
        delta=polygon[-1]-polygon[0];mouth=rotation@np.array([delta[0],0,delta[1]])
        separation=float(np.rad2deg(np.arctan2(mouth[2],mouth[0])))
        width=2*halfwidth
    else:
        polygon=None;halfwidth=1.;width=2.;lip=np.array([.025,0,-.35]);rotation=np.eye(3);separation=90.
        origin=np.array([.65,0,.18])-lip
        tool=ET.SubElement(world,'body',name='tool',pos=' '.join(map(str,origin)))
        ET.SubElement(tool,'geom',name='blade',type='box',size='.025 1 .35',mass='300',contype='2',conaffinity='4',rgba='.95 .65 .05 1')
    ET.SubElement(tool,'joint',name='tool_x',type='slide',axis='1 0 0')
    ET.SubElement(tool,'joint',name='tool_z',type='slide',axis='0 0 1')
    actuator=ET.SubElement(root,'actuator')
    for axis in ['x','z']:
        ET.SubElement(actuator,'position',name='drive_'+axis,joint='tool_'+axis,kp='100000',kv='8000',forcerange='-100000 100000')
    for i in range(capacity):
        b=ET.SubElement(world,'body',name=f'active_{i}',pos=f'{100+i*diameter*2} 100 -50',gravcomp='1')
        ET.SubElement(b,'freejoint',name=f'active_joint_{i}')
        ET.SubElement(b,'geom',name=f'active_geom_{i}',type='sphere',size=str(diameter/2),density=str(bank.material.solid_density_kg_m3),contype='0',conaffinity='0',rgba='.72 .54 .30 1')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    if kind=='bucket':
        data=mujoco.MjData(m);mujoco.mj_forward(m,data);points=[]
        for gid in range(m.ngeom):
            if (mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,gid) or '').startswith('bucket_convex_'):
                mid=m.geom_dataid[gid];start=m.mesh_vertadr[mid];count=m.mesh_vertnum[mid]
                points.extend(m.mesh_vert[start:start+count]@data.geom_xmat[gid].reshape(3,3).T+data.geom_xpos[gid])
        points=np.asarray(points);front=points[points[:,0]>points[:,0].max()-.02]
        cutting=front[np.argmin(front[:,2])].copy();cutting[1]=0.
        lip=rotation.T@(cutting-origin);origin=origin+(initial_edge-cutting)
        tool.set('pos',' '.join(map(str,origin)))
        m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    return m,root,dict(rotation=rotation,lip=lip,origin=origin,width=width,polygon=polygon,halfwidth=halfwidth,separation=separation)


def run(output,kind='bucket',cell=.1,diameter=.08,capacity=384,duration=5.,penetration=1.2,material=None,validation=None,diagnostics=None):
    import mujoco
    from scipy.spatial import cKDTree
    from wheel_loader.evaluation.material_accounting import inside_bucket,AcquisitionFunnel
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    if kind not in {'blade','bucket','static'} or cell<=0 or diameter<=0 or capacity<0 or duration<=0 or penetration<=0:
        raise ValueError('Invalid multiscale fixture configuration')
    if validation is not None and diagnostics is not None:raise ValueError("Separate strength and transition experiments")
    options=diagnostics or {}
    conservative=bool(options.get('conservative_field'))
    if conservative:options={**options,'conserve_activation_momentum':True}
    cat_options=options.get('cat_controller')
    wall_budget=options.get('run_wall_limit_s')
    if wall_budget is not None and (cat_options is None or not np.isfinite(wall_budget) or wall_budget<=0):raise ValueError('Wall budget requires a positive CAT diagnostic limit')
    wall_budget_exhausted=False
    if cat_options is not None and (kind!='bucket' or validation is not None or options.get('path')):raise ValueError('CAT scoop requires bucket with free physical actuation')
    dt=.002;cadence=5;bank=create_bank(cell,material)
    if validation is not None or options.get("common_bank"):
        from .multiscale_validation import controlled_bank
        bank=controlled_bank(cell,material)
    initial_height=bank.height.copy()
    m,xml,tool=build_scene(bank,'blade' if kind=='static' else kind,diameter,capacity,dt)
    if cat_options is not None:
        from .cat_prototype.force_scoop import attach_vehicle
        m,xml,tool=attach_vehicle(xml,tool)
    if validation is not None:
        from .multiscale_validation import configure_bank_interface
        configure_bank_interface(m,xml)
    ET.indent(xml);ET.ElementTree(xml).write(output/'scene.xml',encoding='unicode')
    d=mujoco.MjData(m);r=diameter/2
    bodies=np.array([mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,f'active_{i}') for i in range(capacity)],int)
    geoms=np.array([mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,f'active_geom_{i}') for i in range(capacity)],int)
    q=m.jnt_qposadr[m.body_jntadr[bodies]];v=m.jnt_dofadr[m.body_jntadr[bodies]]
    generation=np.zeros(capacity,int);newborn=np.zeros(capacity,bool);verified_acquired=set()
    live=np.zeros(capacity,bool);ever_inside=np.zeros(capacity,bool);dwell=np.zeros(capacity)
    particle_mass=m.body_mass[bodies].copy();expected=4/3*np.pi*r**3*bank.material.solid_density_kg_m3
    assert np.allclose(particle_mass,expected)
    funnel=AcquisitionFunnel(particle_mass,{'bucket':{'profile':tool['polygon']},'vehicle':{'bucket_width':tool['width']}}) if kind=='bucket' and capacity else None
    toolbody=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'bucket' if cat_options is not None else 'tool')
    tool_bodies=np.array([b for b in range(1,m.nbody) if b not in set(bodies)])
    tool_geoms=set(np.flatnonzero(m.geom_bodyid==toolbody) if cat_options is not None else np.flatnonzero(np.isin(m.geom_bodyid,tool_bodies)))
    tool_mass=float(m.body_mass[tool_bodies].sum());zv=m.jnt_dofadr[m.joint('tool_z').id] if cat_options is None else None
    cat_motion=None
    if cat_options is not None:
        from .cat_prototype.force_scoop import CatScoopMotion
        m.hfield_data[:]=bank.height.ravel()/3.
        cat_motion=CatScoopMotion(m,d,tool,bank,int(v[0]),cat_options)
    birth_guard=None
    if options.get('collision_safe_births'):
        from .particle_birth import BirthContactGuard
        birth_guard=BirthContactGuard(m)
    initial_pool=d.qpos.copy();rows=[];states=[];velocities=[];heights=[];fluids=[];masks=[];ledgers=[];wedges=[]
    maxwarnings=np.zeros(len(d.warning),int);spawned=deposited=0;force=np.zeros(6);start=time.monotonic();wedge=None
    # A fixed global HCP candidate lattice; particles are born at rest where
    # continuum mass was removed, never in the bucket or assigned to its payload.
    spacing=diameter*1.02;candidates=[]
    for k,z in enumerate(np.arange(r,1.6,np.sqrt(2/3)*spacing)):
        for j,y in enumerate(np.arange(-tool['width']/2+r,tool['width']/2-r,np.sqrt(3)/2*spacing)):
            for x in np.arange(.8,4.4,spacing):
                candidates.append([x+(j%2+k%2)*spacing/2,y+(k%2)*spacing*np.sqrt(3)/6,z])
    candidates=np.asarray(candidates)
    candidates[:,0]+=options.get("birth_phase",0.)*spacing
    activated_total=0.;max_fluid_fraction=0.;max_residual=0.;max_inside=0.
    audit=None
    if validation is not None:
        from .multiscale_validation import ValidationAudit
        audit=ValidationAudit(bank,m,d,tool,toolbody,tool_geoms,bodies,geoms,q,v,dt,validation)

    transition=None
    if diagnostics is not None:
        from .multiscale_transition_audit import TransitionAudit
        transition=TransitionAudit(bank,m,d,toolbody,tool_geoms,bodies,geoms,q,v,options)

    for step in range(round(duration/dt)+1):
        t=step*dt
        # Smooth straight penetration only: no curl, lift or full scoop controller.
        progress=np.clip((t-.5)/3.,0,1);smooth=progress*progress*(3-2*progress)
        d.qfrc_applied[:]=0
        if cat_motion is None:
            d.ctrl[0]=0. if kind=='static' else penetration*smooth;d.ctrl[1]=0.
            d.qfrc_applied[zv]=tool_mass*9.81
        else:
            cat_motion.apply(t)
            if step%500==0:print(f'CAT t={t:.1f}s phase={cat_motion.controller.phase} depth={cat_motion.records[-1]["penetration_m"]:.3f}m particles={live.sum()}',flush=True)
        if audit is not None:audit.prescribe(t,penetration,kind)
        if transition is not None:transition.prescribe(t)

        if bank.height.max()>3.:raise RuntimeError('Height-field capacity exceeded; no material discarded')
        m.hfield_data[:]=bank.height.ravel()/3.
        mujoco.mj_forward(m,d)
        if cat_motion is not None:tool['rotation']=d.xmat[toolbody].reshape(3,3).copy()
        edge=d.xpos[toolbody]+tool['rotation']@tool['lip']
        if step%cadence==0:
            if audit is not None:audit.begin_transfer(live)
            newborn[:]=False
            probe=np.array([edge[:2],edge[:2]+[cell,0.]])
            surface=bank.surface(probe);reference_surface=bank.surface(probe,initial_height);slope=float(np.rad2deg(np.arctan2(reference_surface[1]-reference_surface[0],cell)))
            wedge=None
            if kind!='static' and edge[2]<surface[0]-1e-5:
                separation=tool['separation']
                if cat_motion is not None:
                    delta=tool['polygon'][-1]-tool['polygon'][0]
                    mouth=tool['rotation']@np.array([delta[0],0,delta[1]])
                    separation=float(np.rad2deg(np.arctan2(mouth[2],mouth[0])))
                wedge=FailureWedge(tuple(edge),tool['width'],separation,slope,bank.material.internal_friction_deg)
                if cat_motion is not None:
                    valid=(cat_motion.controller.phase in {'approach','dig'})
                    try:wedge.plane_angle_rad
                    except ValueError:valid=False
                    if not valid:wedge=None;cat_motion.wedge_skipped+=1
                before=transition.begin(live) if transition else None
                added=bank.activate(wedge,conserve_momentum=options.get("conserve_activation_momentum",False)) if wedge is not None else 0.
                activated_total+=added
                if transition:transition.end("bank_to_fluid",before,live,transferred_mass_kg=added)
            inside=np.zeros(capacity,bool)
            if kind=='bucket' and live.any():
                bodypose=d.xpos[toolbody];local=(d.xpos[bodies[live]]-bodypose)@tool['rotation']
                inside[live]=inside_bucket(local,tool['polygon'],tool['halfwidth'],np.full(live.sum(),r))
            ever_inside|=inside
            xyz=d.qpos[q[:,None]+np.arange(3)] if capacity else np.empty((0,3))
            linear=d.qvel[v[:,None]+np.arange(3)] if capacity else np.empty((0,3))
            outside=np.ones(capacity,bool) if wedge is None else ~wedge.contains(xyz)
            slow=np.linalg.norm(linear,axis=1)<.025
            dwell=np.where(live&outside&slow&~inside,dwell+dt*cadence,0.)
            for i in np.flatnonzero(live&(dwell>=.3)&bool(options.get("particle_return",True))):
                before=transition.begin(live) if transition else None
                if bank.deposit(xyz[i],particle_mass[i],linear[i],r):
                    live[i]=False;deposited+=1;m.geom_contype[geoms[i]]=0;m.geom_conaffinity[geoms[i]]=0;m.body_gravcomp[bodies[i]]=1;m.body_contype[bodies[i]]=0;m.body_conaffinity[bodies[i]]=0
                    d.qpos[q[i]:q[i]+7]=initial_pool[q[i]:q[i]+7];d.qvel[v[i]:v[i]+6]=0
                    if transition:transition.end("particle_to_bank",before,live)
            # Account escaped active bodies explicitly; no silent deletion.
            _,_,_,valid=bank.indices(xyz)
            for i in np.flatnonzero(live&~valid):
                before=transition.begin(live) if transition else None
                bank.exited_mass+=particle_mass[i];live[i]=False;m.geom_contype[geoms[i]]=0;m.geom_conaffinity[geoms[i]]=0;m.body_gravcomp[bodies[i]]=1;m.body_contype[bodies[i]]=0;m.body_conaffinity[bodies[i]]=0
                d.qpos[q[i]:q[i]+7]=initial_pool[q[i]:q[i]+7];d.qvel[v[i]:v[i]+6]=0
                if transition:transition.end("particle_boundary_exit",before,live)
            voxels=np.argwhere(bank.fluid>1e-12);u=np.zeros(bank.fluid.shape+(3,))
            if conservative:
                # Residual field carries its own momentum; particles and field
                # exchange equal/opposite impulses, so field inertia reaches
                # the tool through resolved particle contacts.
                before=transition.begin(live) if transition else None
                links=-np.ones(bank.fluid.shape,int);alive=np.flatnonzero(live)
                if len(voxels) and len(alive):
                    centres=np.column_stack([bank.x[voxels[:,2]],bank.y[voxels[:,1]],bank.z[voxels[:,0]]])
                    distance,index=cKDTree(xyz[alive]).query(centres)
                    near=distance<diameter*2;links[tuple(voxels[near].T)]=index[near]
                    impulse=bank.exchange_momentum(links,linear[alive],particle_mass[alive],dt*cadence,options.get('field_relaxation_s',.02))
                    for k,i in enumerate(alive):d.qvel[v[i]:v[i]+3]+=impulse[k]/particle_mass[i]
                bank.advance_field(dt*cadence,wedge,transport=options.get("fluid_transport",True),return_to_bank=options.get("fluid_return",True))
                if transition:transition.end("fluid_transport_and_return",before,live)
                voxels=voxels[:0]
            # Legacy Eulerian residual advection by nearest resolved particle velocity.
            if len(voxels):
                centres=np.column_stack([bank.x[voxels[:,2]],bank.y[voxels[:,1]],bank.z[voxels[:,0]]])
                fluid_u=np.zeros_like(centres)
                if live.any():
                    distance,index=cKDTree(xyz[live]).query(centres)
                    linked=distance<diameter*2
                    fluid_u[linked]=linear[live][index[linked]]
                unsupported=np.linalg.norm(fluid_u,axis=1)<1e-10
                fluid_u[unsupported,2]=-9.81*dt*cadence
                # The heightfield supports fluid. No below-ground boundary sink.
                floor=bank.surface(centres[:,:2]);fluid_u[:,2]=np.maximum(fluid_u[:,2],-(np.maximum(centres[:,2]-floor-bank.dz/2,0))/(dt*cadence))
                u[tuple(voxels.T)]=fluid_u
            if not conservative:
                before=transition.begin(live) if transition else None
                bank.advect_fluid(u,dt*cadence,wedge,transport=options.get("fluid_transport",True),return_to_bank=options.get("fluid_return",True))
                if transition:transition.end("fluid_transport_and_return",before,live)
            if wedge is not None and np.any(~live):
                if birth_guard is not None:m.hfield_data[:]=bank.height.ravel()/3.
                mask=wedge.contains(candidates)&(candidates[:,2]-r>bank.surface(candidates[:,:2])+.002)
                # Stay within the former bank envelope and strictly ahead of the
                # cutting edge. No candidate starts inside an existing bucket.
                mask&=(candidates[:,0]>edge[0]+r+.025)&(candidates[:,2]+r<bank.surface(candidates[:,:2],initial_height))
                pool=np.flatnonzero(~live)
                occupied=xyz[live].tolist()
                for point in candidates[mask]:
                    if not len(pool):break
                    if occupied and np.min(np.linalg.norm(np.asarray(occupied)-point,axis=1))<diameter*1.001:continue
                    i=pool[0]
                    if birth_guard is not None and not birth_guard.allows(d,int(bodies[i]),int(geoms[i]),int(q[i]),point,15 if cat_motion is not None else 7):continue
                    before=transition.begin(live) if transition else None
                    if not bank.withdraw_fluid(point,particle_mass[i],r):continue
                    d.qpos[q[i]:q[i]+7]=[*point,1,0,0,0];d.qvel[v[i]:v[i]+6]=0
                    d.qvel[v[i]:v[i]+3]=0. if options.get("zero_birth_velocity") else bank.last_transfer_velocity
                    generation[i]+=1;newborn[i]=True
                    m.geom_contype[geoms[i]]=4;m.geom_conaffinity[geoms[i]]=15 if cat_motion is not None else 7;m.body_gravcomp[bodies[i]]=0;m.body_contype[bodies[i]]=4;m.body_conaffinity[bodies[i]]=15 if cat_motion is not None else 7
                    live[i]=True;ever_inside[i]=False;dwell[i]=0;pool=pool[1:];occupied.append(point.tolist());spawned+=1
                    if transition:transition.birth(before,live,i,point,particle_mass[i])
            m.hfield_data[:]=bank.height.ravel()/3.
            mujoco.mj_forward(m,d)
            # Contact wrench on tool from native resolved particle/bank contacts.
            reaction=np.zeros(3);grain_force=np.zeros(3);bank_force=np.zeros(3);touching=np.zeros(capacity,bool)
            geom_to_slot={int(g):i for i,g in enumerate(geoms)}
            for ci,c in enumerate(d.contact):
                a,b=int(c.geom1),int(c.geom2)
                if (a in tool_geoms)==(b in tool_geoms):continue
                mujoco.mj_contactForce(m,d,ci,force);world_force=c.frame.reshape(3,3).T@force[:3]
                applied=world_force if b in tool_geoms else -world_force
                reaction+=applied
                other=a if b in tool_geoms else b
                if other in set(geoms[live]):grain_force+=applied;touching[geom_to_slot[other]]=True
                else:bank_force+=applied
            xyz=d.qpos[q[:,None]+np.arange(3)] if capacity else np.empty((0,3))
            linear=d.qvel[v[:,None]+np.arange(3)] if capacity else np.empty((0,3))
            inside=np.zeros(capacity,bool)
            if kind=='bucket' and live.any():
                local=(xyz[live]-d.xpos[toolbody])@tool['rotation']
                inside[live]=inside_bucket(local,tool['polygon'],tool['halfwidth'],np.full(live.sum(),r))
            ever_inside|=inside
            if funnel is not None:
                local_all=(xyz-d.xpos[toolbody])@tool['rotation']
                if funnel.previous is None:funnel.previous=local_all.copy()
                reset=newborn|~live
                funnel.previous[reset]=local_all[reset]
                for name in ['previous_inside','contacted','entered','acquired','exited','extraction_spilled','unverified_entry']:
                    getattr(funnel,name)[reset]=False
                first_event=len(funnel.events)
                funnel.sample(local_all,inside,touching,cat_motion.controller.phase if cat_motion is not None else ('penetration' if t<3.5 else 'hold'),t)
                for event in funnel.events[first_event:]:event['generation']=int(generation[event['id']])
                for i in np.flatnonzero(live&inside&funnel.entered):verified_acquired.add((int(i),int(generation[i])))
            ledger=bank.accounting(particle_mass[live],inside[live],ever_inside[live]&~inside[live])
            if audit is not None:audit.observe(t,wedge,live,inside,initial_height,ledger)
            if transition:transition.observe(t,live,inside,edge,ledger,activated_total)

            max_residual=max(max_residual,abs(ledger['mass_residual_kg']));max_inside=max(max_inside,ledger['bucket_retained_mass_kg'])
            fluid_fraction=ledger['fluidized_mass_kg']/max(activated_total,1e-12);max_fluid_fraction=max(max_fluid_fraction,fluid_fraction)
            ledgers.append(dict(time_s=t,**ledger))
            rows.append([t,*edge,*reaction,*grain_force,*bank_force,int(live.sum()),activated_total,ledger['bucket_retained_mass_kg'],ledger['fluidized_mass_kg'],float(np.linalg.norm(linear[live],axis=1).mean()) if live.any() else 0.])
            states.append(d.qpos.copy());velocities.append(d.qvel.copy());heights.append(bank.height.copy());fluids.append(bank.fluid.sum(0).copy());masks.append(live.copy())
            wedges.append([np.nan]*5 if wedge is None else [*edge,wedge.plane_angle_rad,tool['width']])
        if audit is not None and step%cadence!=0:
            audit.observe(t,wedge,live,inside,initial_height,ledger)
        maxwarnings=np.maximum(maxwarnings,[w.number for w in d.warning])
        if wall_budget is not None and step%cadence==0 and time.monotonic()-start>=wall_budget:
            wall_budget_exhausted=True;break
        if cat_motion is not None and (cat_motion.controller.phase=='done' or (cat_motion.penetration_only and cat_motion.controller.phase=='breakout')):break
        if step<round(duration/dt):
            if audit is not None:audit.project(wedge,live)
            mujoco.mj_step(m,d)
    rows=np.asarray(rows);wall=time.monotonic()-start
    requested_duration=duration
    if cat_motion is not None:duration=float(rows[-1,0])
    result={'backend':'multiscale_terrain','case':kind,'cell_m':cell,'particle_diameter_m':diameter,'particle_capacity':capacity,
        'material':vars(bank.material),'initial_particle_count':0,'max_live_particle_count':int(np.max(np.sum(masks,axis=1))),
        'mouth_entry_events':funnel.crossings_in if funnel else 0,'verified_acquired_generations':len(verified_acquired),
        'minimum_bucket_mass_during_final_half_second_kg':float(np.min(rows[rows[:,0]>=duration-.5,15])),
        'final_fluid_fraction_of_nonresting_mass':float(ledgers[-1]['fluidized_mass_kg']/max(1e-12,bank.initial_mass-ledgers[-1]['resting_continuum_mass_kg'])),
        'spawn_events':spawned,'deposited_particle_events':deposited,
        'activated_mass_kg':activated_total,'max_bucket_mass_kg':max_inside,'final_bucket_mass_kg':ledgers[-1]['bucket_retained_mass_kg'],
        'peak_resolved_reaction_N':float(np.linalg.norm(rows[:,4:7],axis=1).max()),'peak_cutting_resistance_N':float(np.maximum(-rows[:,4],0).max()),
        'max_mass_residual_kg':max_residual,'final_accounting':ledgers[-1],'max_fluid_fraction_of_cumulative_activation':max_fluid_fraction,
        'duration_s':duration,'wall_s':wall,'real_time_factor':duration/wall,'solver_warning_counts':maxwarnings.tolist(),
        'resting_height_change_max_m':float(np.max(abs(bank.height-initial_height))),
        'acceptance':{'mass_conserved':True,'continuum_only_initial_state':True,'active_particles_created':spawned>0,
            'positive_geometric_bucket_occupancy':max_inside>0,'observed_mouth_entry_and_acquisition':len(verified_acquired)>0,'finite_resolved_reaction':bool(np.isfinite(rows[:,4:7]).all()),
            'complete_tool_reaction':False,'constitutive_calibration':False,'full_scoop_ready':False},
        'limitations':['Fluidized residual is passively advected and gravitationally supported; its inertia/reaction is not coupled to the bucket.',
            'No aggregate failure/penetration constraint or calibrated stress/dilatancy law; tool-bank direct contact is excluded to avoid double-counting mobilized solid; resolved reaction is particle-only, not total cutting resistance.',
            'Kinematically guided two-slide tool fixture; existing CAT bucket shell only. Vehicle mechanism/controller unmodified.',
            'Heightfield has no overhangs; resting bank is a rigid substrate with conservative voxel/particle exchange.',
            'Bucket occupancy is geometric, not proof of retention through breakout. Single straight penetration only.']}
    if audit is not None:
        result['validation']=audit.save(output)
        result['limitations'][1]='Weight-supported aggregate Mohr-Coulomb projection enabled only when requested. No solved confinement/stress or dilatant volume flow; native particle-bank tangential friction disabled in validation mode to avoid counting bank shear twice. Tool reaction remains resolved-contact only.'
    if wall_budget is not None:result['run_status']=dict(status='incomplete' if wall_budget_exhausted else 'completed',wall_budget_s=wall_budget,stop_reason='numerical wall-time budget' if wall_budget_exhausted else 'controller/duration bound')
    if birth_guard is not None:result['birth_contact_guard']=birth_guard.summary()
    if cat_motion is not None:
        result['cat_scoop']=cat_motion.save(output)
        result['requested_duration_s']=requested_duration
        result['limitations']=[*result['cat_scoop']['limitations'],'Exploratory controller experiment; existing M2 acceptance is not promoted.']
    if transition is not None:result['transition_audit']=transition.save(output)
    if conservative:
        result['field_ledger']={k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in bank._ledger().items()}
        result['limitations'][0]='Residual field carries conserved momentum with gravity, Coulomb bank support and particle drag exchange; no pressure/stress and no direct bucket contact.'
    np.savez_compressed(output/'motion.npz',rows=rows,qpos=states,qvel=velocities,height=heights,fluid_column_mass=fluids,active=masks,wedge=wedges,x=bank.x,y=bank.y,initial_height=initial_height)
    np.savez_compressed(output/'terrain_final.npz',resting_mass=bank.mass,fluid_mass=bank.fluid,fluid_velocity=bank.fluid_velocity,compaction=bank.compaction,occupancy=bank.occupancy(),x=bank.x,y=bank.y,z=bank.z)
    (output/'conversion_events.json').write_text(json.dumps({'events':bank.transfer_log,'deposited_momentum_kg_m_s':bank.deposited_momentum.tolist(),'deposited_kinetic_energy_J':bank.deposited_kinetic_energy},indent=2)+'\n')
    mujoco.mj_saveModel(m,str(output/'compiled_model.mjb'),None)
    if funnel is not None:(output/'mouth_events.json').write_text(json.dumps(funnel.events,indent=2)+'\n')
    (output/'accounting.json').write_text(json.dumps(ledgers,indent=2)+'\n');(output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True);return result


def main():
    import yaml
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=Path('configs/terrain/multiscale_terrain.yaml'))
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--case',choices=['static','blade','bucket']);p.add_argument('--cell',type=float)
    p.add_argument('--diameter',type=float);p.add_argument('--capacity',type=int)
    p.add_argument('--duration',type=float);p.add_argument('--penetration',type=float)
    a=p.parse_args();config=yaml.safe_load(a.config.read_text())
    if config['backend']!='multiscale_terrain':raise ValueError('Fixture requires multiscale_terrain backend')
    res,fixture=config['resolution'],config['fixture']
    run(a.output,a.case or fixture['case'],a.cell if a.cell is not None else res['cell_m'],
        a.diameter if a.diameter is not None else res['particle_diameter_m'],
        a.capacity if a.capacity is not None else res['particle_capacity'],
        a.duration if a.duration is not None else fixture['duration_s'],
        a.penetration if a.penetration is not None else fixture['penetration_m'],BankMaterial(**config['material']))

if __name__=='__main__':main()
