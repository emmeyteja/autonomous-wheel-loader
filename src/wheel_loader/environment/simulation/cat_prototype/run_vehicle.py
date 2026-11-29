"""Finite cylinder-force and tire-torque experiments for local CAD candidate."""
import argparse,json,time
from pathlib import Path
import numpy as np
import mujoco
from .paths import RUN_ROOT

def smooth(t):
    t=np.clip(t,0,1);return t*t*(3-2*t)

def angles(t):
    # Staging only; the force controller receives cylinder extensions.
    # Curl first, then lower the boom, avoiding the ground during setup.
    if t<4:return 0.,-.8*smooth(t/4)
    if t<8:return .35*smooth((t-4)/4),-.8
    if t<11:return .35,-.8-.35*smooth((t-8)/3)
    if t<15:return .35-.55*smooth((t-11)/4),-1.15
    if t<18:return -.2,-1.15
    if t<22:return -.2,-1.15+.6*smooth((t-18)/4)
    return -.2,-.55

def run(kind='fixed',duration=24,output=None,penetration_depth=1.0):
    from .vehicle import build,strokes,PARTS,P,BASE
    out=Path(output) if output else RUN_ROOT/('run_'+kind)
    if out.exists():raise FileExistsError(f"Refusing to overwrite an existing run: {out}")
    out.mkdir(parents=True)
    fixed=kind=='fixed'
    m,path=build(fixed=fixed,material='gravel' if kind=='scoop' else None)
    d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    nj=lambda n:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)
    nb=lambda n:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,n)
    na=lambda n:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
    names=['liftL','liftR','curlL','curlR'];acts=[na(n) for n in names]
    js=[nj(n+'_slider') for n in names];qs=m.jnt_qposadr[js];vs=m.jnt_dofadr[js]
    waist=nj('articulation');aq=m.jnt_qposadr[waist];av=m.jnt_dofadr[waist]
    wheel_names=['rear_wheelL','rear_wheelR','front_wheelL','front_wheelR']
    wheels=[nj(n+'_spin') for n in wheel_names];wvs=m.jnt_dofadr[wheels]
    bucket=nb('bucket');rear=nb('rear')
    front=nb('front');front_wheels=[nb('front_wheelL'),nb('front_wheelR')]
    local=next(p for p in PARTS if p['part']=='Bucket')['v']-P['bucket']
    grain_bodies=np.array([i for i in range(m.nbody) if (mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,i) or '').startswith('grain_')],dtype=int)
    material_records=[];active_records=[];contacted=np.zeros(len(grain_bodies),bool)
    if len(grain_bodies):
        from wheel_loader.evaluation.material_accounting import MaterialAccounting,AcquisitionFunnel,inside_bucket
        cavity=np.load(BASE/'cavity_reference.npz');profile=cavity['polygon_xz'];halfwidth=float(cavity['half_width_m'])
        ledger=MaterialAccounting(m.body_mass[grain_bodies]);initial_xyz=d.xpos[grain_bodies].copy()
        grain_geoms=np.array([np.where(m.geom_bodyid==i)[0][0] for i in grain_bodies]);radii=m.geom_size[grain_geoms,0]
        funnel=AcquisitionFunnel(m.body_mass[grain_bodies],{'bucket':{'profile':profile},'vehicle':{'bucket_width':2*halfwidth}})
        grain_lookup={b:i for i,b in enumerate(grain_bodies)}
        vehicle_nv=int(m.jnt_dofadr[m.body_jntadr[grain_bodies[0]]])
    else:vehicle_nv=m.nv
    tlist=[];qpos=[];qvel=[];forces=[];states=[];errors=[];phases=[];refs=[]
    wall_started=time.monotonic();maxres=0.;minclear=100.;peakcontact=0.;maxwarnings=np.zeros(len(d.warning),dtype=int)
    stage='prepare';entered=0.;path_progress=0;steer_reference=0.;pile_face_x=None;actual_curl_depth=None
    def route(side,reverse=False):
        u=np.linspace(0,1,121)
        # Respect this candidate's wheelbase and articulation-limited radius.
        shape=u**3*(10-15*u+6*u*u)
        p=np.column_stack((10*u,side*2.5*shape))
        if reverse:return p[::-1].copy()
        slope=side*.25*30*u*u*(1-u)**2
        second=side*.025*60*u*(1-u)*(1-2*u)
        curvature=second/(1+slope*slope)**1.5
        heading=np.arctan(slope);lr=1.7955;lf=1.7195
        delta=np.arctan(curvature*lr)+np.arcsin(np.clip(curvature*lf/np.sqrt(1+(curvature*lr)**2),-1,1))
        p+=np.column_stack((lr*np.cos(heading)+lf*np.cos(heading+delta),
                            lr*np.sin(heading)+lf*np.sin(heading+delta)))
        return p
    path_points=route(-1)
    stages=['prepare','forward right','penetrate','curl','lift','reverse right','forward left','dump','reverse left','stabilize']
    visited=[stage]
    for step in range(round(duration/m.opt.timestep)+1):
        t=float(d.time)
        elapsed=t-entered
        tracking=(d.xpos[front_wheels,:2].mean(0) if stage.startswith('forward') else d.xpos[rear,:2])
        if not fixed:
            nextstage=None
            if stage=='prepare' and elapsed>=8:
                if len(grain_bodies):
                    xyz=d.xpos[grain_bodies]
                    upper=(xyz[:,2]>1.8*np.median(radii))&(abs(xyz[:,1]+2.5)<halfwidth)
                    if np.any(upper):pile_face_x=float(np.min(xyz[upper,0]-radii[upper]))
                nextstage='forward right'
            elif stage in ('forward right','reverse right','forward left','reverse left'):
                material_contact=(stage=='forward right' and len(grain_bodies)>0 and any(
                    (m.geom_bodyid[c.geom1]==bucket and m.geom_bodyid[c.geom2] in grain_lookup)
                    or (m.geom_bodyid[c.geom2]==bucket and m.geom_bodyid[c.geom1] in grain_lookup)
                    for c in d.contact[:d.ncon]))
                # The pile may resist travel before the geometric approach
                # endpoint. Actual bucket/material contact must start the entry
                # stage instead of waiting forever for an unreachable waypoint.
                if material_contact:nextstage='penetrate'
                elif np.linalg.norm(tracking-path_points[-1])<.35:
                    nextstage=stages[stages.index(stage)+1]
            elif stage in ('penetrate','curl','lift','dump','stabilize'):
                lip=d.xpos[bucket]+d.xmat[bucket].reshape(3,3)@np.array([profile[0,0],0,profile[0,1]]) if len(grain_bodies) else None
                depth=(float(lip[0]-pile_face_x) if pile_face_x is not None else None)
                entry_finished=(depth>=penetration_depth or elapsed>=14) if depth is not None else elapsed>=6
                if (entry_finished if stage=='penetrate' else elapsed>={'curl':3,'lift':4,'dump':4,'stabilize':2}[stage]):
                    if stage=='penetrate':actual_curl_depth=depth
                    nextstage=stages[stages.index(stage)+1] if stage!='stabilize' else 'done'
            if nextstage:
                stage=nextstage;entered=t;elapsed=0.;visited.append(stage);path_progress=0
                print(f't={t:.3f}s stage={stage}',flush=True)
                if stage=='reverse right':path_points=route(-1,True)
                elif stage=='forward left':path_points=route(1)
                elif stage=='reverse left':path_points=route(1,True)
            if stage=='done':break
        # Reference conversion occurs at control cadence, never sets actual qpos.
        if step%5==0:
            if fixed:a,b=angles(t)
            elif stage=='prepare':
                a,b=angles(elapsed)
                if elapsed>=4:a=.39*smooth((elapsed-4)/4)
            elif stage in ('forward right','penetrate'):a,b=.39,-.8
            elif stage=='curl':a,b=.39,-.8-.35*smooth(elapsed/3)
            elif stage=='lift':a,b=.39-.59*smooth(elapsed/4),-1.15
            elif stage in ('reverse right','forward left'):a,b=-.2,-1.15
            elif stage=='dump':a,b=-.2,-1.15+.85*smooth(elapsed/4)
            elif stage=='reverse left':a,b=-.2,-.3
            else:a,b=-.2,-.3
            ext,r=strokes(a,b)
            goal=ext[[0,0,1,1]]
        if step%5==0:
            # Quasistatic linkage gravity compensation; actuator outputs remain
            # finite cylinder forces. Ignore floating-base equilibrium rows.
            eq=np.asarray(d.efc_type[:d.nefc])==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
            if mujoco.mj_isSparse(m):
                J=np.zeros((int(eq.sum()),vehicle_nv))
                for row,k in enumerate(np.flatnonzero(eq)):
                    row_start=int(d.efc_J_rowadr[k]);count=int(d.efc_J_rownnz[k])
                    cols=d.efc_J_colind[row_start:row_start+count];vals=d.efc_J[row_start:row_start+count]
                    mask=cols<vehicle_nv;J[row,cols[mask]]=vals[mask]
            else:J=d.efc_J.reshape(d.nefc,m.nv)[eq,:vehicle_nv]
            A=np.zeros((vehicle_nv,m.nu))
            for k in range(m.nu):
                j=m.actuator_trnid[k,0];A[m.jnt_dofadr[j],k]=m.actuator_gear[k,0]
            offset=0 if fixed else 6
            balance=np.column_stack((A,J.T))[offset:]
            feed=np.linalg.lstsq(balance,d.qfrc_bias[offset:vehicle_nv],rcond=1e-10)[0][:m.nu]
        effort=np.clip(feed[acts]+8e6*(goal-d.qpos[qs])-3e5*d.qvel[vs],-140000,140000)
        d.ctrl[acts]=effort
        steer=0.;speed=0.;phase='linkage sweep'
        if not fixed:
            phase=stage
            if stage in ('forward right','reverse right','forward left','reverse left'):
                tracking=(d.xpos[front_wheels,:2].mean(0) if stage.startswith('forward') else d.xpos[rear,:2])
                distances=np.linalg.norm(path_points-tracking,axis=1)
                path_progress=max(path_progress,int(np.argmin(distances)))
                target_index=path_progress
                while target_index<len(path_points)-1 and np.linalg.norm(path_points[target_index]-tracking)<2.4:
                    target_index+=1
                delta=path_points[target_index]-tracking
                # Track the leading axle in each travel direction. Rear-frame
                # feedback during forward articulation has an inverse transient.
                R=d.xmat[front if stage.startswith('forward') else rear].reshape(3,3)
                heading=np.arctan2(R[1,0],R[0,0])
                local_y=delta@np.array([-np.sin(heading),np.cos(heading)])
                curvature=2*local_y/max(delta@delta,.3)
                steer=float(np.clip(np.arctan(3.515*curvature),-.6,.6))
                speed=(.85 if 'forward' in stage else -.85)*min(1.,max(.18,np.linalg.norm(path_points[-1]-tracking)/5))
            elif stage=='penetrate':speed=.25
            elif stage=='curl':speed=.12
            # Same sign wheel convention, ground interaction decides the travel.
            target=speed/.807
            for n,ix in zip(wheel_names,wvs):
                side=1 if n.endswith('L') else -1
                y=side*1.15
                curvature=np.tan(steer)/3.515
                wx=3.515 if n.startswith('front') else 0.
                delta=d.qpos[aq] if n.startswith('front') else 0.
                rolling_speed=(speed-speed*curvature*y)*np.cos(delta)+speed*curvature*wx*np.sin(delta)
                d.ctrl[na(n)]=np.clip(3500*(rolling_speed/.807-d.qvel[ix]),-7000,7000)
        steer_reference+=np.clip(steer-steer_reference,-.25*m.opt.timestep,.25*m.opt.timestep)
        d.ctrl[na('steering')]=np.clip(7e5*(steer_reference-d.qpos[aq])-1.4e5*d.qvel[av],-180000,180000)
        if step%10==0:
            mujoco.mj_forward(m,d)
            eq=np.asarray(d.efc_type[:d.nefc])==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
            residual=float(np.max(abs(d.efc_pos[:d.nefc][eq])))
            maxres=max(maxres,residual)
            world=local@d.xmat[bucket].reshape(3,3).T+d.xpos[bucket]
            clearance=float(world[:,2].min());minclear=min(minclear,clearance)
            tlist.append(t);qpos.append(d.qpos.copy());qvel.append(d.qvel.copy());forces.append(d.ctrl.copy());
            states.append(np.r_[d.xpos[rear],d.xpos[bucket],clearance,d.qpos[aq]])
            errors.append(residual);phases.append(phase);refs.append(goal.copy())
            if len(grain_bodies):
                xyz=d.xpos[grain_bodies].copy();R=d.xmat[bucket].reshape(3,3)
                relative=(xyz-d.xpos[bucket])@R
                inside=inside_bucket(relative,profile,halfwidth,radii)
                touching=np.zeros(len(grain_bodies),bool)
                for c in d.contact[:d.ncon]:
                    ba,bb=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                    if ba==bucket and bb in grain_lookup:touching[grain_lookup[bb]]=True
                    if bb==bucket and ba in grain_lookup:touching[grain_lookup[ba]]=True
                contacted|=touching
                lost=(np.linalg.norm(xyz[:,:2],axis=1)>45)|(xyz[:,2]<-1)
                at_source=(xyz[:,0]>14)&(xyz[:,0]<19)&(abs(xyz[:,1]+2.5)<2.5)
                delivered=ledger.ever_acquired & ~inside & (xyz[:,0]>12)&(xyz[:,0]<20)&(abs(xyz[:,1]-2.5)<2)&(xyz[:,2]<.6)
                mass=ledger.sample(inside,at_source,lost,delivered)
                material_records.append(dict(time_s=t,phase=phase,**mass))
                funnel.sample(relative,inside,touching,'reverse' if stage=='reverse right' else stage,t)
                linear=np.array([d.qvel[m.jnt_dofadr[m.body_jntadr[b]]:m.jnt_dofadr[m.body_jntadr[b]]+3] for b in grain_bodies])
                active=np.linalg.norm(linear,axis=1)>.01
                active_records.append([t,float(m.body_mass[grain_bodies][active].sum()),float(m.body_mass[grain_bodies][~active].sum())])
        if not np.isfinite(d.qpos).all():raise RuntimeError('Nonfinite state')
        maxwarnings=np.maximum(maxwarnings,[w.number for w in d.warning])
        mujoco.mj_step(m,d)
    np.savez_compressed(out/'motion.npz',time=tlist,qpos=qpos,qvel=qvel,efforts=forces,
                        states=states,equality_residual=errors,phase=phases,stroke_reference=refs)
    (out/'model_path.txt').write_text(str(path))
    mujoco.mj_saveModel(m,str(out/'compiled_model.mjb'),None)
    result=dict(experiment=kind,duration_s=float(tlist[-1]),requested_duration_s=duration,wall_s=time.monotonic()-wall_started,
        peak_equality_position_residual_m=maxres,min_visual_bucket_clearance_m=minclear,
        solver_warning_counts=maxwarnings.tolist(),estimated_vehicle_mass_kg=float(m.body_mass[:grain_bodies[0]].sum() if len(grain_bodies) else m.body_mass.sum()),
        total_scene_mass_kg=float(m.body_mass.sum()),
        assumptions=['Unverified 1:38 scale','Assigned mass and box inertias, not manufacturer data',
                     'Estimated actuator force/stroke limits','Self-contact disabled; interference not certified',
                     'CAD visuals with tire/chassis proxies and convex-decomposed bucket collision'],
        final_rear_xyz=states[-1][:3].tolist(),final_bucket_xyz=states[-1][3:6].tolist(),
        stages_visited=visited,cycle_complete=stage=='done' if not fixed else True,
        origin_position_error_m=float(np.linalg.norm(states[-1][:2])))
    result['entry_control']={'settled_upper_layer_face_world_x_m':pile_face_x,
        'target_penetration_m':penetration_depth,'actual_curl_trigger_depth_m':actual_curl_depth,
        'definition':'Inner lip X minus settled upper-layer front X at8s; layer height above1.8 median radii, within the bucket-width band',
        'target_reached':bool(actual_curl_depth is not None and actual_curl_depth>=penetration_depth),
        'timeout_s':14,'profile_status':'Cavity/mouth landmarks are recovered CAD estimates, not certified geometry'}
    if len(grain_bodies):
        report=funnel.report(inside,at_source,initial_xyz,xyz,radii,[initial_xyz.min(0)-radii.max(),initial_xyz.max(0)+radii.max()])
        report['observation']='50Hz centre-segment mouth crossings; conservative full-sphere cavity membership; first reverse sample is breakout observation'
        result['material']=dict(particles=len(grain_bodies),initial_mass_kg=ledger.initial,
            max_bucket_mass_kg=max(x['bucket_mass_kg'] for x in material_records),
            maximum_accounting_residual_kg=max(abs(x['conservation_residual_kg']) for x in material_records),
            final_accounting=material_records[-1],funnel=report,
            terrain_model='Full native coarse-sphere DEM diagnostic; no multiscale aggregate or calibrated gravel/sand')
        (out/'material_accounting.json').write_text(json.dumps(material_records,indent=2))
        np.save(out/'active_resting_mass.npy',active_records)
    (out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--kind',choices=['fixed','drive','scoop'],default='fixed')
    p.add_argument('--duration',type=float,default=24);p.add_argument('--output');p.add_argument('--penetration-depth',type=float,default=1.0);a=p.parse_args()
    run(a.kind,a.duration,a.output,a.penetration_depth)
