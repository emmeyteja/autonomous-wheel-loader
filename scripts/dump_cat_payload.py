"""Isolated receiving-stage continuation of resolved particles from a saved scoop.

No pile, new grains, assigned payload, particle relocation or mechanism edits.
The source bank/unresolved field stay in the source experiment, outside this test.
"""
import argparse
import hashlib
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco
import numpy as np
from wheel_loader.evaluation.material_accounting import inside_bucket
from wheel_loader.terrain.dump_vessel import DumpVessel
from wheel_loader.environment.simulation.cat_prototype.paths import ASSET_ROOT
from wheel_loader.environment.simulation.cat_prototype.teleop import ManualVehicle
from wheel_loader.environment.simulation.cat_prototype.vehicle import strokes


def add_vessel(world, vessel):
    """Truck length is world Y: loader approaches its side along world X."""
    v = vessel
    def box(name, pos, size, color='.85 .55 .06 1', collision=True):
        ET.SubElement(world, 'geom', name=name, type='box',
                      pos=' '.join(map(str, pos)), size=' '.join(map(str, size)),
                      rgba=color, contype='32' if collision else '0',
                      conaffinity='7' if collision else '0', friction='.5 .001 .001',
                      condim='6', solref='.008 1', solimp='.95 .99 .001')
    x, y = v.center_x, v.center_y
    w, l = v.width_m/2, v.length_m/2
    box('receiver_floor', [x,y,v.floor_z-.05], [w+.08,l+.08,.05], '.30 .32 .34 1')
    h = (v.rim_z-v.floor_z)/2
    for sign in [-1,1]:
        box('receiver_side_'+str(sign), [x+sign*(w+.04),y,v.floor_z+h], [.04,l+.08,h])
        box('receiver_end_'+str(sign), [x,y+sign*(l+.04),v.floor_z+h], [w,.04,h])
    box('truck_chassis_visual', [x,y,1.1], [1.,l+.5,.16], '.16 .17 .18 1', False)
    box('truck_cab_visual', [x,y-l-1.1,1.7], [1.1,.8,1.0], collision=False)
    box('truck_window_visual', [x-1.11,y-l-1.1,2.05], [.01,.55,.4], '.12 .22 .28 1', False)
    for axle in [-l-0.7, l-.7, l-2.1]:
        for side in [-1,1]:
            ET.SubElement(world, 'geom', type='cylinder', size='.72 .25',
                          pos=f'{x+side*1.25} {y+axle} .72', euler='0 1.57079632679 0',
                          rgba='.07 .07 .08 1', contype='0', conaffinity='0')


def prepare(source, vessel):
    a = np.load(source/'motion.npz')
    old = mujoco.MjModel.from_binary_path(str(source/'compiled_model.mjb'))
    od = mujoco.MjData(old)
    od.qpos[:] = a['qpos'][-1]; od.qvel[:] = a['qvel'][-1]
    mujoco.mj_forward(old, od)
    cavity = np.load(ASSET_ROOT/'cavity_reference.npz')
    poly, half = cavity['polygon_xz'], float(cavity['half_width_m'])
    ids = np.array([old.body(f'active_{i}').id for i in range(a['active'].shape[1])])
    b = old.body('bucket').id
    local = (od.xpos[ids]-od.xpos[b]) @ od.xmat[b].reshape(3,3)
    radius = json.loads((source/'result.json').read_text())['particle_diameter_m']/2
    keep = a['active'][-1] & inside_bucket(local, poly, half, np.full(len(ids),radius))
    selected = np.flatnonzero(keep)
    if not len(selected): raise ValueError('No resolved source payload; refusing to invent a load')
    root = ET.parse(source/'scene.xml').getroot(); world = root.find('worldbody')
    # Export only measured payload IDs, never convert unresolved mass to grains.
    for child in list(world):
        name = child.get('name','')
        if name == 'resting_bank' or (name.startswith('active_') and int(name[7:]) not in selected):
            world.remove(child)
        elif name.startswith('active_'):
            child.set('gravcomp','0')
            child.find('geom').set('contype','4'); child.find('geom').set('conaffinity','55')
    add_vessel(world,vessel)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    data = mujoco.MjData(model)
    vehicle = ManualVehicle(model,data=data,vehicle_nv=int(old.jnt_dofadr[old.body('active_0').jntadr[0]]))
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_JOINT,j)
        k = old.joint(name).id
        nq = 7 if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
        nv = 6 if nq == 7 else 1
        data.qpos[model.jnt_qposadr[j]:model.jnt_qposadr[j]+nq] = od.qpos[old.jnt_qposadr[k]:old.jnt_qposadr[k]+nq]
        data.qvel[model.jnt_dofadr[j]:model.jnt_dofadr[j]+nv] = od.qvel[old.jnt_dofadr[k]:old.jnt_dofadr[k]+nv]
    mujoco.mj_forward(model,data)
    bodies = np.array([model.body(f'active_{i}').id for i in selected])
    if not np.allclose(data.xpos[bodies],od.xpos[ids[selected]],rtol=0,atol=1e-12):
        raise AssertionError('Receiver setup relocated source particles')
    if not np.array_equal(model.body_mass[bodies],old.body_mass[ids[selected]]):
        raise AssertionError('Receiver setup changed particle masses')
    return model,data,vehicle,bodies,poly,half,radius,selected


def run(source, output, duration=38., video=True):
    from PIL import Image,ImageDraw,ImageFont
    output.mkdir(parents=True,exist_ok=False)
    vessel = DumpVessel()
    m,d,v,bodies,poly,half,radius,selected = prepare(source,vessel)
    mass = m.body_mass[bodies].copy(); bucket = m.body('bucket').id
    mujoco.mj_saveModel(m,str(output/'compiled_model.mjb'),None)
    targets = np.array([d.qpos[v.q[:2]].mean(),d.qpos[v.q[2:]].mean()])
    carry = strokes(-.78,-1.15)[0]; tip = strokes(-.78,.4)[0]
    phase='curl'; entered=0.; start_x=None; records=[]; states=[]; velocities=[]
    max_closure=0.; peak_force=0.; work=0.; warnings=np.zeros(len(d.warning),int); dump_started=False
    peak_bucket_receiver_force=0.; receiver_contact_count=0; min_receiver_distance=0.
    receiver_geoms={g for g in range(m.ngeom) if (mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,g) or '').startswith('receiver_')}
    renderer = mujoco.Renderer(m,height=720,width=1280) if video else None
    options=mujoco.MjvOption();options.geomgroup[3]=0
    camera=mujoco.MjvCamera();camera.lookat[:]=[1.4,-.4,1.7];camera.distance=17;camera.azimuth=225;camera.elevation=-30
    font=ImageFont.truetype('DejaVuSansMono.ttf',19)
    proc = subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','25','-i','-','-an','-c:v','libx264','-crf','20','-pix_fmt','yuv420p',str(output/'replay.mp4')],stdin=subprocess.PIPE) if video else None
    try:
        for step in range(round(duration/m.opt.timestep)+1):
            t=step*m.opt.timestep
            if step%5==0:
                age=t-entered; speed=0.
                if phase=='curl':
                    targets[1]=max(carry[1],targets[1]-.05*.01)
                    if age>=4.:phase='lift';entered=t
                elif phase=='lift':
                    targets[0]=min(carry[0],targets[0]+.05*.01)
                    if abs(d.qpos[v.q[:2]].mean()-carry[0])<.01:
                        phase='approach';entered=t;start_x=float(d.xpos[v.rear,0])
                elif phase=='approach':
                    speed=.35
                    if d.xpos[v.rear,0]-start_x>=2.2:
                        phase='position';entered=t;speed=0.
                elif phase=='position' and age>1.:
                    # Only tip with the bucket bottom above the rim.
                    if v.clearance()>vessel.rim_z+.08:
                        phase='dump';entered=t;dump_started=True
                    else:phase='blocked';entered=t
                elif phase=='dump':
                    targets[1]=min(tip[1],targets[1]+.06*.01)
                    if abs(d.qpos[v.q[2:]].mean()-tip[1])<.01:phase='settle';entered=t
                v.targets.speed_m_s=speed;v.targets.articulation_rad=0.
                v.targets.lift_m=float(targets[0]);v.targets.curl_m=float(targets[1])
                v.gravity_feed()
            v.apply()
            work+=float(np.dot(d.actuator_force[v.acts],d.qvel[v.v]))*m.opt.timestep
            eq=np.asarray(d.efc_type[:d.nefc])==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
            max_closure=max(max_closure,float(np.max(abs(d.efc_pos[:d.nefc][eq]),initial=0)))
            peak_force=max(peak_force,float(abs(d.actuator_force[v.acts]).max()))
            warnings=np.maximum(warnings,[w.number for w in d.warning])
            receiver_force=np.zeros(3)
            for contact_id in range(d.ncon):
                c=d.contact[contact_id];g1,g2=int(c.geom1),int(c.geom2)
                if not ((g1 in receiver_geoms and m.geom_bodyid[g2]==bucket)
                        or (g2 in receiver_geoms and m.geom_bodyid[g1]==bucket)):continue
                receiver_contact_count+=1;min_receiver_distance=min(min_receiver_distance,float(c.dist))
                force=np.zeros(6);mujoco.mj_contactForce(m,d,contact_id,force)
                receiver_force+=(1 if m.geom_bodyid[g2]==bucket else -1)*c.frame.reshape(3,3).T@force[:3]
            peak_bucket_receiver_force=max(peak_bucket_receiver_force,float(np.linalg.norm(receiver_force)))
            if step%20==0:
                local=(d.xpos[bodies]-d.xpos[bucket])@d.xmat[bucket].reshape(3,3)
                inside=inside_bucket(local,poly,half,np.full(len(bodies),radius))
                velocity=np.array([d.qvel[m.jnt_dofadr[m.body_jntadr[b]]:m.jnt_dofadr[m.body_jntadr[b]]+3] for b in bodies])
                ledger=vessel.account(d.xpos[bodies],velocity,mass,radius,inside)
                records.append(dict(time_s=t,phase=phase,**ledger,clearance_m=v.clearance(),cylinder_m=d.qpos[v.q].tolist(),cylinder_target_m=targets.tolist()))
                states.append(d.qpos.copy());velocities.append(d.qvel.copy())
                if renderer:
                    renderer.update_scene(d,camera,scene_option=options)
                    frame=Image.fromarray(renderer.render());draw=ImageDraw.Draw(frame)
                    detail=mujoco.MjvCamera();detail.lookat[:]=[vessel.center_x,vessel.center_y,2.3]
                    detail.distance=6.5;detail.azimuth=210;detail.elevation=-65
                    renderer.update_scene(d,detail,scene_option=options)
                    frame.paste(Image.fromarray(renderer.render()).resize((360,203)),(905,100))
                    draw.rectangle((905,100,1265,125),fill=(18,23,30))
                    draw.text((913,102),'Recorded receiver detail',font=font,fill='white')
                    draw.rectangle((0,0,1280,90),fill=(18,23,30))
                    draw.text((16,10),'CAT 725-SIZED STATIC RECEIVER | RESOLVED PAYLOAD ONLY | PHYSICS UNCALIBRATED',font=font,fill='white')
                    draw.text((16,36),f't={t:.2f}s  {phase} | bucket {ledger["bucket_kg"]:.2f} kg | delivered {ledger["delivered_kg"]:.2f} kg | spill {ledger["spilled_kg"]:.2f} kg',font=font,fill='#ffcc66')
                    draw.text((16,62),'Recorded physical cylinders + free particles | isolated from source bank; not a full loading cycle',font=font,fill='white')
                    draw.rectangle((0,690,1280,720),fill=(18,23,30))
                    draw.text((16,694),f'Peak linkage closure {max_closure*1000:.2f} mm (limit 1 mm) | simplified stationary truck; NOT accepted M2/M4',font=font,fill='#ffcc66')
                    proc.stdin.write(frame.tobytes())
                    if step==0 or step==round(duration/m.opt.timestep):frame.save(output/f'frame_{step:05d}.png')
            if step<round(duration/m.opt.timestep):mujoco.mj_step(m,d)
    finally:
        if proc:
            proc.stdin.close()
            if proc.wait()!=0:raise RuntimeError('Video encoder failed')
        if renderer:renderer.close()
    summary=dict(vessel=asdict(vessel),source_particle_ids=selected.tolist(),initial_resolved_payload_kg=float(mass.sum()),final=records[-1],dump_started=dump_started,
                 peak_closure_m=max_closure,peak_cylinder_force_N=peak_force,signed_cylinder_work_J=work,solver_warning_counts=warnings.tolist(),
                 bucket_receiver_contact_samples=receiver_contact_count,peak_bucket_receiver_force_N=peak_bucket_receiver_force,min_bucket_receiver_contact_distance_m=min_receiver_distance,
                 source_state_sha256=hashlib.sha256((source/'motion.npz').read_bytes()).hexdigest(),
                 max_mass_residual_kg=max(abs(r['residual_kg']) for r in records),physical_validation=False,
                 acceptance=dict(positive_settled_delivery=records[-1]['delivered_kg']>0,
                                 mass_conserved=max(abs(r['residual_kg']) for r in records)<1e-8,
                                 no_solver_warnings=not warnings.any(),linkage_closure_within_1mm=max_closure<=.001,
                                 no_bucket_receiver_contact=receiver_contact_count==0,full_cycle_validated=False),
                 limitations=['Isolated receiver test: source bank, residual field and unacquired particles excluded, not destroyed or counted as delivered.',
                              'Truck static; rectangular estimated interior, no suspension, bed taper or truck dynamics.',
                              'Existing uncalibrated CAT forces and linkage; not proof of retained load or full M2/M4 acceptance.'])
    (output/'result.json').write_text(json.dumps(summary,indent=2)+'\n')
    (output/'accounting.json').write_text(json.dumps(records,indent=2)+'\n')
    np.savez_compressed(output/'motion.npz',qpos=states,qvel=velocities)
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=Path('outputs/cat_penetration_budgeted'))
    p.add_argument('--output',type=Path,default=Path('outputs/cat_dump_vessel'))
    p.add_argument('--duration',type=float,default=38.)
    p.add_argument('--no-video',action='store_true');args=p.parse_args()
    if not np.isfinite(args.duration) or not 0<args.duration<=60:p.error('duration must be in (0,60] seconds')
    run(args.source,args.output,args.duration,not args.no_video)
