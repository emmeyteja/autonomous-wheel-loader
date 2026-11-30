"""CAT cylinder controller coupled to the existing multiscale terrain fixture.

Opt-in exploratory loading, not M2 acceptance or a calibrated AGX reproduction.
No vehicle geometry, full-DEM controller or legacy penetration is replaced.
"""
import copy,json
from dataclasses import asdict
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from wheel_loader.control.force_scoop import ForceScoop,ScoopSettings
from .teleop import ManualVehicle
from .paths import ASSET_ROOT


def attach_vehicle(root,tool):
    source=ET.parse(ASSET_ROOT/'vehicle_model.xml').getroot()
    # Reuse only the bank and particle pool from the existing terrain scene.
    source.find('asset').append(copy.deepcopy(root.find('.//hfield')))
    world=source.find('worldbody')
    floor=world.find("geom[@name='floor']");floor.set('contype','16');floor.set('conaffinity','3')
    bank=copy.deepcopy(root.find(".//geom[@name='resting_bank']"))
    bank.set('contype','8');bank.set('conaffinity','4');world.append(bank)
    for body in root.find('worldbody').findall('body'):
        if body.get('name','').startswith('active_'):
            body=copy.deepcopy(body);geom=body.find('geom');geom.set('conaffinity','15')
            # Preserve terrain contact parameters instead of inheriting the
            # vehicle's higher tire/chassis friction from its XML defaults.
            for key,value in root.find('default/geom').attrib.items():geom.set(key,value)
            world.append(body)
    for geom in source.findall(".//body[@name='bucket']/geom"):
        if geom.get('contype')!='0':geom.set('contype','2');geom.set('conaffinity','4')
    source.find('option').set('timestep','.002')
    source.find('size').set('memory','512M')
    # Existing mass, inertia, joint/equality definitions, tires and force limits.
    model=mujoco.MjModel.from_xml_string(ET.tostring(source,encoding='unicode'))
    return model,source,tool


class CatScoopMotion:
    def __init__(self,m,d,tool,bank,vehicle_nv,options):
        self.m,self.d,self.tool,self.bank=m,d,tool,bank
        self.vehicle=ManualVehicle(m,data=d,vehicle_nv=vehicle_nv)
        from .vehicle import strokes
        self.attack=strokes(.39,-.8)[0];self.carry=strokes(-.2,-1.15)[0]
        self.penetration_only=bool(options.get('penetration_only',False))
        self.max_drive=bool(options.get('max_drive',False))
        if self.max_drive and not self.penetration_only:raise ValueError('Max-drive response is restricted to penetration probes')
        if self.penetration_only and options.get('mode')!='straight':raise ValueError('Penetration-only probe requires straight mode')
        self.settings=ScoopSettings(**options.get('settings',{}))
        self.controller=ForceScoop(options.get('mode','feedback'),self.attack,self.carry,self.settings)
        self.bucket=self.vehicle.bucket;self.initial_height=bank.height.copy()
        self.records=[];self.work=np.zeros(m.nu);self.previous_power=None
        self.wedge_skipped=0
        # Deterministic unloaded staging, identical for all policies. Reset pose
        # translation happens once BEFORE recorded time zero, never during digging.
        for step in range(5000):
            t=step*m.opt.timestep;p=lambda x:np.clip(x,0,1)**2*(3-2*np.clip(x,0,1))
            a=0. if t<4 else .39*p((t-4)/4)
            b=-.8*p(t/4) if t<4 else -.8
            if step%5==0:
                target=strokes(a,b)[0]
                self.vehicle.targets.lift_m=float(target[0]);self.vehicle.targets.curl_m=float(target[1])
                self.vehicle.gravity_feed()
            self.vehicle.apply();mujoco.mj_step(m,d)
        mujoco.mj_forward(m,d)
        edge=self.edge()
        base=m.joint('base').qposadr[0]
        d.qpos[base]+= .35-edge[0];d.qpos[base+1]-=edge[1]
        d.time=0.;mujoco.mj_forward(m,d)
        self.start_qpos=d.qpos.copy();self.start_qvel=d.qvel.copy()

    def edge(self):return self.d.xpos[self.bucket]+self.d.xmat[self.bucket].reshape(3,3)@self.tool['lip']

    def apply(self,t):
        v=self.vehicle;m,d=self.m,self.d
        if round(t/m.opt.timestep)%5==0:
            edge=self.edge();ground=v.clearance()
            points=v.bucket_points@d.xmat[self.bucket].reshape(3,3).T+d.xpos[self.bucket]
            bank_clearance=float(np.min(points[:,2]-self.bank.surface(points[:,:2],self.initial_height)))
            original=float(self.bank.surface(edge[:2],self.initial_height))
            contact=edge[2]<original-1e-5
            depth=0. if self.controller.entry_x is None else max(0.,float(edge[0]-self.controller.entry_x))
            measured=np.array([d.qpos[v.q[:2]].mean(),d.qpos[v.q[2:]].mean()])
            force=float(d.actuator_force[v.acts[:2]].mean())
            speed,goal,rates=self.controller.step(t,.01,force_N=force,edge_x=edge[0],depth=depth,
                contact=contact,clear=bank_clearance>.03,measured=measured,rear_x=float(d.xpos[v.rear,0]))
            if self.penetration_only and self.controller.phase=='breakout':
                speed=0.;goal=self.attack.copy();rates=np.zeros(2)
            v.targets.speed_m_s=speed;v.targets.articulation_rad=0.
            v.targets.lift_m=float(goal[0]);v.targets.curl_m=float(goal[1]);v.gravity_feed()
            # Native force*joint velocity, before the current command update.
            velocity=np.array([d.qvel[m.jnt_dofadr[m.actuator_trnid[k,0]]] for k in range(m.nu)])
            power=d.actuator_force*velocity
            if self.previous_power is not None:self.work+=.005*(power+self.previous_power)
            self.previous_power=power.copy()
            equality=np.asarray(d.efc_type[:d.nefc])==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
            tilt=float(np.arccos(np.clip(d.xmat[v.rear].reshape(3,3)[2,2],-1,1)))
            self.records.append(dict(time_s=t,phase=self.controller.phase,edge_xyz=edge.tolist(),
                boom_force_N=force,filtered_boom_force_N=self.controller.filtered_force,
                cylinder_m=d.qpos[v.q].tolist(),cylinder_velocity_m_s=d.qvel[v.v].tolist(),
                cylinder_target_m=goal.tolist(),cylinder_target_velocity_m_s=rates.tolist(),
                actuator_force=d.actuator_force.copy().tolist(),actuator_velocity=velocity.tolist(),
                signed_actuator_work_J=self.work.tolist(),rear_xyz=d.xpos[v.rear].tolist(),
                rear_velocity_xyz=d.qvel[:3].tolist(),wheel_velocity_rad_s=d.qvel[v.wheel_v].tolist(),
                speed_target_m_s=speed,articulation_rad=float(d.qpos[v.aq]),
                penetration_m=depth,ground_clearance_m=ground,original_bank_clearance_m=bank_clearance,
                equality_residual_m=float(np.max(abs(d.efc_pos[:d.nefc][equality]))),rear_tilt_rad=tilt))
        v.apply()
        if self.max_drive and self.controller.phase=='dig':
            # Probe only: reach the SAME existing torque ceiling at low wheel
            # speed. Keep the 0.25 m/s governor; no higher actuator rating.
            d.ctrl[v.wheel_act]=np.clip(35000*(v.targets.speed_m_s/.807-d.qvel[v.wheel_v]),-7000,7000)

    def save(self,folder):
        from pathlib import Path
        folder=Path(folder)
        np.savez_compressed(folder/'initial_vehicle_state.npz',qpos=self.start_qpos,qvel=self.start_qvel)
        (folder/'scoop_control.json').write_text(json.dumps(self.records,indent=2)+'\n')
        c=self.controller
        result=dict(mode=c.mode,penetration_only=self.penetration_only,max_drive=self.max_drive,settings=asdict(self.settings),attack_cylinder_m=self.attack.tolist(),
            carry_cylinder_m=self.carry.tolist(),events=c.events,final_phase=c.phase,failure=c.failure,
            max_penetration_m=c.max_depth,wedge_unsupported_samples=self.wedge_skipped,
            signed_actuator_work_J=self.work.tolist(),actuator_names=[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_ACTUATOR,k) for k in range(self.m.nu)],
            peak_equality_residual_m=max(r['equality_residual_m'] for r in self.records),
            min_ground_clearance_m=min(r['ground_clearance_m'] for r in self.records),
            max_rear_tilt_deg=float(np.rad2deg(max(r['rear_tilt_rad'] for r in self.records))),
            complete=c.phase=='done' and c.failure is None,
            accepted_soil_mechanics=False,physical_validation=False,
            limitations=['CAT mass/inertia and actuator limits estimated; self-collision disabled.',
                'Diagnostic small gravel pile, not paper-scale loading or calibrated sand.',
                'No collective soil failure constraint; conservative residual couples via particle drag only.',
                'Wheels supported by existing asphalt plane; wheel/pile terrain coupling not validated.',
                'Paper boxcar force/velocity smoothing and admittance equation retained; machine force normalization, distances and speeds differ.',
                'Signed actuator work is mechanical work, not fuel or hydraulic consumption.'])
        (folder/'scoop_result.json').write_text(json.dumps(result,indent=2)+'\n')
        return result
