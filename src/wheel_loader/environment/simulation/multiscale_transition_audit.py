"""Opt-in measurements and single-factor controls for the legacy penetration.

No strength law. Fluid momentum below is a diagnostic interpretation of its
assigned velocity, not a solved momentum equation. Outputs remain local.
"""
import json
from pathlib import Path
import numpy as np
from wheel_loader.terrain.aggregate_strength import contact_wrench


class TransitionAudit:
    def __init__(self, bank, model, data, toolbody, tool_geoms, bodies, geoms, q, v, options):
        self.bank, self.m, self.d = bank, model, data
        self.toolbody, self.tool_geoms = toolbody, tool_geoms
        self.bodies, self.geoms, self.q, self.v = bodies, geoms, q, v
        self.options = options
        self.events, self.samples, self.births = [], [], []
        self.birth_probe = None
        self.path = None
        if options.get('path'):
            with np.load(options['path']) as a:
                self.path = (a['rows'][:, 0], a['qpos'][:, :2], a['qvel'][:, :2])
        self.previous = None
        self.work = 0.

    def prescribe(self, t):
        if self.path is not None:
            times, pos, vel = self.path
            self.d.qpos[:2] = [np.interp(t, times, pos[:, i]) for i in range(2)]
            self.d.qvel[:2] = [np.interp(t, times, vel[:, i]) for i in range(2)]

    def state(self, live):
        b = self.bank
        ijk = np.nonzero(b.fluid)
        mass = b.fluid[ijk]
        xyz = np.column_stack((b.x[ijk[2]], b.y[ijk[1]], b.z[ijk[0]]))
        u = b.fluid_velocity[ijk]
        p = (mass[:, None]*u).sum(0)
        angular = np.cross(xyz, mass[:, None]*u).sum(0)
        ke = .5*float((mass*np.sum(u*u, axis=1)).sum())
        pe = 9.81*float((mass*xyz[:, 2]).sum()+(.5*b.mass*b.height).sum())
        first = np.array([(b.mass*b.X).sum(), (b.mass*b.Y).sum(), (.5*b.mass*b.height).sum()])
        first += (mass[:, None]*xyz).sum(0)
        x = self.d.qpos[self.q[live, None]+np.arange(3)]
        velocity = self.d.qvel[self.v[live, None]+np.arange(3)]
        omega = self.d.qvel[self.v[live, None]+np.arange(3, 6)]
        pm = self.m.body_mass[self.bodies[live]]
        # Free-joint angular velocity is local; express its vector in world.
        quat = self.d.qpos[self.q[live, None]+np.arange(3, 7)]
        qvec = quat[:, 1:]
        omega = omega+2*np.cross(qvec, np.cross(qvec, omega)+quat[:, :1]*omega)
        inertia = self.m.body_inertia[self.bodies[live], 0]
        pp = pm[:, None]*velocity
        p += pp.sum(0)
        angular += (np.cross(x, pp)+inertia[:, None]*omega).sum(0)
        ke += .5*float((pm*np.sum(velocity*velocity, axis=1)+inertia*np.sum(omega*omega, axis=1)).sum())
        pe += 9.81*float((pm*x[:, 2]).sum())
        first += (pm[:, None]*x).sum(0)
        return dict(mass_kg=float(b.mass.sum()+mass.sum()+pm.sum()), momentum=p.tolist(),
                    angular_momentum=angular.tolist(), kinetic_J=ke, potential_J=pe,
                    first_moment_kg_m=first.tolist(), exited_mass_kg=b.exited_mass)

    def begin(self, live):
        return self.state(live)

    def end(self, label, before, live, **extra):
        after = self.state(live)
        delta = {k: (np.asarray(after[k])-np.asarray(before[k])).tolist() for k in before}
        event = dict(time_s=float(self.d.time), transition=label, delta=delta, **extra)
        self.events.append(event)
        return event

    def birth(self, before, live, slot, point, mass):
        # Collision uses the same newly updated heightfield as the next forward.
        import mujoco
        self.m.hfield_data[:] = self.bank.height.ravel()/3.
        gid = self.m.geom('resting_bank').id
        distance = mujoco.mj_rayHfield(self.m, self.d, gid, np.array([*point[:2], 4.]), np.array([0., 0., -1.]))
        native_height = 4.-distance if distance >= 0 else float('nan')
        r = float(self.m.geom_size[self.geoms[slot], 0])
        event = self.end('fluid_to_particle', before, live, slot=int(slot), mass_kg=float(mass),
                         point=np.asarray(point).tolist(), velocity=self.d.qvel[self.v[slot]:self.v[slot]+3].tolist(),
                         bilinear_clearance_m=float(point[2]-r-self.bank.surface(point[:2])),
                         native_vertical_clearance_m=float(point[2]-r-native_height))
        if self.options.get('birth_collision_probe'):
            # A separate data object prevents diagnostics from changing the
            # running solver state or warm starts. The model is read-only here.
            if self.birth_probe is None:self.birth_probe=mujoco.MjData(self.m)
            probe=self.birth_probe
            mujoco.mj_copyData(probe,self.m,self.d)
            mujoco.mj_forward(self.m,probe)
            relevant=[(ci,c) for ci,c in enumerate(probe.contact) if int(self.geoms[slot]) in (int(c.geom1),int(c.geom2))]
            peak=0.
            for ci,c in relevant:
                f=np.zeros(6);mujoco.mj_contactForce(self.m,probe,ci,f)
                peak=max(peak,float(np.linalg.norm(f[:3])))
            event['birth_collision_probe']=dict(contact_count=len(relevant),
                penetrating_contacts=sum(c.dist<0 for _,c in relevant),
                maximum_overlap_m=max((max(0.,-float(c.dist)) for _,c in relevant),default=0.),
                peak_contact_force_N=peak,
                contact_geom_names=[[self.m.geom(int(c.geom1)).name,self.m.geom(int(c.geom2)).name] for _,c in relevant])
        self.births.append(event)

    def observe(self, t, live, inside, edge, ledger, activated):
        import mujoco
        forces, normals, points, torques = [], [], [], []
        f = np.zeros(6)
        for ci, c in enumerate(self.d.contact):
            a, b = int(c.geom1), int(c.geom2)
            if (a in self.tool_geoms) == (b in self.tool_geoms):
                continue
            mujoco.mj_contactForce(self.m, self.d, ci, f)
            sign = 1. if b in self.tool_geoms else -1.
            frame = c.frame.reshape(3, 3)
            forces.append(sign*frame.T@f[:3]);normals.append(sign*frame[0])
            points.append(c.pos.copy());torques.append(sign*frame.T@f[3:])
        wrench = contact_wrench(np.asarray(forces).reshape(-1,3), np.asarray(normals).reshape(-1,3),
                               np.asarray(points).reshape(-1,3), self.d.xpos[self.toolbody],
                               np.asarray(torques).reshape(-1,3))
        velocity = self.d.qvel[self.v[live, None]+np.arange(3)]
        speed = np.linalg.norm(velocity, axis=1)
        # Opposing reaction work delivered by the imposed/measured tool boundary.
        force = np.sum(forces, axis=0) if forces else np.zeros(3)
        if self.options.get('cat_controller') is not None:
            jacp=np.zeros((3,self.m.nv));jacr=np.zeros_like(jacp)
            mujoco.mj_jac(self.m,self.d,jacp,jacr,self.d.xpos[self.toolbody],self.toolbody)
            power=-float(force@(jacp@self.d.qvel)+np.asarray(wrench['moment'])@(jacr@self.d.qvel))
        else:power = -float(force @ np.array([self.d.qvel[0], 0., self.d.qvel[1]]))
        if self.previous is not None:
            self.work += .5*(power+self.previous[1])*(t-self.previous[0])
        self.previous = (t, power)
        self.samples.append(dict(time_s=t, **self.state(live), **ledger,
            particle_mass_kg=float(self.m.body_mass[self.bodies[live]].sum()),
            particle_speed_quantiles_m_s=np.quantile(speed,[0,.5,.95,1]).tolist() if len(speed) else [0.]*4,
            activated_flux_kg=activated, live_count=int(live.sum()), edge_xyz=edge.tolist(),
            tool_qpos=self.d.qpos[:2].tolist(), tool_qvel=self.d.qvel[:2].tolist(),
            contact_wrench={k: np.asarray(v).tolist() for k,v in wrench.items()},
            reaction_xyz_N=force.tolist(), opposing_x_N=max(0.,-float(force[0])),
            boundary_work_J=self.work,
            penetration_depth_m=max(0.,float(self.bank.surface(edge[:2])-edge[2]))))

    def save(self, output):
        output = Path(output)
        (output/'transition_events.json').write_text(json.dumps(self.events, indent=2)+'\n')
        (output/'transition_samples.json').write_text(json.dumps(self.samples, indent=2)+'\n')
        (output/'births.json').write_text(json.dumps(self.births, indent=2)+'\n')
        summary = dict(options={k:str(v) if isinstance(v,Path) else v for k,v in self.options.items()},
            event_count=len(self.events), births=len(self.births), final_state=self.samples[-1],
            peak_cutting_N=max(s['opposing_x_N'] for s in self.samples),
            mean_cutting_N=float(np.mean([s['opposing_x_N'] for s in self.samples])),
            boundary_work_J=self.work,
            interpretation='Assigned field momentum/energy are diagnostic; no fluid momentum balance is solved.')
        (output/'transition_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        return {k:v for k,v in summary.items() if k!='final_state'}
