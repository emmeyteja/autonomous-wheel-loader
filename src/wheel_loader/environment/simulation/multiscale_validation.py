"""Opt-in diagnostic hooks; never used by the baseline or full-DEM controller."""

import json
from dataclasses import replace

import numpy as np

from wheel_loader.terrain.aggregate_strength import contact_wrench, project_aggregate
from wheel_loader.terrain.multiscale import BankMaterial, ContinuumBank


def controlled_bank(cell, material=None):
    """Identical analytic pile and fixed 10 mm mass quadrature at every grid.

    Node-centered control volumes; endpoints are fixed, not arange-truncated.
    Quadrature bins partition the SAME physical material, without density scaling.
    Heightfield interpolation remains a resolution error, explicitly measured.
    """
    material = material or BankMaterial()
    nx = round(8 / cell)
    ny = round(6 / cell)
    if abs(nx * cell - 8) > 1e-10 or abs(ny * cell - 6) > 1e-10:
        raise ValueError("Resolution must divide fixed domain")
    x = np.linspace(-2, 6, nx + 1)
    y = np.linspace(-3, 3, ny + 1)
    X, Y = np.meshgrid(np.arange(-2 + 0.005, 6, 0.01), np.arange(-3 + 0.005, 3, 0.01))
    H = np.maximum(
        0,
        np.minimum.reduce(
            [
                np.full_like(X, 0.75),
                (X - 0.8) * np.tan(np.deg2rad(27)),
                (5 - X) * np.tan(np.deg2rad(27)),
                (2.3 - abs(Y)) * np.tan(np.deg2rad(27)),
            ]
        ),
    )
    ix = np.floor((X + 2) / cell + 0.5).astype(int)
    iy = np.floor((Y + 3) / cell + 0.5).astype(int)
    volume = np.zeros((len(y), len(x)))
    np.add.at(volume, (iy.ravel(), ix.ravel()), (H * 0.0001).ravel())
    return ContinuumBank(x, y, cell, 3.0, volume / cell**2, material)


def configure_bank_interface(model, xml):
    """Use normal-only bank contact; bulk shear comes from the aggregate law.

    Higher geom priority selects bank condim/friction over particle defaults.
    Particle-particle and bucket-particle contacts retain baseline parameters.
    """
    node = xml.find('.//geom[@name="resting_bank"]')
    node.set("priority", "1")
    node.set("condim", "1")
    node.set("friction", "0 0 0")
    gid = model.geom("resting_bank").id
    model.geom_priority[gid] = 1
    model.geom_condim[gid] = 1
    model.geom_friction[gid] = 0


class ValidationAudit:
    def __init__(
        self, bank, m, d, tool, toolbody, tool_geoms, bodies, geoms, q, v, dt, options
    ):
        self.bank, self.m, self.d, self.tool = bank, m, d, tool
        self.toolbody, self.tool_geoms = toolbody, tool_geoms
        self.bodies, self.geoms, self.q, self.v = bodies, geoms, q, v
        self.dt = dt
        self.options = options
        self.records = []
        self.dissipation = 0.0
        self.positive_projection_energy = 0.0
        self.latest = None
        self.work = 0.0
        self.last_time = None
        self.last_power = 0.0
        self.initial_energy = None
        self.initial_height = bank.height.copy()
        self.boundary_reset_energy = 0.0
        self.transfer_before = None
        self.transfer_energy = 0.0

    def prescribe(self, t, penetration, kind):
        # Exact imposed moving boundary, distinct from the original compliant PD
        # experiment. qvel is prescribed too, so native contacts see its motion.
        p = np.clip((t - 0.5) / 3, 0, 1)
        x = 0.0 if kind == "static" else penetration * p * p * (3 - 2 * p)
        vx = (
            0.0
            if kind == "static" or not 0 < p < 1
            else penetration * 6 * p * (1 - p) / 3
        )
        old = self.d.qvel[:2].copy()
        # This records reset KE of the constrained tool, not soil energy.
        self.boundary_reset_energy += float(
            0.5 * self.m.body_subtreemass[self.toolbody] * (vx * vx - old @ old)
        )
        self.d.qpos[:2] = [x, 0]
        self.d.qvel[:2] = [vx, 0]

    def begin_transfer(self, live):
        self.transfer_before = self.energy(live)

    def members(self, wedge, live):
        xyz = self.d.qpos[self.q[:, None] + np.arange(3)]
        mask = live & (wedge.contains(xyz) if wedge is not None else False)
        # Airborne material above the original free surface is no longer part of
        # this bank-supported failure aggregate; do not drag detached spillage.
        mask &= xyz[:, 2] <= self.bank.surface(xyz[:, :2], self.initial_height) + 1e-12
        vox = np.argwhere(self.bank.fluid > 1e-12)
        if len(vox) and wedge is not None:
            centres = np.column_stack(
                [self.bank.x[vox[:, 2]], self.bank.y[vox[:, 1]], self.bank.z[vox[:, 0]]]
            )
            vox = vox[
                wedge.contains(centres)
                & (
                    centres[:, 2] - self.bank.dz / 2
                    <= self.bank.surface(centres[:, :2], self.initial_height)
                )
            ]
        else:
            vox = np.empty((0, 3), int)
        return mask, vox

    def area(self, wedge):
        if wedge is None:
            return 0.0
        X, Y = np.meshgrid(self.bank.x, self.bank.y)
        xy = np.stack([X, Y], -1)
        f, l = wedge.coordinates(xy)
        mask = (
            (f >= 0)
            & (abs(l) <= wedge.width_m / 2)
            & (self.initial_height > wedge.floor(xy))
        )
        return float(mask.sum() * self.bank.area / np.cos(wedge.plane_angle_rad))

    def project(self, wedge, live):
        if wedge is None or not self.options.get("strength", True):
            self.latest = None
            return
        mask, vox = self.members(wedge, live)
        ids = np.flatnonzero(mask)
        pm = self.m.body_mass[self.bodies[ids]]
        fm = self.bank.fluid[tuple(vox.T)]
        mass = float(pm.sum() + fm.sum())
        if mass <= 0:
            self.latest = None
            return
        pv = self.d.qvel[self.v[ids, None] + np.arange(3)]
        fv = self.bank.fluid_velocity[tuple(vox.T)]
        com = (np.sum(pm[:, None] * pv, 0) + np.sum(fm[:, None] * fv, 0)) / mass
        result = project_aggregate(
            mass,
            com,
            self.area(wedge),
            wedge.plane_angle_rad,
            self.dt,
            self.bank.material.internal_friction_deg,
            self.bank.material.cohesion_pa,
        )
        if not self.options.get("force_feedback", True):
            # Evaluate strength without applying its impulse. Native collision
            # response remains enabled; only the new aggregate force is disabled.
            self.latest = replace(
                result,
                delta_velocity=np.zeros(3),
                force=np.zeros(3),
                kinetic_change_J=0.0,
            )
            return
        self.d.qvel[self.v[ids, None] + np.arange(3)] += result.delta_velocity
        self.bank.fluid_velocity[tuple(vox.T)] += result.delta_velocity
        self.dissipation -= result.kinetic_change_J
        self.positive_projection_energy = max(
            self.positive_projection_energy, result.kinetic_change_J
        )
        self.latest = result

    def energy(self, live):
        b = self.bank
        m = self.m
        d = self.d
        xyz = d.qpos[self.q[:, None] + np.arange(3)]
        vel = d.qvel[self.v[:, None] + np.arange(3)]
        omega = d.qvel[self.v[:, None] + np.arange(3, 6)]
        pm = m.body_mass[self.bodies]
        particle = np.sum(
            (
                pm * (0.5 * np.sum(vel * vel, axis=1) + 9.81 * xyz[:, 2])
                + 0.5 * m.body_inertia[self.bodies, 0] * np.sum(omega * omega, axis=1)
            )[live]
        )
        fluid = np.sum(
            b.fluid
            * (9.81 * b.z[:, None, None] + 0.5 * np.sum(b.fluid_velocity**2, axis=-1))
        )
        return float(particle + fluid + np.sum(b.mass * 9.81 * b.height / 2))

    def observe(self, t, wedge, live, inside, initial_height, ledger):
        import mujoco

        self.initial_height = initial_height
        d, m = self.d, self.m
        forces = []
        normals = []
        points = []
        torques = []
        f = np.zeros(6)
        if self.options.get("force_audit", True):
            for i, c in enumerate(d.contact):
                a, b = int(c.geom1), int(c.geom2)
                if (a in self.tool_geoms) == (b in self.tool_geoms):
                    continue
                sign = 1 if b in self.tool_geoms else -1
                mujoco.mj_contactForce(m, d, i, f)
                frame = c.frame.reshape(3, 3)
                forces.append(sign * frame.T @ f[:3])
                normals.append(sign * frame[0])
                points.append(c.pos.copy())
                torques.append(sign * frame.T @ f[3:])
        ref = d.xpos[self.toolbody].copy()
        w = contact_wrench(forces, normals, points, ref, torques)
        power = -float(w["force"] @ np.array([d.qvel[0], 0, d.qvel[1]]))
        if self.last_time is not None:
            self.work += (t - self.last_time) * (power + self.last_power) / 2
        self.last_time = t
        self.last_power = power
        edge = ref + self.tool["rotation"] @ self.tool["lip"]
        depth = max(
            0.0, float(self.bank.surface(edge[None, :2], initial_height)[0] - edge[2])
        )
        mask, vox = self.members(wedge, live)
        active = float(
            self.m.body_mass[self.bodies[mask]].sum()
            + self.bank.fluid[tuple(vox.T)].sum()
        )
        E = self.energy(live)
        transfer_jump = (
            0.0 if self.transfer_before is None else E - self.transfer_before
        )
        self.transfer_energy += transfer_jump
        self.transfer_before = None
        if self.initial_energy is None:
            self.initial_energy = E
        r = self.latest
        self.records.append(
            {
                "time_s": t,
                "reference_xyz": ref.tolist(),
                "cutting_edge_xyz": edge.tolist(),
                "force_N": w["force"].tolist(),
                "normal_force_N": w["normal"].tolist(),
                "shear_force_N": w["shear"].tolist(),
                "moment_Nm": w["moment"].tolist(),
                "resultant_N": w["resultant_N"],
                "sum_magnitudes_N": w["sum_magnitudes_N"],
                "contact_count": w["count"],
                "penetration_m": depth,
                "active_zone_mass_kg": active,
                "bucket_mass_kg": ledger["bucket_retained_mass_kg"],
                "normal_load_N": r.normal_load_N if r else 0.0,
                "normal_stress_Pa": r.normal_stress_Pa if r else 0.0,
                "shear_strength_Pa": r.shear_strength_Pa if r else 0.0,
                "shear_limit_N": r.shear_limit_N if r else 0.0,
                "bank_strength_force_N": r.force.tolist() if r else [0.0, 0.0, 0.0],
                "strength_force_norm_N": float(np.linalg.norm(r.force)) if r else 0.0,
                "plastic_dissipation_J": self.dissipation,
                "tool_work_J": self.work,
                "soil_mechanical_energy_J": E,
                "transfer_energy_jump_J": transfer_jump,
                "cumulative_transfer_energy_jump_J": self.transfer_energy,
                "energy_balance_residual_J": E
                - self.initial_energy
                - self.work
                + self.dissipation
                + self.bank.deposited_kinetic_energy,
            }
        )

    def save(self, output):
        (output / "force_audit.json").write_text(
            json.dumps(self.records, indent=2) + "\n"
        )
        rows = self.records
        return {
            "prescribed_trajectory": True,
            "strength_enabled": self.options.get("strength", True),
            "force_audit_enabled": self.options.get("force_audit", True),
            "aggregate_force_feedback_enabled": self.options.get(
                "force_feedback", True
            ),
            "normal_load_closure": "aggregate weight projected on failure plane; not solved stress or tool confinement",
            "dilatancy": "8 degree reference stored; volume flow rule NOT implemented",
            "plastic_dissipation_J": self.dissipation,
            "max_positive_projection_energy_J": self.positive_projection_energy,
            "tool_work_J": self.work,
            "transfer_energy_jump_J": self.transfer_energy,
            "energy_balance_residual_J": rows[-1]["energy_balance_residual_J"],
            "energy_balance_closed": False,
            "tool_boundary_reset_energy_J": self.boundary_reset_energy,
            "peak_active_zone_mass_kg": max(r["active_zone_mass_kg"] for r in rows),
            "peak_penetration_m": max(r["penetration_m"] for r in rows),
            "max_strength_bound_excess_N": max(
                r["strength_force_norm_N"] - r["shear_limit_N"] for r in rows
            ),
            "peak_contact_resultant_N": max(r["resultant_N"] for r in rows),
            "peak_shear_limit_N": max(r["shear_limit_N"] for r in rows),
        }
