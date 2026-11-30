"""Keyboard operation of the existing CAT simulation on unloaded asphalt.

Run from the repository root. The GLFW window owns keyboard focus and polls key
release state; no key-latching, global keyboard hook, ROS or network listener.
"""

import argparse
import json
import time
from pathlib import Path

import mujoco
import numpy as np

from wheel_loader.control.keyboard import KeyboardTargets

from .paths import ASSET_ROOT

HELP = "W/S: forward/reverse\nA/D: articulate left/right\nR/F: boom raise/lower\nQ/E: bucket curl/dump\nSPACE: brake + hold posture\nBACKSPACE: reset\nESC: quit\nMouse drag: orbit; wheel: zoom"


class ManualVehicle:
    """Map physical targets to existing bounded force/torque actuators."""

    def __init__(self, model, *, data=None, vehicle_nv=None):
        self.m = model
        self.vehicle_nv = model.nv if vehicle_nv is None else vehicle_nv
        self.d = mujoco.MjData(model) if data is None else data
        joint = lambda n: model.joint(n).id
        self.names = ["liftL", "liftR", "curlL", "curlR"]
        self.acts = np.array([model.actuator(n).id for n in self.names])
        joints = [joint(n + "_slider") for n in self.names]
        self.q = model.jnt_qposadr[joints]
        self.v = model.jnt_dofadr[joints]
        waist = joint("articulation")
        self.aq = model.jnt_qposadr[waist]
        self.av = model.jnt_dofadr[waist]
        self.steer = model.actuator("steering").id
        self.wheels = ["rear_wheelL", "rear_wheelR", "front_wheelL", "front_wheelR"]
        self.wheel_act = np.array([model.actuator(n).id for n in self.wheels])
        self.wheel_v = model.jnt_dofadr[[joint(n + "_spin") for n in self.wheels]]
        self.rear = model.body("rear").id
        self.bucket = model.body("bucket").id
        self.feed = np.zeros(model.nu)
        self.targets = KeyboardTargets()
        self.reset()
        # Reuse original mesh geometry for replay clearance; never modify it.
        points = []
        for g in np.flatnonzero(model.geom_bodyid == self.bucket):
            mid = model.geom_dataid[g]
            if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            vertices = model.mesh_vert[
                model.mesh_vertadr[mid] : model.mesh_vertadr[mid]
                + model.mesh_vertnum[mid]
            ]
            world = vertices @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g]
            points.extend(
                (world - self.d.xpos[self.bucket])
                @ self.d.xmat[self.bucket].reshape(3, 3)
            )
        self.bucket_points = np.asarray(points)

    def measured(self):
        return (
            float(self.d.qpos[self.aq]),
            float(self.d.qpos[self.q[:2]].mean()),
            float(self.d.qpos[self.q[2:]].mean()),
        )

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)
        self.targets.hold(*self.measured())

    def gravity_feed(self):
        # Existing run_vehicle force-balance law, including closed-linkage rows.
        m, d = self.m, self.d
        eq = np.asarray(d.efc_type[: d.nefc]) == int(
            mujoco.mjtConstraint.mjCNSTR_EQUALITY
        )
        if mujoco.mj_isSparse(m):
            J = np.zeros((int(eq.sum()), self.vehicle_nv))
            for row, k in enumerate(np.flatnonzero(eq)):
                start = int(d.efc_J_rowadr[k])
                n = int(d.efc_J_rownnz[k])
                cols=d.efc_J_colind[start : start + n];values=d.efc_J[start : start + n]
                valid=cols<self.vehicle_nv
                J[row,cols[valid]]=values[valid]
        else:
            J = d.efc_J.reshape(d.nefc, m.nv)[eq,:self.vehicle_nv]
        A = np.zeros((self.vehicle_nv, m.nu))
        for k in range(m.nu):
            j = m.actuator_trnid[k, 0]
            A[m.jnt_dofadr[j], k] = m.actuator_gear[k, 0]
        self.feed = np.linalg.lstsq(
            np.column_stack((A, J.T))[6:], d.qfrc_bias[6:self.vehicle_nv], rcond=1e-10
        )[0][: m.nu]

    def apply(self):
        d, t = self.d, self.targets
        goal = np.array([t.lift_m, t.lift_m, t.curl_m, t.curl_m])
        d.ctrl[self.acts] = np.clip(
            self.feed[self.acts] + 8e6 * (goal - d.qpos[self.q]) - 3e5 * d.qvel[self.v],
            -140000,
            140000,
        )
        d.ctrl[self.steer] = np.clip(
            7e5 * (t.articulation_rad - d.qpos[self.aq]) - 1.4e5 * d.qvel[self.av],
            -180000,
            180000,
        )
        for n, a, v in zip(self.wheels, self.wheel_act, self.wheel_v, strict=True):
            y = 1.15 if n.endswith("L") else -1.15
            curvature = np.tan(t.articulation_rad) / 3.515
            wx = 3.515 if n.startswith("front") else 0.0
            delta = d.qpos[self.aq] if n.startswith("front") else 0.0
            rolling = (t.speed_m_s - t.speed_m_s * curvature * y) * np.cos(
                delta
            ) + t.speed_m_s * curvature * wx * np.sin(delta)
            d.ctrl[a] = np.clip(3500 * (rolling / 0.807 - d.qvel[v]), -7000, 7000)

    def clearance(self):
        return float(
            (
                self.bucket_points @ self.d.xmat[self.bucket].reshape(3, 3).T
                + self.d.xpos[self.bucket]
            )[:, 2].min()
        )


class Window:
    def __init__(self, m):
        import glfw

        self.glfw = glfw
        if not glfw.init():
            raise RuntimeError(
                "No graphical display. Run in a desktop terminal, or use --headless --demo for a recorded check."
            )
        self.window = glfw.create_window(
            1280, 800, "Wheel loader | keyboard simulation", None, None
        )
        if not self.window:
            glfw.terminate()
            raise RuntimeError("Could not open the simulation window")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        self.scene = mujoco.MjvScene(m, maxgeom=10000)
        self.context = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.camera = mujoco.MjvCamera()
        self.camera.azimuth = 125
        self.camera.elevation = -22
        self.camera.distance = 14
        self.options = mujoco.MjvOption()
        self.options.geomgroup[3] = 0
        self.last = glfw.get_cursor_pos(self.window)

        def cursor(window, x, y):
            oldx, oldy = self.last
            self.last = (x, y)
            if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
                _w, h = glfw.get_window_size(window)
                mujoco.mjv_moveCamera(
                    m,
                    mujoco.mjtMouse.mjMOUSE_ROTATE_V,
                    (x - oldx) / max(h, 1),
                    (y - oldy) / max(h, 1),
                    self.camera,
                )

        glfw.set_cursor_pos_callback(self.window, cursor)
        glfw.set_scroll_callback(
            self.window,
            lambda window, x, y: mujoco.mjv_moveCamera(
                m, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * y, self.camera
            ),
        )

    def input(self):
        g = self.glfw
        g.poll_events()
        focused = bool(g.get_window_attrib(self.window, g.FOCUSED))
        names = ["W", "S", "A", "D", "R", "F", "Q", "E", "SPACE", "BACKSPACE", "ESCAPE"]
        keys = (
            {
                n
                for n in names
                if g.get_key(self.window, getattr(g, "KEY_" + n)) == g.PRESS
            }
            if focused
            else set()
        )
        if "ESCAPE" in keys:
            g.set_window_should_close(self.window, True)
        return keys, focused

    def draw(self, vehicle, keys, focused):
        m, d = vehicle.m, vehicle.d
        g = self.glfw
        self.camera.lookat[:] = d.xpos[vehicle.rear] + [2, 0, 0.6]
        width, height = g.get_framebuffer_size(self.window)
        if width == 0 or height == 0:
            return
        viewport = mujoco.MjrRect(0, 0, width, height)
        mujoco.mjv_updateScene(
            m,
            d,
            self.options,
            None,
            self.camera,
            mujoco.mjtCatBit.mjCAT_ALL,
            self.scene,
        )
        mujoco.mjr_render(viewport, self.scene, self.context)
        t = vehicle.targets
        text = f"SIMULATION ONLY | uncalibrated CAT model\nFocus: {focused} | keys: {' '.join(sorted(keys)) or 'none'}\nSpeed target {t.speed_m_s:+.2f} m/s\nArticulation {d.qpos[vehicle.aq]:+.3f} rad\nLift stroke {self.dfloat(d.qpos[vehicle.q[:2]].mean())} m\nCurl stroke {self.dfloat(d.qpos[vehicle.q[2:]].mean())} m"
        mujoco.mjr_overlay(
            mujoco.mjtFont.mjFONT_NORMAL,
            mujoco.mjtGridPos.mjGRID_TOPLEFT,
            viewport,
            HELP,
            text,
            self.context,
        )
        g.swap_buffers(self.window)

    @staticmethod
    def dfloat(x):
        return f"{x:+.3f}"

    def close(self):
        self.context.free()
        self.glfw.destroy_window(self.window)
        self.glfw.terminate()


def demo_keys(t):
    """Deterministic synthetic held-key tape; never claimed as human input."""
    if 2 <= t < 6:
        return {"Q"}
    if 6 <= t < 9:
        return {"R"}
    if 9 <= t < 12:
        return {"W", "A"}
    if 13 <= t < 16:
        return {"S", "D"}
    if 17 <= t < 19:
        return {"E"}
    return {"SPACE"}


def run(output, *, headless=False, demo=False, duration=None, speed_limit=0.75):
    if headless and (not demo or duration is None):
        raise ValueError("Headless mode requires --demo and --duration")
    if duration is not None and (not np.isfinite(duration) or duration <= 0):
        raise ValueError("Positive finite duration required")
    if not np.isfinite(speed_limit) or not 0 < speed_limit <= 1.5:
        raise ValueError("Speed limit must be in (0,1.5] m/s")
    path = ASSET_ROOT / "vehicle_model.xml"
    if not path.exists():
        raise FileNotFoundError(
            "Existing local CAT vehicle_model.xml is required; see docs/simulation/CAT_PROTOTYPE.md"
        )
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    m = mujoco.MjModel.from_xml_path(str(path))
    vehicle = ManualVehicle(m)
    d = vehicle.d
    window = None
    record = {
        k: []
        for k in [
            "time",
            "qpos",
            "qvel",
            "efforts",
            "states",
            "equality_residual",
            "phase",
            "stroke_reference",
            "keys",
            "focused",
            "speed_reference",
            "articulation_reference",
        ]
    }
    warnings = np.zeros(len(d.warning), int)
    step = 0
    reset_held = False
    started = time.monotonic()
    try:
        if not headless:
            window = Window(m)
        while duration is None or step * m.opt.timestep <= duration + 1e-10:
            wall = time.monotonic()
            keys, focused = (set(), True) if headless else window.input()
            if window is not None and window.glfw.window_should_close(window.window):
                break
            if demo:
                keys = demo_keys(step * m.opt.timestep) if focused else {"SPACE"}
            if "BACKSPACE" in keys and not reset_held:
                vehicle.reset()
            reset_held = "BACKSPACE" in keys
            vehicle.targets.update(
                keys,
                0.02,
                focused=focused,
                measured=vehicle.measured(),
                speed_limit=speed_limit,
            )
            for _ in range(10):
                if duration is not None and step * m.opt.timestep > duration + 1e-10:
                    break
                if step % 5 == 0:
                    vehicle.gravity_feed()
                vehicle.apply()
                if step % 10 == 0:
                    eq = np.asarray(d.efc_type[: d.nefc]) == int(
                        mujoco.mjtConstraint.mjCNSTR_EQUALITY
                    )
                    residual = float(np.max(abs(d.efc_pos[: d.nefc][eq])))
                    record["time"].append(step * m.opt.timestep)
                    record["qpos"].append(d.qpos.copy())
                    record["qvel"].append(d.qvel.copy())
                    record["efforts"].append(d.ctrl.copy())
                    record["states"].append(
                        np.r_[
                            d.xpos[vehicle.rear],
                            d.xpos[vehicle.bucket],
                            vehicle.clearance(),
                            d.qpos[vehicle.aq],
                        ]
                    )
                    record["equality_residual"].append(residual)
                    record["phase"].append(
                        ("synthetic key test " if demo else "keyboard ")
                        + (" ".join(sorted(keys)) or "hold")
                    )
                    record["stroke_reference"].append(
                        [vehicle.targets.lift_m] * 2 + [vehicle.targets.curl_m] * 2
                    )
                    record["keys"].append(" ".join(sorted(keys)))
                    record["focused"].append(focused)
                    record["speed_reference"].append(vehicle.targets.speed_m_s)
                    record["articulation_reference"].append(
                        vehicle.targets.articulation_rad
                    )
                mujoco.mj_step(m, d)
                step += 1
                if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
                    raise RuntimeError("Nonfinite simulation state")
                warnings = np.maximum(warnings, [w.number for w in d.warning])
            if window is not None:
                window.draw(vehicle, keys, focused)
                time.sleep(max(0, 0.02 - (time.monotonic() - wall)))
    finally:
        if window is not None:
            window.close()
        if record["time"]:
            np.savez_compressed(out / "motion.npz", **record)
            mujoco.mj_saveModel(m, str(out / "compiled_model.mjb"), None)
            result = {
                "experiment": "keyboard CAT simulation",
                "input_source": "synthetic held-key tape"
                if demo
                else "focused GLFW keyboard polling",
                "duration_s": record["time"][-1],
                "wall_s": time.monotonic() - started,
                "solver_warning_counts": warnings.tolist(),
                "peak_equality_position_residual_m": max(record["equality_residual"]),
                "min_bucket_clearance_m": min(x[6] for x in record["states"]),
                "initial_rear_xyz": record["states"][0][:3].tolist(),
                "final_rear_xyz": record["states"][-1][:3].tolist(),
                "terrain": "unloaded asphalt; no material coupling",
                "hardware_interface": False,
            }
            (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(result, indent=2))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--output",
        type=Path,
        default=Path("outputs/cat_keyboard") / time.strftime("%Y%m%d_%H%M%S"),
    )
    p.add_argument("--duration", type=float)
    p.add_argument("--speed-limit", type=float, default=0.75)
    p.add_argument("--headless", action="store_true")
    p.add_argument("--demo", action="store_true")
    a = p.parse_args()
    run(
        a.output,
        headless=a.headless,
        demo=a.demo,
        duration=a.duration,
        speed_limit=a.speed_limit,
    )


if __name__ == "__main__":
    main()
