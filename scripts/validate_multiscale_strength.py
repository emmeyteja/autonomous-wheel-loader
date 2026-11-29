"""Controlled penetration study: report failed physics gates without tuning."""

import argparse
import json
from pathlib import Path

import numpy as np

from wheel_loader.environment.simulation.multiscale_terrain import run

CASES = [
    ("coarse", 0.2, 0.12, True),
    ("medium", 0.1, 0.08, True),
    ("fine", 0.05, 0.06, True),
    ("medium_repeat_2", 0.1, 0.08, True),
    ("medium_repeat_3", 0.1, 0.08, True),
    ("medium_strength_off", 0.1, 0.08, False),
    ("particle_coarse", 0.1, 0.12, True),
    ("particle_medium", 0.1, 0.10, True),
]


STUDIES = {
    "combined": ("coarse", "medium", "fine"),
    "particles": ("particle_coarse", "particle_medium", "medium"),
}


def analyze(root, study="combined"):
    import matplotlib
    import mujoco
    from scipy.integrate import trapezoid

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    physical = list(STUDIES[study])
    results = {}
    histories = {}
    states = {}
    fig, axes = plt.subplots(2, 3, figsize=(14, 8))
    for name, cell, diameter, strength in CASES:
        folder = root / name
        if not (folder / "result.json").exists():
            status_path = folder / "run_status.json"
            results[name] = (
                json.loads(status_path.read_text())
                if status_path.exists()
                else {
                    "completed": False,
                    "status": "No full-duration result; not eligible for comparison",
                }
            )
            if name in physical:
                raise RuntimeError(f"Required resolution case {name} is incomplete")
            continue
        r = json.loads((folder / "result.json").read_text())
        a = json.loads((folder / "force_audit.json").read_text())
        with np.load(folder / "motion.npz") as f:
            s = {k: f[k] for k in f.files}
        progress = np.clip((np.array([v["time_s"] for v in a]) - 0.5) / 3, 0, 1)
        vx = 1.2 * 6 * progress * (1 - progress) / 3
        power = -np.array([v["force_N"][0] for v in a]) * vx
        time = np.array([v["time_s"] for v in a])
        states[name] = s
        histories[name] = a
        model = mujoco.MjModel.from_binary_path(str(folder / "compiled_model.mjb"))
        bodies = np.array(
            [model.body(f"active_{i}").id for i in range(s["active"].shape[1])]
        )
        q = model.jnt_qposadr[model.body_jntadr[bodies]]
        born = s["active"] & ~np.vstack(
            [np.zeros((1, len(bodies)), bool), s["active"][:-1]]
        )
        ts, ids = np.nonzero(born)
        xyz = s["qpos"][ts[:, None], q[ids, None] + np.arange(3)]
        gap = xyz[:, 0] - s["rows"][ts, 1] - diameter / 2
        results[name] = dict(
            completed=True,
            observed_activation_edge_gap_min_m=float(gap.min()) if len(gap) else None,
            observed_activation_edge_gap_median_m=float(np.median(gap))
            if len(gap)
            else None,
            contact_samples_while_advancing=sum(
                v["contact_count"] > 0 for v in a if 0.5 < v["time_s"] < 3.5
            ),
            contact_samples_in_hold=sum(
                v["contact_count"] > 0 for v in a if v["time_s"] >= 3.5
            ),
            peak_sum_contact_magnitudes_N=max(v["sum_magnitudes_N"] for v in a),
            peak_contact_normal_resultant_N=max(
                float(np.linalg.norm(v["normal_force_N"])) for v in a
            ),
            peak_contact_shear_resultant_N=max(
                float(np.linalg.norm(v["shear_force_N"])) for v in a
            ),
            finite_force_history=bool(
                np.isfinite(
                    [
                        [
                            *v["force_N"],
                            *v["moment_Nm"],
                            v["normal_stress_Pa"],
                            v["shear_limit_N"],
                        ]
                        for v in a
                    ]
                ).all()
            ),
            peak_contact_moment_Nm=max(
                float(np.linalg.norm(v["moment_Nm"])) for v in a
            ),
            cell_m=cell,
            diameter_m=diameter,
            initial_mass_kg=r["final_accounting"]["initial_pile_mass_kg"],
            bucket_mass_kg=r["final_bucket_mass_kg"],
            mouth_entries=r["mouth_entry_events"],
            verified_acquired_generations=r["verified_acquired_generations"],
            peak_cutting_force_N=max(
                max(-v["force_N"][0], 0) for v in a if 0.5 <= v["time_s"] <= 3.5
            ),
            positive_boundary_work_J=float(trapezoid(np.maximum(power, 0), time)),
            returned_boundary_work_J=float(-trapezoid(np.minimum(power, 0), time)),
            acquired_mass_kg=r["verified_acquired_generations"]
            * (
                4
                / 3
                * np.pi
                * (diameter / 2) ** 3
                * r["material"]["solid_density_kg_m3"]
            ),
            **r["validation"],
            peak_bucket_mass_kg=r["max_bucket_mass_kg"],
            minimum_hold_bucket_mass_kg=r[
                "minimum_bucket_mass_during_final_half_second_kg"
            ],
            max_live_particle_count=r["max_live_particle_count"],
            final_fluid_mass_kg=r["final_accounting"]["fluidized_mass_kg"],
            mass_error_kg=r["max_mass_residual_kg"],
            wall_s=r["wall_s"],
            height_change_l1_m3=float(
                abs(s["height"][-1] - s["initial_height"]).sum() * cell**2
            ),
            warnings=r["solver_warning_counts"],
        )
        if name not in physical:
            continue
        t = [v["time_s"] for v in a]
        axes[0, 0].plot(
            t,
            [-v["force_N"][0] for v in a],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
        axes[0, 1].plot(
            t,
            [v["bucket_mass_kg"] for v in a],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
        axes[0, 2].plot(
            t,
            [v["active_zone_mass_kg"] for v in a],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
        axes[1, 0].plot(
            t,
            [v["tool_work_J"] for v in a],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
        axes[1, 1].plot(
            t,
            [v["energy_balance_residual_J"] for v in a],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
        centre = np.argmin(abs(s["y"]))
        axes[1, 2].plot(
            s["x"],
            s["height"][-1, centre],
            label=f"grid={cell:.2f}, d={diameter:.2f} m",
        )
    reference = states["medium"]
    centre = np.argmin(abs(reference["y"]))
    axes[1, 2].plot(
        reference["x"], reference["initial_height"][centre], "k--", label="Initial bank"
    )
    titles = [
        "Opposing X contact force",
        "Bucket occupancy (no breakout)",
        "Active wedge stock",
        "Boundary work (not fuel)",
        "Unclosed soil energy balance",
        "Final bank centre line",
    ]
    units = [
        "Force / N",
        "Mass / kg",
        "Mass / kg",
        "Work / J",
        "Residual / J",
        "Height / m",
    ]
    for i, ax in enumerate(axes.flat):
        ax.set(
            title=titles[i],
            xlabel="World X / m" if i == 5 else "Time / s",
            ylabel=units[i],
        )
        ax.grid(alpha=0.2)
        ax.legend()
    fig.suptitle(
        "Multiscale strength validation — numerical study, NOT physical validation"
    )
    fig.tight_layout()
    suffix = "" if study == "combined" else "_particles"
    fig.savefig(root / f"comparison{suffix}.png", dpi=160)
    plt.close(fig)
    base = states["medium"]
    repeatability = []
    for name in ("medium_repeat_2", "medium_repeat_3"):
        repeatability.append(
            dict(
                name=name,
                force_N=float(
                    abs(
                        np.array([r["force_N"] for r in histories[name]])
                        - np.array([r["force_N"] for r in histories["medium"]])
                    ).max()
                ),
                moment_Nm=float(
                    abs(
                        np.array([r["moment_Nm"] for r in histories[name]])
                        - np.array([r["moment_Nm"] for r in histories["medium"]])
                    ).max()
                ),
                **{
                    k: float(np.max(abs(states[name][k] - base[k])))
                    for k in ("qpos", "qvel", "height", "fluid_column_mass")
                },
            )
        )
    # Require actual bucket boundary poses, not servo references, to agree.
    path_error = max(
        float(abs(states[n]["qpos"][:, :2] - base["qpos"][:, :2]).max())
        for n in physical
    )
    force_path_error = max(
        float(
            abs(
                np.asarray([v["reference_xyz"] for v in histories[n]])
                - np.asarray([v["reference_xyz"] for v in histories["medium"]])
            ).max()
        )
        for n in physical
    )
    path_error = max(path_error, force_path_error)
    velocity_error = max(
        float(abs(states[n]["qvel"][:, :2] - base["qvel"][:, :2]).max())
        for n in physical
    )
    initial_mass_error = max(results[n]["initial_mass_kg"] for n in physical) - min(
        results[n]["initial_mass_kg"] for n in physical
    )
    assert path_error < 1e-12 and velocity_error < 1e-12 and initial_mass_error < 1e-9
    comparisons = {}
    for metric in (
        "bucket_mass_kg",
        "peak_cutting_force_N",
        "tool_work_J",
        "peak_active_zone_mass_kg",
        "peak_penetration_m",
        "height_change_l1_m3",
    ):
        c, m, f = (results[n][metric] for n in physical)
        comparisons[metric] = {
            "coarse": c,
            "medium": m,
            "fine": f,
            "medium_fine_relative_difference": abs(m - f) / max(abs(f), 1e-12),
        }
    # Compare final heightfields at fixed common spatial samples; no per-case normalization.
    X, Y = np.meshgrid(base["x"], base["y"])
    heights = {}
    from scipy.interpolate import RegularGridInterpolator

    for n in physical:
        s = states[n]
        heights[n] = RegularGridInterpolator((s["y"], s["x"]), s["height"][-1])(
            np.stack([Y, X], -1)
        )
    height_rms = float(
        np.sqrt(np.mean((heights[physical[1]] - heights[physical[2]]) ** 2))
    )
    diff = heights[physical[1]] - heights[physical[2]]
    footprint = base["initial_height"] > 0
    footprint_rms = float(np.sqrt(np.mean(diff[footprint] ** 2)))
    field_fig, field_axes = plt.subplots(
        1, 3, figsize=(12, 3.5), sharex=True, sharey=True
    )
    limit = max(float(abs(heights[n] - base["initial_height"]).max()) for n in physical)
    for ax, n in zip(field_axes, physical, strict=True):
        image = ax.imshow(
            heights[n] - base["initial_height"],
            origin="lower",
            extent=[base["x"][0], base["x"][-1], base["y"][0], base["y"][-1]],
            vmin=-limit,
            vmax=limit,
            cmap="RdBu_r",
        )
        ax.set(
            title=f"grid={results[n]['cell_m']:.2f}, d={results[n]['diameter_m']:.2f} m",
            xlabel="World X / m",
            ylabel="World Y / m",
        )
    field_fig.colorbar(
        image,
        ax=list(field_axes),
        label="Final minus initial bank height / m",
        shrink=0.8,
    )
    field_fig.suptitle(
        "Recorded 5 s penetration — bank deformation; active material is accounted separately"
    )
    field_fig.savefig(root / f"heightfields{suffix}.png", dpi=160)
    plt.close(field_fig)
    # Predeclared gates: 10% medium/fine scalar agreement, 20mm height RMS,
    # 1e-8kg/1e-12-relative mass tolerance, 1J or 1%-work energy tolerance.
    convergence = (
        all(v["medium_fine_relative_difference"] <= 0.1 for v in comparisons.values())
        and height_rms <= 0.02
    )
    energy = all(
        abs(results[n]["energy_balance_residual_J"])
        <= max(1.0, 0.01 * abs(results[n]["tool_work_J"]))
        for n in physical
    )
    gates = {
        "mass_conservation": all(
            results[n]["mass_error_kg"]
            <= max(1e-8, results[n]["initial_mass_kg"] * 1e-12)
            for n in physical
        ),
        "repeatability": all(
            all(v == 0 for k, v in r.items() if k != "name") for r in repeatability
        ),
        "identical_bucket_path": path_error < 1e-12,
        "active_zone": all(
            results[n]["peak_active_zone_mass_kg"] > 0 for n in physical
        ),
        "bounded_dissipative_strength": all(
            results[n]["max_positive_projection_energy_J"] <= 1e-10
            and results[n]["max_strength_bound_excess_N"] <= 1e-8
            for n in physical
        ),
        "actual_bucket_transfer": all(
            results[n]["verified_acquired_generations"] > 0 for n in physical
        ),
        "finite_nonzero_contact_response": all(
            results[n]["finite_force_history"]
            and np.isfinite(results[n]["peak_cutting_force_N"])
            and results[n]["peak_cutting_force_N"] > 0
            for n in physical
        ),
        "no_solver_warnings": all(not any(results[n]["warnings"]) for n in physical),
        "energy_closure": energy,
        "complete_energy_and_fluid_momentum_ledger": False,
        "resolution_convergence": convergence,
    }
    summary = {
        "cases": results,
        "repeatability": repeatability,
        "max_actual_path_error_m": path_error,
        "max_actual_velocity_error_m_s": velocity_error,
        "initial_mass_spread_kg": initial_mass_error,
        "all_cases_completed": all(r["completed"] for r in results.values()),
        "selected_resolution_cases_completed": all(
            results[n]["completed"] for n in physical
        ),
        "supplementary_combined_refinement_completed": all(
            results[n]["completed"] for n in STUDIES["combined"]
        ),
        "study": study,
        "resolution_case_ids_coarse_medium_fine": physical,
        "comparison_type": "Uncalibrated bucket-only numerical penetration study; not physical validation",
        "runtime_note": "Fine and repeat/control runs shared host resources; wall times are not a dedicated speed benchmark",
        "comparison": comparisons,
        "medium_fine_height_rms_m": height_rms,
        "medium_fine_height_rms_over_initial_pile_footprint_m": footprint_rms,
        "gates": gates,
        "accepted": all(gates.values()),
        "m2_integration_allowed": False,
    }
    (root / f"summary{suffix}.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("outputs/multiscale_strength_v3"))
    p.add_argument("--run", action="store_true")
    p.add_argument(
        "--check",
        action="store_true",
        help="Exit nonzero if scientific acceptance fails",
    )
    p.add_argument("--case", choices=[c[0] for c in CASES])
    p.add_argument("--study", choices=list(STUDIES), default="combined")
    a = p.parse_args()
    if a.run:
        for name, cell, diameter, strength in CASES:
            if a.case is not None and name != a.case:
                continue
            if (
                a.case is None
                and a.study == "particles"
                and name
                not in {
                    *STUDIES["particles"],
                    "medium_repeat_2",
                    "medium_repeat_3",
                    "medium_strength_off",
                }
            ):
                continue
            run(
                a.root / name,
                cell=cell,
                diameter=diameter,
                capacity=1024,
                duration=5,
                validation={"strength": strength, "force_audit": True},
            )
    if a.case is not None:
        return
    summary = analyze(a.root, a.study)
    if a.check and not summary["accepted"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
