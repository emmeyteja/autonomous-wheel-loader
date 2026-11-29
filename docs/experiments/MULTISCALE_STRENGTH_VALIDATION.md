# Multiscale aggregate-strength penetration validation

Status: **research validation fixture, not calibrated material physics; no M2 integration**.

## Scope and preservation

- Baseline: `26dca96`, including its approximately 48.6 kg fine-case geometric bucket occupancy. Its original outputs, default fixture, full-DEM backend, CAT mechanism and M2 controller are preserved.
- New opt-in `run(..., validation={...})` reuses the existing continuum bank, local particle pool, advection, mouth-crossing detector, accounting and CAT bucket collision shell.
- This is a bucket-only prescribed-boundary experiment, not a whole-machine force validation or a scoop/breakout cycle. Its results are not directly comparable with the baseline's compliant servo trajectories.
- The inspection and implementation sequence are recorded in `MULTISCALE_STRENGTH_PLAN.md`.

## Material and strength law

Reference bulk density 1727 kg/m³, cohesion 0 Pa, internal friction 32 degrees, dilatancy reference 8 degrees; solid particle density 2590 kg/m³. These reproduce the project's Aoshima-inspired reference parameters, not measurements of this specific pile. Sources: [Aoshima et al., 2024, section 5.1](https://www.mdpi.com/2673-4052/5/3/16) and [Servin et al., 2021](https://doi.org/10.1186/s40323-021-00196-3), especially the failure wedge, conservative mass exchange and aggregate coupling discussion. The present closure is our deliberately simplified experiment; it does not reproduce their aggregate constraint solver.

For active aggregate mass M and estimated failure-plane area A:

- Unit failure-plane normal `n=(-sin(theta),0,cos(theta))`.
- Weight-supported compression `N=M*g*cos(theta)`, normal stress `sigma_n=N/A`.
- Mohr-Coulomb shear strength `tau_max=c+sigma_n*tan(phi)`; capacity `T_max=A*tau_max`.
- Aggregate COM tangential speed `v_t=v_COM-n*(n dot v_COM)`.
- Tangential plastic impulse magnitude `J=min(T_max*dt, M*|v_t|)`, opposite sliding.
- Apply common velocity increment `delta_v=-J*v_t/(M*|v_t|)` to members, preserving their internal relative velocities.

The projection is applied before each native step by operator splitting; it does not simultaneously solve normal contact and static stick/slip with the tool. The exact aggregate kinetic change is `M*(v_COM dot delta_v + |delta_v|²/2) <= 0` up to roundoff. This is a stopping-momentum-limited plastic projection, with **no damping coefficient**. It acts collectively on selected resolved particles and the active fluid velocity field; it is not a change to individual particle friction. Detached material above the original free surface is excluded from this bank-supported aggregate.

Important approximations:

- Bank mobilization is still triggered geometrically by `activate`, before a solved tool/aggregate yield constraint. The new projection resists motion of already active material; it does not yet enforce the work required to fail intact bank soil. Gravity-driven ingress can therefore coexist with small tool work.
- Normal load is a **quasi-static weight closure**, not measured confinement or a solved stress field. Tool compression, lateral confinement, aggregate rotation, tensile separation and multiple interacting wedges are not solved.
- Dilatancy 8 degrees is recorded but **no dilatant volume-flow rule is implemented**. No extra volume, mass or upward impulse is invented from this value.
- Residual fluid velocity remains prescribed by existing particle-field advection; its momentum is not conservatively transported or coupled back to the tool. Projection of that field is therefore not a complete dynamic fluid/aggregate model.
- Native particle-to-bank contacts are normal-only in validation mode. This avoids counting native bank shear and the new bank shear projection twice. Particle-particle and bucket-particle native parameters remain unchanged. Their contribution to bulk strength still requires independent calibration.
- Bank strength force is a force **on soil from the bank**, not a bucket-force measurement. It is never simply added to bucket contact reactions.

## Force, work and energy audit

`force_audit.json` records at 500 Hz (every 2 ms physics step):

- World resultant vector, `|sum F_i|`, separately `sum |F_i|`.
- Vector sums of normal and tangential contact components; these use each native contact normal, not one global bucket normal.
- Contact count and moment about the bucket's parent/body reference, including native rolling/torsional contact torques and `r cross F`.
- Estimated normal load/stress, shear capacity, actual aggregate shear force and plastic dissipation.
- Active-zone **stock**, geometric bucket stock, and edge depth below the initial discretized free surface. Bucket membership is sampled at the existing 100 Hz material/control cadence.
- Signed contact work on soil `integral(-F_on_bucket dot v_bucket dt)` by trapezoidal integration. It is mechanical boundary work, not fuel consumption. Bucket orientation is fixed, so angular boundary work is zero.
- Soil energy: resting-column gravitational energy, fluid-cell gravitational/translational energy, and live-particle gravitational/translational/rotational energy. Parked slots and prescribed tool inertia are excluded.
- Energy jumps during the instantaneous conversion/advection block, separately from native integration and aggregate projection.

The reported unclosed balance is `E_soil(t)-E_soil(0)-W_tool+D_plastic+D_deposit`. Native contact dissipation/elastic storage, exited material energy, voxel-centroid conversion work, particle birth-position work and prescribed fluid-velocity changes do not yet form a complete energy ledger. Consequently a small residual alone would not establish physical energy validation. Tool kinetic-energy resets are recorded separately; they are not counted as work on soil.

Peak cutting force is the maximum opposing X component during the advancing interval (0.5–3.5 s); all-phase resultant peaks are logged separately. Positive and returned boundary work are also separated in the summary.

The `strength`, `force_feedback` and `force_audit` switches are independent. `force_feedback=False` evaluates the new law without applying its impulse; native collision response remains active. `force_audit=False` disables wrench measurements. All reported strength-on experiments apply the aggregate impulse. Disabling the audit does not disable strength. The strength-off control retains the same normal-only bank interface and prescribed trajectory, isolating the new shear projection.

## Controlled configuration and acceptance

- One physical analytic trapezoidal pile: 0.75 m maximum height, 27 degree side slopes, original support x=0.8..5 m and |y|<=2.3 m, fixed domain x=-2..6 m, y=-3..3 m.
- Same 10 mm quadrature partitions the same physical material into each grid's node-centered control volumes, without changing density to match mass. Interpolated discrete surfaces still differ as a numerical approximation.
- Planned combined refinement: `(cell, diameter)=(0.20,0.12)`, `(0.10,0.08)`, `(0.05,0.06)` m. Additional one-factor study: **cell 0.10 m throughout**, particle diameters **0.12, 0.10, 0.08 m**. The latter isolates particle resolution with literally identical discretized initial banks. Diameter is numerical, not physical PSD. Pool capacity 1024 in every case.
- Same bucket geometry, mass/inertia, initial edge `(0.65,0,0.18)` m and fixed -0.71 rad bucket orientation. Vehicle mechanisms are not edited or exercised here.
- Same imposed x displacement: hold 0.5 s, smoothstep 1.2 m penetration over 3 s, hold to 5 s; imposed z displacement zero. Actual boundary positions/velocities are reset every physics step; native contacts see the prescribed velocity. This is explicitly a moving boundary, not an actuator/controller benchmark.
- MuJoCo Newton solver, 80 iterations, tolerance 1e-9, implicitfast, 2 ms timestep; existing contact stabilization `.008 1` / `.95 .99 .001`. These numerical parameters are not soil strength.
- Three identical `(cell,d)=(0.10,0.08)` m runs, plus its strength-off control. No per-resolution material/contact tuning.

Acceptance thresholds were specified before the final runs:

- Mass error <= max(1e-8 kg, initial mass * 1e-12); identical repeats require zero recorded state/height/fluid differences.
- Actual sampled bucket path discrepancy <1e-12 m.
- Positive active mass, verified mouth crossing/acquisition, finite nonzero opposing bucket force, no native solver warnings.
- Plastic energy gain <=1e-10 J and shear-bound excess <=1e-8 N.
- Medium/fine relative differences <=10% in endpoint bucket mass, peak opposing force, work, active mass, penetration and height-change volume; final common-grid height RMS <=0.02 m.
- Energy residual <=max(1 J,1% of boundary work) is a **necessary screening check only**. A full energy closure is still missing and explicitly blocks physical acceptance.

## Reproduction

Requires native MuJoCo 3.12, SciPy/Matplotlib and the existing local CAT bucket asset bundle used by the baseline. No CAD files, meshes or additional vehicle models are included in this change.

```bash
PYTHONPATH=src .venv/bin/python scripts/validate_multiscale_strength.py --study particles --run
PYTHONPATH=src .venv/bin/python scripts/validate_multiscale_strength.py --study particles --check
# Optional, expensive combined fine-grid/fine-particle attempt (fresh output):
PYTHONPATH=src timeout 1200s .venv/bin/python scripts/validate_multiscale_strength.py --run --case fine --root outputs/multiscale_fine_retry
# A single fresh deterministic penetration run:
PYTHONPATH=src .venv/bin/python scripts/validate_multiscale_strength.py --run --case medium --root outputs/multiscale_strength_single
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/multiscale_strength_v3/medium
```

Existing folders are never overwritten. `--check` exits nonzero when scientific acceptance fails; unit-test success is separate from that result. Raw outputs and replay remain ignored/local; summary values below and `results/multiscale_strength_particles.json` are committed for review. The optional timeout command returns 124 if interrupted; it cannot be treated as a completed experiment.

## Quantitative results

The **completed particle-only study** holds the continuum grid at 0.10 m. All three initial masses are **11988.477594346 kg**, with zero spread. Actual sampled bucket position and velocity differences across cases are both zero. Three 0.08 m-particle repetitions have identical qpos, qvel, height, fluid mass, force and moment histories.

| Metric | Coarse particles | Medium particles | Fine particles |
| --- | ---: | ---: | ---: |
| Particle diameter / m | 0.12 | 0.10 | 0.08 |
| Unique verified acquired mass / kg | 0.00 | 55.60 | 64.57 |
| Bucket stock at 5 s / kg | 0.00 | 37.97 | 59.02 |
| Peak opposing force during advance / N | -0.0 | 5669.2 | 878.9 |
| Signed boundary work / J | 0.000 | 8.692 | 5.258 |
| Peak active-zone stock / kg | 187.36 | 162.10 | 166.46 |
| Maximum penetration / m | 0.355002 | 0.355002 | 0.355002 |
| Bank height-change L1 volume / m³ | 0.225360 | 0.263307 | 0.258723 |
| Maximum mass residual / kg | 2.183e-11 | 2.728e-11 | 2.365e-11 |
| Unclosed energy residual / J | 155.701 | 90.308 | 29.778 |
| Wall time / s (shared host) | 18.8 | 55.8 | 180.8 |

Bucket stock is computed from native sphere masses classified geometrically inside the cavity; it is **not measured real load or validated breakout retention**. Acquired mass counts unique verified mouth-entry generations once. Bank height-change volume includes material transferred into active representations; it is not delivered volume.

Wall times include shared host load for the fine-grid attempt, repeats and supplemental checks. They are computational-cost observations, not a dedicated performance ranking.

![Recorded contact, material, work and energy comparison](figures/multiscale_strength_particles.png)

![Recorded bank deformation on a shared height scale](figures/multiscale_strength_heightfields.png)

## Supplementary combined grid/particle refinement

| Grid / particle diameter (m) | Bucket stock at 5 s (kg) | Wall time (s) | Status |
| --- | ---: | ---: | --- |
| 0.20 / 0.12 | 0.000 | 5.2 | Completed; no bucket contact/acquisition |
| 0.10 / 0.08 | 59.018 | 180.8 | Completed; force/energy not validated |
| 0.05 / 0.06 | Unavailable | 1200.0 cap | **Interrupted; no full-duration result** |

The extra fine-grid attempt exceeded a 20-minute wall budget, adopted after observing its cost. It was interrupted without a partial-state checkpoint; no final payload, force, deformation, conservation or warning metrics are claimed for it. `fine/run_status.json` records this failure. The **combined refinement study is incomplete**, and no convergence claim is made for it. The particle-only study above is complete and independently fails the unchanged convergence thresholds. This diagnostic was added to separate particle-size effects from grid effects, not to obtain a passing result.

## Acceptance and interpretation

**207 tests pass** (existing configured unit/mechanical suite plus native fixture tests); one existing Dash/pytest deprecation warning. The deterministic physics acceptance command **fails with exit code 1**. These outcomes are distinct.

- Pass: mass accounting, identical boundary trajectory, three-run repeatability, active-zone generation, bounded/dissipative aggregate projection, no native solver warnings.
- Fail: verified bucket transfer in every resolution (coarse has none), meaningful nonzero cutting response at every resolution (coarse has none), energy screening/complete fluid momentum ledger, and resolution convergence.
- From 0.10 to 0.08 m particles: endpoint bucket mass differs **35.7%**, peak cutting force **545.0%**, signed work **65.3%**. All exceed the unchanged 10% criterion.
- Active stock differs only **2.6%** and height-change volume **1.8%**; penetration is identical. Global final-bank RMS difference is **0.014884 m** (initial pile footprint RMS **0.023273 m**). Agreement in these geometric measures does not establish force or payload convergence.
- Strength-off control: endpoint bucket stock **57.630 kg**, signed work **8.652 J**; strength-on **59.018 kg**, **5.258 J**. No parameter was chosen to increase payload. This comparison demonstrates an effect of the law, not calibrated resistance.
- Fresh default-baseline regression reproduces saved `bucket_v2_repeat_1` **bit for bit** in qpos, qvel, height, fluid mass and metric rows. The original approximately 48.6 kg baseline behavior is preserved.

### Diagnosed causes and remaining uncertainty

1. **Particle contact topology/source clearance remains resolution dependent.** At fixed 0.10 m continuum resolution, 0.12 m particles never contact the bucket, while smaller particles enter it. Thus heightfield refinement alone cannot explain the difference. Activation clearance, lattice packing, sphere geometry versus the bucket opening, and native contact topology remain numerical bottlenecks. They are not corrected by changing a bulk friction number.
2. **Activation and tool loading are not a coupled yield solve.** The continuum is cut geometrically into a failure wedge. Material can fall into the bucket under gravity after conversion. Weight-based aggregate shear provides bounded resistance, but has no simultaneous tool-interface/failure-plane normal-load solve. Servin equations 30–38 explicitly couple these interfaces; this prototype does not. Coarse cases with positive active mass and zero bucket force expose that missing coupling.
3. **Conversion and transport do not preserve energy/momentum.** The audit separately measures instantaneous conversion/advection energy changes. Finite voxel-centroid heights, birth/deposition locations, prescribed fluid velocity replacement, unrecorded native dissipation/elastic storage and boundary energy flux prevent closure. The local plastic projection passes its dissipation proof; the whole model does not pass an energy proof. Its endpoint energy residuals above are not a calibrated estimate of physical dissipation.
4. **Constitutive assumptions remain incomplete.** Normal confinement is approximated from weight; dilatancy is not implemented; coarse particle friction has no measured bulk calibration; there is no rotational aggregate solve. The replay also shows a sawtooth bank surface seam. No mechanism/force accuracy is inferred from the image.

## Recommendation

**Do not resume M2 controller integration.** Keep this as a failing diagnostic with preserved baseline.

- Next implement and independently test coupled normal/tool/failure-plane aggregate constraints, including stick/slip and explicit work transfer, before using the mechanism/controller to compensate for missing terrain forces.
- Close conversion and unresolved transport momentum/energy accounting, including native dissipation and exited-energy terms. Keep dilatancy explicitly unimplemented until its volume/work coupling is justified.
- Repeat these same prescribed-boundary cases and predeclared thresholds. Calibrate bulk shear and tool force/work against independent material/tool tests before claiming physical validation. No PPO, world-model work, vehicle geometry changes or full-DEM tuning occurred.
