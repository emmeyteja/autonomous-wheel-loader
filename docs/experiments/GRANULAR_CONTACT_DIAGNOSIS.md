# Granular contact and activation diagnosis

- Scope: isolate apparent bouncing without changing CAT mechanics, full-DEM, the scoop controller, material density or friction. No RL or accepted M2.
- Implementation: `environment/simulation/granular_contact_diagnostics.py`, `particle_birth.py`, `scripts/diagnose_granular_contacts.py`, `scripts/render_granular_contacts.py`.
- Reference: Servin et al. (2021), [soil library and contact model](https://doi.org/10.1186/s40323-021-00196-3), PDF pages 7–8 and 20. The paper uses zero impact restitution, damped normal contacts, sliding friction and rolling resistance; particle-to-bulk calibration is essential. It explicitly warns about energy injection from inconsistent representations.
- Aoshima's [2024 section 5.1](https://www.mdpi.com/2673-4052/5/3/16) supplies bulk gravel values, not a complete MuJoCo contact calibration. Servin Table 1 has different named materials; its dimensionless rolling coefficient cannot simply replace MuJoCo's length-valued rolling coefficient.

## Isolated fixtures

- Ground: one 80 mm sphere dropped 0.15 m above a flat support with the resting-bank contact settings. This does not test sloped or changing heightfields.
- Bucket: same sphere dropped into the original CAT shell, held in an upward-open carry orientation. Geometry is unchanged; the vehicle mechanism and actuator work are excluded. Compiled CAT bucket contact defaults are copied rather than inadvertently inheriting grain defaults.
- Pair: two identical spheres approach at ±1 m/s in zero gravity; no ground, controller or terrain conversion.
- Bed: 50 spheres in two initially separated layers on the flat support, with common 0.1 m/s horizontal and 1 rad/s angular initial velocities. No walls, adhesive forces, forced settling or conversion. Run for 6 s.
- Contacts retain grain friction `[0.5, 0.001, 0.001]`, `condim=6`, `solref=[0.008,1]`, `solimp=[0.95,0.99,0.001]`, Newton/80 iterations/1e−9 tolerance. Logged **effective** bucket friction is `[0.85,0.85,0.003,0.001,0.001]` in native five-component contact order. No parameter search.
- Time steps 2, 1 and 0.5 ms; three repetitions at each setting. All 12 sets repeated bit for bit.

| Fixture | Normal rebound ratio, 2 ms | 1 ms | 0.5 ms | Observation |
| --- | ---: | ---: | ---: | --- |
| Flat ground | 0* | 0* | 0* | No separating contact within 2 s; final speed below 1.4e−12 m/s |
| Two spheres | 0.0792 | 0.1080 | 0.1218 | Nonzero rebound; nominal critical damping is not measured zero restitution |
| Held CAT bucket | 0.1706 | 0.1706 | 0.1724 | First-contact normal projection; oblique, changing contact geometry |
| Bed | n/a | n/a | n/a | Final maximum speeds 0.001356 / 0.001350 / 0.001348 m/s at 6 s |

`*` Zero means sustained contact over the observation interval, not identification of an exact material restitution law. The bed's first grain is not a representative restitution measurement and is excluded from the table.

Normal ratios use approach and separation relative velocities projected onto the first contact normal. Relative point velocity comes from native body Jacobians. They are not coefficients fitted to all subsequent bucket contacts. Vertical ratios are retained as explicitly labeled proxies in raw results.

No fixture's translational/rotational kinetic plus gravitational potential energy exceeds its initial value. Small stepwise increases occur during contact recovery; these measurements exclude compliant contact storage and are **not** a complete energy balance. Pair restitution remains timestep-dependent and does not reproduce the paper's zero-restitution target. Settling on a flat support does not validate repose, bulk shear, dilatancy or digging.

## Concrete activation defect

The old candidate rule checked vertical sphere-bottom clearance above a bilinearly sampled bank surface. Near a slope or edge, a sphere can have positive vertical clearance and still intersect native collision triangles laterally.

A collision-only probe copies the live state into separate native data. It queries the current native heightfield, bucket and neighboring grains without changing live solver state. In the original 5 s conservative fixed-tool run:

- 240 births; **212 born penetrating native collision geometry**.
- Worst overlap **19.24 mm** for a 40 mm radius; worst example involves the remaining bank, despite positive 2.08 mm native vertical clearance.
- Fluid-to-particle potential-energy change sums to **+121.38 J**, kinetic change −11.45 J. Mass/momentum accounting alone does not close this relocation-energy discrepancy.

The new opt-in `diagnostics.collision_safe_births=True` checks actual native contacts **before withdrawing mass**. Penetrating candidates are rejected; mass stays in the existing conservative residual field. It does not move particles upwards, change density, clamp velocities or inject cohesion. Collision masks are temporarily enabled only for the scratch query and restored in a `finally` block. The original path and default baseline remain available.

## Matched activation comparison

A saved original 5 s tool trajectory is imposed on both cases, including exactly identical positions and velocities. Guarded run repeats bit for bit. Same bank, density, particles, capacity and contact parameters.

| Metric | Original placement | Native-contact guard |
| --- | ---: | ---: |
| Created particles / slot generations | 240 | 166 |
| Births with penetration | 212 | 0 |
| Candidate attempts rejected | 0 | 1632 of 1798 |
| Peak recorded particle speed m/s | 6.633 | 3.751 |
| Final geometric bucket occupancy kg | 20.136 | **0** |
| Peak partial bucket reaction kN | 14.488 | 19.225 |
| Maximum mass error kg | 6.91e−11 | 4.55e−11 |
| Birth potential-energy change J | +121.38 | +82.43 |

This is a correctness correction, **not a successful scoop fix**. Overlap rejection changes the field/particle split; unresolved field-to-bucket stresses remain absent. The occupancy collapse means the previous payload is not a reliable reference. Peak speed falls, but this does not attribute every launch to birth overlap. Contact rebound, moving/depositing heightfield effects, residual transport and potential-energy relocation remain unresolved.

## Full-CAT sanity check

Using the unchanged feedback-a2 law, existing limits and the same initial vehicle state as the earlier run, enabling the guard completes in 14.01 s with **36.105 kg** final geometric occupancy (peak 37.494 kg), 60 mouth entries and no overlapping births among 188 created particles. Maximum bookkeeping error is 5.46e−11 kg. Partial reaction peaks at 26.75 kN. All 2927 rejected candidates remain uninstantiated; their mass is not withdrawn.

This is not the imposed-path causal comparison: feedback generates different commands and trajectories when contact changes. Maximum particle speed rises from the earlier full-CAT run's 5.29 to **6.44 m/s**, so the guard does **not** resolve all launches. Birth potential relocation remains +123.75 J. Linkage closure still reaches **1.768 mm**, and minimum floor clearance is **−3.81 mm**. No success claim follows from retained occupancy.

## Reproduce

Requires native MuJoCo/scipy/matplotlib/Pillow; bucket cases require the existing locally prepared CAT assets. No CAD is redistributed. Use fresh output directories for new experiments; completed cases are reused.

```bash
# Native contact fixtures, three repetitions at three timesteps:
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/diagnose_granular_contacts.py --output outputs/contact_new
# --no-bucket runs the ground/pair/bed fixtures without CAD.

# Save the unchanged conservative fixed-tool path:
PYTHONPATH=src .venv/bin/python -c "from wheel_loader.environment.simulation.multiscale_terrain import run; run('outputs/contact_path', diagnostics={'conservative_field':True})"
# Original versus guarded versus guarded repeat, with identical recorded path:
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/diagnose_granular_contacts.py --output outputs/contact_new --activation-path outputs/contact_path/motion.npz --birth-output outputs/birth_new

MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python scripts/render_granular_contacts.py outputs/contact_new
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/birth_new/guarded
```

Add `--cat-check` to the diagnosis command to run the single guarded full-CAT feedback case in the birth output directory.

For a separately named full-CAT controller suite, add `--collision-safe-births` to `scripts/evaluate_cat_force_scoop.py` and choose a fresh `--output`; do not mix birth policies in one comparison directory.

## Acceptance and next evidence

- Numerical checks: 244 tests passed, including dissipative ground/pair tests, repeatability and a regression where positive vertical clearance still overlaps a 30° native slope. The guard preserves live state and restores collision masks.
- Guarded birth overlap check and mass accounting pass. **Positive payload, calibrated restitution, energy closure, bulk strength and M2 remain unaccepted.** No friction increase is applied to conceal these failures.
- The supplied papers are sufficient to specify these tests. Physical calibration will additionally need representative gravel impact/settling, bulk shear/repose and tool-force measurements; another paper alone cannot identify this material and machine.
- Continue with energy-consistent representation placement, material/bank response and controlled dissipative contact identification. Do not select contact settings solely to restore payload.

[Sanitized numerical results](GRANULAR_CONTACT_RESULTS.json) and [isolated contact energy plots](GRANULAR_CONTACT_COMPARISON.png). Raw replay states, compiled models, videos and probe logs stay in ignored outputs.
