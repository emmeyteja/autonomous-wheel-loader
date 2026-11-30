# Multiscale terrain: single-tool prototype

- Backend/configuration: `multiscale_terrain`, selected explicitly by `configs/terrain/multiscale_terrain.yaml` and its experiment entry point. It is not an alias for the reserved production `multiscale_dem` registry entry.
- Resting soil is a height-column mass state with reconstructed voxel occupancy and compaction. There are no initial soil particles. A separate 3D Eulerian field holds unresolved active mass.
- Only the moving cutting-edge failure wedge liberates resting mass. New particles inherit local transported velocity, use fixed solid density, and are born ahead of the actual cutting edge inside the original bank envelope. No particles are placed in the bucket or assigned to its payload.
- Settled particles outside the wedge and bucket return to the bank after a dwell condition. Their momentum and kinetic-energy transfer to the resting bank are recorded as a dissipative sink. This is not an energy-conserving elastoplastic soil solver.
- Vehicle geometry, linkage, actuator interfaces, accepted mechanics diagnostics and the full-DEM scoop controller are unchanged. This experiment isolates the existing CAT bucket shell on a two-slide, finite-force-guided fixture. It is not a full loading cycle or a simulation-to-real validation.

## Physical and numerical assumptions

- [Aoshima et al., 2024, section 5.1](https://www.mdpi.com/2673-4052/5/3/16): idealized dry-gravel bulk density 1727 kg/m³, internal friction 32°, cohesion 0 Pa, dilatancy 8°. These are reference assignments, not calibration of the present prototype. Solid density 2590 kg/m³ follows the existing [material provenance record](../../configs/terrain/materials/v1/aoshima_reference_gravel.yaml).
- [Servin et al., 2021](https://doi.org/10.1186/s40323-021-00196-3), equations 21–23, inspire mass/occupancy, failure-plane geometry and residual advection. Independently written code; no AGX implementation or library is used.
- The failure angle follows `theta_relative = pi/2 - (phi + beta)/2`. In this prototype beta is measured between the separation-plane proxy and initial free-surface tangent; the relative angle is rotated into the world frame. A vertical blade on flat terrain gives `45° - phi/2`. Bucket mouth orientation is the separation-plane proxy. The slope estimate uses the initial uncut surface in this single-penetration fixture; general evolving-surface/multiple-cycle failure prediction remains unsupported.
- A 2D wedge is extruded across usable tool width, clipped to the free surface and current bank. Exact slab/voxel overlap determines liberated mass, including fractional surface voxels. Heading is currently +X only.
- Initial bank: 0.75 m maximum height, 27° release slopes, zero cohesion. The static bank rule holds sub-repose terrain fixed; a conservative cellular slope-relaxation rule is separately unit-tested. Stability by this rule is not experimental validation of gravel repose.
- `terrain/multiscale.py` owns simulator-independent mass, occupancy, compaction, wedge and transfer rules. MuJoCo-specific collision, activation and logging stay in `environment/simulation/multiscale_terrain.py`.
- Numerical diameter is independent of physical PSD, which is unspecified. Particle mass is always solid density times sphere volume; it is never inflated to absorb residual mass. Microscopic contact settings are held fixed across the study: friction 0.5, torsional/rolling coefficients 0.001 m, six-dimensional contacts, 0.002 s physics step, native MuJoCo Newton solver, 80 iterations, tolerance 1e-9. Neither force nor payload was independently tuned by resolution.
- Resting-bank height updates feed native height-field collision. Only active particles contact the remaining bank and bucket. Direct tool/bank collision is excluded; this avoids counting the mobilized bank twice but requires a missing aggregate failure/penetration reaction law. The visual floor is offset and non-colliding; the height field alone supports particles.
- Tool reference: 1.2 m straight advance after a 0.5 s hold, over 3 s with a smooth ramp; no curl/lift/reverse. Two position servos use 100000 N/m stiffness, 8000 N·s/m damping, ±100000 N force limits, with vertical gravity compensation. Same geometry, component inertia, initial pose, commands and limits across bucket resolution cases.
- Disabled particle slots parked outside the experiment are allocation capacity, not resting soil. Both body and geometry collision masks change on activation; a native contact test guards this boundary. The static test uses capacity zero, with no sphere bodies at all.
- Compaction can be prescribed per cell without changing mass. A stress-driven compaction law and a constitutive dilatancy law are **not implemented**; 8° dilatancy is stored provenance, not an active constitutive claim. Nonzero cohesion is rejected.

## Mass invariant

At every observation:

`initial = resting continuum + active particles + fluidized + bucket occupancy + spilled/exited`

- Categories are exclusive stocks. A grain currently inside the bucket is not counted as active or spilled. A spilled grain returned to continuum leaves the spilled stock; cumulative transfer counts are separate flux observations.
- Exits from the finite domain are explicitly counted. No boundary deletion, fluid-capacity discard or particle-density adjustment hides mass.
- Assertion tolerance: `max(1e-8 kg, initial_mass * 1e-12)`. The observed suite maximum residual was 3.46e-11 kg.
- Particle birth draws from nearby active voxels only. Depositing a floating grain is rejected. Births and slot reuse are excluded from mouth-crossing events; generation IDs distinguish reused slots.

## Results and acceptance

The suite is deliberately small: static bank, one blade stroke, a zero-particle-capacity transfer stress test, three bucket resolutions (the fine case repeated three times). All use 5 simulated seconds. Comparison artifacts include recorded trajectories, velocities, height fields, fluid column masses, accounting, mouth events, partial contact force and wall time.

- **A — static storage:** passed. Zero particles, zero mass/height change. This checks the prescribed resting-bank abstraction, not real-material stability.
- **B — blade:** active wedge, dynamic material and finite resolved contact demonstrated. This does not establish a calibrated coherent shear/strength response.
- **C — bucket:** fine case produced 105 mouth-entry events involving 78 acquired slot generations, with 48.60 kg geometrically inside at the end: 70 numerical spheres, each 0.69433 kg from fixed solid density times the volume of an 0.08 m diameter sphere. This is a computed mass sum, not a weighing measurement. Minimum occupancy over the final 0.5 s hold was 42.35 kg. Peak resolved reaction was 18.25 kN. These are particle contact/occupancy results, not accepted total cutting force or retention after breakout.
- Fine case: initial continuum mass 11978.79 kg; at most 311 live active particles, capacity 384. At the end: 11730.72 kg resting, 153.45 kg other active particles, 37.69 kg fluidized, 48.60 kg bucket occupancy, 8.33 kg spilled/exited. There were 43 particle-to-bank deposits. Cumulative activation is a transfer flux, not unique excavated mass.
- Three fine repetitions had exactly identical recorded position, velocity, resting height and fluid-column mass arrays. No solver warnings were recorded.
- **D — resolution convergence failed:** cell/diameter 0.15/0.12 m gave 9.37 kg final occupancy and 0.733 kN peak partial force; 0.10/0.12 m gave zero occupancy/contact; 0.10/0.08 m gave 48.60 kg and 18.25 kN. Corresponding recorded wall times were approximately 5.2, 11.7 and 29.8 s. These are local CPU wall measurements, not a backend speed ranking. Initial continuum mass differed about 0.17% across cell sizes because of height integration; it was not adjusted to match payload.
- Zero particle capacity retained unresolved mass in the Eulerian field with maximum accounting residual 5.46e-12 kg; it deliberately cannot provide correct reaction force.

**The physics milestone remains incomplete.** Fluid inertia/back-reaction is missing; 15.2% of final mobilized mass in the fine case was unresolved fluid. There is no aggregate failure/penetration constraint, calibrated stress law, or demonstrated resolution convergence. Fluid advection is a positive donor-cell scheme driven by nearby particles and gravity, not a full fluid/soil momentum solver. Its effects on force and transport cannot be assumed negligible. Particle placement, height-field approximation (including a visible triangulated seam), fixed separation-plane proxy and conversion dissipation also require investigation. Do not resume the full scoop, material calibration or RL on the strength of this result.

## Reproduction

Use the existing material/geometry audit dependencies, including native MuJoCo and FFmpeg for video. Blade/static tests need no CAD. Bucket tests require the independently supplied local asset inputs described in [CAT prototype setup](../simulation/CAT_PROTOTYPE.md), including the existing generated `fixed_model.xml`. Third-party CAD, meshes and recordings remain local.

```bash
# One deterministic penetration, not the full-DEM controller:
python -m wheel_loader.environment.simulation.multiscale_terrain \
  --config configs/terrain/multiscale_terrain.yaml \
  --output outputs/multiscale_new/bucket
MUJOCO_GL=egl python -m wheel_loader.environment.simulation.render_multiscale_terrain \
  outputs/multiscale_new/bucket

# Complete small validation suite; choose a new output root:
python scripts/evaluate_multiscale_terrain.py --run --root outputs/multiscale_new_suite
python -m pytest tests/unit/test_multiscale_terrain.py tests/test_multiscale_fixture.py
```

The evaluator writes `comparison.json` and scientific plots. Each run writes `result.json`, `accounting.json`, `motion.npz`, model snapshots and, for buckets, `mouth_events.json`. Final voxel/compaction state and conversion sinks are saved in `terrain_final.npz` and `conversion_events.json`. Rendering shows actual recorded states and a separately labelled fluid mass map. Videos clearly mark the force gate incomplete. Outputs use ignored directories; no asset redistribution is implied.

## Subsequent placement diagnosis

The historical payload above predates native-contact birth validation. [Contact diagnosis](GRANULAR_CONTACT_DIAGNOSIS.md) found penetrating births despite positive vertical clearance. An opt-in native collision guard rejects those placements without withdrawing mass. The matched fixed-path guarded case retains zero payload; do not treat the historical filling result as an accepted baseline.
