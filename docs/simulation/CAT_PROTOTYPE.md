# Local CAD vehicle prototype

- Native MuJoCo prototype with recovered CAD visuals, an articulated chassis, closed lift/curl linkage, cylinder-force commands, wheel torques and a scripted V cycle.
- Main vehicle for local exploration; the public WA320 entry points and archived baselines remain unchanged.
- Code: `wheel_loader.environment.simulation.cat_prototype`. No ROS, hardware actuation or learning interfaces added.
- CAD files, recovered meshes, assembly transforms, cavity landmarks, collision hulls and recordings are **not distributed**. Source identity, scale and redistribution permissions remain unverified.
- Assigned mass/inertia, actuator limits, steering and contacts are estimates. Self-collision is disabled. This is not a calibrated CAT or WA320 model.
- Physical scooping remains unsuccessful: the measured-depth trial contacted 25 of 266 coarse spheres, with zero observed mouth entries and zero retained payload.
- A 20-second reduced pile-only fixture repeated exactly three times. Height fell from 0.533 to 0.336 m; 86.8% of grains had no load-bearing grain neighbor, and 6.0% of mass exceeded 10 mm/s at the end. This is a failed bank diagnostic, not validated gravel.
- Six of nine discretely sampled static entrance paths cleared the bucket hulls for a 0.10 m radius sphere. This does not certify continuous clearance, cutting-edge geometry or dynamic acquisition.
- Aggregate mass/momentum reduction is a mathematical diagnostic only. Aoshima-style bank/failure-zone and two-way aggregate force coupling are not implemented. See [Servin et al.](https://doi.org/10.1186/s40323-021-00196-3).

## Local inputs

Run from the repository root with the `material-audit` and `geometry-audit` extras installed; rendering also needs FFmpeg. The recorded local diagnostics used MuJoCo 3.12.0. Asset preparation/conversion tools and third-party files are not bundled; a fresh checkout alone cannot reproduce the CAD scene.

The default asset directory is `.local/vehicles/cat_cad_v1`; override with `WHEEL_LOADER_CAT_ASSETS`. It contains `bucket_collision_v2/part_*.npz` (vertices and triangles), `cavity_reference.npz` (polygon_xz and half_width_m), and generated model XML/visual meshes. `WHEEL_LOADER_CAT_AUDIT` selects the recovered audit directory, defaulting to the sibling `cat_cad_audit`; it contains `assembly_refs.json` and per-part `mesh.npz` files. Obtain these independently with appropriate permissions. Asset paths are explicit local inputs, never downloaded automatically.

Generated meshes/XML remain in the local asset directory. Recordings default to ignored `outputs/cat_prototype`, overridable with `WHEEL_LOADER_CAT_RUNS`. Use a new output directory for every simulation.

```bash
python -m wheel_loader.environment.simulation.cat_prototype.run_vehicle --kind fixed --duration 24 --output outputs/cat_prototype/fixed
python -m wheel_loader.environment.simulation.cat_prototype.run_vehicle --kind drive --duration 220 --output outputs/cat_prototype/v_cycle
python -m wheel_loader.environment.simulation.cat_prototype.run_vehicle --kind scoop --duration 220 --output outputs/cat_prototype/scoop
MUJOCO_GL=egl python -m wheel_loader.environment.simulation.cat_prototype.render outputs/cat_prototype/v_cycle
python -m wheel_loader.environment.simulation.cat_prototype.analyze_scoop outputs/cat_prototype/scoop
```

## Material diagnostics

- `settling_probe` derives its fixture from the existing local `loaded_model.xml`: remove vehicle, actuators and linkage constraints; preserve the baseline grains, floor and contact settings. Extra forward evaluations keep sampled contact forces consistent with recorded states. This reduced model is distinct from replay of the full loader.
- Repeatability analysis expects three runs named `settling_reference_01`, `settling_reference_02`, `settling_reference_03` under the selected runs directory.
- Optional resolution cases preserve release dimensions, density, contact settings and target mass using the existing `ScoopPile` generator. Whole-particle rounding is not exact mass matching: radius 0.08 m gives 521 particles, about -0.071% mass difference; 0.067 m gives 886, about -0.016%. These finer cases were prepared, not simulated or accepted.
- Friction is active in the baseline. The initial lattice has positive surface gaps; its nominal 30-degree release slope is not a measured angle of repose. More particles alone are not a demonstrated fix.

```bash
python -m wheel_loader.environment.simulation.cat_prototype.settling_probe outputs/cat_prototype/settling_reference_01
python -m wheel_loader.environment.simulation.cat_prototype.settling_probe outputs/cat_prototype/settling_reference_02
python -m wheel_loader.environment.simulation.cat_prototype.settling_probe outputs/cat_prototype/settling_reference_03
python -m wheel_loader.environment.simulation.cat_prototype.analyze_settling
MUJOCO_GL=egl python -m wheel_loader.environment.simulation.cat_prototype.render_settling outputs/cat_prototype/settling_reference_01
python -m wheel_loader.environment.simulation.cat_prototype.settling_probe outputs/cat_prototype/settling_521 --radius .08
python -m wheel_loader.environment.simulation.cat_prototype.bucket_entry_audit --output outputs/cat_prototype/bucket_entry_audit
python -m wheel_loader.terrain.aggregate_moments
```

The separate material-column analyzer takes a directory containing existing `gravel` and `dry_sand` column recordings. Those contact profiles differ from the loader pile; their results do not validate this scene. Dry sand remains a separate uncalibrated target.

- The separate [multiscale terrain experiment](../experiments/MULTISCALE_TERRAIN_PROTOTYPE.md) adds a continuum bank and active-zone conversion. It does not replace this full-DEM reference path or its controller.

## Force-responsive multiscale scoop experiment

- Separate opt-in [controller comparison](../experiments/CAT_FORCE_SCOOP.md) reuses the existing continuum bank, conservative residual field and active particles with the complete CAT linkage. Commands are bounded wheel torques and cylinder forces; bucket angle is passive.
- This experimental connection does not change the full-DEM controller or promote material validation/M2 acceptance. See [Aoshima video observations](../experiments/AOSHIMA_VIDEO_OBSERVATIONS.md) for observed actions, tonnes and scale limitations.

- [Contact and particle-birth diagnosis](../experiments/GRANULAR_CONTACT_DIAGNOSIS.md): native overlap guard is separately selectable. Historical controller results remain reproducible with the old policy; they are not validated soil mechanics.
