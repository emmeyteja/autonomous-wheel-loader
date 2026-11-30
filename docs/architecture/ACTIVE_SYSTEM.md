# Active wheel-loader system

- Active package: `src/wheel_loader`; CAT CAD-based vehicle is the primary experimental vehicle. Original WA320 implementations and command defaults remain preserved reference baselines.
- Archive: `extras/komodo` and `extras/legacy_loading`; neither is required by active installation, model generation, validation or the training entry point.
- Vehicle geometry and parameters live in `vehicle/`; SI commands and wheel references in `control/`; terrain geometry/selection in `terrain/`.
- Simulator-specific conversion, scene setup, stepping and state extraction live in `environment/simulation/`. No Isaac/ROS imports in domain logic.
- `evaluation/` owns repeatable checks. `training/` selects the vehicle and enforces prerequisites; foundation mode currently performs geometry validation, not learning.
- Diagnostic wheel/bucket contact sensors and full V-cycle motion rehearsals, with an optional immovable rigid-pile contact test, are implemented. An experimental deterministic material scoop now couples coarse free grains to the v1 loader in the existing native CPU diagnostic path; [M2 acceptance is incomplete](../experiments/M2_SCRIPTED_SCOOP.md). Policy observations, rewards and learned policies remain deferred. Do not create substitute implementations that imply these work already.
- Default: WA320 plus rigid pile. Registry exposes Komodo reference metadata only with explicit opt-in, never importing its implementation.
- The opt-in [CAD vehicle prototype](../simulation/CAT_PROTOTYPE.md) is the primary development vehicle. Its code is published separately; external assets remain local, physics are uncalibrated, and scoop acceptance is incomplete. WA320 commands retain their existing defaults for reproducibility.
- Separate [multiscale single-tool prototype](../experiments/MULTISCALE_TERRAIN_PROTOTYPE.md): resting bank/active wedge exchange and native active particles are implemented; fluid reaction and aggregate strength remain incomplete. Full-DEM references and mechanics diagnostics are preserved. No production terrain/training backend is enabled.
- Optional Autoware adapters remain outside the core. Match units, frames and semantics; an articulation angle is not an Ackermann tire angle. Lift/curl need loader-specific contracts.

## Canonical gates

- M0: kinematic frames, four wheels, central articulation, boom, bucket and closed Z-bar geometry; joint ranges and geometry validation.
- M1: identified masses, COMs, inertias, contact parameters and actuator limits. Estimated test values are provisional, not calibrated dynamics.
- M2: deterministic scripted scoop using WA320_reconstructed_v1: approach → pile entry → coordinated lift/curl → breakout → loaded withdrawal; repeatable resets, bounded actuation and material accounting. The unloaded rigid-ground V-cycle is a prerequisite, not scoop completion.
- M3: validated granular terrain; gravel benchmarking first, with dry sand retained as a separate calibration target; DEM and multiscale are separate interchangeable backends.
- M4: extend the accepted scripted scoop to complete loading/transport/dump cycles and configurable dump zones.
- M5: PPO deferred until the deterministic scoop and material-validation prerequisites pass; no PPO in M2.
- M6: world model only after stable physics and PPO baseline.

The first integrated physical foundation combines M0–M2 in Isaac Sim/Isaac Lab. Successful USD conversion does not complete these gates. Full-cycle travel, configurable dump zones/poses and repeated attack selection remain the mission goal; see [mission scope](../PROJECT_GOALS.md). No hardware actuation.

## Contracts and scaling

- X forward, Y left, Z up; metres, seconds, kilograms, radians, newtons and newton-metres. Root at the central hinge, rigidly attached to the rear frame.
- `LoaderCommand`: rear-axle speed [m/s], front-relative-to-rear yaw [rad], boom displacement [rad], bellcrank displacement [rad]. These are diagnostic simulator commands, not a learned action space or hydraulic interface.
- Bucket and rod angles are passive outputs. Do not add independent position drives to close the loop artificially.
- Future batched task state/action tensors stay on the simulator device. ROS transport must not sit in the training loop. Isolate reset state, seeds and persistent dump-bed occupancy by environment.
- CPU material-column, instrumented blade-force and deterministic loader/grain scoop experiments reuse the native MuJoCo diagnostic path. The scoop uses existing bounded normalized drive/steering/lift/curl commands and per-grain accounting; it does not enable the production granular registry or establish Isaac Lab/Newton GPU vehicle/material coupling.
- Reserved terrain backends fail explicitly until implemented and calibrated. Missing material values are unknown, not zero.

## Measurement and sensor diagnostics

- [Parameter provenance and uncertainty](../calibration/MEASUREMENT_PROVENANCE.md) covers active values and separate brochure candidates.
- [Offline sensor replay](../simulation/SENSORS.md) adds range scans, encoder odometry and IMU diagnostics; hydraulic pressure, cylinder stroke and payload remain unavailable. No production training sensor backend is claimed.
