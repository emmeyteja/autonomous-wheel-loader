# Multiscale strength validation plan

Inspection before implementation:

- `terrain/multiscale.py:ContinuumBank.mass`: resting column mass; `height` and `occupancy()` derive geometry. `fluid` / `fluid_velocity`: unresolved active voxel mass / prescribed transport velocity.
- `simulation/multiscale_terrain.py:run`: pool `live`, `particle_mass`, `qpos/qvel` represent resolved active material. Geometric `inside_bucket` classifies those same particles as bucket stock, never extra assigned mass. `ContinuumBank.accounting` excludes bucket/spilled particles from active stock.
- `run` already sums world contact vectors, rather than just magnitudes. It lacks moment, normal/shear decomposition, contact count, work and aggregate strength. Direct bucket-bank contact is disabled; residual fluid inertia does not react on the bucket.
- `scripts/evaluate_multiscale_terrain.py` compares identical servo commands, not identical actual paths. Grid endpoints and mass quadrature also vary. It explicitly fails convergence.

Implementation sequence:

1. Preserve default baseline behavior. Add a simulator-free aggregate Mohr-Coulomb impulse projection and independent contact-wrench audit. Use a weight-supported failure-plane normal-load closure, clearly distinguished from a solved stress field. Bound impulse by stopping momentum, proving nonpositive kinetic-energy change. No arbitrary damping or payload optimization.
2. Add opt-in prescribed-boundary validation to the existing fixture, reuse its native contacts, conversions and bucket. Record force components, moment, work, stock (not cumulative activation), penetration and conversion/boundary energy diagnostics. No vehicle/controller edits.
3. Sample one analytic pile by common conservative quadrature; identical extent, density and total mass across grids. Impose one exact sampled bucket trajectory, initial state and duration. Run coarse/medium/fine plus three identical medium repetitions and a strength-off control.
4. Run tests, record results and replay. Keep energy closure and resolution gates failed if unresolved transport/conversion physics prevent convincing evidence. No M2 integration.

Dilatancy 8 degrees remains reference metadata: a volume-changing nonassociated flow rule is not silently inferred from friction. Fluid momentum transport remains approximate. Neither this projection nor successful tests establish calibrated soil behavior or reproduce AGX.
