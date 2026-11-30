# Multiscale representation and transition diagnosis

## Scope and read-only inspection

Audit starts from the documented `26dca96` prototype, also preserved by default at `90ddfad`. Later optional strength/prescribed-boundary experiments are separate. No aggregate law, changed friction, vehicle mechanism, full-DEM controller, or calibrated-sand claim is used here. Material is the existing uncalibrated Aoshima-inspired gravel assignment; dry sand remains a distinct future calibration target.

Before any implementation, the following transition trace was established from `terrain/multiscale.py:ContinuumBank` and `simulation/multiscale_terrain.py:run`:

| Transition | Mass/state | Momentum and velocity | Position/energy and dissipation |
| --- | --- | --- | --- |
| Bank → active wedge | Exact removed column slabs become voxel mass; the column height falls immediately | Bank is stationary, but `activate` leaves existing voxel velocity untouched when new mass joins it | Voxel centres replace exact slab centroids; gravitational energy can jump. No yield work is required before liberation |
| Active voxel → sphere | `withdraw_fluid` removes a fixed sphere mass proportionally from a neighbourhood | Birth velocity is the removed mass-weighted mean; this preserves linear momentum of the withdrawal if voxel velocities are interpreted as momentum state | Birth point is an admissible lattice point, not necessarily donor COM. Averaging loses velocity-variance kinetic energy; zero spin and relocation change angular momentum and potential energy. These changes are not separately accounted |
| Sphere → fluid | **Not implemented** | No transfer law exists | Do not infer this transition from slot reuse or fluid overflow |
| Eulerian transport | Donor-cell transport conserves mass, explicitly counting boundary exits | Transport moves mass using a prescribed velocity, then replaces `fluid_velocity` by that field. Momentum is not transported as a conserved quantity; unsupported fluid receives a fresh downward velocity rather than integrated acceleration | Mixing, reassignment and centroid relocation change energy. There is no pressure, stress, inertia/back-reaction equation |
| Sphere → bank | Slow outside-wedge, outside-bucket spheres deposit after 0.3 s; whole sphere mass raises one height column | Linear velocity is removed; accumulated deposited momentum is a reported sink, not dynamically transferred to a finite bank body | Translational KE is recorded as a sink; spin and gravitational centroid changes are not. Spatial remapping and instant height updates also change native contact geometry |
| Fluid → bank | Outside-wedge near-surface voxel mass is added to its column | Velocity becomes zero; nominal momentum/KE sink is recorded | New column COM generally differs from donor voxel COM; gravitational change is untracked |
| Bucket entry/exit | Classifies existing moving spheres; no new payload mass | Native physical contact drives sphere motion. Mouth crossings are geometric observations with slot-generation/reset guards | Full-sphere cavity membership differs from centre crossing. No bank force exists when there are no particle contacts; geometric classification is not real weighing |
| Boundary exit | Exited mass is accumulated explicitly | Outgoing momentum/angular momentum/energy are not accumulated | Mass conservation can pass while mechanical balance is incomplete |

Additional inspection findings:

- Fixed solid-density spheres have mass quantum `rho_s*pi*d^3/6`. Arbitrary fractional liberation cannot be represented exactly by an integer number of fixed-diameter spheres without a residual mass representation, variable size, or a change to conversion timing. A strict all-particle A/B must test feasibility rather than silently discard the residual, inflate density, or force overlaps.
- Particle candidates require radius clearance above the bank and below its original envelope, plus a 25 mm forward gap and interparticle clearance. These restrictions depend sharply on numerical diameter and lattice origin. Donor-neighbourhood radius also depends on grid spacing/rounding.
- Bank interpolation is bilinear; the native heightfield collision triangulation must be checked against it before treating the 2 mm birth margin as a guaranteed nonpenetration condition.
- Default resolution cases have different initial integration errors and slightly different actual servo trajectories. Reproduction and causal comparisons must be separate: preserve original cases, then use identical sampled tool motion and common physical pile mass where supported.
- Native contact friction/damping and conversion/advection losses must be measured separately. Disabling particle→bank conversion also disables its dissipative sink; there is no independent zero-loss resting-bank conversion because resting bank has no velocity state.

## Diagnostic implementation plan

1. Fresh reproduction of the three original 5 s cases; compare with preserved recorded results.
2. Add opt-in transition snapshots (mass, linear/angular momentum, KE, gravitational energy, conversion changes, velocity quantiles, forces and work). Default simulation remains unchanged; no new constitutive physics.
3. Use a common prescribed tool trace for controlled single-factor particle/grid, transfer, source-position and source-velocity experiments. Keep native contact/material parameters fixed except an explicitly labelled numerical-damping ablation.
4. Distinguish an immobile residual mass reservoir from Eulerian advection. Attempt strict particle-only feasibility with exact mass; report an infeasible experiment rather than manufacture a comparison. A same-liberation experiment disables both return paths consistently across its particle resolutions, then changes diameter only.
5. Diagnose before selecting a correction. Preserve default behavior and expose any smallest correction explicitly. Retest the original resolution configurations, document quantitative failed gates, and provide an actual-state replay.

No physical validation or M2/training authorization follows from accounting or determinism.

## Reproduction and controlled experiments

- Native MuJoCo 3.12.0, 2 ms physics, 10 ms transfer/log cadence, 5 s penetration; geometry, solid density, microscopic contact settings, servo law and vehicle mechanism unchanged.
- Fresh original runs reproduce all recorded motion/height/field-column arrays **bit for bit**. Instrumentation alone also preserves the fine baseline bit for bit. The three original saved fine repetitions remain preserved.
- Original cases use identical servo commands, not identical realized motion. Controlled A–I cases impose the fine baseline's sampled X/Z position and velocity trace, interpolated at 2 ms. This external moving boundary is applied identically in every controlled run; its work is external input, not fuel consumption. Contact response can change without moving the imposed boundary. Pose/velocity interpolation is a numerical reconstruction of a sampled compliant trajectory, not a new actuator model.
- A: fixed 0.10 m grid and path, diameters 0.12/0.10/0.08 m. B: fixed 0.12 m diameter and path, 0.20/0.10 m grids using the existing common-domain, fixed-10-mm-quadrature bank factory. Only grid resolution changes within B; B must not be compared to A as a single-factor change.
- C: both return paths disabled consistently, then diameter varied. This prevents recirculating bank activation and gives a common monotonically liberated mass history. It is a diagnostic, not the proposed production terrain behavior.
- D: disable Eulerian **mass transport**, retaining residual storage and the existing return rule. This is a zero-flux reservoir, **not particle-only material**. E: disable particle→bank return alone. I: disable fluid→bank return alone for the 0.12 m particle case.
- G: the standard candidate lattice fixes birth positions deterministically; a repeat verifies it. A half-spacing X phase shift changes only candidate positions at the same diameter/grid/path. H: force all birth velocities to zero, with other rules unchanged. H is an ablation, not a physically correct momentum transfer.
- F, strict zero dissipation: **not independently representable** in this architecture. Moving mass cannot become a zero-velocity bank while retaining its kinetic energy because the bank has no momentum/energy state. E removes its particle stopping sink; C removes both return sinks. Setting friction to zero would change physical material behavior, while changing contact damping also changes numerical contact regularization. Neither would be an honest “all dissipation off” experiment. No such result is fabricated.
- Capacity remains 384; it is an allocation limit with residual mass storage, not a mass discard. Runs have a 600 s diagnostic wall-time guard. Incomplete cases retain an explicit status and have no invented final metrics.

## Causal findings

1. **The zero-contact case is not simply a failure to generate particles.** Original 0.10/0.12 creates 70 spheres but observes no mouth entry and zero bucket reaction; original fine creates 346 birth events with slot reuse. Diameter affects mass quantum, candidate spacing/phase, geometric clearance, particle/bucket collision and voxel withdrawal support. Diameter is not a physically neutral count knob.
2. **Continuum grid and return rules participate in acquisition.** At fixed diameter/path, changing grid changes reaction and occupancy. Suppressing fluid→bank return alone changes the zero-entry case to substantial bucket entry. This isolates a return/height-update/birth interaction, not an intrinsic lack of friction. Turning off both returns makes liberation independent of particle dynamics but does not establish convergence.
3. **The field has a mechanically active numerical influence without a mechanically complete equation.** It changes mass available for births, where bank height rises, inherited particle velocities and recirculation. Disabling its transport materially changes occupancy and force. Its assigned velocity is not the result of momentum conservation or a solved stress equation, and it exerts no bucket reaction.
4. **Placement introduces grid/lattice aliasing and relocation.** The fine run's donor-to-birth centroid relocation reaches 0.2203 m. The minimum bilinear vertical clearance is 2.088 mm versus 1.738 mm against native heightfield rays. This particular run has no negative vertical birth clearance; it does not prove full sphere/triangulated-surface nonintersection. Shifting only lattice phase materially changes contact peaks. No bucket geometry was modified.
5. **Mass conservation does not close mechanical balance.** Baseline summed activation changes assigned field momentum by `[-87.853, 20.127, 72.490] kg m/s` and adds 133.417 J KE without work. Fluid→particle conversion preserves linear momentum to roundoff but discards 28.570 J KE through averaging and adds 24.224 J gravitational energy through relocation. Particle→bank conversion removes 0.00186 J motion yet changes gravitational energy by +20.929 J. Transport/return changes assigned gravitational energy by +145.379 J. These event sums are diagnostic changes, not a completed global energy balance or proof that every change is unphysical; bank work, outgoing flux and relocation energy need explicit closure.
6. **The cause is a coupled representation/transfer error, not a single adjustable contact coefficient.** Counterfactuals isolate material-availability, field transport, placement and velocity effects; their nonlinear interaction prevents assigning a unique percentage of error to each. There is still no evidence of a consistent numerical limit, and no real-material error estimate.

## Residual field and particle-only A/B

- An unresolved **mass reservoir** is necessary under the current fixed-size/fixed-density/immediate-conversion rules. In the first fine activation, 2.41083765 kg is liberated. A sphere weighs 2.34337679 / 1.35612083 / 0.69433386 kg at diameters 0.12 / 0.10 / 0.08 m. Remainders are 0.06746086 / 1.05471682 / 0.32783606 kg. None is an integer-sphere representation of the liberated mass, even before spatial packing constraints.
- Therefore the requested strict equivalent-mass particle-only B is **infeasible with the unchanged representation rules**. Payload, force, momentum and energy for that B are unavailable. Dropping residual mass, increasing sphere density, forcing overlaps or silently delaying liberation would manufacture an inequivalent comparison.
- This arithmetic justifies residual storage; it does **not** justify the present 3D advection law. D is a reservoir/advection sensitivity experiment, not a substitute for B. Whether a smaller residual reservoir, adaptive particle volume, or conservative active continuum is preferable remains open. No “fluid force feedback” is claimed.

## Minimal correction and its limit

- Opt-in `conserve_activation_momentum=True` mixes stationary new bank mass with existing fluid mass as `u_new = m_old*u_old/(m_old+m_added)`. Zero-mass stale velocities are cleared. This conserves activation linear momentum and makes its mixing KE change nonpositive; unit tests cover both populated and empty voxels. Default legacy behavior is unchanged.
- **The correction is locally correct but globally masked.** The same transfer cycle next overwrites field velocity using nearest particles. Corrected fine activation has essentially zero momentum change and −98.361 J KE change, but the following transport/return changes KE by +148.238 J. The combined activation/field KE change is identical to baseline. All three corrected runs have bitwise-identical recorded motion, occupancy, height and field-column mass to their original counterparts. This negative result prevents presenting the local patch as a physical-coherence fix.
- No new constitutive force, friction adjustment, changed birth clearance, increased acceptance threshold, or M2-controller integration is included.

## What the force means

- Logged bucket force is **resolved native contact reaction**. It includes normal compliant/damped contact, tangential/rolling/torsional contact and particle inertial effects. Per-contact normal and shear vectors, contact count, resultant moment including contact torque, `|ΣF|` and `Σ|F|` are logged separately. The sums measure different things; neither supplies missing soil strength.
- Opposing world-X reaction is a partial cutting-force indicator; resultant norm includes vertical/lateral support. Integrated signed boundary work is `−∫F_tool·v_tool dt` at 100 Hz. Peaks/work are sampled diagnostics, not resolved impact integrals or a closed energy budget.
- Native normal reaction combines compliance and solver stabilization; this audit does not falsely identify its elastic/damping contributions separately. Mechanical inertia is already in resolved particle equations and must not be added again as an arbitrary drag term. Residual-field inertia, stress, pressure and bucket feedback are absent.
- With direct bucket/bank contact excluded and liberation triggered geometrically, no collective failure work is required to cut resting bank. Particle contacts alone cannot represent total cutting resistance.
- **A collective failure closure is required before claiming soil mechanics.** The simplest defensible next candidate is one active wedge with bank/support and bucket contact constraints, normal load solved from force/inertial equilibrium, and a dissipative failure-plane shear cap `|T| ≤ cA + N tan(phi)`. Activation must be conditional on yield/work and material transport must transmit that reaction to the bucket. A cap is not a force law by itself; taking N from weight alone or adding an independent bucket drag risks missing confinement or double counting native contacts. This is a proposal after diagnosis, **not implemented here**. Conservative residual momentum/transfer and a relocation/settling energy budget are prerequisites.

## Resolution criteria and acceptance

- Relative scalar change is `|b−a|/max(|a|,|b|,1e−12)`. Report successive payload, peak/mean opposing reaction, signed boundary work and active material stock. Scalar zero/zero is zero difference, not evidence of soil reaction.
- Report absolute maximum tool-path separation and final terrain normalized L1 difference on a common XY sampling grid. Report particle stock and residual field separately; active stock is a bookkeeping category, not a solved contiguous stress-bearing aggregate.
- Prospective screening limits: 20% successive change for payload/force/work/active stock, 1 mm path separation, 5% normalized terrain L1. These are research screening gates, **not calibrated physical tolerances**. They are stated rather than fitted to obtain a pass. Original three cases change grid and diameter in different pairs; A and B supply single-factor comparisons. No asymptotic claim follows from two resolutions.
- Gates: exact baseline reproduction **pass**; completed-run mass invariant **pass**; deterministic fixed-path and corrected-repeat comparisons **pass**. Full momentum/energy balance **fail/incomplete**; convergence **fail**; complete soil reaction **fail**; equivalent-mass strict particle-only A/B **blocked by representation**; physical validation **not performed**; M2 **not ready**.
- The reference assignments are uncalibrated Aoshima-inspired **gravel**, not validated dry sand. No real WA320/CAT force, motion, material PSD, bank shear or field tests were used to establish physical accuracy.

## Reproduce

```bash
PYTHONPATH=src .venv/bin/python scripts/diagnose_multiscale_transitions.py
PYTHONPATH=src .venv/bin/python scripts/diagnose_multiscale_transitions.py --corrected
PYTHONPATH=src .venv/bin/python scripts/analyze_multiscale_transitions.py
PYTHONPATH=src MUJOCO_GL=egl .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/transition_audit/corrected_fine
PYTHONPATH=src .venv/bin/python -m pytest -q
PYTHONPATH=src .venv/bin/python -m pytest -q tests/test_multiscale_fixture.py
```

- Source locations: `terrain/multiscale.py:ContinuumBank`, `simulation/multiscale_terrain.py:run`, opt-in `simulation/multiscale_transition_audit.py:TransitionAudit`; suite and analysis scripts above. Existing full-DEM, vehicle geometry, strength experiment and accepted mechanics diagnostics remain unchanged.
- Local outputs: per-case model/replay state, stocks/flux ledger, transition changes, birth positions/velocities/clearances, sampled P/KE/PE, speed quantiles, wrench components, numerical warnings, wall time and explicit incomplete status when applicable.
- Playable replay: `outputs/transition_audit/corrected_fine/replay.mp4`. It shows straight isolated bucket penetration and geometric occupancy, not breakout retention or a complete loading cycle. **Energy and convergence gates failed; force model incomplete.**

## Quantitative results

All forces below are 100 Hz **partial resolved-contact resultants**, not total cutting force. Signed work can be negative when contact returns energy to the compliant tool; it is not absolute dissipated energy. Original servo cases and imposed-path controls are separate experiments.

| Case | Bucket kg | Peak resultant kN | Signed boundary work J | Activation flux kg | Residual field kg | Mouth entries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| instrumented_fine | 48.60 | 18.248 | 581.075 | 871.78 | 37.69 | 105 |
| corrected_grid_coarse | 9.37 | 0.733 | -0.035 | 787.26 | 16.63 | 12 |
| corrected_particles_coarse | 0.00 | 0.000 | 0.000 | 827.21 | 53.14 | 0 |
| corrected_fine | 48.60 | 18.248 | 581.075 | 871.78 | 37.69 | 105 |
| fixed_fine | 48.60 | 19.691 | 586.872 | 872.51 | 38.21 | 97 |
| A_d10 | 32.55 | 10.871 | 57.915 | 850.37 | 24.23 | 68 |
| A_d12 | 0.00 | 0.000 | 0.000 | 871.92 | 32.62 | 0 |
| B_grid20 | 21.09 | 28.833 | 308.489 | 814.45 | 9.05 | 12 |
| B_grid10 | 2.34 | 0.676 | 0.567 | 892.27 | 36.64 | 1 |
| C_d12 | 128.89 | 3.983 | 91.797 | 780.61 | 471.28 | 92 |
| C_d10 | 100.35 | 3.370 | 122.604 | 780.61 | 413.10 | 160 |
| C_d08 | 29.86 | 3.878 | 169.192 | 780.61 | 513.99 | 203 |
| D_no_transport | 95.12 | 4.307 | 62.084 | 783.24 | 84.42 | 180 |
| E_no_particle_return | 43.05 | 32.943 | 1536.935 | 873.92 | 41.79 | 102 |
| G_birth_phase | 43.74 | 50.227 | 683.713 | 873.69 | 58.19 | 105 |
| H_birth_at_rest | 45.83 | 26.748 | 553.832 | 862.12 | 53.77 | 104 |
| I_no_fluid_return_d12 | 128.89 | 16.603 | 102.344 | 780.61 | 473.63 | 93 |

- **Before → after local activation fix:** original 0.15/0.12 stays 9.37 kg / 0.733 kN; 0.10/0.12 stays 0 kg / 0 kN; 0.10/0.08 stays 48.60 kg / 18.248 kN. All recorded arrays are identical. The intended local activation momentum invariant improves; full transition coherence does not.
- **C exact liberation control:** all three diameter cases liberate 780.60998027 kg, with maximum full-trace difference 0 kg. Their final occupancies are 128.89, 100.35 and 29.86 kg. Identical liberated mass therefore does not remove particle-size sensitivity. Fine C takes 412.4 s wall time and finishes with no solver warnings; no case is hidden or treated as timed out.
- **A successive 0.12→0.10→0.08 m:** payload relative differences 100% / 33.0%; peak opposing-force 100% / 47.2%; work 100% / 90.1%. Imposed path difference is zero. **B 0.20→0.10 m grid:** payload 88.9%, peak opposing-force 99.8%, work 99.8%; terrain L1 2.94%, path difference zero. A visually similar final bank is not convergence of filling or force.
- All 22 recorded runs complete; maximum accounting error 4e-11 kg. No native solver warnings occur. Fine baseline, fixed-path repeat and corrected-repeat comparisons are exact. This does not close stress or energy balance.
- Default test suite: **215 passed**. Separate native multiscale fixtures: **8 passed**. The strict physical-coherence experiment check deliberately returns failure; its physics gates are not weakened.

Detailed scalar comparisons, final momentum/KE, speed quantiles, transition sums and relative gates: [sanitized results](multiscale_transition_results.json). Raw per-step diagnostics stay in ignored outputs.

![Controlled transition comparisons](multiscale_transition_comparison.png)

![Baseline and local correction](multiscale_activation_fix_comparison.png)

## Conservative residual field (opt-in follow-up)

This addresses the first #25 gate: conservative residual momentum with explicit boundary fluxes. Default behaviour is unchanged, and the legacy cases above still reproduce. Enable it with `diagnostics={'conservative_field': True}`, which also turns on the stationary-activation momentum mixing above.

- `ContinuumBank.advance_field`: gravity impulse, then unilateral bank support with Coulomb friction (internal friction angle). Donor-cell transport then moves **mass and momentum together**. Exits accumulate mass, momentum and KE. The legacy outside-wedge return records deposited momentum and KE. Field velocity is now `P/m` and is never overwritten from particles. This removes the masking found in the activation-fix experiment.
- `ContinuumBank.exchange_momentum`: implicit reduced-mass drag between each particle and the voxels linked to it (nearest particle within 2d, as in legacy). Impulses are equal and opposite, so linear momentum is conserved and the exchange KE change is never positive. Field inertia now reaches the bucket, but only **through resolved particle contacts**. There is no direct field–bucket contact and no pressure or stress. The relaxation time (default 20 ms) is a numerical coupling parameter, not a material property.
- Every term is in a per-run `field_ledger`. The analysis checks that summed field-step momentum and KE changes equal the ledger's external terms.

Ten 5 s runs (`K_*`): the servo cases, imposed-path diameter sweep A, common-bank grid sweep B, a repeat, and a 10 ms coupling-time variant.

| Case | Bucket kg | Peak opposing X N | Mean opposing X N | Signed work J | Particles kg | Field kg |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| K_servo_grid_coarse (0.15/0.12) | 9.37 | 414 | 6.1 | −0.1 | 103.1 | 164.0 |
| K_servo_particles_coarse (0.10/0.12) | 0.00 | 152 | 0.3 | 0.0 | 110.1 | 102.3 |
| K_servo_fine (0.10/0.08) | 20.14 | 13,104 | 423.5 | 164.6 | 95.8 | 150.9 |
| K_A_d12 | 18.75 | 457 | 3.5 | 1.0 | 103.1 | 55.0 |
| K_A_d10 | 23.05 | 39,253 | 762.0 | 297.3 | 118.0 | 96.9 |
| K_A_d08 | 18.05 | 7,139 | 1,488.6 | 166.4 | 111.1 | 103.8 |
| K_A_d08_tau10ms | 25.00 | 5,713 | 1,047.8 | 150.2 | 104.8 | 102.4 |
| K_B_grid20 | 18.75 | 50,892 | 5,303.1 | 1,007.8 | 58.6 | 110.6 |
| K_B_grid10 | 18.75 | 1,105 | 5.1 | 0.8 | 105.5 | 56.4 |

- **Pass (numerical closure only):** mass error ≤ 7e-11 kg. Field momentum closes to ≤ 6e-10 kg m/s against changes of 150–210 kg m/s. Field KE closes to ~1e-12 J. Activation momentum change is ~1e-14 kg m/s. The fine repeat is bitwise identical.
- **Diameter sensitivity of payload is much smaller but still fails.** Imposed-path A payload is 18.75 / 23.05 / 18.05 kg, compared with legacy 0 / 32.55 / 48.60 kg. Successive changes are 18.7% (passes the 20% screen) and 21.7% (fails). 18.75 kg is exactly eight 0.12 m spheres: payload at that diameter is quantized by sphere mass.
- **Force and work still fail by 44–100%.** Mean opposing force ranges from 3 N to 5.3 kN. Peaks come from sporadic particle jamming. This is the missing collective failure resistance (#25 gate 3), not a field-momentum defect. The coarse servo case 0.10/0.12 still collects nothing.
- **The coupling time matters.** Halving it changes payload by 28% and mean force by 30%. Until the result is shown to be insensitive to this numerical parameter, no value is preferred.
- **Relocation energy is not closed.** Gravity does 547–628 J of KE work on the field, but the transported field's potential energy falls by only 337–531 J. First-order donor-cell transport and its mixing losses (−173 to −337 J) account for the gap. Birth and settling relocation energy (gate 2) remain open.
- A lower fine payload than legacy (20.1 vs 48.6 kg) is **not** an improvement or a regression in physical accuracy. Neither version is calibrated.

Gates: field momentum/energy closure **pass**. Resolution convergence **fail**. Coupling-time insensitivity **fail**. Complete soil reaction **fail**. Relocation energy **open**. Physical validation **not performed**. M2 **not ready**.

```bash
MULTISCALE_RUN_GUARD_S=1500 PYTHONPATH=src .venv/bin/python scripts/diagnose_multiscale_transitions.py --output outputs/conservative_field --workers 10 --conservative-path outputs/transition_audit/repro_fine/motion.npz
PYTHONPATH=src .venv/bin/python scripts/analyze_multiscale_transitions.py --root outputs/conservative_field --conservative
PYTHONPATH=src MUJOCO_GL=egl .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/conservative_field/K_servo_fine
```

Results: [sanitized JSON](multiscale_conservative_field_results.json). Playable **recorded replay** (not live): `outputs/conservative_field/K_servo_fine/replay.mp4`.

![Conservative field resolution comparison](multiscale_conservative_field_comparison.png)
