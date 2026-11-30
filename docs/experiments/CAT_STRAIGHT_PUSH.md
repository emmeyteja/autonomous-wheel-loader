# CAT straight-push penetration probe

- Separate diagnostic requested to test deeper entry **without early curl/lift**. Not a scoop cycle, retained-load test or real CAT digging-capacity measurement.
- Uses the existing CAT geometry, masses/inertias, attack pose, bank, 80 mm particles, 384 slots, conservative residual field and native-contact birth guard. No soil-friction or density changes.
- Both physical cylinder targets remain at the existing attack strokes throughout approach and pushing. Articulation target is zero. The run stops before applying a breakout motion.
- Bounds: 3 m forward cutting-edge displacement after first intersection with the original bank, or 30 s digging time. Forward displacement is distinct from vertical depth and material volume excavated.

## Two drive commands, same estimated force limits

The existing drive law is `torque = clip(3500 * (v_target / 0.807 - wheel_speed), -7000, 7000)`, at 0.25 m/s target speed during the push. At zero wheel speed, that requests only **1.084 kN m per wheel**, corresponding to about **5.37 kN** total ideal rolling thrust before traction/contact effects. The 7 kN m setting is a ceiling, not a continuously applied push force.

The separate `--max-drive` diagnostic uses ten times this speed-response gain during digging only. It can reach the **same 7 kN m ceiling** at low speed, retaining the same target speed and braking on overspeed. It changes the drive command for this experiment, not a machine rating, material parameter or existing scoop controller. This is a controlled command comparison, not equivalent efforts replay or a calibrated drivetrain.

The previous feedback scoop curled/lifted and left digging when measured clearance/curl criteria were met. It therefore did not identify the maximum possible penetration. These probes hold the attack posture and make the stopping reason explicit.

## Reproduction

Requires the existing locally prepared CAT assets and native simulation dependencies. Use fresh output directories when changing bounds; completed runs are reused only when settings match.

```bash
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/probe_cat_penetration.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/probe_cat_penetration.py --max-drive
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/cat_penetration_max_drive
```

Each case records the existing motion/accounting and full actuator trace, plus `penetration_summary.json` and `penetration_diagnostics.png`. The summary checks that cylinder targets are held and requested cylinder speeds are zero; actual finite-force stroke deflection remains measured. It reports forward travel, wheel torque, a straight-heading wheel rolling/base-speed difference, separate grain/floor bucket reaction, occupancy, material conservation, native birth rejection and mechanics residuals. The wheel-speed difference is a diagnostic slip proxy, not a calibrated tire model.

The default 900 s numerical budget stops at an observation boundary and saves an explicitly incomplete trajectory. `--wall-budget` can change this computational budget without changing physical parameters. A separate outer guard remains for an unresponsive native call. Do not interpret either numerical stop or a time/depth bound as a physical stall. An initial attempt used only the outer guard and lost its replay on timeout; this failure is retained locally and motivates the graceful stop.

## Interpretation limits

- The resting continuum does not directly resist the bucket or chassis; active particle contact and field-particle coupling are incomplete substitutes for the missing aggregate failure/tool/bank constraints identified by [Servin et al.](https://doi.org/10.1186/s40323-021-00196-3).
- Once slots fill, further liberated mass remains in the residual field. Mass is retained, but field-to-bucket stress is absent. This can allow excessive penetration and invalid force predictions.
- Original closed-linkage and floor-clearance failures remain separate gates. Maximum visual penetration cannot establish physical accuracy.
- Occupancy during a straight push is not retained payload after breakout. No dumping/reversing is part of this probe.
- Do not increase friction or change the mechanism merely to reach a desired penetration/payload.

The previous a2 trace had a 163.57 kN total bucket-contact peak dominated by floor contact: separate maxima were 29.27 kN grains and 164.19 kN floor. It was incorrect to call the total a particle-only reaction. The recorded reaction columns already separate these components; this probe reports them explicitly.

## Results: maximum penetration remains unestablished

[Sanitized measurements](CAT_STRAIGHT_PUSH_RESULTS.json) and [recorded force/motion plots](CAT_STRAIGHT_PUSH_COMPARISON.png).

| Attempt | Measured progress | Stop | Saved replay |
| --- | --- | --- | --- |
| Standard drive, outer guard only | Last progress log at 15 s; no depth telemetry in this first attempt | 900 s computational guard | No; incomplete run retained, not a physical stall |
| Strong drive, outer guard only | At least 1.472 m at the last 15 s progress log | 900 s computational guard | No; incomplete run retained, not a physical stall |
| Strong drive, graceful numerical budget | 1.231 m after initial bank intersection, 11.15 s total recorded time | 300 s numerical budget | Yes, explicitly partial |

The graceful run reached all four configured wheel torque limits, **7 kN m**, while both cylinder target speeds stayed exactly zero and attack stroke targets stayed unchanged. Measured rear travel is 1.847 m including approach; final two-second forward speed averages **0.098 m/s**, so it had not established a physical stall. Maximum recorded mean wheel-slip speed proxy is 0.144 m/s. Geometric bucket occupancy is **21.524 kg during pushing**, not retained payload after extraction.

The original low-gain drive is not a maximum-effort command. The stronger command reaches the same estimated torque ceilings, but the tests do not establish a final maximum: the long attempts hit computational guards, and the saved partial was still advancing. The requested 3 m/30 s bounds were not reached. These failures are not hidden or replaced with a successful-cycle claim.

**Bucket-floor interference is a major confound.** Separate peak vector resultants in the saved partial are **26.49 kN grains** and **320.18 kN floor**; peak total contact reaction is 320.74 kN. Maximum opposing-X components are 18.34 kN grains and 206.02 kN floor, at potentially different instants. Minimum visual mesh clearance is **−3.94 mm**. These are transient contact peaks, not steady cutting resistance or a validated traction limit. Correct floor-clearance/contact behavior must precede interpretation as digging resistance.

The particle pool reaches 384 slots, with **682.25 kg** still in the residual field at the saved endpoint. That field has no direct bucket stress. Maximum mass-accounting error is 2.69e−10 kg, but linkage closure reaches **1.391 mm**, exceeding the existing 1 mm screen. No material-force/energy or M2 gate is promoted. Simply pushing longer is not evidence of credible soil failure.

The useful observations are that premature commanded curl is removed, the tool does advance farther than the earlier feedback scoop, the existing drive ceiling can be reached, and floor reaction must be separated from grain reaction. A credible maximum requires corrected floor interaction and validated aggregate soil resistance, not higher friction chosen to obtain payload.

Verification: **245 tests pass**, including saving partial state without claiming completion at a wall-time budget. Recorded playback labels the incomplete numerical stop, floor/grain forces and failed mechanics checks. Original full-DEM and vehicle geometry remain unchanged.

Holding cylinder strokes does not hold the cutting edge at a constant world height when the chassis pitches or tires deflect. The next clearance correction should use measured world-frame cutting-edge/floor clearance with physical cylinder commands, while preserving the mechanism. It must be evaluated separately from material friction and strength.
