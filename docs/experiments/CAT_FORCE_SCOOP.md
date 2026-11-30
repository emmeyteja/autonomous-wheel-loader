# CAT force-responsive scoop comparison

- Status: exploratory controller/terrain integration, **not accepted M2 or physical validation**. Follow-up: [loaded mechanics #27](https://github.com/emmeyteja/autonomous-wheel-loader/issues/27) and [terrain mechanics #25](https://github.com/emmeyteja/autonomous-wheel-loader/issues/25).
- Uses the existing local CAT vehicle and conservative multiscale terrain. Vehicle geometry, inertia, linkage, full-DEM controller and fixed-tool reference are preserved.
- Motivation and supplied-paper/video observations: [reference review](AOSHIMA_VIDEO_OBSERVATIONS.md).

## Reproduction and boundaries

Requires the existing locally prepared CAT assets described in [CAT setup](../simulation/CAT_PROTOTYPE.md). Third-party CAD, supplied PDFs and supplementary videos are not redistributed. Native MuJoCo 3.12.0; single-threaded numerical libraries for these runs.

```bash
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/evaluate_cat_force_scoop.py --run --workers 3
PYTHONPATH=src MUJOCO_GL=egl .venv/bin/python -m wheel_loader.environment.simulation.render_multiscale_terrain outputs/cat_force_scoop/comparison_v2/feedback_a2
```

The evaluator skips completed cases. Use a new `--output` directory for a fresh repetition. It writes per-case recorded states, controller/actuator traces, event records, accounting, compiled model, comparison JSON and plots. The renderer makes a recorded replay, not a new simulation. Outputs remain ignored.

- `control/force_scoop.py`: pure bounded cylinder-speed controller and phase logic.
- `environment/simulation/cat_prototype/force_scoop.py`: opt-in full-CAT scene attachment, staged initial pose, finite actuator interface and diagnostics.
- `environment/simulation/multiscale_terrain.py`: existing continuum bank, active wedge, particles, residual field and accounting, with an opt-in `diagnostics.cat_controller` hook. No second terrain framework.
- `scripts/evaluate_cat_force_scoop.py`: matched controller cases and repeatability analysis.

An unloaded 10 s staging interval brings the existing physical linkage to the attack configuration. Root translation aligns the cutting edge to X=0.35 m **before recorded time zero**. All cases then start with bitwise-identical position and velocity arrays. During the recorded run there are no prescribed vehicle/bucket states or payload assignments.

## Controller and force definitions

Aoshima (2024), equations 10–11, motivates the one-sided ramps:

```text
f = mean(max(0, signed_mean_lift_actuator_force)) / 140000 N
lift_speed = +0.04 m/s * clamp(boom_gain * (f - boom_threshold), 0, 1)
curl_speed = -0.05 m/s * clamp(curl_gain * (f - curl_threshold), 0, 1)
```

Force and velocity references use 0.1 s boxcar smoothing. Cylinder targets integrate these speeds and remain bounded by the existing attack/carry strokes. Negative curl is cylinder retraction on this CAT linkage. No bucket-angle drive is added. Physics steps at 500 Hz, control and observations at 100 Hz. Existing actuator limits remain 140 kN per cylinder, 7 kN m per wheel and 180 kN m steering.

**140 kN is an estimated per-cylinder normalization**, not a measured CAT rating or a total cutting-force threshold. Force input is the signed mean of the two native lift actuator forces; it includes gravity, control and dynamic loads. Mean unloaded approach load is about 49.0 kN. It is neither bucket reaction nor a pressure-based soil-force estimate. Positive-only clipping is part of the chosen one-sided controller; raw signed force is logged.

Sequences: approach until cutting-edge intersection with the original bank; dig while advancing; breakout by measured curl/clearance or penetration/time bound; clear and curl; settle 0.5 s; reverse a measured 1 m; hold 1 s. Timeouts are recorded as failures. Breakout reference uses the original bank to avoid confusing excavated local clearance with the intended withdrawal condition.

| Case | Dig behavior |
| --- | --- |
| Straight | Hold attack strokes; curl/lift only during breakout |
| Scripted | Start fixed curl/lift after 0.25 m measured forward penetration |
| Feedback a1 | Paper example thresholds/gains `[0.1, 1, 0.1, 2.5]` |
| Feedback a2 | Paper example thresholds/gains `[0.5, 1, 0.4, 4]` |
| a2 repeat | Identical configuration and initial state |

Travel is 0.25 m/s forward, capped at 1.2 m penetration; reverse is 0.30 m/s. These are deliberately small diagnostic motions, **not** the paper's machine, speeds or bank scale. Force-dependent coordinated lift/curl differs from Dobson's original boom-held ALC. No independent per-case tuning was performed.

## Material and collision reuse

- Same bank: 0.75 m height, 27° slope, about 11,978.79 kg initially; X support approximately 0.8–5 m, Y ±2.3 m.
- Same numerical resolution: 0.10 m heightfield cells, 0.08 m particle diameter, capacity 384. Initially zero active particles.
- Gravel reference: bulk density 1727 kg/m³, solid density 2590 kg/m³, internal friction 32°, cohesion zero, dilatancy 8°. Strength/dilatancy metadata does not imply a completed constitutive solve.
- Bank supports active grains, not an immovable barrier against the bucket. Floor supports the CAT vehicle/bucket; grains use the bank. Bucket/grain collisions are physical native contacts.
- Explicitly preserve terrain grain contact defaults: friction `[0.5, 0.001, 0.001]`, `condim=6`, `solref=[0.008, 1]`, `solimp=[0.95, 0.99, 0.001]`. CAT tire/bucket defaults remain unchanged. Native mixing with CAT bucket properties means bucket/grain contact is not identical to the old isolated bucket fixture.
- An earlier interface pilot inherited vehicle grain friction inadvertently. It is retained locally as `comparison`; the reported runs are corrected `comparison_v2`. No friction search was used to obtain the reported payload.
- Capacity overflow remains in the conservative residual field. The straight case reaches all 384 slots; a2 peaks at 147. This capacity/field split confounds any claim that controller payload differences measure real digging efficiency.

## Recorded results

[Sanitized numerical results](CAT_FORCE_SCOOP_RESULTS.json) and [comparison plot](CAT_FORCE_SCOOP_COMPARISON.png).

| Case | Time s | Final bucket kg | Peak bucket kg | Mouth entries | Peak partial reaction kN | Forward lip penetration m | Peak closure mm | Minimum ground gap mm |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Straight | 21.99 | 29.162 | 29.856 | 65 | 23.89 | 1.201 | 1.834 | 5.82 |
| Scripted | 12.54 | 0 | 0 | 0 | 0 | 0.817 | 0.918 | 39.63 |
| Feedback a1 | 13.43 | 0 | 0 | 0 | 0 | 1.148 | 0.896 | 39.63 |
| Feedback a2 | 13.53 | 38.883 | 39.577 | 69 | 163.57 | 0.533 | 1.768 | −3.88 |
| a2 repeat | 13.53 | 38.883 | 39.577 | 69 | 163.57 | 0.533 | 1.768 | −3.88 |

- a2 repeated recorded motion arrays bit for bit. All five cases start from bitwise-identical states and finish the controller sequence without timeouts or native solver warnings.
- a2 phases: dig at 3.15 s; breakout 6.73 s; settle 7.83 s; reverse 8.33 s; hold 12.53 s; done 13.53 s.
- Payload is geometric occupancy of full physical particles, each about 0.694334 kg at this numerical diameter and solid density. Final a2 occupancy is 56 particles. Mouth crossing events support entry but are not a physical scale measurement or calibrated load sensor.
- Maximum bookkeeping error: straight 4.06e−10 kg; scripted/a1 3.64e−12 kg; a2 5.82e−11 kg. Conservation is numerical accounting, not force/energy validation.
- Signed mechanical actuator work: straight 26.79 kJ; scripted 18.74 kJ; a1 16.68 kJ; a2 20.93 kJ. Calculated from actual actuator force/torque times joint velocity; negative work is retained. Absolute throughput is also logged. Neither is fuel use or hydraulic input energy.
- Final spilled/exited accounting stock is 44.48 kg straight and 31.04 kg a2. This includes boundary exits and previously bucket-classified material; **it is not all material spilled from the bucket mouth**. a2 peak-to-final occupancy falls by 0.694 kg, with no recorded reverse mouth-exit events; the occupancy boundary is not a sealed physical container.
- Wall times: straight 466.8 s; scripted 62.9 s; a1 67.6 s; a2 94.7 s. Cases ran concurrently; these are descriptive, not backend performance rankings.

## Acceptance and diagnosis

**Do not integrate this as accepted M2.**

- Straight and a2 fail the existing 1 mm linkage-closure screen. No threshold is loosened. a2 also shows approximately 3.9 mm visual mesh penetration below the plane, despite passing the coarse −5 mm numerical contact-clearance screen. This is not acceptable evidence of accurate floor interaction.
- Scripted/a1 curl and lift early on the face, creating no active particles or retained material. Their forward lip displacement does not mean excavation of that depth below the surface. An unloaded 49 kN lift signal already exceeds the a1 thresholds.
- a2 delays the force response and intersects a deeper local volume. Positive occupancy demonstrates transport under this prototype, not correctly modeled collective shearing or a validated controller.
- Partial reaction is the vector resultant of all resolved bucket contacts, including floor contacts, not sum of magnitudes. The earlier particle-only interpretation was incorrect. For a2, separate peaks are 29.27 kN from grains and 164.19 kN from the floor; peaks occur at different times and must not be added. The 163.57 kN total peak is dominated by floor contact, not soil cutting resistance. Contact work includes rotational power about the bucket reference. No continuum/field-to-bucket stress contribution exists, so the reported peak cannot validate total cutting resistance.
- Aggregate failure constraints, edge resistance, fill-dependent separation plane, side/back active zones, active surface repose redistribution and calibrated force feedback are missing. Conservative field drag closes a numerical exchange; it does not implement Servin's aggregate mechanics.
- Vehicle mass/inertia/limits remain estimates; self-collision remains disabled. Neither machine calibration nor soil-force/energy acceptance is established. No RL, full-DEM retuning, particle scaling or mechanism modifications were performed.

The next evidence-bearing step is terrain aggregate/tool/bank coupling and separation/surface evolution, with the existing deterministic penetration and resolution tests. Separately diagnose loaded linkage/contact residuals before treating the full-vehicle motion as a reference. Keep both failures visible rather than selecting a controller solely for payload.

## Verification

- 241 tests pass (existing default suite plus native multiscale/CAT fixture checks); see committed tests for finite-law signs, bounded targets, repeatable phases, geometry/inertia/constraint preservation and collision filters.
- A fresh unchanged fixed-tool 5 s run reproduced all saved motion arrays bit for bit against the pre-existing fine reference.
- Video is a recorded finite-force a2 replay with bucket close-up, occupancy and failed closure/minimum-clearance labels. It demonstrates executed motion, not physical validation.
