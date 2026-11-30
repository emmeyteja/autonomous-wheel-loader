# CAT resolved-payload dumping test

- Separate receiving-stage experiment. Existing vehicle mechanism, scoop controller and terrain implementations are unchanged. This does not complete M2 or M4.
- Continues the final vehicle state and **31 measured bucket particles** from the saved straight-push probe. Joint positions/velocities, particle positions/velocities and masses are copied by name; setup asserts unchanged particle positions and masses. No grains are created, relocated into the bucket or assigned as payload.
- Source bank, unresolved field and unacquired particles remain outside this isolated test. Its ledger covers only the exported **21.52435 kg**, not the entire original pile. It does not resolve the missing field contribution to payload.

## Receiver and commands

- Stationary CAT 725-sized receiver, side loaded along world X; truck length lies along world Y. Simplified rectangular bed, chassis, cab and wheels; no external truck CAD or truck dynamics.
- [Caterpillar AEXQ3698, p.4](https://s7d2.scene7.com/is/content/Caterpillar/CM20251208-3bcb1-ca96e): inside length **5.363 m**, load-over height **2.783 m**, published body width **2.902 m**. Manufacturer dimensions are approximate and configuration dependent.
- Estimated interior width **2.70 m**, floor elevation **1.65 m**, collision wall thickness **80 mm**. These are prototype geometry assumptions, not OEM interior CAD or plate thicknesses. No rated capacity is inferred from this box.
- Existing bucket measurement width is **2.60 m**. Actual simulated lift/approach clears the selected rim with no bucket/receiver contacts in the recorded case; this establishes prototype reach only, not a verified commercial machine pairing.
- Curl → lift → approach → stop → tip → settle. Reference mechanism configurations are converted to cylinder strokes with existing `strokes`; only existing bounded physical cylinder-force and wheel/steering interfaces move the vehicle. No independent bucket-angle drive.
- Cylinder target rates: curl 0.05 m/s, lift 0.05 m/s, tip 0.06 m/s; approach 0.35 m/s for 2.2 m. Existing 140 kN cylinder and 7 kN m wheel limits remain estimates. Control 100 Hz, physics 500 Hz, recording 25 Hz.
- Tipping starts only after the positioning pause and measured bucket minimum height exceeds the rim by 80 mm. This is a single verified side-loading placement, not a general collision-free approach planner.

## Accounting and results

- Each particle belongs to exactly one category: bucket cavity occupancy, settled receiver material, ground spill, or transit/unclassified. Delivery requires the entire sphere inside the receiver and speed below **0.1 m/s**. Delivery is current settled occupancy, not a cumulative counter; escaped material is reclassified.
- Three longitudinal bed zones record settled mass. Zone occupancy is implemented; automatic zone selection/capacity planning is deferred.
- At **38 s**: delivered **20.83002 kg** (30 particles), ground spill **0.69433 kg** (1 particle), bucket **0 kg**, transit **0 kg**. Final zone masses: **2.08300 / 15.27535 / 3.47167 kg**.
- Maximum accounting residual **3.55e-15 kg**; no particle deletion or unresolved-mass conversion.
- Two repeated runs have identical recorded positions and velocities (maximum difference **0**). No solver warnings; no bucket/receiver contact samples. Peak cylinder force **74.40 kN**; signed cylinder mechanical work **46.78 kJ**, not fuel or hydraulic energy.
- **Failed existing gate:** peak linkage closure **1.224 mm**, above the unchanged **1 mm** limit, already exceeded at the inherited source state. Estimated mechanics, missing soil-strength/field reactions and unvalidated contacts remain limitations. No physical accuracy or complete loading-cycle claim.
- Verification: **237 tests pass**, including receiver containment, settling, zone accounting, escaping material and invalid dimensions. Disable unrelated environment pytest plugins as below; automatic ROS plugin loading otherwise fails before collection because `lark` is unavailable.

## Reproduction

Requires local CAT assets and the saved [straight-push probe](CAT_STRAIGHT_PUSH.md). Run from the repository root, with a fresh output directory:

```bash
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl .venv/bin/python scripts/dump_cat_payload.py --source outputs/cat_penetration_budgeted --output outputs/cat_dump_vessel
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q
```

- Output: recorded `replay.mp4`, start/end frames, compiled model, positions/velocities, 25 Hz accounting/stroke records, source-state checksum and acceptance results. External CAD, raw source data and replay assets remain local under ignored outputs.
- Next integration gate: correct source mechanics/material accounting, then retain full pile accounting through withdrawal, transport and dumping. Preserve this receiver test as the separate dumping diagnostic.
