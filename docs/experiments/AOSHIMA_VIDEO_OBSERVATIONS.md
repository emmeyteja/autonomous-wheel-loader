# Aoshima supplementary videos: observations and limits

- Reference: [World Modeling for Autonomous Wheel Loaders, 2024](https://www.mdpi.com/2673-4052/5/3/16), supplementary S1/S2. Supplied videos match the paper's descriptions: sequential physics simulation and comparison of sequential predictions. They are not footage of field tests.
- Local input names: `Supplementary Video S1.mp4` and `Supplementary Video S2.mp4`. Video files and extracted frames stay outside the public source tree. No third-party video is redistributed here.
- S1: 423.9 s, 1280×720, 30 frames/s. S2: 20 s, 3470×2000, 2 frames/s. Media timestamps below are distinct from the action timer printed onscreen.

## S1: observable mass, action and motion

At action n=5 the displayed action vector is `[0.06, 0.43, 0.28, 1.20]`.

| Media timestamp s | Displayed action timer s | Displayed mass tonne | Visible state |
| ---: | ---: | ---: | --- |
| 40 | 1.67 | 0.00 | Empty bucket approaching |
| 42 | 3.67 | 2.18 | Material accumulating |
| 44 | 5.67 | 3.52 | Bucket curling into the face |
| 46 | 7.67 | 4.21 | Raised, visibly filled bucket |
| 48 | 9.67 | 3.66 | Breakout/reverse; falling clods visible |
| 50 | 11.67 | 3.46 | Material remains in the bucket |

- These are readings from individual frames, not independently weighed loads or the complete numerical trace. The 4.21 tonne intermediate occupancy is not final retained payload. At 270 s, n=26 shows 8.00 tonne while engaged in the bank; that snapshot must not be reported as final capacity.
- The paper defines action order as boom threshold, boom gain, bucket threshold, bucket gain. These are force-response parameters, not a pose or a list of applied kN forces.
- The motion includes forward penetration, coordinated curl/lift, breakout and reversing. Across actions the resulting excavation notches accumulate. The whole bank is not released as free spheres.
- Discrete coarse material is visible close to the cutting region, within the bucket and falling outside it. Much of the distant bank remains visually stationary and continuous. Exact activation, birth velocity, merging criteria, numerical dissipation and momentum closure cannot be measured from these rendered images.

## S2: prediction, not another digging simulator

- At n=1, the displayed simulated-ground-truth mass is **1.84 tonne**, high-dimensional prediction **2.26 tonne**, low-dimensional prediction **2.59 tonne**. Displayed prediction times are 0.005 s and 3.941 s.
- At media time 1 s / n=3: simulated ground truth **3.78 tonne**, high prediction **4.06 tonne** in **0.007 s**, low prediction **4.09 tonne** in **0.858 s**.
- The time labels are model-computation times, not scoop duration or physics timestep. The pre/post grids compare surface evolution. “Ground truth” means the reference simulation in this comparison, not real terrain measurements.

## Size and material: known versus unknown

- No metric scale bar or labeled global pile height/width is visible. The bank is large relative to the loader; perspective and changing cameras prevent a defensible measurement in metres. No 25 m height can be inferred.
- Paper section 6.3 specifies local analysis patches of **3.6×3.6 m** and **5.2×5.2 m**, using 0.1 m cells. These are local predictor windows, **not dimensions of the complete pile**.
- The paper uses a dry-gravel reference. The visible coarse clods are numerical soil elements; they do not establish physical PSD or sand grain size. Dry sand remains a separate uncalibrated target.
- Our unchanged diagnostic bank is only 0.75 m high. Its support spans approximately X=0.8…5 m, Y=−2.3…2.3 m, with a 27° slope and about 11.98 tonnes initially. A paper video showing tonnes in a much larger bank is not a directly comparable payload target for this test.

## Consequence for the controller experiment

- Implement force-responsive physical cylinder motion separately from the fixed-motion terrain diagnostic. Keep the bank/material and initial vehicle state identical between controller cases.
- Report stage timing, cylinder forces, actual trajectory, entry, payload after withdrawal, spillage, work and failed gates. A larger intermediate mass or similar-looking animation is insufficient.
- This video review does not justify changing friction, inventing machine force ratings or claiming particle-launch causes. The particle-launch investigation is deferred at the user's request.

## Cross-check of the supplied Servin terrain paper

The supplied `multi-scale-of-terrain-dynamics-model.pdf` is the 35-page Servin, Berglund and Nystedt (2021) paper, DOI [10.1186/s40323-021-00196-3](https://doi.org/10.1186/s40323-021-00196-3). Reviewed the macroscale equations, tool description and algorithm; rendered page 18 for figure/layout verification.

- **Pages 15–16, equations 30–38:** active-zone mass/inertia/momentum form aggregate bodies, coupled to both tool and bank by normal and friction/cohesion constraints. Our optional residual-particle drag is not this aggregate solve.
- **Page 16, equation 39:** edge/tooth penetration resistance is a separate constrained interaction. It is not supplied by our controller force threshold.
- **Page 18:** the separation-plane direction changes with accumulated bucket material. Side/back faces can have their own deformers and active zones. Our single front wedge rotates with the bucket but uses the mouth proxy throughout; it lacks fill-dependent separation and side/back deformers.
- **Page 19, Algorithm 1:** repose redistribution and heightfield updates accompany conversions, before coupled constraint solving. The existing pure `relax_surface` helper is not called by the active fixture; post-cut repose redistribution is still absent here.
- **Discussion around Figure 11:** aggregation suppresses coarse-particle force fluctuations in equipment feedback; the authors also report residual model errors. Their method is not evidence that all particle motion is artifact-free.

These are specific remaining implementation differences, not instructions to add arbitrary drag or increase friction. This step implements the separate motion comparison; aggregate terrain constraints, repose redistribution, fill-dependent separation, side/back deformation and edge resistance are not claimed as completed.

## Cross-check of the supplied admittance-control paper

Dobson, Marshall and Larsson, [Admittance Control for Robotic Loading](https://doi.org/10.1002/rob.21654), reports field experiments on a 1-tonne loader and a 14-tonne LHD. Reviewed sections 3.1–3.5 and rendered PDF page 11, including Figure 5 and equation 6.

- Load is estimated from cylinder pressures and piston areas: `fS = Pc Ac - Pr Ar`, under a quasi-static assumption. Our direct simulated actuator force is a proxy, not a pressure sensor or an isolated soil-reaction measurement.
- The controller maps force error to bucket-cylinder velocity. Its variants have different signs: the one-sided low-target P controller curls when force exceeds its target; the high-target PI/P variants can curl when force is below target. Copying a threshold without the corresponding sign and force definition is incorrect.
- Entry, digging and breakout are separate phases. During digging, boom position is held while bucket motion regulates the boom load; fully curled bucket position is a more reliable breakout trigger than force drop alone. The paper also detects stalled cylinder motion.
- Published target forces belong to those machines, sensing definitions and experimentally selected controllers. They are not CAT ratings or transferable digging-force limits. This study does not copy them or tune them until payload is high.
- The current comparison follows Aoshima's later coordinated boom-and-bucket law, not a reproduction of this paper's full ALC. Entry is geometric; breakout uses measured geometry/curl with explicit timeouts. Hydraulic pressure/flow dynamics and stuck-recovery shifts remain absent.

The practical lesson is to log force definition, unloaded load, sign, cylinder motion and phase transitions together. It does not justify replacing the soil model with a larger force threshold.
