# Keyboard operation — CAT simulator

- Uses the current local CAT vehicle on unloaded asphalt. Existing mechanics, scripted controller and terrain experiments are unchanged.
- Run from a graphical desktop terminal. Click the simulation window before operating it.

```bash
./scripts/teleop_cat.sh
```

- **W / S:** forward / reverse. Release to brake.
- **A / D:** articulate left / right. Release to hold the articulation target.
- **R / F:** raise / lower boom.
- **Q / E:** curl / tip bucket. Release attachment keys to hold cylinder extension.
- **Space:** brake and hold measured posture, overriding other motion keys.
- **Backspace:** reset vehicle to its initial pose.
- **Escape:** close and save the recording.
- **Mouse drag / scroll:** orbit / zoom camera.
- Multiple keys work together. Losing window focus brakes travel and holds posture.

```bash
./scripts/teleop_cat.sh --speed-limit 0.5
```

- Default travel target: 0.75 m/s; selectable maximum 1.5 m/s.
- Articulation target: ±0.55 rad; adjustment rate 0.20 rad/s.
- Lift cylinder target: −0.17..0.10 m; adjustment rate 0.025 m/s.
- Curl cylinder target: −0.53..0.02 m; adjustment rate 0.040 m/s.
- Positive lift extension raises the boom; curl retracts its cylinder. Targets drive the existing finite-force motors, not bucket-angle assignments. Existing force/torque bounds and linkage gravity compensation are retained.
- These are exploratory simulator limits, not certified machine limits. Braking decelerates physically; it does not set velocity to zero.
- For a remote computer, use the window within your remote desktop session. This module provides window-local keyboard input; it opens no network listener and has no hardware interface.

## Requirements and recording

- Existing `.venv`, native MuJoCo, GLFW and the local CAT asset bundle described in [CAT prototype](CAT_PROTOTYPE.md). External CAD/meshes are not distributed.
- No display is available inside some headless sessions: start the command in your desktop terminal, or use the automated check below.
- Each session saves to a fresh `outputs/cat_keyboard/<timestamp>/` folder: joint states, efforts, physical targets, pressed control keys, focus state, native warnings and compiled replay model. Only recognized simulator keys are recorded while its window is focused.
- Recordings are local/ignored. `--output` selects a new destination; existing runs are never overwritten.
- Soil interaction is deliberately not connected: multiscale material acceptance remains incomplete. Manual motion does not establish calibrated vehicle dynamics.

## Automated check and replay

```bash
./scripts/teleop_cat.sh --headless --demo --duration 20 --output outputs/keyboard_demo
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m wheel_loader.environment.simulation.cat_prototype.render outputs/keyboard_demo
```

This is a **synthetic held-key demonstration**, not recorded human operation. It exercises curl, lift, forward turning, braking, reverse turning and tipping through the same target/actuator path.

Verification:

- Pure tests cover simultaneous/opposing keys, release, saturation, stop priority, focus loss and invalid inputs.
- A graphical check under a virtual display injects OS key press/release events and verifies they reach the window, operate attachments, and brake on loss of focus.
- The 20 s unloaded check completed without solver warnings; peak linkage position residual was 0.958 mm and minimum mesh clearance 47 mm. These are diagnostic observations, not physical-accuracy validation.
