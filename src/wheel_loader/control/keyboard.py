"""Keyboard targets for simulation. No window, network or hardware dependencies."""

import math
from dataclasses import dataclass


def clamp(value, low, high):
    return min(high, max(low, value))


@dataclass
class KeyboardTargets:
    """Physical targets: m/s, articulation rad, cylinder extensions in metres.

    Bounds are conservative exploratory CAT settings, not manufacturer limits.
    Keyboard R raises (extends lift); Q curls (retracts curl).
    """

    speed_m_s: float = 0.0
    articulation_rad: float = 0.0
    lift_m: float = 0.0
    curl_m: float = 0.0

    def hold(self, articulation, lift, curl):
        if not all(math.isfinite(v) for v in (articulation, lift, curl)):
            raise ValueError("Nonfinite measured actuator state")
        self.speed_m_s = 0.0
        self.articulation_rad = clamp(articulation, -0.55, 0.55)
        self.lift_m = clamp(lift, -0.17, 0.10)
        self.curl_m = clamp(curl, -0.53, 0.02)

    def update(self, pressed, dt, *, focused=True, measured=None, speed_limit=0.75):
        """Simultaneous held keys; release brakes travel and holds attachments.

        Stop/focus loss takes priority over all motion keys and holds measured
        cylinder positions. Fixed simulation dt prevents wall-time jumps.
        """
        if (
            not math.isfinite(dt)
            or not 0 < dt <= 0.1
            or not math.isfinite(speed_limit)
            or not 0 < speed_limit <= 1.5
        ):
            raise ValueError("Invalid keyboard timestep or speed limit")
        if not focused or "SPACE" in pressed or "BACKSPACE" in pressed:
            if measured is None:
                raise ValueError("Stop requires measured posture")
            self.hold(*measured)
            return
        axis = lambda positive, negative: (
            int(positive in pressed) - int(negative in pressed)
        )
        self.speed_m_s = speed_limit * axis("W", "S")
        self.articulation_rad = clamp(
            self.articulation_rad + 0.20 * dt * axis("A", "D"), -0.55, 0.55
        )
        self.lift_m = clamp(self.lift_m + 0.025 * dt * axis("R", "F"), -0.17, 0.10)
        self.curl_m = clamp(self.curl_m + 0.040 * dt * axis("E", "Q"), -0.53, 0.02)
