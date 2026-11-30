"""Held-key semantics, physical units, saturation and focus loss."""

import pytest

from wheel_loader.control.keyboard import KeyboardTargets


def test_simultaneous_keys_and_release():
    t = KeyboardTargets()
    t.update({"W", "A", "R", "Q"}, 0.02)
    assert t.speed_m_s == 0.75
    assert t.articulation_rad == pytest.approx(0.004)
    assert t.lift_m == pytest.approx(0.0005)
    assert t.curl_m == pytest.approx(-0.0008)
    t.update(set(), 0.02)
    assert t.speed_m_s == 0
    assert (t.articulation_rad, t.lift_m, t.curl_m) == pytest.approx(
        (0.004, 0.0005, -0.0008)
    )


def test_opposing_keys_cancel():
    t = KeyboardTargets()
    t.update(set("WSADRFQE"), 0.02)
    assert vars(t) == {"speed_m_s": 0, "articulation_rad": 0, "lift_m": 0, "curl_m": 0}


@pytest.mark.parametrize(
    "focused,keys",
    [
        (False, {"W", "R", "Q"}),
        (True, {"W", "R", "Q", "SPACE"}),
        (True, {"W", "R", "Q", "BACKSPACE"}),
    ],
)
def test_stop_has_priority_and_holds_measured_posture(focused, keys):
    t = KeyboardTargets(1, 0.4, 0.08, -0.4)
    t.update(keys, 0.02, focused=focused, measured=(0.1, 0.02, -0.2))
    assert vars(t) == {
        "speed_m_s": 0,
        "articulation_rad": 0.1,
        "lift_m": 0.02,
        "curl_m": -0.2,
    }


def test_all_targets_saturate_and_reverse():
    t = KeyboardTargets()
    for _ in range(1000):
        t.update({"W", "A", "R", "Q"}, 0.1)
    assert (t.speed_m_s, t.articulation_rad, t.lift_m, t.curl_m) == (
        0.75,
        0.55,
        0.1,
        -0.53,
    )
    for _ in range(1000):
        t.update({"S", "D", "F", "E"}, 0.1)
    assert (t.speed_m_s, t.articulation_rad, t.lift_m, t.curl_m) == (
        -0.75,
        -0.55,
        -0.17,
        0.02,
    )


@pytest.mark.parametrize("dt", [0, -1, float("nan"), float("inf"), 0.2])
def test_invalid_timestep_rejected(dt):
    with pytest.raises(ValueError):
        KeyboardTargets().update({"W"}, dt)


def test_stop_rejects_missing_or_nonfinite_measurements():
    with pytest.raises(ValueError):
        KeyboardTargets().update({"SPACE"}, 0.02)
    with pytest.raises(ValueError):
        KeyboardTargets().hold(0, float("nan"), 0)
