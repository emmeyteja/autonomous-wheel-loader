"""Constitutive bounds and audit identities, independent of desired payload."""

import numpy as np
import pytest

from wheel_loader.environment.simulation.multiscale_validation import controlled_bank
from wheel_loader.terrain.aggregate_strength import contact_wrench, project_aggregate


def test_mohr_coulomb_weight_closure_and_exact_stopping():
    r = project_aggregate(100, [1, 0, 0], 2, 0, 0.01)
    assert r.normal_stress_Pa == pytest.approx(490.5)
    assert r.shear_limit_N == pytest.approx(981 * np.tan(np.deg2rad(32)))
    assert np.linalg.norm(r.force) <= r.shear_limit_N + 1e-10
    stopped = project_aggregate(100, [1e-9, 0, 0], 2, 0, 1.0)
    assert stopped.delta_velocity[0] == pytest.approx(-1e-9)
    assert stopped.kinetic_change_J <= 0


@pytest.mark.parametrize("angle", [0, 0.3, 0.8])
def test_collective_projection_is_partition_independent_and_dissipative(angle):
    rng = np.random.default_rng(7)
    m = rng.uniform(0.2, 5, 30)
    v = rng.normal(size=(30, 3))
    com = (m[:, None] * v).sum(0) / m.sum()
    r = project_aggregate(m.sum(), com, 3, angle, 0.002)
    before = 0.5 * np.sum(m[:, None] * v * v)
    after = 0.5 * np.sum(m[:, None] * (v + r.delta_velocity) ** 2)
    assert after - before == pytest.approx(r.kinetic_change_J, abs=1e-12)
    assert after <= before
    assert np.allclose(((v + r.delta_velocity) - v)[0], r.delta_velocity)
    # Splitting every member into two with the same velocity changes no law.
    assert np.allclose(
        project_aggregate(np.repeat(m / 2, 2).sum(), com, 3, angle, 0.002).force,
        r.force,
    )


def test_normal_motion_not_damped_and_zero_load_has_no_shear():
    n = np.array([-np.sin(0.4), 0, np.cos(0.4)])
    assert np.linalg.norm(project_aggregate(10, n, 2, 0.4, 0.01).delta_velocity) < 1e-15
    assert np.all(project_aggregate(0, [1, 0, 0], 2, 0.4, 0.01).force == 0)
    assert np.all(project_aggregate(10, [1, 0, 0], 0, 0.4, 0.01).force == 0)


def test_wrench_cancellation_normal_shear_and_contact_torque():
    w = contact_wrench(
        [[10, 2, 0], [-10, -2, 0]],
        [[1, 0, 0], [-1, 0, 0]],
        [[0, 1, 0], [0, -1, 0]],
        [0, 0, 0],
        [[0, 0, 3], [0, 0, 0]],
    )
    assert w["resultant_N"] == 0
    assert w["sum_magnitudes_N"] == pytest.approx(2 * np.sqrt(104))
    assert np.allclose(w["force"], w["normal"] + w["shear"])
    assert np.allclose(w["moment"], [0, 0, -17])
    assert w["count"] == 2
    assert contact_wrench([], [], [], [0, 0, 0])["count"] == 0


def test_common_quadrature_has_same_physical_mass_and_extent():
    banks = [controlled_bank(c) for c in (0.2, 0.1, 0.05)]
    assert (
        max(b.initial_mass for b in banks) - min(b.initial_mass for b in banks) < 1e-9
    )
    for b in banks:
        assert np.allclose([b.x[0], b.x[-1], b.y[0], b.y[-1]], [-2, 6, -3, 3])
        assert b.material.bulk_density_kg_m3 == 1727


@pytest.mark.parametrize("mass,area,dt", [(-1, 1, 0.1), (1, -1, 0.1), (1, 1, 0)])
def test_invalid_strength_inputs(mass, area, dt):
    with pytest.raises(ValueError):
        project_aggregate(mass, [1, 0, 0], area, 0.4, dt)
