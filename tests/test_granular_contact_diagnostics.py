"""Native physics/placement measurements, separate from calibrated soil claims."""
import numpy as np
import pytest
mujoco=pytest.importorskip('mujoco')
from wheel_loader.environment.simulation.granular_contact_diagnostics import simulate
from wheel_loader.environment.simulation.multiscale_terrain import build_scene,create_bank
from wheel_loader.environment.simulation.particle_birth import BirthContactGuard


def test_ground_drop_dissipates_and_does_not_separate(tmp_path):
    r=simulate('ground',tmp_path/'ground',duration=.8)
    assert r['first_contact_s'] is not None
    assert r['normal_restitution_ratio']==0
    assert r['sustained_contact_without_separation']
    assert r['maximum_energy_above_initial_J']<1e-8
    assert r['final_max_speed_m_s']<1e-6


def test_two_particle_impact_has_measured_nonzero_rebound_and_repeat(tmp_path):
    a=simulate('pair',tmp_path/'a',duration=.4);b=simulate('pair',tmp_path/'b',duration=.4)
    assert a==b
    assert 0<a['normal_restitution_ratio']<1
    assert a['maximum_energy_above_initial_J']<1e-8
    assert not a['physical_calibration']


def test_native_birth_guard_rejects_slope_overlap_without_changing_live_state():
    bank=create_bank(.1)
    # A 30 degree bank: positive vertical gap is not sufficient normal gap.
    h=np.clip(.4+np.tan(np.deg2rad(30))*(bank.X-2),0,.8)
    bank.mass[:]=h*bank.area*bank.material.bulk_density_kg_m3
    m,_,_=build_scene(bank,'blade',.08,1,.002);d=mujoco.MjData(m)
    m.hfield_data[:]=bank.height.ravel()/3.;mujoco.mj_forward(m,d)
    body=m.body('active_0').id;geom=m.geom('active_geom_0').id;q=int(m.jnt_qposadr[m.body_jntadr[body]])
    pos=d.qpos.copy();vel=d.qvel.copy();warm=d.qacc_warmstart.copy();flags=(m.geom_contype.copy(),m.geom_conaffinity.copy(),m.body_contype.copy(),m.body_conaffinity.copy())
    guard=BirthContactGuard(m)
    assert not guard.allows(d,body,geom,q,[2.,0.,.4+.04+.002],7)
    assert guard.allows(d,body,geom,q,[2.,0.,.4+.04+.04],7)
    assert guard.rejected==1
    np.testing.assert_array_equal(pos,d.qpos);np.testing.assert_array_equal(vel,d.qvel);np.testing.assert_array_equal(warm,d.qacc_warmstart)
    for before,after in zip(flags,[m.geom_contype,m.geom_conaffinity,m.body_contype,m.body_conaffinity]):np.testing.assert_array_equal(before,after)
