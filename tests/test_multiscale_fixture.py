"""Native contact checks at the representation activation boundary."""
import numpy as np
import pytest
mujoco=pytest.importorskip('mujoco')
from wheel_loader.environment.simulation.multiscale_terrain import create_bank,build_scene


@pytest.mark.parametrize('surface_height',[0.,.6])
def test_activated_slot_collides_with_floor_and_updated_bank(surface_height):
    bank=create_bank(.2);m,_,_=build_scene(bank,'blade',.1,1,.002)
    m.hfield_data[:]=surface_height/3
    d=mujoco.MjData(m)
    b=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'active_0')
    g=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'active_geom_0')
    q=m.jnt_qposadr[m.body_jntadr[b]]
    d.qpos[q:q+7]=[2,0,surface_height+.3,1,0,0,0]
    # Both aggregate body flags and geom flags must change when enabling a slot.
    m.geom_contype[g]=4;m.geom_conaffinity[g]=7;m.body_contype[b]=4;m.body_conaffinity[b]=7;m.body_gravcomp[b]=0
    observed=False
    for _ in range(500):
        mujoco.mj_step(m,d)
        observed|=any(g in (int(c.geom1),int(c.geom2)) for c in d.contact)
    assert observed
    assert surface_height+.045<d.qpos[q+2]<surface_height+.055


def test_initial_pool_has_no_contacts_and_no_represented_soil_mass():
    bank=create_bank(.2);m,_,_=build_scene(bank,'blade',.1,4,.002)
    d=mujoco.MjData(m);m.hfield_data[:]=bank.height.ravel()/3
    mujoco.mj_forward(m,d)
    assert d.ncon==0
    assert bank.accounting([],[])['active_particle_mass_kg']==0
    assert bank.fluid.sum()==0


@pytest.mark.parametrize('strength,force_audit',[(True,False),(False,True)])
def test_validation_switches_are_independent_and_static_energy_is_unchanged(tmp_path,strength,force_audit):
    from wheel_loader.environment.simulation.multiscale_terrain import run
    result=run(tmp_path/'static',kind='static',cell=.2,diameter=.12,capacity=0,duration=.02,
               validation=dict(strength=strength,force_audit=force_audit))
    audit=result['validation']
    assert audit['strength_enabled']==strength
    assert audit['force_audit_enabled']==force_audit
    assert audit['energy_balance_residual_J']==0
    assert audit['tool_work_J']==0
    assert result['resting_height_change_max_m']==0
    assert result['max_mass_residual_kg']==0


def test_validation_bank_contacts_are_normal_only():
    from wheel_loader.environment.simulation.multiscale_validation import configure_bank_interface
    bank=create_bank(.2);m,xml,_=build_scene(bank,'blade',.1,1,.002)
    configure_bank_interface(m,xml);m.hfield_data[:]=0
    d=mujoco.MjData(m);b=m.body('active_0').id;g=m.geom('active_geom_0').id
    q=m.jnt_qposadr[m.body_jntadr[b]]
    d.qpos[q:q+7]=[2,0,.15,1,0,0,0]
    m.geom_contype[g]=4;m.geom_conaffinity[g]=7;m.body_contype[b]=4;m.body_conaffinity[b]=7;m.body_gravcomp[b]=0
    dimensions=[]
    for _ in range(200):
        mujoco.mj_step(m,d)
        dimensions.extend(c.dim for c in d.contact if g in (c.geom1,c.geom2))
    assert dimensions and set(dimensions)=={1}


@pytest.mark.parametrize('feedback',[False,True])
def test_aggregate_strength_can_be_evaluated_without_force_feedback(feedback):
    from wheel_loader.environment.simulation.multiscale_validation import ValidationAudit
    from wheel_loader.terrain.multiscale import FailureWedge
    bank=create_bank(.2);m,_,tool=build_scene(bank,'blade',.08,1,.002)
    d=mujoco.MjData(m);body=m.body('active_0').id;geom=m.geom('active_geom_0').id
    q=m.jnt_qposadr[m.body_jntadr[body]];v=m.jnt_dofadr[m.body_jntadr[body]]
    d.qpos[q:q+3]=[1.5,0,.3];d.qvel[v]=1
    audit=ValidationAudit(bank,m,d,tool,m.body('tool').id,{m.geom('blade').id},np.array([body]),np.array([geom]),np.array([q]),np.array([v]),.002,dict(strength=True,force_feedback=feedback))
    before=d.qvel.copy()
    audit.project(FailureWedge((1.4,0,.18),2,90,0,32),np.array([True]))
    assert audit.latest.shear_limit_N>0
    assert np.array_equal(before,d.qvel)==(not feedback)
    assert (audit.dissipation>0)==feedback
