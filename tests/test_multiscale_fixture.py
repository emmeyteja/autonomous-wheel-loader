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
