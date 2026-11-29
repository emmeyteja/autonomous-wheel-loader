"""Conservation, geometric activation and representation-boundary checks."""
import numpy as np
import pytest
from wheel_loader.terrain.multiscale import BankMaterial,ContinuumBank,FailureWedge


def bank():
    x=np.arange(0,2.01,.1);y=np.arange(-1,1.01,.1)
    return ContinuumBank(x,y,.1,3.,np.full((len(y),len(x)),.8))


def wedge():return FailureWedge((.6,0,.2),1.,90.,0.,32.)


def test_continuum_only_initial_mass_and_voxel_occupancy():
    b=bank();assert not b.fluid.any()
    np.testing.assert_allclose(b.mass,b.occupancy().sum(0)*b.dz*b.area*1727)
    r=b.accounting(np.array([]),np.array([],bool))
    assert r['active_particle_mass_kg']==r['fluidized_mass_kg']==0
    assert r['resting_continuum_mass_kg']==r['initial_pile_mass_kg']


def test_failure_angle_rankine_and_extruded_width():
    w=wedge();assert np.rad2deg(w.plane_angle_rad)==pytest.approx(29.)
    assert w.contains([.8,0,.6]);assert not w.contains([.8,.6,.6]);assert not w.contains([.5,0,.6])


def test_local_activation_changes_only_intersecting_bank_and_conserves_mass():
    b=bank();old=b.mass.copy();w=wedge();removed=b.activate(w)
    assert removed>0;assert b.fluid.sum()==pytest.approx(removed)
    np.testing.assert_array_equal(b.mass[abs(b.Y)>.5],old[abs(b.Y)>.5])
    np.testing.assert_array_equal(b.mass[b.X<.6],old[b.X<.6])
    assert abs(b.accounting([],[])['mass_residual_kg'])<1e-8
    assert b.activate(FailureWedge((.6,0,1.5),1,90,0,32))==0


def test_capacity_overflow_remains_a_fluid_stock_not_missing_mass():
    b=bank();b.activate(wedge());before=b.fluid.sum()
    # No particle slots available: account the entire activated stock in Eulerian state.
    ledger=b.accounting([],[])
    assert ledger['fluidized_mass_kg']==pytest.approx(before)
    assert ledger['active_particle_mass_kg']==0
    assert abs(ledger['mass_residual_kg'])<1e-8
    assert not b.withdraw_fluid([.7,0,.6],before*2,.1)
    assert b.fluid.sum()==before


def test_particle_transfer_bucket_and_spill_categories_are_exclusive():
    b=bank();b.activate(wedge());p=[.8,0,.6]
    assert b.withdraw_fluid(p,1.,.2)
    ledger=b.accounting([1.],[True],[True])
    assert ledger['bucket_retained_mass_kg']==1 and ledger['spilled_exited_mass_kg']==0
    assert ledger['active_particle_mass_kg']==0
    assert b.accounting([1.],[False],[True])['spilled_exited_mass_kg']==1
    assert abs(ledger['mass_residual_kg'])<1e-8
    with pytest.raises(AssertionError):b.accounting([],[])


def test_particle_redeposition_and_floating_conversion_rejection():
    b=bank();b.activate(wedge());assert b.withdraw_fluid([.8,0,.6],1.,.2)
    assert not b.deposit([.8,0,2.],1.,radius=.05)
    z=float(b.surface([.8,0]))+.05
    assert b.deposit([.8,0,z],1.,velocity=[.01,0,0],radius=.05)
    assert b.deposited_momentum[0]==pytest.approx(.01)
    assert b.deposited_kinetic_energy==pytest.approx(.00005)
    assert abs(b.accounting([],[])['mass_residual_kg'])<1e-8


def test_stable_subrepose_heightfield_has_no_motion_or_particles():
    b=bank();b.mass[:]=(.2+.2*b.X)*b.area*1727;b.initial_mass=b.mass.sum()
    original=b.mass.copy();b.relax_surface(50)
    np.testing.assert_array_equal(b.mass,original)
    assert not b.fluid.any()


def test_overrepose_relaxation_is_positive_and_mass_conservative():
    b=bank();b.mass[:]=0;b.mass[10,10]=500;b.initial_mass=500
    b.relax_surface(300)
    assert b.mass.min()>=0
    assert b.mass.sum()==pytest.approx(500)
    assert np.max(abs(np.diff(b.height,axis=0)))/b.dy<=np.tan(np.deg2rad(32))+1e-5
    assert abs(b.accounting([],[])['mass_residual_kg'])<1e-8


def test_compaction_changes_occupancy_volume_not_mass():
    b=bank();mass=b.mass.copy();height=b.height.copy();b.set_compaction(np.full_like(mass,1.2))
    np.testing.assert_array_equal(b.mass,mass);np.testing.assert_allclose(b.height,height/1.2)
    with pytest.raises(ValueError):b.set_compaction(np.zeros_like(mass))


def test_donor_cell_advection_preserves_mass_including_open_boundaries():
    b=bank();b.activate(wedge());total=b.fluid.sum()
    u=np.zeros(b.fluid.shape+(3,));u[...,0]=1.
    # All fluid remains geometrically inside this broad active wedge; no settling.
    broad=FailureWedge((-100,0,-1000),1000,90,0,32)
    for _ in range(30):b.advect_fluid(u,.1,broad)
    assert b.exited_mass>0
    assert b.fluid.sum()+b.exited_mass==pytest.approx(total)
    assert abs(b.accounting([],[])['mass_residual_kg'])<1e-8
    assert b.fluid.min()>=0


def test_reset_and_batch_state_ownership():
    a,b=bank(),bank();a.activate(wedge())
    assert not b.fluid.any();assert np.all(b.height==pytest.approx(.8))
    assert not np.shares_memory(a.mass,b.mass)


@pytest.mark.parametrize('kwargs',[{'bulk_density_kg_m3':-1},{'internal_friction_deg':90},{'dilatancy_deg':float('nan')}])
def test_material_rejects_invalid_parameters(kwargs):
    with pytest.raises(ValueError):BankMaterial(**kwargs)


def test_fluid_to_particle_transfer_inherits_local_transport_velocity():
    b=bank();b.activate(wedge());b.fluid_velocity[:]=[.1,.2,.3]
    assert b.withdraw_fluid([.8,0,.6],1.,.2)
    np.testing.assert_allclose(b.last_transfer_velocity,[.1,.2,.3])
    assert abs(b.accounting([1.],[False])['mass_residual_kg'])<1e-8


def test_unsupported_cohesive_material_is_explicitly_rejected():
    with pytest.raises(NotImplementedError):BankMaterial(cohesion_pa=100)


def test_rejected_outside_deposit_does_not_double_count_boundary_exit():
    b=bank();b.activate(wedge());assert b.withdraw_fluid([.8,0,.6],1.,.2)
    assert not b.deposit([100,0,.1],1.,radius=.05)
    assert b.exited_mass==0
    assert abs(b.accounting([1.],[False])['mass_residual_kg'])<1e-8
