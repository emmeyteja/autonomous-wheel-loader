"""Conservation tests for the measured transition defect; no payload fitting."""
import numpy as np
from wheel_loader.terrain.multiscale import ContinuumBank,FailureWedge


def bank():
    return ContinuumBank(np.arange(5)*.1,np.arange(-2,3)*.1,.1,1.,np.full((5,5),.5))


def wedge():
    return FailureWedge((.05,0.,.1),.3,90.,0.,32.)


def test_stationary_activation_preserves_existing_fluid_momentum():
    b=bank();b.fluid[:]=.1;b.fluid_velocity[:]=[1.,-2.,3.]
    before=(b.fluid[...,None]*b.fluid_velocity).sum((0,1,2))
    ke0=.5*(b.fluid*np.sum(b.fluid_velocity**2,axis=-1)).sum()
    total=b.mass.sum()+b.fluid.sum()
    assert b.activate(wedge(),conserve_momentum=True)>0
    np.testing.assert_allclose((b.fluid[...,None]*b.fluid_velocity).sum((0,1,2)),before,atol=1e-12)
    assert .5*(b.fluid*np.sum(b.fluid_velocity**2,axis=-1)).sum()<=ke0
    np.testing.assert_allclose(b.mass.sum()+b.fluid.sum(),total)


def test_activation_clears_unoccupied_stale_velocity_without_momentum_creation():
    b=bank();b.fluid_velocity[:]=[4.,5.,6.]
    b.activate(wedge(),conserve_momentum=True)
    assert np.max(abs(b.fluid_velocity))==0


def test_legacy_activation_remains_available():
    b=bank();b.fluid_velocity[:]=[1.,2.,3.]
    b.activate(wedge())
    assert np.linalg.norm((b.fluid[...,None]*b.fluid_velocity).sum((0,1,2)))>0


def test_zero_flux_reservoir_is_not_particle_only_and_conserves_mass():
    b=bank();b.fluid[2,2,2]=3.
    original=b.fluid.copy();rest=b.mass.copy()
    u=np.zeros(b.fluid.shape+(3,));u[...,0]=1.
    b.advect_fluid(u,.01,transport=False,return_to_bank=False)
    np.testing.assert_array_equal(b.fluid,original)
    np.testing.assert_array_equal(b.mass,rest)
    np.testing.assert_array_equal(b.fluid_velocity,u)
    assert b.exited_mass==0


def balance(b,before):
    led=b.field_ledger
    expected=before+led['gravity_impulse']+led['support_impulse']-led['exited_momentum']-led['deposited_momentum']
    np.testing.assert_allclose(b.field_momentum(),expected,atol=1e-10)


def test_conservative_transport_moves_mass_and_momentum_together():
    b=bank();b.fluid[8,2,2]=3.;b.fluid_velocity[8,2,2]=[2.,-1.,.5]
    mass=b.fluid.sum();p0=b.field_momentum()
    b.advance_field(.01,gravity=0.)
    np.testing.assert_allclose(b.fluid.sum(),mass)
    np.testing.assert_allclose(b.field_momentum(),p0,atol=1e-12)
    assert b.field_ledger['transport_ke_change_J']<=1e-12  # donor-cell mixing cannot create KE


def test_field_momentum_balance_closes_with_gravity_support_and_exit():
    b=bank();b.fluid[5:9,1:4,:]=.4;b.fluid_velocity[...,0]=3.;b.fluid_velocity[...,2]=-1.
    b.fluid_velocity[b.fluid==0]=0;total=b.mass.sum()+b.fluid.sum()
    p0=b.field_momentum()
    for _ in range(20):b.advance_field(.01)
    balance(b,p0)
    assert b.exited_mass>0
    np.testing.assert_allclose(b.mass.sum()+b.fluid.sum()+b.exited_mass,total)
    assert b.field_ledger['support_dissipation_J']>=0


def test_supported_resting_fluid_stays_at_rest():
    b=bank();b.fluid[5,2,2]=1.  # voxel base 0.5 m lies on 0.5 m bank
    b.advance_field(.01,return_to_bank=False)
    assert b.fluid[5,2,2]==1. and np.max(abs(b.fluid_velocity))==0
    np.testing.assert_allclose(b.field_ledger['support_impulse'],[0,0,.0981])


def test_particle_exchange_is_equal_opposite_and_dissipative():
    b=bank();b.fluid[7,2,1:4]=.5;links=-np.ones(b.fluid.shape,int);links[7,2,1:3]=0;links[7,2,3]=1
    pv=np.array([[2.,0,0],[0,0,-1.]]);pm=np.array([1.,2.])
    ke0=b.field_kinetic_energy()+.5*(pm*np.sum(pv**2,1)).sum()
    J=b.exchange_momentum(links,pv,pm,.01,.02)
    np.testing.assert_allclose(b.field_momentum()+(pm[:,None]*(pv+J/pm[:,None])).sum(0),(pm[:,None]*pv).sum(0),atol=1e-12)
    after=pv+J/pm[:,None]
    assert b.field_kinetic_energy()+.5*(pm*np.sum(after**2,1)).sum()<=ke0
    assert b.field_ledger['exchange_dissipation_J']>0


def test_exchange_rejects_invalid_links():
    import pytest
    b=bank()
    with pytest.raises(ValueError):b.exchange_momentum(np.full(b.fluid.shape,3),np.zeros((1,3)),np.ones(1),.01,.02)
