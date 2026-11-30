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
