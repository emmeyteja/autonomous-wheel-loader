"""Particle aggregate mass properties, not a terrain force/contact model.

Inspired by Servin et al., doi:10.1186/s40323-021-00196-3, Eqs32–36.
Here finite-sphere inertia and spin are included explicitly. There are no bank
voxels, predicted failure zone, penetration constraint or particle replacement.
"""
import numpy as np

def aggregate_moments(xyz,velocity,mass,radius,angular_velocity=None):
    x,v,m,r=map(lambda a:np.asarray(a,dtype=float),(xyz,velocity,mass,radius))
    if m.ndim!=1 or x.shape!=(len(m),3) or v.shape!=x.shape or r.shape!=m.shape:
        raise ValueError('Inconsistent particle arrays')
    if len(m)==0:return None
    spin=np.zeros_like(x) if angular_velocity is None else np.asarray(angular_velocity,dtype=float)
    if spin.shape!=x.shape or not all(np.isfinite(a).all() for a in (x,v,m,r,spin)) or np.any(m<=0) or np.any(r<=0):
        raise ValueError('Need finite positive masses/radii and finite states')
    M=m.sum();center=(x*m[:,None]).sum(0)/M;V=(v*m[:,None]).sum(0)/M
    rel=x-center
    intrinsic=.4*m*r*r
    inertia=(m*np.sum(rel*rel,axis=1)).sum()*np.eye(3)-np.einsum('n,ni,nj->ij',m,rel,rel)+intrinsic.sum()*np.eye(3)
    angular_momentum=np.sum(np.cross(rel,m[:,None]*(v-V)),axis=0)+(intrinsic[:,None]*spin).sum(0)
    omega=np.linalg.solve(inertia,angular_momentum)
    fine_energy=float(.5*np.sum(m*np.sum(v*v,axis=1))+ .5*np.sum(intrinsic*np.sum(spin*spin,axis=1)))
    coarse_energy=float(.5*M*(V@V)+.5*omega@inertia@omega)
    return dict(mass_kg=float(M),center_m=center,linear_velocity_m_s=V,
        inertia_kg_m2=inertia,angular_velocity_rad_s=omega,
        linear_momentum_residual_kg_m_s=float(np.linalg.norm(M*V-(m[:,None]*v).sum(0))),
        angular_momentum_residual_kg_m2_s=float(np.linalg.norm(inertia@omega-angular_momentum)),
        unresolved_kinetic_energy_J=fine_energy-coarse_energy,
        role='Diagnostic reduction only; no reaction force, no replacement of particles')

def verify():
    rng=np.random.default_rng(42);x=rng.normal(size=(17,3));m=rng.uniform(.2,2,17);r=rng.uniform(.02,.06,17)
    c=(x*m[:,None]).sum(0)/m.sum();omega=np.array([.3,-.7,1.1]);translation=np.array([1.5,.4,-.2])
    v=translation+np.cross(omega,x-c);spin=np.tile(omega,(17,1))
    a=aggregate_moments(x,v,m,r,spin)
    assert np.allclose(a['linear_velocity_m_s'],translation,atol=1e-12)
    assert np.allclose(a['angular_velocity_rad_s'],omega,atol=1e-12)
    assert abs(a['unresolved_kinetic_energy_J'])<1e-10
    b=aggregate_moments(x+np.array([100,-200,30]),v,m,r,spin)
    assert np.allclose(a['inertia_kg_m2'],b['inertia_kg_m2'],atol=1e-10)
    assert np.allclose(a['angular_velocity_rad_s'],b['angular_velocity_rad_s'],atol=1e-10)
    assert a['linear_momentum_residual_kg_m_s']<1e-10
    assert a['angular_momentum_residual_kg_m2_s']<1e-10
    assert aggregate_moments(np.empty((0,3)),np.empty((0,3)),np.empty(0),np.empty(0)) is None
    print('Rigid-motion recovery, translation invariance, momentum/energy and empty-zone checks passed.')

if __name__=='__main__':verify()
