"""Experimental bank/active-zone state. No simulator, ROS or training imports.

Resting mass lives in height columns; active unresolved mass lives on a voxel
field. Servin et al. (2021), equations 21–23 inspire the representation, not an
implementation of proprietary AGX constitutive/contact constraints.
"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class BankMaterial:
    bulk_density_kg_m3: float = 1727.
    internal_friction_deg: float = 32.
    cohesion_pa: float = 0.
    dilatancy_deg: float = 8.
    solid_density_kg_m3: float = 2590.

    def __post_init__(self):
        values=np.array(list(vars(self).values()),float)
        if not np.isfinite(values).all() or min(self.bulk_density_kg_m3,self.solid_density_kg_m3)<=0:
            raise ValueError('Finite positive densities required')
        if self.bulk_density_kg_m3>self.solid_density_kg_m3:raise ValueError('Bulk density cannot exceed solid density')
        if not 0<self.internal_friction_deg<80 or self.cohesion_pa<0 or not 0<=self.dilatancy_deg<45:
            raise ValueError('Invalid material strength/angle')
        if self.cohesion_pa!=0:
            raise NotImplementedError('Cohesive yield/repose law is not implemented')


@dataclass(frozen=True)
class FailureWedge:
    edge_xyz: tuple
    width_m: float
    separation_angle_deg: float
    surface_angle_deg: float
    friction_deg: float
    heading_rad: float = 0.

    @property
    def plane_angle_rad(self):
        # Eq22 in a local free-surface frame. This frame convention and using
        # a bucket mouth as the separation-plane proxy are prototype choices.
        beta=np.deg2rad(self.separation_angle_deg-self.surface_angle_deg)
        relative=np.pi/2-(np.deg2rad(self.friction_deg)+beta)/2
        angle=np.deg2rad(self.surface_angle_deg)+relative
        if not np.deg2rad(2)<angle<np.deg2rad(88):
            raise ValueError('Failure plane outside supported upward-sloping range')
        return angle

    def coordinates(self,xy):
        p=np.asarray(xy)-np.asarray(self.edge_xyz[:2]);c,s=np.cos(self.heading_rad),np.sin(self.heading_rad)
        return p[...,0]*c+p[...,1]*s,-p[...,0]*s+p[...,1]*c

    def floor(self,xy):
        forward,_=self.coordinates(xy)
        return self.edge_xyz[2]+forward*np.tan(self.plane_angle_rad)

    def contains(self,xyz):
        xyz=np.asarray(xyz);forward,lateral=self.coordinates(xyz[...,:2])
        return (forward>=0)&(abs(lateral)<=self.width_m/2)&(xyz[...,2]>=self.floor(xyz[...,:2]))


class ContinuumBank:
    """SI units, world X/Y/Z, mass kg; shape [y,x] and fluid [z,y,x].

    h = resting_mass/(bulk_density*compaction*cell_area). Occupancy in a voxel
    is clipped filled height/dz. Compaction changes volume, never mass. No
    stress-to-compaction law is implied. Resting bank has zero velocity.
    """
    def __init__(self,x,y,dz,zmax,height,material=None):
        self.material=material or BankMaterial();self.x=np.asarray(x,float);self.y=np.asarray(y,float)
        if len(self.x)<3 or len(self.y)<3 or not np.isfinite([dz,zmax]).all() or min(dz,zmax)<=0:
            raise ValueError('Invalid continuum grid')
        self.dx=float(self.x[1]-self.x[0]);self.dy=float(self.y[1]-self.y[0]);self.dz=float(dz)
        if min(self.dx,self.dy)<=0 or not np.allclose(np.diff(self.x),self.dx) or not np.allclose(np.diff(self.y),self.dy):
            raise ValueError('Uniform increasing XY coordinates required')
        self.z=(np.arange(int(np.ceil(zmax/dz)))+.5)*dz
        self.X,self.Y=np.meshgrid(self.x,self.y);self.xy=np.stack([self.X,self.Y],-1)
        height=np.asarray(height,float)
        if height.shape!=self.X.shape or not np.isfinite(height).all() or height.min()<0 or height.max()>zmax:
            raise ValueError('Invalid bank height')
        self.compaction=np.ones_like(height)
        self.mass=height*self.area*self.material.bulk_density_kg_m3
        self.fluid=np.zeros((len(self.z),len(self.y),len(self.x)))
        self.fluid_velocity=np.zeros(self.fluid.shape+(3,))
        self.initial_mass=float(self.mass.sum());self.exited_mass=0.
        self.last_transfer_velocity=np.zeros(3)
        self.transfer_log=[];self.deposited_momentum=np.zeros(3);self.deposited_kinetic_energy=0.

    @property
    def area(self):return self.dx*self.dy

    @property
    def height(self):return self.mass/(self.area*self.material.bulk_density_kg_m3*self.compaction)

    def set_compaction(self,values):
        values=np.asarray(values,float)
        if values.shape!=self.mass.shape or not np.isfinite(values).all() or np.any((values<.5)|(values>1.5)):
            raise ValueError('Compaction must have grid shape and values within [.5,1.5]')
        self.compaction[:]=values

    def occupancy(self):
        return np.clip((self.height[None,:,:]-(self.z[:,None,None]-self.dz/2))/self.dz,0,1)

    def indices(self,xyz):
        p=np.asarray(xyz)
        ix=np.rint((p[...,0]-self.x[0])/self.dx).astype(int)
        iy=np.rint((p[...,1]-self.y[0])/self.dy).astype(int)
        iz=np.rint(p[...,2]/self.dz-.5).astype(int)
        valid=(ix>=0)&(ix<len(self.x))&(iy>=0)&(iy<len(self.y))&(iz>=0)&(iz<len(self.z))
        return iz,iy,ix,valid

    def surface(self,xy,height=None):
        xy=np.asarray(xy);px=np.clip((xy[...,0]-self.x[0])/self.dx,0,len(self.x)-1)
        py=np.clip((xy[...,1]-self.y[0])/self.dy,0,len(self.y)-1)
        ix=np.minimum(px.astype(int),len(self.x)-2);iy=np.minimum(py.astype(int),len(self.y)-2)
        a=px-ix;b=py-iy;h=self.height if height is None else height
        return (1-b)*((1-a)*h[iy,ix]+a*h[iy,ix+1])+b*((1-a)*h[iy+1,ix]+a*h[iy+1,ix+1])

    def activate(self,wedge,*,conserve_momentum=False):
        if wedge.width_m<=0:raise ValueError('Positive wedge width required')
        edge=np.asarray(wedge.edge_xyz)
        if edge[2]>=float(self.surface(edge[:2])) or edge[2]<0:return 0.
        forward,lateral=wedge.coordinates(self.xy);old=self.height
        lower=np.clip(wedge.floor(self.xy),0,old)
        mask=(forward>=0)&(abs(lateral)<=wedge.width_m/2)&(old>lower)
        # Keep the connected wedge up to the first free-surface intersection
        # along each lateral grid row for the supported +X penetration fixture.
        if abs(wedge.heading_rad)>1e-10:
            raise NotImplementedError('First fixture supports +X cutting only')
        for j in range(len(self.y)):
            columns=np.flatnonzero(forward[j]>=0)
            entered=False
            for i in columns:
                if mask[j,i]:entered=True
                elif entered:mask[j,i:]=False;break
        new=np.where(mask,lower,old)
        removed=self.mass-new*self.area*self.material.bulk_density_kg_m3*self.compaction
        removed=np.maximum(removed,0.)
        # Exact slab/voxel overlap; fractionally occupied cells are not rounded away.
        zlo=self.z[:,None,None]-self.dz/2;zhi=zlo+self.dz
        thickness=np.maximum(0,np.minimum(zhi,old)-np.maximum(zlo,new))
        added=thickness*self.area*self.material.bulk_density_kg_m3*self.compaction
        # Optional correction: new bank mass is stationary. Mix momentum rather
        # than assigning existing voxel velocity to all newly liberated mass.
        # Legacy behavior remains the default for exact baseline reproduction.
        if conserve_momentum:
            total_mass=self.fluid+added
            ratio=np.divide(self.fluid,total_mass,out=np.zeros_like(total_mass),where=total_mass>0)
            self.fluid_velocity*=ratio[...,None]
        self.mass-=removed;self.fluid+=added
        if not np.isclose(added.sum(),removed.sum(),rtol=1e-11,atol=1e-9):
            raise AssertionError('Activation voxel transfer lost mass')
        total=float(removed.sum());self.transfer_log.append(('bank_to_fluid',total))
        return total

    def withdraw_fluid(self,point,mass,radius):
        """Transfer from nearby voxels only; no mass creation or density changes."""
        if mass<=0 or not np.isfinite(mass) or radius<=0:raise ValueError('Positive finite transfer mass/radius required')
        iz,iy,ix,valid=self.indices(point)
        if not valid:return False
        span=np.ceil(np.array([radius/self.dz,radius/self.dy,radius/self.dx])+1).astype(int)
        bounds=[slice(max(0,int(i-n)),min(size,int(i+n+1))) for i,n,size in zip((iz,iy,ix),span,self.fluid.shape)]
        sub=self.fluid[tuple(bounds)];available=float(sub.sum())
        if available+1e-12<mass:return False
        if available<=0:return False
        self.last_transfer_velocity=(sub[...,None]*self.fluid_velocity[tuple(bounds)]).sum(axis=(0,1,2))/available
        fraction=min(1.,mass/available);sub*=1-fraction
        self.transfer_log.append(('fluid_to_particle',float(mass)))
        return True

    def deposit(self,point,mass,velocity=(0,0,0),radius=0.):
        if not np.isfinite(mass) or mass<=0 or radius<0:raise ValueError('Invalid deposit mass/radius')
        iz,iy,ix,valid=self.indices(point)
        if not valid:return False  # Caller owns the explicit boundary-exit transfer.
        # Reject conversion of a floating grain. Caller enforces dwell and zero
        # bucket membership; this check also guards accidental teleport deposits.
        if point[2]-radius>float(self.surface(np.asarray(point[:2])))+max(self.dx,self.dy)*.5:
            return False
        self.mass[iy,ix]+=mass
        velocity=np.asarray(velocity);self.deposited_momentum+=mass*velocity
        self.deposited_kinetic_energy+=.5*mass*float(velocity@velocity)
        self.transfer_log.append(('particle_to_bank',float(mass)));return True

    def advect_fluid(self,velocity,dt,wedge=None,*,transport=True,return_to_bank=True):
        """Positive donor-cell mass transport with open accounted boundaries.

        Velocity is a coarse-grained particle field. Unsupported fluid falls
        toward the bank. Fluid inertia/back-reaction is NOT modeled here.
        Diagnostic switches can disable mass transport or bank return separately;
        a zero-flux reservoir still holds mass and receives assigned velocity.
        """
        if dt<=0 or not np.isfinite(dt):raise ValueError('Positive finite timestep required')
        u=np.asarray(velocity,float)
        if u.shape!=self.fluid.shape+(3,) or not np.isfinite(u).all():raise ValueError('Invalid fluid velocity')
        # CFL subcycling: at most 0.4 cell travel per directional substep.
        sizes=np.array([self.dx,self.dy,self.dz]);n=max(1,int(np.ceil(np.max(abs(u)/sizes)*dt/.4)))
        if n>500:raise RuntimeError('Fluid transport CFL overflow')
        for _ in range(n if transport else 0):
            for comp,axis,spacing in [(0,2,self.dx),(1,1,self.dy),(2,0,self.dz)]:
                for sign in [-1,1]:
                    rate=np.maximum(sign*u[...,comp],0)*dt/n/spacing
                    sent=self.fluid*rate;self.fluid-=sent
                    shifted=np.roll(sent,sign,axis=axis)
                    boundary=[slice(None)]*3;boundary[axis]=0 if sign>0 else -1
                    self.exited_mass+=float(shifted[tuple(boundary)].sum());shifted[tuple(boundary)]=0
                    self.fluid+=shifted
        # Outside the active wedge, downward arrival at a surface becomes solid.
        zz,yy,xx=np.meshgrid(self.z,self.y,self.x,indexing='ij');points=np.stack([xx,yy,zz],-1)
        outside=np.ones(self.fluid.shape,bool) if wedge is None else ~wedge.contains(points+np.array([0,0,self.dz/2]))
        arrival=zz<=self.height[None,:,:]+self.dz
        deposit=np.where(outside&arrival,self.fluid,0.) if return_to_bank else np.zeros_like(self.fluid)
        self.deposited_momentum+=(deposit[...,None]*u).sum(axis=(0,1,2))
        self.deposited_kinetic_energy+=.5*float((deposit*np.sum(u*u,axis=-1)).sum())
        self.fluid-=deposit;self.mass+=deposit.sum(0)
        self.fluid_velocity[:]=u
        return float(deposit.sum())

    def _ledger(self):
        if not hasattr(self,'field_ledger'):
            vec=lambda:np.zeros(3)
            self.field_ledger=dict(gravity_impulse=vec(),support_impulse=vec(),exchange_impulse_on_field=vec(),
                exited_momentum=vec(),deposited_momentum=vec(),gravity_ke_J=0.,support_dissipation_J=0.,
                exchange_dissipation_J=0.,transport_ke_change_J=0.,exited_ke_J=0.,deposited_ke_J=0.,
                transport_potential_change_J=0.)
        return self.field_ledger

    def field_momentum(self):
        return (self.fluid[...,None]*self.fluid_velocity).sum((0,1,2))

    def field_kinetic_energy(self):
        return .5*float((self.fluid*np.sum(self.fluid_velocity**2,axis=-1)).sum())

    def exchange_momentum(self,links,particle_velocity,particle_mass,dt,relaxation_s):
        """Pairwise implicit drag between residual voxels and resolved particles.

        ``links`` [z,y,x] holds a particle index or -1. Each particle and its
        linked voxel set relax toward their common velocity with reduced mass;
        returned impulses act on particles and are equal/opposite to the field
        change, so linear momentum is conserved and the KE change is
        nonpositive. ``relaxation_s`` is a numerical coupling time, not a
        calibrated material property. Returns particle impulses [N,3] (N s).
        """
        pv=np.asarray(particle_velocity,float);pm=np.asarray(particle_mass,float);n=len(pv)
        if dt<=0 or relaxation_s<=0 or pv.shape!=(n,3) or pm.shape!=(n,) or np.any(pm<=0):
            raise ValueError('Invalid momentum-exchange input')
        links=np.asarray(links,int)
        if links.shape!=self.fluid.shape or links.max(initial=-1)>=n:raise ValueError('Invalid voxel links')
        impulse=np.zeros((n,3));sel=(links>=0)&(self.fluid>0)
        if not n or not sel.any():return impulse
        p=links[sel];mv=self.fluid[sel];uv=self.fluid_velocity[sel]
        M=np.bincount(p,mv,minlength=n);P=np.stack([np.bincount(p,mv*uv[:,k],minlength=n) for k in range(3)],-1)
        linked=M>0;U=np.zeros((n,3));U[linked]=P[linked]/M[linked,None]
        mu=np.where(linked,pm*M/np.where(linked,pm+M,1.),0.)
        a=1-np.exp(-dt/relaxation_s);J=a*mu[:,None]*(pv-U)
        ke0=self.field_kinetic_energy()+.5*float((pm*np.sum(pv*pv,1)).sum())
        uv=uv+J[p]/M[p,None];self.fluid_velocity[sel]=uv
        after=pv-J/pm[:,None]
        ke1=self.field_kinetic_energy()+.5*float((pm*np.sum(after*after,1)).sum())
        led=self._ledger();led['exchange_impulse_on_field']+=J.sum(0);led['exchange_dissipation_J']+=ke0-ke1
        return -J

    def advance_field(self,dt,wedge=None,*,transport=True,return_to_bank=True,gravity=9.81):
        """Conservative residual-field update: mass and momentum move together.

        Order: gravity impulse; frictional unilateral support on the resting
        bank (Coulomb, friction = internal friction angle, impulse recorded as
        a bank sink); donor-cell transport of mass and momentum with exits
        accumulated; legacy outside-wedge return with momentum/KE recorded.
        No pressure/stress, no direct bucket contact: the field reaches the
        tool only through particle exchange. Not a calibrated soil law.
        """
        if dt<=0 or not np.isfinite(dt):raise ValueError('Positive finite timestep required')
        led=self._ledger();m=self.fluid;u=self.fluid_velocity
        ke=self.field_kinetic_energy()
        u[...,2]-=gravity*dt*(m>0);led['gravity_impulse']+=np.array([0,0,-gravity*dt*m.sum()])
        ke1=self.field_kinetic_energy();led['gravity_ke_J']+=ke1-ke
        zz=self.z[:,None,None]
        supported=(m>0)&(zz-self.dz/2<=self.height[None,:,:]+1e-9)
        down=supported&(u[...,2]<0)
        dvn=np.where(down,-u[...,2],0.);u[...,2]+=dvn
        tangential=u[...,:2];speed=np.linalg.norm(tangential,axis=-1)
        cap=np.tan(np.deg2rad(self.material.internal_friction_deg))*dvn
        scale=np.where(down&(speed>0),np.maximum(speed-cap,0)/np.where(speed>0,speed,1),1.)
        before_t=tangential.copy();u[...,:2]*=scale[...,None]
        led['support_impulse']+=np.concatenate([(m[...,None]*(u[...,:2]-before_t)).sum((0,1,2)),[float((m*dvn).sum())]])
        ke2=self.field_kinetic_energy();led['support_dissipation_J']+=ke1-ke2
        pe0=gravity*float((m*zz).sum())
        P=m[...,None]*u
        sizes=np.array([self.dx,self.dy,self.dz])
        n=max(1,int(np.ceil(np.max(abs(u)/sizes,initial=0)*dt/.4)))
        if n>500:raise RuntimeError('Fluid transport CFL overflow')
        for _ in range(n if transport else 0):
            for comp,axis,spacing in [(0,2,self.dx),(1,1,self.dy),(2,0,self.dz)]:
                for sign in [-1,1]:
                    rate=np.maximum(sign*u[...,comp],0)*dt/n/spacing
                    sent=m*rate;sentP=P*rate[...,None];m-=sent;P-=sentP
                    shifted=np.roll(sent,sign,axis=axis);shiftedP=np.roll(sentP,sign,axis=axis)
                    edge=[slice(None)]*3;edge[axis]=0 if sign>0 else -1;edge=tuple(edge)
                    out=shifted[edge];outP=shiftedP[edge]
                    self.exited_mass+=float(out.sum());led['exited_momentum']+=outP.sum((0,1))
                    led['exited_ke_J']+=.5*float((np.sum(outP*outP,-1)/np.where(out>0,out,1)).sum())
                    shifted[edge]=0;shiftedP[edge]=0;m+=shifted;P+=shiftedP
            u[:]=np.divide(P,m[...,None],out=np.zeros_like(P),where=m[...,None]>1e-15)
        led['transport_potential_change_J']+=gravity*float((m*zz).sum())-pe0
        led['transport_ke_change_J']+=self.field_kinetic_energy()-ke2
        u[m<=1e-15]=0
        zz3,yy,xx=np.meshgrid(self.z,self.y,self.x,indexing='ij');points=np.stack([xx,yy,zz3],-1)
        outside=np.ones(m.shape,bool) if wedge is None else ~wedge.contains(points+np.array([0,0,self.dz/2]))
        deposit=np.where(outside&(zz3<=self.height[None,:,:]+self.dz),m,0.) if return_to_bank else np.zeros_like(m)
        dp=(deposit[...,None]*u).sum((0,1,2));dke=.5*float((deposit*np.sum(u*u,-1)).sum())
        led['deposited_momentum']+=dp;led['deposited_ke_J']+=dke
        self.deposited_momentum+=dp;self.deposited_kinetic_energy+=dke
        m-=deposit;self.mass+=deposit.sum(0);u[m<=1e-15]=0
        return float(deposit.sum())

    def relax_surface(self,iterations=10):
        """Local repose cellular rule; conservative mass transfers, no particles.

        Diagnostic dry/cohesionless slope closure, not an elastoplastic stress
        solver. Pair updates include local compaction without changing mass.
        """
        limit=np.tan(np.deg2rad(self.material.internal_friction_deg))
        for _ in range(iterations):
            changed=False
            for axis,spacing in [(0,self.dy),(1,self.dx)]:
                for phase in [0,1]:
                    aa=[slice(None)]*2;bb=[slice(None)]*2
                    aa[axis]=slice(phase,-1,2);bb[axis]=slice(phase+1,None,2)
                    a,b=tuple(aa),tuple(bb);ha,hb=self.height[a],self.height[b]
                    excess=np.maximum(abs(ha-hb)-limit*spacing,0)
                    ca=self.compaction[a]*self.material.bulk_density_kg_m3*self.area
                    cb=self.compaction[b]*self.material.bulk_density_kg_m3*self.area
                    transfer=excess/(1/ca+1/cb)*np.sign(ha-hb)
                    transfer=np.minimum(np.maximum(transfer,-self.mass[b]),self.mass[a])
                    if np.any(abs(transfer)>1e-10):changed=True
                    self.mass[a]-=transfer;self.mass[b]+=transfer
            if not changed:break

    def accounting(self,particle_mass,inside_bucket,spilled=None):
        mass=np.asarray(particle_mass,float);inside=np.asarray(inside_bucket,bool)
        spilled=np.zeros(len(mass),bool) if spilled is None else np.asarray(spilled,bool)&~inside
        ledger={'resting_continuum_mass_kg':float(self.mass.sum()),'active_particle_mass_kg':float(mass[~inside&~spilled].sum()),
            'fluidized_mass_kg':float(self.fluid.sum()),'bucket_retained_mass_kg':float(mass[inside].sum()),
            'spilled_exited_mass_kg':float(mass[spilled].sum()+self.exited_mass)}
        residual=self.initial_mass-sum(ledger.values())
        if not all(np.isfinite(v) and v>=-1e-10 for v in ledger.values()) or abs(residual)>max(1e-8,self.initial_mass*1e-12):
            raise AssertionError(f'Multiscale mass invariant failed: {residual}')
        return {'initial_pile_mass_kg':self.initial_mass,**ledger,'mass_residual_kg':float(residual)}


def make_continuum_pile(cell=.15,material=None):
    x=np.arange(-2,6+cell*.1,cell);y=np.arange(-3,3+cell*.1,cell)
    X,Y=np.meshgrid(x,y);slope=np.tan(np.deg2rad(27))
    height=np.maximum(0,np.minimum.reduce([np.full_like(X,.75),(X-.8)*slope,(5.-X)*slope,(2.3-abs(Y))*slope]))
    return ContinuumBank(x,y,cell,3.,height,material or BankMaterial())
