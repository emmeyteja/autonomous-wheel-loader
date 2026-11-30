"""Opt-in native collision gate for continuum-to-particle placement.

Vertical height clearance is insufficient near sloped heightfield triangles.
Reject penetrating placements without withdrawing continuum mass or projecting
particles upwards. Model masks are restored even if the native query fails.
"""
import mujoco


class BirthContactGuard:
    def __init__(self,model):
        self.m=model;self.scratch=mujoco.MjData(model)
        self.attempts=0;self.rejected=0;self.max_rejected_overlap_m=0.

    def allows(self,data,body,geom,qadr,point,affinity):
        m=self.m;d=self.scratch
        saved=(int(m.geom_contype[geom]),int(m.geom_conaffinity[geom]),int(m.body_contype[body]),int(m.body_conaffinity[body]))
        d.qpos[:]=data.qpos;d.qpos[qadr:qadr+7]=[*point,1,0,0,0]
        self.attempts+=1
        try:
            m.geom_contype[geom]=4;m.geom_conaffinity[geom]=affinity
            m.body_contype[body]=4;m.body_conaffinity[body]=affinity
            # Position/collision only; no force solve, integration or mutation
            # of the live data, impulses, velocities or warm-start arrays.
            mujoco.mj_fwdPosition(m,d)
            overlap=max((max(0.,-float(c.dist)) for c in d.contact if geom in (int(c.geom1),int(c.geom2))),default=0.)
        finally:
            m.geom_contype[geom],m.geom_conaffinity[geom],m.body_contype[body],m.body_conaffinity[body]=saved
        if overlap>1e-9:
            self.rejected+=1;self.max_rejected_overlap_m=max(self.max_rejected_overlap_m,overlap)
            return False
        return True

    def summary(self):
        return dict(attempts=self.attempts,rejected=self.rejected,max_rejected_overlap_m=self.max_rejected_overlap_m,
                    policy='Reject penetrating native contacts; retain mass in residual field; no particle relocation')
