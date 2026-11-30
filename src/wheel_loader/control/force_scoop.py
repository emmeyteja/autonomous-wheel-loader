"""Small deterministic scoop experiment; SI targets, no simulator imports.

Aoshima 2024 eqs 10–11 inspire the force-to-cylinder-speed law. Force scale,
velocities and distances below are exploratory CAT settings, not manufacturer
specifications. Curl is negative slider motion on this existing mechanism.
"""
from collections import deque
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class ScoopSettings:
    approach_speed_m_s: float = .25
    penetration_speed_m_s: float = .25
    penetration_m: float = 1.2
    script_curl_start_m: float = .25
    reverse_m: float = 1.
    reverse_speed_m_s: float = .30
    lift_speed_m_s: float = .04
    curl_speed_m_s: float = .05
    force_scale_N: float = 140000.
    boom_threshold: float = .1
    boom_gain: float = 1.
    curl_threshold: float = .1
    curl_gain: float = 2.5
    max_dig_s: float = 15.
    max_breakout_s: float = 8.
    smoothing_s: float = .1

    def __post_init__(self):
        values=list(vars(self).values())
        if not all(math.isfinite(x) for x in values):raise ValueError('Finite scoop settings required')
        if min(self.force_scale_N,self.lift_speed_m_s,self.curl_speed_m_s,self.penetration_m,self.reverse_m,self.max_dig_s,self.max_breakout_s,self.smoothing_s,self.approach_speed_m_s,self.penetration_speed_m_s,self.reverse_speed_m_s)<=0:raise ValueError('Positive scoop scales required')
        if min(self.boom_threshold,self.curl_threshold,self.boom_gain,self.curl_gain,self.script_curl_start_m)<0:raise ValueError('Nonnegative thresholds/gains required')


class ForceScoop:
    def __init__(self, mode, attack, carry, settings=None):
        if mode not in {'straight','scripted','feedback'}:raise ValueError('Unknown scoop mode')
        self.mode,self.cfg=mode,settings or ScoopSettings()
        self.attack=np.asarray(attack,float);self.carry=np.asarray(carry,float)
        if self.attack.shape!=(2,) or self.carry.shape!=(2,) or not np.isfinite([self.attack,self.carry]).all():raise ValueError('Two finite cylinder targets required')
        if not (self.carry[0]>self.attack[0] and self.carry[1]<self.attack[1]):raise ValueError('CAT lift extends and curl retracts')
        self.goal=self.attack.copy();self.phase='approach';self.entered=0.
        self.entry_x=None;self.reverse_x=None;self.events=[];self.history=deque();self.velocity_history=deque()
        self.filtered_force=0.;self.max_depth=0.;self.last_time=None;self.failure=None

    def transition(self, phase,t,reason):
        self.events.append(dict(time_s=t,from_phase=self.phase,to_phase=phase,reason=reason))
        self.phase=phase;self.entered=t

    def step(self,t,dt,*,force_N,edge_x,depth,contact,clear,measured,rear_x):
        if not 0<dt<=.02 or not np.isfinite([t,dt,force_N,edge_x,depth,*measured,rear_x]).all():raise ValueError('Invalid scoop observation')
        if self.last_time is not None and t<=self.last_time:raise ValueError('Strictly increasing controller time required')
        self.last_time=t;c=self.cfg
        self.history.append((t,max(0.,force_N)))
        while self.history and self.history[0][0]<t-c.smoothing_s+1e-9:self.history.popleft()
        self.filtered_force=sum(x[1] for x in self.history)/len(self.history)
        age=t-self.entered
        if self.phase=='approach':
            if contact:
                self.entry_x=edge_x;self.transition('dig',t,'cutting edge reaches original pile')
            elif t>10:
                self.failure='approach timeout';self.transition('hold',t,self.failure)
        if self.phase=='dig':
            self.max_depth=max(self.max_depth,depth)
            reason=None
            if depth>=c.penetration_m:reason='penetration bound'
            elif measured[1]<=self.carry[1]+.008:reason='measured curl end'
            elif clear and self.max_depth>.1:reason='measured breakout'
            elif t-self.entered>=c.max_dig_s:reason='dig duration bound'
            if reason:self.transition('breakout',t,reason)
        elif self.phase=='breakout':
            if clear and measured[1]<=self.carry[1]+.012:self.transition('settle',t,'clear of original bank and curled')
            elif age>=c.max_breakout_s:
                self.failure='breakout timeout';self.transition('settle',t,self.failure)
        elif self.phase=='settle' and age>=.5:
            self.reverse_x=rear_x;self.transition('reverse',t,'settling interval elapsed')
        elif self.phase=='reverse':
            if self.reverse_x-rear_x>=c.reverse_m:self.transition('hold',t,'measured reverse distance')
            elif age>10:
                self.failure='reverse timeout';self.transition('hold',t,self.failure)
        elif self.phase=='hold' and age>=1.:self.transition('done',t,'payload hold elapsed')
        speed=lift=curl=0.
        if self.phase=='approach':speed=c.approach_speed_m_s
        elif self.phase=='dig':
            speed=c.penetration_speed_m_s
            if self.mode=='feedback':
                f=self.filtered_force/c.force_scale_N
                lift=np.clip(c.boom_gain*(f-c.boom_threshold),0,1)*c.lift_speed_m_s
                curl=-np.clip(c.curl_gain*(f-c.curl_threshold),0,1)*c.curl_speed_m_s
            elif self.mode=='scripted' and depth>=c.script_curl_start_m:
                lift=.6*c.lift_speed_m_s;curl=-c.curl_speed_m_s
        elif self.phase=='breakout':lift=c.lift_speed_m_s;curl=-c.curl_speed_m_s
        elif self.phase=='reverse':speed=-c.reverse_speed_m_s;lift=.6*c.lift_speed_m_s;curl=-.6*c.curl_speed_m_s
        # Same boxcar smoothing for cylinder and travel velocity targets.
        self.velocity_history.append((t,np.array([speed,lift,curl])))
        while self.velocity_history and self.velocity_history[0][0]<t-c.smoothing_s+1e-9:self.velocity_history.popleft()
        velocity=np.mean([x[1] for x in self.velocity_history],axis=0)
        if self.phase in {'hold','done'}:velocity[:]=0
        self.goal=np.clip(self.goal+velocity[1:]*dt,np.minimum(self.attack,self.carry),np.maximum(self.attack,self.carry))
        return float(velocity[0]),self.goal.copy(),velocity[1:].copy()
