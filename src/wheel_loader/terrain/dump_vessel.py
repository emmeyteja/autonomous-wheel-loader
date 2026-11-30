"""Stationary receiver geometry and exclusive resolved-material accounting (SI)."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class DumpVessel:
    # CAT 725 AEXQ3698: length inside and load-over height. Inside width and
    # floor elevation are explicit rectangular-shell estimates, not OEM CAD.
    center_x: float = 4.8
    center_y: float = 0.
    length_m: float = 5.363
    width_m: float = 2.70
    floor_z: float = 1.65
    rim_z: float = 2.783
    zones: int = 3

    def __post_init__(self):
        if not np.isfinite([self.center_x, self.center_y, self.length_m,
                            self.width_m, self.floor_z, self.rim_z]).all():
            raise ValueError('Finite receiver dimensions required')
        if min(self.length_m, self.width_m) <= 0 or not 0 < self.floor_z < self.rim_z:
            raise ValueError('Invalid receiver dimensions')
        if not isinstance(self.zones, int) or self.zones < 1:
            raise ValueError('Positive integer zone count required')

    def contains(self, xyz, radius):
        p = np.asarray(xyz)
        return ((abs(p[:, 0]-self.center_x)+radius < self.width_m/2)
                & (abs(p[:, 1]-self.center_y)+radius < self.length_m/2)
                & (p[:, 2]-radius >= self.floor_z-0.005)
                & (p[:, 2]+radius < self.rim_z))

    def account(self, xyz, velocity, mass, radius, in_bucket):
        """Delivery requires containment AND speed <0.1 m/s; no culling."""
        mass = np.asarray(mass)
        inside = self.contains(xyz, radius)
        delivered = inside & (np.linalg.norm(velocity, axis=1) < .1) & ~in_bucket
        bucket = np.asarray(in_bucket, bool) & ~delivered
        spilled = (np.asarray(xyz)[:, 2] < radius+.03) & ~bucket & ~delivered
        transit = ~(delivered | bucket | spilled)
        zone = np.clip(((np.asarray(xyz)[:, 1]-self.center_y+self.length_m/2)
                        /self.length_m*self.zones).astype(int), 0, self.zones-1)
        result = {name: float(mass[mask].sum()) for name, mask in
                  [('bucket_kg', bucket), ('delivered_kg', delivered),
                   ('spilled_kg', spilled), ('in_transit_kg', transit)]}
        result['residual_kg'] = float(mass.sum()-sum(result.values()))
        result['zone_mass_kg'] = [float(mass[delivered & (zone == i)].sum())
                                  for i in range(self.zones)]
        return result
