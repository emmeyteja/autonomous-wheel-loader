import numpy as np
import pytest
from wheel_loader.terrain.dump_vessel import DumpVessel


def test_delivery_requires_whole_particle_inside_and_settled():
    v = DumpVessel()
    p = np.array([[4.8,-2.,1.70],[4.8,0,1.70],[4.8,2.,1.70],
                  [3.46,0,1.70],[4.8,0,2.80],[0,0,.04],[0,0,3.]])
    velocity = np.zeros_like(p); velocity[1,0] = .2
    inside_bucket = np.array([False,False,False,False,False,False,True])
    r = v.account(p,velocity,np.arange(1.,8.),.04,inside_bucket)
    assert r['delivered_kg'] == 4.
    assert r['zone_mass_kg'] == [1.,0.,3.]
    assert r['bucket_kg'] == 7.
    assert r['spilled_kg'] == 6.
    assert r['in_transit_kg'] == 11.
    assert r['residual_kg'] == 0.


def test_delivery_is_not_cumulative_when_material_leaves():
    v = DumpVessel()
    r = v.account(np.array([[4.8,0,1.70]]),np.zeros((1,3)),np.array([2.]),.04,np.array([False]))
    assert r['delivered_kg'] == 2.
    r = v.account(np.array([[0.,0,.04]]),np.zeros((1,3)),np.array([2.]),.04,np.array([False]))
    assert r['delivered_kg'] == 0.
    assert r['spilled_kg'] == 2.


@pytest.mark.parametrize('kwargs',[dict(length_m=-1),dict(rim_z=1),dict(zones=0),dict(width_m=float('nan'))])
def test_invalid_geometry_rejected(kwargs):
    with pytest.raises(ValueError):DumpVessel(**kwargs)
