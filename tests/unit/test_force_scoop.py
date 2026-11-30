import numpy as np
import pytest
from wheel_loader.control.force_scoop import ForceScoop,ScoopSettings


def observation(**changes):
    return dict(force_N=70000.,edge_x=1.,depth=0.,contact=True,clear=False,measured=[-.16,-.39],rear_x=0.,**changes)


def test_paper_admittance_ramp_and_cat_sign():
    c=ForceScoop('feedback',[-.16,-.39],[.08,-.52])
    speed,goal,rates=c.step(0.,.01,**observation())
    np.testing.assert_allclose(rates,[.016,-.05])
    assert goal[0]>-.16 and goal[1]<-.39 and speed>0


def test_threshold_below_trigger_does_not_lift_or_curl():
    c=ForceScoop('feedback',[-.16,-.39],[.08,-.52],ScoopSettings(boom_threshold=.6,curl_threshold=.6))
    _,goal,rates=c.step(0.,.01,**observation())
    np.testing.assert_array_equal(rates,[0.,0.]);np.testing.assert_array_equal(goal,[-.16,-.39])


def test_zero_and_negative_forces_do_not_reverse_response():
    for force in [0.,-100.]:
        c=ForceScoop('feedback',[-.16,-.39],[.08,-.52])
        o=observation();o['force_N']=force
        assert np.array_equal(c.step(0.,.01,**o)[2],[0.,0.])


def test_same_force_history_is_deterministic_and_targets_bounded():
    controllers=[ForceScoop('feedback',[-.16,-.39],[.08,-.52]) for _ in range(2)]
    result=[]
    for c in controllers:
        targets=[]
        for k in range(500):
            o=observation();o['force_N']=1e9
            targets.append(c.step(k*.01,.01,**o)[1])
        result.append(np.asarray(targets))
    np.testing.assert_array_equal(*result)
    assert result[0][:,0].max()<=.08 and result[0][:,1].min()>=-.52


def test_straight_and_scripted_differ_only_after_script_depth():
    for mode in ['straight','scripted']:
        c=ForceScoop(mode,[-.16,-.39],[.08,-.52])
        assert np.array_equal(c.step(0.,.01,**observation())[2],[0.,0.])
        o=observation();o['depth']=.3
        rates=c.step(.01,.01,**o)[2]
        assert (rates[0]>0)==(mode=='scripted')


def test_phase_progress_requires_measured_clearance_and_reverse_distance():
    c=ForceScoop('feedback',[-.16,-.39],[.08,-.52])
    c.step(0.,.01,**observation())
    o=observation();o.update(depth=1.2,measured=[.08,-.52])
    c.step(.01,.01,**o);assert c.phase=='breakout'
    o['clear']=True
    c.step(.02,.01,**o);assert c.phase=='settle'
    c.step(.53,.01,**o);assert c.phase=='reverse'
    o['rear_x']=-1.1
    c.step(.54,.01,**o);assert c.phase=='hold'
    c.step(1.55,.01,**o);assert c.phase=='done' and c.failure is None


def test_unreachable_approach_reports_failure():
    c=ForceScoop('feedback',[-.16,-.39],[.08,-.52]);o=observation();o['contact']=False
    c.step(10.01,.01,**o)
    assert c.failure=='approach timeout'


@pytest.mark.parametrize('kwargs',[dict(force_scale_N=0),dict(smoothing_s=-1),dict(curl_gain=-1),dict(boom_threshold=float('nan'))])
def test_invalid_scales_rejected(kwargs):
    with pytest.raises(ValueError):ScoopSettings(**kwargs)
