"""Local CAD integration checks; source assets are deliberately not distributed."""
import numpy as np
import pytest
mujoco=pytest.importorskip('mujoco')
from wheel_loader.environment.simulation.cat_prototype.paths import ASSET_ROOT
pytestmark=pytest.mark.skipif(not (ASSET_ROOT/'vehicle_model.xml').exists(),reason='Local-only CAT assets not installed')


def test_attaching_terrain_preserves_vehicle_mass_linkage_and_actuator_limits():
    from wheel_loader.environment.simulation.multiscale_terrain import build_scene,create_bank
    from wheel_loader.environment.simulation.cat_prototype.force_scoop import attach_vehicle
    original=mujoco.MjModel.from_xml_path(str(ASSET_ROOT/'vehicle_model.xml'))
    bank=create_bank(.2);_,root,tool=build_scene(bank,'bucket',.08,2,.002)
    model,_,_=attach_vehicle(root,tool)
    for n in ['rear','front','boom','bucket','rocker','link','liftL_rod','curlL_rod']:
        i=original.body(n).id;j=model.body(n).id
        for prop in ['body_mass','body_inertia','body_ipos','body_pos']:
            np.testing.assert_array_equal(getattr(original,prop)[i],getattr(model,prop)[j])
    np.testing.assert_array_equal(model.geom('active_geom_0').friction,[.5,.001,.001])
    assert original.neq==model.neq
    np.testing.assert_array_equal(original.actuator_ctrlrange,model.actuator_ctrlrange)
    np.testing.assert_array_equal(original.mesh_vert,model.mesh_vert)
    np.testing.assert_array_equal(original.eq_data,model.eq_data)


def test_combined_scene_collision_filters_keep_bank_off_bucket_and_floor_off_grains():
    from wheel_loader.environment.simulation.multiscale_terrain import build_scene,create_bank
    from wheel_loader.environment.simulation.cat_prototype.force_scoop import attach_vehicle
    _,root,tool=build_scene(create_bank(.2),'bucket',.08,1,.002);m,_,_=attach_vehicle(root,tool)
    floor=m.geom('floor').id;bank=m.geom('resting_bank').id;bucket=m.geom('bucket_convex_0').id
    def compatible(a_type,a_aff,b_type,b_aff):return bool((a_type&b_aff)or(b_type&a_aff))
    assert not compatible(m.geom_contype[bank],m.geom_conaffinity[bank],m.geom_contype[bucket],m.geom_conaffinity[bucket])
    assert not compatible(m.geom_contype[floor],m.geom_conaffinity[floor],4,15)
    assert compatible(m.geom_contype[bank],m.geom_conaffinity[bank],4,15)
    assert compatible(m.geom_contype[bucket],m.geom_conaffinity[bucket],4,15)


def test_wall_budget_saves_partial_probe_without_claiming_completion(tmp_path,monkeypatch):
    import wheel_loader.environment.simulation.multiscale_terrain as terrain
    clock=iter([10.,12.,13.])
    with monkeypatch.context() as patch:
        patch.setattr(terrain.time,'monotonic',lambda:next(clock,13.))
        r=terrain.run(tmp_path/'partial',cell=.2,capacity=1,duration=.02,
            diagnostics=dict(conservative_field=True,run_wall_limit_s=1.,
                cat_controller=dict(mode='straight',penetration_only=True)))
    assert r['run_status']['status']=='incomplete'
    assert not r['cat_scoop']['complete']
    assert (tmp_path/'partial/result.json').exists()
    with np.load(tmp_path/'partial/motion.npz') as a:
        assert len(a['qpos'])==1
        assert a['rows'][-1,0]==r['duration_s']
