"""Run/analyze the small multiscale prototype suite. Never a force-accuracy claim."""
import argparse,json,subprocess,sys
from pathlib import Path
import numpy as np

CASES=[('static_v2','static',.1,.08,0),('blade_v2','blade',.1,.08,384),
    ('capacity_zero_v2','blade',.1,.08,0),('bucket_grid_coarse_v2','bucket',.15,.12,384),
    ('bucket_particles_coarse_v2','bucket',.1,.12,384),
    *[(f'bucket_v2_repeat_{i}','bucket',.1,.08,384) for i in (1,2,3)]]


def main():
    import mujoco
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,default=Path('outputs/multiscale_terrain'));p.add_argument('--run',action='store_true');a=p.parse_args()
    if a.run:
        for name,kind,cell,diameter,capacity in CASES:
            subprocess.run([sys.executable,'-m','wheel_loader.environment.simulation.multiscale_terrain','--case',kind,
                '--cell',str(cell),'--diameter',str(diameter),'--capacity',str(capacity),'--duration','5','--output',str(a.root/name)],check=True)
    results={name:json.loads((a.root/name/'result.json').read_text()) for name,*_ in CASES}
    with np.load(a.root/'bucket_v2_repeat_1/motion.npz') as data:baseline={k:data[k] for k in data.files}
    repeats=[]
    for i in (2,3):
        with np.load(a.root/f'bucket_v2_repeat_{i}/motion.npz') as data:
            repeats.append({'run':i,'max_qpos_difference':float(np.max(abs(data['qpos']-baseline['qpos']))),
                'max_qvel_difference':float(np.max(abs(data['qvel']-baseline['qvel']))),
                'max_height_difference_m':float(np.max(abs(data['height']-baseline['height']))),
                'max_fluid_column_mass_difference_kg':float(np.max(abs(data['fluid_column_mass']-baseline['fluid_column_mass'])))})
    # Check that this is the same physical bucket and actuator law across resolution cases.
    models=[mujoco.MjModel.from_binary_path(str(a.root/name/'compiled_model.mjb')) for name in ('bucket_grid_coarse_v2','bucket_particles_coarse_v2','bucket_v2_repeat_1')]
    for model in models[1:]:
        b0=models[0].body('bucket').id;b=model.body('bucket').id
        for prop in ['body_mass','body_inertia','body_ipos']:
            assert np.array_equal(getattr(models[0],prop)[b0],getattr(model,prop)[b])
        for prop in ['actuator_gainprm','actuator_biasprm','actuator_forcerange','mesh_vert','mesh_face']:
            assert np.array_equal(getattr(models[0],prop),getattr(model,prop)),prop
    comparison=[];fig,axes=plt.subplots(2,2,figsize=(11,7))
    for name,_,cell,diameter,_ in [CASES[3],CASES[4],CASES[5]]:
        result=results[name]
        with np.load(a.root/name/'motion.npz') as data:record={k:data[k] for k in data.files}
        model=mujoco.MjModel.from_binary_path(str(a.root/name/'compiled_model.mjb'))
        bodies=np.array([i for i in range(model.nbody) if (mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,i) or '').startswith('active_')])
        v=model.jnt_dofadr[model.body_jntadr[bodies]];linear=record['qvel'][:,v[:,None]+np.arange(3)];live=record['active']
        weights=live*model.body_mass[bodies][None,:];denom=max(float(weights.sum()),1e-12)
        flow_up=float((weights*(linear[:,:,2]>.02)).sum()/denom)
        flow_forward=float((weights*(linear[:,:,0]>.02)).sum()/denom)
        label=f'dx={cell:.2f}, d={diameter:.2f}'
        rows=record['rows'];axes[0,0].plot(rows[:,0],-rows[:,4]/1000,label=label)
        axes[0,1].plot(rows[:,0],rows[:,15],label=label)
        axes[1,0].plot(rows[:,0],rows[:,13],label=label)
        change=record['height'][-1]-record['initial_height']
        comparison.append({'name':name,'cell_m':cell,'particle_diameter_m':diameter,'initial_mass_kg':result['final_accounting']['initial_pile_mass_kg'],
            'peak_partial_reaction_N':result['peak_resolved_reaction_N'],'bucket_mass_at_end_kg':result['final_bucket_mass_kg'],
            'minimum_hold_bucket_mass_kg':result['minimum_bucket_mass_during_final_half_second_kg'],
            'active_particle_mass_time_fraction_with_upward_velocity_over_20mm_s':flow_up,
            'active_particle_mass_time_fraction_with_forward_velocity_over_20mm_s':flow_forward,
            'final_nonresting_mass_kg':result['final_accounting']['initial_pile_mass_kg']-result['final_accounting']['resting_continuum_mass_kg'],
            'height_change_l1_m3':float(np.abs(change).sum()*cell*cell),'wall_s':result['wall_s'],
            'final_fluid_fraction_of_nonresting_mass':result['final_fluid_fraction_of_nonresting_mass']})
    centre=np.argmin(abs(baseline['y']));axes[1,1].plot(baseline['x'],baseline['initial_height'][centre],label='Initial bank')
    axes[1,1].plot(baseline['x'],baseline['height'][-1,centre],label='Final bank')
    for ax,title,ylabel in zip(axes.flat,['Partial contact force — not total cutting force','Physical particle occupancy — no breakout','Active particles only','Centre-line resting surface'],['Opposing X force / kN','Bucket mass / kg','Live particle count','Height / m']):
        ax.set(title=title,ylabel=ylabel,xlabel='Time / s' if ax is not axes[1,1] else 'World X / m');ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Multiscale prototype: force physics incomplete, resolution not converged');fig.tight_layout();fig.savefig(a.root/'comparison.png',dpi=160);plt.close(fig)
    outcome={'comparison_type':'Uncalibrated numerical prototype; not sim-to-real or accuracy validation','repeatability':repeats,
        'static_height_change_max_m':results['static_v2']['resting_height_change_max_m'],
        'capacity_zero_mass_residual_kg':results['capacity_zero_v2']['max_mass_residual_kg'],
        'resolution_cases':comparison,'all_case_mass_residual_max_kg':max(r['max_mass_residual_kg'] for r in results.values()),
        'status':{'static_storage_and_mass_exchange':'pass','native_active_contact':'demonstrated','verified_mouth_crossing':'demonstrated in fine case',
            'repeatability':'pass' if all(r['max_qpos_difference']==0 for r in repeats) else 'fail',
            'full_reaction_force':'incomplete; fluid inertia and aggregate strength constraints missing','resolution_convergence':'fail','full_vehicle_scoop':'not attempted'}}
    (a.root/'comparison.json').write_text(json.dumps(outcome,indent=2)+'\n');print(json.dumps(outcome,indent=2))

if __name__=='__main__':main()
