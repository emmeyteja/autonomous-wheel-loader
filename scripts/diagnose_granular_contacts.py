"""Run small matched native contact fixtures without modifying scoop physics."""
import argparse,json
from pathlib import Path
import numpy as np
from wheel_loader.environment.simulation.granular_contact_diagnostics import simulate,summarize_transitions


def birth_comparison(root,path):
    from wheel_loader.environment.simulation.multiscale_terrain import run
    # Native scene mutations are not shared: run sequentially for reproduction.
    root.mkdir(parents=True,exist_ok=True);results={}
    for name,safe in [('original',False),('guarded',True),('guarded_repeat',True)]:
        out=root/name
        if not (out/'result.json').exists():
            run(out,diagnostics=dict(conservative_field=True,birth_collision_probe=True,collision_safe_births=safe,path=str(path)))
        r=json.loads((out/'result.json').read_text());sample=json.loads((out/'transition_samples.json').read_text())
        results[name]=dict(**summarize_transitions(out),bucket_kg=r['final_bucket_mass_kg'],max_mass_error_kg=r['max_mass_residual_kg'],
            peak_reaction_N=r['peak_resolved_reaction_N'],birth_guard=r.get('birth_contact_guard'),
            max_particle_speed_m_s=max(v['particle_speed_quantiles_m_s'][-1] for v in sample),solver_warnings=r['solver_warning_counts'])
    a=np.load(root/'guarded/motion.npz');b=np.load(root/'guarded_repeat/motion.npz')
    original=np.load(root/'original/motion.npz')
    result=dict(cases=results,guarded_repeat_bitwise=all(np.array_equal(a[k],b[k],equal_nan=True) for k in a.files),
        tool_positions_identical=np.array_equal(a['qpos'][:,:2],original['qpos'][:,:2]),
        tool_velocities_identical=np.array_equal(a['qvel'][:,:2],original['qvel'][:,:2]),physical_validation=False)
    (root/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def cat_check(root):
    from wheel_loader.environment.simulation.multiscale_terrain import run
    out=root/'cat_guarded'
    if not (out/'result.json').exists():
        run(out,duration=40,diagnostics=dict(conservative_field=True,birth_collision_probe=True,collision_safe_births=True,
            cat_controller=dict(mode='feedback',settings=dict(boom_threshold=.5,boom_gain=1.,curl_threshold=.4,curl_gain=4.))))
    r=json.loads((out/'result.json').read_text());samples=json.loads((out/'transition_samples.json').read_text())
    return dict(**summarize_transitions(out),final_bucket_kg=r['final_bucket_mass_kg'],max_bucket_kg=r['max_bucket_mass_kg'],
        duration_s=r['duration_s'],mouth_entries=r['mouth_entry_events'],max_mass_error_kg=r['max_mass_residual_kg'],
        peak_partial_reaction_N=r['peak_resolved_reaction_N'],max_particle_speed_m_s=max(v['particle_speed_quantiles_m_s'][-1] for v in samples),
        peak_closure_m=r['cat_scoop']['peak_equality_residual_m'],min_ground_gap_m=r['cat_scoop']['min_ground_clearance_m'],
        birth_guard=r['birth_contact_guard'],solver_warnings=r['solver_warning_counts'],
        interpretation='Feedback trajectory changes with reaction; not the imposed-path causal comparison. Loaded mechanics gates remain failed.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=Path('outputs/granular_contacts'))
    p.add_argument('--transitions',type=Path,action='append',default=[]);p.add_argument('--no-bucket',action='store_true')
    p.add_argument('--cat-check',action='store_true');p.add_argument('--activation-path',type=Path);p.add_argument('--birth-output',type=Path,default=Path('outputs/granular_birth_comparison'))
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);results={};repeat={}
    kinds=['ground','pair','bed']+([] if a.no_bucket else ['bucket'])
    for kind in kinds:
        for dt in [.002,.001,.0005]:
            for rep in range(3):
                name=f'{kind}_{round(dt*1e6)}us_r{rep}';out=a.output/name
                result=json.loads((out/'result.json').read_text()) if (out/'result.json').exists() else simulate(kind,out,dt=dt,duration=6. if kind=='bed' else 2.)
                results[name]=result
            paths=[a.output/f'{kind}_{round(dt*1e6)}us_r{rep}'/'motion.npz' for rep in range(3)]
            arrays=[np.load(x) for x in paths]
            repeat[f'{kind}_{round(dt*1e6)}us']=all(all(np.array_equal(arrays[0][k],v[k]) for k in arrays[0].files) for v in arrays[1:])
    transition_results={f'input_{i}':summarize_transitions(path) for i,path in enumerate(a.transitions)}
    summary=dict(cases=results,repeatability=repeat,transition_inputs=transition_results,physical_validation=False)
    if a.activation_path:summary['birth_comparison']=birth_comparison(a.birth_output,a.activation_path)
    if a.cat_check:summary['cat_check']=cat_check(a.birth_output)
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(11,7))
    for kind,ax in zip(kinds,axes.flat):
        for dt in [.002,.001,.0005]:
            name=f'{kind}_{round(dt*1e6)}us_r0';d=np.load(a.output/name/'motion.npz')['rows']
            ax.plot(d[:,0],d[:,3]-d[0,3],label=f'{dt*1000:g} ms')
        ax.set(title=kind,xlabel='Time / s',ylabel='Mechanical energy change / J');ax.legend();ax.grid(alpha=.2)
    fig.suptitle('Isolated contact diagnostics — no continuum conversion or moving bucket');fig.tight_layout();fig.savefig(a.output/'comparison.png',dpi=150)
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
