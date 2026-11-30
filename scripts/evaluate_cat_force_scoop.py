"""Small physical-actuator controller comparison on the existing terrain backend."""
import argparse,contextlib,json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

CASES=[('straight','straight',{}),('scripted','scripted',{}),
       ('feedback_a1','feedback',{}),
       ('feedback_a2','feedback',dict(boom_threshold=.5,boom_gain=1.,curl_threshold=.4,curl_gain=4.)),
       ('feedback_a2_repeat','feedback',dict(boom_threshold=.5,boom_gain=1.,curl_threshold=.4,curl_gain=4.))]


def run_case(args):
    root,name,mode,settings,duration,safe_births=args
    from wheel_loader.environment.simulation.multiscale_terrain import run
    output=root/name
    if (output/'result.json').exists():
        recorded=json.loads((output/'result.json').read_text())
        if bool(recorded.get('birth_contact_guard'))!=safe_births:raise ValueError('Birth policy differs; select a fresh output directory')
        return name
    with (root/(name+'.log')).open('w') as log,contextlib.redirect_stdout(log):
        run(output,duration=duration,diagnostics=dict(conservative_field=True,collision_safe_births=safe_births,cat_controller=dict(mode=mode,settings=settings)))
    return name


def analyze(root):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    results={};initial=[];fig,axes=plt.subplots(2,3,figsize=(14,8))
    for name,mode,settings in CASES:
        path=root/name
        r=json.loads((path/'result.json').read_text());c=json.loads((path/'scoop_result.json').read_text())
        s=json.loads((path/'scoop_control.json').read_text());m=np.load(path/'motion.npz')
        initial.append(np.load(path/'initial_vehicle_state.npz'))
        phase=np.array([v['phase'] for v in s]);force=np.array([v['boom_force_N'] for v in s]);t=m['rows'][:,0]
        hold=m['rows'][:,0]>=max(0.,r['duration_s']-.5)
        effort=np.array([v['actuator_force'] for v in s]);vel=np.array([v['actuator_velocity'] for v in s])
        cylidx=[i for i,n in enumerate(c['actuator_names']) if n in ('liftL','liftR','curlL','curlR')]
        wheelidx=[i for i,n in enumerate(c['actuator_names']) if '_wheel' in n]
        # dt is 10 ms throughout the sampled controller/force recording.
        power_abs=np.sum(abs(effort*vel),axis=1)
        work_abs=float(np.sum(.5*(power_abs[1:]+power_abs[:-1])*np.diff([v['time_s'] for v in s])))
        exits=json.loads((path/'mouth_events.json').read_text())
        # Earlier pilot recordings labelled all late events hold; align the
        # event timestamps with the actual controller trace for extraction.
        reverse_exits=[e for e in exits if e.get('event')=='mouth_exit' and s[min(round(e['time_s']/.01),len(s)-1)]['phase']=='reverse']
        results[name]=dict(mode=mode,settings=c['settings'],completed=c['complete'],failure=c['failure'],
            duration_s=r['duration_s'],max_live_particles=r['max_live_particle_count'],particle_capacity=r['particle_capacity'],final_bucket_kg=r['final_bucket_mass_kg'],peak_bucket_kg=r['max_bucket_mass_kg'],
            minimum_final_hold_kg=float(m['rows'][hold,15].min()),mouth_entries=r['mouth_entry_events'],
            final_spilled_exited_kg=r['final_accounting']['spilled_exited_mass_kg'],
            reverse_mouth_exit_events=len(reverse_exits),
            reverse_spill_unique_generation_mass_kg=sum({(e['id'],e['generation']):e['mass_kg'] for e in reverse_exits}.values()),
            contact_component_residual_N=float(np.linalg.norm(m['rows'][:,4:7]-m['rows'][:,7:10]-m['rows'][:,10:13],axis=1).max()),
            peak_grain_reaction_N=float(np.linalg.norm(m['rows'][:,7:10],axis=1).max()),
            peak_floor_reaction_N=float(np.linalg.norm(m['rows'][:,10:13],axis=1).max()),
            max_mass_error_kg=r['max_mass_residual_kg'],peak_reaction_N=r['peak_resolved_reaction_N'],
            max_penetration_m=c['max_penetration_m'],peak_cylinder_force_N=float(abs(effort[:,cylidx]).max()),
            max_wheel_torque_Nm=float(abs(effort[:,wheelidx]).max()),signed_mechanical_work_J=float(sum(c['signed_actuator_work_J'])),absolute_mechanical_work_J=work_abs,
            peak_closure_m=c['peak_equality_residual_m'],min_ground_gap_m=c['min_ground_clearance_m'],max_rear_tilt_deg=c['max_rear_tilt_deg'],
            mean_approach_boom_force_N=float(force[phase=='approach'].mean()),mean_dig_boom_force_N=float(force[phase=='dig'].mean()) if (phase=='dig').any() else None,
            events=c['events'],warnings=r['solver_warning_counts'],wall_s=r['wall_s'],
            acceptance=dict(controller_complete=c['complete'],physical_mouth_entry=r['mouth_entry_events']>0,
                retained_after_withdrawal=r['final_bucket_mass_kg']>0 and c['complete'],
                mass=r['max_mass_residual_kg']<1e-8,closure=c['peak_equality_residual_m']<=.001,
                ground_clearance=c['min_ground_clearance_m']>=-.005,stability=c['max_rear_tilt_deg']<15,
                cylinder_limits=bool(abs(effort[:,cylidx]).max()<=140000+1e-6),
                wheel_limits=bool(abs(effort[:,wheelidx]).max()<=7000+1e-6),
                soil_mechanics=False,physical_accuracy=False,M2_ready=False))
        if name.endswith('_repeat'):continue
        axes[0,0].plot(m['rows'][:,1],m['rows'][:,3],label=name)
        axes[0,1].plot(t,m['rows'][:,15],label=name)
        axes[0,2].plot([v['time_s'] for v in s],force/1000,label=name)
        axes[1,0].plot([v['time_s'] for v in s],[v['cylinder_m'][0] for v in s],label=name)
        axes[1,1].plot([v['time_s'] for v in s],[v['cylinder_m'][2] for v in s],label=name)
        axes[1,2].plot(t,np.linalg.norm(m['rows'][:,4:7],axis=1)/1000,label=name)
    same_initial=all(np.array_equal(initial[0]['qpos'],v['qpos']) and np.array_equal(initial[0]['qvel'],v['qvel']) for v in initial[1:])
    a=np.load(root/'feedback_a2/motion.npz');b=np.load(root/'feedback_a2_repeat/motion.npz')
    repeat=all(np.array_equal(a[k],b[k],equal_nan=True) for k in a.files)
    for ax,(x,y) in zip(axes.flat,[('World X / m','Cutting edge Z / m'),('Time / s','Geometric bucket occupancy / kg'),('Time / s','Mean lift actuator force / kN'),('Time / s','Lift cylinder / m'),('Time / s','Curl cylinder / m'),('Time / s','Resolved bucket contacts incl. floor / kN')]):
        ax.set(xlabel=x,ylabel=y);ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('CAT physical-cylinder scoop comparisons — soil mechanics UNVALIDATED');fig.tight_layout();fig.savefig(root/'comparison.png',dpi=150);plt.close(fig)
    result=dict(initial_states_bitwise_identical=same_initial,feedback_repeat_bitwise_identical=repeat,cases=results,
        interpretation='Exploratory finite-actuator controller test on a small uncalibrated gravel bank; not paper-scale or M2 acceptance.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=Path('outputs/cat_force_scoop/comparison_v2'))
    p.add_argument('--run',action='store_true');p.add_argument('--duration',type=float,default=40.);p.add_argument('--workers',type=int,default=3)
    p.add_argument('--collision-safe-births',action='store_true',help='Reject native-contact overlaps before withdrawing particle mass')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    if a.run:
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            for name in pool.map(run_case,[(a.output,*c,a.duration,a.collision_safe_births) for c in CASES]):print('completed',name,flush=True)
    analyze(a.output)

if __name__=='__main__':main()
