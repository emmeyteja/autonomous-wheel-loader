"""Bounded straight push: hold attack cylinders, stop before breakout commands."""
import argparse,json,signal
from pathlib import Path
import numpy as np


def analyze(output):
    result=json.loads((output/'result.json').read_text());control=json.loads((output/'scoop_control.json').read_text())
    t=np.array([x['time_s'] for x in control]);edge=np.array([x['edge_xyz'] for x in control]);rear=np.array([x['rear_xyz'] for x in control])
    force=np.array([x['actuator_force'] for x in control]);c=result['cat_scoop'];names=c['actuator_names'];wheels=[i for i,n in enumerate(names) if '_wheel' in n]
    recent=t>=max(0,t[-1]-2);span=t[-1]-t[recent][0];travel_speed=float((rear[-1,0]-rear[recent][0,0])/span) if span>0 else 0.
    slip=.807*np.mean([x['wheel_velocity_rad_s'] for x in control],axis=1)-np.array([x['rear_velocity_xyz'][0] for x in control])
    summary=dict(max_drive=c.get('max_drive',False),scope='Uncalibrated prototype limit test, not real CAT digging capacity',
        run_status=result.get('run_status',{}),stop_reason=('numerical wall-time budget' if result.get('run_status',{}).get('status')=='incomplete' else c['events'][-1]['reason'] if c['events'] else 'duration limit'),duration_s=result['duration_s'],
        max_forward_penetration_m=c['max_penetration_m'],edge_start_xyz=edge[0].tolist(),edge_end_xyz=edge[-1].tolist(),
        rear_travel_m=float(rear[-1,0]-rear[0,0]),last_two_second_mean_forward_speed_m_s=travel_speed,
        peak_wheel_torque_Nm=float(abs(force[:,wheels]).max()),wheel_torque_limit_Nm=7000.,
        peak_absolute_wheel_slip_speed_m_s=float(abs(slip).max()),
        peak_lift_cylinder_N=float(abs(force[:,[names.index('liftL'),names.index('liftR')]]).max()),
        peak_partial_reaction_N=result['peak_resolved_reaction_N'],final_bucket_kg=result['final_bucket_mass_kg'],
        peak_bucket_kg=result['max_bucket_mass_kg'],max_live_particles=result['max_live_particle_count'],particle_capacity=result['particle_capacity'],
        max_mass_error_kg=result['max_mass_residual_kg'],peak_closure_m=c['peak_equality_residual_m'],min_ground_gap_m=c['min_ground_clearance_m'],
        max_rear_tilt_deg=c['max_rear_tilt_deg'],birth_guard=result['birth_contact_guard'],
        attack_targets_held=all(np.array_equal(x['cylinder_target_m'],c['attack_cylinder_m']) for x in control),
        requested_cylinder_speed_zero=all(np.array_equal(x['cylinder_target_velocity_m_s'],[0.,0.]) for x in control),
        no_aggregate_soil_resistance=True,physical_validation=False)
    motion=np.load(output/'motion.npz');rows=motion['rows']
    summary['contact_component_residual_N']=float(np.linalg.norm(rows[:,4:7]-rows[:,7:10]-rows[:,10:13],axis=1).max())
    summary['peak_grain_reaction_N']=float(np.linalg.norm(rows[:,7:10],axis=1).max())
    summary['peak_floor_reaction_N']=float(np.linalg.norm(rows[:,10:13],axis=1).max())
    summary['peak_grain_opposing_x_N']=float(np.maximum(-rows[:,7],0).max())
    summary['peak_floor_opposing_x_N']=float(np.maximum(-rows[:,10],0).max())
    summary['final_fluidized_kg']=result['final_accounting']['fluidized_mass_kg']
    summary['partial_reaction_includes_aggregate_stress']=False
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,3,figsize=(13,7))
    depth=np.array([x['penetration_m'] for x in control])
    axes[0,0].plot(t,depth);axes[0,0].axhline(c['settings']['penetration_m'],ls='--',color='gray')
    for i in wheels:axes[0,1].plot(t,force[:,i]/1000,label=names[i])
    axes[0,1].axhline(7,ls='--',color='gray');axes[0,1].legend(fontsize=7)
    axes[0,2].plot(t,slip)
    cylinders=np.array([x['cylinder_m'] for x in control]);target=np.tile(c['attack_cylinder_m'],(len(t),2))
    axes[1,0].plot(t,1000*(cylinders[:,:2].mean(1)-target[:,0]),label='Lift')
    axes[1,0].plot(t,1000*(cylinders[:,2:].mean(1)-target[:,1]),label='Curl');axes[1,0].legend()
    axes[1,1].plot(rows[:,0],rows[:,15]);axes[1,2].plot(rows[:,0],np.linalg.norm(rows[:,7:10],axis=1)/1000,label='Grains')
    axes[1,2].plot(rows[:,0],np.linalg.norm(rows[:,10:13],axis=1)/1000,label='Floor');axes[1,2].legend()
    for ax,label in zip(axes.flat,['Forward lip displacement into bank / m','Wheel torque / kN m','Mean wheel rolling minus base speed / m/s','Measured minus held stroke / mm','Geometric bucket occupancy / kg','Partial bucket reaction / kN']):
        ax.set(xlabel='Time / s',ylabel=label);ax.grid(alpha=.2)
    fig.suptitle('Straight push, held cylinders — incomplete soil resistance; NOT machine capacity')
    fig.tight_layout();fig.savefig(output/'penetration_diagnostics.png',dpi=150);plt.close(fig)
    (output/'penetration_summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2));return summary


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path);p.add_argument('--max-drive',action='store_true',help='Probe-only 10x speed response, same 7 kN m torque ceiling')
    p.add_argument('--wall-budget',type=float,default=900.);p.add_argument('--depth',type=float,default=3.);p.add_argument('--push-seconds',type=float,default=30.)
    a=p.parse_args()
    a.output=a.output or Path('outputs/cat_penetration_max_drive' if a.max_drive else 'outputs/cat_penetration_probe')
    if not 0<a.depth<=3 or not 0<a.push_seconds<=30 or not 10<=a.wall_budget<=1800:p.error('Probe bounds: 0 < depth <= 3 m, 0 < push <= 30 s, numerical budget 10..1800 s')
    if not (a.output/'result.json').exists():
        from wheel_loader.environment.simulation.multiscale_terrain import run
        def timeout(signum,frame):raise TimeoutError('Probe wall-time guard reached; no completed result')
        signal.signal(signal.SIGALRM,timeout);signal.alarm(int(a.wall_budget)+60)
        try:
            run(a.output,duration=a.push_seconds+11,diagnostics=dict(conservative_field=True,collision_safe_births=True,birth_collision_probe=True,run_wall_limit_s=a.wall_budget,
                cat_controller=dict(mode='straight',penetration_only=True,max_drive=a.max_drive,settings=dict(penetration_m=a.depth,max_dig_s=a.push_seconds))))
        except TimeoutError as error:
            a.output.mkdir(parents=True,exist_ok=True)
            (a.output/'run_status.json').write_text(json.dumps(dict(status='incomplete',reason=str(error)),indent=2)+'\n')
            raise
        finally:signal.alarm(0)
    recorded=json.loads((a.output/'scoop_result.json').read_text())
    if not recorded.get('penetration_only') or recorded.get('max_drive',False)!=a.max_drive or recorded['settings']['penetration_m']!=a.depth or recorded['settings']['max_dig_s']!=a.push_seconds:
        raise ValueError('Existing run has different probe settings; choose a fresh output directory')
    status=json.loads((a.output/'result.json').read_text()).get('run_status',{})
    if status.get('wall_budget_s')!=a.wall_budget:raise ValueError('Existing numerical budget differs; choose a fresh output directory')
    analyze(a.output)

if __name__=='__main__':main()
