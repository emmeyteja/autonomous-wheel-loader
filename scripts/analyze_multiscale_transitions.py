#!/usr/bin/env python3
"""Rebuild transition diagnosis, relative-resolution measures and static plots."""
import argparse,json
from pathlib import Path
import numpy as np


def read(path):return json.loads(Path(path).read_text())


def relative(a,b):
    return abs(b-a)/max(abs(a),abs(b),1e-12)


CONSERVATIVE_PAIRS=[('K_A_d12','K_A_d10'),('K_A_d10','K_A_d08'),('K_B_grid20','K_B_grid10'),
    ('K_servo_grid_coarse','K_servo_particles_coarse'),('K_servo_particles_coarse','K_servo_fine'),
    ('K_A_d08','K_A_d08_tau10ms')]


def conservative(root,plt):
    """Summarize the opt-in conservative residual-field suite and its closure."""
    cases={};closure={}
    for folder in sorted(root.glob('K_*')):
        if not (folder/'result.json').exists():continue
        r=read(folder/'result.json');rows=np.load(folder/'motion.npz')['rows']
        samples=read(folder/'transition_samples.json');events=read(folder/'transition_events.json')
        cases[folder.name]=dict(cell_m=r['cell_m'],diameter_m=r['particle_diameter_m'],bucket_kg=r['final_bucket_mass_kg'],
            max_bucket_kg=r['max_bucket_mass_kg'],peak_cutting_N=r['peak_cutting_resistance_N'],
            mean_cutting_N=float(np.maximum(-rows[:,4],0).mean()),boundary_work_J=samples[-1]['boundary_work_J'],
            active_stock_kg=r['final_accounting']['active_particle_mass_kg'],fluid_kg=r['final_accounting']['fluidized_mass_kg'],
            activated_flux_kg=r['activated_mass_kg'],mouth_entries=r['mouth_entry_events'],max_mass_error_kg=r['max_mass_residual_kg'],
            wall_s=r['wall_s'],warnings=r['solver_warning_counts'],field_ledger=r['field_ledger'])
        # Field-update events wrap only particle exchange and the field step, so
        # their summed material change must equal the ledger's external terms.
        L=r['field_ledger'];es=[e for e in events if e['transition']=='fluid_transport_and_return']
        dp=np.sum([e['delta']['momentum'] for e in es],axis=0) if es else np.zeros(3)
        expected=np.add.reduce([np.asarray(L[k]) for k in ['gravity_impulse','support_impulse']])-np.asarray(L['exited_momentum'])-np.asarray(L['deposited_momentum'])
        dke=sum(e['delta']['kinetic_J'] for e in es)
        eke=L['gravity_ke_J']-L['support_dissipation_J']-L['exchange_dissipation_J']+L['transport_ke_change_J']-L['deposited_ke_J']
        acts=[e for e in events if e['transition']=='bank_to_fluid']
        closure[folder.name]=dict(field_momentum_residual_kg_m_s=float(np.linalg.norm(dp-expected)),
            field_momentum_change_scale_kg_m_s=float(np.linalg.norm(dp)),field_kinetic_residual_J=float(dke-eke),
            activation_momentum_change_kg_m_s=float(np.linalg.norm(np.sum([e['delta']['momentum'] for e in acts],axis=0))) if acts else 0.,
            activation_kinetic_change_J=float(sum(e['delta']['kinetic_J'] for e in acts)))
    comparisons=[]
    for left,right in CONSERVATIVE_PAIRS:
        if left not in cases or right not in cases:continue
        x,y=cases[left],cases[right]
        metrics={k:relative(x[k],y[k]) for k in ['bucket_kg','peak_cutting_N','mean_cutting_N','boundary_work_J','active_stock_kg','fluid_kg']}
        comparisons.append(dict(left=left,right=right,metrics=metrics,gates={k:v<=.2 for k,v in metrics.items()}))
    repeat=None
    if all((root/k/'motion.npz').exists() for k in ['K_servo_fine','K_servo_fine_repeat']):
        m=np.load(root/'K_servo_fine'/'motion.npz');n=np.load(root/'K_servo_fine_repeat'/'motion.npz')
        repeat=all(np.array_equal(m[k],n[k],equal_nan=True) for k in m.files)
    single=[c for c in comparisons if c['left'].startswith(('K_A_d12','K_A_d10','K_B_'))]
    result=dict(scope='Conservative residual field; numerical closure only, NO physical validation',cases=cases,closure=closure,
        relative_comparisons=comparisons,bitwise_repeat=repeat,
        acceptance=dict(mass=all(c['max_mass_error_kg']<1e-8 for c in cases.values()),repeatability=bool(repeat),
            field_momentum_closure=all(c['field_momentum_residual_kg_m_s']<1e-6 for c in closure.values()),
            field_kinetic_closure=all(abs(c['field_kinetic_residual_J'])<1e-6 for c in closure.values()),
            activation_momentum_conserved=all(c['activation_momentum_change_kg_m_s']<1e-6 for c in closure.values()),
            resolution=len(single)==3 and all(all(c['gates'].values()) for c in single),
            relocation_energy_budget=False,total_soil_force=False,physical_validation=False,M2_ready=False))
    (root/'conservative_diagnosis.json').write_text(json.dumps(result,indent=2)+'\n')
    fig,axes=plt.subplots(1,3,figsize=(14,4))
    for name in ['K_A_d12','K_A_d10','K_A_d08','K_B_grid20','K_B_grid10','K_A_d08_tau10ms']:
        if name not in cases:continue
        rows=np.load(root/name/'motion.npz')['rows'];t=rows[:,0]
        axes[0].plot(t,rows[:,15],label=name);axes[1].plot(t,np.maximum(-rows[:,4],0)/1000,label=name);axes[2].plot(t,rows[:,16],label=name)
    for ax,ylabel in zip(axes,['Bucket occupancy / kg','Resolved opposing X / kN','Residual field / kg']):
        ax.set(xlabel='Time / s',ylabel=ylabel);ax.grid(alpha=.2);ax.legend(fontsize=6)
    fig.suptitle('Conservative residual field, common imposed path: resolution gates; NO physical validation')
    fig.tight_layout();fig.savefig(root/'conservative_comparison.png',dpi=150);plt.close(fig)
    return result


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path('outputs/transition_audit'))
    p.add_argument('--publish',type=Path)
    p.add_argument('--require-coherent',action='store_true',help='Exit 1 while physical-coherence gates fail')
    p.add_argument('--conservative',action='store_true',help='Analyse the K_* conservative residual-field suite')
    a=p.parse_args();root=a.root
    if a.conservative:
        result=conservative(root,plt)
        if a.publish:a.publish.parent.mkdir(parents=True,exist_ok=True);a.publish.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(dict(acceptance=result['acceptance'],closure=result['closure'],comparisons=result['relative_comparisons']),indent=2))
        if a.require_coherent and not all(result['acceptance'].values()):raise SystemExit(1)
        return
    cases={}
    for folder in sorted(root.iterdir()):
        if not (folder/'result.json').exists():continue
        r=read(folder/'result.json');motion=np.load(folder/'motion.npz')
        samples=read(folder/'transition_samples.json') if (folder/'transition_samples.json').exists() else []
        events=read(folder/'transition_events.json') if (folder/'transition_events.json').exists() else []
        transitions={}
        for label in sorted(set(e['transition'] for e in events)):
            es=[e for e in events if e['transition']==label]
            transitions[label]=dict(count=len(es),sum_delta_momentum_kg_m_s=np.sum([e['delta']['momentum'] for e in es],axis=0).tolist(),
                max_delta_momentum_kg_m_s=max(float(np.linalg.norm(e['delta']['momentum'])) for e in es),
                sum_delta_kinetic_J=sum(e['delta']['kinetic_J'] for e in es),
                sum_delta_potential_J=sum(e['delta']['potential_J'] for e in es))
        cases[folder.name]=dict(cell_m=r['cell_m'],diameter_m=r['particle_diameter_m'],
            bucket_kg=r['final_bucket_mass_kg'],peak_resultant_N=r['peak_resolved_reaction_N'],
            peak_cutting_N=r['peak_cutting_resistance_N'],mean_cutting_N=float(np.maximum(-motion['rows'][:,4],0).mean()),
            boundary_work_J=samples[-1]['boundary_work_J'] if samples else None,
            activated_flux_kg=r['activated_mass_kg'],active_stock_kg=r['final_accounting']['active_particle_mass_kg'],
            fluid_kg=r['final_accounting']['fluidized_mass_kg'],mouth_entries=r['mouth_entry_events'],
            max_mass_error_kg=r['max_mass_residual_kg'],initial_mass_kg=r['final_accounting']['initial_pile_mass_kg'],
            warnings=r['solver_warning_counts'],wall_s=r['wall_s'],transitions=transitions,
            final_momentum_kg_m_s=samples[-1]['momentum'] if samples else None,
            final_kinetic_J=samples[-1]['kinetic_J'] if samples else None,
            final_particle_speed_quantiles_m_s=samples[-1]['particle_speed_quantiles_m_s'] if samples else None)
    pairs=[('A_d12','A_d10'),('A_d10','fixed_fine'),('B_grid20','B_grid10'),
           ('C_d12','C_d10'),('C_d10','C_d08'),('corrected_grid_coarse','corrected_particles_coarse'),('corrected_particles_coarse','corrected_fine')]
    comparisons=[]
    for left,right in pairs:
        if left not in cases or right not in cases:continue
        x,y=cases[left],cases[right];m=np.load(root/left/'motion.npz');n=np.load(root/right/'motion.npz')
        # Compare physical surfaces on the same dense XY evaluation lattice.
        from scipy.interpolate import RegularGridInterpolator
        xx,yy=np.meshgrid(np.linspace(-2,6,161),np.linspace(-3,3,121));points=np.column_stack((yy.ravel(),xx.ravel()))
        h=[]
        for z in (m,n):
            f=RegularGridInterpolator((z['y'],z['x']),z['height'][-1],bounds_error=False,fill_value=0.)
            h.append(f(points))
        metrics={key:relative(x[key],y[key]) for key in ['bucket_kg','peak_cutting_N','mean_cutting_N','boundary_work_J','active_stock_kg']}
        path=float(np.max(np.linalg.norm(m['rows'][:,1:4]-n['rows'][:,1:4],axis=1)))
        terrain=float(np.sum(abs(h[0]-h[1]))/max(np.sum(abs(h[0])),np.sum(abs(h[1])),1e-12))
        metrics.update(max_path_difference_m=path,normalized_height_L1=terrain)
        comparisons.append(dict(left=left,right=right,metrics=metrics,
            # Prospective diagnostic gates, not a real-material accuracy bound.
            gates=dict(payload=metrics['bucket_kg']<=.2,force=metrics['peak_cutting_N']<=.2,
                mean_force=metrics['mean_cutting_N']<=.2,work=metrics['boundary_work_J']<=.2,
                active_mass=metrics['active_stock_kg']<=.2,path=path<=.001,terrain=terrain<=.05)))
    births=read(root/'instrumented_fine'/'births.json')
    es=read(root/'instrumented_fine'/'transition_events.json')
    first=next(e['transferred_mass_kg'] for e in es if e['transition']=='bank_to_fluid' and e['transferred_mass_kg']>1e-10)
    feasibility=[dict(diameter_m=d,sphere_mass_kg=2590*np.pi*d**3/6,
        first_activation_mass_kg=first,unrepresentable_remainder_kg=first%(2590*np.pi*d**3/6)) for d in [.12,.10,.08]]
    repeats={}
    for l,r in [('repro_fine','instrumented_fine'),('fixed_fine','fixed_fine_repeat'),('corrected_fine','corrected_fine_repeat')]:
        m=np.load(root/l/'motion.npz');n=np.load(root/r/'motion.npz')
        repeats[l+' / '+r]=dict(all_arrays_bitwise_identical=all(np.array_equal(m[k],n[k],equal_nan=True) for k in m.files),
            max_qpos_error=float(np.max(abs(m['qpos']-n['qpos']))))
    c_flux=[]
    if all(k in cases for k in ['C_d12','C_d10','C_d08']):
        traces=[np.load(root/k/'motion.npz')['rows'][:,14] for k in ['C_d12','C_d10','C_d08']]
        c_flux=[float(np.max(abs(x-traces[0]))) for x in traces[1:]]
    result=dict(scope='Numerical transition diagnosis; no physical validation',cases=cases,relative_comparisons=comparisons,
        relative_definition='abs(b-a)/max(abs(a),abs(b),1e-12); path absolute; terrain normalized L1 on common grid',
        particle_only_AB=dict(status='infeasible under fixed sphere size/density and immediate exact conversion',first_activation=feasibility,
            reason='Fractional active mass is not an integer number of fixed-mass spheres. No payload/force comparison fabricated.'),
        dissipation_off=dict(status='not independently representable',reason='Resting bank has no velocity/energy state; zero-loss stopping/deposition is incompatible. E removes particle stopping; C removes both returns. Native damping/friction unchanged.'),
        births=dict(min_bilinear_vertical_clearance_m=min(b['bilinear_clearance_m'] for b in births),
            min_native_vertical_clearance_m=min(b['native_vertical_clearance_m'] for b in births),
            max_donor_to_birth_centroid_shift_m=max(np.linalg.norm(b['delta']['first_moment_kg_m'])/b['mass_kg'] for b in births)),
        repeatability=repeats,C_max_activation_flux_trace_difference_kg=c_flux,
        missing_cases=[n for n in ['C_d08','C_d10','C_d12','D_no_transport','E_no_particle_return','G_birth_phase','H_birth_at_rest','I_no_fluid_return_d12'] if n not in cases],
        acceptance=dict(mass=all(c['max_mass_error_kg']<1e-8 for c in cases.values()),
            repeatability=all(x['all_arrays_bitwise_identical'] for x in repeats.values()),
            observed_bucket_transfer=cases['corrected_fine']['bucket_kg']>0 and cases['corrected_fine']['mouth_entries']>0,
            conservative_full_momentum=False,energy_balance=False,
            resolution=(sum(x['left'].startswith(('A_','B_','C_')) for x in comparisons)==5 and
                all(all(x['gates'].values()) for x in comparisons if x['left'].startswith(('A_','B_','C_')))),
            total_soil_force=False,physical_validation=False,M2_ready=False))
    (root/'diagnosis.json').write_text(json.dumps(result,indent=2)+'\n')
    if a.publish:
        a.publish.parent.mkdir(parents=True,exist_ok=True);a.publish.write_text(json.dumps(result,indent=2)+'\n')
    fig,axes=plt.subplots(2,3,figsize=(14,8))
    for name in ['fixed_fine','A_d10','A_d12','D_no_transport','E_no_particle_return','G_birth_phase','H_birth_at_rest']:
        if name not in cases:continue
        m=np.load(root/name/'motion.npz');s=read(root/name/'transition_samples.json');t=m['rows'][:,0]
        axes[0,0].plot(t,m['rows'][:,15],label=name)
        axes[0,1].plot(t,np.maximum(-m['rows'][:,4],0)/1000,label=name)
        axes[0,2].plot(t,m['rows'][:,16],label=name)
        axes[1,0].plot(t,[v['kinetic_J'] for v in s],label=name)
        axes[1,1].plot(t,[np.linalg.norm(v['momentum']) for v in s],label=name)
        axes[1,2].plot(m['x'],m['height'][-1,np.argmin(abs(m['y']))],label=name)
    labels=[('Bucket occupancy / kg','Time / s'),('Resolved opposing X / kN','Time / s'),('Residual field / kg','Time / s'),
            ('Assigned material KE / J','Time / s'),('Assigned material |P| / kg m/s','Time / s'),('Final centreline height / m','World X / m')]
    for ax,(ylabel,xlabel) in zip(axes.flat,labels):
        ax.set(xlabel=xlabel,ylabel=ylabel);ax.grid(alpha=.2);ax.legend(fontsize=6)
    fig.suptitle('Transition ablations: common imposed tool path; NO physical validation')
    fig.tight_layout();fig.savefig(root/'transition_comparison.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(12,4))
    for idx,(old,new) in enumerate([('repro_grid_coarse','corrected_grid_coarse'),('repro_particles_coarse','corrected_particles_coarse'),('repro_fine','corrected_fine')]):
        for name,style in [(old,'-'),(new,'--')]:
            m=np.load(root/name/'motion.npz');axes[idx].plot(m['rows'][:,0],m['rows'][:,15],style,label=name)
        axes[idx].set(xlabel='Time / s',ylabel='Bucket occupancy / kg');axes[idx].legend(fontsize=7);axes[idx].grid(alpha=.2)
    fig.suptitle('Local activation fix is overwritten by legacy field velocity assignment; resolution still FAILS')
    fig.tight_layout();fig.savefig(root/'activation_fix_comparison.png',dpi=150);plt.close(fig)
    print(json.dumps({'cases':len(cases),'repeatability':repeats,'acceptance':result['acceptance']},indent=2))
    if a.require_coherent and not all(result['acceptance'].values()):raise SystemExit(1)

if __name__=='__main__':main()
