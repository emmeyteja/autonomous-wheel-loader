"""Analyze existing native material fixtures; do not modify contact parameters."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from wheel_loader.terrain.aggregate_moments import aggregate_moments,verify


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);BASE=p.parse_args().root
    fig,axes=plt.subplots(2,2,figsize=(11,7))
    summary={}
    verify()
    for column,name in enumerate(('gravel','dry_sand')):
        d=np.load(BASE/name/'motion.npz');v=json.loads((BASE/name/'validation.json').read_text())
        moving=np.linalg.norm(d['linear_velocity'],axis=2)>.01
        mass=(moving*d['masses_kg']).sum(1)
        conserved=mass+(~moving*d['masses_kg']).sum(1)
        assert np.max(abs(conserved-d['masses_kg'].sum()))<1e-10
        axes[0,column].plot(d['time_s'],mass,label='Moving > 10 mm/s',color='#b15b22')
        axes[0,column].plot(d['time_s'],conserved-mass,label='Below threshold',color='#426b88')
        axes[0,column].set(title=name.replace('_',' ').title()+' trial',xlabel='Time / s',ylabel='Represented mass / kg')
        axes[0,column].legend(fontsize=8);axes[0,column].grid(alpha=.2)
        xyz=d['xyz'][-1]
        axes[1,column].scatter(xyz[:,0],xyz[:,2],s=10,c='#a8895b',alpha=.6)
        axes[1,column].set(xlabel='Final X / m',ylabel='Final centre Z / m',ylim=(0,.3),xlim=(-1.1,1.1))
        axes[1,column].set_aspect('equal');axes[1,column].grid(alpha=.2)
        summary[name]={'reused_fixture':'wheel_loader.environment.simulation.column_probe.run_column',
            'count':v['element_count'],'mass_kg':v['represented_mass_kg'],
            'numerical_checks':v['checks'],'runout_radius_p95_m':v['runout_radius_p95_m'],
            'moving_resting_mass_residual_kg':float(np.max(abs(conserved-conserved[0]))),
            'all_physical_calibration_checks_passed':False}
        i=int(np.argmax(mass));mask=moving[i]
        a=aggregate_moments(d['xyz'][i,mask],d['linear_velocity'][i,mask],d['masses_kg'][mask],d['radii'][mask],d['angular_velocity'][i,mask])
        summary[name]['aggregate_diagnostic_at_peak_moving_mass']={k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in a.items()}
    fig.suptitle('Separate material settling diagnostics — uncalibrated contact trials')
    fig.text(.5,.015,'Moving/resting classification is an observation, not Aoshima’s predicted failure zone or aggregate coupling.',ha='center',fontsize=10)
    fig.tight_layout(rect=(0,.05,1,.96));fig.savefig(BASE/'settling_diagnostics.png',dpi=160,bbox_inches='tight')
    summary['aoshima_method']={
        'source':'Supplied thesis, section3.2.3 pp13–14, Figure3',
        'resting_terrain':'Bank-state bulk representation',
        'activation':'Predicted localized shear-failure region when the tool contacts terrain',
        'flow':'Local DEM particles with behavior consistent with bulk settings',
        'bucket_reaction':'Coupled aggregate body plus penetration-resistance constraint',
        'current_status':'Not implemented in this local native MuJoCo prototype',
        'aggregate_core':'Particle-only mass properties and momentum reduction implemented and mathematically checked; no contact coupling or bank representation.',
        'missing_implementation':['Failure-zone prediction','Conservative bank/particle transfer with momentum and energy accounting',
            'Aggregate contact and penetration constraints','Bulk/contact calibration and validation against matched data'],
        'prohibited_shortcut':'Do not call a frozen remote sphere set with only nearby spheres enabled an equivalent reproduction.',
        'sand':'Distinct unknown sample; no sand calibration derived from the gravel thesis.'}
    (BASE/'study_report.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(BASE/'settling_diagnostics.png')

if __name__=='__main__':main()
