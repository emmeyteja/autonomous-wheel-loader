"""Saved-state diagnostics; no changes to simulated material or mechanism."""
import argparse,json
from pathlib import Path
import numpy as np,mujoco
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def analyze(folder):
    folder=Path(folder);r=np.load(folder/'motion.npz');result=json.loads((folder/'result.json').read_text())
    model=mujoco.MjModel.from_binary_path(str(folder/'compiled_model.mjb'))
    bodies=np.array([i for i in range(model.nbody) if (mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,i) or '').startswith('grain_')])
    start=np.array([model.jnt_qposadr[model.body_jntadr[b]] for b in bodies])
    xyz=np.stack([r['qpos'][:,start+i] for i in range(3)],axis=2)
    settled_index=np.searchsorted(r['time'],8.0)
    settled=xyz[settled_index];final=xyz[-1]
    radius=np.array([model.geom_size[np.where(model.geom_bodyid==b)[0][0],0] for b in bodies])
    displacement=np.linalg.norm(final-settled,axis=1)
    result['material']['settlement_separated']={
        'reference_time_s':float(r['time'][settled_index]),
        'warning':'Post-preparation displacement is measured; without a matched no-loader run it is not all attributed to excavation.',
        'max_post_preparation_displacement_m':float(displacement.max()),
        'post_preparation_displaced_over_one_diameter_count':int((displacement>2*radius).sum())}
    reverse=np.flatnonzero(r['phase']=='reverse right')
    account=json.loads((folder/'material_accounting.json').read_text())
    retained=[a['bucket_mass_kg'] for a in account if a['phase']=='reverse right']
    result['material']['minimum_retained_mass_during_first_reverse_kg']=min(retained) if retained else None
    final_d=mujoco.MjData(model);final_d.qpos[:]=r['qpos'][-1];mujoco.mj_forward(model,final_d)
    rear=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'rear');R=final_d.xmat[rear].reshape(3,3)
    result['return_heading_error_deg']=float(np.degrees(np.arctan2(R[1,0],R[0,0])))
    result['acceptance']={
        'sequence_completed':result['cycle_complete'],
        'no_solver_warnings':sum(result['solver_warning_counts'])==0,
        'closure_below_2mm':result['peak_equality_position_residual_m']<.002,
        'visual_bucket_above_floor':result['min_visual_bucket_clearance_m']>.025,
        'positive_mouth_entry':result['material']['funnel']['entered_mouth']['count']>0,
        'positive_retention_entire_first_reverse':bool(retained and min(retained)>0),
        'accounting_within_1e-8_kg':result['material']['maximum_accounting_residual_kg']<1e-8,
        'self_collision_validated':False,'physical_material_calibrated':False,'manufacturer_dynamics_validated':False}
    fig,ax=plt.subplots(2,2,figsize=(11,7))
    ax[0,0].plot(r['states'][:,0],r['states'][:,1],label='Actual rear track');ax[0,0].scatter([0],[0],marker='x',label='Origin')
    ax[0,0].set(xlabel='World X / m',ylabel='World Y / m',title='Physical V-cycle travel');ax[0,0].axis('equal');ax[0,0].legend(fontsize=8)
    ax[0,1].scatter(settled[:,0],settled[:,1],s=10,label='After preparation, t=8s',alpha=.6)
    ax[0,1].scatter(final[:,0],final[:,1],s=10,label='Final material',alpha=.5)
    ax[0,1].set(xlabel='World X / m',ylabel='World Y / m',title='Material positions');ax[0,1].legend(fontsize=8)
    for key,label in [('bucket_mass_kg','Bucket'),('spilled_mass_kg','Spilled'),('delivered_mass_kg','Delivered')]:
        ax[1,0].plot(r['time'],[a[key] for a in account],label=label)
    ax[1,0].set(xlabel='Time / s',ylabel='Mass / kg',title='Exclusive material accounting');ax[1,0].legend(fontsize=8)
    ax[1,1].plot(r['time'],1000*r['states'][:,6],label='Minimum visual bucket clearance')
    ax[1,1].axhline(25,color='red',linestyle='--',label='25mm numerical clearance gate')
    ax[1,1].set(xlabel='Time / s',ylabel='Clearance / mm',title='Bucket-to-floor audit');ax[1,1].legend(fontsize=8)
    for a in ax.flat:a.grid(alpha=.2)
    fig.suptitle('Local CAT candidate — estimated dynamics and uncalibrated coarse DEM')
    fig.tight_layout();fig.savefig(folder/'diagnostics.png',dpi=150,bbox_inches='tight');plt.close(fig)
    (folder/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'acceptance':result['acceptance'],'max_bucket_mass_kg':result['material']['max_bucket_mass_kg'],
        'retained_first_reverse_kg':result['material']['minimum_retained_mass_during_first_reverse_kg']},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');a=p.parse_args();analyze(a.folder)
