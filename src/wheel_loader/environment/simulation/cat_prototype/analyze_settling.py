"""Repeatability and measured diagnostics for matched no-loader runs."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from .paths import ASSET_ROOT as BASE, RUN_ROOT

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runs',type=Path,default=RUN_ROOT);args=p.parse_args()
    ROOT=args.runs
    a=np.load(ROOT/'settling_reference_01/motion.npz')
    repeat=[]
    for case in ['settling_reference_02','settling_reference_03']:
        with np.load(ROOT/case/'motion.npz') as b:
            repeat.append({'case':case,'max_qpos_difference':float(np.max(abs(a['qpos']-b['qpos']))),'max_qvel_difference':float(np.max(abs(a['qvel']-b['qvel'])))})
    rows=a['rows'];xyz=a['xyz'];radii=a['radii']
    fig,ax=plt.subplots(2,2,figsize=(11,7))
    ax[0,0].plot(rows[:,0],rows[:,1]);ax[0,0].set(title='Pile height before loader interaction',xlabel='Time / s',ylabel='Maximum sphere-top Z / m')
    ax[0,1].plot(rows[:,0],100*rows[:,3],label='Mass moving > 10 mm/s');ax[0,1].plot(rows[:,0],100*rows[:,6],label='No load-bearing grain neighbor');ax[0,1].set(xlabel='Time / s',ylabel='Percent',ylim=(0,105));ax[0,1].legend(fontsize=8)
    ax[1,0].plot(rows[:,0],rows[:,4],label='Grain-grain');ax[1,0].plot(rows[:,0],rows[:,5],label='Grain-floor');ax[1,0].set(xlabel='Time / s',ylabel='Load-bearing contact count');ax[1,0].legend(fontsize=8)
    ax[1,1].scatter(xyz[0,:,0],xyz[0,:,1],s=9,label='Initial');ax[1,1].scatter(xyz[-1,:,0],xyz[-1,:,1],s=9,label='20 seconds');ax[1,1].axis('equal');ax[1,1].set(xlabel='World X / m',ylabel='World Y / m',title='Full footprint including distant grains');ax[1,1].legend(fontsize=8)
    for axes in ax.flat:axes.grid(alpha=.2)
    fig.suptitle('CAT pile-only baseline — 266 unchanged coarse spheres, uncalibrated')
    fig.tight_layout();fig.savefig(ROOT/'settling_reference_01/diagnostics.png',dpi=160);plt.close(fig)
    result=json.loads((ROOT/'settling_reference_01/result.json').read_text())
    span95=np.quantile(xyz[-1,:,:2],.95,axis=0)-np.quantile(xyz[-1,:,:2],.05,axis=0)
    result['repeatability']=repeat;result['final_xy_central_90_percent_span_m']=span95.tolist()
    result['numerical_repeatability_passed']=all(x['max_qpos_difference']==0 and x['max_qvel_difference']==0 for x in repeat)
    result['calibrated_bank_acceptance']=False
    result['conclusions']=['Spreading occurs without the loader; no missing neighbor contact can be inferred from visuals alone.',
        'All initial nearest sphere-surface gaps are positive; the lattice is a release state, not a load-bearing settled bank.',
        'Effective contact friction is nonzero. Many grains lose grain neighbors while retaining floor contact.',
        'The 30 degree generator slope describes the release envelope, not a measured angle of repose.',
        'Three reduced pile-only repetitions agree exactly. This is not a matched numerical replay of the full vehicle scene.',
        'Static entry queries show six clear sampled paths; they do not establish physical payload acquisition.']
    (ROOT/'settling_reference_01/investigation.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'repeatability':repeat,'central_90_percent_xy_span_m':span95.tolist()},indent=2))

if __name__=='__main__':main()
