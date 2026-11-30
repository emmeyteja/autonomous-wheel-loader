#!/usr/bin/env python3
"""Single-factor legacy representation experiments; no constitutive tuning.

Run from repository root. Output is ignored. Every case retains its own native
model, motion, mass ledger, contact wrench, transition changes and birth records.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json


def conservative_cases(path):
    k=dict(conservative_field=True)
    fixed=dict(k,path=path);common=dict(fixed,common_bank=True)
    return [
        ('K_servo_grid_coarse',.15,.12,k),('K_servo_particles_coarse',.1,.12,k),('K_servo_fine',.1,.08,k),
        ('K_servo_fine_repeat',.1,.08,k),
        ('K_A_d08',.1,.08,fixed),('K_A_d10',.1,.10,fixed),('K_A_d12',.1,.12,fixed),
        ('K_B_grid10',.1,.12,common),('K_B_grid20',.2,.12,common),
        ('K_A_d08_tau10ms',.1,.08,dict(fixed,field_relaxation_s=.01)),
    ]


def cases(root, corrected=False, conservative=None):
    path=str(root/'repro_fine'/'motion.npz')
    if conservative is not None:return conservative_cases(str(conservative))
    if corrected:
        return [(name,cell,diameter,dict(conserve_activation_momentum=True)) for name,cell,diameter in
            [('corrected_grid_coarse',.15,.12),('corrected_particles_coarse',.1,.12),
             ('corrected_fine',.1,.08),('corrected_fine_repeat',.1,.08)]]
    fixed=dict(path=path)
    common=dict(path=path,common_bank=True)
    return [
        ('instrumented_fine',.1,.08,{}),
        ('fixed_fine',.1,.08,fixed),
        ('fixed_fine_repeat',.1,.08,fixed),
        ('A_d10',.1,.10,fixed),('A_d12',.1,.12,fixed),
        ('B_grid10',.1,.12,common),('B_grid20',.2,.12,common),
        ('C_d08',.1,.08,dict(**fixed,particle_return=False,fluid_return=False)),
        ('C_d10',.1,.10,dict(**fixed,particle_return=False,fluid_return=False)),
        ('C_d12',.1,.12,dict(**fixed,particle_return=False,fluid_return=False)),
        ('D_no_transport',.1,.08,dict(**fixed,fluid_transport=False)),
        ('E_no_particle_return',.1,.08,dict(**fixed,particle_return=False)),
        ('G_birth_phase',.1,.08,dict(**fixed,birth_phase=.5)),
        ('H_birth_at_rest',.1,.08,dict(**fixed,zero_birth_velocity=True)),
        ('I_no_fluid_return_d12',.1,.12,dict(**fixed,fluid_return=False)),
    ]


def execute(args):
    name,cell,diameter,options,root=args
    from wheel_loader.environment.simulation.multiscale_terrain import run
    out=root/name
    if out.exists():
        if (out/'result.json').exists():return name
        if (out/'run_status.json').exists():return name+' (incomplete; see run_status.json)'
        raise RuntimeError(f'Incomplete case: {out}')
    # Native run prints its summary; keep logs beside raw results.
    import contextlib,os,signal,time
    started=time.monotonic()
    def timeout(signum,frame):raise TimeoutError('diagnostic runtime guard reached')
    signal.signal(signal.SIGALRM,timeout);signal.alarm(int(os.environ.get('MULTISCALE_RUN_GUARD_S','600')))
    with (root/(name+'.log')).open('w') as log,contextlib.redirect_stdout(log):
        try:
            run(out,cell=cell,diameter=diameter,diagnostics=options)
        except TimeoutError as error:
            out.mkdir(parents=True,exist_ok=True)
            (out/'run_status.json').write_text(json.dumps(dict(status='incomplete',reason=str(error),wall_s=time.monotonic()-started),indent=2)+'\n')
        finally:signal.alarm(0)
    return name


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=Path('outputs/transition_audit'))
    p.add_argument('--workers',type=int,default=3)
    p.add_argument('--corrected',action='store_true')
    p.add_argument('--conservative-path',type=Path,help='Imposed-path motion.npz; runs the conservative residual-field suite')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    from wheel_loader.environment.simulation.multiscale_terrain import run
    for name,cell,diameter in [] if a.conservative_path else [('repro_grid_coarse',.15,.12),('repro_particles_coarse',.1,.12),('repro_fine',.1,.08)]:
        if not (a.output/name/'result.json').exists():
            run(a.output/name,cell=cell,diameter=diameter)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        for name in pool.map(execute,[(*c,a.output) for c in cases(a.output,a.corrected,a.conservative_path)]):
            print('completed',name,flush=True)

if __name__=='__main__':main()
