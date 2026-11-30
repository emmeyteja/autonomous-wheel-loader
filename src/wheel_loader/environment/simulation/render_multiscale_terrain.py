"""Render measured multiscale single-tool states, not a fabricated filling movie."""
import argparse,json,os,subprocess
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np


def render(folder):
    import mujoco
    from PIL import Image,ImageDraw,ImageFont
    from wheel_loader.evaluation.material_accounting import inside_bucket
    folder=Path(folder)
    with np.load(folder/'motion.npz') as archive:a={k:archive[k] for k in archive.files}
    result=json.loads((folder/'result.json').read_text());ledger=json.loads((folder/'accounting.json').read_text())
    cat_control=json.loads((folder/'scoop_control.json').read_text()) if (folder/'scoop_control.json').exists() else None
    transition_audit=(folder/'transition_summary.json').exists()
    conservative='field_ledger' in result
    force_audit=json.loads((folder/'force_audit.json').read_text()) if (folder/'force_audit.json').exists() else None
    m=mujoco.MjModel.from_binary_path(str(folder/'compiled_model.mjb'));d=mujoco.MjData(m)
    m.vis.headlight.ambient[:]=[.6,.6,.6];m.vis.headlight.diffuse[:]=[.5,.5,.5]
    ground=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'ground')
    if ground>=0:m.geom_pos[ground,2]=-.003
    r=mujoco.Renderer(m,height=720,width=960);cam=mujoco.MjvCamera();cam.lookat[:]=[1.9,0,.45];cam.azimuth=135;cam.elevation=-24;cam.distance=7.5
    if cat_control is not None:cam.lookat[:]=[-.8,0,.65];cam.distance=13.;cam.azimuth=125
    options=mujoco.MjvOption();options.geomgroup[3]=0
    font=ImageFont.truetype('DejaVuSansMono.ttf',14);large=ImageFont.truetype('DejaVuSansMono.ttf',17)
    ids=[i for i in range(m.nbody) if (mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,i) or '').startswith('active_')]
    geoms=np.array([np.flatnonzero(m.geom_bodyid==i)[0] for i in ids],int)
    bucket=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'bucket')
    if bucket>=0:
        from .cat_prototype.paths import ASSET_ROOT
        with np.load(ASSET_ROOT/'cavity_reference.npz') as cavity:polygon=cavity['polygon_xz'].copy();halfwidth=float(cavity['half_width_m'])
    def line(p1,p2):
        g=r.scene.geoms[r.scene.ngeom];mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_LINE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([.15,.9,.9,1],np.float32))
        mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_LINE,3,np.asarray(p1),np.asarray(p2));r.scene.ngeom+=1
    out=folder/'replay.mp4'
    with subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','25','-i','-','-an','-c:v','libx264','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE) as proc:
        frame_indices=sorted(set(range(0,len(a['rows']),4))|{len(a['rows'])-1})
        for i in frame_indices:
            row=a['rows'][i];d.qpos[:]=a['qpos'][i];d.qvel[:]=a['qvel'][i]
            m.hfield_data[:]=a['height'][i].ravel()/3
            mujoco.mjr_uploadHField(m,r._mjr_context,0)
            mujoco.mj_kinematics(m,d)
            live=a['active'][i];inside=np.zeros(len(ids),bool)
            if bucket>=0 and live.any():
                local=(d.xpos[np.asarray(ids)[live]]-d.xpos[bucket])@d.xmat[bucket].reshape(3,3)
                inside[live]=inside_bucket(local,polygon,halfwidth,np.full(live.sum(),result['particle_diameter_m']/2))
            if len(ids):
                m.geom_rgba[geoms]=[.74,.5,.24,1];m.geom_rgba[geoms[inside]]=[.15,.8,.35,1]
            r.update_scene(d,cam,scene_option=options)
            w=a['wedge'][i]
            if np.isfinite(w).all():
                x,y,z,angle,width=w;candidate=a['x'][a['x']>=x]
                central=a['initial_height'][np.argmin(abs(a['y']-y))]
                surface=np.interp(candidate,a['x'],central);above=surface>z+(candidate-x)*np.tan(angle)
                end=float(candidate[np.flatnonzero(above)[-1]]) if above.any() else x
                ze=z+(end-x)*np.tan(angle)
                line([x,y-width/2,z],[x,y+width/2,z])
                for side in [-1,1]:line([x,y+side*width/2,z],[end,y+side*width/2,ze])
                line([end,y-width/2,ze],[end,y+width/2,ze])
            frame=Image.new('RGB',(1280,720),(18,23,30));frame.paste(Image.fromarray(r.render()),(0,0));draw=ImageDraw.Draw(frame)
            draw.rectangle((0,0,1280,65),fill=(18,23,30))
            draw.text((15,10),'CONSERVATIVE FIELD | NUMERICAL CLOSURE ONLY | CONVERGENCE / FORCE NOT VALIDATED' if conservative else 'TRANSITION AUDIT | FORCE INCOMPLETE | ENERGY / CONVERGENCE FAILED' if transition_audit else 'MULTISCALE TERRAIN | RESEARCH PROTOTYPE | FORCE GATE INCOMPLETE',font=large,fill='white')
            draw.text((15,38),'Recorded physics replay 1x | bank starts with ZERO particles | green: geometric bucket occupancy',font=font,fill=(255,197,84))
            l=ledger[i]
            lines=[f'{result["case"].upper()} | t={row[0]:.2f} s',f'Cell: {result["cell_m"]:.2f} m',f'Particle d: {result["particle_diameter_m"]:.2f} m',f'Active slots: {int(row[13])}','',
                f'Bank: {l["resting_continuum_mass_kg"]:.1f} kg',f'Particles: {l["active_particle_mass_kg"]:.1f} kg',f'Fluid: {l["fluidized_mass_kg"]:.1f} kg',f'Bucket: {l["bucket_retained_mass_kg"]:.1f} kg',f'Spill/exit: {l["spilled_exited_mass_kg"]:.1f} kg',f'Balance: {l["mass_residual_kg"]:.1e} kg','',
                f'Resolved force: {np.linalg.norm(row[4:7]):.0f} N','Reaction is INCOMPLETE',*(['Field: particle drag only','No field-bucket contact'] if conservative else ['Fluid force feedback missing']),'', 'Cyan: failure plane boundary','Brown bank: resting continuum','NO full-pile DEM','NO breakout/retention test','NO material calibration']
            if result.get('birth_contact_guard'):
                lines.extend(['Native birth guard ON','Rejects overlap; no relocation'])
            if force_audit is not None:
                audit=force_audit[min(i*5,len(force_audit)-1)]
                lines=[f'PENETRATION | t={row[0]:.2f} s',f'Cell / d: {result["cell_m"]:.2f}/{result["particle_diameter_m"]:.2f} m',
                    f'Live particles: {int(row[13])}',f'Bucket: {l["bucket_retained_mass_kg"]:.1f} kg',f'Active zone: {audit["active_zone_mass_kg"]:.1f} kg',f'Fluid: {l["fluidized_mass_kg"]:.1f} kg',f'Balance: {l["mass_residual_kg"]:.1e} kg','',
                    f'|sum F|: {audit["resultant_N"]:.0f} N',f'sum |F|: {audit["sum_magnitudes_N"]:.0f} N',f'Contacts: {audit["contact_count"]}',f'Normal stress: {audit["normal_stress_Pa"]:.0f} Pa',f'Shear cap: {audit["shear_limit_N"]:.0f} N',f'Bank shear: {audit["strength_force_norm_N"]:.0f} N',f'Tool work: {audit["tool_work_J"]:.1f} J','',
                    'Prescribed boundary replay','Weight-based normal load','Fluid reaction INCOMPLETE','Energy gate NOT PASSED','Not calibrated / no breakout']
            if cat_control is not None:
                control=cat_control[min(i,len(cat_control)-1)]
                draw.rectangle((0,0,1280,65),fill=(18,23,30))
                closure_failed=result['cat_scoop']['peak_equality_residual_m']>.001
                push_only=result['cat_scoop'].get('penetration_only',False)
                title='CAT STRAIGHT PUSH | CYLINDERS HELD' if push_only else 'CAT SCOOP | '+result['cat_scoop']['mode'].upper()
                if result.get('run_status',{}).get('status')=='incomplete':title+=' | PARTIAL: TIME BUDGET'
                draw.text((15,10),title+' | SOIL INCOMPLETE'+(' | CLOSURE FAILED' if closure_failed else ''),font=large,fill='white')
                draw.text((15,38),'Recorded finite-force dynamics 1x | estimated CAT parameters'+(' | native birth guard ON' if result.get('birth_contact_guard') else ''),font=font,fill=(255,197,84))
                cyl=control['cylinder_m']
                lines=[f't={row[0]:.2f} s | {control["phase"]}',f'Bucket: {l["bucket_retained_mass_kg"]:.1f} kg',f'Full-run peak: {result["max_bucket_mass_kg"]:.1f} kg',f'Active grains: {int(row[13])}',f'Field: {l["fluidized_mass_kg"]:.1f} kg',f'Balance: {l["mass_residual_kg"]:.1e} kg','',f'Lift: {np.mean(cyl[:2]):+.3f} m',f'Curl: {np.mean(cyl[2:]):+.3f} m',f'Boom force: {control["filtered_boom_force_N"]/1000:.1f} kN',f'Floor/grain: {np.linalg.norm(row[10:13])/1000:.1f}/{np.linalg.norm(row[7:10])/1000:.1f} kN',f'Depth: {control["penetration_m"]:.2f} m',f'Ground gap: {control["ground_clearance_m"]:.3f} m',f'Min gap: {result["cat_scoop"]["min_ground_clearance_m"]:.3f} m',f'Closure: {control["equality_residual_m"]*1000:.2f} mm',f'Peak: {result["cat_scoop"]["peak_equality_residual_m"]*1000:.2f} mm '+('FAIL' if closure_failed else 'screen pass'), 'Green: geometric occupancy','Gravel reference, NOT sand','No aggregate failure law','No soil accuracy claim','Vehicle self-contact OFF','Not accepted full M2']
            for k,text in enumerate(lines):draw.text((970,90+26*k),text,font=font,fill=(221,228,235))
            if cat_control is not None:
                detail=mujoco.MjvCamera();detail.lookat[:]=d.xpos[bucket]+[.3,0,0];detail.distance=4.;detail.azimuth=125;detail.elevation=-25
                r.update_scene(d,detail,scene_option=options)
                frame.paste(Image.fromarray(r.render()).resize((320,240)),(620,70))
                draw.rectangle((620,70,940,92),fill=(18,23,30));draw.text((628,73),'Recorded bucket detail',font=font,fill='white')
            # Eulerian residual is shown as a mass map, never fake particles.
            heat=a['fluid_column_mass'][i];norm=max(float(heat.max()),1e-9)
            rgb=np.zeros(heat.shape+(3,),np.uint8);rgb[:]=[30,32,42]
            rgb[...,0]+=(160*heat/norm).astype(np.uint8);rgb[...,2]+=(160*heat/norm).astype(np.uint8)
            inset=Image.fromarray(rgb[::-1]).resize((260,190),Image.Resampling.NEAREST)
            frame.paste(inset,(15,505));draw.rectangle((15,480,365,505),fill=(18,23,30))
            draw.text((22,484),'Fluid mass map (scaled per frame)',font=font,fill='white')
            proc.stdin.write(frame.tobytes())
            if i in ((0,300,500,800,1200) if cat_control is not None else (0,300,500)):frame.save(folder/f'frame_{i:04d}.png')
        proc.stdin.close();assert proc.wait()==0
    r.close();print(out)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);render(p.parse_args().folder)

if __name__=='__main__':main()
