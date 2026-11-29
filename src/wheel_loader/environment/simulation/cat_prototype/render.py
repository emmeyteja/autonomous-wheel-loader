"""Render saved native MuJoCo states. Does not synthesize motion or payload."""
import argparse,json,subprocess
from pathlib import Path
from .paths import ASSET_ROOT
import mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont

def render(folder,stride=2):
    folder=Path(folder)
    # NPZ entries decompress on every lookup: load each recording array once.
    with np.load(folder/'motion.npz') as archive:record={k:archive[k] for k in archive.files}
    m=(mujoco.MjModel.from_binary_path(str(folder/'compiled_model.mjb')) if (folder/'compiled_model.mjb').exists()
       else mujoco.MjModel.from_xml_path((folder/'model_path.txt').read_text()))
    d=mujoco.MjData(m);r=mujoco.Renderer(m,height=720,width=960)
    cam=mujoco.MjvCamera();cam.azimuth=125;cam.elevation=-21;cam.distance=13
    font=ImageFont.truetype('DejaVuSansMono.ttf',16)
    small=ImageFont.truetype('DejaVuSansMono.ttf',14)
    out=folder/'replay.mp4'
    accounting=json.loads((folder/'material_accounting.json').read_text()) if (folder/'material_accounting.json').exists() else None
    result=json.loads((folder/'result.json').read_text())
    scoop_status='UNVALIDATED'
    if accounting:
        funnel=result['material']['funnel']
        if funnel['entered_mouth']['count']==0 or funnel['final_payload']['mass_kg']<=0:scoop_status='FAILED'
        from wheel_loader.evaluation.material_accounting import inside_bucket
        cavity=np.load(ASSET_ROOT/'cavity_reference.npz')
        grains=np.array([j for j in range(m.nbody) if (mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,j) or '').startswith('grain_')])
        grain_geoms=np.array([np.flatnonzero(m.geom_bodyid==j)[0] for j in grains]);radii=m.geom_size[grain_geoms,0]
        bucket=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'bucket')
    track=record['states'][:,:2];low=track.min(0)-1;span=np.maximum(np.ptp(track,axis=0)+2,1)
    mapscale=min(235/span[0],140/span[1])
    def onmap(p):return (int(28+(p[0]-low[0])*mapscale),int(685-(p[1]-low[1])*mapscale))
    if record['time'][-1]>30:stride=6
    dt=float(record['time'][1]-record['time'][0]);fps=25
    speedup=fps*dt*stride
    options=mujoco.MjvOption();options.geomgroup[3]=0
    with subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24',
        '-s','1280x720','-r',str(fps),'-i','-','-an','-c:v','libx264','-crf','21','-pix_fmt','yuv420p',
        '-movflags','+faststart',str(out)],stdin=subprocess.PIPE) as proc:
        for i in range(0,len(record['time']),stride):
            d.qpos[:]=record['qpos'][i];d.qvel[:]=record['qvel'][i]
            # Replay needs geometry transforms, not another contact/dynamics solve.
            mujoco.mj_kinematics(m,d)
            if accounting:
                local=(d.xpos[grains]-d.xpos[bucket])@d.xmat[bucket].reshape(3,3)
                inside=inside_bucket(local,cavity['polygon_xz'],float(cavity['half_width_m']),radii)
                m.geom_rgba[grain_geoms]=[.61,.50,.33,1]
                m.geom_rgba[grain_geoms[inside]]=[.2,.75,.35,1]
            s=record['states'][i];cam.lookat[:]=s[:3]+[2,0,.6]
            r.update_scene(d,cam,scene_option=options);frame=Image.new('RGB',(1280,720),(18,23,30))
            frame.paste(Image.fromarray(r.render()),(0,0));draw=ImageDraw.Draw(frame)
            draw.rectangle((0,0,1280,62),fill=(18,23,30))
            scene=f'DIGGING DIAGNOSTIC / {scoop_status}' if accounting else 'UNLOADED / NO PILE'
            phase=record['phase'][i]
            if not accounting:phase={'penetrate':'entry motion (empty)','dump':'tip (empty)'}.get(phase,phase)
            draw.text((15,10),f'CAT CANDIDATE | {scene} | {phase} | t={record["time"][i]:.2f}s',font=font,fill='white')
            draw.text((15,35),f'Recorded physics replay {speedup:.1f}x | estimated mass/hydraulics | self-contact not validated',font=small,fill=(255,197,84))
            lines=['WORLD STATE (m, rad)',f'Rear X  {s[0]:7.3f}',f'Rear Y  {s[1]:7.3f}',f'Rear Z  {s[2]:7.3f}',
                f'Bucket X{s[3]:7.3f}',f'Bucket Y{s[4]:7.3f}',f'Bucket Z{s[5]:7.3f}',f'Waist   {s[7]:7.3f}',
                f'Lip min {s[6]:7.3f} m','',f'Closure {record["equality_residual"][i]*1000:.3f} mm','','CYLINDERS: dL(m) / kN']
            for name in ['liftL','liftR','curlL','curlR']:
                j=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,name+'_slider');a=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,name)
                lines.append(f'{name:5} {d.qpos[m.jnt_qposadr[j]]:+.3f} / {record["efforts"][i,a]/1000:+.1f}')
            lines+=['','Yellow: CAD visual mesh','Contacts: simpler proxies','Scale: unverified 1:38','No real-machine accuracy','No claimed soil calibration']
            if accounting:
                mass=accounting[i]
                funnel=result['material']['funnel']
                depth=result.get('entry_control',{}).get('actual_curl_trigger_depth_m')
                depth_label='n/a' if depth is None else f'{depth:.3f} m'
                lines=lines[:17]+['',f'FINAL SCOOP: {scoop_status}',
                    f'Final contacts:{funnel["contacted_by_bucket"]["count"]} / entries:{funnel["entered_mouth"]["count"]}',
                    f'Final retained:{funnel["final_payload"]["mass_kg"]:.1f} kg',
                    f'Entry depth:{depth_label}',
                    f'Now bucket:{mass["bucket_mass_kg"]:.1f} kg',
                    f'Balance:{mass["conservation_residual_kg"]:.2e} kg',
                    'Full DEM; no bank model',
                    f'Dumped:{mass["delivered_mass_kg"]:.0f} / spilled:{mass["spilled_mass_kg"]:.0f} kg']
            for k,line in enumerate(lines):draw.text((970,85+24*k),line,font=small,fill=(221,228,235))
            draw.rectangle((15,500,280,710),fill=(18,23,30))
            draw.text((26,510),'Actual rear-axle track',font=small,fill='white')
            if i>1:draw.line([onmap(p) for p in track[:i+1:3]],fill=(255,192,65),width=2)
            ox,oy=onmap(track[0]);draw.ellipse((ox-3,oy-3,ox+3,oy+3),fill=(90,220,130))
            px,py=onmap(track[i]);draw.ellipse((px-3,py-3,px+3,py+3),fill=(235,85,75))
            proc.stdin.write(frame.tobytes())
            if i in (0,len(record['time'])//2):frame.save(folder/f'frame_{i:04d}.png')
        proc.stdin.close();code=proc.wait();assert code==0
    r.close();print(out)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');a=p.parse_args();render(a.folder)
