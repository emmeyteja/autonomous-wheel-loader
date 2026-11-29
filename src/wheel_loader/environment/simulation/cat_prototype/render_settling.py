"""Render actual pile-only recorded states, without stepping physics."""
import argparse,json,os,subprocess
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','egl')
import mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont

def render(folder):
    folder=Path(folder)
    with np.load(folder/'motion.npz') as archive:a={k:archive[k] for k in archive.files}
    m=mujoco.MjModel.from_binary_path(str(folder/'compiled_model.mjb'));d=mujoco.MjData(m)
    r=mujoco.Renderer(m,height=720,width=960);cam=mujoco.MjvCamera()
    cam.lookat[:]=[16.3,-2.5,.15];cam.distance=8.;cam.elevation=-32;cam.azimuth=125
    wide=mujoco.MjvCamera();wide.lookat[:]=np.mean([a['xyz'].min(axis=(0,1)),a['xyz'].max(axis=(0,1))],axis=0)
    wide.distance=float(np.ptp(a['xyz'][:,:,:2],axis=(0,1)).max()*1.7);wide.azimuth=0;wide.elevation=-75
    font=ImageFont.truetype('DejaVuSansMono.ttf',15);title=ImageFont.truetype('DejaVuSansMono.ttf',17)
    bodies=np.arange(1,m.nbody);geoms=np.array([np.flatnonzero(m.geom_bodyid==b)[0] for b in bodies])
    out=folder/'replay.mp4'
    with subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','25','-i','-','-an','-c:v','libx264','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE) as proc:
        for i,row in enumerate(a['rows']):
            d.qpos[:]=a['qpos'][i];d.qvel[:]=a['qvel'][i];mujoco.mj_kinematics(m,d)
            moving=np.linalg.norm(a['linear_velocity'][i],axis=1)>.01
            m.geom_rgba[geoms]=[.48,.43,.33,1];m.geom_rgba[geoms[moving]]=[.95,.42,.13,1]
            r.update_scene(d,cam);frame=Image.new('RGB',(1280,720),(18,23,30));frame.paste(Image.fromarray(r.render()),(0,0));draw=ImageDraw.Draw(frame)
            draw.rectangle((0,0,1280,65),fill=(18,23,30))
            draw.text((15,10),'PILE-ONLY DIAGNOSTIC | NO LOADER | UNCALIBRATED',font=title,fill='white')
            draw.text((15,37),'Recorded physics replay 1x | unchanged CAT pile/contact settings | orange: speed > 10 mm/s',font=font,fill=(255,197,84))
            lines=[f'Time: {row[0]:.2f} s',f'{len(a["mass"])} coarse spheres',f'Mass: {a["mass"].sum():.1f} kg',f'Height: {row[1]:.3f} m',
                f'Speed p95: {row[2]:.4f} m/s',f'Moving mass: {row[3]*100:.1f} %','',
                'Load-bearing contacts',f'Grain / grain: {int(row[4])}',f'Grain / floor: {int(row[5])}',f'Mean neighbors: {row[7]:.2f}',
                f'No grain neighbor: {100*row[6]:.1f} %','',f'Kinetic energy: {row[8]:.3f} J',
                f'Peak normal: {row[9]:.1f} N',f'Max overlap: {1000*row[10]:.2f} mm','',
                'No filling or payload model','No bank/failure-zone model','Not gravel calibration']
            for k,line in enumerate(lines):draw.text((970,90+27*k),line,font=font,fill=(221,228,235))
            r.update_scene(d,wide);overview=Image.fromarray(r.render()).resize((300,225))
            frame.paste(overview,(15,480));draw.rectangle((15,455,315,480),fill=(18,23,30))
            draw.text((22,458),'Wide view: all grains',font=font,fill='white')
            proc.stdin.write(frame.tobytes())
            if i in (0,200,len(a['rows'])-1):frame.save(folder/f'frame_{i:04d}.png')
        proc.stdin.close();assert proc.wait()==0
    r.close();print(out)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');render(p.parse_args().folder)
