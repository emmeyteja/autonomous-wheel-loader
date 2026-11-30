"""Render recorded isolated contact states; no synthetic trajectories."""
import argparse,json,subprocess
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image,ImageDraw,ImageFont


def render(root):
    font=ImageFont.truetype('DejaVuSans.ttf',18);large=ImageFont.truetype('DejaVuSans.ttf',24)
    kinds=['ground','pair','bucket','bed'];items=[]
    for kind in kinds:
        folder=root/f'{kind}_2000us_r0';m=mujoco.MjModel.from_binary_path(str(folder/'compiled_model.mjb'));d=mujoco.MjData(m)
        states=np.load(folder/'motion.npz');result=json.loads((folder/'result.json').read_text())
        renderer=mujoco.Renderer(m,height=300,width=640);cam=mujoco.MjvCamera()
        mujoco.mj_forward(m,d);cam.lookat[:]=d.xpos[m.body('grain_0').id];cam.lookat[2]-=.08
        cam.distance=3.2 if kind=='bucket' else 2.2 if kind=='bed' else 1.3;cam.azimuth=100;cam.elevation=-25
        items.append((kind,m,d,states,result,renderer,cam))
    out=root/'isolated_contact_replay.mp4'
    proc=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','25','-i','-','-an','-c:v','libx264','-pix_fmt','yuv420p','-crf','20',str(out)],stdin=subprocess.PIPE)
    try:
        for index in range(151):
            t=index/25;frame=Image.new('RGB',(1280,720),(18,23,30));draw=ImageDraw.Draw(frame)
            draw.text((15,8),'ISOLATED CONTACT DIAGNOSTICS | Recorded native states, 1x',font=large,fill='white')
            draw.text((15,39),'No material calibration | static bucket | no continuum conversions | no friction changes',font=font,fill=(255,197,84))
            for panel,(kind,m,d,states,result,r,cam) in enumerate(items):
                x=(panel%2)*640;y=70+(panel//2)*320
                k=min(int(round(t/result['dt_s'])),len(states['qpos'])-1);d.qpos[:]=states['qpos'][k];mujoco.mj_forward(m,d)
                r.update_scene(d,cam);frame.paste(Image.fromarray(r.render()),(x,y));draw=ImageDraw.Draw(frame)
                draw.rectangle((x,y,x+640,y+52),fill=(18,23,30))
                ended=t>result['duration_s'];display_t=min(t,result['duration_s'])
                ratio=result['normal_restitution_ratio']
                draw.text((x+12,y+3),f'{kind.upper()} | t={display_t:.2f}s'+(' | final frame held' if ended else ''),font=font,fill='white')
                label='no separation in 2s' if result['sustained_contact_without_separation'] else f'normal rebound ratio: {ratio:.3f}' if ratio is not None else 'normal rebound: not measured'
                if kind=='bed':label=f'50 particles | final max speed {result["final_max_speed_m_s"]:.4f} m/s'
                draw.text((x+12,y+28),label,font=font,fill=(255,197,84))
            proc.stdin.write(frame.tobytes())
            if index in (5,25,50,150):frame.save(root/f'contact_frame_{index:04d}.png')
        proc.stdin.close()
        if proc.wait()!=0:raise RuntimeError('Video encoder failed')
    finally:
        for *_,r,cam in items:r.close()
    print(out)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);render(p.parse_args().root)
