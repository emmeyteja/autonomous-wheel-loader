"""Discrete static sphere sweeps through the existing convex bucket mouth."""
import argparse,copy,json
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from .paths import ASSET_ROOT as BASE, RUN_ROOT

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=RUN_ROOT/'bucket_entry_audit');args=p.parse_args()
    out=args.output;out.mkdir(parents=True,exist_ok=False)
    source=ET.parse(BASE/'loaded_model.xml').getroot();root=ET.Element('mujoco')
    root.append(copy.deepcopy(source.find('compiler')))
    assets=ET.SubElement(root,'asset')
    for node in source.find('asset'):
        if node.tag=='mesh' and node.get('name','').startswith('bucket_convex_'):assets.append(copy.deepcopy(node))
    world=ET.SubElement(root,'worldbody');bucket=ET.SubElement(world,'body',name='bucket')
    original=source.find('.//body[@name="bucket"]')
    for node in original.findall('geom'):
        if node.get('name','').startswith('bucket_convex_'):bucket.append(copy.deepcopy(node))
    radius=.10
    sphere=ET.SubElement(world,'body',name='probe',pos='2 0 0');ET.SubElement(sphere,'freejoint')
    ET.SubElement(sphere,'geom',type='sphere',size=str(radius),mass='1',name='probe_geom')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m)
    cavity=np.load(BASE/'cavity_reference.npz');polygon=cavity['polygon_xz'];lip,upper=polygon[0],polygon[-1]
    tangent=upper-lip;outward=np.array([tangent[1],-tangent[0]]);outward/=np.linalg.norm(outward)
    paths=[];fig,axes=plt.subplots(1,3,figsize=(12,4))
    for ax,y in zip(axes,[-1.,0.,1.]):
        ax.plot(*np.vstack([polygon,polygon[0]]).T,color='black',label='Recovered cavity section')
        for fraction in [.25,.5,.75]:
            centre=lip+fraction*tangent;offsets=np.linspace(.35,-.45,81);points=centre+offsets[:,None]*outward
            blocked=[];depth=[]
            for x,z in points:
                d.qpos[:3]=[x,y,z];d.qpos[3:]=[1,0,0,0];mujoco.mj_forward(m,d)
                worst=min([float(c.dist) for c in d.contact],default=0.)
                blocked.append(worst< -1e-6);depth.append(max(0.,-worst))
            blocked=np.array(blocked)
            ax.scatter(points[:,0],points[:,1],c=np.where(blocked,'#bd4c36','#388a69'),s=8)
            paths.append({'y_m':y,'mouth_fraction':fraction,'sample_spacing_m':.01,'sphere_radius_m':radius,
                'collision_samples':int(blocked.sum()),'total_samples':len(blocked),'all_samples_clear':bool(not blocked.any()),
                'max_collision_penetration_m':max(depth)})
        ax.set(title=f'Slice Y={y:+.1f} m',xlabel='Bucket-local X / m',ylabel='Bucket-local Z / m');ax.set_aspect('equal');ax.grid(alpha=.2)
    fig.suptitle('Static bucket entrance probes — green clear / red intersecting collision hull')
    fig.tight_layout();fig.savefig(out/'entry_sweeps.png',dpi=160);plt.close(fig)
    result={'method':'Native MuJoCo static collision queries, existing 128 convex bucket hulls, 0.10m sphere, nine straight entrance paths; no physical integration',
        'clear_paths':sum(p['all_samples_clear'] for p in paths),'paths':paths,
        'limitations':['Discrete 10mm sampling is not continuous collision proof','Recovered cavity landmarks are estimates','Clear geometric entry does not demonstrate acquisition or explain all scoop failures','No changes to bucket shape or collision hulls']}
    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
