"""Compile the saved Hand Blender scene into a fixed-wrist MuJoCo model."""
import json, os, shutil, subprocess, sys, tempfile
import xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
import mujoco as mj

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
PROFILE=HERE/'routed_profile.json'
DIGITS=['Index','Middle','Ring','Little','Thumb']

def vec(a):
    return ' '.join(f'{x:.11g}' for x in a)

def add(parent,tag,**kw):
    return E.SubElement(parent,tag,{k:str(v) for k,v in kw.items()})

def build(out,cfg):
    d=json.loads((out/'geometry.json').read_text())
    axes=d['axes']
    root=E.Element('mujoco',model='Hand routed')
    add(root,'compiler',angle='degree',autolimits='true')
    add(root,'option',timestep=cfg['timestep'],gravity=vec(cfg['gravity']),integrator='implicitfast',jacobian='dense')
    visual=add(root,'visual')
    add(visual,'headlight',ambient='.54 .54 .54',diffuse='.65 .65 .65')
    add(root,'statistic',center='0 0 .21',extent='.47')
    asset=add(root,'asset')
    world=add(root,'worldbody')
    add(world,'light',pos='.25 .4 .6',dir='-.3 -.5 -1')
    bodies={'palm':add(world,'body',name='palm')}
    pos={'palm':np.zeros(3)}
    wraps={}
    for digit in DIGITS:
        parent='palm'
        for h,jn in enumerate(['CMC','MCP','IP'] if digit=='Thumb' else ['MCP','PIP','DIP']):
            key=digit+'_'+jn
            a=axes[key+'_FE']
            code=digit[0]+'_'+jn
            opt=cfg['joint_overrides'].get(code,{})
            child=a['child']
            assert a['parent']==('H02_01' if h==0 else parent)
            center=np.array(a['xyz'])+np.array(opt.get('offset_mm',[0]*3))*.001
            axis=np.array(a['axis'])
            pos[child]=center
            body=bodies[child]=add(bodies[parent],'body',name=child,pos=vec(center-pos[parent]))
            for mode in (['AA','FE'] if h==0 else ['FE']):
                name=code+('_sway' if mode=='AA' else '')
                direction=axes[key+'_'+mode]['axis']
                add(body,'joint',name=name,type='hinge',axis=vec(direction),
                    range=vec(cfg['limits_deg']['sway' if mode=='AA' else jn]),
                    damping=opt.get('damping',cfg['damping']),stiffness=opt.get('stiffness',cfg['stiffness']),
                    armature=cfg['armature'])
            info=d['parts'][child]
            mass=opt.get('mass_g',cfg['mass_g'][h])*.001
            cov=np.array(info['cov'])
            I=mass*(np.eye(3)*np.trace(cov)-cov)
            add(body,'inertial',pos=vec(info['center']-center),mass=mass,
                fullinertia=vec([*np.diag(I),I[0,1],I[0,2],I[1,2]]))
            radius=opt.get('radius_mm',cfg['wrap_mm'][h])*.001
            sphere=opt.get('shape','sphere' if h==0 else 'cylinder')=='sphere'
            add(bodies[parent],'geom',type='sphere' if sphere else 'cylinder',name=code+'_wrap',
                pos=vec(center-pos[parent]),zaxis=vec(axis),size=vec([radius] if sphere else [radius,.007]),
                contype=0,conaffinity=0,group=3,rgba='.2 .7 1 .2')
            wraps[child]=(parent,center,axis,radius,sphere,code)
            parent=child
    for name,info in d['parts'].items():
        owner=name if name in bodies else 'palm'
        add(asset,'mesh',name=name,file=name+'.stl',inertia='shell')
        add(bodies[owner],'geom',name=name,type='mesh',mesh=name,pos=vec(np.array(info['center'])-pos[owner]),
            rgba=vec(info['color']),contype=0,conaffinity=0,group=1)
    tendons=add(root,'tendon')
    motors=add(root,'actuator')
    for digit in DIGITS:
        for t in range(1,5 if digit=='Thumb' else 6):
            name=digit[0]+'_T'+str(t)
            info=d['paths'][name]
            p=np.array(info['points'])
            owners=info['owners']
            via={}
            skip=set()
            for j in range(1,len(p)):
                child=owners[j]
                if child==owners[j-1]:continue
                parent,c,u,r,sphere,code=wraps[child]
                if owners[j-1]!=parent:raise ValueError(name+' check Blender Hook groups')
                opt_span=cfg['joint_overrides'].get(code,{}).get('span',2.85)
                delta=p-c
                radial=delta if sphere else delta-np.outer(delta@u,u)
                dist=np.linalg.norm(radial,axis=1)
                left,right=j-1,j
                # Retain guide exits beyond each articular surface, release the intervening polyline.
                while left>0 and owners[left-1]==parent and np.linalg.norm(delta[left])<opt_span*r:left-=1
                while right<len(p)-1 and owners[right+1]==child and np.linalg.norm(delta[right])<opt_span*r:right+=1
                if left in skip or min(dist[left],dist[right])<=r:
                    raise ValueError(f'{name} {code}: invalid wrap radius or overlapping guide windows')
                skip.update(range(left+1,right))
                v=radial[j-1]+radial[j]
                side=name+'_'+code+'_side'
                add(bodies[parent],'site',name=side,pos=vec(c-pos[parent]+1.3*r*v/np.linalg.norm(v)),size='.0002',group=4)
                via[right]=(code+'_wrap',side)
            tendon=add(tendons,'spatial',name=name,width='.00023',rgba=vec(info['color']))
            for j,owner in enumerate(owners):
                if j in skip:continue
                if j in via:add(tendon,'geom',geom=via[j][0],sidesite=via[j][1])
                site=f'{name}_{j}'
                add(bodies[owner],'site',name=site,pos=vec(p[j]-pos[owner]),size='.00015',group=4)
                add(tendon,'site',site=site)
            add(motors,'motor',name=name,tendon=name,gear=-1,ctrllimited='true',ctrlrange=vec([0,cfg['tension_limit_N']]))
    E.indent(root)
    xml=out/'hand.xml'
    E.ElementTree(root).write(xml)
    m=mj.MjModel.from_xml_path(str(xml))
    assert (m.nq,m.ntendon,m.nu)==(20,24,24)
    data=mj.MjData(m)
    mj.mj_forward(m,data)
    if any(m.actuator_trnid[i,0]!=i for i in range(m.nu)):
        raise ValueError('Tension order mismatch')
    if not np.all(np.isfinite(data.ten_length)) or np.min(data.ten_length)<=0:
        raise ValueError('Invalid neutral tendon length')
    print('neutral mm',np.round(data.ten_length*1000,2))
    J=np.zeros((24,20))
    mj.mju_sparse2dense(J,data.ten_J,m.ten_J_rownnz,m.ten_J_rowadr,m.ten_J_colind)
    print('index moment arms mm',np.round(-J[:5,:4]*1000,2))

    # Reject abrupt jumps before replacing a working model.
    rng=np.random.default_rng(45)
    peak=0.
    for _ in range(4000):
        q=rng.uniform(*m.jnt_range.T)
        data.qpos[:]=q
        mj.mj_fwdPosition(m,data)
        original=data.ten_length.copy()
        data.qpos[:]=np.clip(q+rng.uniform(-.005,.005,m.nq),*m.jnt_range.T)
        mj.mj_fwdPosition(m,data)
        delta=abs(data.ten_length-original)*1000
        peak=max(peak,delta.max())
        if not np.isfinite(delta).all() or delta.max()>.4:
            raise ValueError('Check wrap geometry: '+m.tendon(int(delta.argmax())).name)
    print('4000 paired poses, largest change (mm)',peak)

if __name__=='__main__':
    cfg=json.loads(PROFILE.read_text())
    dest=(HERE/cfg['model']).resolve().parent
    dest.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        out=Path(tmp)
        if '--parameters-only' in sys.argv:
            for p in [dest/'geometry.json',*dest.glob('*.stl')]:shutil.copy(p,out)
        else:
            exe=os.environ.get('BLENDER') or shutil.which('blender')
            if not exe:
                raise SystemExit('Set BLENDER to the Blender executable or add blender to PATH.')
            subprocess.run([exe,'-b',str(dest.parent/'hand.blend'),'--python-exit-code','1','-P',str(HERE/'routed_export.py'),'--',tmp],check=True)
        build(out,cfg)
        for p in sorted(out.iterdir(),key=lambda p:p.suffix=='.xml'):p.replace(dest/p.name)
    print(dest/'hand.xml')
