import numpy as np
def read(f):
 return np.fromfile(f,dtype='3f4,(3,3)f4,u2',offset=84)['f1'].astype(float)
import xml.etree.ElementTree as ET
import mujoco as mj
from pathlib import Path
import os
os.chdir(Path(__file__).resolve().parent)
root=ET.parse('hand.xml').getroot()
model=mj.MjModel.from_xml_path('hand.xml')
d=mj.MjData(model)
mj.mj_forward(model,d)
def lines(t):
    while len(t):
        for n in range(36,len(t)+1,20):
            if np.array_equal(t[n-16,0],t[0,0]) and np.array_equal(t[n-15,0],t[0,0]):
                break
        else: raise ValueError(len(t))
        rings=t[:(n-16)//2].reshape(-1,10,3,3)
        p=np.vstack([rings[:,:,0].mean(1),rings[-1,:,2].mean(0)])
        yield p
        t=t[n:]
paths={}
for body in root.iter('body'):
    for g in body.findall('geom'):
        name=g.get('name','')
        if name.startswith('tendon_'):
            body.remove(g)
            paths[name[7:]]=[(body,p@d.body(body.get('name')).xmat.reshape(3,3).T+d.body(body.get('name')).xpos*1000) for p in lines(read('meshes/'+name+'.stl'))]
# Match touching centreline endpoints before making free spans across joints.
routes={}
dist=np.linalg.norm
for key in list(paths):
    if not key.startswith('id'): continue
    _,finger,j,*_,kind=key.split('_')
    idx={'radial':1,'ulnar':2,'mcp':3,'dip':4,'pip':5}
    number=idx.get(kind,idx.get(j))
    bones=['proximal','middle','distal'][:{'mcp':1,'pip':2,'dip':3,'side':1}[j]] if finger!='thumb' else ['metacarpal','proximal'][:1+(j=='mcp')]
    if finger=='thumb':
        number={('cmc','flex'):1,('mcp','ext'):2,('mcp','flex'):3,('cmc','ext'):4}[j,kind]
    chain=paths[key]
    for bone in ['wrist_base','palm']+[finger+'_'+b for b in bones]:
        options=paths[bone+'_'+kind]
        gap,i=min((dist(p[0]-chain[-1][1][-1]),i) for i,(body,p) in enumerate(options))
        assert gap<.01,(key,bone,gap)
        chain.append(options.pop(i))
    routes[finger[0].upper()+'_T'+str(number)]=key,chain
assert not any(v for k,v in paths.items() if not k.startswith('id'))
for mesh in list(root.find('asset')):
    if mesh.get('name','').startswith('tendon_'):root.find('asset').remove(mesh)
ET.SubElement(root,'option',gravity='0 0 0',timestep='.001',integrator='implicitfast',jacobian='dense')
palm=root.find(".//body[@name='palm']")
thumb=palm.find("body[@name='thumb_metacarpal']")
palm.remove(thumb)
palm.append(thumb)
for j in root.iter('joint'):
    f,a=j.get('name').split('_')
    if f!='wrist':
        j.set('name',f[0].upper()+'_'+('MCP_sway' if a=='side' else a.upper()))
        if a=='side':j.set('axis',' '.join(str(-float(x)) for x in j.get('axis').split()))
    j.attrib.update(damping='.002',armature='.00002',stiffness='.003')
tend=ET.SubElement(root,'tendon')
act=ET.SubElement(root,'actuator')
def trim(p,length):
    s=np.r_[0,np.cumsum(dist(np.diff(p,axis=0),axis=1))]
    u=min(length,s[-1]*.43)
    return np.vstack([[np.interp(u,s,x) for x in p.T],p[s>u]])
def simplify(p):
    if len(p)<3:return p
    v=p[-1]-p[0]
    e=dist(p-p[0]-np.outer(np.clip((p-p[0])@v/max(v@v,1e-12),0,1),v),axis=1)
    i=e.argmax()
    if e[i]<.04:return p[[0,-1]]
    return np.vstack([simplify(p[:i+1])[:-1],simplify(p[i:])])
for name in sorted(routes,key=lambda n:('IMRLT'.index(n[0]),n)):
    key,chain=routes[name]
    color=dict(flex='1 .45 .05 1',ext='.1 .55 1 1',ulnar='.2 1 .45 1',radial='.8 .3 1 1')
    t=ET.SubElement(tend,'spatial',name=name,width='.00015',rgba=color[key.split('_')[-1]])
    ET.SubElement(act,'motor',name=name,tendon=name,gear='-1',ctrlrange='0 5',ctrllimited='true')
    for i,(body,p) in enumerate(chain):
        if i>=2:p=trim(p,14 if i==3 and name[0]!="T" and name[-1]=="4" else 8)
        if 1<=i<len(chain)-1:p=trim(p[::-1],14 if i==2 and name[0]!="T" and name[-1]=="4" else 8)[::-1]
        if i==1:p=p[1:]
        for x in simplify(p):
            local=(x*.001-d.body(body.get('name')).xpos)@d.body(body.get('name')).xmat.reshape(3,3)
            label=name+'_'+str(len(t))
            ET.SubElement(body,'site',name=label,pos=' '.join(map(str,local)),size='.0001',rgba='0 0 0 0')
            ET.SubElement(t,'site',site=label)
def save(file):
    ET.indent(root)
    ET.ElementTree(root).write(file)
    m=mj.MjModel.from_xml_path(file)
    data=mj.MjData(m)
    mj.mj_forward(m,data)
save('routed.xml')
# Fixed wrist variant for the old 20-element joint vector. The missing
# thumb sway channel is a locked, disconnected coordinate with no tendon.
for b in root.iter('body'):
    for j in b.findall('joint'):
        if j.get('name').startswith('wrist_'):b.remove(j)
slot=ET.Element('body',name='unused_thumb_channel')
palm.insert(list(palm).index(thumb),slot)
ET.SubElement(slot,'inertial',pos='0 0 0',mass='.000001',diaginertia='1e-9 1e-9 1e-9')
ET.SubElement(slot,'joint',name='T_CMC_sway',range='-1e-8 1e-8',armature='.00002',damping='.002')
ET.SubElement(ET.SubElement(root,'equality'),'joint',joint1='T_CMC_sway',polycoef='0 0 0 0 0')
save('compatible.xml')
import json
for name in ['compatible','routed']:
    cfg=dict(model=name+'.xml',simulation_only=True,verified_sha256=None,motors=[],tendon_N_m=650,tendon_Ns_m=1.5,preload_N=.1,tension_limit_N=5)
    Path(name+'_profile.json').write_text(json.dumps(cfg,indent=2))
Path('channels.csv').write_text('channel,source,original_mesh_length_mm\n'+''.join(f'{k},{routes[k][0]},{sum(dist(np.diff(p,axis=0),axis=1).sum() for b,p in routes[k][1]):.4f}\n' for k in [t.get('name') for t in tend]))
