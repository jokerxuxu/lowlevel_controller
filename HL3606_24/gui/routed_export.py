"""Blender background exporter. Read only. Coordinates in world metres."""
import bpy as b, sys, json, os
from pathlib import Path
import numpy as np
out = Path(sys.argv[-1])
if b.context.object and b.context.object.mode == 'EDIT':
    b.ops.object.mode_set(mode='OBJECT')
b.context.view_layer.update()
scale = b.context.scene.unit_settings.scale_length
axes, paths, parts = {}, {}, {}
for o in b.data.collections['08 Joint axes'].objects:
    axes[o.name] = dict(parent=o.parent.name, child=o['moving_body'],
                        xyz=(np.array(o.matrix_world.translation)*scale).tolist(),
                        axis=list(o.matrix_world.to_3x3().col[2].normalized()))
for o in b.context.scene.objects:
    if o.type=='CURVE' and o.name.startswith(('T1_', 'T2_', 'T3_', 'T4_', 'T5_')):
        t, digit = o.name.split('_')[:2]
        pts=o.data.splines[0]
        assert len(o.data.splines)==1 and pts.type=='POLY'
        owners=['palm']*len(pts.points)
        for m in o.modifiers:
            if m.type!='HOOK' or not m.object:
                raise ValueError(o.name+' needs bone hooks')
            for i in m.vertex_indices:
                owners[i]=m.object.name
        paths[digit[0]+'_'+t]=dict(points=[list((o.matrix_world@p.co.xyz)*scale) for p in pts.points],
                                   owners=owners,color=list(o.color))
    if o.type!='MESH' or not o.name.startswith(('H','F')):
        continue
    # Flexible connector surfaces are not rigid bodies.
    if o.name.startswith('H') and int(o.name[1:3])>17:
        continue
    obj=o.evaluated_get(b.context.evaluated_depsgraph_get())
    mesh=obj.to_mesh()
    mesh.calc_loop_triangles()
    verts=np.array([list(obj.matrix_world@v.co) for v in mesh.vertices])*scale
    faces=np.array([t.vertices[:] for t in mesh.loop_triangles])
    center=verts.mean(0)
    tri=(verts-center)[faces]
    records=np.zeros(len(tri),dtype=[('normal','<f4',3),('tri','<f4',(3,3)),('attr','<u2')])
    records['tri']=tri
    with (out/(o.name+'.stl')).open('wb') as f:
        f.write(bytes(80)+len(tri).to_bytes(4,'little'))
        records.tofile(f)
    parts[o.name]=dict(center=center.tolist(),cov=np.cov(verts.T).tolist(),color=list(o.color))
    obj.to_mesh_clear()
(out/'geometry.json').write_text(json.dumps(dict(axes=axes,paths=paths,parts=parts)))
sys.stdout.flush()
os._exit(0)
