import bpy,csv
from mathutils import Vector
with open(bpy.path.abspath('//tendon_routes.csv'),'w',newline='') as f:
 w=csv.writer(f);w.writerow(['path','spline','point','x_mm','y_mm','z_mm','length_to_point_mm'])
 for o in sorted(bpy.context.scene.objects,key=lambda ob:ob.name):
  if o.type!='CURVE' or not o.name.startswith(('T1_','T2_','T3_','T4_','T5_')):continue
  for j,l in enumerate(o.data.splines):
   assert l.type=='POLY'
   length=0
   for i,a in enumerate(l.points):
    p=o.matrix_world@a.co.xyz
    if i:length+=(p-prev).length
    w.writerow([o.name,j,i,*p,length]);prev=p
