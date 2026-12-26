from pathlib import Path
import sys, json, math, zipfile
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parents[1]/'tmp'/'cad-libs'))
import manifold3d as md
import trimesh
def box(x,y,z,a,b,c):return md.Manifold.cube((a,b,c)).translate((x,y,z))
def cyl(x,y,z,r,h):return md.Manifold.cylinder(h,r,quality=40).translate((x,y,z))
def yhole(x,y,z,r,h):return md.Manifold.cylinder(h,r,quality=40).rotate((-90,0,0)).translate((x,y,z))
def rounded(x,y,z,a,b,c,r):
    s=box(x+r,y,z,a-2*r,b,c)+box(x,y+r,z,a,b-2*r,c)
    for dx in (r,a-r):
        for dy in (r,b-r):s+=cyl(x+dx,y+dy,z,r,c)
    return s
def ring(x,y,z,a,b,c,t):return box(x,y,z,a,b,c)-box(x+t,y+t,z-.01,a-2*t,b-2*t,c+.02)



# X from USB toward antenna, Y toward harness. Z up.
L,D,H=95,60,34
P,Z=30.5,29.8
windows=[(P+k*2.54,w) for k,w in [(0,4),(6.5,7),(10,4),(16.5,12),(20,4)]]
base=rounded(0,0,0,L,D,H,4)-rounded(2,2,2,91,56,34,2)
coupon=box(24,58,22,62,2,12)+box(24,53,22,62,7,1.6)
for x,w in windows:
 cut=box(x-w/2,57,Z-3,w,5,6)
 base-=cut
 coupon-=cut
coupon-=box(25,52,21,2,4,4)
coupon=coupon.translate((-24,-53,-22))
# buzzer seat and button rails
base-=yhole(22, -1,12,6.55,5)
base-=yhole(66,-1,12,3.7,5)
for x in [15,38]:base+=box(x,1.9,1.9,8,12,3.2)
for x in [58.4,72.4]:base+=box(x,1.9,1.9,1.2,5,17)
base+=box(59,1.9,1.9,14,5,3.7)
for x in [60,69]:base+=box(x,6.25,1.9,3,1.5,16)
# battery stops and lane
for x in [14,54]:
 for y in [14.8,39.6]:base+=box(x,y,1.9,14,1,7)
for x in [7,77.6]:base+=box(x,18,1.9,1,7,5)
# horizontal charging port, sliding carrier shelf
base-=box(92,20,5,5,18,10)
base+=box(80,19,1.9,13.2,20,3.1)
# ESP low guide, open along X
for x in [32,66]:
 base+=box(x,42,1.9,12,16.1,1.1)
 base+=box(x,42,1.9,12,1.3,6)
lip=rounded(2.35,2.35,34,90.3,55.3,2,2)-rounded(3.75,3.75,34,87.5,52.5,3,1)
# print lid exterior down. Interrupt rim at connectors and headers.
lid=rounded(0,0,0,L,D,2,4)
for x,y,a,b in [(3,3,14,1.4),(76,3,16,1.4),(5,56.2,13,1.4),(2.4,8,1.4,12),(2.4,38,1.4,12),(91.2,7,1.4,10),(91.2,37,1.4,5)]:
 lid+=box(x,y,1.9,a,b,2.1)
for x in [45,53,61]:
 lid+=cyl(x,32,1.9,2.9,1.1)
 lid-=cyl(x,32,-1,1.75,6)
env={'shell':base,'lid':lid.mirror((0,0,1)).translate((0,0,36)),'esp':box(29,44,3,63.4,13.4,28.2),'battery':box(9,16,2.5,68,23,23),'switch':box(60,2,6,12,3.8,12)+yhole(66,-2.1,12,3.35,4.1),'buzzer':box(15.5,12.1,5.5,31.9,2.5,13)+yhole(22,2,12,6.1,10.1),'charge':box(80,22,5,13,14,9)}
for i in [0,6,7,10,15,16,17,18,20]:
 env[str(i)]=box(P+i*2.54-1.27,57.5,Z-1.27,2.54,12,2.54)
checks={}
from itertools import combinations
for (a,u),(b,v) in combinations(env.items(),2):
    vol=abs((u^v).volume())
    assert vol<.001,(a,b,vol)
    checks[a+' / '+b]=round(vol,4)

parts={'A6-base':base,'A6-lid':lid.mirror((0,1,0)).translate((0,60,0)),'A6-test':coupon}
def tm(s):
    m=s.to_mesh();return trimesh.Trimesh(vertices=np.array(m.vert_properties)[:,:3],faces=np.array(m.tri_verts),process=True)
report={}; render_parts=[]
colors={'base':'#b9c9c6','lid-led3':'#d3ded8','button-bridge':'#7e9b8a','battery-keeper':'#7e9b8a'}
for name,s in parts.items():
    mesh=tm(s);mesh.export(ROOT/(name+'.stl'))
    # Validate the exported/reloaded STL as delivered, not only the CAD solid.
    check=trimesh.load(ROOT/(name+'.stl'),force='mesh',process=True)
    if not(check.is_watertight and check.is_winding_consistent and check.volume>0):raise RuntimeError(f'Invalid mesh: {name}')
    parents=list(range(len(check.vertices)))
    def find(a):
        while parents[a]!=a:
            parents[a]=parents[parents[a]];a=parents[a]
        return a
    for a,b,c in check.faces:
        parents[find(int(b))]=find(int(a));parents[find(int(c))]=find(int(a))
    bodies=len({find(i) for i in range(len(parents))})
    report[name]={'triangles':len(check.faces),'watertight':bool(check.is_watertight),'consistent_winding':bool(check.is_winding_consistent),'bounds_mm':check.extents.round(3).tolist(),'volume_mm3':round(check.volume,2),'connected_bodies':bodies}
    if bodies!=1:raise RuntimeError(f'Disconnected printed part: {name}, {bodies}')


report['intersection_mm3']=checks
(ROOT/'checks.json').write_text(json.dumps(report,indent=2))
import xml.etree.ElementTree as ET
ns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
model=ET.Element('model',{'unit':'millimeter','xml:lang':'en-US','xmlns':ns})
resources=ET.SubElement(model,'resources');build=ET.SubElement(model,'build')
layout=[('A6-base',0,0),('A6-lid',0,68),('A6-test',0,136)]
for i,(name,dx,dy) in enumerate(layout,1):
    mesh=tm(parts[name]);obj=ET.SubElement(resources,'object',{'id':str(i),'type':'model','name':name});em=ET.SubElement(obj,'mesh');vs=ET.SubElement(em,'vertices');ts=ET.SubElement(em,'triangles')
    for x,y,z in mesh.vertices:ET.SubElement(vs,'vertex',{'x':f'{x:.6f}','y':f'{y:.6f}','z':f'{z:.6f}'})
    for a,b,c in mesh.faces:ET.SubElement(ts,'triangle',{'v1':str(a),'v2':str(b),'v3':str(c)})
    ET.SubElement(build,'item',{'objectid':str(i),'transform':f'1 0 0 0 1 0 0 0 1 {dx} {dy} 0'})
with zipfile.ZipFile(ROOT/'A6.3mf','w',zipfile.ZIP_DEFLATED) as zz:
    zz.writestr('3D/3dmodel.model',ET.tostring(model,encoding='utf-8',xml_declaration=True))
    zz.writestr('[Content_Types].xml','<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    zz.writestr('_rels/.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')




