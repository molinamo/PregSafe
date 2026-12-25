from pathlib import Path
import sys, json, math, zipfile
import numpy as np
ROOT=Path(__file__).resolve().parent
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


# A5. mm. Battery side y=0, button x=0. Open tray.
W,D,H=85.5,49.5,33
base=rounded(0,0,0,W,D,H,3.5)-rounded(2,2,2,W-4,D-4,H,1.5)
def cross(x,y,z,r,h):return cyl(0,0,0,r,h).rotate((0,90,0)).translate((x,y,z))

# Button upper tier, buzzer lower tier. Recess the nose into the left wall.
base-=cross(-1,10,25,3.7,4)
base-=cross(-1,14,9.5,6.6,4)
base+=box(1.9,3.5,1.9,5,1.5,17)
base+=box(1.9,3.5,17.8,5,13,1)
for y in (2.65,16.4):base+=box(1.9,y,18,4,1,13)
base-=box(19,-1,26,14,4,9)
base-=box(81,14,25.8,6,9,9)
for x in [17,56]:base+=box(x,25.65,1.9,15,1,6)
for x in [79.6,]:base+=box(x,28,1.9,1,11,5)
for x in [18,40,64]:base+=box(x,40.45,1.9,7,1.2,5)

base+=box(11,8,1.9,2.2,29,1.1)

env={'battery':box(15,2.5,2.5,68,23,23),'ESP':box(15,26.8,2.5,63.4,13.4,28.2),'buzzer':box(10.5,7.5,3,2.5,31.9,13)+cross(.4,14,9.5,6.1,10.1),'pins':box(6,39.4,5,7,7.5,9),'button':box(2,4,19,3.8,12,12)+cross(-2.1,10,25,3.35,4.1),'charge':box(19.5,0,26.2,13,13,6.5),'exit':box(70,15,26,17,7,6)}
for x in [26,43,60]:
    base-=yhole(x,47,22,1.75,4)
    env['led'+str(x)]=yhole(x,41,22,2.2,6.5)+yhole(x,47.5,22,1.5,3)
    env['R'+str(x)]=box(x+3,42,6,4.5,5,13)
    for u in [x+1.7,x+7.8]:base+=box(u,42,1.9,1,5.6,16)
checks={}
from itertools import combinations
for (a,u),(b,v) in combinations(dict(base=base,**env).items(),2):
    vol=abs((u^v).volume())
    assert vol<.001,(a,b,vol)
    checks[a+' / '+b]=round(vol,4)
parts={'A5-open':base}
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
layout=[('A5-open',0,0)]
for i,(name,dx,dy) in enumerate(layout,1):
    mesh=tm(parts[name]);obj=ET.SubElement(resources,'object',{'id':str(i),'type':'model','name':name});em=ET.SubElement(obj,'mesh');vs=ET.SubElement(em,'vertices');ts=ET.SubElement(em,'triangles')
    for x,y,z in mesh.vertices:ET.SubElement(vs,'vertex',{'x':f'{x:.6f}','y':f'{y:.6f}','z':f'{z:.6f}'})
    for a,b,c in mesh.faces:ET.SubElement(ts,'triangle',{'v1':str(a),'v2':str(b),'v3':str(c)})
    ET.SubElement(build,'item',{'objectid':str(i),'transform':f'1 0 0 0 1 0 0 0 1 {dx} {dy} 0'})
with zipfile.ZipFile(ROOT/'A5-open.3mf','w',zipfile.ZIP_DEFLATED) as zz:
    zz.writestr('3D/3dmodel.model',ET.tostring(model,encoding='utf-8',xml_declaration=True))
    zz.writestr('[Content_Types].xml','<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    zz.writestr('_rels/.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')



