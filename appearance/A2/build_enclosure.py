"""PregSafe enclosure A2. All coordinates mm, x right, y down in plan.
Run with Python 3.12 + numpy, manifold3d, trimesh. Reads adjacent parameters.json.
STLs are oriented on the print bed. No belt part is generated.
"""
from pathlib import Path
import sys, json, math, zipfile
import numpy as np
ROOT=Path(__file__).resolve().parent
import manifold3d as md
import trimesh
P=json.loads((ROOT/'parameters.json').read_text(encoding='utf-8'))
C=P['case']; E=P['esp32']; B=P['battery']; Z=P['buzzer']; K=P['button']; F=P['fit']; Q=P['charge_plate']
W,D,H,T,L=C['width'],C['depth'],C['base_height'],C['wall'],C['lid']
def box(x,y,z,a,b,c):return md.Manifold.cube((a,b,c)).translate((x,y,z))
def cyl(x,y,z,r,h):return md.Manifold.cylinder(h,r,quality=40).translate((x,y,z))
def yhole(x,y,z,r,h):return md.Manifold.cylinder(h,r,quality=40).rotate((-90,0,0)).translate((x,y,z))
def rounded(x,y,z,a,b,c,r):
    s=box(x+r,y,z,a-2*r,b,c)+box(x,y+r,z,a,b-2*r,c)
    for dx in (r,a-r):
        for dy in (r,b-r):s+=cyl(x+dx,y+dy,z,r,c)
    return s
def ring(x,y,z,a,b,c,t):return box(x,y,z,a,b,c)-box(x+t,y+t,z-.01,a-2*t,b-2*t,c+.02)
posts=[(5,5),(W-5,5),(5,D-5),(W-5,D-5)]

base=rounded(0,0,0,W,D,H,4)-rounded(T,T,C['floor'],W-2*T,D-2*T,H,2)
for x,y in posts:
    base+=cyl(x,y,C['floor']-.1,3.25,H-C['floor']+.1)
# No-hole ESP32: edge guides, very narrow shelves outside pin rows.
ex,ey,el,ew=E['x'],E['y'],E['length'],E['width']
pcb_bottom=E['pin_bottom_z']+E['total_height']-E['without_pins']
for yy in (ey-1.5,ey+ew+.4):
    base+=box(ex-1,yy,1.9,el+2,1.1,pcb_bottom+2.6-1.9)
for yy in (ey-.4,ey+ew-.65):
    for xx in (ex+5,ex+el-13):base+=box(xx,yy,1.9,8,1.05,pcb_bottom-1.9)
base+=box(ex-1.5,ey+4,1.9,1.1,ew-8,pcb_bottom+1.4-1.9)
# End stop at USB end leaves socket faces accessible after opening lid.
for yy in (ey-1.5,ey+ew-2.5):base+=box(ex+el+.4,yy,1.9,1.1,4,pcb_bottom+1.4-1.9)
# Battery guides surround its maximum envelope, without a tight clamp on the cell.
bx,by,bl,bw=B['x'],B['y'],B['length'],B['max_width']
for yy in (by-1.5,by+bw+.5):
    for xx in (bx+2,bx+bl-16):base+=box(xx,yy,1.9,14,1,2.6)
for xx in (bx-1.5,bx+bl+.5):base+=box(xx,by+6,1.9,1,bw-12,2.6)
for xx in (bx+10,bx+bl-14):base+=box(xx,by+2,1.9,4,bw-4,.7)
keeper_centers=[(43,40.8),(43,70.2)]
for x,y in keeper_centers:
    base+=cyl(x,y,1.9,2.35,26.2-1.9)
    base-=cyl(x,y,20.2,.8,7)
# Buzzer guide keeps the pins to the left, towards wiring gap.
zx,zy,zl,zw=Z['x'],Z['y'],Z['length_without_pins'],Z['width']
for yy in (zy-1.5,zy+zw+.5):base+=box(zx+1,yy,1.9,zl-2,1,4)
for xx in (zx+4,zx+zl-8):base+=box(xx,zy-0.3,1.9,4,zw+.6,Z['z']-1.9)
base+=box(zx+zl+.4,zy+2,1.9,1,zw-4,4)
# Right upper split-line cable notch. Lid closes the top of it.
base-=box(W-T-.1,P['fsr_exit']['y']-4,H-6,T+.2,8,6.2)
# Replaceable charge plate, fitted to inside of front (bottom in plan) wall.
base-=box(Q['x_center']-8,D-T-.1,Q['z_center']-5,16,T+.2,10)
for xx in (Q['x_center']-11,Q['x_center']+11):base-=yhole(xx,D-T-.2,Q['z_center'],1.15,T+.4)
for x,y in posts:base-=cyl(x,y,H-8,F['main_pilot']/2,8.1)

# Lid coordinates: exterior face on bed z=0, interior facing +z.
lid=rounded(0,0,0,W,D,L,4)
lip=rounded(2.3,2.3,L-.05,W-4.6,D-4.6,1.85,1.7)-rounded(3.5,3.5,L-.1,W-7,D-7,2,.5)
for x,y in posts:lip-=cyl(x,y,L-.2,3.6,3)
lip-=box(W-5,13,L-.2,6,10,3)
lid+=lip
for x,y in posts:
    lid-=cyl(x,y,-.1,F['main_screw_clearance']/2,L+.2)
    lid-=cyl(x,y,-.1,2.6,1.1)
# Recesses for battery-keeper screw heads, without increasing exterior height.
for x,y in keeper_centers:lid-=cyl(x,y,L-.8,2.4,.9)
# Button pocket and two screw posts support the retaining bridge.
kx,ky=K['x'],K['y']; kinner=12.5
pocket=ring(kx-7.45,ky-7.45,L-.05,14.9,14.9,3.85,1.2)
for xx in (kx-8,kx+5.8):pocket-=box(xx,ky-1.2,L+1,2.2,2.4,3.2)
lid+=pocket
for xx in (kx-10,kx+10):
    lid+=cyl(xx,ky,L-.05,2.5,4.05)
    lid-=cyl(xx,ky,L+.8,.8,3.3)
lid-=cyl(kx,ky,-.1,K['hole_diameter']/2,L+.2)
lid-=cyl(P['led']['x'],P['led']['y'],-.1,P['led']['hole_diameter']/2,L+.2)
# Broad sound grille over buzzer area; no guessed cylinder-center mounting hole.
for xx in (95,99,103,107,111,115):lid-=rounded(xx,51,-.1,1.6,8,L+.2,.7)

button_bridge=box(0,0,0,25,4,1.8)
for xx in (2.5,22.5):button_bridge-=cyl(xx,2,-.1,1.15,2)
keeper=rounded(0,0,0,6,34,2,2)
for yy in (2.3,31.7):keeper-=cyl(3,yy,-.1,1.15,2.2)

def plate(kind):
    s=rounded(0,0,0,26,16,2,1.5)
    for xx in (2,24):s-=cyl(xx,8,-.1,.8,2.2)
    if kind=='access':s-=rounded(13-5.4,8-2.6,-.1,10.8,5.2,2.2,1.5)
    if kind=='cable':s-=cyl(13,8,-.1,3,2.2)
    return s

coupon=(lid ^ box(6,6,-.1,43,25,10)).translate((-6,-6,0))
lid=lid.mirror((0,1,0)).translate((0,D,0))
parts={'base':base,'lid-led3':lid,'button-bridge':button_bridge,'battery-keeper':keeper,
       'charge-plate-blank':plate('blank'),'charge-plate-usbc-access':plate('access'),'charge-plate-cable6':plate('cable'),
       'fit-coupon':coupon}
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

def vis(name,solid,color,group):
    m=solid.to_mesh();render_parts.append({'name':name,'group':group,'color':color,'v':np.array(m.vert_properties)[:,:3].round(4).tolist(),'f':np.array(m.tri_verts).tolist()})
vis('底壳',base,'#aac0b9','base')
# Exploded lid: translate transforms it back into physical top-down orientation.
lid_assembled=lid.rotate((180,0,0)).translate((0,D,H+L))
lid_exploded=lid_assembled.translate((0,0,26))
vis('盒盖（上移展示）',lid_exploded,'#c1d2c8','lid')
# Components represented by conservative measured envelope, not invented mounting holes.
esp=box(ex,ey,pcb_bottom,el,ew,1.6)
esp+=box(ex+10,ey+3,pcb_bottom+1.6,23,ew-6,6.1)
for yy in (ey+1.1,ey+ew-2.1):esp+=box(ex+1,yy,2.5,el-2,.9,pcb_bottom-2.5)
for yy in (ey+1,ey+16):esp+=box(ex+el-7,yy,pcb_bottom+1.6,7,10,3.2)
vis('ESP32-S3',esp,'#2d4546','parts')
vis('电池最大空间',rounded(bx,by,B['z'],bl,bw,B['reserved_height'],8),'#386db5','parts')
vis('蜂鸣器板',box(zx,zy,Z['z'],zl,zw,1.6),'#307e9d','parts')
vis('蜂鸣器圆筒（示意）',cyl(zx+zl-7,zy+zw/2,Z['z']+1.6,6.1,11),'#303a42','parts')
vis('蜂鸣器插针预留',box(zx-8,zy+2,Z['z'],8,zw-4,2),'#bd9b57','parts')
# Lid button envelope, in the exploded lid position.
button_bottom=H-K['base_height']
button=box(kx-6,ky-6,button_bottom,12,12,3.8)+cyl(kx,ky,H,3.35,4.1)
vis('盒盖按钮',button.translate((0,0,26)),'#292e30','lid')
vis('3mm LED',cyl(P['led']['x'],P['led']['y'],H,1.5,4).translate((0,0,26)),'#66a56f','lid')
# Assembly locations of bridge, battery bar and inner faceplate.
bb=button_bridge.translate((kx-12.5,ky-2,0)).rotate((180,0,0))
# Bridge visuals are shown as a local plate below the exploded lid.
vis('按钮压条',box(kx-12.5,ky-2,H-5.8+26,25,4,1.8)-cyl(kx-10,ky,H-6+26,1.15,3)-cyl(kx+10,ky,H-6+26,1.15,3),'#6f8e7f','lid')
vis('电池限位压条',keeper.translate((40,38.5,26.2)),'#6f8e7f','base')
plate_asm=plate('access').rotate((90,0,0)).translate((Q['x_center']-13,D-T,Q['z_center']-8))
vis('可更换充电接口片',plate_asm,'#7f9b8c','base')

# Fit checks: compare conservative part envelopes with base, excluding intended PCB support contacts.
env_esp=box(ex,ey,pcb_bottom+.03,el,ew,7.7-.03)
env_battery=box(bx,by,B['z']+.03,bl,bw,23-.03)
env_buzzer=box(zx,zy,Z['z']+.03,zl,zw,12.6-.03)
checks={}
for name,s in [('ESP32',env_esp),('battery',env_battery),('buzzer',env_buzzer)]:
    vol=(s ^ base).volume();checks[name+'_base_intersection_mm3']=round(vol,6)
    if vol>.02:raise RuntimeError(f'Envelope collision: {name} {vol}')
checks['battery_buzzer_gap_mm']=round(zx-(bx+bl),2)
checks['battery_lid_clearance_mm']=round(H-(B['z']+23),2)
checks['button_to_esp_vertical_gap_mm']=round(button_bottom-(pcb_bottom+7.7),2)
checks['assembled_dimensions_mm']=[W,D,H+L]
checks['lid_base_intersection_mm3']=round((lid_assembled ^ base).volume(),6)
for name,s in [('ESP32',env_esp),('battery',env_battery),('buzzer',env_buzzer)]:
    vol=(s ^ lid_assembled).volume();checks[name+'_lid_intersection_mm3']=round(vol,6)
    if vol>.02:raise RuntimeError(f'Lid collision: {name} {vol}')
if checks['lid_base_intersection_mm3']>.02:raise RuntimeError(f"Lid/body collision {checks['lid_base_intersection_mm3']}")
for x,y in keeper_centers:
    head=cyl(x,y,28.2,2,2)
    vol=(head ^ lid_assembled).volume()
    checks[f'keeper_head_{y}_lid_intersection_mm3']=round(vol,6)
    if vol>.02:raise RuntimeError('Battery keeper screw head collides with lid')
for x,y,radius in [(20,18,3.4),(40,18,1.55),(115.8,55,.6)]:
    assert (lid_assembled ^ cyl(x,y,H-.1,radius,L+.2)).volume()<.001
assert ((base+lid_assembled) ^ box(123.5,14.1,24.1,5,7.8,5.8)).volume()<.001
checks['opening_alignment']='button LED buzzer FSR passed'
report['fit_checks']=checks
(ROOT/'mesh-validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
(ROOT/'preview-meshes.json').write_text(json.dumps(render_parts,ensure_ascii=False,separators=(',',':')),encoding='utf-8')
# Unit-explicit 3MF plate. Includes only the blank charge plate by default.
import xml.etree.ElementTree as ET
ns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
model=ET.Element('model',{'unit':'millimeter','xml:lang':'en-US','xmlns':ns})
resources=ET.SubElement(model,'resources');build=ET.SubElement(model,'build')
layout=[('base',0,0),('lid-led3',0,84),('button-bridge',136,0),('battery-keeper',136,10),('charge-plate-usbc-access',136,52)]
for i,(name,dx,dy) in enumerate(layout,1):
    mesh=tm(parts[name]);obj=ET.SubElement(resources,'object',{'id':str(i),'type':'model','name':name});em=ET.SubElement(obj,'mesh');vs=ET.SubElement(em,'vertices');ts=ET.SubElement(em,'triangles')
    for x,y,z in mesh.vertices:ET.SubElement(vs,'vertex',{'x':f'{x:.6f}','y':f'{y:.6f}','z':f'{z:.6f}'})
    for a,b,c in mesh.faces:ET.SubElement(ts,'triangle',{'v1':str(a),'v2':str(b),'v3':str(c)})
    ET.SubElement(build,'item',{'objectid':str(i),'transform':f'1 0 0 0 1 0 0 0 1 {dx} {dy} 0'})
with zipfile.ZipFile(ROOT/'02-case.3mf','w',zipfile.ZIP_DEFLATED) as zz:
    zz.writestr('3D/3dmodel.model',ET.tostring(model,encoding='utf-8',xml_declaration=True))
    zz.writestr('[Content_Types].xml','<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    zz.writestr('_rels/.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
print(json.dumps(report,ensure_ascii=False,indent=2))

