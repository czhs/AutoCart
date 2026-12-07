import bpy, json, bmesh, os
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view as w2c
OUT=os.path.expanduser("~/autocart/lift_explained/"); os.makedirs(OUT,exist_ok=True)
G={"mast":["mast_2040x1000_vslot"],"screw":["lead_screw_TR8x8"],"nut":["lead_nut"],"pins":["capture_pins"],"wheel":["v_wheel_0","v_wheel_1","v_wheel_2","v_wheel_3"],
 "carr":["carriage_adapter"],"motor":["nema17_lift"],"coup":["coupler"],"bear":["bearing_608","bearing_608_lower","lower_lock"],"block":["lift_foot","lift_top_block"],"hw":["wheel_hardware"]}
C={"mast":(.06,.06,.07),"screw":(.55,.55,.58),"nut":(.95,.55,.05),"pins":(.8,.05,.5),"wheel":(.8,.03,.03),"carr":(.02,.45,.5),"motor":(.1,.1,.12),"coup":(.4,.4,.45),"bear":(.05,.2,.8),"block":(.75,.74,.7),"hw":(.5,.5,.5)}
keep={}
for k,v in G.items():
    for n in v: keep["mast:"+n]=k
root=bpy.data.objects.get("AutoCart"); bpy.context.view_layer.update()
for o in list(bpy.data.objects):
    if o.name not in keep: o.hide_render=True
mats={}
for k,c in C.items():
    m=bpy.data.materials.new("L_"+k); m.use_nodes=True; b=m.node_tree.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value=(*c,1); b.inputs["Roughness"].default_value=.4
    if k in("screw","coup","nut","hw"): b.inputs["Metallic"].default_value=.7
    mats[k]=m
for n,k in keep.items():
    o=bpy.data.objects[n]; o.hide_render=False; o.data.materials.clear(); o.data.materials.append(mats[k])
dg=bpy.context.evaluated_depsgraph_get()
sc=bpy.context.scene; sc.render.engine='CYCLES'; sc.cycles.samples=96; sc.cycles.use_denoising=True
p=bpy.context.preferences.addons["cycles"].preferences; p.compute_device_type="OPTIX"; p.get_devices()
for d in p.devices: d.use=True
sc.cycles.device='GPU'; sc.view_settings.view_transform='Standard'
w=bpy.data.worlds.new("W"); w.use_nodes=True; w.node_tree.nodes["Background"].inputs[0].default_value=(.93,.94,.95,1); w.node_tree.nodes["Background"].inputs[1].default_value=.75; sc.world=w
for o in bpy.data.objects:
    if o.type=='LIGHT': o.hide_render=True
def light(loc,e,s):
    l=bpy.data.lights.new("a","AREA"); l.energy=e; l.size=s; o=bpy.data.objects.new("a",l); bpy.context.collection.objects.link(o); o.location=loc; o.rotation_euler=(Vector((-.15,-.12,.5))-Vector(loc)).to_track_quat('-Z','Y').to_euler()
light((1.2,-1.6,1.6),35,1); light((1.5,1.2,1.0),18,1)
def cam(loc,tgt,ortho,res):
    c=bpy.data.cameras.new("c"); c.type='ORTHO'; c.ortho_scale=ortho; o=bpy.data.objects.new("c",c); bpy.context.collection.objects.link(o); o.location=loc; o.rotation_euler=(Vector(tgt)-Vector(loc)).to_track_quat('-Z','Y').to_euler(); sc.camera=o; sc.render.resolution_x,sc.render.resolution_y=res; sc.render.resolution_percentage=100; bpy.context.view_layer.update(); return o
def shot(name,o,pts):
    sc.render.filepath=OUT+name+".png"; bpy.ops.render.render(write_still=True)
    json.dump({k:list(w2c(sc,o,Vector(v)/1000))[:2] for k,v in pts.items()},open(OUT+name+".json","w"))
def vis(k,on):
    for n,g in keep.items():
        if g==k: bpy.data.objects[n].hide_render=not on
for f in("bear",): pass
P=dict(mast=(-160,-120,800),screw=(-148,-159,700),carr=(-125,-110,320),motor=(-140,-180,250),nut=(-148,-170,338),top=(-140,-160,1040))
o=cam((1.9,-2.2,1.25),(-.15,-.13,.60),1.06,(560,1500)); shot("full",o,P)
m=mats["carr"].node_tree.nodes["Principled BSDF"]; m.inputs["Alpha"].default_value=.22
P2=dict(w0=(-151,-133,220),w1=(-151,-133,420),w2=(-151,-87,220),w3=(-151,-87,420),nut=(-148,-170,341),pin=(-140,-159,325),screw=(-148,-159,450),mast=(-145,-110,455),carr=(-125,-70,320))
o=cam((1.2,-1.35,.95),(-.145,-.122,.325),.34,(1300,1300)); shot("close",o,P2)
for k in ("motor","coup","block","bear","screw","nut","pins"): vis(k,False)
m.inputs["Alpha"].default_value=1
P3=dict(w0=(-155,-128,220),w1=(-155,-128,420),w2=(-155,-92,220),w3=(-155,-92,420),mast=(-185,-110,330),carr=(-140,-70,320))
o=cam((-1.5,-.95,.75),(-.15,-.11,.32),.34,(900,1300)); shot("back",o,P3)
dg=bpy.context.evaluated_depsgraph_get()
for n in keep: bpy.data.objects[n].hide_viewport=False
# sections
def sec(z):
    r={}
    for n,k in keep.items():
        ob=bpy.data.objects[n].evaluated_get(dg); me=ob.to_mesh(); bm=bmesh.new(); bm.from_mesh(me); bm.transform(bpy.data.objects[n].matrix_world)
        g=bmesh.ops.bisect_plane(bm,geom=bm.verts[:]+bm.edges[:]+bm.faces[:],plane_co=(0,0,z/1000),plane_no=(0,0,1))
        e=[x for x in g["geom_cut"] if isinstance(x,bmesh.types.BMEdge)]
        if e: r[n]=[k,[[v.co.x*1000,v.co.y*1000] for x in e for v in x.verts]]
        bm.free()
    return r
json.dump({"wheel":sec(420.1),"nut":sec(335.2)},open(OUT+"sections.json","w"))
