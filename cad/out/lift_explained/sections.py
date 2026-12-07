import bpy,json
K={"mast_2040x1000_vslot":"mast","lead_screw_TR8x8":"screw","lead_nut":"nut","capture_pins":"pins","v_wheel_0":"wheel","v_wheel_1":"wheel","v_wheel_2":"wheel","v_wheel_3":"wheel","carriage_adapter":"carr","wheel_hardware":"hw"}
R={}
for z in (420.1,):
  for n,k in K.items():
    o=bpy.data.objects["mast:"+n]; M=o.matrix_world; me=o.data; print("VAL",n,me.validate(),len(me.vertices)); V=[M@v.co*1 for v in me.vertices]; V=[(v.x*1000,v.y*1000,v.z*1000-z) for v in V]; S=[]
    for p in me.polygons:
        q=list(p.vertices); pts=[]
        for i in range(len(q)) if max(q)<len(V) else []:
            a,b=V[q[i]],V[q[(i+1)%len(q)]]
            if (a[2]>0)!=(b[2]>0):
                t=a[2]/(a[2]-b[2]); pts.append((a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])))
        for i in range(0,len(pts)-1,2): S.append([*pts[i],*pts[i+1]])
    R[n]=[k,S]
json.dump(R,open("sections.json","w"))
