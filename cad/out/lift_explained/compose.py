import json
from PIL import Image,ImageDraw,ImageFont
F=lambda s,b=0: ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial%s.ttf"%(" Bold" if b else ""),s)
INK=(25,28,32); W,H=2700,2150; im=Image.new("RGB",(W,H),(246,247,248)); d=ImageDraw.Draw(im)
def panel(f,x,y,w,h,crop):
    i=Image.open(f+".png").convert("RGB"); p=json.load(open(f+".json")); iw,ih=i.size; c=[int(crop[0]*iw),int(crop[1]*ih),int(crop[2]*iw),int(crop[3]*ih)]
    s=min(w/(c[2]-c[0]),h/(c[3]-c[1])); j=i.crop(c).resize((int((c[2]-c[0])*s),int((c[3]-c[1])*s)),Image.LANCZOS); im.paste(j,(x,y)); d.rectangle((x,y,x+j.width,y+j.height),outline=(190,194,198),width=2)
    return {k:(x+(v[0]*iw-c[0])*s,y+((1-v[1])*ih-c[1])*s) for k,v in p.items()}
def lab(t,at,to):
    f=F(30,1); L=t.split("\n"); w=max(d.textlength(l,font=f) for l in L); h=36*len(L); x,y=at
    cx=min(max(to[0],x),x+w); cy=min(max(to[1],y),y+h); d.line((cx,cy,*to),fill=INK,width=3); d.ellipse((to[0]-6,to[1]-6,to[0]+6,to[1]+6),fill=INK)
    d.rounded_rectangle((x-10,y-6,x+w+10,y+h+4),8,fill="white",outline=INK,width=2)
    for k,l in enumerate(L): d.text((x,y+36*k),l,font=f,fill=INK)
T=F(38,1)
d.text((40,24),"1  Whole lift",font=T,fill=INK); a=panel("full",40,80,560,1240,(.12,0,.95,1))
lab("Top bearings",(330,110),a["top"]); lab("Screw spins",(60,560),a["screw"]); lab("Mast (2040)",(340,480),a["mast"]); lab("Carriage",(400,900),a["carr"]); lab("Motor",(330,1240),a["motor"])
d.text((640,24),"2  Screw side (carriage see-through)",font=T,fill=INK); b=panel("close",640,80,1080,1240,(.1,0,.95,1))
lab("Screw",(700,130),b["screw"]); lab("Nut pushes\nthe carriage up",(670,900),b["nut"]); lab("V-wheel",(1000,110),b["w1"]); lab("2 pins stop\nthe nut spinning",(690,400),b["pin"]); lab("V-wheel",(1400,100),b["w3"]); lab("Mast",(1400,1150),b["mast"]) if 0 else None
d.text((1760,24),"3  Other side (screw hidden)",font=T,fill=INK); c=panel("back",1760,80,900,1240,(.12,0,.98,1))
lab("Upper wheels",(1800,180),c["w1"]); lab("Lower wheels",(1800,1180),c["w0"]); lab("200 mm apart:\nresists the arm's weight",(1775,640),((c["w0"][0]+c["w1"][0])/2,(c["w0"][1]+c["w1"][1])/2)); d.line((*c["w0"],*c["w1"]),fill=(200,30,30),width=5)
# section
ox,oy,sc=70,1420,9.0; d.text((40,1350),"4  Cut straight through, seen from above (at the upper wheels)",font=T,fill=INK)
S=json.load(open("sections.json")); 
sc=5.4; X=lambda x,y:(120+(x+195)*sc*1.0,1430+(-58-y)*sc)
col=dict(mast=(60,62,66),screw=(120,122,128),carr=(0,130,145),wheel=(205,30,30),hw=(130,130,130),nut=(220,130,10),pins=(170,30,120))
for n,(k,seg) in S.items():
    for q in seg: d.line((*X(q[0],q[1]),*X(q[2],q[3])),fill=col[k],width=4)
lab("V-wheel",(560,1420),X(-155,-94)); lab("V-wheel",(560,1980),X(-155,-126)); lab("Mast",(50,1660),X(-180,-110)); lab("Carriage",(600,1640),X(-128,-110)); lab("Screw",(60,2050),X(-148,-159))
x=1010; y=1430
for t,b_ in [("What each part does",1),("Screw + nut:  up and down only. Adds no sideways stiffness.",0),("Mast:  the stiff column everything rides on.",0),("4 V-wheels:  the stability. They pinch the mast from both sides.",0),("",0),("How well each motion is held",1),("Sliding sideways:  strong, wheels pinch the mast.",0),("Arm tipping down:  wheels are 200 mm apart, but the load goes",0),("through the wheel edges (about 30 N each at the 12 N·m test load).",0),("Twisting left/right:  weakest. Wheels are only 31 mm apart.",0),("Not yet proven. Bench test T8 decides.",0)]:
    d.text((x,y),t,font=F(38 if b_ else 34,b_),fill=(180,25,25) if t.startswith(("Twisting","Not yet")) else INK); y+=60
im.save("lift_explained.png"); im.resize((1350,1075)).save("/tmp/pv.png")
