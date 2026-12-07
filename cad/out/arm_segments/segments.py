"""Longer SO-100 upper/lower arm (planar screen, UPRIGHT mount). Kinematics + servo SF only: NO collision, no flex. Longer-link mass added."""
import sys,numpy as np,json
sys.path.insert(0,sys.argv[1]); import so100_kin as K
CAP=30*11/12*0.0980665*(2.29/(30*11/12*0.0980665))
X0={n:K.JD[n]["xyz"].copy() for n in K.JOINTS}; J=K.JOINTS; EL,WR=J[2],J[3]
M0={k:v["mass"] for k,v in K.LD.items()}; C0={k:v["com"].copy() for k,v in K.LD.items()}
LU,LL=np.linalg.norm(X0[EL]),np.linalg.norm(X0[WR])
def setl(dU,dL):
    for j,l,d,L0 in((EL,"upper_arm",dU,LU),(WR,"lower_arm",dL,LL)):
        f=(L0+d)/L0; K.JD[j]["xyz"]=X0[j]*f; K.LD[l]["com"]=C0[l]*f; K.LD[l]["mass"]=M0[l]+0.0004*d
def sf(q,pl):
    m={l:(.15 if l=="base" else K.LD[l]["mass"])*1.2 for l in K.CHAIN}; m["gripper"]+=.037*1.2
    t=K.static_torques(q,pl,masses=m); return 2.29/max(abs(t[j]) for j in J[1:4])
zero=K.fk([0]*6); pan=K.joint_axes_world([0]*6)[0][1]
g=[np.linspace(*K.LIMITS[i],n) for i,n in((1,61),(2,61),(3,41))]
print("links",round(LU,1),round(LL,1),"pan",pan.round(1),"tcp0",zero["tcp"][:3,3].round(1))
R={}
for dU,dL in((0,0),(0,40),(40,0),(40,40),(60,60),(80,80),(100,100)):
    setl(dU,dL); best={}; hi=[]; allp=[]
    for a in g[0]:
        for b in g[1]:
            for c in g[2]:
                q=[0,a,b,c,0,0]; F=K.fk(q); p=F["tcp"][:3,3]; z=F["approach"][2]
                if z>-np.cos(np.radians(30)): continue
                r=np.hypot(p[0]-pan[0],p[1]-pan[1])
                if r<110: continue
                if p[2]>60: continue
                allp.append((p[2],r,q))
    allp.sort(key=lambda x:x[0]); kin=allp[0][0] if allp else None
    out={"kin_depth":kin}
    for pl,s in((.25,3),(.25,2),(.05,3)):
        d=next(((z,r) for z,r,q in allp if sf(q,pl)>=s),None); out[f"{pl}kg_SF{s}"]=None if d is None else [round(d[0]),round(d[1])]
    # reach at board-level pick: depth -30..0 below base, r 190..250
    for rr in (160,200,240,280):
        c=[sf(q,.25) for z,r,q in allp if abs(r-rr)<8 and -40<z<40]; out[f"SF_r{rr}_level"]=round(max(c),2) if c else None
    R[f"{dU}/{dL}"]=out; print(dU,dL,out,flush=True)
json.dump(R,open("segments.json","w"),indent=1)
