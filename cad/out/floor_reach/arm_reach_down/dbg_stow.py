import os, sys, math; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import numpy as np, armodel as M, arm_so100 as A
B=M.B
print("STOW_Q", A.STOW_Q, "PAN_IN_BASE", B.PAN_IN_BASE, "PAN_X0", M.PAN_X0, "Y0", M.Y0)
for kind in ("up","inv"):
    M.set_mount(kind)
    for z in (300., 400., 500.):
        q=list(A.STOW_Q[:5])
        P=B.so_points_world(B.q_from(q),0.0,z,stride=3,links=B.MOVING_LINKS); Al=np.vstack(list(P.values()))
        rb=M.robot_boxes(0.0,z)
        worst=sorted([(float(B._box_sd(pts,b).min()),ln,n) for n,b in rb for ln,pts in P.items()])[:4]
        print(kind,z,"z range",Al[:,2].min().round(1),Al[:,2].max().round(1),"x",Al[:,0].min().round(1),Al[:,0].max().round(1),"base box",np.round(M.so_base_box(0.0,z),1))
        print("   worst", [(round(a,1),b,c) for a,b,c in worst])
        p,a,j=B.tcp_world(B.q_from([0,0,0,0,0]),0.0,z); print("   tcp q0", np.round(p,1), np.round(a,2))
        # shoulder lift axis location
        F=B.so_points_world(B.q_from([0,0,0,0,0]),0.0,z,stride=1,links=["shoulder"])["shoulder"]; print("   shoulder link z", F[:,2].min().round(1),F[:,2].max().round(1))
