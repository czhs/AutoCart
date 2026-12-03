import os, sys, math; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import numpy as np, armodel as M
B=M.B
for tok in ("side-30x0",):
    M.set_mount("side", ZS=40, DX=0, flip=True)
    print("base box r0 z300", np.round(M.so_base_box(0,300),1))
    for q in ([0,0,0,0,0],[0,1.57,-1.57,0,0],[0,3.0,-1.5,0,0]):
        P=B.so_points_world(B.q_from(q),0,300,stride=2,links=["shoulder","upper_arm","lower_arm"])
        p,a,j=B.tcp_world(B.q_from(q),0,300)
        print(q, {k:np.round(v.mean(0),0) for k,v in P.items()}, "tcp",np.round(p,0), np.round(a,2))
    print("g_base", M.g_base())
