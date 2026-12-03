import os, sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import numpy as np, armodel as M
B=M.B
M.set_mount("up")
for n,b in B.robot_boxes(0.0,0.0):
    print(n, [round(v,1) for v in b])
import bfmodel as C
print("loop pts r0", np.round(B.bus_lead_points(0,0,8),0).tolist())
print("loop pts r339", np.round(B.bus_lead_points(339,0,8),0).tolist())
