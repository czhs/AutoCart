"""SO-100 servo SF with the REAL wrist camera (rev 3 of cad/src/arm_so100.py, 2026-11-23) instead of loads_b.py's 0.025 kg point
at (0, -40, 20) mm in the gripper frame. Same poses (poses_cache.json), same model and definitions as loads_tol.py (11 V, hot,
SO-100 mass x1.2); loads_b.py / loads_tol.py are imported unchanged and only so_torques is swapped in memory.

    python3 -I wristcam_sf.py <cam_kg> <x> <y> <z>        (CoM in the URDF 'gripper' frame, mm)  -> JSON on stdout
Called by cad/src/arm_so100.py (report checks.wrist_camera.servo_sf).
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np                                       # noqa: E402
import loads_tol as LT                                   # noqa: E402
L = LT.L; K = L.K
ORIG = L.so_torques
BAND_MAX = 15.0                                          # R8 re-dock band +5 mm + 10 mm tag error (loads.md rev 3)


def run(cam_kg, cam_p):
    cam_p = np.asarray(cam_p, float)

    def so_torques_new(q, payload, wristcam=True):
        t = ORIG(q, payload, wristcam=False)
        F = K.fk(q); p = (F["gripper"] @ np.r_[cam_p, 1.0])[:3]
        for jn, o, ax in K.joint_axes_world(q)[:5]:
            t[jn] += float(np.dot(np.cross((p - o) / 1000.0, np.array([0, 0, -cam_kg * L.G])), ax))
        return t

    C = json.load(open(os.path.join(HERE, "poses_cache.json")))
    rows = []
    for cse in C["cases"]:
        if not cse["feasible"]:
            continue
        q = list(cse["q"]) + [0.0]
        L.so_torques = ORIG
        a25, a05 = LT.sfs(q, 0.25, 1.2, LT.CAP["11V"]), LT.sfs(q, 0.05, 1.2, LT.CAP["11V"])
        L.so_torques = so_torques_new
        b25, b05 = LT.sfs(q, 0.25, 1.2, LT.CAP["11V"]), LT.sfs(q, 0.05, 1.2, LT.CAP["11V"])
        L.so_torques = ORIG
        rows.append(dict(shelf=cse["shelf"], depth=cse["depth"], shift=cse["shift"], dy=cse.get("dy", 0.0), yaw=cse.get("yaw_deg", 0.0),
                         old25=a25, new25=b25, old05=a05, new05=b05))
    fr = [r for r in rows if r["depth"] <= 100 and r["shift"] <= BAND_MAX]
    dp = [r for r in rows if r["depth"] > 100 and r["shift"] <= BAND_MAX]
    return dict(model="loads_tol.py definitions: 11 V hot capability 2.29 N.m, SO-100 mass x1.2, worst of shoulder_lift / elbow_flex / wrist_flex",
                old_cam="0.025 kg at gripper (0, -40, 20) mm (loads_b.py)", new_cam=dict(kg=cam_kg, com_gripper_mm=list(cam_p)),
                front_row_0p25kg_le100mm_band=dict(static_old=min(r["old25"]["static"] for r in fr), static_new=min(r["new25"]["static"] for r in fr),
                                                    dyn_old=min(r["old25"]["dyn"] for r in fr), dyn_new=min(r["new25"]["dyn"] for r in fr)),
                deep_row_0p05kg_band=dict(static_old=min(r["old05"]["static"] for r in dp), static_new=min(r["new05"]["static"] for r in dp)),
                all_rows_static_0p25_change_pct=[round(100 * min(r["new25"]["static"] / r["old25"]["static"] - 1 for r in rows), 2),
                                                 round(100 * max(r["new25"]["static"] / r["old25"]["static"] - 1 for r in rows), 2)],
                n_rows=len(rows), band_max_shift_mm=BAND_MAX)


if __name__ == "__main__":
    print(json.dumps(run(float(sys.argv[1]), [float(v) for v in sys.argv[2:5]]), default=float))
