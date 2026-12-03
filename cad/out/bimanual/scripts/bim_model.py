"""Bimanual two-rail lift concept (2026-11-24) - shared geometry + arm model. CONCEPT ONLY (box model + SO-100 meshes).

Global frame = cad/src/spec.py: X right (shelf side), Y forward (drive), Z up, origin floor under the axle midpoint (mm).
Layout (sideways docking as today, both arms face +X = the shelf/table/basket side; torso on the -X side):
  * 2 masts: 2040 x 1000, bolted to the OUTER face of the left side rail, flanking the left wheel (y -130 and +105)
  * 2 TR8x8 screws hanging from NEMA17s at the mast tops (inboard of each mast), one shared STEP/DIR, own EN + home switch each
  * bridge = 2040 beam along Y on 2 V-wheel gantry plates + 2 x 2020 slider spines along X (the arms' "forearms")
  * owned bin (240 x 170 x 90) hangs between the spines -> rides with the arms at every lift height
  * 2 SO-100 on slider carriers (one NEMA17 + GT2 belt each, today's stage, shortened), base yaw 90 (pan-zero = +X)
  * fixed head (simplify option C) on the top crossbar
"""
import os, sys, math, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SO100_DIR = os.environ.get("SO100_DIR", os.path.join(HERE, "..", "..", "..", "so100"))
sys.path.insert(0, SO100_DIR)
import so100_kin as K  # noqa: E402

# ---------------- concept parameters (mm) ----------------
MAST_X = (-195.0, -175.0)                 # 2040 with 20 in X, 40 in Y; on the outer face of the left side rail (x -175)
MAST_Y = ((-150.0, -110.0), (85.0, 125.0))  # rear / front mast (clear of the laptop clips and the left wheel y +-45)
MAST_Z = (70.0, 1070.0)
YC = -12.5                                # bridge / basket centre line in Y
CROSSBAR = dict(x=(-195.0, -175.0), y=(-150.0, 125.0), z=(1070.0, 1090.0))
SCREW_XY = ((-185.0, -95.0), (-185.0, 70.0))  # inboard of each mast
SCREW_Z = (150.0, 1000.0)                 # hangs from the top bearing; free end above the laptop clips (z 134)
LIFT_MOTOR_Z = (1018.0, 1060.0)           # NEMA17 body under the crossbar, shaft down, coupler + 2x 608 below
PLATE_X = (-175.0, -169.0)                # gantry plate on the masts' +X face
PLATE_DZ = (-70.0, 90.0)                  # plate z range relative to z_s (wheel pairs 124 apart); bottom 140 at the low stop
BEAM_X = (-169.0, -149.0)                 # 2040 beam: 20 in X, 40 in Z, along Y
BEAM_Y = (-160.0, 135.0)
SPINE_Y = (YC - 112.5, YC + 112.5)        # arm centre lines: rear arm A y -125, front arm B y +100
SPINE_X = (-149.0, 200.0)                 # 2020 spine (349 long); never past the base edge x 200
BIN = dict(x=(-105.0, 135.0), y=(YC - 85.0, YC + 85.0), h=55.0, wall=3.0)   # owned 240x170 bin, walls CUT 90 -> 55; rim = z_s, bottom z_s - 55
BASE_ABOVE_SPINE = 24.0                   # spine top z_s -> SO-100 base bottom (carrier wheels + deck plate), as today's stage
CARRIER_DX = (-75.0, 45.0)                # carrier deck about the pan axis
XP_RANGE = (SPINE_X[0] - CARRIER_DX[0] + 1.0, SPINE_X[1] - CARRIER_DX[1])   # pan-axis travel (-73 .. 155)
ZS_RANGE = (210.0, 905.0)                 # spine-top height: low stop (plate bottom 140 / bin bottom 155 over the laptop 137/139, slider motor 148 over the tray 141) .. top stop
ZS_DRIVE = 300.0                          # driving: every bridge part above the 185 lidar plane (plate bottom 205)
LIDAR = dict(xy=(0.0, 234.0), z=185.0)
SHELF_FACE_X = 215.0                      # docking: shelf face 18 mm outside the wheel (x 196.75)

SO100_PAN_IN_B = np.array([0.0, -45.2, 0.0])
RZ90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])


def arm_base_T(x_p, y_a, z_s):
    """World 4x4 of the SO-100 base frame B (mounting face z = 0, pan axis at (0,-45.2) in B). Yaw +90: pan-zero = +X."""
    M = np.eye(4); M[:3, :3] = RZ90
    M[:3, 3] = (x_p - 45.2, y_a, z_s + BASE_ABOVE_SPINE)
    return M


def fk_world(q, Tb):
    F = K.fk(q)
    return {k: (Tb @ v if k != "approach" else Tb[:3, :3] @ v) for k, v in F.items()}


# ---------------- mesh vertices per link (link frame, mm) ----------------
_VERTS = {}


def link_verts(sub=3):
    import trimesh
    if _VERTS:
        return _VERTS
    for ln, meshes in K.link_meshes().items():
        pts = []
        for f, _kind in meshes:
            m = trimesh.load(os.path.join(K.ASSETS, f))
            pts.append(np.asarray(m.vertices)[::sub] * 1000.0)
        _VERTS[ln] = np.vstack(pts)
    return _VERTS


def world_points(q, Tb, links=("shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw")):
    F = fk_world(q, Tb); V = link_verts(); out = {}
    for ln in links:
        P = V[ln]; M = F[ln]
        out[ln] = P @ M[:3, :3].T + M[:3, 3]
    return out


def box(x, y, z, name):
    return dict(name=name, lo=np.array([x[0], y[0], z[0]], float), hi=np.array([x[1], y[1], z[1]], float))


def box_pen(P, b, margin):
    """Number of points inside box b grown by margin, and the deepest penetration (mm, >0 = inside)."""
    lo = b["lo"] - margin; hi = b["hi"] + margin
    inside = np.all((P >= lo) & (P <= hi), axis=1)
    if not inside.any():
        d = np.maximum(np.maximum(lo - P, P - hi), 0)
        return 0, -float(np.min(np.linalg.norm(d, axis=1)) - 0.0) + 0.0
    Q = P[inside]
    pen = np.minimum(Q - lo, hi - Q).min(axis=1)
    return int(inside.sum()), float(pen.max())


def min_dist(P, b):
    d = np.maximum(np.maximum(b["lo"] - P, P - b["hi"]), 0)
    dist = np.linalg.norm(d, axis=1)
    return float(dist.min())


def robot_boxes(z_s, x_p_by_arm, which_arm, extra=()):
    """Obstacles for arm `which_arm` (0 = A rear, 1 = B front). Own carrier + every frame part + bin walls + base."""
    y_a = SPINE_Y[which_arm]
    bx = BIN["x"]; by = BIN["y"]; w = BIN["wall"]; zb0 = z_s - BIN["h"]
    B = [box((-200, 200), (-205, 245), (0, 140), "base_deck_laptop_electronics"),
         box(BEAM_X, BEAM_Y, (z_s - 40, z_s), "beam"),
         box(SPINE_X, (SPINE_Y[0] - 10, SPINE_Y[0] + 10), (z_s - 20, z_s), "spine_A"),
         box(SPINE_X, (SPINE_Y[1] - 10, SPINE_Y[1] + 10), (z_s - 20, z_s), "spine_B"),
         box((bx[0], bx[1]), (by[0], by[1]), (zb0, zb0 + w), "bin_floor"),
         box((bx[0], bx[0] + w), (by[0], by[1]), (zb0, z_s), "bin_wall_-x"),
         box((bx[1] - w, bx[1]), (by[0], by[1]), (zb0, z_s), "bin_wall_+x"),
         box((bx[0], bx[1]), (by[0], by[0] + w), (zb0, z_s), "bin_wall_-y"),
         box((bx[0], bx[1]), (by[1] - w, by[1]), (zb0, z_s), "bin_wall_+y"),
         box((MAST_X[0], PLATE_X[1]), (-205, 245), (70, 1090), "masts_plates"),
         ]
    for k, xp in enumerate(x_p_by_arm):
        ya = SPINE_Y[k]
        B.append(box((xp + CARRIER_DX[0], xp + CARRIER_DX[1]), (ya - 45, ya + 45), (z_s - 28, z_s + BASE_ABOVE_SPINE), "carrier_%s" % "AB"[k]))
    return B + list(extra)


def check(q, Tb, obstacles, margin=3.0, skip_links_for=None, jaw_floor=None):
    """Return (ok, worst_clearance_mm, offender). skip_links_for: {box_name: [links not checked against it]}."""
    W = world_points(q, Tb)
    worst = 1e9; off = None
    for b in obstacles:
        for ln, P in W.items():
            if skip_links_for and ln in skip_links_for.get(b["name"], ()):
                continue
            d = min_dist(P, b)
            if d < worst:
                worst, off = d, (b["name"], ln)
    return worst >= margin, worst, off


def ik_world(target, approach, Tb, roll=0.0, q0=None):
    Ti = np.linalg.inv(Tb)
    tb = (Ti @ np.r_[target, 1.0])[:3]
    ab = None if approach is None else Ti[:3, :3] @ np.asarray(approach, float)
    q, pe, de = K.ik(tb, ab, q0=q0, roll=roll)
    return q, pe, de


def dirs_toward(base_dir, toward, angles_deg):
    """Approach vectors tilted from base_dir toward `toward` by each angle."""
    a = np.asarray(base_dir, float); t = np.asarray(toward, float)
    t = t - a * np.dot(a, t); t /= np.linalg.norm(t)
    return [math.cos(math.radians(g)) * a + math.sin(math.radians(g)) * t for g in angles_deg]
