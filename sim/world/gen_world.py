"""Generate the AutoCart mock-store MuJoCo world: sim/world/store.xml + sim/world/world_meta.json + tag PNGs.

Run:  python3 sim/world/gen_world.py      (needs numpy + opencv-contrib with cv2.aruco; Mac or gpu-4090)

World frame = ROS map frame (REP-103: x east/forward, y left/north, z up), metres. The robot (CONTRACT 2.4, x forward,
arm reaches toward robot -y) is spawned by the harness; this file contains NO robot.

Layout (top view, x to the right):

   y
   ^      people P2 walks along y=+0.6          |door A (x=5.0)   |door B (x=7.0)     |landing wall (x=9.0)
   |   P3 circles (-1.5,0)       P1 crosses     |13 mm bevelled   |6 mm vertical lip  |32 mm gap, cab +10 mm
   |        spawn (0,0)          aisle at x=2.2 |threshold        |                   |  [ elevator cab ]
   +---------------------------------------------------------------------------------------------> x
       shelf A x 1.0..2.0 | shelf B x 2.4..3.4  (front faces at y = -0.75, facing +y; boards top z 0.35 / 0.85)

Ground: the store floor is a 100 mm SLAB (top at z = 0) so the elevator sill gap is a real hole; a pit plane sits at
z = -0.30 below the gap. Every walkable geom is named "gnd_*" (the harness treats contacts with gnd_* as support and
everything else as a collision). Geom groups: 0 world/items/tags, 2 people. Group 3 is left for the robot's lidar puck.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TAG_DIR = os.path.join(HERE, "tags")

# ---------------- parameters (single source; the harness reads world_meta.json) ----------------
FLOOR = dict(x=(-3.0, 9.0), y=(-3.0, 3.0), thk=0.10)
PIT_Z = -0.30
SHELF = dict(front_y=-0.75, depth=0.30, units=[("A", 1.0, 2.0), ("B", 2.4, 3.4)], board_top_z=(0.35, 0.85),
             board_thk=0.018, plinth_top_z=0.10, height=1.30, panel_thk=0.018)
DOOR_A = dict(x=5.0, opening=0.90, wall_thk=0.10, height=2.1)
THRESHOLD = dict(h=0.013, top_w=0.040, bevel_run=0.026)          # ADA: 1:2 bevel, 13 mm max
DOOR_B = dict(x=7.0, opening=0.90, wall_thk=0.10, height=2.1)
LIP = dict(h=0.006, w=0.050)                                       # vertical-edged strip, 6 mm
ELEVATOR = dict(landing_x=9.0, gap=0.032, mismatch=0.010, cab_len=1.50, cab_half_w=0.70, opening=0.90,
                wall_thk=0.05, height=2.1)
TAG = dict(family="tag36h11", black_edge=0.050, cells_black=8, cells_total=10, px_per_cell=20)
PEOPLE = [
    # name, radius, height, path type, params ; kinematic mocap bodies driven by the harness
    dict(name="person_P1", r=0.25, h=1.70, kind="shuttle", a=[2.2, -0.45], b=[2.2, 2.6], speed=0.7, phase=0.0),
    dict(name="person_P2", r=0.25, h=1.75, kind="shuttle", a=[-0.5, 0.75], b=[4.2, 0.75], speed=0.9, phase=0.3),
    dict(name="person_P3", r=0.22, h=1.60, kind="circle", c=[-1.6, 0.2], radius=0.9, speed=0.6, phase=0.0),
]


def gen_tags(ids):
    import cv2
    os.makedirs(TAG_DIR, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    px = TAG["px_per_cell"]
    for i in ids:
        img = cv2.aruco.generateImageMarker(d, i, TAG["cells_black"] * px)       # 8x8 cells incl. black border
        img = cv2.copyMakeBorder(img, px, px, px, px, cv2.BORDER_CONSTANT, value=255)  # 1-cell white quiet zone
        cv2.imwrite(os.path.join(TAG_DIR, f"tag36h11_{i:03d}.png"), img)


def f(v):
    return " ".join(f"{x:.5g}" for x in v)


class W:
    def __init__(self):
        self.assets, self.geoms, self.bodies, self.cams, self.lights = [], [], [], [], []

    def box(self, name, c, half, rgba="0.7 0.7 0.7 1", mat=None, extra=""):
        m = f'material="{mat}"' if mat else f'rgba="{rgba}"'
        self.geoms.append(f'<geom name="{name}" type="box" pos="{f(c)}" size="{f(half)}" {m} {extra}/>')

    def box_minmax(self, name, lo, hi, **kw):
        lo, hi = np.array(lo, float), np.array(hi, float)
        self.box(name, (lo + hi) / 2, (hi - lo) / 2, **kw)


def tag_mesh_xml(name, edge_total, thk=0.001):
    """Closed thin tile, face at local +y (normal +y), texture upright (image top = +z). Vertices authored at origin."""
    s = edge_total / 2
    # front face (y=+thk) 0..3, back face (y=0) 4..7 ; looking from +y toward -y, +x is to the viewer's LEFT,
    # so image u runs along -x for a non-mirrored tag.
    v = [(s, thk, -s), (-s, thk, -s), (-s, thk, s), (s, thk, s), (s, 0, -s), (-s, 0, -s), (-s, 0, s), (s, 0, s)]
    tc = [(0, 1), (1, 1), (1, 0), (0, 0)] * 2       # MuJoCo texcoord v=0 is the image top row
    faces = [(0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6), (0, 4, 5), (0, 5, 1), (1, 5, 6), (1, 6, 2), (2, 6, 7),
             (2, 7, 3), (3, 7, 4), (3, 4, 0)]
    return (f'<mesh name="{name}" vertex="{" ".join(f(p) for p in v)}" '
            f'texcoord="{" ".join(f(t) for t in tc)}" face="{" ".join(f(fc) for fc in faces)}"/>')


def main():
    w = W()
    meta = dict(frame="ROS map frame, metres; see gen_world.py docstring", ground_prefix="gnd_", items=[], people=PEOPLE,
                tag=dict(family=TAG["family"], size_m=TAG["black_edge"],
                         note="size_m = black-border edge (apriltag_ros 'size'); tile incl. white margin = 1.25x"),
                features={})

    # ---------------- ground ----------------
    fx, fy = FLOOR["x"], FLOOR["y"]
    w.box_minmax("gnd_floor", (fx[0], fy[0], -FLOOR["thk"]), (fx[1], fy[1], 0.0), mat="floor")
    # pit floor (below the sill gap / anything off the slab); a plane at PIT_Z
    w.geoms.append(f'<geom name="gnd_pit" type="plane" pos="0 0 {PIT_Z}" size="30 30 0.1" rgba="0.25 0.25 0.28 1"/>')

    # ---------------- perimeter walls (around the slab, except the elevator end) ----------------
    wt, wh = 0.10, 1.2
    w.box_minmax("wall_s", (fx[0] - wt, fy[0] - wt, 0), (fx[1], fy[0], wh), rgba="0.85 0.83 0.78 1")
    w.box_minmax("wall_n", (fx[0] - wt, fy[1], 0), (fx[1], fy[1] + wt, wh), rgba="0.85 0.83 0.78 1")
    w.box_minmax("wall_w", (fx[0] - wt, fy[0], 0), (fx[0], fy[1], wh), rgba="0.85 0.83 0.78 1")

    def door_wall(prefix, x, opening, thk, height, y_lo=fy[0], y_hi=fy[1], rgba="0.80 0.78 0.72 1"):
        o = opening / 2
        w.box_minmax(f"{prefix}_wall_s", (x - thk / 2, y_lo, 0), (x + thk / 2, -o, height), rgba=rgba)
        w.box_minmax(f"{prefix}_wall_n", (x - thk / 2, o, 0), (x + thk / 2, y_hi, height), rgba=rgba)
        w.box_minmax(f"{prefix}_lintel", (x - thk / 2, -o, 2.0), (x + thk / 2, o, height + 0.1), rgba=rgba)

    # ---------------- door A: 13 mm bevelled threshold ----------------
    door_wall("doorA", DOOR_A["x"], DOOR_A["opening"], DOOR_A["wall_thk"], DOOR_A["height"])
    t = THRESHOLD
    hw = t["top_w"] / 2 + t["bevel_run"]
    ys = DOOR_A["opening"] / 2 + 0.05
    # trapezoid prism (x run, z rise) extruded along y; bottom 1 mm below the slab top to avoid a seam
    xs = [(-hw, -0.001), (-t["top_w"] / 2, t["h"]), (t["top_w"] / 2, t["h"]), (hw, -0.001)]
    verts = [(x, y, z) for (x, z) in xs for y in (-ys, ys)]
    w.assets.append(f'<mesh name="threshold_mesh" vertex="{" ".join(f(v) for v in verts)}"/>')
    w.geoms.append(f'<geom name="gnd_threshold" type="mesh" mesh="threshold_mesh" pos="{DOOR_A["x"]} 0 0" '
                   f'rgba="0.55 0.45 0.30 1"/>')
    meta["features"]["threshold"] = dict(x=DOOR_A["x"], height=t["h"], top_w=t["top_w"], bevel_run=t["bevel_run"],
                                         door_opening=DOOR_A["opening"])

    # ---------------- door B: 6 mm vertical lip ----------------
    door_wall("doorB", DOOR_B["x"], DOOR_B["opening"], DOOR_B["wall_thk"], DOOR_B["height"])
    w.box_minmax("gnd_lip", (DOOR_B["x"] - LIP["w"] / 2, -DOOR_B["opening"] / 2 - 0.05, -0.001),
                 (DOOR_B["x"] + LIP["w"] / 2, DOOR_B["opening"] / 2 + 0.05, LIP["h"]), rgba="0.30 0.30 0.32 1")
    meta["features"]["lip"] = dict(x=DOOR_B["x"], height=LIP["h"], width=LIP["w"], door_opening=DOOR_B["opening"])

    # ---------------- elevator ----------------
    e = ELEVATOR
    lx = e["landing_x"]
    cab_x0 = lx + e["gap"]
    cab_x1 = cab_x0 + e["cab_len"]
    door_wall("lift_landing", lx - 0.025, e["opening"], 0.05, e["height"], rgba="0.70 0.72 0.75 1")
    # landing slab edge = gnd_floor end at x = 9.0 ; cab floor top at +mismatch
    w.box_minmax("gnd_elevator_cab", (cab_x0, -e["cab_half_w"], -0.10), (cab_x1, e["cab_half_w"], e["mismatch"]),
                 rgba="0.55 0.57 0.60 1")
    cw = e["wall_thk"]
    w.box_minmax("elev_wall_s", (cab_x0, -e["cab_half_w"] - cw, 0), (cab_x1, -e["cab_half_w"], e["height"]),
                 rgba="0.75 0.77 0.80 1")
    w.box_minmax("elev_wall_n", (cab_x0, e["cab_half_w"], 0), (cab_x1, e["cab_half_w"] + cw, e["height"]),
                 rgba="0.75 0.77 0.80 1")
    w.box_minmax("elev_wall_back", (cab_x1, -e["cab_half_w"] - cw, 0), (cab_x1 + cw, e["cab_half_w"] + cw,
                 e["height"]), rgba="0.75 0.77 0.80 1")
    meta["features"]["elevator"] = dict(landing_edge_x=lx, gap=e["gap"], cab_x=(cab_x0, cab_x1),
                                        cab_floor_z=e["mismatch"], cab_half_w=e["cab_half_w"], opening=e["opening"])

    # ---------------- shelves ----------------
    s = SHELF
    fy0 = s["front_y"]
    by = fy0 - s["depth"]
    pt = s["panel_thk"]
    shelf_wood = "0.62 0.50 0.36 1"
    tag_ids = []
    items = []
    next_id = 0
    for uname, x0, x1 in s["units"]:
        p = f"shelf{uname}"
        w.box_minmax(f"{p}_side_l", (x0, by, 0), (x0 + pt, fy0, s["height"]), rgba=shelf_wood)
        w.box_minmax(f"{p}_side_r", (x1 - pt, by, 0), (x1, fy0, s["height"]), rgba=shelf_wood)
        w.box_minmax(f"{p}_back", (x0, by - pt, 0), (x1, by, s["height"]), rgba=shelf_wood)
        w.box_minmax(f"{p}_plinth", (x0 + pt, by, 0), (x1 - pt, fy0, s["plinth_top_z"]), rgba=shelf_wood)
        w.box_minmax(f"{p}_top", (x0, by, s["height"] - pt), (x1, fy0, s["height"]), rgba=shelf_wood)
        for k, zt in enumerate(s["board_top_z"]):
            w.box_minmax(f"{p}_board{k}", (x0 + pt, by, zt - s["board_thk"]), (x1 - pt, fy0, zt), rgba=shelf_wood)
            # items: alternate box / bottle, centred 0.10 m behind the front face (50-150 mm range of the spec)
            n = 4
            for j in range(n):
                ix = x0 + (x1 - x0) * (j + 0.5) / n
                kind = "box" if (j + k) % 2 == 0 else "bottle"
                iy = fy0 - 0.10
                tid = next_id
                next_id += 1
                tag_ids.append(tid)
                items.append(dict(name=f"item_{tid:03d}", tag_id=tid, kind=kind, unit=uname, board=k,
                                  pos=[round(ix, 4), round(iy, 4), zt], board_top_z=zt))
    meta["features"]["shelves"] = dict(front_y=fy0, depth=s["depth"], units=s["units"], board_top_z=s["board_top_z"])

    # ---------------- items (free bodies) with AprilTag tiles on the aisle-facing (+y) side ----------------
    tile = TAG["black_edge"] * TAG["cells_total"] / TAG["cells_black"]
    w.assets.append(tag_mesh_xml("tag_tile", tile))
    for it in items:
        tid = it["tag_id"]
        w.assets.append(f'<texture name="tex_tag{tid:03d}" type="2d" file="tags/tag36h11_{tid:03d}.png"/>')
        w.assets.append(f'<material name="mat_tag{tid:03d}" texture="tex_tag{tid:03d}" specular="0" shininess="0" '
                        f'reflectance="0" emission="0.15"/>')
        x, y, zt = it["pos"]
        if it["kind"] == "box":
            hx, hy, hz = 0.045, 0.035, 0.060           # 90 x 70 x 120 mm, 0.20 kg
            mass = 0.20
            col = "0.85 0.30 0.20 1"
            gx = f'<geom name="{it["name"]}_body" type="box" size="{hx} {hy} {hz}" mass="{mass}" rgba="{col}" ' \
                 f'friction="0.8 0.01 0.001"/>'
            front = hy
            tz = 0.0
        else:
            r, hz = 0.033, 0.100                        # 66 mm x 200 mm bottle, 0.50 kg (= LOAD_REQ payload)
            mass = 0.50
            col = "0.20 0.45 0.80 1"
            gx = f'<geom name="{it["name"]}_body" type="cylinder" size="{r} {hz}" mass="{mass}" rgba="{col}" ' \
                 f'friction="0.8 0.01 0.001"/>'
            front = r
            tz = 0.010
        it.update(mass=mass, size_half=[hx, hy, hz] if it["kind"] == "box" else [r, hz],
                  tag_center=[x, round(y + front + 0.0005, 4), round(zt + hz + tz, 4)], tag_normal=[0, 1, 0])
        it["pos"] = [x, y, round(zt + hz + 0.0005, 4)]
        w.bodies.append(
            f'<body name="{it["name"]}" pos="{f(it["pos"])}">\n'
            f'  <freejoint name="{it["name"]}_free"/>\n  {gx}\n'
            f'  <geom name="{it["name"]}_tag" type="mesh" mesh="tag_tile" material="mat_tag{tid:03d}" '
            f'pos="0 {front + 0.0002:.4f} {tz}" contype="0" conaffinity="0" mass="0.0001"/>\n</body>')
    meta["items"] = items

    # ---------------- people (mocap) ----------------
    for pp in PEOPLE:
        x0, y0 = (pp["a"] if pp["kind"] == "shuttle" else [pp["c"][0] + pp["radius"], pp["c"][1]])
        w.bodies.append(
            f'<body name="{pp["name"]}" mocap="true" pos="{x0} {y0} 0">\n'
            f'  <geom name="{pp["name"]}_geom" type="cylinder" size="{pp["r"]} {pp["h"] / 2}" pos="0 0 {pp["h"] / 2}" '
            f'group="2" rgba="0.95 0.75 0.20 1"/>\n'
            f'  <geom name="{pp["name"]}_head" type="sphere" size="0.11" pos="0 0 {pp["h"] + 0.08}" group="2" '
            f'rgba="0.90 0.70 0.55 1" contype="0" conaffinity="0"/>\n</body>')

    # ---------------- fixed cameras ----------------
    def cam(name, pos, target, fovy=60):
        pos, target = np.array(pos, float), np.array(target, float)
        fwd = target - pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        w.cams.append(f'<camera name="{name}" pos="{f(pos)}" xyaxes="{f(right)} {f(up)}" fovy="{fovy}"/>')

    cam("cam_overview", (3.6, -4.5, 11.0), (3.6, 0.0, 0.0), 65)
    cam("cam_aisle", (2.2, 0.9, 1.25), (2.2, -0.75, 0.55), 75)
    cam("cam_shelf_side", (0.2, 0.3, 1.3), (1.6, -0.6, 0.6), 60)
    cam("cam_spawn", (-1.8, -2.2, 1.8), (0.6, 0.0, 0.3), 60)
    # door/elevator cameras sit on the approach side of each wall (walls span the full store width)
    cam("cam_threshold", (DOOR_A["x"] - 0.55, -1.0, 0.45), (DOOR_A["x"], 0.0, 0.05), 55)
    cam("cam_lip", (DOOR_B["x"] - 0.55, -1.0, 0.45), (DOOR_B["x"], 0.0, 0.05), 55)
    cam("cam_elevator", (lx - 0.55, -0.95, 0.45), (lx + 0.05, 0.0, 0.05), 60)
    cam("cam_elevator_wide", (DOOR_B["x"] + 0.3, 1.3, 1.5), (lx + 0.4, 0.0, 0.2), 65)
    cam("cam_elevator_cab", (cab_x1 - 0.12, 0.55, 1.3), (lx, 0.0, 0.05), 70)
    meta["cameras"] = [c.split('"')[1] for c in w.cams]

    xml = f"""<mujoco model="autocart_store">
  <!-- GENERATED by sim/world/gen_world.py - edit the generator, not this file -->
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size memory="200M"/>
  <visual>
    <global offwidth="1920" offheight="1080"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.30 0.30 0.30" diffuse="0.25 0.25 0.25" specular="0 0 0"/>
  </visual>
  <default>
    <geom friction="0.9 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
  </default>
  <asset>
    <texture name="tex_floor" type="2d" builtin="checker" rgb1="0.82 0.82 0.80" rgb2="0.74 0.74 0.72" width="512"
             height="512"/>
    <material name="floor" texture="tex_floor" texrepeat="12 6" reflectance="0" specular="0.1"/>
    <texture name="skybox" type="skybox" builtin="gradient" rgb1="0.6 0.7 0.85" rgb2="0.2 0.2 0.25" width="256"
             height="256"/>
    {chr(10).join("    " + a for a in w.assets).strip()}
  </asset>
  <worldbody>
    <light name="sun" directional="true" pos="3 -2 6" dir="-0.2 0.3 -1" diffuse="0.45 0.45 0.45" specular="0.1 0.1 0.1" castshadow="true"/>
    <light name="lamp_aisle" pos="2.2 0.5 2.6" dir="0 -0.3 -1" diffuse="0.25 0.25 0.25" specular="0 0 0" castshadow="false"/>
    {chr(10).join("    " + g for g in w.geoms).strip()}
    {chr(10).join("    " + c for c in w.cams).strip()}
    {chr(10).join("    " + b.replace(chr(10), chr(10) + "    ") for b in w.bodies).strip()}
  </worldbody>
</mujoco>
"""
    gen_tags(tag_ids)
    with open(os.path.join(HERE, "store.xml"), "w") as fh:
        fh.write(xml)
    with open(os.path.join(HERE, "world_meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    print(f"wrote store.xml ({len(items)} items, {len(PEOPLE)} people, {len(w.cams)} cameras)")


if __name__ == "__main__":
    main()
