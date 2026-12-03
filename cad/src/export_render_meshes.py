"""Export the AutoCart (END_EFFECTOR=so100) as per-part fine meshes + a rig manifest for the Blender render asset.

Run from cad/:  AUTOCART_EE=so100 python3 src/export_render_meshes.py <out_dir>
Output (millimetres, CAD global frame: X right = shelf side, Y forward, Z up):
  <out>/parts/<sub>__<name>.stl      every CadQuery part at the EXPORT pose (z_arm 300, reach 0, SO-100 q = 0, pan 0)
  <out>/so100/<link>__<File>.stl     vendor SO-100 STLs (full resolution) in their URDF LINK frame, scaled to mm
  <out>/manifest.json                parts (group, provenance, bbox), SO-100 joints (URDF origin/rpy/axis/limits), mount
                                     transform, stage service-loop centrelines per reach, lift-flex rules, screw, lidar, head
Read-only use of the project CAD modules (nothing in cad/ is modified).
"""
import os, sys, json, math
os.environ.setdefault("AUTOCART_EE", "so100")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import trimesh
import cadquery as cq


def _no_text(self, *a, **k):          # render asset: NO text in frame -> skip every engraved label (callers catch the error)
    raise RuntimeError("text disabled for the render export")


cq.Workplane.text = _no_text
import assembly as AY
import arm_so100 as AS
import spec, base, mast, head

OUTD = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else "render_export")
os.makedirs(os.path.join(OUTD, "parts"), exist_ok=True)
os.makedirs(os.path.join(OUTD, "so100"), exist_ok=True)
TOL, ANG = 0.04, 0.12

Z0, R0, Q0 = 300.0, 0.0, (0.0,) * 6
POSE = dict(AY.REF, z_arm=Z0, reach=R0, so100_q=Q0, pan_deg=0.0)

parts = []
for s, n, prov, sh in AY.all_parts(POSE):
    if n.startswith("so100_link_"):
        continue                                  # replaced by the full-resolution vendor meshes below
    g = AY.web_group(s, n)
    try:
        V, F = AY._tess(sh, TOL, ANG)
    except Exception as ex:
        print("tess fail", s, n, ex); continue
    if V is None:
        continue
    m = trimesh.Trimesh(V, F, process=True)
    fn = f"{s}__{n}.stl"
    m.export(os.path.join(OUTD, "parts", fn))
    parts.append(dict(name=f"{s}/{n}", sub=s, part=n, file=fn, group=g, prov=prov, cls=AY._colour_class(s, n, prov),
                      bbox=[m.bounds[0].round(3).tolist(), m.bounds[1].round(3).tolist()], tris=int(len(m.faces))))
    print(g, s, n, len(m.faces))

# ---------------- SO-100 vendor meshes, link frames (mm)
so_links = {}
for ln, L in AS.K.LINKS.items():
    files = []
    for mf in L["meshes"]:
        m = trimesh.load(os.path.join(AS.VEND, mf), force="mesh")
        m.apply_scale(1000.0)
        fn = f"{ln}__{os.path.splitext(os.path.basename(mf))[0]}.stl"
        m.export(os.path.join(OUTD, "so100", fn))
        files.append(dict(file=fn, kind="servo" if "Motor" in mf else "printed", tris=int(len(m.faces))))
    so_links[ln] = files
Tw = AS.link_T(list(Q0), R0, Z0)
link_world = {}
for k, M in Tw.items():
    M = np.array(M, float)
    R = M[:3, :3] / 1000.0
    link_world[k] = dict(R=R.round(9).tolist(), t=M[:3, 3].round(4).tolist())
Mm = AS.mount_T(R0, Z0)
mount = dict(R=(Mm[:3, :3] / 1000.0).round(9).tolist(), t=Mm[:3, 3].round(4).tolist())
joints = []
for j in AS.K.JOINTS_DEF:
    joints.append(dict(name=j["name"], parent=j["parent"], child=j["child"], xyz_mm=[round(1000.0 * v, 5) for v in j["xyz"]], rpy=j["rpy"],
                       axis=j["axis"], limits=[j["lo"], j["hi"]], effort=j["effort"]))
print("so100 joints", [j["name"] for j in joints])

# ---------------- stage service loop centrelines (relative to z_arm = 0, absolute x incl. reach)
loop = {}
for r in np.linspace(0.0, 342.0, 19):
    loop[f"{r:.1f}"] = AS.loop_points(float(r), 40).round(3).tolist()

MJ = AY.MJ
manifest = dict(
    export_pose=dict(z_arm=Z0, reach=R0, so100_q=list(Q0), pan_deg=0.0, head_tilt_deg=-40.0),
    units="mm", frame="CAD global: X right (shelf side), Y forward (drive direction), Z up; origin floor under the axle midpoint",
    parts=parts, so100=dict(links=so_links, link_world_at_export=link_world, mount_at_export=mount, joints=joints,
                            tcp_in_gripper_mm=(AS.TCP_GRIP * 1000.0).round(3).tolist(),
                            poses={k: dict(v, q=list(v["q"])) for k, v in spec.SO100_POSES.items()},
                            stow_cmd_q=list(spec.SO100_STOW_CMD_Q_RAD)),
    lift=dict(axis=[0, 0, 1], range_soft=list(AY.Z_SOFT), range_hard=list(AY.Z_HARD), carriage_origin=[spec.CARRIAGE_FACE_X, spec.ARM_Y, Z0],
              screw=dict(axis_xy=list(spec.LIFT_SCREW["axis_xy"]), z=list(mast.Z_SCREW),
                         lead=spec.LIFT_SCREW["lead"], starts=spec.LIFT_SCREW.get("starts", 4), cad_coupled=MJ["coupled_rotations"]),
              stretch_parts=MJ["stretch_parts"], half_speed_parts=MJ["half_speed_parts"], speed_mm_s=spec.LIFT_DRIVE.get("speed_mm_s")),
    reach=dict(axis=[1, 0, 0], range_soft=list(AY.R_SOFT), hard=list(AY.R_HARD), pan_axis_x0=AS.PAN_X0),
    stage_loop=dict(radius=4.5, points_by_reach=loop),
    head=dict(pan_origin=list(AY.PAN_ORIGIN), pan_soft=list(AY.PAN_SOFT), pan_mech=list(AY.PAN_MECH)),
    wheels=dict(L=[-spec.WHEEL_CX, 0.0, spec.AXLE_Z], R=[spec.WHEEL_CX, 0.0, spec.AXLE_Z], radius=45.0, track=2 * spec.WHEEL_CX),
    casters=dict(F=[0.0, base.CASTER_YF, 0.0], RR=[150.0, -190.0, 0.0], RL=[-150.0, -190.0, 0.0]),
    lidar=dict(xy=list(base.LIDAR_XY), scan_z=base.LIDAR_SCAN_Z, mount_z=base.LIDAR_MOUNT_Z),
)
o, nv, uv = head.camera_pose(0.0)
manifest["head"]["camera_pan0"] = dict(optical_centre=np.round(o, 3).tolist(), view=np.round(nv, 5).tolist(), up=np.round(uv, 5).tolist())
json.dump(manifest, open(os.path.join(OUTD, "manifest.json"), "w"), indent=1, default=float)
print("done", len(parts), "parts ->", OUTD)
