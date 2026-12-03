"""Generate the PLACEHOLDER robot MJCFs from the current CAD reports (no hand-typed masses).

  python sim/model/gen_placeholder.py            (Mac or gpu-4090; plain Python, no MuJoCo needed)

Reads cad/out/{base,mast,arm,head}_report.json (+ integration_report.md numbers for the comparison only) and writes:
  placeholder_box.xml                 BASELINE = base rev F as designed: rigid casters, front caster 2 mm short
                                      (statically determinate: 2 wheels + rear caster; front caster lands under braking)
  placeholder_box_rigid_casters.xml   variant A: rigid 4-point (front caster gap 0) - the over-constrained regression case
  placeholder_box_sprung_front.xml    variant C: front caster on a hinged 2020 offcut + compression spring 7.5 N/mm,
                                      +-13 mm travel (a real part with a stated stiffness; not in the CAD/BOM)
  placeholder_box_front_gap13.xml     variant B13 = PROPOSED base fix from the base_variants sweep: as B but the front
                                      caster spacer ~13 mm short (contact 13 mm above the floor; rests on wheels + rear)
  cad_reference.json                  masses / CoM the sim must reproduce (harness check 'mass_com_vs_cad')

Frames: CAD (spec.py) X right, Y forward, Z up, mm  ->  ROS x = Y/1000, y = -X/1000, z = Z/1000 (CONTRACT 2.1).
Every mass-carrying geom is visual-only (contype 0); collision geoms are mass 0 and model the real envelopes
(wheels, casters at their INWARD trail = worst case for tipping, rear anti-tip rollers, chassis/motor/cradle undersides).
No compliance anywhere that a real part does not provide (guide 2026-11-21: the old 10 N/mm caster spring was fictitious).
"""
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(os.path.dirname(HERE))
CAD_OUT = os.path.join(PROJ, "cad", "out")


def ros(p):
    X, Y, Z = p
    return (Y / 1000.0, -X / 1000.0, Z / 1000.0)


def load(name):
    with open(os.path.join(CAD_OUT, f"{name}_report.json")) as fh:
        return json.load(fh)


def combine(items):
    m = sum(i[0] for i in items)
    c = [sum(i[0] * i[1][k] for i in items) / m for k in range(3)]
    return m, c


BASE_GROUPS = [   # (group, regex on part name, visual half-size m, rgba)
    ("battery", r"battery", (0.075, 0.050, 0.030), "0.20 0.25 0.55 1"),
    ("laptop", r"laptop", (0.120, 0.177, 0.009), "0.15 0.15 0.15 1"),
    ("motor_L", r"(gearmotor|motor_bracket)_L", (0.019, 0.045, 0.019), "0.3 0.3 0.3 1"),
    ("motor_R", r"(gearmotor|motor_bracket)_R", (0.019, 0.045, 0.019), "0.3 0.3 0.3 1"),
    ("wheel_L", r"(wheel|hub)_L", None, None),
    ("wheel_R", r"(wheel|hub)_R", None, None),
    ("caster_mount_F", r"caster(_spacer)?_F", (0.021, 0.021, 0.020), "0.6 0.6 0.6 1"),
    ("caster_mount_B", r"caster(_block)?_B", (0.021, 0.021, 0.020), "0.6 0.6 0.6 1"),
    ("rollers", r"roller|bearing_608|axle_m8", (0.010, 0.150, 0.010), "0.9 0.4 0.1 1"),
    ("lidar", r"rplidar|lidar_stand|crash_foam|dropoff_tof", (0.030, 0.030, 0.035), "0.1 0.1 0.1 1"),
    ("storage_bin", r"storage_bin", (0.090, 0.125, 0.045), "0.3 0.5 0.3 0.6"),
    ("electronics", r"tray|perfboard|esp32|tmc|drv|bno|buck|relay|fuse|conn_", (0.060, 0.080, 0.015),
     "0.1 0.45 0.2 1"),
    ("frame", r".", (0.190, 0.175, 0.020), "0.55 0.58 0.62 1"),    # rails, members, brackets, fasteners, wiring
]


def build_model():
    base, mast, arm, head = (load(n) for n in ("base", "mast", "arm", "head"))
    groups = {g[0]: [] for g in BASE_GROUPS}
    for p in base["parts"]:
        name = p["name"].split("/")[-1]
        for g, rx, *_ in BASE_GROUPS:
            if re.search(rx, name):
                groups[g].append((p["mass_kg"], ros(p["cg_mm"])))
                break
    G = {g: combine(v) for g, v in groups.items() if v}
    # mast: fixed part = total - carriage (both at the exported DEFAULT pose, z_arm 600)
    mt, mc = mast["total_mass_kg"], ros(mast["cg_global_mm"])
    cm, cc = mast["carriage"]["mass_kg"], ros(mast["carriage"]["cg_at_default_pose"])
    mf = mt - cm
    mast_fixed = (mf, [(mt * mc[k] - cm * cc[k]) / mf for k in range(3)])
    # arm: structural-density masses (0.75 solid), CGs from cg_vs_reach_and_payload.reach0 at z_arm 600
    mb = arm["mass_breakdown"]
    r0 = mb["cg_vs_reach_and_payload"]["reach0"]
    arm_car = (mb["with_structural_print_density_075"]["carriage"], ros(r0["carriage"]["cg"]))
    arm_mov = (mb["with_structural_print_density_075"]["moving"], ros(r0["moving"]["cg"]))
    reach = arm["reach"]
    hd = (head["planning_mass"]["mass_kg"], ros(head["planning_mass"]["cg_global_mm"]))
    with open(os.path.join(CAD_OUT, "head_joints.json")) as fh:
        hj = json.load(fh)
    return dict(G=G, mast_fixed=mast_fixed, carriage=(cm, cc), arm_car=arm_car, arm_mov=arm_mov, reach=reach,
                head=hd, head_urdf=hj["urdf"], head_view=head["view_study"], lift=mast["lift"],
                base_stab=base["stability_for_integrator"], revs=dict(base=base["revision"][:60],
                mast=mast["revision"][:60], arm=arm["revision"][:60], head=head.get("rev", "")[:60]))


def f3(v):
    return " ".join(f"{x:.4f}" for x in v)


def rel(a, b):
    return [a[k] - b[k] for k in range(3)]


def xml(M, variant):
    G = M["G"]
    stab = M["base_stab"]["contacts_mm"]
    # casters: contact at the inward trail position (base's worst case) -> ROS x
    xf = stab["caster_contacts_used"][0][1] / 1000.0      # +0.140
    xb = stab["caster_contacts_used"][1][1] / 1000.0      # -0.160
    gap_f = dict(B=0.002, A=0.0, C=0.0, B13=0.013)[variant]
    R_CAST = 0.025
    Z_ARM_REF = 0.600                                       # arm/mast CGs exported at z_arm 600
    lift_origin = (-0.110, 0.125, 0.0)                      # CAD carriage face (x -125, y -110) -> ROS
    arm_origin_world_reach0 = (-0.110, -0.260, Z_ARM_REF)   # TCP at reach 0 (spec TCP_RETRACTED_X 260)
    pan_o = M["head_urdf"]["head_pan_link"]["origin_m"]
    pan_origin = ros([v * 1000 for v in pan_o])
    cam_o = ros(M["head_view"]["camera_optical_centre_global_pan0"])
    lo_l, hi_l = (v / 1000.0 for v in M["lift"]["z_arm_hard_stops"])
    lo_a, hi_a = (v / 1000.0 for v in M["reach"]["hard_stops_mm"])
    pan_lim = M["head_urdf"]["head_pan_link"]["limit_rad"]
    tilt = M["head_view"]["tilt_fixed_deg"]
    import math
    ct, st = math.cos(math.radians(-tilt)), math.sin(math.radians(-tilt))
    lines = []
    A = lines.append
    A(f'<mujoco model="autocart_placeholder_{variant}">')
    A(f'  <!-- GENERATED by sim/model/gen_placeholder.py (variant {variant}) from cad/out reports: '
      f'base {M["revs"]["base"]!r}, mast {M["revs"]["mast"]!r}, arm {M["revs"]["arm"]!r}, head {M["revs"]["head"]!r}. '
      f'Do not hand-edit; re-run the generator. Contract: sim/README.md. -->')
    A('  <compiler angle="radian" autolimits="true"/>')
    A('  <default>')
    A('    <default class="robot">')
    A('      <geom contype="2" conaffinity="1" group="1" rgba="0.35 0.38 0.42 1" friction="0.8 0.005 0.0001" mass="0"/>')
    A('      <default class="mass"><geom contype="0" conaffinity="0" group="1"/></default>')
    A('      <default class="wheel"><geom type="cylinder" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 1" '
      'solref="0.004 1"/></default>')
    A('      <!-- swivel casters as frictionless spheres at the inward-trail contact; RIGID (2" caster: tyre + plate + '
      'printed spacer ~ hundreds of N/mm); priority makes condim/friction win over the floor -->')
    A('      <default class="caster"><geom type="sphere" condim="1" priority="1" friction="0 0 0" '
      'rgba="0.6 0.6 0.6 1" solref="0.004 1"/></default>')
    A('      <default class="roller"><geom type="sphere" condim="1" priority="1" friction="0 0 0" '
      'rgba="0.9 0.4 0.1 1" solref="0.004 1"/></default>')
    A('    </default>')
    A('  </default>')
    A('  <worldbody>')
    A('    <light name="unused" pos="0 0 3" active="false"/>')
    A('    <body name="base_footprint" pos="0 0 0" childclass="robot">')
    A('      <freejoint name="base_free"/>')
    for g, rx, size, rgba in BASE_GROUPS:
        if g.startswith("wheel") or g not in G or size is None:
            continue
        m, c = G[g]
        A(f'      <geom name="{g}" class="mass" type="box" pos="{f3(c)}" size="{f3(size)}" mass="{m:.4f}" rgba="{rgba}"/>')
    m, c = M["mast_fixed"]
    A(f'      <geom name="mast_fixed_mass" class="mass" type="sphere" size="0.01" pos="{f3(c)}" mass="{m:.4f}" '
      f'rgba="0.7 0.7 0.75 0"/>')
    A('      <!-- collision envelopes (mass 0): CAD rails z 70-110, motors z 31.6-68.5, battery cradle lowest 30 mm, '
      'laptop z 120-137, bin (spec BASKET), lidar stand + crash foam -->')
    A('      <geom name="chassis" type="box" pos="0.000 0 0.090" size="0.190 0.175 0.020"/>')
    A('      <geom name="motor_box_L" type="box" pos="-0.005 0.134 0.050" size="0.019 0.042 0.019"/>')
    A('      <geom name="motor_box_R" type="box" pos="-0.005 -0.134 0.050" size="0.019 0.042 0.019"/>')
    A('      <geom name="battery_cradle" type="box" pos="-0.042 0 0.050" size="0.080 0.055 0.020"/>')
    A('      <geom name="laptop_box" type="box" pos="0.105 0 0.1285" size="0.121 0.177 0.0085"/>')
    A('      <geom name="bin_box" type="box" pos="-0.110 -0.165 0.155" size="0.090 0.125 0.045" rgba="0.3 0.5 0.3 0.5"/>')
    A('      <geom name="lidar_stand" type="box" pos="0.235 0 0.140" size="0.025 0.025 0.025"/>')
    A('      <geom name="crash_foam" type="box" pos="0.265 0 0.115" size="0.005 0.120 0.015" rgba="0.9 0.8 0.2 1"/>')
    A('      <geom name="lidar_puck" type="cylinder" pos="0.234 0 0.1736" size="0.028 0.012" group="3"/>')
    A('      <site name="laser" pos="0.234 0 0.185"/>')
    A('      <site name="imu" pos="-0.038 0.005 0.120"/>')
    A('      <geom name="mast" type="box" pos="-0.110 0.165 0.610" size="0.010 0.020 0.500" rgba="0.7 0.7 0.75 1"/>')
    A('      <geom name="estop" type="cylinder" pos="-0.110 0.195 1.050" zaxis="0 1 0" size="0.02 0.015" '
      'rgba="0.9 0.1 0.1 1"/>')
    # casters
    if variant == "C":
        A('      <!-- VARIANT C: front caster on a hinged 2020 offcut (M5 shoulder-bolt pivot) + compression spring '
          '7.5 N/mm, +-13 mm travel to a limit bolt. Modelled as a vertical slide at the caster. -->')
        A(f'      <body name="caster_f_link" pos="{xf:.4f} 0 {R_CAST:.4f}">')
        A('        <joint name="caster_f_spring" type="slide" axis="0 0 1" range="-0.013 0.013" stiffness="7500" '
          'damping="40"/>')
        A(f'        <geom name="caster_f" class="caster" size="{R_CAST}" mass="0.07"/>')
        A('      </body>')
    else:
        A(f'      <!-- front caster: contact {gap_f*1000:.0f} mm above the floor plane (base rev F: front spacer 2 mm short) -->')
        A(f'      <geom name="caster_f" class="caster" pos="{xf:.4f} 0 {R_CAST + gap_f:.4f}" size="{R_CAST}"/>')
    A(f'      <geom name="caster_r" class="caster" pos="{xb:.4f} 0 {R_CAST:.4f}" size="{R_CAST}"/>')
    A('      <!-- rear anti-tip rollers only (base rev F), lowest point 20 mm up -->')
    for s, n in ((1, "rl"), (-1, "rr")):
        A(f'      <geom name="antitip_{n}" class="roller" pos="-0.160 {s*0.165:.3f} 0.040" size="0.020"/>')
    for s, n in ((1, "left"), (-1, "right")):
        wm, wc = G[f"wheel_{n[0].upper()}"]
        A(f'      <body name="{n}_wheel_link" pos="0 {s*0.190:.3f} 0.045">')
        A(f'        <joint name="{n}_wheel_joint" type="hinge" axis="0 1 0" damping="0.02" armature="0.02"/>')
        A(f'        <geom name="{n}_wheel" class="wheel" zaxis="0 1 0" size="0.045 0.005" mass="{wm:.4f}"/>')
        A('      </body>')
    # lift carriage + arm fixed stage
    cm, cc = M["carriage"]
    am, ac = M["arm_car"]
    ref = (lift_origin[0], lift_origin[1], Z_ARM_REF)
    A(f'      <!-- lift: Tr8x2 direct; q = z_arm; hard stops {lo_l:.3f}/{hi_l:.3f}. armature = rotor 54 g*cm^2 reflected '
      f'through the 2 mm lead = 5.4e-6*(2*pi/0.002)^2 = 53 kg (ESTIMATE) -->')
    A(f'      <body name="lift_link" pos="{f3(lift_origin)}">')
    A(f'        <joint name="lift_joint" type="slide" axis="0 0 1" range="{lo_l:.3f} {hi_l:.3f}" damping="20" armature="53"/>')
    A(f'        <geom name="carriage" type="box" pos="0 0.010 0" size="0.035 0.025 0.080" mass="0" />')
    A(f'        <geom name="carriage_mass" class="mass" type="sphere" size="0.01" pos="{f3(rel(cc, ref))}" mass="{cm:.4f}" rgba="0 0 0 0"/>')
    A(f'        <geom name="arm_fixed_mass" class="mass" type="sphere" size="0.01" pos="{f3(rel(ac, ref))}" mass="{am:.4f}" rgba="0 0 0 0"/>')
    A('        <geom name="arm_spine" type="box" pos="0 -0.110 0.050" size="0.010 0.232 0.010" rgba="0.7 0.7 0.75 1"/>')
    A('        <!-- optional carriage webcam looking along the arm (guide alternative to the fixed-tilt head camera) -->')
    A('        <camera name="carriage_camera" pos="0.030 -0.020 0.090" xyaxes="-1 0 0 0 -0.17 0.985" fovy="45.3"/>')
    mm, mc = M["arm_mov"]
    aref = arm_origin_world_reach0
    A(f'        <body name="arm_link" pos="0 -0.385 0">')
    A(f'          <!-- arm rev3: reach soft 0..{M["reach"]["software_range_mm"][1]/1000:.3f}, hard stops {lo_a:.3f}/{hi_a:.3f}; '
      'armature = rotor reflected through the 20T GT2 pulley 5.4e-6/0.006366^2 = 0.13 kg -->')
    A(f'          <joint name="arm_joint" type="slide" axis="0 -1 0" range="{lo_a:.3f} {hi_a:.3f}" damping="5" armature="0.13"/>')
    A(f'          <geom name="arm_moving_mass" class="mass" type="sphere" size="0.01" pos="{f3(rel(mc, aref))}" mass="{mm:.4f}" rgba="0 0 0 0"/>')
    A('          <geom name="arm_bar" type="box" pos="0 0.108 0.050" size="0.010 0.108 0.010" rgba="0.8 0.8 0.85 1"/>')
    A('          <!-- TCP = arm_report TCP; grasp centre 20 mm beyond it (site grasp_centre), fingertips 52 mm beyond. Palm '
      'collides; fingers are visual only (no grasp dynamics: the payload is a force at the TCP) -->')
    A('          <geom name="gripper_body" type="box" pos="0 0.040 0.000" size="0.045 0.020 0.025"/>')
    A('          <site name="gripper_tcp" pos="0 0 0"/>')
    A('          <site name="grasp_centre" pos="0 -0.020 0"/>')
    A('          <body name="left_finger_link" pos="-0.037 0 0">')
    A('            <joint name="gripper_joint" type="slide" axis="1 0 0" range="0 0.074" damping="2"/>')
    A('            <geom name="left_finger" class="mass" type="box" pos="0.004 -0.026 0" size="0.004 0.026 0.012" mass="0.01" rgba="0.9 0.6 0.2 1"/>')
    A('          </body>')
    A('          <geom name="right_finger" class="mass" type="box" pos="-0.041 -0.026 0" size="0.004 0.026 0.012" rgba="0.9 0.6 0.2 1"/>')
    A('        </body>')
    A('      </body>')
    hm, hc = M["head"]
    A(f'      <!-- head rev3.1: SER0044 pan direct (soft +-{math.degrees(pan_lim[1]):.0f} deg), FIXED tilt {tilt:.0f} deg, '
      'C270 PORTRAIT 640x480 (h 34.7 / v 45.3 deg); pan 0 looks along ROS -y (shelf side) -->')
    A(f'      <body name="head_pan_link" pos="{f3(pan_origin)}">')
    A(f'        <joint name="head_pan_joint" type="hinge" axis="0 0 1" range="{pan_lim[0]:.4f} {pan_lim[1]:.4f}" damping="0.2" armature="0.01"/>')
    A(f'        <geom name="head_mass" class="mass" type="box" pos="{f3(rel(hc, pan_origin))}" size="0.040 0.040 0.040" mass="{hm:.4f}" rgba="0.2 0.3 0.6 1"/>')
    A(f'        <camera name="head_camera" pos="{f3(rel(cam_o, pan_origin))}" xyaxes="-1 0 0 0 {-st:.4f} {ct:.4f}" fovy="45.3"/>')
    A('      </body>')
    A('    </body>')
    A('  </worldbody>')
    A('  <actuator>')
    A('    <!-- wheels: torque at the wheel, DRV8871 ILIM 2.13 A x Kt 0.66 = 1.18 N*m (harness runs the PI speed loop) -->')
    A('    <motor name="left_wheel_motor" joint="left_wheel_joint" ctrlrange="-1.18 1.18"/>')
    A('    <motor name="right_wheel_motor" joint="right_wheel_joint" ctrlrange="-1.18 1.18"/>')
    A('    <!-- steppers: position servos; the harness clamps their force each tick to the speed-derated available '
      'thrust from motors.json and models lost steps (stall) -->')
    A(f'    <position name="lift_act" joint="lift_joint" kp="200000" kv="6000" forcerange="-400 400" ctrlrange="{lo_l:.3f} {hi_l:.3f}"/>')
    A(f'    <position name="arm_act" joint="arm_joint" kp="3000" kv="40" forcerange="-60 60" ctrlrange="{lo_a:.3f} {hi_a:.3f}"/>')
    A(f'    <position name="pan_act" joint="head_pan_joint" kp="20" kv="1" forcerange="-1.47 1.47" ctrlrange="{pan_lim[0]:.4f} {pan_lim[1]:.4f}"/>')
    A('    <position name="grip_act" joint="gripper_joint" kp="300" kv="5" forcerange="-20 20" ctrlrange="0 0.074"/>')
    A('  </actuator>')
    A('</mujoco>')
    return "\n".join(lines) + "\n"


def integration_numbers():
    """The (rev2) integration report table, ROS frame, for the comparison print."""
    path = os.path.join(CAD_OUT, "integration_report.md")
    out = {}
    if not os.path.exists(path):
        return out
    for line in open(path):
        mm = re.match(r"\| (stow|default|high_reach) \| ([\d.]+) \| \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)", line)
        if mm:
            out[mm.group(1)] = dict(mass_kg=float(mm.group(2)), com_m=list(ros([float(mm.group(k)) for k in (3, 4, 5)])))
    return out


def main():
    M = build_model()
    for variant, fn in (("B", "placeholder_box.xml"), ("A", "placeholder_box_rigid_casters.xml"),
                        ("C", "placeholder_box_sprung_front.xml"), ("B13", "placeholder_box_front_gap13.xml")):
        with open(os.path.join(HERE, fn), "w") as fh:
            fh.write(xml(M, variant))
    # expected whole-robot mass/CoM at STOW (z_arm 0.300, reach 0, pan 0) from the same reports
    items = [v for k, v in M["G"].items()] + [M["mast_fixed"]]
    dz = 0.300 - 0.600
    for m, c in (M["carriage"], M["arm_car"], M["arm_mov"]):
        items.append((m, [c[0], c[1], c[2] + dz]))
    items.append(M["head"])
    mt, ct = combine(items)
    ref = dict(_note="expected robot mass / CoM. 'subsystem_reports' = sum of the current cad/out/*_report.json "
                     "(what the placeholder is generated from); 'integration_rev2' = integration_report.md table "
                     "(older revs: head 0.90 kg, arm rev2); the harness warns at > 10 % or > 15 mm.",
               subsystem_reports=dict(stow=dict(mass_kg=round(mt, 3), com_m=[round(v, 4) for v in ct])),
               integration_rev2=integration_numbers(), revisions=M["revs"])
    with open(os.path.join(HERE, "cad_reference.json"), "w") as fh:
        json.dump(ref, fh, indent=1)
    print(json.dumps(ref, indent=1))


if __name__ == "__main__":
    main()
