"""Combine the mock-store world with a robot MJCF (MjSpec attach) at a spawn pose.

Robot file resolution: explicit path > sim/model/autocart.xml (integration stage output) > sim/model/placeholder_box.xml.
Everything from the robot file lands under the prefix "robot/" (bodies, joints, geoms, sites, actuators, sensors).
"""
import json
import math
import os

import mujoco
import numpy as np

SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_XML = os.path.join(SIM_DIR, "world", "store.xml")
WORLD_META = os.path.join(SIM_DIR, "world", "world_meta.json")
ROBOT_XML = os.path.join(SIM_DIR, "model", "autocart.xml")
PLACEHOLDER_XML = os.path.join(SIM_DIR, "model", "placeholder_box.xml")
PREFIX = "robot/"
ROOT_CANDIDATES = ("base_footprint", "base_link", "autocart", "robot", "base")


def resolve_robot_xml(path=None):
    if path:
        return os.path.abspath(path), "explicit"
    if os.path.exists(ROBOT_XML):
        return ROBOT_XML, "integration"
    return PLACEHOLDER_XML, "placeholder"


def _absolutise_assets(spec, xml_path):
    """Make mesh/texture/hfield/skin file paths absolute so they survive being attached into another spec."""
    base = os.path.dirname(os.path.abspath(xml_path))
    mdir = os.path.join(base, spec.meshdir or "")
    tdir = os.path.join(base, spec.texturedir or "")
    for m in spec.meshes:
        if m.file and not os.path.isabs(m.file):
            m.file = os.path.join(mdir, m.file)
    for t in spec.textures:
        if t.file and not os.path.isabs(t.file):
            t.file = os.path.join(tdir, t.file)
        cf = list(t.cubefiles) if hasattr(t, "cubefiles") else []
        if any(cf):
            t.cubefiles = [c if (not c or os.path.isabs(c)) else os.path.join(tdir, c) for c in cf]
    for h in spec.hfields:
        if h.file and not os.path.isabs(h.file):
            h.file = os.path.join(base, h.file)
    spec.meshdir = ""
    spec.texturedir = ""


def _find_root(spec):
    kids = list(spec.worldbody.bodies)
    for name in ROOT_CANDIDATES:
        for b in kids:
            if b.name == name:
                return b
    for b in kids:                                    # first top-level body with a free joint
        if any(j.type == mujoco.mjtJoint.mjJNT_FREE for j in b.joints):
            return b
    if len(kids) == 1:
        return kids[0]
    raise ValueError(f"cannot find robot root body among {[b.name for b in kids]}")


DROP_Z = 0.002   # spawn this far above the floor: exactly-touching cylinder/box pairs give bogus nativeccd contacts


MOD_KEYS = ("front_caster_gap", "com_x", "mass_scale", "floor_mu", "wheel_tau_max")


def _apply_spec_mods(robot, mods, applied):
    """Robot-spec edits before attach. front_caster_gap: lift the front caster contact to this height above the floor
    (rigid caster geoms named '*caster_f*'); com_x: move the battery + laptop mass geoms fore/aft so the STOW CoM x
    lands on this value (reports the physical move needed)."""
    if "front_caster_gap" in mods:
        hits = [g for b in robot.bodies for g in b.geoms if "caster_f" in g.name and
                not any(j.type == mujoco.mjtJoint.mjJNT_SLIDE for j in b.joints)]
        for g in hits:
            g.pos = [g.pos[0], g.pos[1], float(g.size[0]) + float(mods["front_caster_gap"])]
        applied["front_caster_gap"] = dict(value=mods["front_caster_gap"], geoms=[g.name for g in hits])
    if "com_x" in mods:
        movers = [g for g in robot.geoms if g.name.startswith(("battery", "laptop")) and g.mass > 0]
        m = robot.compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        root = _find_root(robot)
        rid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, root.name)
        M, cx = float(m.body_subtreemass[rid]), float(d.subtree_com[rid][0])
        mm = sum(g.mass for g in movers)
        dx = (float(mods["com_x"]) - cx) * M / mm if mm > 0 else 0.0
        for g in movers:
            g.pos = [g.pos[0] + dx, g.pos[1], g.pos[2]]
        applied["com_x"] = dict(target=mods["com_x"], was=round(cx, 4), moved_geoms=[g.name for g in movers],
                                moved_kg=round(mm, 3), move_m=round(dx, 4))


def _apply_model_mods(model, mods, root_name, applied):
    """Compiled-model edits: mass_scale (all robot body masses/inertias), floor_mu (sliding friction of every gnd_*
    geom AND the drive wheels; MuJoCo takes the max of the pair, so both are set)."""
    rid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, root_name)
    if "mass_scale" in mods:
        s = float(mods["mass_scale"])
        for b in range(model.nbody):
            if model.body_rootid[b] == rid:
                model.body_mass[b] *= s
                model.body_inertia[b] *= s
        applied["mass_scale"] = s
    if "wheel_tau_max" in mods:
        tau = float(mods["wheel_tau_max"])
        hits = []
        for a in range(model.nu):
            j = model.actuator_trnid[a, 0]
            jn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) or ""
            if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and jn.endswith("wheel_joint"):
                model.actuator_ctrlrange[a] = (-tau, tau)
                if model.actuator_forcelimited[a]:
                    model.actuator_forcerange[a] = (-tau, tau)
                hits.append(jn)
        applied["wheel_tau_max"] = dict(value=tau, joints=hits)
    if "floor_mu" in mods:
        mu = float(mods["floor_mu"])
        n = 0
        for g in range(model.ngeom):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if name.startswith("gnd_") or (model.body_rootid[model.geom_bodyid[g]] == rid and "wheel" in name):
                model.geom_friction[g, 0] = mu
                n += 1
        applied["floor_mu"] = dict(value=mu, geoms=n)


def build(robot_xml=None, spawn=(0.0, 0.0, 0.0), spawn_z=0.0, world_xml=WORLD_XML, extra_cameras=True, mods=None):
    """Return (model, data, info). spawn = (x, y, yaw) of base_footprint in the world (ROS map frame).
    spawn_z = floor height under the robot (e.g. 0.010 in the elevator cab); the robot is dropped from DROP_Z above.
    mods = optional robustness / design-variant edits (MOD_KEYS), recorded in info['mods_applied']."""
    mods = dict(mods or {})
    unknown = set(mods) - set(MOD_KEYS)
    if unknown:
        raise ValueError(f"unknown mods {unknown}; known {MOD_KEYS}")
    applied = {}
    robot_xml, source = resolve_robot_xml(robot_xml)
    world = mujoco.MjSpec.from_file(world_xml)
    _absolutise_assets(world, world_xml)
    robot = mujoco.MjSpec.from_file(robot_xml)
    _absolutise_assets(robot, robot_xml)
    _apply_spec_mods(robot, mods, applied)
    root = _find_root(robot)
    root_name = PREFIX + root.name
    has_free = any(j.type == mujoco.mjtJoint.mjJNT_FREE for j in root.joints)
    if not has_free:
        root.add_freejoint(name="base_free")
    # the robot file's own pose of the root is replaced by the spawn frame
    root.pos = [0, 0, 0]
    root.quat = [1, 0, 0, 0]
    x, y, yaw = spawn
    frame = world.worldbody.add_frame(pos=[x, y, spawn_z + DROP_Z], quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    frame.attach_body(root, PREFIX, "")
    model = world.compile()
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, root_name) < 0:
        raise RuntimeError(f"robot root {root_name} not found after attach")
    _apply_model_mods(model, mods, root_name, applied)
    data = mujoco.MjData(model)
    mujoco.mj_setConst(model, data)
    mujoco.mj_forward(model, data)
    with open(WORLD_META) as fh:
        meta = json.load(fh)
    info = dict(robot_xml=robot_xml, robot_source=source, root=root_name, world_meta=meta,
                spawn=list(spawn), mods_applied=applied)
    return model, data, info


if __name__ == "__main__":
    import sys
    m, d, info = build(sys.argv[1] if len(sys.argv) > 1 else None)
    print(info["robot_source"], info["robot_xml"], "nbody", m.nbody, "njnt", m.njnt, "nu", m.nu, "ngeom", m.ngeom)
    for i in range(m.nu):
        print(" actuator", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i))
