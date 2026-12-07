"""E2E digital-twin world `store_e2e` (single source): MJCF fragment for autocart_sim_bridge + the matching
perception targets file and mission shelf map.

Map/world frame = ROS map frame (robot spawns at the origin heading +x = dock / home pose).

    y
    ^   crate (-2.2, 2.2)                         pillar (1.0, 2.0)
    |
    |   home (0,0) ->  approach A (0.87,-0.58)  park A (1.47,-0.58)   approach B (2.47,-0.58)  park B (3.07,-0.58)
    |   ------- shelf A x 1.0..1.8 ------          ------- shelf B x 2.6..3.4 -------   front face y = -1.00
    +--------------------------------------------------------------------------------> x
    room: walls at x = -3.5 / 5.0, y = -2.0 / 3.0

Shelves (demo checklist): 300 mm deep, boards top z 0.35 / 0.85 (18 mm), skirt from the floor to 0.25 m flush with the
front face (the lidar plane is 0.185 m), side panels, back panel. One 80 mm tag36h11 per board, centred on the bay,
hanging from the board's front edge, tag centre 60 mm below the board top (perception/config/targets.yaml rules).
Items: boxes / cans 50 mm wide (gripper max 74 mm), 35 mm behind the front face, standing on the board.
"""
import math

FACE_Y = -1.00
DEPTH = 0.30
BOARDS = (0.35, 0.85)
BOARD_T = 0.018
SKIRT_TOP = 0.25
SHELF_H = 1.25
TAG_EDGE = 0.080           # black square edge
TAG_DROP = 0.060           # tag centre below the board top
UNITS = {'A': (1.0, 1.8), 'B': (2.6, 3.4)}
SHELF_TAGS = {0: ('A', 0), 1: ('A', 1), 2: ('B', 0), 3: ('B', 1)}       # id -> (unit, board)
SETBACK = 0.035
SETBACKS = {14: 0.100}       # SO-100 e2e: slot 14 sits in the DEEP row (item centre 130 mm behind the face)
# slot id -> (ref tag, right (m, as seen facing the shelf), item w (x), d (y), h, kind, name)
SLOTS = {
    10: (0, -0.100, 0.050, 0.050, 0.100, 'cyl', 'soup_can'),
    11: (0, +0.100, 0.050, 0.060, 0.150, 'box', 'cereal_box'),
    12: (2, 0.000, 0.066, 0.070, 0.080, 'box', 'tea_box'),      # 66 mm wide: proves the drop points / bin fit (rev B)
    13: (1, -0.100, 0.050, 0.050, 0.100, 'cyl', 'juice_can'),
    14: (3, 0.000, 0.050, 0.060, 0.090, 'box', 'snack_box_deep'),
}
GRASP_H = 0.030             # grasp point height above the board (finger pads 18..42 mm above the board)
ITEM_MU = 0.4               # item / board friction (cardboard / can on painted wood); finger pads 1.5
PARK_STANDOFF = 0.42        # base centreline -> shelf face (where the robot should END UP; arm decision 405 +- 15)
# Commanded park standoff in shelves_e2e.yaml. NOTE (rev3 twin): Nav2 (global inflation 0.55 m, xy_goal_tolerance 0.10)
# stops the base ~75-80 mm WIDE of this pose (nominal run: y -0.502 for -0.58). Commanding it closer (0.35) makes the
# goal footprint lethal and every NavigateToPose aborts (status 6), so the reach budget has to absorb it (see e2e.md).
PARK_CMD_STANDOFF = 0.42
TCP_X = -0.110
PARK_SHORT = -0.010         # TCP this far short of the bay centre (negative = past it)
# rev3: the 64 mm wide 500 mm spine (x -0.126..-0.062 in base_footprint) runs right under the head camera, and its tip
# sits between the camera and a LOW shelf tag whenever that tag is within ~+-0.06 m of the arm line (rev3 nominal run
# with the tag at the bay centre: no detection at pan 0, a corrupted quad 32 / 90 mm off at pan +-0.35, the item
# skipped). Venue rule used here: each shelf tag hangs TAG_SIDE_X ahead (+x, the robot's driving direction at the
# shelf) of the bay centre: with the park pose below it is at base x ~+0.10 at the first LOOK, and still >= +0.04
# after the base nudge has put the TCP on an item (items at the bay centre +-0.10), i.e. clear of the spine shadow
# (x ~ -0.13..-0.05 with the tag's half width). 0.15 was not enough: the re-LOOK after the nudge lost the low tag.
# HIGH tags are not shadowed (the line of sight passes above the spine at travel height) but must stay inside the
# narrow horizontal field of view of the PORTRAIT C270 (34.7 deg -> +-0.21 m at 0.7 m): at +0.22 the high tag was seen
# only at pan 0.35 and the item was skipped (tag_off_centre). Per board: low +0.22, high +0.05.
# The slot offsets in targets_e2e.yaml include it.
TAG_SIDE_X = (0.220, 0.050)      # per board (low, high)


def tag_side(tag_id):
    return TAG_SIDE_X[SHELF_TAGS[tag_id][1]]
APPROACH = 0.60
WALLS = (('wall_w', (-3.5, 0.5), (0.05, 2.55)), ('wall_e', (5.0, 0.5), (0.05, 2.55)),
         ('wall_s', (0.75, -2.0), (4.30, 0.05)), ('wall_n', (0.75, 3.0), (4.30, 0.05)),
         ('pillar', (1.0, 2.0), (0.15, 0.15)), ('crate', (-2.2, 2.2), (0.30, 0.20)),
         ('bin', (4.2, -1.2), (0.25, 0.25)))
PERSON_PARK = (-3.0, 2.6)   # out of the way (corner) unless a scenario moves the person


def bay_x(unit):
    a, b = UNITS[unit]
    return 0.5 * (a + b)


def tag_centre(tag_id):
    unit, board = SHELF_TAGS[tag_id]
    return (bay_x(unit) + TAG_SIDE_X[board], FACE_Y + 0.002, BOARDS[board] - TAG_DROP)


def slot_offset(slot):
    """Grasp point of the slot from its shelf tag, [right, up, out] (tag convention). The grasp height is GRASP_H above
    the board, NOT the item centre: a finger that touches an off-centre item first pushes it sideways, and at mid-height
    a can tips over before it slides (tip force W*r/h < slide force mu*W for h > r/mu). Grip low."""
    ref, right, w, d, h, kind, name = SLOTS[slot]
    return [right + tag_side(ref), TAG_DROP + min(GRASP_H, h / 2), -(SETBACKS.get(slot, SETBACK) + d / 2)]


def item_pos(slot):
    """World position of the item centre. Facing the shelf (looking -y): right = -x, up = +z, out = +y."""
    ref, right, w, d, h, kind, name = SLOTS[slot]
    tx, ty, tz = tag_centre(ref)
    return (tx - tag_side(ref) - right, FACE_Y - (SETBACKS.get(slot, SETBACK) + d / 2), tz + TAG_DROP + h / 2)


def shelf_of(slot):
    return SHELF_TAGS[SLOTS[slot][0]][0]


def park_pose(unit):
    return (bay_x(unit) - PARK_SHORT - TCP_X, FACE_Y + PARK_CMD_STANDOFF, 0.0)


def _tag_bits(tag_id):
    import cv2
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    gen = cv2.aruco.generateImageMarker if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker
    return (gen(d, tag_id, 8) > 127).astype(int)          # 8x8 incl. the black border, 1 = white


def _tag_xml(tag_id, cx, cy, cz, yaw=0.0):
    """White 10-cell card + black cells (row runs merged), facing +y. Image row 0 = top (+z), image column 0 = the
    viewer's left facing the shelf = +x. yaw (rad, about +z through the tag centre) = tag not square to the shelf
    (Monte Carlo placement error)."""
    cell = TAG_EDGE / 8
    bits = _tag_bits(tag_id)
    cyaw, syaw = math.cos(yaw), math.sin(yaw)

    def P(dx, dy, dz):          # tag-local offset -> world, rotated by yaw about the tag centre
        return cx + cyaw * dx - syaw * dy, cy + syaw * dx + cyaw * dy, cz + dz
    eul = ' euler="0 0 %.5f"' % yaw if yaw else ''
    out = ['<geom name="tag%d_card" type="box" pos="%.4f %.4f %.4f" size="%.4f 0.001 %.4f" rgba="1 1 1 1" '
           'contype="0" conaffinity="0"%s/>' % ((tag_id,) + P(0, 0, 0) + (5 * cell, 5 * cell, eul))]
    k = 0
    for r in range(8):
        c = 0
        while c < 8:
            if bits[r, c]:
                c += 1
                continue
            c2 = c
            while c2 < 8 and not bits[r, c2]:
                c2 += 1
            n = c2 - c
            p = P((4.0 - (c + n / 2.0)) * cell, 0.0012, (4.0 - (r + 0.5)) * cell)   # column -> -x, row -> -z
            out.append('<geom name="tag%d_b%d" type="box" pos="%.4f %.4f %.4f" size="%.4f 0.0004 %.4f" '
                       'rgba="0.02 0.02 0.02 1" contype="0" conaffinity="0"%s/>'
                       % ((tag_id, k) + p + (n * cell / 2, cell / 2, eul)))
            k += 1
            c = c2
    return out


def world_fragment(pert=None):
    """pert (Monte Carlo, from e2e_run.py): {'tags': {id: [dx, dz, dyaw]}, 'items': {slot: [dx, dy, dyaw]},
    'mass': {slot: kg}, 'item_mu': mu}. The generated targets / shelves yaml stay NOMINAL (that is the error)."""
    pert = pert or {}
    tp = {int(k): v for k, v in pert.get('tags', {}).items()}
    ip = {int(k): v for k, v in pert.get('items', {}).items()}
    mass = {int(k): v for k, v in pert.get('mass', {}).items()}
    mu = pert.get('item_mu', ITEM_MU)
    g = []
    wood = 'rgba="0.62 0.47 0.32 1" friction="%.2f 0.01 0.001"' % mu
    for name, (x, y), (sx, sy) in WALLS:
        g.append('<geom name="%s" type="box" pos="%.3f %.3f 0.5" size="%.3f %.3f 0.5" rgba="0.78 0.78 0.75 1"/>'
                 % (name, x, y, sx, sy))
    yc = FACE_Y - DEPTH / 2
    for u, (a, b) in UNITS.items():
        xc, hx = 0.5 * (a + b), 0.5 * (b - a)
        for i, top in enumerate(BOARDS):
            g.append('<geom name="sh%s_board%d" type="box" pos="%.3f %.3f %.4f" size="%.3f %.3f %.4f" %s/>'
                     % (u, i, xc, yc, top - BOARD_T / 2, hx, DEPTH / 2, BOARD_T / 2, wood))
        g.append('<geom name="sh%s_top" type="box" pos="%.3f %.3f %.4f" size="%.3f %.3f %.4f" %s/>'
                 % (u, xc, yc, SHELF_H - BOARD_T / 2, hx, DEPTH / 2, BOARD_T / 2, wood))
        g.append('<geom name="sh%s_skirt" type="box" pos="%.3f %.4f %.3f" size="%.3f 0.005 %.3f" rgba="0.85 0.85 0.8 1"/>'
                 % (u, xc, FACE_Y - 0.005, SKIRT_TOP / 2, hx, SKIRT_TOP / 2))
        for s, x in (('l', a), ('r', b)):
            g.append('<geom name="sh%s_side%s" type="box" pos="%.4f %.3f %.3f" size="0.009 %.3f %.3f" %s/>'
                     % (u, s, x, yc, SHELF_H / 2, DEPTH / 2, SHELF_H / 2, wood))
        g.append('<geom name="sh%s_back" type="box" pos="%.3f %.4f %.3f" size="%.3f 0.005 %.3f" %s/>'
                 % (u, xc, FACE_Y - DEPTH + 0.005, SHELF_H / 2, hx, SHELF_H / 2, wood))
    for tid in SHELF_TAGS:
        x, y, z = tag_centre(tid)
        dx, dz, dyaw = tp.get(tid, (0.0, 0.0, 0.0))
        g += _tag_xml(tid, x + dx, y, z + dz, dyaw)
    colors = ('0.85 0.25 0.2 1', '0.95 0.75 0.2 1', '0.3 0.7 0.35 1', '0.2 0.55 0.85 1', '0.7 0.35 0.8 1')
    bodies = []
    for i, (slot, (ref, right, w, d, h, kind, name)) in enumerate(sorted(SLOTS.items())):
        x, y, z = item_pos(slot)
        dx, dy, dyaw = ip.get(slot, (0.0, 0.0, 0.0))
        x, y = x + dx, y + dy
        if kind == 'cyl':
            geom = 'type="cylinder" size="%.4f %.4f"' % (w / 2, h / 2)
        else:
            geom = 'type="box" size="%.4f %.4f %.4f"' % (w / 2, d / 2, h / 2)
        bodies.append('<body name="item%d" pos="%.4f %.4f %.4f" euler="0 0 %.4f"><freejoint name="item%d_free"/>'
                      '<geom name="item%d_geom" %s mass="%.3f" rgba="%s" friction="%.2f 0.01 0.001"/></body>'
                      % (slot, x, y, z + 0.001, dyaw, slot, slot, geom, mass.get(slot, 0.15),
                         colors[i % len(colors)], mu))
    px, py = PERSON_PARK
    person = f"""
    <body name="person" mocap="true" pos="{px} {py} 0">
      <geom name="person_torso" type="capsule" group="2" fromto="0 0 0.35 0 0 1.35" size="0.18"
            rgba="0.85 0.65 0.55 1" contype="1" conaffinity="1"/>
      <geom name="person_head" type="sphere" group="2" pos="0 0 1.62" size="0.11" rgba="0.85 0.65 0.55 1"/>
      <geom name="person_leg_l" type="capsule" group="2" fromto="0 0.09 0 0 0.09 0.4" size="0.07" rgba="0.2 0.2 0.4 1"/>
      <geom name="person_leg_r" type="capsule" group="2" fromto="0 -0.09 0 0 -0.09 0.4" size="0.07" rgba="0.2 0.2 0.4 1"/>
    </body>"""
    return '\n    '.join(g) + '\n    ' + '\n    '.join(bodies) + person


def targets_yaml():
    lines = ['# GENERATED by sim/e2e/e2e_world.py (store_e2e). Same rules as autocart_perception/config/targets.yaml.',
             'default_size: %.3f' % TAG_EDGE, 'targets:']
    names = {0: 'shelf_a_low', 1: 'shelf_a_high', 2: 'shelf_b_low', 3: 'shelf_b_high'}
    for tid in SHELF_TAGS:
        lines.append('  - {id: %d, name: %s, kind: shelf, size: %.3f}' % (tid, names[tid], TAG_EDGE))
    for slot in sorted(SLOTS):
        o = slot_offset(slot)
        lines.append('  - {id: %d, name: %s, kind: slot, ref: %d, offset: [%.3f, %.3f, %.3f]}'
                     % (slot, SLOTS[slot][6], SLOTS[slot][0], o[0], o[1], o[2]))
    return '\n'.join(lines) + '\n'


def shelves_yaml():
    lines = ['# GENERATED by sim/e2e/e2e_world.py (store_e2e) - autocart_mission shelf map, map frame = sim world',
             'home: {x: 0.0, y: 0.0, yaw: 0.0}', 'shelves:']
    for u in UNITS:
        x, y, yaw = park_pose(u)
        lines.append('  %s: {x: %.3f, y: %.3f, yaw: %.3f, approach_dist: %.2f, look_pans: [0.0, 0.35, -0.35]}'
                     % (u, x, y, yaw, APPROACH))
    return '\n'.join(lines) + '\n'


def meta():
    return {'slots': {s: dict(shelf=shelf_of(s), ref=SLOTS[s][0], name=SLOTS[s][6], width=SLOTS[s][2],
                              pos=item_pos(s)) for s in SLOTS},
            'tags': {t: tag_centre(t) for t in SHELF_TAGS},
            'park': {u: park_pose(u) for u in UNITS}}


if __name__ == '__main__':
    import json
    print(json.dumps(meta(), indent=1))
    print(targets_yaml())
    print(shelves_yaml())
