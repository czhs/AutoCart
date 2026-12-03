"""Orders, items, shelf map and per-item results. Pure Python (no ROS)."""
import itertools
import math
from dataclasses import asdict, dataclass, field

from .geometry import Pose2D

MAX_ITEMS = 20


class OrderError(ValueError):
    pass


@dataclass
class Shelf:
    shelf_id: str
    pose: Pose2D                       # nav goal (map frame): robot parked with its right side (arm) facing the shelf
    look_pans: tuple = (0.0, 0.35, -0.35)   # head pan angles tried in turn when looking for a tag (rad)
    approach_dist: float = 0.6         # approach waypoint this far BEHIND the park pose on the same line (0 = none)
    lip_tags: tuple = ()               # two shelf-lip tag ids of this bay -> yaw check (empty = no yaw check)
    slots: dict = field(default_factory=dict)   # tag_id -> {grasp_offset, width, tight} defaults for orders
    board_tops: tuple = (0.35, 0.85)   # measured board top heights (m above the floor; SO-100 lift = board top - 0.05)

    def approach_pose(self):
        p = self.pose
        return Pose2D(p.x - self.approach_dist * math.cos(p.yaw), p.y - self.approach_dist * math.sin(p.yaw), p.yaw,
                      p.frame)


@dataclass
class Item:
    shelf_id: str
    tag_id: int
    name: str = ''
    width: float = None                # m across the fingers; None = unknown (grip check uses the gap only)
    grasp_offset: tuple = (0.0, 0.0, 0.0)  # tag -> grasp point (base axes, m)
    tight: bool = False                # close neighbours: open to width + margin instead of fully
    # stocking metadata (END_EFFECTOR so100: item rule R5, grasp height, drop line), from the shelf slot or the order
    mass: float = None                 # kg (catalogue)
    depth: float = None                # m, item centre behind the shelf front face (catalogue; measured if tag_on item)
    size: tuple = None                 # m (w along the shelf face, d front-to-back = the SO-100 jaw axis, h height)
    tag_on: str = 'lip'                # 'lip': the tag is on the board edge at the slot | 'item': on the item front face


@dataclass
class Order:
    order_id: str
    items: list


@dataclass
class ItemResult:
    index: int
    name: str
    shelf_id: str
    tag_id: int
    status: str = 'pending'            # pending | active | picked | skipped | cancelled
    reason: str = ''
    detail: str = ''
    grip_attempts: int = 0
    interruptions: int = 0             # STOP/ESTOP pauses (and HOLDs during a nudge/drive): the item restarts
    holds: int = 0                     # people HOLDs waited out in place (no restart)
    started: float = None
    finished: float = None

    def to_dict(self):
        return asdict(self)


@dataclass
class ShelfMap:
    home: Pose2D
    shelves: dict = field(default_factory=dict)

    @staticmethod
    def from_dict(d):
        """d = {'home': {x, y, yaw}, 'shelves': {id: {x, y, yaw, look_pans?}}} (config/shelves.yaml)."""
        def pose(p):
            return Pose2D(float(p['x']), float(p['y']), float(p.get('yaw', 0.0)), p.get('frame', 'map'))
        if 'home' not in d:
            raise OrderError('shelf map has no home pose')
        shelves = {}
        for sid, s in (d.get('shelves') or {}).items():
            pans = tuple(float(a) for a in s.get('look_pans', (0.0, 0.35, -0.35)))
            lip = tuple(int(t) for t in (s.get('lip_tags') or ()))
            if lip and len(lip) != 2:
                raise OrderError('shelf %s: lip_tags must be exactly two tag ids' % sid)
            slots = {int(k): dict(v or {}) for k, v in (s.get('slots') or {}).items()}
            boards = tuple(float(b) for b in (s.get('board_tops') or d.get('board_tops') or (0.35, 0.85)))
            shelves[str(sid)] = Shelf(str(sid), pose(s), pans or (0.0,), float(s.get('approach_dist', 0.6)), lip,
                                      slots, boards)
        return ShelfMap(pose(d['home']), shelves)


_ids = itertools.count(1)


def parse_order(data, shelf_map: ShelfMap, order_id=None):
    """Validate a JSON order: {"items": [{"shelf_id": "A", "tag_id": 3, "name"?: str, "width"?: m,
    "grasp_offset"?: [dx, dy, dz], "tight"?: bool}], "repeat"?: N}. Missing width / grasp_offset / tight come from the
    shelf's `slots` entry for that tag. `repeat` (bench tuning) runs the item list N times.
    Raises OrderError with a human-readable message."""
    if not isinstance(data, dict):
        raise OrderError('order must be a JSON object')
    items = data.get('items')
    if not isinstance(items, list) or not items:
        raise OrderError('order.items must be a non-empty list')
    try:
        repeat = int(data.get('repeat', 1))
    except (TypeError, ValueError):
        raise OrderError('repeat must be an integer')
    if repeat < 1 or len(items) * repeat > MAX_ITEMS:
        raise OrderError('at most %d items per order (items x repeat)' % MAX_ITEMS)
    items = items * repeat
    out = []
    for i, it in enumerate(items):
        if not isinstance(it, dict):
            raise OrderError('item %d must be an object' % i)
        sid = str(it.get('shelf_id', ''))
        if sid not in shelf_map.shelves:
            known = ', '.join(sorted(shelf_map.shelves))
            raise OrderError('item %d: unknown shelf_id %r (known: %s)' % (i, sid, known))
        try:
            tag = int(it.get('tag_id'))
        except (TypeError, ValueError):
            raise OrderError('item %d: tag_id must be an integer' % i)
        if tag < 0 or tag > 586:              # tag36h11 has 587 codes
            raise OrderError('item %d: tag_id %d out of tag36h11 range' % (i, tag))
        slot = shelf_map.shelves[sid].slots.get(tag, {})
        width = it.get('width', slot.get('width'))
        if width is not None:
            try:
                width = float(width)
            except (TypeError, ValueError):
                raise OrderError('item %d: width must be a number (m)' % i)
            if not (0.0 < width < 0.5) or not math.isfinite(width):
                raise OrderError('item %d: width %.3f m is not plausible' % (i, width))
        off = it.get('grasp_offset', slot.get('grasp_offset', (0.0, 0.0, 0.0)))
        try:
            off = tuple(float(v) for v in off)
        except (TypeError, ValueError):
            raise OrderError('item %d: grasp_offset must be 3 numbers' % i)
        if len(off) != 3 or any(abs(v) > 0.3 for v in off):
            raise OrderError('item %d: grasp_offset must be 3 numbers within +-0.3 m' % i)
        name = str(it.get('name') or 'tag%d@%s' % (tag, sid))[:64]
        meta = {}
        for key in ('mass', 'depth'):
            v = it.get(key, slot.get(key))
            if v is not None:
                try:
                    v = float(v)
                except (TypeError, ValueError):
                    raise OrderError('item %d: %s must be a number' % (i, key))
                if not math.isfinite(v) or not (0.0 <= v < 2.0):
                    raise OrderError('item %d: %s %.3f is not plausible' % (i, key, v))
            meta[key] = v
        size = it.get('size', slot.get('size'))
        if size is not None:
            try:
                size = tuple(float(v) for v in size)
            except (TypeError, ValueError):
                raise OrderError('item %d: size must be [w, d, h] in m' % i)
            if len(size) != 3 or any(not (0.0 < v < 0.5) for v in size):
                raise OrderError('item %d: size must be [w, d, h] in m, each 0..0.5' % i)
        tag_on = str(it.get('tag_on', slot.get('tag_on', 'lip')))
        if tag_on not in ('lip', 'item'):
            raise OrderError('item %d: tag_on must be lip or item' % i)
        out.append(Item(sid, tag, name, width, off, bool(it.get('tight', slot.get('tight', False))),
                        meta['mass'], meta['depth'], size, tag_on))
    return Order(order_id or 'order-%d' % next(_ids), out)
