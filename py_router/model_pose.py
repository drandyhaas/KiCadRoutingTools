"""The pose of a 3D model that stands in for the file a board names.

A footprint's `(model ...)` block carries the offset, scale and rotation of
the very file it names, in that file's own axes. Another file, even one of
the same name, has axes of its own: a chip whose file was drawn standing on
its side is rotated upright by its block, and KiCad's file of that name,
drawn upright, is tipped over by the same block (one stand-in in nine over
477 boards, and one in three 0.2 mm off the board, before this module).

So a stand-in's pose is read off the part instead, in this order:

1. `library_pose`: the pose the KiCad library's own footprint gives the file,
   with that footprint laid over the board's part pad by pad, by pad number
   (so pin 1 falls on pin 1), else by where the pads are.
2. `fitted_pose`: the model's own surface tried in each of its six ways up and
   four turns, standing on the board, for the one whose legs come down on the
   pads (or go through their holes) and whose body fills the drawn outline.
   The library draws all its files standing up, so one of those is only turned.

`misfit` says what is wrong with a pose: `model_export.stage_models` draws a
stand-in that fits no way as a box, and the film reports a model of the
board's own that does not stand on its pads, which stays as the board has it.

Frame: a footprint's own, x right, y UP, z out of the board from its face, mm
-- the frame a model block is written in, for a part on either side. A board
file stores a back part's pads mirrored in y, which `part_shape` undoes.
"""
import functools
import math
import os
import re
from typing import NamedTuple, Optional

_NUM = r'\s+(-?[\d.]+(?:[eE][-+]?\d+)?)'
_XYZ = r'\(%s\s*\(xyz' + 3 * _NUM
INCH_MM = 25.4

#: a pad is reached by copper or plastic this near the board's face
_NEAR_MM = 0.25
#: and a model touches the board where it is within this of the face
_TOUCH_MM = 0.08
#: a leg goes through a hole when it reaches this far below the face
_THROUGH_MM = 0.2
#: a model stands on the board within this much
SEAT_MM = 0.3
#: another way up than the file's own is taken only when it fits better by this
#: much, of 2.5: a chip fits as well upside down, and most files are drawn upright
_BETTER = 0.2
#: and another turn by this much: many parts fit as well half a turn round
_TURN_BETTER = 0.02
#: the share of a body's points that may be lower than the body stands: a peg
_STRAY = 0.02
#: the most points a model is measured by
_POINTS = 30000
#: how far a stand-in's body may reach past the pads and the drawn outline,
#: as a share of the body's plan area
_PAST = 0.5
#: the room round the pads of a part with no drawn outline
_ROUND_MM = 2.0


class Pose(NamedTuple):
    """A model block's numbers: offset mm, scale, rotate degrees."""
    offset: tuple
    scale: tuple
    rotate: tuple

    def sexpr(self, path):
        def xyz(name, v):
            return f'({name} (xyz {" ".join(f"{round(float(c), 4) + 0.0:g}" for c in v)}))'
        return (f'(model "{path}" {xyz("offset", self.offset)} {xyz("scale", self.scale)} '
                f'{xyz("rotate", self.rotate)})')


class Shape(NamedTuple):
    """What a part's model has to stand on. `pads`: (number, x, y, width,
    height, through), a through pad's size its hole's; `holes`: every drilled
    hole (x, y, width, height); `box`: the drawn body (x0, y0, x1, y1)."""
    pads: tuple
    holes: tuple
    box: Optional[tuple]


def _blocks(text, token):
    from kicad_parser import _block_end
    for m in re.finditer(r'\(%s[\s"]' % token, text):
        yield text[m.start():_block_end(text, m.start())]


def read_pose(block):
    """The `Pose` of a model block. KiCad 4 and 5 wrote the offset as `at`,
    in inches."""
    def xyz(name):
        m = re.search(_XYZ % name, block)
        return tuple(float(v) for v in m.groups()) if m else None
    at = xyz('at')
    return Pose(xyz('offset') or (tuple(v * INCH_MM for v in at) if at else (0., 0., 0.)),
                xyz('scale') or (1., 1., 1.), xyz('rotate') or (0., 0., 0.))


def _drawn(text, layer, flip):
    """The points of the lines, arcs, circles and polygons on `layer`."""
    pts = []
    for tok in ('fp_line', 'fp_rect', 'fp_poly', 'fp_arc', 'fp_circle'):
        for b in _blocks(text, tok):
            if not re.search(r'\(layer\s+"?[FB]\.%s"?\)' % layer, b):
                continue
            ps = [(float(x), float(y) * flip)
                  for x, y in re.findall(r'\((?:start|mid|end|center|xy)' + 2 * _NUM, b)]
            if tok == 'fp_circle' and len(ps) == 2:
                (cx, cy), r = ps[0], math.dist(*ps)
                ps = [(cx - r, cy - r), (cx + r, cy + r)]
            pts += ps
    return pts


def part_shape(fp_text):
    """The `Shape` of a footprint block, of a board or of a library file."""
    from kicad_parser import footprint_at_match
    back = re.search(r'\(layer\s+"?B\.Cu"?\)', fp_text.split('(pad', 1)[0])
    flip = 1. if back else -1.          # a file's y runs down, a back part's is mirrored
    at = footprint_at_match(fp_text)
    turn = float(at.group(3)) if at and at.group(3) else 0.
    pads, holes = [], []
    for b in _blocks(fp_text, 'pad'):
        head = re.match(r'\(pad\s+("(?:[^"\\]|\\.)*"|[^\s()"]+)\s+(\w+)', b)
        pos = re.search(r'\(at' + 2 * _NUM + r'(?:%s)?' % _NUM, b)
        size = re.search(r'\(size' + 2 * _NUM, b)
        if not (head and pos and size):
            continue
        x, y = float(pos[1]), float(pos[2]) * flip
        w, h = float(size[1]), float(size[2])
        d = re.search(r'\(drill\s+(oval\s+)?([\d.]+)(?:\s+([\d.]+))?', b)
        dw = float(d[2]) if d else 0.
        dh = float(d[3]) if d and d[3] else dw
        if round((float(pos[3] or 0.) - turn) / 90.) % 2:
            w, h, dw, dh = h, w, dh, dw
        if dw:
            holes.append((x, y, dw, dh))
        if head[2] != 'np_thru_hole' and re.search(r'\(layers[^)]*\.Cu', b):
            pads.append((head[1].strip('"'), x, y, dw or w, dh or h, bool(dw)))
    pts = next((p for p in (_drawn(fp_text, lay, flip) for lay in ('Fab', 'CrtYd', 'SilkS'))
                if len(p) > 1), [])
    box = None
    if pts:
        xs, ys = zip(*pts)
        box = (min(xs), min(ys), max(xs), max(ys))
    return Shape(tuple(pads), tuple(holes), box)


def _turn(deg):
    """The matrix of a turn about z by a multiple of 90 degrees, exactly."""
    import numpy as np
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][round(deg / 90.) % 4]
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def rotation(rotate):
    """The matrix of a model block's `rotate`: KiCad turns the model by -x,
    then -y, then -z, each about the footprint's own axis."""
    import numpy as np
    (cx, sx), (cy, sy), (cz, sz) = ((math.cos(math.radians(-v)), math.sin(math.radians(-v)))
                                    for v in rotate)
    return (np.array([[cz, -sz, 0.], [sz, cz, 0.], [0., 0., 1.]])
            @ np.array([[cy, 0., sy], [0., 1., 0.], [-sy, 0., cy]])
            @ np.array([[1., 0., 0.], [0., cx, -sx], [0., sx, cx]]))


def angles(m):
    """The `rotate` whose `rotation` is the matrix `m`."""
    if abs(m[2][0]) < 1. - 1e-9:
        x, y, z = (math.atan2(m[2][1], m[2][2]), math.asin(-m[2][0]),
                   math.atan2(m[1][0], m[0][0]))
    else:                               # x and z turn about one axis: all of it in z
        x, y, z = 0., math.copysign(math.pi / 2, -m[2][0]), math.atan2(-m[0][1], m[1][1])
    return tuple(round(-math.degrees(v), 4) + 0. for v in (x, y, z))


# ------------------------------------------------------- the library's own pose
@functools.lru_cache(maxsize=None)
def _library_footprints(path, first_only):
    """[(Shape, Pose)] of the library footprints that place the model file at
    `path`, the one of the model's own name first."""
    folder, name = os.path.split(path)
    stem = os.path.splitext(name)[0].lower()
    nick = os.path.splitext(os.path.basename(folder))[0]
    # a library's models and footprints stand side by side in KiCad's install
    root = os.path.join(os.path.dirname(os.path.dirname(folder)), 'footprints', nick + '.pretty')
    if not os.path.isdir(root):
        return ()
    files = sorted(os.listdir(root), key=lambda f: (os.path.splitext(f)[0].lower() != stem, f))
    out = []
    for f in files[:1] if first_only else files:
        if not f.endswith('.kicad_mod'):
            continue
        with open(os.path.join(root, f), encoding='utf-8') as fh:
            text = fh.read()
        if stem not in text.lower():
            continue
        for b in _blocks(text, 'model'):
            m = re.match(r'\(model\s+"([^"]+)"', b)
            if m and os.path.splitext(os.path.basename(m[1]))[0].lower() == stem:
                out.append((part_shape(text), read_pose(b)))
                break
    return tuple(out)


def _spacing(pads):
    """Half the smallest distance between two of `pads`, 1 mm for one alone."""
    import numpy as np
    p = np.unique(np.round([q[1:3] for q in pads], 3), axis=0)
    if len(p) < 2:
        return 1.
    d = np.hypot(*(p[:, None] - p[None]).transpose(2, 0, 1))
    return float(d[d > 0].min()) / 2


def _lay_over(lib, part):
    """`(turn, (dx, dy), miss)` that lays the library footprint's pads over
    the part's, `miss` the mean distance left between them; None when they
    are not the same pads: a header for holes is not the surface one of its
    pitch."""
    import numpy as np

    def centres(shape):
        """{(number, through its hole or on the surface): centre}; a surface
        pad's thermal vias are the pad's."""
        by = {}
        for p in shape.pads:
            by.setdefault(p[0], []).append(p)
        return {(k, all(p[5] for p in v)): np.mean([p[1:3] for p in v], 0) for k, v in by.items() if k}
    if not (lib.pads and part.pads):
        return None
    limit, best = _spacing(part.pads), None
    a, b = centres(lib), centres(part)
    keys = [k for k in a if k in b]
    if len(keys) > 1 and len(keys) >= 0.6 * max(len(a), len(b)):
        A, B = np.array([a[k] for k in keys]), np.array([b[k] for k in keys])
        for t in (0, 90, 180, 270):
            At = A @ _turn(t)[:2, :2].T
            s = np.median(B - At, 0)
            miss = float(np.mean(np.hypot(*(B - At - s).T)))
            if best is None or miss < best[2] - 1e-6:
                best = (t, tuple(s), miss)
        if best[2] < limit:
            return best
    # numbered another way: where the pads are, each on one of the other's
    if all(p[5] for p in lib.pads) != all(p[5] for p in part.pads):
        return None
    A, B = (np.array([p[1:3] for p in s.pads]) for s in (lib, part))
    best = None
    for t in (0, 90, 180, 270):
        At = A @ _turn(t)[:2, :2].T
        s = (B.min(0) + B.max(0) - At.min(0) - At.max(0)) / 2
        d = np.hypot(*(At[:, None] + s - B[None]).transpose(2, 0, 1))
        miss = float(max(d.min(0).max(), d.min(1).max()))
        if best is None or miss < best[2] - 0.05:
            best = (t, tuple(s), miss)
    return best if best[2] < limit else None


def library_pose(path, shape):
    """The `Pose` the KiCad library gives its model file at `path`, carried
    over to the part `shape`; None when no footprint of the library that uses
    the file has the part's pads."""
    import numpy as np
    for first_only in (True, False):    # the namesake answers for nearly every model
        best = None
        for lib, pose in _library_footprints(path, first_only):
            laid = _lay_over(lib, shape)
            if laid and (best is None or laid[2] < best[0][2] - 1e-6):
                best = (laid, pose)
        if best:
            (t, (dx, dy), _miss), pose = best
            m = _turn(t)
            return Pose(tuple(m @ np.array(pose.offset) + (dx, dy, 0.)), pose.scale,
                        angles(m @ rotation(pose.rotate)))
    return None


# --------------------------------------------------------- the pose that fits
def sample(tris):
    """Points over a model's surface ((n, 3, 3) triangles, mm), close enough
    to show a leg, one to a cell."""
    import numpy as np
    t = np.asarray(tris, float).reshape(-1, 3, 3)
    size = float(np.linalg.norm(t.reshape(-1, 3).max(0) - t.reshape(-1, 3).min(0)))
    step = max(0.15, size / 200.)
    pts = [t.reshape(-1, 3)]
    while len(t):
        pts.append(t.mean(1))
        e = np.stack([np.linalg.norm(t[:, (i + 1) % 3] - t[:, i], axis=1) for i in range(3)], 1)
        t = t[e.max(1) > step]
        if not len(t):
            break
        k = e[e.max(1) > step].argmax(1)            # halve the longest edge
        n = np.arange(len(t))
        a, b, c = t[n, k], t[n, (k + 1) % 3], t[n, (k + 2) % 3]
        mid = (a + b) / 2
        pts.append(mid)
        t = np.concatenate([np.stack([a, mid, c], 1), np.stack([mid, b, c], 1)])
    p = np.concatenate(pts)
    cell = step / 2
    while True:
        k = np.round(p / cell).astype(np.int64)
        k -= k.min(0)
        _u, first = np.unique(k @ (1, 1 << 20, 1 << 40), return_index=True)
        p = p[np.sort(first)]
        if len(p) <= _POINTS:
            return p
        cell *= 1.4


class _Plan:
    """A part's pads and holes as cells of the board's plane, to ask at once
    which pad and which hole each of many points lies over."""

    def __init__(self, shape):
        import numpy as np
        self.shape = shape
        rects = [p[1:5] for p in shape.pads] + list(shape.holes)
        r = np.array(rects, float).reshape(-1, 4)
        lo, hi = (r[:, :2] - r[:, 2:] / 2).min(0) - 1, (r[:, :2] + r[:, 2:] / 2).max(0) + 1
        self.cell = max(0.05, float((hi - lo).max()) / 2000.)
        self.lo = lo
        n = np.ceil((hi - lo) / self.cell).astype(int) + 1
        self.pad, self.hole = np.full(n, -1), np.zeros(n, bool)

        def cells(x, y, w, h):
            i, j = (((np.array([x, y]) + s * np.array([w, h]) / 2 - lo) / self.cell) for s in (-1, 1))
            return slice(int(i[0]), int(j[0]) + 1), slice(int(i[1]), int(j[1]) + 1)
        for k, p in enumerate(shape.pads):
            self.pad[cells(*p[1:5])] = k
        for h in shape.holes:
            self.hole[cells(*h)] = True
        self.through = np.array([p[5] for p in shape.pads], bool)
        # pads of one number are one pin: a footprint for two bodies has both
        pins = {}
        self.pin = np.array([pins.setdefault(p[0] or k, len(pins)) for k, p in enumerate(shape.pads)], int)
        pb = np.array([p[1:5] for p in shape.pads], float).reshape(-1, 4)
        self.pads_box = (tuple((pb[:, :2] - pb[:, 2:] / 2).min(0)) + tuple((pb[:, :2] + pb[:, 2:] / 2).max(0))
                         if len(pb) else None)
        self.box = shape.box or self.pads_box

    def at(self, grid, q, other):
        import numpy as np
        ij = np.floor((q[:, :2] - self.lo) / self.cell).astype(int)
        ok = ((ij >= 0) & (ij < grid.shape)).all(1)
        out = np.full(len(q), other)
        out[ok] = grid[ij[ok, 0], ij[ok, 1]]
        return out

    def seat(self, q):
        """How far `q` stands above the face. The feet on its surface pads
        say it; a part with none stands on its body, its legs and pegs left
        out: the height only `_STRAY` of its points outside the holes are
        under."""
        import numpy as np
        k = self.at(self.pad, q, -1)
        feet = q[(k >= 0) & ~self.through[k], 2] if len(self.through) else q[:0, 2]
        if len(feet):
            return float(feet.min())
        z = np.sort(q[~self.at(self.hole, q, False), 2])
        z = z if len(z) else np.sort(q[:, 2])
        return float(z[int(_STRAY * len(z))])

    def sunk(self, q):
        """The share of the model that is in the board between its pads."""
        b = self.pads_box
        if not b:
            return 0.
        return float(((q[:, 2] < -SEAT_MM) & (q[:, 0] > b[0]) & (q[:, 0] < b[2]) & (q[:, 1] > b[1])
                      & (q[:, 1] < b[3]) & ~self.at(self.hole, q, False)).mean())

    def served(self, q):
        """The share of the part's pins with a pad the model comes down on, or
        a hole it goes through."""
        import numpy as np
        if not len(self.through):
            return 0.
        low = q[q[:, 2] < _NEAR_MM]
        k = self.at(self.pad, low, -1)
        leg = low[:, 2] < -_THROUGH_MM
        on = np.zeros(int(self.pin.max()) + 1, bool)
        on[self.pin[k[(k >= 0) & (leg | ~self.through[k])]]] = True
        return float(on.mean())

    def landed(self, q):
        """The share of what touches the board that is on a pad or in a hole."""
        low = q[q[:, 2] < _TOUCH_MM]
        if not len(low):
            return 0.
        return float(((self.at(self.pad, low, -1) >= 0) | self.at(self.hole, low, False)).mean())

    def fit(self, q):
        """How well a model at `q` stands on the part: at most 2.5."""
        return self.served(q) + self.filled(q) + self.landed(q) / 2 - 10 * self.sunk(q)

    def filled(self, q):
        """How well the body's plan box and the drawn one agree: their common
        area over the area of both."""
        b, d = _box(q), self.box
        both = max(0., min(b[2], d[2]) - max(b[0], d[0])) * max(0., min(b[3], d[3]) - max(b[1], d[1]))
        area = _area(b) + _area(d) - both
        return both / area if area > 0 else 0.


def _box(q):
    return tuple(float(v) for v in (*q[:, :2].min(0), *q[:, :2].max(0)))


def _area(b):
    return max(0., b[2] - b[0]) * max(0., b[3] - b[1])


def _ways_up():
    """The six ways up, as drawn first."""
    import numpy as np
    yield np.eye(3)
    for r in ((90., 0., 0.), (-90., 0., 0.), (180., 0., 0.), (0., 90., 0.), (0., -90., 0.)):
        yield np.round(rotation(r))


def fitted_pose(points, shape, upright=False):
    """The `Pose` at which a model of its own axes (`points`, `sample`d off
    its surface) stands on the part `shape`; None for a part with neither a
    pad nor a hole. `upright`: the file is known to be drawn standing up."""
    import numpy as np
    if not (shape.pads or shape.holes):
        return None
    plan, best = _Plan(shape), None

    def mid(b):
        return np.array([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2])
    for up in [np.eye(3)] if upright else _ways_up():
        way = None
        for t in (0, 90, 180, 270):
            m = _turn(t) @ up
            q = points @ m.T
            shifts = [np.zeros(2), mid(plan.box) - mid(_box(q))]
            if plan.pads_box:
                feet = q[q[:, 2] < q[:, 2].min() + _NEAR_MM]
                shifts += [mid(plan.pads_box) - mid(_box(feet)), mid(plan.pads_box) - mid(_box(q))]
            turn = None
            for s in shifts:
                p = q + (*s, 0.)
                z = plan.seat(p)
                p[:, 2] -= z
                fit = plan.fit(p)
                if turn is None or fit > turn[0] + 1e-6:
                    turn = (fit, m, (*s, -z))
            if way is None or turn[0] > way[0] + _TURN_BETTER:
                way = turn
        if best is None or way[0] > best[0] + _BETTER:
            best = way
    _fit, m, off = best
    return Pose(tuple(float(v) for v in off), (1., 1., 1.), angles(m))


def placed(points, pose):
    """A model's points where `pose` puts them, in the footprint's frame."""
    import numpy as np
    return (points * np.array(pose.scale)) @ rotation(pose.rotate).T + np.array(pose.offset)


def misfit(q, shape):
    """What is wrong with a model standing at `q` (its points in the
    footprint's frame) on the part `shape`: '' when nothing is."""
    if not shape.pads:
        return ''
    plan = _Plan(shape)
    z = plan.seat(q)
    if z < -SEAT_MM or (z > SEAT_MM and not plan.through.any()):     # legs may hold a body up
        return f'{abs(z):.1f} mm {"above" if z > 0 else "into"} the board'
    b, p, d = _box(q), plan.pads_box, plan.box
    if not shape.box:                       # nothing drawn: a body stands over its pads
        d = (p[0] - _ROUND_MM, p[1] - _ROUND_MM, p[2] + _ROUND_MM, p[3] + _ROUND_MM)
    room = (min(p[0], d[0]), min(p[1], d[1]), max(p[2], d[2]), max(p[3], d[3]))
    inside = (max(b[0], room[0]), max(b[1], room[1]), min(b[2], room[2]), min(b[3], room[3]))
    if _area(b) > 0 and _area(inside) < (1 - _PAST) * _area(b):
        return (f'its body, {b[2] - b[0]:.1f} x {b[3] - b[1]:.1f} mm, reaches far past the pads '
                f'and outline, {room[2] - room[0]:.1f} x {room[3] - room[1]:.1f} mm')
    if plan.served(q) < 0.5:
        return 'its legs are not on the pads'
    return ''
