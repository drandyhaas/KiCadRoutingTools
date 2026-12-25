"""end_poses.py -- THE POSES A PAIR'S END CONNECTOR MAY STAND ON, the best of them first (whole_snap, a pair's lay).

A pair's end is two legs from its two tips to a pose on the grid, where the pair router takes over in one of the eight
directions (pairs.end_legs). Some 1300 poses and headings are in reach of an end, and the search asks for the dozen best:
the shortest legs, and the pose no farther than needed off the lane's smooth line, of those whose legs stand clear. The
legs of every one were drawn and measured to find the dozen, nine tenths of a pair lay's time.

Each pose has a LEAST its legs can measure, whatever stands in their way (least_legs), read for all of them at once. Asked
in the order of that least, a pose's legs are drawn only while its least does not pass the last of the best found: the
dozen is the one a look at every pose gives, in the same order, equals too."""
import math

import numpy as np

import eight_ways
import pairs as _pairs

DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


def unit(k):
    """heading k, a unit long"""
    n = math.hypot(*DIRS[k])
    return DIRS[k][0] / n, DIRS[k][1] / n


def farthest(tips, half, setback, reach):
    """no point of legs from `tips` to a pose within `reach` of their middle lies farther from it: a knee does not (its run is no longer than `reach`), a leg's end does
    not (the pair's half pitch beside the pose, the setback before it), and a turn lies in the box of the two"""
    return math.sqrt(2) * (reach + max(math.dist(*tips) / 2, half + setback))


def least_legs(tips, e, x, y, k, half, grid, setback, reach):
    """[pose]: no two legs of pairs.end_legs' from `tips` (their escape `e`, a unit long) to the poses (x, y) at heading k are shorter together, the straight onto the pose
    counted; inf where one of the two has no way at all. A leg's every knee and both its ways from there at once, by the rules end_legs has for them, each a hair looser"""
    u = unit(k)
    m = _pairs.mid(*tips)
    side = 1.0 if e[0] * (tips[0][1] - m[1]) - e[1] * (tips[0][0] - m[0]) >= 0 else -1.0
    c45, r2, hair = math.cos(math.pi / 4) - 1e-6, math.sqrt(0.5), 1.01 * eight_ways.HAIR
    knee = np.arange(int(reach / grid) + 1) * grid
    first = np.where(knee > 0, c45, -1e-6)              # (out of a knee 45 degrees at most, off the stub itself less than a right angle)
    total = np.full(len(x), 2.0 * setback - 1e-4)       # (a line within a hair of the eight directions is drawn as it is, a hair shorter than reckoned here)
    for T, s in ((tips[0], side), (tips[1], -side)):
        dx = (x - u[0] * setback - s * u[1] * half)[:, None] - (T[0] + e[0] * knee)
        dy = (y - u[1] * setback + s * u[0] * half)[:, None] - (T[1] + e[1] * knee)
        ax, ay = np.abs(dx), np.abs(dy)
        lo, hi, sx, sy = np.minimum(ax, ay), np.maximum(ax, ay), np.copysign(1.0, dx), np.copysign(1.0, dy)
        # (of the straight run, of the diagonal one: its direction's share along the escape, along the heading)
        se, su = (np.where(ax >= ay, sx * v[0], sy * v[1]) for v in (e, u))
        de, du = ((sx * v[0] + sy * v[1]) * r2 for v in (e, u))
        ok = ((se >= first) & (du >= c45)) | ((de >= first) & (su >= c45))
        n = np.maximum(np.hypot(dx, dy), 1e-12)
        ok |= ((lo < hair) | (hi - lo < hair)) & ((dx * e[0] + dy * e[1]) / n >= first) & ((dx * u[0] + dy * u[1]) / n >= c45)
        ok |= hi < 1e-9
        total += np.where(ok, knee + hi + (math.sqrt(2) - 1) * lo, np.inf).min(1)
    return total


class EndPoses:
    """One end of a pair. `tips` its two tips (P, N), `esc` the way out of them, `layer` theirs; `cells` [n, 2] the grid's cells a pose may stand on, `grid` its step; `half` the pair's half
    pitch, `apart` what its legs keep between their lines, `setback` how far before the pose the legs end, `reach` how far from the tips' middle a pose is looked for;
    `off`(x, y) how far a pose stands off the lane's smooth line; `fixed`(a leg's points, 0 for P or 1) and `placed`(its points): the leg clear of the board's own copper, of
    what is laid so far; `kept` {(i, j, heading): what is known of it} from an earlier look at the same end, the board's own copper the same: the same dict again keeps on"""

    def __init__(self, tips, esc, layer, cells, grid, half, apart, setback, reach, off, fixed, placed, kept):
        self.tips, self.layer, self.grid, self.half, self.apart, self.setback, self.reach = tips, layer, grid, half, apart, setback, reach
        self.off, self.fixed, self.placed, self.kept = off, fixed, placed, kept
        n = math.hypot(*esc)
        self.e = e = (esc[0] / n, esc[1] / n)
        m = _pairs.mid(*tips)
        cells = np.asarray(cells, int).reshape(-1, 2)
        x, y = cells[:, 0] * grid, cells[:, 1] * grid
        at = np.nonzero(((x - m[0]) * e[0] + (y - m[1]) * e[1] >= max(setback, grid)) & (np.hypot(x - m[0], y - m[1]) <= reach + 1e-9))[0]
        at = [a for a in at.tolist() if math.hypot(x[a] - m[0], y[a] - m[1]) <= reach]
        self.cells = [(int(i), int(j)) for i, j in cells[at]]
        self.xy = list(zip(x[at].tolist(), y[at].tolist()))
        self.headings = [k for k in range(8) if unit(k)[0] * e[0] + unit(k)[1] * e[1] >= -1e-9]
        far = 2.0 * np.array([off(*p) for p in self.xy])
        self.least = {k: least_legs(tips, e, x[at], y[at], k, half, grid, setback, reach) + far for k in self.headings} if at else {}
        self.asked = {}

    def ask(self, k, a):
        """the pose on cell a at heading k: (its legs' length, its cell, k, the end as the plan records it: pose, heading, layer, the P and N legs, where they end; its rank), or
        None where a leg has no way, or none clear"""
        if (k, a) not in self.asked:
            key = (*self.cells[a], k)
            if key not in self.kept:
                self.kept[key] = self.legs(k, *self.xy[a])
            got = self.kept[key]
            if got is not None:
                long, legs, full = got
                got = None if not all(self.placed(pts) for pts in full) else \
                    (long, self.cells[a], k, {'pose': list(self.xy[a]), 'heading': list(unit(k)), 'layer': self.layer, 'legs': [[list(p) for p in pts] for pts in legs],
                                              'handover': [list(pts[-1]) for pts in legs]}, long + 2.0 * self.off(*self.xy[a]))
            self.asked[(k, a)] = got
        return self.asked[(k, a)]

    def legs(self, k, x, y):
        """(how long, the two legs, they with the router's own straight onto the pose) to the pose (x, y) at heading k, clear of the board's own copper; None where there are none"""
        u, back = unit(k), self.setback
        legs = _pairs.end_legs(self.tips, self.e, (x - u[0] * back, y - u[1] * back), u, self.half, self.apart, self.grid, self.reach)
        if legs is None:
            return None
        full = [list(pts) + ([(pts[-1][0] + u[0] * back, pts[-1][1] + u[1] * back)] if back > 0 else []) for pts in legs]
        if not all(self.fixed(pts, leg) for leg, pts in enumerate(full)):
            return None
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for pts in full for a, b in zip(pts, pts[1:])), legs, full

    def best(self, many, heading=None):
        """the `many` best poses (as ask has them), by rank, equals by their legs' length, cell and heading; of one heading alone where it is given"""
        ks = [k for k in self.least if heading in (None, k)]
        if not ks:
            return []
        least = np.stack([self.least[k] for k in ks])
        out = []
        for o in np.argsort(least, axis=None, kind='stable').tolist():
            q, a = divmod(o, least.shape[1])
            if least[q, a] == np.inf or len(out) >= many and least[q, a] > out[many - 1][4]:
                break
            got = self.ask(ks[q], a)
            if got is not None:
                out.append(got)
                out.sort(key=lambda c: (c[4], *c[:3]))
        return out[:many]
