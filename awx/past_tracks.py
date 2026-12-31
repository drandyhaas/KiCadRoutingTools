"""past_tracks.py -- A LANE'S LINE PAST THE TRACKS OF OTHER BUSES.

The line a lane is planned along (braid.setup's taut path) is its chord, pushed off what it runs along; a track it crosses does not push it: crossed, it reads as a dive.
But a bus's tracks go from the array it shares with the others to a part in front of it, and the chord to a part behind that one lies across them all. Along such a line the
solve met a wall on the lane's own layer in every round, and the geometry read off it on which side of each thing the lane goes, though the layer was open all the way round
those tracks' outer side: eight lanes were planned through another bus's, round after round, and six of them stayed open.

So a line that lies across a track of another bus on the lane's own layer is drawn anew: the shortest way there that crosses none, over what is free by the one reading of
the board (round_room.Beside). The lanes that need one go one after another, from the inside of their bundle out, and share the passages out: a millimetre where only one in n
of those still to come fits costs n, and who goes through such a place takes its room off it. Whoever finds none left has its shortest way, whoever goes there. A way longer than
the lane's chord and the two vias of a dive is none: such a lane keeps its line, and dives"""
import collections
import hashlib
import math

import numpy as np
import shapely
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

import board_rules
import braid as bd
import pairs as _pairs
import round_room
import rules as _rules
import topo_strings as ts


def length(way):
    return float(np.hypot(*np.diff(np.asarray(way, float), axis=0).T).sum())


class Cells:
    """layer `layer` round the chords of some lanes (`ends` [(tooth, berth)]), by cells half a lane's pitch across: how much nearer a lane's middle could stand to what is
    nearest there (`spare`, below nothing where none may); not in the source array's box, nor anywhere no way as short as `most` longer than its chord leads"""
    BLOCK = 16

    def __init__(self, ctx, layer, ends, most):
        own = {i for n in ctx.tooth_layer for g in (n, *ctx.pairs.get(n, ())) if g in ctx.byname for i in (ctx.byname[g][0],)}
        stands = round_room.Beside(ctx.pcb, [layer], bd.TRACK, bd.CLEAR, ctx.cfg.grid_step, bd.LANE_MIN, edge=board_rules.edge_clear(ctx.pcb), nets=own)
        self.step, self.grid = stands.pitch / 2, ctx.cfg.grid_step
        P = np.array(ends, float)
        far = np.array([math.sqrt(2 * math.dist(*e) * most + most ** 2) / 2 for e in ends])[:, None]
        lo, hi = (P.min(1) - far).min(0), (P.max(1) + far).max(0)
        x0, y0, x1, y1 = ctx.pcb.board_info.board_bounds
        self.x, self.y = (np.arange(max(a, b), min(c, d), self.step) for a, b, c, d in zip(lo, (x0, y0), hi, (x1, y1)))
        xy = [np.array([(p.global_x, p.global_y) for p in ctx.pcb.footprints[ref].pads]) for ref in sorted(set(ctx.src_ref.values()))]
        self.stands, self.boxes = stands, [(*q.min(0).tolist(), *q.max(0).tolist()) for q in xy]
        # (all that `measure` and `way` read: two of the same are one)
        self.key = stands.key(), self.x.tobytes(), self.y.tobytes(), repr((self.boxes, self.step, self.grid, bd.LANE_MIN)).encode()

    def measure(self):
        """how much nearer a lane's middle could stand, cell by cell (`spare`)"""
        self.spare = np.empty((len(self.x), len(self.y)))
        for i in range(0, len(self.x), self.BLOCK):
            for j in range(0, len(self.y), self.BLOCK):
                at = slice(i, i + self.BLOCK), slice(j, j + self.BLOCK)
                q = np.stack(np.meshgrid(self.x[at[0]], self.y[at[1]], indexing='ij'), -1)
                self.spare[at] = self.stands.spare(q.reshape(-1, 2))[0].reshape(q.shape[:2])
        for x0, y0, x1, y1 in self.boxes:
            self.spare[np.ix_((self.x > x0) & (self.x < x1), (self.y > y0) & (self.y < y1))] = -1.0

    def take(self, cells, half, room):
        """the passages at the `cells` [(i, j)], `half` mm to either side of a lane's middle there, narrower by `room` from side to side: a lane that goes through one after this finds
        what is left of it, wherever in the passage this one stands (in the middle of one for two it left no place on either side)"""
        on = np.zeros(self.spare.shape, bool)
        for (i, j), h in zip(cells, half):          # (a cell of a way stands beside the middle of its passage, not on it)
            r = h / self.step + 1.5
            u, v = (slice(max(0, c - int(r)), c + int(r) + 1) for c in (i, j))
            on[u, v] |= np.hypot(np.arange(self.spare.shape[0])[u, None] - i, np.arange(self.spare.shape[1])[None, v] - j) <= r
        self.spare[on] -= room / 2

    def cell(self, p):
        return tuple(int(np.clip(round((v - w[0]) / self.step), 0, len(w) - 1)) for v, w in zip(p, (self.x, self.y)))

    def way(self, a, b, wide, many, pitch, most):
        """[(x, y)] the shortest way from `a` to `b` of a lane `wide` mm wider than a single to either side, of lanes `many` pitches wide in all that go this way; None: none no longer
        than `most`. Where it goes through what does not hold them all it takes its room"""
        free = self.spare >= wide - 1e-9
        for p in (a, b):            # (an end stands beside its neighbours')
            free |= np.hypot(self.x[:, None] - p[0], self.y[None] - p[1]) < bd.LANE_MIN
        half = np.clip(self.spare - wide, 0.0, self.step * distance_transform_edt(free))            # (of the passage there, at its middle)
        dear = np.where(free, np.maximum(1.0, many / (2 * half / pitch + 1.0)), np.inf)
        (nx, ny), num, rows = free.shape, np.arange(free.size).reshape(free.shape), []
        for i, j in ((1, 0), (0, 1), (1, 1), (1, -1)):
            u, v = (slice(0, nx - i), slice(max(0, -j), ny - max(0, j))), (slice(i, nx), slice(max(0, j), ny - max(0, -j)))
            ok = free[u] & free[v]
            rows.append((num[u][ok], num[v][ok], self.step * math.hypot(i, j) * (dear[u][ok] + dear[v][ok]) / 2))
        r, c, w = (np.concatenate(v) for v in zip(*rows))
        s, e = int(num[self.cell(a)]), int(num[self.cell(b)])
        back = dijkstra(coo_matrix((w, (r, c)), shape=(free.size,) * 2).tocsr(), directed=False, indices=s, return_predecessors=True)[1]
        got = [e]
        while got[-1] != s:
            if back[got[-1]] < 0:
                return None
            got.append(int(back[got[-1]]))
        i, j = np.unravel_index(got[::-1], free.shape)
        way = np.stack([self.x[i], self.y[j]], 1)
        if length(way) > most:
            return None
        cost = dear[i, j]
        tight = np.flatnonzero(cost > 1.0)
        # (...and a step of the router's grid: the lanes lie on it and what stands does not, half of it more to either side, as the plan's audit asks)
        self.take(list(zip(i[tight], j[tight])), half[i, j][tight], pitch + 2 * wide + self.grid)

        def straight(u, v):         # (from turn to turn, through nothing dearer than the way itself went through)
            at = np.linspace(0.0, 1.0, 2 * max(abs(i[v] - i[u]), abs(j[v] - j[u])) + 1)
            return dear[np.rint(i[u] + (i[v] - i[u]) * at).astype(int), np.rint(j[u] + (j[v] - j[u]) * at).astype(int)].max() <= cost[u:v + 1].max()
        turns = [0]
        while turns[-1] < len(way) - 1:
            turns.append(next(k for k in range(len(way) - 1, turns[-1], -1) if k == turns[-1] + 1 or straight(turns[-1], k)))
        return [tuple(a), *map(tuple, way[turns[1:-1]].tolist()), tuple(b)]


DRAWN = collections.OrderedDict()           # (lines) what was asked of a layer: the lines drawn there, the last few


def lines(ctx):
    """{lane: its line drawn anew} of the lanes of `ctx` (braid.setup's) whose line lies across another bus's track (joint_lanes.foreign's) on the layer both their ends stand on.
    REMEMBERED in this process: each stage of a bus's rounds plans its bench anew, and drew the same lines round the same copper each time, a fifth of a bus's time"""
    their = {}
    for s in ctx.pcb.segments:
        if str(s.uuid or '').startswith('joint-'):
            their.setdefault(s.layer, []).append([(s.start_x, s.start_y), (s.end_x, s.end_y)])
    their = {L: shapely.linestrings(np.array(t, float)) for L, t in their.items()}
    meets = lambda path, L: bool(shapely.intersects(shapely.linestrings(np.array(path, float)), their[L]).any())           # noqa: E731
    need = {}
    for n, path in ctx.paths.items():
        L = ctx.tooth_layer.get(n)
        if L == ctx.dest_layer.get(n) and L in their and meets(path, L):
            need.setdefault(L, []).append(n)
    out, most = {}, 2 * _rules.VIA_MM
    for L, ns in need.items():
        ends = {n: tuple(np.array(p, float) for p in ctx.ends[n][:2]) for n in ns}
        long = {n: math.dist(*ends[n]) for n in ns}
        cells, pitch = Cells(ctx, L, list(ends.values()), most), bd.LANE_MIN
        wide = {n: _pairs.pitch(bd.TRACK) / 2 if n in ctx.pairs else 0.0 for n in ns}
        asked = repr([(n, *map(tuple, ends[n]), wide[n], tuple(ctx.tooth_dir[n] or (0.0, 0.0))) for n in ns] + [most]).encode()
        key = hashlib.sha1(b'|'.join((*cells.key, asked, shapely.get_coordinates(their[L]).tobytes()))).digest()
        if key in DRAWN:
            DRAWN.move_to_end(key)
            out.update((n, list(line)) for n, line in DRAWN[key].items())
            continue
        cells.measure()
        room, stands, drawn = {n: 1 + 2 * wide[n] / pitch for n in ns}, cells.spare, {}

        def way(n, many):
            got = cells.way(*ends[n], wide[n], many, pitch, long[n] + most)
            return None if got is None or meets(got, L) else got
        alone = {}
        for n in ns:
            cells.spare = stands.copy()
            alone[n] = way(n, room[n])
        ns = [n for n in ns if alone[n] is not None]
        # (whose way leads past nobody's tooth goes first: from the inside of the bundle out)
        ahead = {n: shapely.linestrings([ends[n][0], ends[n][0] + most * np.array(ctx.tooth_dir[n] or (0.0, 0.0), float)]) for n in ns}
        past = {n: int(shapely.intersects(shapely.linestrings(np.array(alone[n])), [ahead[m] for m in ns if m != n]).sum()) if len(ns) > 1 else 0 for n in ns}
        order, cells.spare = sorted(ns, key=lambda n: (past[n], long[n], n)), stands.copy()
        for i, n in enumerate(order):
            drawn[n] = ts.densify(way(n, sum(room[m] for m in order[i:])) or alone[n])
        DRAWN[key] = {n: list(line) for n, line in drawn.items()}
        while len(DRAWN) > 8:
            DRAWN.popitem(last=False)
        out.update(drawn)
    return out
