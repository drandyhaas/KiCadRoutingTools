"""The simple path's optimiser: simulated annealing on the exact cost.

The cost is `simple.Model`'s, exactly as it is priced -- each net's Manhattan
spanning tree, crossings among those trees, claims, decaps, each group's gap
tree, the halo, foreign-pad hits and congestion -- plus, while it runs, an
OVERLAP penalty: the area where two parts' courtyards, each grown by half
the clearance, intersect on a face they share (box by box for a courtyard
drawn as several shapes) (a drilled part presents only
its lead boxes on its far face, as the seat gate pairs them), how far a
courtyard is outside the board less its edge margin -- the real outline,
cutouts and notches too -- and how far a part breaks the intent's keep-outs
and zones and the board's rule-area keep-outs (`compiled.Compiled` says how each
part is paired). Its weight rises from
`LAM_START` to `LAM_END` as the run cools, so parts may pass through each
other early and a group can cross a crowded board; only an overlap-free
state can become the best one. An overlap with what cannot move -- a fixed
part, the outline, a keep-out -- counts `HARD` times from the start: what lies
on a movable part can be left by it, what lies on a fixed one has to leave by
itself, and a big part that stays there until the small ones are packed round
it never gets away.
The best state is finally checked by the exact pad legality
(`simple.legal`), a part failing it moved to the nearest legal pose. Asked
to (`repair`: place_simple's last run), a run that never came clean is first
mended where it stands (`Annealer.repair`): its overlapping parts shoved
apart, the movable parts in their way pushed aside in turn.

The moves, made and weighed in the compiled placement
(rust_router/src/place_anneal.rs), this module's numbers handed to it (`rules`):

    shift   one part by up to `reach` mm
    turn    one part to another quarter turn, in place (a part every quarter
            turn leaves the same, `compiled.turns_alike`, keeps its turn in
            every move)
    swap    two parts of one footprint exchange poses
    jump    one part to its wiring target, at a random turn
    dock    one part against a partner: for one of its nets, the nearest
            partner pad's part, one of its four sides, one of the four
            turns -- the courtyards at minimum clearance, the part slid
            along that side to line its pad up with the partner pad
    gshift  a group's movable members by the same step
    gturn   a group's movable members turned together about their centre
    gswap   two groups with no fixed member exchange places
    escape  a part that overlaps something, to the least-overlap pose of
            ESCAPE_TRIES drawn at random over the board

A shift, turn, jump or dock of a chip carries the caps that hold its decap
limits (the cap at one of its supply pins, a cap it is the nearest rail chip
of) when moving the chip alone would pull them past their limits; of any part,
the parts whose claim on it the move would put further past its limit (an IC's
crystal, a crystal's load caps and series resistor); and a datasheet
template's members with its chip. Each keeps its offset from the part and
turns with it. Priced at the limit, a cap is otherwise glue: a crystal that
started across the board from its MCU stayed there, since jumping to its pins
would have left its load cap 25 mm behind.

Group turns and swaps are drawn only in the first quarter of the run
(`BIG_UNTIL`): they move a whole group far at once, and on every board
measured none was kept after the first fifth, while each one costs its
group's size in single moves to price.

A move never leaves the board: the parts it moves are translated together
until their courtyards are inside the board less its edge margin. A part
pushed off the board behind a fixed one (a header on the edge) could
otherwise only come back over it, a jump the overlap weight refuses late in
the run. Only the kinds a board can make are drawn: no group moves on a
board without groups, no swap without two parts of one footprint.

A part seated on an edge (`edge_seat`: a declared edge connector) is the
exception: every move of it is projected onto its edge line, into the
nearest stretch of the edge it may use, so it only slides along the edge --
and turns, when it has no mating face. It may abut another seated part, and
its stretches already keep it clear of the fixed ones. When a long one (its
pads spread past the anneal's longest step) can lie either way round, the
first quarter of the run is made twice (`anneal`).
At the end the seated parts on each edge are pushed apart along it in their
order (`edge_seat.pack`) before the legality pass.

`reach` falls from a sixth of the board as (1 - progress)^2, to 0.1 mm. A
move is kept when it lowers the cost, or with probability exp(-delta / T);
T falls geometrically from where a move changing the cost by the median
amount is taken uphill with probability `ACCEPT`, to `T_END`. That one draw is
made before the move is weighed, so a move is refused as soon as the terms
weighed so far are already too dear. The run is a fixed number of moves from a
seeded random stream, so the same board and seed give the same placement. It starts
from `scatter`: every part at a random place on the board, or, for a
clustered start, each group's members gathered round one random point.
"""
from __future__ import annotations

import math
import random
import time
from typing import Dict, List, Tuple

import numpy as np

from placement.compiled import KINDS
from placement.edge_seat import legal_on_edge, pack, pad_span, project, reseat, rot_key
from placement.simple import ROTS, legal, nearest_legal

MOVES = {'shift': 0.40, 'turn': 0.15, 'swap': 0.10, 'jump': 0.10, 'dock': 0.10,
         'gshift': 0.12, 'gturn': 0.08, 'gswap': 0.05, 'escape': 0.05}
BIG_UNTIL = 0.25    # the share of the run group turns and swaps are drawn in
ESCAPE_TRIES = 48   # random poses an escape move draws, keeping the least overlap
SHOVE_PARTS = 32    # the most parts one shove pushes
SHOVE_GAP = 1e-3    # mm a shove leaves between two grown courtyards
REPAIR_ROUNDS = 3   # passes of the repair over the parts a stuck run left overlapping
CLEAN = 1e-3        # mm2 of overlap that counts as none
FLOOR = 2 * CLEAN   # the least an outline or keep-out-band breach costs: never clean
HARD = 16.0         # how often an overlap counts with what cannot move
ACCEPT = 0.5        # the start: the median cost change taken uphill this often
T_END = 0.02
LAM_START, LAM_END = 1.0, 10000.0
TEMPERATURE_SHIFTS = 200    # shifts weighed to find the starting temperature
FIRST_TENTH = 0.3   # of a run's seconds its first tenth takes: a move taken is the dear kind


def rules() -> Dict:
    """These numbers as `compiled.Compiled` hands them over; the two kinds
    drawn only until `BIG_UNTIL` are the compiled placement's own to know."""
    return {'weights': dict(MOVES), 'tries': ESCAPE_TRIES, 'shove': SHOVE_PARTS, 'shove_gap': SHOVE_GAP,
            'rounds': REPAIR_ROUNDS, 'clean': CLEAN, 'cold': T_END, 'lam': (LAM_START, LAM_END),
            'accept': ACCEPT}


def _place(st, ref, x, y, rot):
    """`QuenchState.apply_move` without its last step: the pose, and the
    legality caches a move makes stale, but not the state's own airwires:
    nothing here reads them. `anneal` puts every part through the real
    `apply_move` once at the end."""
    part = st.parts[ref]
    part.x, part.y, part.rot = x, y, rot
    st._inc_violation.clear()
    st._inc_intent.clear()


class Annealer:
    """One run of the compiled placement: `movable` free to move from where
    they stand, `seats` ({ref: `edge_seat.EdgeSeat`}) sliding along their edges,
    the random stream begun from `seed`."""

    #: moves after which the run stops and `stopped` is called, the state's
    #: parts where the run has them: the placement movie's
    marks: Tuple[int, ...] = ()

    def __init__(self, model, movable: List[str], *, seed: int = 0, seats=None):
        self.c = model.placement(movable, seats)
        self.core = self.c.core
        self.st, self.mov, self.seats = model.state, self.c.mov, self.c.seats
        self.core.seed(seed & 0xFFFFFFFFFFFFFFFF)
        self.core.hold([])
        self.core.counts()
        self.done = 0           # moves made so far
        self.told = (0, 0)      # moves weighed and kept at the last progress line
        self.started = None     # when the run began, for its estimate
        self.repairing = False

    # -- the movie's hooks: nothing here ---------------------------------------
    def begun(self):
        """The parts are where the run starts them, the seated on their edges."""

    def stopped(self, k, T, cost, over):
        """Move `k` of the run is made."""

    #: called before each escape of a repair, when set
    mending = None

    # -- the run -----------------------------------------------------------------
    def begin(self):
        """Begin from where the compiled parts stand: the cost."""
        return self.core.begin()[0]

    def go(self, k0, k1, moves, t0, late, log=None):
        """Moves `k0` to `k1` of `moves`, a stop at each tenth of the run for
        its progress line (#1541) and at each of `marks`: (cost, overlap as it
        is weighed, the best overlap-free cost seen)."""
        tenth = moves // 10
        stops = {k1} | {k for k in self.marks if k0 < k <= k1}
        if log and tenth:
            stops |= set(range(tenth * (k0 // tenth + 1), k1 + 1, tenth))
        out = (math.inf, 0.0, math.inf)
        for k in sorted(stops):
            cost, over, best, made, kept = self.core.run(k0, k, moves, t0, late)
            self.done += k - k0
            k0, out = k, (cost, over, best)
            frac = (k - 1) / moves
            T = t0 * (T_END / t0) ** frac
            if k in self.marks:
                self.c.show()
                self.stopped(k, T, cost, over)
            if log and tenth and k % tenth == 0:
                reach = max(0.1, self.c.span / 6.0 * (1.0 - frac) ** 2)
                log(f"move {k:6d}: T {T:7.3f} lam {self.core.weight():7.1f} reach {reach:5.2f} "
                    f"cost {cost:7.1f} overlap {over:6.2f} best {best:7.1f} "
                    f"accepted {(kept - self.told[1]) / max(1, made - self.told[0]):.2f}")
                self.told = (made, kept)
                if self.started is not None:
                    # #1483: for a board whose anneal runs for minutes
                    log(f"estimate: about {(time.time() - self.started) / FIRST_TENTH:.0f} s "
                        f"for this anneal ({moves} moves)")
                    self.started = None
        return out

    def repair(self, T: float, refs=None, local: bool = False, guard=None) -> float:
        """A run that never came clean, mended where it stands: up to
        REPAIR_ROUNDS passes over the parts still overlapping, each one's
        escape -- with the SHOVE -- kept by the rule at the run's last
        temperature and overlap weight. A big part wedged among its
        neighbours (a 40-pin DIP 0.88 mm into a locked switch, other DIPs
        on its other sides) needs them to make room together,
        which no move of one part makes, and no hole elsewhere is big
        enough for it; one shove of four parts clears it.

        The LAST resort, not instead of a fresh start: a run that got stuck
        is a worse arrangement than a fresh run that did not (measured on
        seven stuck runs of three boards: 5-30% more cost when mended than
        the next fresh run, and three of them routed worse), so it only saves
        a run that would otherwise leave a part illegal. With `refs`, only
        those parts are escaped (a shove may still push the movable parts in
        their way): `legalise` passes the parts that are not legal, so a part
        the overlap measure flags but the legality admits is left where it
        stands. `local` makes each escape a
        shove alone, never the jump to a random pose over the board, so a
        part is mended where it stands or not at all. `guard({ref: pose})`,
        when given, must accept an escape before it is tried: `legalise`
        refuses one that breaks a part that was legal or carries a part too
        far. Returns the overlap left."""
        names, show = self.c.names, self.c.show
        pick = None if refs is None else self.c.ids(sorted(set(refs) & self.c.movset))

        def ask(moves, taken):
            # the state's parts follow those the repair has moved
            show({names[i]: (x, y, rot) for i, x, y, rot in taken})
            if self.mending:
                self.mending(T)
            return guard is None or bool(guard(self.c.named(moves)))
        self.repairing = True
        try:
            over = self.core.repair(T, pick, local, ask if guard or self.mending else None)
            show()
            return over
        finally:
            self.repairing = False


#: The anchored start: each pull's weight is scaled by exp(N(0, SPREAD)) per
#: seed, and each solved centre moved by N(0, JITTER x the board's short side).
ANCHOR_SPREAD = 0.5
ANCHOR_JITTER = 0.15


def _anchors(model, movable: List[str], rng, inner) -> Tuple[List[List[str]], np.ndarray]:
    """`(nodes, centres)`: each group's movable members (and each movable part
    in no group, alone) as one node, and the node's centre that minimises the
    squared wire to what it is wired to -- the fixed parts' pads on its signal
    nets, the other nodes on them (each net a clique, 1/(k-1) per pair) -- and
    its `near` hints to other groups and `edge` hints to its edge. Every pull
    is scaled by a random factor of this seed's, so seeds solve different
    arrangements near good ones; a faint pull to the board's centre keeps a
    node wired to nothing in place."""
    st = model.state
    mov = set(movable)
    nodes: List[List[str]] = []
    of: Dict[str, int] = {}
    for _n, members in model.groups:
        m = [r for r in members if r in mov and r not in of]
        if m:
            for r in m:
                of[r] = len(nodes)
            nodes.append(m)
    for r in movable:
        if r not in of:
            of[r] = len(nodes)
            nodes.append([r])
    k = len(nodes)
    L = np.zeros((k, k))
    dx, dy = np.zeros(k), np.zeros(k)
    bx, by = np.zeros(k), np.zeros(k)
    cx, cy = (inner[0] + inner[2]) / 2.0, (inner[1] + inner[3]) / 2.0

    def jit():
        return math.exp(rng.gauss(0.0, ANCHOR_SPREAD))

    def link(i, j, w):
        L[i, j] -= w
        L[j, i] -= w
        L[i, i] += w
        L[j, j] += w

    def pin(i, x, y, w):
        if x is not None:
            dx[i] += w
            bx[i] += w * x
        if y is not None:
            dy[i] += w
            by[i] += w * y
    for n in model.nets:
        ends, fixed = set(), []
        for r in st.net_refs.get(n, ()):
            if r in of:
                ends.add(of[r])
            elif r in st.parts:
                pts = [(x, y) for x, y, nn in st.parts[r].pad_globals() if nn == n]
                if pts:
                    fixed.append((sum(p[0] for p in pts) / len(pts),
                                  sum(p[1] for p in pts) / len(pts)))
        size = len(ends) + len(fixed)
        if not ends or size < 2:
            continue
        w0 = 1.0 / (size - 1)
        ends = sorted(ends)
        for a, i in enumerate(ends):
            for j in ends[a + 1:]:
                link(i, j, w0 * jit())
            for x, y in fixed:
                pin(i, x, y, w0 * jit())
    for h in model.hints:
        ga = {of[r] for r in h.get('a') or () if r in of}
        if h['kind'] in ('near', 'within'):     # a link pulls as a near does
            gb = {of[r] for r in h.get('b') or () if r in of}
            for i in ga:
                for j in gb - {i}:
                    link(i, j, h['weight'] * jit())
        elif h['kind'] == 'edge':
            x = {'W': inner[0], 'E': inner[2]}.get(h['edge'])
            y = {'N': inner[1], 'S': inner[3]}.get(h['edge'])
            for i in ga:
                pin(i, x, y, h['weight'] * jit())
    for i in range(k):
        pin(i, cx, cy, 1e-3)
    xs = np.linalg.solve(L + np.diag(dx), bx)
    ys = np.linalg.solve(L + np.diag(dy), by)
    sd = ANCHOR_JITTER * min(inner[2] - inner[0], inner[3] - inner[1])
    centres = np.array([[x + rng.gauss(0.0, sd), y + rng.gauss(0.0, sd)]
                        for x, y in zip(xs, ys)])
    return nodes, centres


def scatter(model, movable: List[str], seed: int = 0, clustered: bool = False,
            anchored: bool = False):
    """Every movable part at a random place on the board (less its edge
    margin), at its present turn: the start, a part's neighbourhood local
    from the first move. `clustered` then gathers each group's movable
    members round one random point, in a square of their courtyards' area,
    so the anneal arranges whole groups from the first move. `anchored`
    gathers them round the point its wiring prefers instead (`_anchors`),
    each part in no group set at its own."""
    st = model.state
    rng = random.Random(seed)
    inner = tuple(st.usable)
    for r in movable:
        p = st.parts[r]
        c = p.rect()
        w, h = c[2] - c[0], c[3] - c[1]
        x = rng.uniform(inner[0] + w / 2, max(inner[0] + w / 2, inner[2] - w / 2))
        y = rng.uniform(inner[1] + h / 2, max(inner[1] + h / 2, inner[3] - h / 2))
        _place(st, r, p.x + x - (c[0] + c[2]) / 2.0, p.y + y - (c[1] + c[3]) / 2.0, p.rot)
    if anchored:
        nodes, centres = _anchors(model, movable, rng, inner)
        for m, (gx, gy) in zip(nodes, centres):
            area = sum((q[2] - q[0]) * (q[3] - q[1]) for q in (st.parts[r].rect() for r in m))
            half = min(math.sqrt(area) / 2.0, (inner[2] - inner[0]) / 2.0,
                       (inner[3] - inner[1]) / 2.0)
            gx = min(max(gx, inner[0] + half), inner[2] - half)
            gy = min(max(gy, inner[1] + half), inner[3] - half)
            for r in m:
                p = st.parts[r]
                c = p.rect()
                x, y = (gx, gy) if len(m) == 1 else (gx + rng.uniform(-half, half),
                                                     gy + rng.uniform(-half, half))
                _place(st, r, p.x + x - (c[0] + c[2]) / 2.0, p.y + y - (c[1] + c[3]) / 2.0, p.rot)
    elif clustered:
        mov = set(movable)
        for _n, members in model.groups:
            m = [r for r in members if r in mov]
            if len(m) < 2:
                continue
            area = sum((q[2] - q[0]) * (q[3] - q[1]) for q in (st.parts[r].rect() for r in m))
            half = min(math.sqrt(area) / 2.0, (inner[2] - inner[0]) / 2.0, (inner[3] - inner[1]) / 2.0)
            gx = rng.uniform(inner[0] + half, max(inner[0] + half, inner[2] - half))
            gy = rng.uniform(inner[1] + half, max(inner[1] + half, inner[3] - half))
            for r in m:
                p = st.parts[r]
                c = p.rect()
                x, y = gx + rng.uniform(-half, half), gy + rng.uniform(-half, half)
                _place(st, r, p.x + x - (c[0] + c[2]) / 2.0, p.y + y - (c[1] + c[3]) / 2.0, p.rot)
    # each datasheet-template member at its template pose round its anchor's
    # start: the arrangement as drawn, for the anneal to keep
    mov = set(movable)
    for i, (_a, m) in enumerate(model.tmpl):
        r = m['ref']
        if r in mov:
            x, y, rot = model.template_target(i)
            st.parts[r].ensure_rotation(rot)
            _place(st, r, x, y, rot)


def anneal(model, movable: List[str], *, moves: int = 11000,
           seed: int = 0, log=None, repair: bool = False, seats=None) -> Dict:
    """Anneal from the live poses and leave the best overlap-free placement
    seen applied, each part then held to the exact legality. With `repair`,
    a run that never came clean is first mended where it stands
    (`Annealer.repair`). Returns
    {'moves' (executed), 'seconds', 'loop_seconds', 'start', 'best',
    'tracked_best', 't0', 'stats': {kind: (tried, kept)},
    'reseated' (parts moved to their nearest legal pose afterwards),
    'repaired' (the run never came clean and `Annealer.repair` mended it)}."""
    a = Annealer(model, movable, seed=seed, seats=seats)
    c, core, st = a.c, a.core, model.state
    for r, seat in a.seats.items():     # back on its edge after the scatter
        p = st.parts[r]
        pose = project(seat, (p.x, p.y, p.rot))
        p.ensure_rotation(pose[2])
        _place(st, r, *pose)
    t_start = a.started = time.time()
    c.sync()
    a.begun()
    t0 = core.start_temperature(TEMPERATURE_SHIFTS)
    late = int(BIG_UNTIL * moves)       # from here no group turns or swaps

    # A LONG seated part with no mating face may lie either way round along
    # its edge, and which way is one decision for the whole board: a 1x24
    # header turned half round reverses its pins against every part wired to
    # them, and once those parts gather round one order the anneal cannot
    # turn it back (a board with two such headers free: 7 of 12 seeds
    # ended reversed, 100-180 airwire crossings against 26-34). Long is
    # pads spread along the edge further than the anneal's longest step
    # (a sixth of the board): its partners cannot follow it
    # there, where a short part's half turn is a local change its ordinary
    # turn moves still make. So the first quarter runs twice from the same
    # start, those parts as they are and each turned half round, and the
    # anneal goes on from the cheaper; after it they still turn, but never
    # half round.
    flips = sorted(r for r, sd in a.seats.items()
                   if any(rot_key(q + 180.0) in sd.lines for q in sd.lines)
                   and pad_span(st, sd) > c.span / 6.0)
    t_loop = time.time()
    if flips and late > 0:
        core.hold(c.ids(flips))
        stream, poses0 = core.stream(), core.poses()
        tried = []
        for turned in (False, True):
            poses = list(poses0)
            for r in flips if turned else ():
                x, y, rot = poses[c.id[r]]
                poses[c.id[r]] = project(a.seats[r], (x, y, rot + 180.0), rot)
            core.put(poses)
            core.resume(stream)
            cost = a.begin()
            if not turned:
                start = cost
            cost, over, _best = a.go(0, late, moves, t0, late, log)
            tried.append((cost + core.weight() * over, turned, core.poses(), core.stream()))
        _score, _turned, poses, stream = min(tried, key=lambda t: t[:2])
        core.put(poses)
        core.resume(stream)
        a.begin()
        _cost, _over, best = a.go(late, moves, moves, t0, late, log)
    else:
        start = a.begin()
        _cost, _over, best = a.go(0, moves, moves, t0, late, log)
    best_poses = core.best()
    loop_seconds = time.time() - t_loop
    stats = {k: n for k, n in zip(KINDS, core.counts()) if k in c.kinds}
    repaired = False
    if repair and best_poses is None and a.repair(T_END) < CLEAN:
        best_poses, repaired = core.poses(), True
    for r, pose in zip(c.names, best_poses or core.poses()):
        if r in c.movset:       # the QuenchState's own state, airwires and all
            st.parts[r].ensure_rotation(pose[2])
            st.apply_move(r, *pose)
    # the parts seated on one edge pushed apart along it, in their order;
    # then the free parts, each to its nearest legal pose; then a seated
    # part still illegal slides along its edge to a legal spot on it
    reseated = pack(st, a.seats) if a.seats else []
    for r in [q for q in a.mov if q not in a.seats] + sorted(a.seats):
        p = st.parts[r]
        if r in a.seats:
            if not legal_on_edge(st, r, (p.x, p.y, p.rot)):
                got = reseat(st, a.seats[r])
                if got:
                    st.parts[r].ensure_rotation(got[2])
                    st.apply_move(r, *got)
                    if r not in reseated:
                        reseated.append(r)
            continue
        if legal(st, r, p.x, p.y, p.rot):
            continue
        for rot in (p.rot,) + tuple(q for q in ROTS if q != p.rot):
            got = nearest_legal(st, r, p.x, p.y, rot, frozenset(), reach=6.0)
            if got:
                st.apply_move(r, *got)
                reseated.append(r)
                break
    final = model.total()['cost']
    return {'moves': a.done, 'seconds': round(time.time() - t_start, 2), 'start': start,
            'best': final, 'tracked_best': best, 't0': t0,
            'reseated': reseated, 'repaired': repaired, 'loop_seconds': round(loop_seconds, 3),
            'stats': stats}


#: mm the legaliser's nearest-legal walk reaches from where a part stands,
#: the post-anneal step's own reach -- and the most any part may end from
#: where the board put it, by every step of `legalise` together: a part
#: that cannot be made legal within it is left where it is and named, never
#: flung across the board
LEGALISE_REACH = 6.0
#: mm round a moved part within which `legalise` re-checks the parts that
#: were legal: a move can only break a part it comes this close to
LEGALISE_NEAR = 3.0
#: mm further than the nearest pose KiCad's standard admits that `legalise`
#: still prefers a pose place_simple's own spacing admits too (the courtyard
#: clearance it keeps between parts): a preference, never a requirement
SPACING_PREFERENCE_MM = 0.5


def legalise(model, movable: List[str], *, seed: int = 0, seats=None,
             census=None, baseline=None, premoved=()) -> Dict:
    """The board's own poses, made legal to KiCad's standard where they are
    not (#1756): no scatter and no anneal, only the anneal's two last steps
    on the parts that need them.

    THE STANDARD is the authoritative checkers', not place_simple's own
    spacing, and each part of it is the checker's function (`kicad_why`):
    pad copper past the outline by check_assembly's gate
    (`seeder._pad_copper_off_board`) and drawn copper past it
    (`seeder.graphic_copper_past`, check_drc's census); pad, hole and
    graphic-copper clearance to every other part at check_drc's own
    clearance model (`LegalityContext.pair_shortfall`); a drawn body inside
    another (`_body_contained_at`), pads a move brought under a drawn body
    (`_pads_under_body_at`) and a frame pin under a courtyard
    (`_pin_conflict_at`, the grader's pin hits), as check_assembly gates
    them; the board's rule-area keep-outs (`keepout_excess`) and the
    intent's keep-outs and zones (`intent_clear`), which the floorplan grade
    errors on; and courtyard overlap as check_assembly grades a move against
    the board it started from (`census`, a `legality.CourtyardCensus` of the
    board as handed in; `baseline`, the same channel's grade of the board
    the run started from; `premoved`, the parts already moved off it -- a
    declared pose, a cover's seat: a pair one of whose parts moved gates,
    under the project's own courtyards_overlap severity, so an `ignore`
    project waives them, and a part a declared pose now overlaps must move).
    A courtyard pair the board already had is not ours to fix, and closer
    than place_simple's spacing is not illegal.

    Every part that standard admits stays exactly where it is. Each part it
    does not goes to its nearest pose that meets it -- a part seated on an
    edge (`seats`) slid along it (`edge_seat.reseat`), any other walked out
    in square rings at its own turn, then at its others
    (`simple.nearest_legal`), preferring a pose that keeps place_simple's
    spacing too when one is within SPACING_PREFERENCE_MM of the nearest --
    one part at a time, the move that frees the most other parts first,
    then the shortest step (`walk`). A part no such walk frees is mended
    with `Annealer.repair`, its escapes shoves alone (`local`), in two
    passes: the parts that were legal held as walls, then free to be shoved
    -- an escape kept only when each part it shoves stays legal. A seated
    part is never shoved. Then the parts still illegal are walked again.

    Every move is refused when it would break a part that was legal (the
    standard re-asked of those within LEGALISE_NEAR mm of the parts it
    moves, and the census of every part moved so far), take an intent decap
    limit or claim further past its limit (`limits_hold`), or leave a part
    more than LEGALISE_REACH mm from where the board put it. A part those
    rules leave no pose is left where it ends and named. The random stream
    (`seed`) is only the repair's.

    Returns {'moved': {ref: {'from', 'to', 'mm'}}, 'reseated', 'repaired',
    'illegal_before', 'illegal_after', 'why' ({ref: the first part of the
    standard it fails, for the illegal ones}), 'broken' (parts that were
    legal and are not: empty, as the rules refuse every move that would make
    one), 'seconds'}."""
    from placement import seeder as sd
    from placement.legality import EPS, courtyard_error_gating
    t_start = time.time()
    seats = dict(seats or {})
    st = model.state
    ctx = st.legality_ctx
    bands = (ctx.keepouts if ctx is not None and ctx.keepouts is not None
             and ctx.keepouts.active else None)
    mov = sorted(r for r in movable if r in st.parts)
    # the compiled placement, for what the decap and claim limits read: told of
    # every part this moves
    told = model.placement(movable, seats).sync()

    def pose(r):
        p = st.parts[r]
        return (p.x, p.y, p.rot)
    was = {r: pose(r) for r in mov}

    def kicad_why(r, at=None):
        """The first part of the standard `r` fails at `at` (default where it
        stands), the courtyard aside (`census_pairs`), or None."""
        p = st.parts[r]
        at = pose(r) if at is None else at
        p.ensure_rotation(at[2])
        try:
            if sd._pad_copper_off_board(st, r, *at) > EPS:
                return 'pad copper past the outline'
            if sd.graphic_copper_past(st, r, *at, EPS) > EPS:
                return 'drawn copper past the outline'
            rects = p.grade_rects(*at)
            if not st.intent_clear(r, rects):
                ko = st.keepout_blockers(r, rects)
                ex = st.exclusive_blockers(r, rects)
                return ('inside keep-out ' + ', '.join(repr(k) for k in ko) if ko else
                        'inside the exclusive zone of block(s) '
                        + ', '.join(repr(z) for z in ex) if ex else
                        "outside its block's zone")
            if bands is not None and ctx.keepout_excess(r, *at) > 0.0:
                return 'inside a rule-area keep-out'
            if st._body_contained_at(r, *at):
                return 'its body inside another part'
            # gated where a part MOVED there: the board's own are not ours to fix
            if at != was[r] and st._pads_under_body_at(r, *at):
                return 'pads under a drawn body'
            if st.frame_refs and st._pin_conflict_at(r, *at) is not None:
                return "a frame pin under a courtyard"
            if ctx is not None:
                g = p.grade_rect(*at)
                reach = sd._pad_copper_overhang(st, r) + 1.0
                for o, q in st.parts.items():
                    if o == r or not (p.sides & q.sides):
                        continue
                    b = q.grade_rect()
                    m = reach + sd._pad_copper_overhang(st, o)
                    if (b[0] - m > g[2] or g[0] - m > b[2]
                            or b[1] - m > g[3] or g[1] - m > b[3]):
                        continue
                    sf = ctx.pair_shortfall(r, o, pose_a=at)
                    if (sf.pad > EPS or sf.pad_overlap or sf.stack
                            or sf.hole > EPS):
                        return f'pad clearance to {o}'
            return None
        finally:
            p.ensure_rotation(p.rot)

    # the courtyard as check_assembly --baseline <the run's board> grades it
    base_court = ({(q.a, q.b) for q in baseline.pairs if q.kind == 'courtyard'}
                  if baseline is not None else set())
    base_pins = ({(q.a, q.b) for q in baseline.pin_blocking}
                 if baseline is not None else set())
    premoved = frozenset(premoved)

    def census_pairs(extra=None):
        """{(a, b)}: the courtyard pairs check_assembly would gate with every
        part moved so far, and `extra` ({ref: pose}) on top, where they are."""
        if census is None:
            return set()
        poses = {r: pose(r) for r in mov if pose(r) != was[r]}
        poses.update(extra or {})
        moved = set(poses) | premoved
        if not moved:
            return set()
        g = census.grade(poses, moved=moved)
        out = {(q.a, q.b) for q in g.gating or ()}
        out |= {(q.a, q.b) for q in courtyard_error_gating(g.error_pairs, moved, base_court)}
        out |= {(q.a, q.b) for q in g.pin_blocking
                if (q.a in moved or q.b in moved) and (q.a, q.b) not in base_pins}
        return out
    movset = frozenset(mov)
    gate = {'now': census_pairs()}

    def court_bad():
        """{ref: the part it overlaps}: the movable parts in a gating pair."""
        out = {}
        for a_, b_ in sorted(gate['now']):
            if a_ in movset:
                out.setdefault(a_, b_)
            if b_ in movset:
                out.setdefault(b_, a_)
        return out
    gate['bad'] = court_bad()

    def fits(r):
        return r not in gate['bad'] and kicad_why(r) is None

    def census_ok(new):
        """A move gates no courtyard pair that does not gate now, and leaves
        none on a part it moves."""
        if census is None:
            return True
        got = census_pairs(new)
        return got <= gate['now'] and not any(a_ in new or b_ in new for a_, b_ in got)

    before = [r for r in mov if not fits(r)]
    was_legal = frozenset(mov) - set(before)
    reseated: List[str] = []

    def far(r, at):
        return math.hypot(at[0] - was[r][0], at[1] - was[r][1]) > LEGALISE_REACH + 1e-9

    def breaks(new):
        """Whether putting the parts of `new` ({ref: pose}) where it says
        breaks a part that was legal -- one of them, or one within
        LEGALISE_NEAR mm of where they go -- the state left as it was."""
        old = {r: pose(r) for r in new}
        for r, q in new.items():
            st.parts[r].ensure_rotation(q[2])
            _place(st, r, *q)
        boxes = [st.parts[r].rect() for r in new]
        h = LEGALISE_NEAR
        near = []
        for o in sorted(was_legal):
            if o in new:
                near.append(o)
                continue
            b = st.parts[o].rect()
            if any(c[0] - h < b[2] and b[0] < c[2] + h and c[1] - h < b[3] and b[1] < c[3] + h
                   for c in boxes):
                near.append(o)
        bad = any(not fits(o) for o in near)
        for r, q in old.items():
            st.parts[r].ensure_rotation(q[2])
            _place(st, r, *q)
        return bad

    def limits_hold(new):
        """Whether putting the parts of `new` where it says takes no decap
        limit or claim with a `max_mm` further past its limit than it is:
        legalising never trades a clearance for a limit the floorplan grade
        reads -- an ERROR there no route clears. The distances are raw, so a
        cap carried out past the grade's radius (`decap_ungraded`) reads as far
        as it is, not as ungraded."""
        return all(then <= now + 1e-9 for now, then in told.core.past_limits(told.placed(new)))

    def admits(new):
        """Whether the move `new` ({ref: pose}) keeps every rule: no seated
        part shoved, none past LEGALISE_REACH, no legal part broken, no
        limit worse, no courtyard pair check_assembly would gate."""
        if any(far(r, q) for r, q in new.items()):
            return False
        return not breaks(new) and limits_hold(new) and census_ok(new)

    def guard(new):
        """A repair's escape: `admits`, and it shoves no seated part."""
        return not any(r in seats for r in new) and admits(new)

    def search(r, spacing):
        """r's nearest pose within reach that meets the standard -- and,
        with `spacing`, place_simple's own spacing too -- or None."""
        p = st.parts[r]
        x0, y0, rot0 = p.x, p.y, p.rot

        def acc(x, y, rot):
            return kicad_why(r, (x, y, rot)) is None and limits_hold({r: (x, y, rot)})
        was_clr = st.clearance
        if not spacing:
            st.clearance = 0.0      # courtyards may meet: KiCad asks no gap
        try:
            if r in seats:
                got = reseat(st, seats[r])
                if got and not acc(*got):
                    got = None
                return got
            for rot in (rot0,) + tuple(q for q in ROTS if q != rot0):
                got = nearest_legal(st, r, x0, y0, rot, frozenset(),
                                    reach=LEGALISE_REACH, accept=acc)
                if got and not far(r, got):
                    return got
            return None
        finally:
            st.clearance = was_clr
            p.ensure_rotation(rot0)

    def candidate(r):
        """((turned, mm), pose): r's nearest pose that meets the standard,
        breaks no rule (`admits`) and is within reach -- one that keeps
        place_simple's spacing too when that is within
        SPACING_PREFERENCE_MM further -- whether it turns r and how far it
        is, or None; r left as it stands."""
        x0, y0, rot0 = pose(r)
        best = None
        for spacing in (False, True):
            got = search(r, spacing)
            if got is None or not admits({r: got}):
                continue
            d = math.hypot(got[0] - x0, got[1] - y0)
            if best is None or (spacing and d <= best[0] + SPACING_PREFERENCE_MM):
                best = (d, got)
        if best is None:
            return None
        d, got = best
        # a turn is the bigger change, whatever the distance
        return ((rot_key(got[2]) != rot_key(rot0), d), got)

    def frees(r, at, todo):
        """How many of the other parts in `todo` r's move to `at` makes
        legal, r put back after."""
        p = st.parts[r]
        here = pose(r)
        p.ensure_rotation(at[2])
        _place(st, r, *at)
        n = sum(1 for q in todo if q != r and fits(q))
        p.ensure_rotation(here[2])
        _place(st, r, *here)
        return n

    def walk(refs):
        """The parts of `refs` that are not legal, one at a time, until each
        is legal or has no pose in reach (`candidate`): first the move that
        makes the most of the others legal too -- the part that overlaps
        several, moved once, rather than each of those it overlaps -- then
        a move that keeps the part's turn before one that turns it, then
        the shortest step, then input order."""
        todo = [r for r in refs if not fits(r)]
        cache = {}
        while todo:
            for r in todo:
                if r not in cache or (cache[r] is not None and not admits({r: cache[r][1]})):
                    cache[r] = candidate(r)
            live = [((-frees(r, cache[r][1], todo),) + cache[r][0], i, r)
                    for i, r in enumerate(todo) if cache[r] is not None]
            if not live:
                return
            r = min(live)[2]
            at = cache.pop(r)[1]
            st.parts[r].ensure_rotation(at[2])
            st.apply_move(r, *at)
            told.sync()
            if r not in reseated:
                reseated.append(r)
            gate['now'] = census_pairs()
            gate['bad'] = court_bad()
            todo = [q for q in todo if q != r and not fits(q)]
    walk(before)
    repaired: List[str] = []
    stuck = [r for r in mov if not fits(r) and r not in seats]
    # the repair, twice: the parts that were legal held as walls, then free
    # to be shoved where each stays legal (`guard`)
    for free in (sorted(set(mov) - was_legal - set(seats)), sorted(set(mov) - set(seats))):
        if not stuck:
            break
        a = Annealer(model, free, seed=seed, seats={})
        a.c.sync()
        a.core.weight(LAM_END)
        prior = {r: pose(r) for r in mov}
        a.repair(T_END, refs=stuck, local=True, guard=guard)
        for r in mov:
            if pose(r) != prior[r]:
                st.parts[r].ensure_rotation(pose(r)[2])
                st.apply_move(r, *pose(r))
                if r not in repaired:
                    repaired.append(r)
        gate['now'] = census_pairs()
        gate['bad'] = court_bad()
        told.sync()
        walk([r for r in mov if not fits(r)])
        stuck = [r for r in mov if not fits(r) and r not in seats]
    moved = {}
    for r in mov:
        now = pose(r)
        if now != was[r]:
            moved[r] = {'from': [round(v, 4) for v in was[r]],
                        'to': [round(v, 4) for v in now],
                        'mm': round(math.hypot(now[0] - was[r][0], now[1] - was[r][1]), 4)}
    gate['now'] = census_pairs()
    gate['bad'] = court_bad()
    why = {r: kicad_why(r) for r in mov}
    for r, o in gate['bad'].items():
        why[r] = why[r] or f'courtyard overlap with {o}, which check_assembly gates'
    after = [r for r in mov if why[r] is not None]
    return {'moved': moved, 'reseated': reseated, 'repaired': repaired,
            'illegal_before': before, 'illegal_after': sorted(after),
            'why': {r: why[r] for r in sorted(after)},
            'broken': sorted(r for r in was_legal if r in after),
            'seconds': round(time.time() - t_start, 2)}
