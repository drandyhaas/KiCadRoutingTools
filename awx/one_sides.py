"""THE PARTS OF A BUS AS THE ONE SEARCH READS THEM: today's arrays (lattice_array.Array, RowArray), prepared as today
(lattice_ends.prepare), read once into one_search.Side -- points, steps, places, the offsets of what may not stand
beside what, and the parties that are no lane --, and what the search chose written back as today's arrays keep it, so
that today's gate and today's audit read it."""
import collections
import math
import types

import numpy as np

import board_rules
import bus_events
import change_places
import eight_ways
import lane_ways
import lattice_array as RE
import lattice_ends as FL
import one_layer
import one_matched
import one_search as OS
import pad_agents as PA
import round_room
import route_layers
import rules
import whole_ctx
import whole_passages
from held import fixed


def read_array(R, layers):
    """array R as a one_search.Side (its agents: agents_of)"""
    if R.tight:
        # (a track between two vias would be a rule of three: such an array's lattice has a line for either side, Array.gaps)
        raise NotImplementedError(f'one_sides: {R.ref}: an array with no room beside a via, on a lattice with no line for it')
    ni, nj, m = R.ni, R.nj, R.m
    lay = [R.pad_layer] + list(R.inner)
    rows = lay + [L for L in layers if L not in lay]
    lr = FL._route_static(R, list(dict.fromkeys(list(layers) + lay)))
    dear = getattr(R, 'dear', None) or {}
    ring = FL.RING / m
    I, J = np.meshgrid(np.arange(ni), np.arange(nj), indexing='ij')
    dp = np.minimum(np.minimum(I, ni - 1 - I), np.minimum(J, nj - 1 - J))
    inner = dp > 0
    go, apart = (np.full((4, len(lay), ni, nj), OS.SHUT) for _ in range(2))
    for l, L in enumerate(lay):
        free, cut = lr['free'][L].reshape(ni, nj) != 0, lr['cut'][L].reshape(ni, nj)
        for k, (a, b) in enumerate(OS.WAYS):
            src = (slice(max(0, -a), ni - max(0, a)), slice(max(0, -b), nj - max(0, b)))
            dst = (slice(max(0, a), ni - max(0, -a)), slice(max(0, b), nj - max(0, -b)))
            ok = np.zeros((ni, nj), bool)
            ok[src] = free[dst]
            ok &= (cut >> FL.DIR8.index((a, b))) & 1 == 0
            # (a step round the ring outside the pads costs the ring's more: a lane leaves straight out)
            along = np.zeros((ni, nj), bool)
            along[src] = (dp[dst] == dp[src]) & (dp[src] <= 2 * m - 1)
            step = R.step + dear.get(L, 0.0) / m + ring * along
            # (no lane runs along the outermost line, its way out; a leg of a pair may, until it stands beside the other: what lies
            # between the two at the last pads may leave them no room before)
            go[k, l], apart[k, l] = np.where(ok & inner, step, OS.SHUT), np.where(ok & (inner | along), step, OS.SHUT)
    one = [(0, 0)]
    push = {}
    if R.near is None:
        cls = np.zeros(ni * nj, np.int32)
        tt, tv = [[list(one)] for _ in rows], [[one] for _ in rows]
        for r, L in enumerate(rows):
            if L in (R.nb or {}):
                # (two tracks a step apart too near once both are drawn off a via behind them: kept two apart, whether a via stands
                # there or not)
                need, ox, oy = R.nb[L][:3]
                tt[r][0] += ([(1, 0), (-1, 0)] if R.hx - 2 * ox < need - 1e-9 else []) + ([(0, 1), (0, -1)] if R.hy - 2 * oy < need - 1e-9 else [])
            if L in (R.pb or {}):
                push[r] = np.zeros(ni * nj, np.int64)
                for (i, j), b in R.pb[L].items():
                    push[r][i * nj + j] = b
    else:
        P = R.near['P']
        cls = ((I % P) * P + J % P).ravel()
        at = [(i, j) for i in range(P) for j in range(P)]
        t_, v_ = [R.near['tt'][q] for q in at], [[R.near['tv'][k][q] for q in at] for k in (0, 1)]
        if all(set(map(tuple, x)) == set(map(tuple, t_[0])) for x in t_) and all(set(map(tuple, x)) == set(map(tuple, k_[0])) for k_ in v_ for x in k_):
            cls, t_, v_ = np.zeros(ni * nj, np.int32), t_[:1], [k_[:1] for k_ in v_]       # (a uniform lattice: one class)
        tt, tv = [t_ for _ in rows], [v_[0 if L == R.pad_layer else 1] for L in rows]
    vv = [list(R.vnear)] * len(tt[0])

    def place(net):
        ok = np.zeros(ni * nj, bool)
        for s in list(R.site_ok) + [s_ for s_, n_ in R.site_nets.items() if n_ == net]:
            if 0 <= s[0] < ni and 0 <= s[1] < nj and R.valid(s, net):       # (a lane takes none on the edge: Side.reach)
                ok[s[0] * nj + s[1]] = True
        return ok
    S = OS.Side(R.ref, ni, nj, lambda c: R.xy(divmod(int(c), nj)), lay, rows, go, [i * nj + j for i, j in R.t], cls, tt, tv, vv, place, push)
    S.R, S.go_apart = R, apart
    S.kept = {(S.row[L], i * nj + j) for L, ps in getattr(R, 'kept', {}).items() for i, j in ps}
    S.joins = bool(getattr(R, 'searched', False))
    S.free0 = lr['free'][R.pad_layer] != 0
    S.cut0 = lr['cut'][R.pad_layer]
    # (a row part's pin has its lattice point at its pad's end, or a little past it)
    half = R.rules['fan_track'] / 2
    ring_ = [(half * np.cos(t), half * np.sin(t)) for t in np.arange(8) * np.pi / 4]
    for p in R.pads:
        b = R.ball.get(p.pad_number)
        if b is not None and any(RE.pad_gap(p, np.add(R.xy(b), d)) > 1e-3 for d in ring_):
            S.out.add(b[0] * nj + b[1])
    return S


def starts(S, b, net_dear=0.0):
    """the first points the copper of ball b may stand on: the ball, and -- where the points beside it are its own pad's -- the
    points m on, the ones between passed over; on the diagonals the site beside it. [(c, price, the points passed, the ball first, those
    of them open to any track)]"""
    R, m, nj = S.R, S.R.m, S.nj
    c0 = b[0] * nj + b[1]
    out = [(c0, 0.0, [], [])]
    for k, (a, d) in enumerate(FL.DIR8):
        q1 = (b[0] + a, b[1] + d)
        if not (0 <= q1[0] < S.ni and 0 <= q1[1] < nj) or S.cut0[c0] >> k & 1:
            continue
        if k < 4 and S.free0[q1[0] * nj + q1[1]]:
            continue                # (an ordinary step)
        q = (b[0] + m * a, b[1] + m * d)
        if not (0 < q[0] < S.ni - 1 and 0 < q[1] < nj - 1) or not S.free0[q[0] * nj + q[1]]:
            continue
        mid = [(b[0] + t * a) * nj + b[1] + t * d for t in range(1, m)]
        open_ = [q_ for q_ in mid if S.free0[q_]]
        if k >= 4 and R.near is not None:
            # (a step on the diagonal passes points beside it nearer than its own ends stand to them: its copper stands on them too)
            P = R.near['P']
            for t in range(m):
                p = (b[0] + t * a, b[1] + t * d)
                for a_, d_ in R.near['td'][(p[0] % P, p[1] % P)][k - 4]:
                    q_ = (p[0] + a_, p[1] + d_)
                    if 0 <= q_[0] < S.ni and 0 <= q_[1] < nj and S.free0[q_[0] * nj + q_[1]] and q_[0] * nj + q_[1] not in open_:
                        open_.append(q_[0] * nj + q_[1])
        out.append((q[0] * nj + q[1], R.step * m * (1.4 if k >= 4 else 1.0), [c0] + mid, open_))
    return out


def via_in_ball(S, ball, pad, net_id, via):
    """whether `pad` of another part, beneath the lane's own `ball` at side S, is joined by the via (of size `via`) in that ball: it lies under it, and a via may stand
    there. Beside another net's pad on that face none may, and the pad is one like any other of the lane's net"""
    import pairs
    i, j = S.R.ball[ball.pad_number]
    return pairs.under_pad(ball, pad, via) and bool(S.place(net_id)[i * S.nj + j])


def lane_end(S, pad, net, via):
    """(start, what a via costs a lane of `pad` above a via's price, by place) at side S. A BALL WITH A PAD OF ITS OWN `net` UNDER IT, on
    another part (a termination's): its via (of size `via`) stands in the ball, where it joins the two -- the drawing lays one there whatever way the lane
    takes (fanout_from_plan.tie_vias_under), and a second beside it was no nearer than its hole may stand"""
    R = S.R
    b = R.ball[pad.pad_number]
    more = np.full(S.n, FL.PAT)
    ps = R.pat_site(b)
    if 0 <= ps[0] < S.ni and 0 <= ps[1] < S.nj:
        more[ps[0] * S.nj + ps[1]] = 0.0
    at = b[0] * S.nj + b[1]
    more[at] += FL.INPAD
    if any(via_in_ball(S, pad, q, net.net_id, via) for q in net.pads if q is not pad):
        more[:] = OS.SHUT
        more[at] = 0.0
    return starts(S, b), more


def as_pair(x, P, N, gap=None):
    """legs P and N (Lanes) of a pair between the source and a part as one party (one_pairs.Pair); `gap` its own (gap_across), with the places it goes over at"""
    import fanout_from_plan
    import one_pairs
    pitch = planned(x.rules)[3]
    # (pairs.MAX_SEP by this bus's own spacing: several buses are laid in one process)
    walk, apart, most = [], x.pair_pitch, max(2.0 * pitch, x.pair_pitch + pitch)
    # (A LEG ALONE: today's rule starts a pair coupled, two vias dearer, where its legs would run UNCOUPLED_MM alone: so much a millimetre)
    single = FL.VIA / FL.UNCOUPLED_MM
    for e, (s, _st, _more) in enumerate(P.ends):
        R = s.R
        edge = s.edge if gap is None else gap.edges[e]
        qs = [divmod(int(c), s.nj) for c in edge]
        xy = [R.xy(q) for q in qs]
        out = [FL.NRMV[R.face(q)] for q in qs] if gap is None else [tuple(v if e == 0 else -v for v in gap.ways)] * len(qs)
        walk.append(one_pairs.Walk(s, apart, most, single, lambda i, j, xy=xy, out=out, e=e:
                                   FL.hand_sign(out[i], xy[i], xy[j], arriving=e == 1) if out[i] == out[j] else 0, edge, arriving=e == 1))
    leg = one_pairs.Leg(N.key, N.net, N.ends, N.num)
    # (two tracks as far apart as its legs run, in lanes of the pitch a passage is counted by: round_room.Beside)
    # (as far as today's plan wants the way out of a pair clear of what stands on the board: Fronts.pair_level)
    far = fanout_from_plan.PAIR_EXIT_REACH
    out = [lambda c, R=s.R, nj=s.nj: tuple(far * v for v in FL.NRMV[R.face(divmod(int(c), nj))]) for s, _st, _more in P.ends] if gap is None else None
    return one_pairs.Pair(P.key, P.net, P.ends, P.num, leg, walk, 1.0 + apart / pitch, out)


def leaving(x, S, search):
    """[one_leaving.Both]: the differential pairs that only leave the array of a side (`S` {ref: Side}), no bus's and with no pour: a leg of theirs is one
    ball there, a party of its own with a way on to find, the net's other pads none of them on a part of the search"""
    import one_leaving
    import pairs
    pitch, ids, got = planned(x.rules)[3], {n.name: i for i, n in x.pcb.nets.items() if n.name}, []
    for pr in pairs.on_board(x.pcb):
        nets = [ids.get(n) for n in pr]
        if None in nets or set(nets) & set(x.nid.values()):
            continue
        for s in S.values():
            its = [[a for a in s.agents if isinstance(a, OS.Agent) and a.net == n] for n in nets] if s.R.kind == 'bga' else ()
            if [len(v) for v in its] != [1, 1] or any(v[0].goal is not None or v[0].tie is not None or ('on', v[0].key) not in search.others for v in its):
                continue
            R, its = s.R, [v[0] for v in its]
            pads = {R.ball[p.pad_number]: p for p in R.pads}
            qs = [divmod(int(c), s.nj) for c in s.edge]
            xy, out = [R.xy(q) for q in qs], [FL.NRMV[R.face(q)] for q in qs]
            got.append(one_leaving.both([a.key for a in its], s, [lane_end(s, pads[a.key[1]], x.pcb.nets[a.net], x.rules['via_size']) for a in its], nets,
                                        [a.num for a in its], pitch, FL.VIA / FL.UNCOUPLED_MM,
                                        lambda i, j, xy=xy, out=out: FL.hand_sign(out[i], xy[i], xy[j]) if out[i] == out[j] else 0, out))
    return got


def whose(S, at):
    """the points that are one pin's alone, the lane's or the party's that leaves it: `at` {ball: its number}"""
    shut = getattr(S.R, 'shut', None)
    if not shut:
        return
    every = shut.shut()
    for b, num in at.items():
        for i, j in every - shut[b]:
            S.whose[i * S.nj + j] = num
    left = np.array([i * S.nj + j for i, j in every], np.int64)
    S.whose[left[S.whose[left] == 0]] = -1          # (a pin's nothing leaves: nobody's)


def to_pour(S, net):
    """[c]: what is left from a via of `net` on each point of side S to its pour, in vias' worth of track: nothing where it stands on it. None: it
    has no pour. Beside its pour, on another's, a via is joined to nothing yet: it has that way still to go (OS.On)"""
    R, nj = S.R, S.nj
    if net not in R.plane_nets:
        return None
    if net not in S.pour:
        ok = S.place(net)
        on = np.array([c for c in np.flatnonzero(ok) if R.on_plane(divmod(int(c), nj), net)], np.int64)
        left = np.zeros(S.n)
        if len(on) < ok.sum():
            xy = S.points()
            # (off the lattice altogether: as far as its nearest outline is)
            far, near = np.array(S.outline(net) if not len(on) else xy[on]), np.full(S.n, np.inf)
            for a, b in far:            # (one after another: from each of thousands of places to every point at once was a gigabyte)
                np.minimum(near, np.hypot(xy[:, 0] - a, xy[:, 1] - b), out=near)
            left = FL.STEP_MM * near if len(far) else left
            left[on] = 0.0
        S.pour[net] = left
    return S.pour[net]


def rim_of(x, s):
    """[row of lay, edge point] what a way that ends at side s's edge pays for the place, as a lane's own end does: SHUT where the lanes' route may
    not stand for what is on the board already -- legal by the rule and a hair inside that route's own bar, it is an end nobody can go on
    from --, what stands straight ahead of it, and the run on a plane's layer (off_planes)"""
    if not hasattr(x, 'rims'):
        x.rims = {}
    if s.name not in x.rims:
        R = s.R
        may = round_room.Beside(x.pcb, x.layers, *planned(x.rules), edge=board_rules.edge_clear(x.pcb), skip={R.ref},
                                nets=set(x.nid.values())).spare([s.xy(int(c)) for c in s.edge])[0] < 0
        at, ahead = [divmod(int(c), s.nj) for c in s.edge], AHEAD
        x.rims[s.name] = np.array([[(OS.SHUT if m else 0.0) + (ahead[x.front_at(R, L, q)] if x.front_at else 0.0) + FL.VIA * off_planes(x)[L][0]
                                    for m, q in zip(may[:, x.layers.index(L)], at)] for L in s.lay])
    return x.rims[s.name]


def lane_pads(x, S, bars, lines, legs):
    """THE PADS OF OTHER PARTS ON THE LANES' OWN NETS that are neither of the lane's ends, as parties: `legs` {leg: (its lane's key, 1 for a pair's second)}. One that sees its lane's
    sides by a track of its own (pad_agents) hangs on its lane (OS.Hang), however far on ground the search knows (pad_agents.ground); off it the track is laid blind, and what laying it saves is the
    via the steps after would need to come back to that lane: no farther there than that via is worth (rules.VIA_MM). Any other pad -- a drilled one too -- is a net that goes
    on elsewhere: for all of them the lane keeps ONE way out to a rim (OS.Out), and pays for that alone: what its end costs there, and how much farther off the pad that point is than
    the best. Not one under a lane's own ball that the via in it joins (via_in_ball), or one its own copper joins already"""
    import field_ties
    import lattice_array as RE
    got, cu = [], set(x.pcb.board_info.copper_layers or ())
    near = {}           # {a net: of its lanes, where it has several, by each other pad of it the one an end of which stands nearest}
    for l in x.legs:
        near.setdefault(x.nid[l], []).append(l)
    for l in x.legs:
        net = x.pcb.nets[x.nid[l]]
        for p in net.pads:
            if len(near[p.net_id]) > 1 and l != min(near[p.net_id], key=lambda k: min(math.hypot(b.global_x - p.global_x, b.global_y - p.global_y) for b in x.pads[k])):       # noqa: B023
                continue
            on = [q for q in p.layers if q in cu]
            if p.component_ref in S or not on or field_ties.joined(x.pcb, p) \
                    or any(via_in_ball(S[b.component_ref], b, p, p.net_id, x.rules['via_size']) for b in x.pads[l]):
                continue
            got.append((l, p, on[0] if len(on) == 1 and not p.drill else None))
    if not got:
        return []
    xy = {s: [s.xy(c) for c in range(s.n)] for s in S.values()}
    copper = board_copper(x, S, [(p.global_x, p.global_y) for _l, p, _L in got])
    cast = [(S[R.ref], bars) + tuple(np.asarray(v) for v in lines[R.ref]) for R in x.Rs]
    known, away = PA.ground([FL.box_of(R) for R in x.Rs]), collections.defaultdict(list)
    walled = {k for R in x.Rs for k in getattr(R, 'far_keep', None) or ()}           # (the pads the field laid before this one walled in: no later step reaches them)
    out = []
    for l, p, L in got:
        at, name, ways, reach = (p.global_x, p.global_y), f'{p.component_ref}.{p.pad_number}', [], {}
        sides = [S[b.component_ref] for b in x.pads[l]]
        for s in dict.fromkeys(sides):
            reach[s] = np.full(s.n, OS.SHUT)
            may = np.flatnonzero(PA.outside(at, xy[s], known) < rules.VIA_MM) if L is not None else np.zeros(0, int)
            for q, turn, more in PA.each_way(copper, at, np.array(xy[s])[may], p.net_id, L):
                c = int(may[q])
                reach[s][c] = FL.STEP_MM * (max(0.0, RE.pad_gap(p, xy[s][c], far=np.inf)) + more)
                ways.append((float(reach[s][c]), s, c, None, xy[s][c], (), turn))
        if not ways:
            away[l].append(p)
            continue
        ways.sort(key=lambda t: (t[0], sides.index(t[1]), t[2]))
        end = min((0, 1), key=lambda e: float(reach[sides[e]].min()))
        # (...or by a later step, round what stands there: two vias more than straight, as a ball's way to its pad close by is priced, targets)
        round_ = None if name in walled else {s: FL.STEP_MM * np.maximum(0.0, np.hypot(*(np.array(xy[s]) - at).T) - RE.pad_reach(p)) + 2 * FL.VIA for s in dict.fromkeys(sides)}
        out.append(OS.Hang(('pad', name), p.net_id, ways, L, at, cast, min(s.pitch for s in S.values()) / 2, *legs[l], end, reach, round_))
    print(f'  ONE SEARCH: pads on the lanes\' own nets, each to hang on its lane: {", ".join(a.key[1] for a in out)}'
          + ('; elsewhere, a way out kept for the steps after: ' + ', '.join(f'{x.pcb.nets[x.nid[l]].name} ({", ".join(p.component_ref for p in ps)})' for l, ps in away.items()) if away else ''),
          flush=True)
    for l, ps in away.items():
        sides, reach = [S[b.component_ref] for b in x.pads[l]], {}
        far = {s: FL.STEP_MM * np.min([np.hypot(*(np.array([xy[s][c] for c in s.edge]) - (p.global_x, p.global_y)).T) for p in ps], axis=0) for s in dict.fromkeys(sides)}
        low = min(float(v.min()) for v in far.values())
        for s, v in far.items():
            reach[s] = np.full((s.nl, s.n), OS.SHUT)
            reach[s][:, s.edge] = np.minimum(v - low + rim_of(x, s), OS.SHUT)
        end = min((0, 1), key=lambda e: float(far[sides[e]].min()))
        out.append(OS.Out(('out', x.pcb.nets[x.nid[l]].name), x.nid[l], reach, cast, min(s.pitch for s in S.values()) / 2, *legs[l], end))
    return out


def board_copper(x, S, at, width=None):
    """what a track (`width` mm; None: the field's) clears on the board (pad_agents._Copper), wherever the sides `S` and the points `at` lie"""
    every = [s.xy(c) for s in S.values() for c in (0, s.n - 1)] + list(at)
    return PA._Copper(x.pcb, x.rules if width is None else {**x.rules, 'fan_track': width}, (min(q[0] for q in every), min(q[1] for q in every), max(q[0] for q in every), max(q[1] for q in every)))


def walks(x, S, a, copper):
    """OS.Pad's `on` for pad `a` of another part (pad_agents): the sides whose lattice runs on its layer, the points beside it a track of its own gets to -- no
    farther than two steps beyond the nearest, for from there it walks --, by which turns, and where a via of its net may stand"""
    import lattice_array as RE
    got, (ref, n) = {}, a.key.rsplit('.', 1)
    pad = next(p for p in x.pcb.footprints[ref].pads if p.pad_number == n and p.net_id == a.net)
    out = RE.pad_reach(pad)
    for s in S.values():
        r = s.row.get(a.layer, s.nl)
        if r >= s.nl:
            continue
        ok, left = s.place(a.net), to_pour(s, a.net)
        xy = s.points()
        d = np.hypot(*(xy - a.at).T)
        step = s.pitch
        cand = np.flatnonzero((d < out + 6 * max(step, x.rules['clearance'])) & (s.go[:, r].reshape(4, -1).min(0) < OS.NONE))
        gap, turns = {}, collections.defaultdict(list)
        for q, turn, more in PA.each_way(copper, a.at, xy[cand], a.net, a.layer) if len(cand) and ok.any() else ():
            c = int(cand[q])
            gap[c] = max(0.0, RE.pad_gap(pad, tuple(xy[c]), far=np.inf)) + more
            turns[c].append(turn)
        if not gap:
            continue
        near, far = np.full(s.n, OS.SHUT), min(gap.values()) + 2 * step + 1e-6
        for c, g in gap.items():
            if g <= far:
                near[c] = FL.STEP_MM * g
        got[s] = near, np.where(ok, 0.0 if left is None else left, OS.SHUT), FL.STEP_MM * np.maximum(0.0, d - out), turns
    return got


def via_of_own(R):
    """the numbers of part R's own balls and pins that are to have a via of their own, out on their own layer no more (lattice_group.solve's `own`)"""
    return {k.split('.', 1)[1] for k in getattr(R, 'far_keep', None) or () if k.split('.', 1)[0] == R.ref}


def tie_net(x, S, n, pads):
    """{side: OS.Tie} of net `n`, which no pour joins: on every side of an array where two of its parties stand, balls and pads of other parts (`pads`), its balls
    told so. (One alone has nobody to hang on: its via first, and the way on from there when the lanes stand)"""
    out = {}
    for s in S.values():
        balls = [a for a in s.agents if a.net == n]
        its = {a.key[1] for a in pads if isinstance(a, OS.Pad) and a.net == n and any(w[1] is s for w in a.ways)}
        if s.joins or not balls or len(balls) + len(its) < 2:
            continue
        R, at = s.R, {a.key[1] for a in balls}
        q = np.array([(p.global_x, p.global_y) for p in x.pcb.nets[n].pads if not (p.component_ref == R.ref and R.ball.get(p.pad_number) in at)
                      and f'{p.component_ref}.{p.pad_number}' not in its]).reshape(-1, 2)
        e = np.array([s.xy(int(c)) for c in s.edge])
        run = FL.STEP_MM * np.hypot(e[:, None, 0] - q[None, :, 0], e[:, None, 1] - q[None, :, 1]).min(axis=1) if len(q) else np.zeros(len(e))
        out[s] = OS.Tie(s, run + rim_of(x, s), not len(q), FL.STEP_MM)
        own = via_of_own(R)
        own = {R.ball[p.pad_number] for p in R.pads if p.pad_number in own}
        for a in balls:
            a.tie, a.flat = out[s], a.key[1] not in own
    return out


def pads_of(x, S, bars, lines):
    """THE PADS OF OTHER PARTS in the sides' areas (`S` {ref: Side}) whose net is no lane's, as parties (OS.Pad), each with its ways at every
    side it stands in (pad_agents) -- and, where their net has no pour, or one that a via here may stand beside, of each of its pieces the way on (OS.On). [party], those the board as it stands
    leaves no way at all told: they are the later steps'"""
    lanes, got, ways, parties = set(x.nid.values()), {}, collections.defaultdict(list), {}         # (`parties` {whose place one is: them in order}: said once)
    for R in x.Rs:
        s, nj, by, may, point = S[R.ref], S[R.ref].nj, collections.defaultdict(list), {}, list(range(S[R.ref].n))         # (`point`: each one's number there once, not once a way)
        for a in s.agents:
            if isinstance(a, OS.Agent) and a.net and a.goal is None:
                n = np.flatnonzero(a.walk if a.walk is not None else 0) if s.joins else [v for _x, _t, v, _n in a.choices if v is not None]
                by[a.net].append((a.key, [divmod(int(c), nj) for c in n]))

        def valid(p, net):
            if net not in may:
                may[net] = s.place(net)
            return bool(may[net][p[0] * nj + p[1]])

        def left(p, net):
            got = to_pour(s, net)
            return 0.0 if got is None else float(got[p[0] * nj + p[1]])
        for a in PA.pad_agents(x.pcb, R, x.rules, lanes, valid, by, FL.STEP_MM, FL.VIA):
            got.setdefault(a.key, a)
            # (the price of the track alone: whether a via more is one is the search's to say)
            w = ways[a.key]
            for bs in {t[3] for t in a.places} - parties.keys():
                parties[bs] = tuple(sorted(bs, key=str))
            w += [(p - (0.0 if bs else FL.VIA) + left(q, a.net), s, point[q[0] * nj + q[1]], None, xy, parties[bs], v) for p, q, xy, bs, v in a.places]
            w += [t for t in [(p, None, None, ('pad', k2), None, (), v) for p, k2, v in a.ties] + [(p, None, None, None, xy, (), v) for p, xy, v in a.barrels] if t not in w]
    cast = [(S[R.ref], bars) + tuple(np.asarray(v) for v in lines[R.ref]) for R in x.Rs]
    # (a pad with no way, or tied to such alone, is no party)
    live = {k for k, w in ways.items() if any(t[3] is None for t in w)}
    while True:
        more = {k for k, w in ways.items() if k not in live and any(t[3] is not None and t[3][1] in live for t in w)}
        if not more:
            break
        live |= more
    on = {k: walks(x, S, a, copper) for copper in (board_copper(x, S, [a.at for a in got.values()]),) for k, a in bus_events.ticking(got.items())} if got else {}
    live |= {k for k, w in on.items() if w}
    out, dead = [], sorted(set(ways) - live)
    for k in sorted(live):
        a = got[k]
        w = sorted(((p, s, c, o, xy if o is None else got[o[1]].at, bs, v) for p, s, c, o, xy, bs, v in ways[k] if o is None or o[1] in live),
                   key=lambda t: (t[0], str(t[3]), -1 if t[2] is None else t[2]))
        out.append(OS.Pad(('pad', k), a.net, w, a.layer, a.at, cast, min(s.pitch for s in S.values()) / 2, on=on[k]))
    here = collections.defaultdict(list)
    for a in [a for s in S.values() for a in s.agents] + out:
        here[a.net].append(a.key)
    beside = {n for s in S.values() for n, left in s.pour.items() if left.any() and n in here}
    # (...and of the balls whose net has no pour and goes on elsewhere, whether a pad of it stands near or not: a ball's via with every way from it shut is
    # as open as one without a via, and nobody saw it before the field was drawn)
    on_ = {a.net for s in S.values() for a in s.agents if isinstance(a, OS.Agent) and a.net and a.goal is None and a.net not in lanes
           and a.net not in s.R.plane_nets and len(x.pcb.nets[a.net].pads) > 1}
    for n in sorted({got[k].net for k in live if not got[k].poured} | on_ | beside):
        whole, run = len(here[n]) == len(x.pcb.nets[n].pads), {}
        ties = {} if n in beside else tie_net(x, S, n, out)
        for R in x.Rs:
            # (as a lane's end it is priced by the way that is left: it leaves by the side its net goes on to)
            s = S[R.ref]
            at = {a.key[1] for a in s.agents if a.net == n}
            q = np.array([(p.global_x, p.global_y) for p in x.pcb.nets[n].pads if not (p.component_ref == R.ref and R.ball.get(p.pad_number) in at)
                          and ('pad', f'{p.component_ref}.{p.pad_number}') not in here[n]]).reshape(-1, 2)
            e = np.array([s.xy(int(c)) for c in s.edge])
            if n in beside:
                # (out of the part, and a via there on to its pour)
                run[s] = to_pour(s, n)[s.edge] + FL.VIA + rim_of(x, s)
                continue
            run[s] = FL.STEP_MM * np.hypot(e[:, None, 0] - q[None, :, 0], e[:, None, 1] - q[None, :, 1]).min(axis=1) if len(q) else np.zeros(len(e))
            run[s] = run[s] + rim_of(x, s)
        # (a ball that is tied has its way on in its own: Tie)
        ons = [OS.On(('on', k), n, k, run, whole) for k in here[n] if not (k[0] in S and S[k[0]] in ties)]
        for o in ons:
            o.tie = ties
        out += ons
    if dead:
        print('  ONE SEARCH: pads of other parts with no way to a via of their net on the board as it stands -- left to the steps after: '
              + ', '.join(f'{k} ({x.pcb.nets[got[k].net].name})' for k in dead), flush=True)
    return out


def agents_of(S, first=(), goals=None, lanes=(), own=()):
    """the parties of side S that are no lane. EACH BALL AND PIN BY ITSELF: a via on any place beside it (its pattern's place
    cheapest; one where a via of its net stands costs no new one: two pins share it so), on or in its pad where one fits, or on a tie to
    a neighbour of its net that has one, or a via on any place it can walk to on its own layer -- or, of a net with no pour and
    no rail and not in `first` (balls whose net's first join is one via), out on its own layer. `goals` {ball: Goal}: one with a pad of its net close by runs there; else its via leaves that pad one to find (a via more).
    `lanes`: the balls that are ends of lanes (across_parts). `own`: those that are to have a via of their own (lattice_group.solve's `own`): out on their own layer they do not go"""
    R, nj, V, goals = S.R, S.nj, FL.VIA, goals or {}
    at = lambda q: q[0] * nj + q[1]         # noqa: E731
    depth = lambda b: float(min(b[0], b[1], S.ni - 1 - b[0], nj - 1 - b[1])) / R.m       # noqa: E731
    out = []
    # (those the bare array gives no via place: prepare's own ways out, found again here)
    cut = {R.cutout[k]: R.others[k][0] for k in R.cutout if k in R.routes}
    for k in [k_ for k_ in R.routes if k_[0] == '#']:
        FL.rip(R, k)
    balls = dict(R.sup)         # (one the array's own plan calls cut off on the bare part, R.un0, is a party like the rest)
    if S.joins:
        # (READ PLAINLY: a pin of a net with a pour, a rail's, starts anywhere in its pad and walks to a place for a via of its net, or
        # to copper of its net that stands; nothing is offered beside a point fixed for it, there is none)
        cut = {b: n for b, n in cut.items() if n not in rails_(R)}
    balls.update(cut)
    rails = rails_(R)
    num = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
    for b, net in balls.items():
        if b in lanes:
            continue
        ch, left = [], to_pour(S, net)
        more = 0.0 if left is None else left            # (a via beside its net's pour has the way to it still to go)
        goal = goals.get(b)
        pin = S.joins and (net in R.plane_nets or net in rails)
        if b not in cut and not pin:
            usual = R.pat_site(b)
            for p in FL.sites_of(R, b) + ([b] if b in R.inpad else []):
                if 0 <= p[0] < S.ni and 0 <= p[1] < nj:
                    ch.append((V + (0.0 if p == usual else FL.PAT) + (FL.PAT if p == b else 0.0) + (0.0 if left is None else float(left[at(p)])), (), at(p), None))
            for a, d in FL.ORTH if R.kind == 'bga' else ():
                nb = (b[0] + 2 * R.m * a, b[1] + 2 * R.m * d)
                if balls.get(nb) != net:
                    continue
                for i, mid in enumerate(FL.strap_ways(R, b, a, d)):
                    line = [b, *mid, nb]
                    if all(q in R.free[R.pad_layer] for q in mid) and not (i and any(t in R.cut[R.pad_layer] for t in zip(line, line[1:]))):
                        ch.append((V + 2 * FL.PAT + 2 * R.m * R.step + (i > 0) * R.step, tuple((0, at(q)) for q in mid), None, (R.ref, nb)))
        by = S.place(net)
        if goal is not None:
            # (or a strap to a neighbour of its net that runs there: all it costs is its track)
            ch, by = [(x - V, tr, v, nb) for x, tr, v, nb in ch if nb is not None], by if goal.end is not None or goal.theirs else None
            by = by if by is None or goal.room is None else by & goal.room
        elif ch:
            by = by.copy()
            by[[v for _x, _t, v, _n in ch if v is not None]] = False           # (a place beside it: the choice above)
        flat = goal is not None or num[b] not in own and (b in cut or (net not in R.plane_nets and net not in rails and num[b] not in first))
        st = starts(S, b)
        if pin:
            line = [at(q) for q in R.pad_line(num[b])]
            st += [(c, 0.0, line[:i], []) for i, c in enumerate(line) if i]
        out.append(OS.Agent((R.ref, b), net, S, ch, flat=flat, start=st, serves=(b,), depth=depth(b), goal=goal, walk=by, more=more))
    S.agents = out


def shut_in(S):
    """the parties of a side that have no way though nothing stands: the board's own copper shuts them in"""
    out = []
    for a in S.agents:
        if not a.start or any(v is not None and S.place(a.net)[v] for _x, _t, v, n_ in a.choices if n_ is None):
            continue
        T = np.zeros((1, S.n))
        T[0][(S.whose != 0) & (S.whose != a.num)] = OS.SHUT
        d = S.reach(a.start, T, None, one=True)[0]
        if not ((a.flat and bool((d[S.edge] < OS.SHUT).any())) or (a.walk is not None and bool((d[a.walk] < OS.SHUT).any()))):
            out.append(a)
    return out


def rails_(R):
    """the nets of part R's supply pins: a ball array has none named"""
    return getattr(R, 'supply_nets', ())


def told(S, search):
    """what the search chose for the balls of side S and the pads of other parts that hang on it, as it is drawn (lattice_ends.serve,
    supply_copper): the plan (the vias, each ball's via or the ball it is tied to, the balls left), and the pads' copper [(pad, net, layer, [(x, y)] its track from its
    middle on, the place of a via of its own at the end of that or None, whether the board has a barrel there -- of one that hangs on a lane, the lane's pin
    here (number, x, y, half its copper, layer))] and ways on [(net, points)]"""
    R, nj = S.R, S.nj
    pt = lambda c: divmod(int(c), nj)       # noqa: E731
    vnet, own = {}, {}
    for a in S.agents:
        w = search.way.get(a.key)
        if w is None or w[4] is not None or a.key[1] not in R.sup:
            continue
        b = a.key[1]
        if w[2] is not None:
            vnet[pt(w[2])], own[b] = a.net, pt(w[2])
        elif w[3] is not None:
            own[b] = w[3][1]
    pads, ons = [], []
    for k, a in search.others.items():
        w = search.way.get(k)
        if w is None:
            continue
        if isinstance(a, OS.On) and w[4] is not None and w[7][0] is S:
            ons.append((a.net, [(S.rows[r], pt(c)) for r, c in w[4]]))
        if isinstance(a, OS.Pad):
            if isinstance(a, OS.Hang) and w[6] == a.later:
                continue                # (left to the later steps: nothing of it is drawn)
            s, v, o = a.ways[w[6]][1:4]
            if type(a) is OS.Pad and len(w) > 7:
                # (its first piece, its track along the lattice, its via: where that stands one more track, of no length)
                if s is S:
                    mine = k == min(search.vias(s, w[2], a.net), key=lambda j: (isinstance(search.others.get(j), OS.Pad), str(j)))
                    pads.append((k[1], a.net, a.layer, a.track(w[6]), None, False))
                    pads.append((k[1], a.net, a.layer, [tuple(S.xy(w[2]))], pt(w[2]) if mine else None, False))
                    ons.append((a.net, [(S.rows[r], pt(c)) for r, c in w[7][1]]))
                continue
            if isinstance(a, OS.Hang) and s is S and w[7] is not None:
                ons.append((a.net, [(S.rows[r], pt(c)) for r, c in (w[7][1][::-1] if isinstance(a, OS.Out) else w[7][1])]))
            if isinstance(a, OS.Out):
                continue
            v = None if isinstance(a, OS.Hang) and w[2] is None else v
            if s is S or s is None and S is search.sides[0]:
                # (its via its own where no ball or pin stands on it, and of two pads on one the first's)
                mine = v is not None and k == min(search.vias(s, v, a.net), key=lambda j: (isinstance(search.others.get(j), OS.Pad), str(j)))
                stands = v is None and o is None
                if isinstance(a, OS.Hang):
                    p = next(p for p in S.R.pads if p.net_id == a.net)
                    stands = (p.pad_number, p.global_x, p.global_y, min(p.size_x, p.size_y) / 2, S.R.pad_layer)
                pads.append((k[1], a.net, a.layer, a.track(w[6]), pt(v) if mine else None, stands))
    # (one let out by a way of its own is not left: write_back lays that way)
    out = {a.key[1] for a in S.agents for w in (search.way.get(a.key),) if w is not None and w[4] is not None}
    return (vnet, own, sorted(b for b in R.sup if b not in own and b not in out)), pads, ons


def held(S, search):
    """({(x, y): the place there} of the vias the pads hang on, {place: the net whose pads' copper keeps every other net's via off it; 0: of two})"""
    at, shut, nj = {}, {}, S.nj
    for k, a in search.others.items():
        w = search.way.get(k)
        if not isinstance(a, OS.Pad) or w is None:
            continue
        s, v, _o, to = a.ways[w[6]][1:5]
        if type(a) is OS.Pad and len(w) > 7:
            v, to = w[2], tuple(s.xy(w[2]))
        if s is S and not (isinstance(a, OS.Hang) and w[2] is None):
            at[to] = divmod(int(v), nj)
        for s2, (_t, _v, net, (_st, sv), _h) in search.cu[k][0]:
            if s2 is S:
                for c in sv.tolist():
                    p = divmod(c, nj)
                    shut[p] = net if shut.get(p, net) == net else 0
    return at, shut


def shut_outside(x, S, search, stands, reach=2.0):
    """[the balls let out FLAT to their part's edge, no pad of their net close by, whom nothing laid later can reach]: from the end of their way, on that layer, past
    the lanes' ways between the parts and all else that stands, no place for a via within `reach` mm; `stands` (round_room.Beside) the board's. The lanes' route knows nothing of such a ball: it runs its
    lanes either side of the way out and others beneath it"""
    out, (trk, clr, grid, _pitch) = [], planned(x.rules)
    more, lines = (x.rules['via_size'] - trk) / 2, [(*q, trk, L) for L, (seg, *_whose) in search.laid().items() for q in seg.tolist()]
    for R in x.Rs:
        s, box = S[R.ref], FL.box_of(R)
        its = [(a, search.way[a.key]) for a in s.agents if a.flat and a.goal is None and search.way.get(a.key) is not None and not (a.tie is not None and a.tie.whole)]
        its = [(a, w) for a, w in its if w[4] is not None and w[2] is None and w[3] is None and w[5] is None]
        if not its:
            continue
        on = [(k, net, tr, v) for k, (cus, _p) in search.cu.items() for s2, (tr, v, net, *_sh) in cus if s2 is s]
        for a, w in its:
            r, e = w[4][-1]
            at = np.array(s.xy(int(e)), float)
            near = lambda c: np.abs(np.subtract(s.xy(int(c)), at)).max() < reach + 1.0        # noqa: E731,B023
            B = stands.plus(vias=[(*s.xy(int(v)), x.rules['via_size']) for k, net, _t, v in on if v is not None and net != a.net and near(v)],
                                        tracks=lines + [(*s.xy(int(c)), *s.xy(int(c)), trk, s.rows[r2]) for k, net, tr, _v in on if net != a.net and k != a.key for r2, c in tr if near(c)])
            # (who comes as far as the rim of what is looked at has a way on)
            if not round_room.On(B, at, s.rows[r], more, 2 * grid, reach, grid / 2, lambda q, b=box: (q[..., 0] > b[0]) & (q[..., 0] < b[2]) & (q[..., 1] > b[1]) & (q[..., 1] < b[3])).on():
                out.append(a)
    return out


def way_laid(search, k, w, first):
    """{layer: [(x, y)] its turns} of the way w of lane k between the parts as the search laid it -- through the places it chose to pass, where that is not the
    shortest there is --, of a pair's `first` leg or its second"""
    legs = search.between(k, w) if first else list(zip(w[5]['on'], search.second(k, w)))
    return {L: [tuple(map(float, q)) for q in pts] for L, pts in legs}


def write_back(S, search, names, across={}):
    """the ways chosen on side S put on its array as today keeps them: each lane's route (`names` {its name: (the lane's or its pair's key, which end)}), each
    ball let out on its own layer a way of its own (R.others, R.cutout), the kept places the others' vias. `across` {a lane between two parts: (its or its pair's
    key, which end, its ball here, its net)}: each such ball let out by the way the search gave it, and from the first of the two parts on to the other's edge.
    [the balls so let out]"""
    R, nj = S.R, S.nj
    pt = lambda c: divmod(int(c), nj)       # noqa: E731
    out = []
    num = {R.ball[p.pad_number]: p for p in R.pads}
    for nm, (k, e) in names.items():
        w = search.way.get(k)
        if w is None:
            continue
        pts, v = (w[2] if nm == k else w[5]['leg'][0])[e]
        ps = [(S.rows[r], pt(c)) for r, c in pts]
        r = {'cost': w[0], 'pts': ps, 'via': None if v is None else pt(v), 'exit': ps[-1], 'tip': w[5]['tip'],
             'hung': {(S.rows[r_], pt(c)) for h in search.hang(k) if isinstance(search.others[h], OS.Hang) and search.way[h][6] != search.others[h].later for s, r_, c in (search.way[h][8],)
                      if s is S and search.others[h].leg == (nm != k)}}
        if e == 1 and w[5]['thru'] is not None:
            # (its copper goes on, under the part in front, to that part's near face: the lane's end)
            t, way, _i, o = w[5]['thru']
            q = [t.side.xy(c) for _r, c in way]
            r['under'] = {'part': t.ref, 'at': w[3][1], 'line': t.line(o, w[4][1], w[1][1])[::-1] + q[::-1], 'out': tuple(np.sign(np.subtract(q[0], q[1])))}
        if e == 1:
            r['way'] = way_laid(search, k, w, nm == k)
        net = (search.lanes[k] if nm == k else search.lanes[k].leg).net
        if net in search.shared:
            r['line'] = net             # (another lane of its line may stand on the same points: lattice_ends.put)
        FL.put(R, nm, r)
    stub, let = {}, {}
    for a in S.agents:
        w = search.way.get(a.key)
        if w is None:
            continue
        b = a.key[1]
        if w[4] is not None:
            let[b] = a.net
        elif w[2] is not None:
            stub[b] = (a.net, pt(w[2]))
    had = {}
    run = {}
    for nm, (k, e, b, net) in across.items():
        w = search.way.get(k)
        if w is None:
            continue
        pts, v = (w[2] if nm == k else w[5]['leg'][0])[e]
        ps, on = [(S.rows[r], pt(c)) for r, c in pts], []
        if e == 0:
            # (over to the other part's edge, by where it turns)
            on = way_laid(search, k, w, nm == k)[w[1][0]][1:]
        run[b] = net, {'cost': w[0], 'pts': ps, 'via': None if v is None else pt(v), 'exit': ps[-1], 'on': on, 'end': None, 'end_of': e,
                       'mate': None if w[5].get('leg') is None else next(n2 for m2, (k2, e2, _b, n2) in across.items() if k2 == k and e2 == e and m2 != nm)}
    FL.let_out(R, {**{b: n for b, n in let.items() if '#%d.%s' % (n, num[b].pad_number) not in R.others}, **{b: t[0] for b, t in run.items()}})
    for b, (net, r) in run.items():
        FL.put(R, '#%d.%s' % (net, num[b].pad_number), r)
    deep = {}
    for b in let:
        w, n_ = search.way[(R.ref, b)], 0
        while w is not None and w[3] is not None and n_ <= len(let):
            w, n_ = search.way[w[3]], n_ + 1
        deep[b] = n_                # (how many ways stand between it and a via: each after the one it ends on)
    for b, net in sorted(let.items(), key=lambda t: deep[t[0]]):
        w, a = search.way[(R.ref, b)], search.others[(R.ref, b)]
        ps = [(S.rows[r], pt(c)) for r, c in w[4]]
        if S.joins:
            # (a pin's way, as far as no other's of its net has been: today's arrays keep one owner a point. The last step on to that
            # copper is drawn)
            n_ = next((i for i, p in enumerate(ps) if i and had.get(p) == net), len(ps))
            on_ = [R.xy(ps[n_][1])] if n_ < len(ps) else [] if w[5] is None else a.goal.drawn(w[5])
            ps = ps[:n_]
            had.update((p, net) for p in ps)
            via = None if w[2] is None or n_ < len(ps) else pt(w[2])
            FL.put(R, '#%d.%s' % (net, num[b].pad_number), {'cost': w[0], 'pts': ps, 'via': via, 'exit': ps[-1], 'on': on_,
                                                            'end': a.goal.end if a.goal is not None and via is not None else None})
            out.append(num[b].pad_number)
            continue
        if a.tie is not None and w[5] is None:
            # (as far as nobody else's of its net has been, today's arrays keeping one owner a point: the step on to that copper, or on to a bare pad, is drawn)
            tail = len(w[6])
            n_ = next((i for i, p in enumerate(ps) if i and had.get(p) == net), len(ps) - tail if tail or w[3] is None or len(ps) < 2 else len(ps) - 1)
            on_ = [R.xy(ps[n_ + tail - 1 if tail and n_ == len(ps) - tail else n_][1])] if n_ < len(ps) else []
            had.update((p, net) for p in ps[:n_])
            v_ = None if w[2] is None or pt(w[2]) not in {p for _L, p in ps[:n_]} else pt(w[2])
            FL.put(R, '#%d.%s' % (net, num[b].pad_number), {'cost': w[0], 'pts': ps[:n_], 'via': v_, 'exit': ps[n_ - 1], 'on': on_, 'end': None})
            out.append(num[b].pad_number)
            continue
        FL.put(R, '#%d.%s' % (net, num[b].pad_number), {'cost': w[0], 'pts': ps, 'via': None if w[2] is None else pt(w[2]), 'exit': ps[-1],
                                                        'on': [] if w[5] is None else a.goal.drawn(w[5]),
                                                        'end': a.goal.end if a.goal is not None and w[2] is not None else None})
        out.append(num[b].pad_number)
    match = {}
    for it in R.resv.items:
        net, b0 = it
        s = next((p for b, (n_, p) in sorted(stub.items(), key=lambda t: (t[0] != b0, str(t[0]))) if n_ == net and p in R.resv.items[it] and p not in match
                  and (b == b0 or R.sup.get(b) == net)), None)
        if s is not None:
            match[s] = it
    R.resv.match = match
    plan, pads, ons = told(S, search)
    R.told = (plan, pads, ons, *held(S, search), {a.key[1]: [pt(c) for _r, c in w[1]] for a in S.agents for w in (search.way.get(a.key),)
                                                  if w is not None and w[4] is None and w[3] is not None})
    return out


def box_runs(P, Q, boxes, marks=()):
    """[p, q]: how far it is from each point of P to each of Q outside every box (x0, y0, x1, y1): straight, or round the corners;
    and for each box of `marks` [p, q]: does that way pass through it"""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    e = 1e-6

    def misses(U, V, box, e):
        """[u, v]: the straight between them passes no inner point of the box"""
        x0, y0, x1, y1 = box
        shape = len(U), len(V)
        d = V[None, :, :] - U[:, None, :]
        t0, t1, miss = np.zeros(shape), np.ones(shape), np.zeros(shape, bool)
        for ax, lo, hi in ((0, x0 + e, x1 - e), (1, y0 + e, y1 - e)):
            c, dd = np.broadcast_to(U[:, None, ax], shape), d[:, :, ax]
            flat = np.abs(dd) < 1e-12
            miss |= flat & ~((c > lo) & (c < hi))
            with np.errstate(divide='ignore', invalid='ignore'):
                ta, tb = (lo - c) / dd, (hi - c) / dd
            t0 = np.where(flat, t0, np.maximum(t0, np.minimum(ta, tb)))
            t1 = np.where(flat, t1, np.minimum(t1, np.maximum(ta, tb)))
        return miss | (t1 - t0 <= 1e-9)

    def leg(U, V):
        ok = np.ones((len(U), len(V)), bool)
        for b in boxes:
            ok &= misses(U, V, b, e)
        far = np.hypot(V[None, :, 0] - U[:, None, 0], V[None, :, 1] - U[:, None, 1])
        return np.where(ok, far, np.inf), np.array([~misses(U, V, b, 0.0) for b in marks], bool).reshape(len(marks), len(U), len(V))
    C = np.array([q for x0, y0, x1, y1 in boxes for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])
    (cc, hc), (pc, hp), (cq, hq), (out, hit) = leg(C, C), leg(P, C), leg(C, Q), leg(P, Q)
    for k in range(len(C)):
        x = cc[:, k:k + 1] + cc[k:k + 1, :]
        new = x < cc - 1e-9
        cc, hc = np.where(new, x, cc), np.where(new, hc[:, :, k:k + 1] | hc[:, k:k + 1, :], hc)
    pcc, hpc = np.full(pc.shape, np.inf), np.zeros(hp.shape, bool)
    for k in range(len(C)):
        x = pc[:, k:k + 1] + cc[k:k + 1, :]
        new = x < pcc - 1e-9
        pcc, hpc = np.where(new, x, pcc), np.where(new, hp[:, :, k:k + 1] | hc[:, k:k + 1, :], hpc)
    for k in range(len(C)):
        x = pcc[:, k:k + 1] + cq[k:k + 1, :]
        new = x < out - 1e-9
        out, hit = np.where(new, x, out), np.where(new, hpc[:, :, k:k + 1] | hq[:, k:k + 1, :], hit)
    return np.where(np.isfinite(out), out, OS.SHUT), hit


def behind(RW, ref, part, L):
    """the place in the bus's order where the straight way, along the trunk, to an end of part `ref` (RoundWays.part's) passes under a part that
    stands in front of it, or nan: it ends at a front itself, none stands there, or one that is not open on layer L"""
    G, (px, py) = RW.G, part[2]
    if part[1] == 0:
        return np.nan
    over = [r for r in RW.refs if r != ref and G.boxes[r][1] < py < G.boxes[r][3] and G.boxes[r][2] < px]
    if not over or any(L not in G.open[r] for r in over):
        return np.nan
    return G.order(G.s((min(G.boxes[r][0] for r in over), py)), RW.cut)


def solid_ground(kinds):
    """the layers no lane enters while the lanes of a bus settle, of `kinds` {layer: 'gnd' | 'pwr' | '-'} (route_layers.plane_kinds): SOLID GROUND. A
    RAILS' LAYER, 'pwr', is not one: a pour of rails is cut and flows round, at a lane's price for it (ways_on: `plane`). None where every
    layer is a plane's"""
    return frozenset(L for L, k in kinds.items() if k == 'gnd') if '-' in kinds.values() else frozenset()


def planes(x):
    """{layer: (flat, a mm)} what the lanes' route charges a run on a plane's layer, in vias (route_layers); x.ground: the layers of solid ground, x.poured: those of any plane; x.short: the same for a
    net that is no lane (off_planes)"""
    if getattr(x, 'plane', None) is None:
        kinds = route_layers.plane_kinds(x.pcb, x.layers)
        x.ground, x.poured = solid_ground(kinds), frozenset(L for L, k in kinds.items() if k != '-') if '-' in kinds.values() else frozenset()
        one = any(k == '-' for k in kinds.values())             # (every layer a plane's: none to keep the lanes off)
        inner = route_layers.inner_signal(kinds)
        x.plane = {L: (one * (route_layers.gnd_run_vias(inner) if k == 'gnd' else route_layers.pwr_run_vias(inner) if k == 'pwr' else 0.0),
                       one * bool(inner) * (route_layers.pwr_vias_per_mm() if k == 'pwr' else 0.0)) for L, k in kinds.items()}
        x.short = x.plane if inner else dict.fromkeys(x.plane, (0.0, 0.0))
    return x.plane


def off_planes(x):
    """what A NET THAT IS NO LANE pays for a run on a plane's layer, as `planes`: where it runs on to a pad close by and where it leaves its part for a later step to take up
    (rim_of) -- what a lane pays, where an inner layer carries no plane. Laid at its length alone, two such ways on a split supply layer cut the core's island and another's in
    two, their loads off the balls, and fifteen others had 340 mm of the ground planes. Where every inner layer is a plane's, nothing: it had the outer layers alone to go to,
    took the lanes' room there, and lanes and the later steps' nets went onto the planes for it: on five finished boards 150 mm more signal track there than without, and 24 vias"""
    planes(x)
    return x.short


def ways_on(x, B):
    """WHAT THE WAYS FROM THE SOURCE'S EDGE POINTS TO THOSE OF PART B COST, in vias, in the order of `rim`: ({layer: [a, b] the length of the
    way there is past what stands on that layer (lane_ways), SHUT where there is none}, {layer: [a, b] what the lanes' route charges a lane
    for running there: within a small part's reach, whole_ctx.passive_regions, and on a plane's layer, route_layers.plane_kinds},
    lane_ways.Between, ({edge point: its place} of the source, of B)). Read once a bus and part"""
    if getattr(x, 'lane_ways', None) is None:
        x.way_to = {}
        trk, clr, grid, pitch = planned(x.rules)
        # (a part of another bus laid in the same queue is a third part to a lane as one of its own bus's is: open but on its pads' layer, and what
        # stands on its lattice is in the lane's way -- `every`)
        Rs = every(x)
        refs = tuple(R.ref for R in Rs)
        ctx = types.SimpleNamespace(pcb=x.pcb, cfg=types.SimpleNamespace(track_width=trk, clearance=clr, grid_step=grid))
        regions, _isl = whole_ctx.passive_regions(ctx, refs, [FL.box_of(R) for R in Rs], pitch)
        g = whole_ctx.REGION_REACH * pitch + max(pitch, trk + clr + grid) / 2
        x.near_by = [((b[0] - g, b[1] - g, b[2] + g, b[3] + g), {x.layers[i] for i in ls if i < len(x.layers)}) for _lab, b, ls in regions]
        planes(x)
        body = {R.ref: body_of(R) for R in Rs}
        a = body[x.A.ref]
        # (an island of pads the lanes' route goes round as one box is closed here too: it finds no way between them)
        shut = [([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], lab, [x.layers[i] for i in ls])
                for (lab, ls), (x0, y0, x1, y1) in sorted(whole_passages.island_boxes(ctx, refs, x.layers, clr).items(), key=lambda t: (t[0][0], sorted(t[0][1])))
                if not (a[0] < x0 and x1 < a[2] and a[1] < y0 and y1 < a[3])]          # (one beneath the source is in no lane's way)
        stands = round_room.Beside(x.pcb, x.layers, trk, clr, grid, pitch, edge=board_rules.edge_clear(x.pcb), skip=set(refs), nets=set(x.nid.values()), closed=shut)
        # (THE BUSES OF ONE GROUP READ ONE BOARD, the same parts on it and the same things between them: what they read alike is there once for them all)
        boxes, own, lanes, alike = {R.ref: FL.box_of(R) for R in Rs}, {R.ref: (R.pad_layer,) for R in Rs}, getattr(x, 'wide', None) or wide(x), getattr(x, 'alike', {})
        key = stands.key(), stands.kind.tobytes(), repr((x.layers, boxes, body, own, x.A.ref, lanes))
        if key not in alike:
            alike[key] = lane_ways.Ways(stands, boxes, body, own, shut=(x.A.ref,), lanes=lanes)
        x.lane_ways = alike[key]
    if B.ref not in x.way_to:
        qa, qb = rim(x.A), rim(B)
        W = x.lane_ways.between(x.A.ref, [x.A.xy(q) for q in qa], B.ref, [B.xy(q) for q in qb], x.near_by,
                                tuple([step_in(R, q) for q in qs] for R, qs in ((x.A, qa), (B, qb))) if getattr(x, 'inside', False) else None)
        x.way_to[B.ref] = *priced(x, W), W, tuple({q: i for i, q in enumerate(v)} for v in (qa, qb))
    return x.way_to[B.ref]


def right_before(x, R, qs):
    """{layer: [edge point of part R] (the strip, how many lanes wide it is, the way along the edge) or None}: WHAT STANDS RIGHT BEFORE THE PLACES LANES COME OUT BY, so near that no more
    than a few lanes fit between it and the part's edge. Whoever only passes can go outside of it, but those that come out in front of it get away through that strip alone, to the one side or
    the other. Nobody counted them: three lanes came out before one capacitor, with room for one, and the lanes' route found no plan for them. A strip is the places in a row before one
    thing, named (R, what stands there, the side, its first place), as wide as where it is narrowest"""
    W, out = x.lane_ways, {L: [None] * len(qs) for L in x.layers}
    far, by = W.MOST * W.beside.pitch, collections.defaultdict(list)
    for n, q in enumerate(qs):
        by[R.face(q)].append(n)
    for face, its in by.items():
        nx, ny = FL.NRMV[face]
        its = sorted(its, key=lambda n: np.dot(R.xy(qs[n]), (-ny, nx)))
        runs = [W.beside.runs(R.xy(qs[n]), (nx, ny), 0.0, far) for n in its]
        for i, L in enumerate(x.layers):
            strip = []
            for n, r in [*zip(its, runs), (None, {i: []})]:
                a, b, _in, what = r[i][0] if r[i] else (far, far, '', '')
                what = what.split('.')[0] if a < 1e-6 and b < far - 1e-6 else None
                if strip and what != strip[0][1]:
                    for m, w, _b in strip:
                        out[L][m] = (R.ref, w, face, strip[0][0]), min(b_ for *_, b_ in strip) / W.beside.pitch + 1.0, (-ny, nx)
                    strip = []
                if what is not None:
                    strip.append((n, what, b))
    return out


def body_of(R):
    """the box of array R's pads"""
    return (min(p.global_x - p.size_x / 2 for p in R.pads), min(p.global_y - p.size_y / 2 for p in R.pads),
            max(p.global_x + p.size_x / 2 for p in R.pads), max(p.global_y + p.size_y / 2 for p in R.pads))


def priced(x, W):
    """({layer: [a, b]} the length of the ways `W` (lane_ways.Between) in vias, SHUT where there is none, {layer: [a, b]} what the lanes' route charges to run there)"""
    run, on = {}, {}
    for L in x.layers:
        mm = W.length(L)
        flat, per = x.plane[L]
        on[L], run[L] = fixed(FL.VIA * (whole_ctx.REGION_W * W.passes(L) + flat + per * np.where(mm < lane_ways.NONE, mm, 0.0)), np.where(mm < lane_ways.NONE, FL.STEP_MM * mm, OS.SHUT))
    return run, on


def rim(R):
    """the lattice points on array R's edge, in order (Side.edge)"""
    return [(i, j) for i in range(R.ni) for j in range(R.nj) if R.edge((i, j))]


def step_in(R, q):
    """the place (mm) a step inside array R from its edge point q"""
    return R.xy(tuple(min(max(v, 1), n - 2) for v, n in zip(q, (R.ni, R.nj))))


class Passing:
    """WHAT A LANE'S WAY BETWEEN TWO PARTS OF ITS BUS TAKES, beyond its length: of a THIRD part's lattice, where that part leaves its layer
    open -- its copper there is a party's like any, or it goes round that lattice (Between's two ways) --, and a place in each passage
    between two things that stand (Ways.passages): the lanes' route draws every lane by its shortest way, so whoever's leads through one
    stands in it, and one more than fit puts another off. `sides` [(side, bars, X, Y)] of the third parts. `many`: several buses are laid in
    one queue, each with its own reading of the board: a passage is then named by where it stands, the same for all. `tells`: a way tells its line (ask)"""
    many = tells = False

    def __init__(self, W, sides, cols=None, before=None):
        # (`cols` [q]: the places in W's row of the points asked for. A planned lane's bar off a via on every layer: round_room.Beside's. `before` (the source's, the part's): right_before)
        self.cols, self.before = cols, before
        self.W, self.sides, self._named = W, [(s, (b[0], b[2], b[2], b[3]), X, Y) for s, b, X, Y in sides], getattr(W.W, 'named', {})
        self._cast, self._at, self._hits, self._gaps = OS.Held(OS.CASTS, OS.CAST), OS.Held(OS.CASTS, OS.CAST), {}, {}

    def casts(self, L, p, q):
        def ask():
            xy = self.W.drawn(L, p, q)
            got = [(S2, S2.cast(S2, bars, X2, Y2, xy, [L] * len(xy), None, 0.1)) for S2, bars, X2, Y2 in self.sides] if xy is not None else []
            return [(S2, sh) for S2, sh in got if len(sh[0]) or len(sh[1])]
        return self._cast((L, p, q), ask)

    def crosses(self, L, p, q, round_):
        """{(layer, passage): how many lanes wide it is} on that way; and of a strip it comes out into at either end, by the side it goes off to: (layer, strip, True)"""
        def ask():
            names, pts = self.names(L), self.W.points(L, p, q, round_)
            got = dict(names[g] for g in self.W.crosses(L, pts))
            for it, tip, on in ((self.before[0][L][p], pts[0], pts[1]), (self.before[1][L][q], pts[-1], pts[-2])) if self.before is not None else ():
                if it is not None:
                    strip, wide, along = it
                    got[(L, (*strip, int(np.sign(np.round(np.dot(np.subtract(on, tip), along), 6)))), True)] = wide
            return got
        return self._at((L, p, q, round_), ask)

    def read(self, crossed):
        """all that is read once for good, read now: the ways on every layer, straight and round, the passages -- and, where ways are asked which of them something crosses (`crossed`), their trees"""
        for L in self.W.W.like:
            self.names(L)
            for round_ in (False, True):
                (self.W._tree if crossed else self.W._ways)(L, round_)

    def names(self, L):
        """[passage]: (its one name, how many lanes wide it is) of every passage of layer L. (Named again at every way that goes through it they were a hundred megabytes)"""
        if (L, self.many) not in self._named:
            seg, _f, _t, wide = self.W.W.passages(self.W.W.like[L])
            self._named[L, self.many] = [((L, tuple(s_) if self.many else g), w_) for g, (s_, w_) in enumerate(zip(np.round(seg, 2).tolist(), wide.tolist()))]
        return self._named[L, self.many]

    def way(self, L, p, q, round_=False):
        """[n, 2] its turns, both ends with them"""
        return self.W.points(L, p, q if self.cols is None else self.cols[q], round_)

    def inside(self, p, q):
        """([n, 2], [n, 2]) where a lane stands a step inside its one part before the edge point p of a way, and inside the other after q; none of a way that begins at no edge (Over)"""
        return tuple(v[i:i + 1] for v, i in zip(self.W.inside, (p, q if self.cols is None else self.cols[q]))) if self.W.inside is not None else (np.zeros((0, 2)),) * 2

    def gaps(self, L):
        """{the passage's one name: (which of layer L's it is, how many lanes wide, the straights across them all [m, 4])}"""
        if L not in self._gaps:
            S = self.W.W.passages(self.W.W.like[L])[0]
            self._gaps[L] = {name: (g, wide, S) for g, (name, wide) in enumerate(self.names(L))}
        return self._gaps[L]

    def least(self, L, met, off=(), rows=slice(None)):
        """[p, q], p one of `rows`: what the way there on layer L costs beyond its length at the very least, of the two ways the cheaper, by the lanes it crosses and those it puts off: `met`
        [(whose, its pieces [m, 4], [p, q] or one: what crossing it costs)], `off` [(what one costs that is put off, [(which, the thing of its that does it, (thing) ->
        Between.meets' `hit`)])], once whichever of them does. Asked of all the ways at once: asked of one after the other as each came to be the cheapest, twenty thousand
        ways of one lane were asked what the lanes of another bus across it cost, for the one that was taken; and as many what the pads' tracks across them did"""
        W, best, plus, bits = self.W, None, lambda c, x: x if c is None else c + x, lambda kept: lane_ways.bits((kept[0][rows], kept[1]))
        for round_ in (False, True):
            its, c, tally = self._hits.setdefault((L, round_), {}), None, {}
            for w, things in off:
                on = None
                for j, thing, hit in things:
                    if its.get(j, (None,))[0] is not thing:
                        got = W.meets(L, hit(thing), round_)
                        its[j] = thing, None if got is None else lane_ways.packed(got)
                    if its[j][1] is not None:
                        on = bits(its[j][1]) if on is None else on | bits(its[j][1])
                if on is None:
                    continue
                if w != int(w):
                    c = plus(c, np.where(on, w, 0.0))
                elif w in tally and tally[w][1] < 255:
                    tally[w][0] += on
                    tally[w][1] += 1
                else:                   # (a whole count: how many of each, a byte a place, is the same sum for a tenth of the work)
                    c = plus(c, float(w) * tally[w][0]) if w in tally else c
                    tally[w] = [on.astype(np.uint8), 1]
            for w, (n, _k) in tally.items():
                c = plus(c, float(w) * n)
            for j, line, w in met:
                if its.get(j, (None,))[0] is not line:
                    hit = W.cross(L, line, round_)
                    its[j] = line, lane_ways.packed(hit) if hit is not None and hit.any() else None
                if its[j][1] is not None:
                    c = plus(c, np.where(bits(its[j][1]), w[rows] if isinstance(w, np.ndarray) else w, 0.0))
            if c is None and not round_:
                return 0.0          # (nobody stands across the way straight on: it costs no more, and the way round is not asked)
            x = W.length(L, round_)[rows]
            c = np.where(x < lane_ways.NONE, FL.STEP_MM * (x - W.length(L)[rows]) + (0.0 if c is None else c), OS.SHUT)
            best = c if best is None else np.minimum(best, c)
        return best

    def ask(self, L, p, q, asks=None, own=(None, True), second=None):
        """(what it costs more than the way's length, (the layer, goes it round that lattice, that, its shadows there, the passages it goes
        through)): the cheaper of the two ways, with what each puts off (`asks(shadows, passages)` -- and, where its line is asked for
        (`tells`), (the layer, its turns, `own`: what the lane's dive costs it or None, is its gap short, its second leg's turns or None, `inside`'s two)). `second` (p, q): a
        pair's second leg, by its own places: its copper stands there too"""
        inside = self.inside(p, q) if asks is not None and self.W.sides else None
        q, W, best = q if self.cols is None else self.cols[q], self.W, None
        two = [(p, q)]
        if second is not None:
            two.append((second[0], second[1] if self.cols is None else self.cols[second[1]]))
        x0 = sum(float(W.length(L)[i, j]) for i, j in two)
        for round_ in (False, True):
            xs = [float(W.length(L, round_)[i, j]) for i, j in two]
            if max(xs) >= lane_ways.NONE:
                continue
            sh, at, more = () if round_ else [c for i, j in two for c in self.casts(L, i, j)], self.crosses(L, p, q, round_), FL.STEP_MM * (sum(xs) - x0)
            legs = [W.points(L, i, j, round_) for i, j in two] + [None]
            cost = more + (0.0 if asks is None else asks(sh, at, (L, legs[0], own, legs[1], inside)) if self.tells else asks(sh, at) if sh or at else 0.0)
            if best is None or cost < best[0] - 1e-9:
                best = cost, (L, round_, more, sh, at) if round_ or sh or at else None
            if cost <= 1e-9:
                break
        return best if best is not None else (OS.SHUT, None)


def part_place(RW, B, q, L):
    """RoundWays.part, its place in the lanes' order as the frame orders them (Group.order: the ends round a corner told apart by the
    angle), and the bare place on the walk behind it"""
    place, side, p, ref = RW.part(B, q, L, L != B.pad_layer)
    return RW.G.order(place + RW.cut, RW.cut, p), side, p, ref, place


def in_front(x, B, qs, L):
    """[q]: the part that stands in front of part B's edge point q on layer L, open on it, one alone: on the straight from the point's place on
    the group's front (RoundWays.part, the way in the lanes' route is told) or, of an end round a side, on the straight along the trunk;
    None where there is none, or it is B itself, or not open along that line"""
    RW, G, out = x.RW, x.RW.G, []
    for q in qs:
        place, side, p, _ref = RW.part(B, q, L, L != B.pad_layer)
        f = (min(b[0] for b in G.boxes.values()) - 1.0, p[1]) if side else G.pt(place + RW.cut)
        over = G._crossed(p, f)
        out.append(over[0] if len(over) == 1 and over[0] != B.ref and L in G.open_line(over, p, f) else None)
    return out


def where_they_meet(s, xy, box, pb):
    """[(point, (i, j))]: the points inside the lattice of side s (`xy` in mm) that stand just outside another part's lattice (its `box`),
    a step or so from one of its edge points `pb`: none where the two stand apart"""
    x0, y0, x1, y1 = box
    out = []
    for i in range(1, s.ni - 1):
        for j in range(1, s.nj - 1):
            u, v = xy((i, j))
            off = max(x0 - u, u - x1, y0 - v, v - y1)
            if 0 < off <= s.pitch and np.hypot(*(pb - (u, v)).T).min() <= 1.5 * s.pitch:
                out.append((i * s.nj + j, (i, j)))
    return out


def stepped(pts, step=0.1):
    """[(x, y)] the line through `pts`, a point at least every `step` mm"""
    out = [tuple(map(float, pts[0]))]
    for a, b in zip(pts, pts[1:]):
        n = math.ceil(math.dist(a, b) / step - 1e-9)
        out += [(a[0] + (b[0] - a[0]) * m / n, a[1] + (b[1] - a[1]) * m / n) for m in range(1, n + 1)]
    return out


def within(xy, box, e=1e-6):
    """[point] does it lie inside the box (x0, y0, x1, y1), its edge left out"""
    u, v = np.asarray(xy, float).reshape(-1, 2).T
    return (u > box[0] + e) & (u < box[2] - e) & (v > box[1] + e) & (v < box[3] - e)


def under(x, S, B, qb, front, sides):
    """[one_search.Through]: the ways under each part that stands in front of B's edge points `qb` (`front` {layer: in_front}), through that
    part's own lattice (S its Side): in over its face turned to the source, out over the far one, and on to B's edge by one diagonal run and one straight one -- past
    what stands there on the board, not across B's own lattice. Where the two lattices lie over each other the far face stands in B's
    already: the way passes from the one to the other at B's edge"""
    RW, got = x.RW, []
    pb = np.array([B.xy(q) for q in qb])
    stands = round_room.Beside(x.pcb, x.layers, *planned(x.rules), edge=board_rules.edge_clear(x.pcb), skip={B.ref}, nets=set(x.nid.values()))
    for ref in sorted({r for v in front.values() for r in v if r is not None}):
        C = next(R for R in x.Rs if R.ref == ref)
        s, t = S[ref], np.asarray(x.trunk, float)
        near = min('NESW', key=lambda f: float(np.dot(FL.NRMV[f], t)))
        far = max('NESW', key=lambda f: float(np.dot(FL.NRMV[f], t)))
        pts = [(int(c), divmod(int(c), s.nj)) for c in s.edge]
        # (a corner is on two faces' lines and has no step in)
        inner = [(c, q) for c, q in pts if 0 < q[0] < s.ni - 1 or 0 < q[1] < s.nj - 1]
        into, out = ([(c, q) for c, q in inner if C.face(q) == f] for f in (near, far))
        layers = [L for L, v in front.items() if ref in v and s.row[L] < s.nl]
        n_far = len(out)
        out = out + where_they_meet(s, C.xy, FL.box_of(B), pb)
        if not into or not out or not layers:
            continue
        xy = [C.xy(q) for _c, q in into]
        at = [part_place(RW, C, q, layers[0])[0] for _c, q in into]
        run, on, W, (_a, at_) = ways_on(x, C)
        cols = [at_[q] for _c, q in into]
        run, on = ({L: v[:, cols] for L, v in m.items()} for m in (run, on))
        po = np.array([C.xy(q) for _c, q in out])
        d = pb[None] - po[:, None]
        ahead, side = np.abs(d @ t), np.abs(d[..., 0] * t[1] - d[..., 1] * t[0])
        # (no more to a side than on: past the two parts' rows)
        length, _hit = box_runs(po, pb, [FL.box_of(B)])
        ok = (side <= ahead + max(s.pitch, S[B.ref].pitch)) & (length <= np.hypot(d[..., 0], d[..., 1]) + 1e-6)
        ok[n_far:] &= np.hypot(d[n_far:, :, 0], d[n_far:, :, 1]) <= 1.5 * s.pitch

        turn = {}           # {(place out, end, layer): where the way there turns: the first of the two that is clear}

        def line(o, b, L, po=po, pb=pb, turn=turn):
            return stepped([po[o], turn[o, b, L], pb[b]])
        here, link, own = {L: ok & np.array([r == ref for r in front[L]])[None] for L in layers}, {}, FL.box_of(B)
        for o, b in zip(*np.nonzero(np.any(list(here.values()), axis=0))):
            for v in eight_ways.turn_of(po[o], pb[b]):
                its = stepped([po[o], v, pb[b]])
                if within(its, own).any():
                    continue            # (the turn takes it over B's own lattice)
                clear = (stands.spare(its)[0] >= 0).all(0)
                for L in layers:
                    if here[L][o, b] and clear[x.layers.index(L)]:
                        turn.setdefault((o, b, L), v)
        for L, v in here.items():
            free = np.zeros(v.shape, bool)
            for o, b in ((o, b) for o, b, on_ in turn if on_ == L):
                free[o, b] = True
            link[L] = np.where(free, FL.STEP_MM * eight_ways.length(d, 0.0), OS.SHUT)
        # (the way in is asked what a lane's own end is: may the lanes' route stand there for what is on the board already, and what
        # stands straight ahead of it)
        rim = round_room.Beside(x.pcb, x.layers, *planned(x.rules), edge=board_rules.edge_clear(x.pcb), skip={C.ref}, nets=set(x.nid.values())).spare(xy)[0] < 0
        # (...and none that lies in B's own box: the two lattices may lie over each other, and a lane went under its own part to come back
        # into it from behind through this one -- an end inside a box the lanes' route has no way to)
        rim |= within(xy, FL.box_of(B))[:, None]
        ahead_ = {L: np.array([AHEAD[x.front_at(C, L, q)] if x.front_at else 0.0 for _c, q in into]) for L in layers}
        got.append(OS.Through(s, [c for c, _q in into], at,
                              {L: run[L] + on[L] + (np.where(rim[:, x.layers.index(L)], OS.SHUT, 0.0) + ahead_[L])[None] for L in layers},
                              [c for c, _q in out], link, line, sides, Passing(W, [t_ for t_, R_ in zip(sides, every(x)) if R_.ref not in (x.A.ref, ref)], cols)))
        got[-1].ref = ref
    return got


def every(x):
    """the parts whose lattices are laid in the queue with bus x's: its own, and those of the buses beside it"""
    return getattr(x, 'every', None) or x.Rs


def wide(x):
    """how many lanes wide the lanes of bus x are together, at the most: every two of them a pair"""
    return len(x.nid) * max(1.0, (1.0 + x.pair_pitch / planned(x.rules)[3]) / 2)


def as_one(xs):
    """THE BUSES `xs` OF ONE GROUP, its source's first, READ AS ONE for what is no bus's own: every part, every lane, their nets. One bus: itself. (A part where one of them ends
    and one from chip to chip begins is one part of the group's)"""
    if len(xs) == 1:
        return xs[0]
    x = types.SimpleNamespace(**{k: v for k, v in vars(xs[0]).items() if k in ('A', 'layers', 'rules', 'pcb', 'start', 'walled0')})
    x.Rs = list(dict.fromkeys(R for x_ in xs for R in x_.Rs))
    x.Bs = x.Rs[1:]
    x.legs = [l for x_ in xs for l in x_.legs]
    x.nid, x.mate, x.dst_of, x.pads = ({k: v for x_ in xs for k, v in getattr(x_, a).items()} for a in ('nid', 'mate', 'dst_of', 'pads'))
    # (what stands ahead of an end of a part: the worst any of its buses reads there, each blind to its own parts alone)
    at = {R.ref: [x_ for x_ in xs if R in x_.Rs] for R in x.Rs}
    alike = getattr(xs[0], 'alike', {})
    for x_ in xs:
        x_.every, x_.wide, x_.alike, x_.inside = x.Rs, sum(map(wide, xs)), alike, any(y.A is not x.A for y in xs)            # (inside: one_buses)
    x.front_at = (lambda R, L, p: max(x_.front_at(R, L, p) for x_ in at.get(R.ref, xs))) if xs[0].front_at else None
    return x


def across_parts(x):
    """`x` with THE NETS THAT RUN BETWEEN TWO OF ITS PARTS, NEITHER THE SOURCE, as lanes of their own (`src_of` [lane] the part it starts at; `apart` [lane] a pair's
    pitch): of no bus, no pour and no rail. Each pin let out by itself to a via or to the edge, the two ends knew nothing of each other: a couple came out
    apart, and the short stretch between was left to whoever came next, its place counted nowhere. Only of two parts so near that their lattices lie over each
    other (gap_across): farther apart it is the lanes' route that knows how several ways lie beside one another, and draws them"""
    import pairs
    lanes, poured = set(x.nid.values()), {z.net_id for z in (x.pcb.zones or ()) if z.net_id}
    by = collections.defaultdict(list)
    for R in x.Rs:
        shut = poured | set(R.plane_nets) | set(rails_(R)) | lanes
        for p in R.pads:
            if p.net_id and p.net_id not in shut and p.pad_number in R.ball:
                by[p.net_id].append((R, p))
    got = {}
    for n, its in sorted(by.items(), key=lambda t: x.pcb.nets[t[0]].name):
        if len({R.ref for R, _p in its}) < 2 or any(R is x.A for R, _p in its):
            continue
        a, b = min((((R, p), (R2, p2)) for i, (R, p) in enumerate(its) for R2, p2 in its[i + 1:] if R2 is not R),
                   key=lambda t: (np.hypot(t[0][1].global_x - t[1][1].global_x, t[0][1].global_y - t[1][1].global_y), t[0][1].pad_number, t[1][1].pad_number))
        (p, q), (bp, bq) = (body_of(R) for R, _p in (a, b)), (FL.box_of(R) for R, _p in (a, b))
        # (their pads apart, their lattices over each other)
        if max(max(p[k] - q[k + 2], q[k] - p[k + 2]) for k in (0, 1)) > 0 and all(min(bp[k + 2], bq[k + 2]) - max(bp[k], bq[k]) > 1e-6 for k in (0, 1)):
            got[x.pcb.nets[n].name] = a, b
    y = types.SimpleNamespace(**vars(x))
    y.legs = [*x.legs, *got]
    y.nid = {**x.nid, **{l: a[1].net_id for l, (a, _b) in got.items()}}
    y.pads = {**x.pads, **{l: (a[1], b[1]) for l, (a, b) in got.items()}}
    y.dst_of = {**x.dst_of, **{l: b[0] for l, (_a, b) in got.items()}}
    y.src_of = {l: a[0] for l, (a, _b) in got.items()}
    y.mate, y.apart = dict(x.mate), {}
    act = rules.active()
    for p, n in pairs.pair_names(sorted(got)).values():
        if y.src_of[p] is y.src_of[n] and y.dst_of[p] is y.dst_of[n]:
            y.mate.update({p: n, n: p})
            pitch = max(act.track + act.hug + np.sqrt(2) * act.grid, pairs.space_of((p, n)) or 0.0)
            y.apart.update({l: types.SimpleNamespace(pair_pitch=float(pitch), rules=x.rules) for l in (p, n)})
    if got:
        print('  ONE SEARCH: nets between two of the parts, laid in the same queue: '
              + ', '.join(f'{l} ({a[0].ref}-{b[0].ref})' for l, (a, b) in got.items()), flush=True)
    return y


class Over:
    """THE WAYS A NET GOES OVER by from the one lattice to the other where the two lie over each other (gap_across), as lane_ways.Between has a lane's: `turn`
    {(layer, p, q): where the way turns} of those the board leaves clear, by one diagonal run and one straight one from P[p] to Q[q]. No passage on it, no way round"""

    def __init__(self, layers, P, Q, turn, sides=False):
        self.W, self.like, self.P, self.Q, self.turn, self.inside, self.sides = self, dict.fromkeys(layers), P, Q, turn, None, sides
        self.mm = {L: np.full((len(P), len(Q)), lane_ways.NONE) for L in layers}
        for L, p, q in turn:
            self.mm[L][p, q] = eight_ways.length(P[p], Q[q])
        self._pieces = {}

    def passages(self, _k):
        return np.zeros((0, 4)), None, None, np.zeros(0)

    def crosses(self, _L, _pts):
        return []

    def length(self, L, round_=False):
        return np.full(self.mm[L].shape, lane_ways.NONE) if round_ else self.mm[L]

    def points(self, L, p, q, round_=False):
        v = None if round_ else self.turn.get((L, p, q))
        return None if v is None else np.array([self.P[p], *([v] if math.dist(v, self.Q[q]) > 1e-9 else []), self.Q[q]], float)

    def drawn(self, L, p, q, round_=False):
        pts = self.points(L, p, q, round_)
        return None if pts is None else np.array(stepped(pts))

    def pieces(self, L):
        """of the ways there on layer L: ([p], [q], the straight pieces of them all [m, 4], their boxes' sides, where each way's begin); None: there is no way"""
        if L not in self._pieces:
            its = [(p, q, self.points(L, p, q)) for on, p, q in self.turn if on == L]
            if its:
                S = np.concatenate([np.concatenate([pts[:-1], pts[1:]], 1) for *_at, pts in its])
                its = [p for p, _q, _pts in its], [q for _p, q, _pts in its], S, lane_ways.sides(S), np.cumsum([0] + [len(pts) - 1 for *_at, pts in its])[:-1]
            self._pieces[L] = its or None
        return self._pieces[L]

    def cross(self, L, line, round_=False):
        """Between.cross, of these ways"""
        its, line = None if round_ else self.pieces(L), np.asarray(line, float)
        near = lane_ways.come_near(its[3], line[:, :2], line[:, 2:]) if its is not None and len(line) else ()
        if not len(near):
            return None
        p, q, S, _boxed, at = its
        got, hit = np.zeros(self.mm[L].shape, bool), np.zeros((2, len(S)), int)
        hit[:, near] = lane_ways.gone_over(S[near, :2], S[near, 2:], line, self.sides)
        odd, stand = np.add.reduceat(hit, at, axis=1)
        got[p, q] = (odd % 2 > 0) | (stand > 0)
        return got

    def meets(self, L, hit, round_=False):
        """Between.meets, of these ways: [p, q]: does a straight piece of the way there answer yes to `hit`. None: no way does"""
        its = None if round_ else self.pieces(L)
        if its is None:
            return None
        p, q, S, boxed, at = its
        got = np.zeros(self.mm[L].shape, bool)
        got[p, q] = np.logical_or.reduceat(hit(S, boxed), at)
        return got if got.any() else None


def gap_across(x, S, P, Q, bus, nets, every_side, copper):
    """the Gap of a net between parts P and Q whose lattices lie over each other (across_parts): no order asked of it -- its own number `bus`, so it and any lane cross
    where their ways meet (one_buses). Neither edge is a way out, one runs along the other's pads: a lane goes over from the one lattice to the other on a line
    between the pads that face each other -- on each layer the one with the most places open on both: near a part's pads the other's lattice is shut on their layer.
    From the place on the one to the nearest on the other it goes as any track does, by one diagonal run and one straight one (Over) clear of the board's `copper` (board_copper)
    for the net, `nets` its own and a pair's other; what it lays there stands on no lattice, and in everybody's way as it is drawn: on `every_side` [(side, bars, X, Y)]"""
    sides = S[P.ref], S[Q.ref]
    (p, q), (bp, bq) = (body_of(R) for R in (P, Q)), (FL.box_of(R) for R in (P, Q))
    ax = max((0, 1), key=lambda k: max(p[k] - q[k + 2], q[k] - p[k + 2]))
    lo, hi = max(bp[1 - ax], bq[1 - ax]), min(bp[3 - ax], bq[3 - ax])
    a, b = sorted((p, q), key=lambda v: v[ax])
    xy, got = [s.points() for s in sides], {}
    for L in x.layers:
        if not all(L in s.row and s.row[L] < s.nl for s in sides):
            continue
        ok = [s.go[:, s.row[L]].reshape(4, -1).min(0) < OS.NONE for s in sides]
        for t in np.unique(np.round(xy[0][:, ax], 6)):
            if a[ax + 2] < t < b[ax]:
                on = []
                for v in xy:
                    off = np.abs(v[:, ax] - t)
                    on.append(np.flatnonzero((off < off.min() + 1e-6) & (v[:, 1 - ax] > lo) & (v[:, 1 - ax] < hi)))
                worth = min(int(o[c].sum()) for o, c in zip(ok, on)), -abs(t - (a[ax + 2] + b[ax]) / 2)
                if L not in got or worth > got[L][0]:
                    got[L] = worth, on
    edges = [np.unique(np.concatenate([on[e] for _w, on in got.values()])) for e in (0, 1)]
    at = [v[c] for v, c in zip(xy, edges)]
    d = np.hypot(*(at[0][:, None] - at[1][None]).transpose(2, 0, 1))
    # (a pair's second leg goes over beside the first, at the places its own spacing gives it on either lattice: not always the nearest, a step along the line off)
    step = max(float(np.diff(np.unique(np.round(v[:, 1 - ax], 6))).max(initial=0.0)) for v in at)
    turn, to = {}, [np.flatnonzero(on) for on in d <= d.min(1, keepdims=True) + step + 1e-6]
    for L in got:
        # (each place's ways all at once, net by net: _Copper.ways. One after the other, against every pad of the board, they were more than half of what a board of 1500 parts took to read)
        ways = [[copper.ways(at[0][p_], at[1][qs], n, L) for p_, qs in enumerate(to)] for n in nets]
        for p_, qs in enumerate(to):
            ok = np.logical_and.reduce([w[p_][1] for w in ways])
            for i in np.flatnonzero(ok.any(0)).tolist():
                turn[L, p_, int(qs[i])] = tuple(ways[0][p_][0][int(ok[:, i].argmax()), i].tolist())
    W = Over(x.layers, *at, turn, getattr(x, 'inside', False))
    run = {L: np.where((d <= d.min(1, keepdims=True) + 1e-6) & (W.mm[L] < lane_ways.NONE), FL.STEP_MM * W.mm[L], OS.SHUT) for L in x.layers}
    zero = [{L: np.zeros(len(e)) for L in s.lay} for s, e in zip(sides, edges)]
    g = OS.Gap(*sides, run, lambda _lane: zero, np.zeros(len(edges[0])), {L: np.zeros(len(edges[1])) for L in sides[1].lay}, dive=DIVE,
               must=FL.FRONT2, short=True, under=FL.VIA, passing=Passing(W, every_side), ground=x.ground, bus=bus, edges=edges)
    g.passing.many = g.passing.tells = True
    g.second = np.where(d <= d.min(1, keepdims=True) + step + 1e-6, FL.STEP_MM * eight_ways.length(at[0][:, None], at[1][None]), OS.SHUT)
    g.ways = tuple(float(np.sign(q[ax] + q[ax + 2] - p[ax] - p[ax + 2])) if k == ax else 0.0 for k in (0, 1))
    return g


def search_pair(x, told=None, forks=None, brief=False):
    """the one search on one bus"""
    return search_group([x], told, forks, brief)


def search_group(xs, told=None, forks=None, brief=False):
    """THE ONE SEARCH ON THE BUSES `xs` from one array A, each to its parts Bs (lattice_ends.solve_pair's, prepared; its own readings of fronts, ways
    and orders handed on): the lanes' ends and every other party's copper, left on the arrays. The source, all copper and the queue are
    common; a lane is read in its own bus's frame, two of two buses by where their ways meet (one_buses).
    `told`: the ways a search before left on these arrays, a place more kept or ruled out since: it goes on from them (Search.go_on). `brief`: in as many placings as there are
    lanes, or not at all (x.A.settled False, nothing left on the arrays).
    `forks` (lattice_group.Forks): THE BOARD IS READ ONCE FOR EVERY START. What is read here knows nothing of the order the lanes are taken in; a copy of this process goes on
    from it for each start, and this one, when they have ended, comes back with nothing searched"""
    import time
    t0 = time.time()
    if forks is not None:
        # (the ways between the parts are most of the reading: worked out by several copies at once, lane_ways.pieces)
        forks.share(lambda: [ways_on(x_, B) for x_ in xs for B in x_.Bs])
    x, own = across_parts(as_one(xs)), {l: x_ for x_ in xs for l in x_.legs}
    own.update({l: x.apart.get(l) for l in x.src_of})
    first = set()
    try:
        import route_bus as rb
        poured = {z.net_id for z in (x.pcb.zones or ()) if z.net_id}
        reach = rb._site_reach(rb._cage_rung(x.pcb))
        first = {(R.ref, p.pad_number) for R in x.Rs for p in R.pads if rb._layer_change(x.pcb, p, poured, reach)}
    except Exception as err:        # (said, not swallowed: without it a ball may be let out that has nowhere to go)
        print(f'  ONE SEARCH: the first joins are not read: {err!r}', flush=True)
    S = {R.ref: read_array(R, x.layers) for R in x.Rs}
    for s in S.values():
        w_, clr_, _grid, pitch_ = planned(x.rules)
        s.abreast(pitch_, x.rules['via_size'] / 2 + clr_ + w_ / 2)
    for s in S.values():
        s.outline = lambda net: [q[:2] for z in x.pcb.zones or () if z.net_id == net for q in z.polygon]
    lines = {R.ref: ([R.xy((i, 0))[0] for i in range(R.ni)], [R.xy((0, j))[1] for j in range(R.nj)]) for R in x.Rs}
    bars = side_bars(x.rules)
    boxes = {R.ref: FL.box_of(R) for R in x.Rs}
    for R in x.Rs:
        for R2 in x.Rs:
            if R2 is not R and FL.box_gap(boxes[R.ref], boxes[R2.ref]) < max(bars):
                S[R.ref].lie_over(S[R2.ref], bars, *lines[R2.ref])
    num = {l: i + 1 for i, l in enumerate(x.legs)}
    ends = {l: (x.src_of[l] if l in x.src_of else own[l].A, x.dst_of[l]) for l in x.legs}
    search = [None]
    two = {l: x.mate[l] for l in x.legs if x.mate.get(l) in num and l < x.mate[l] and ends[l] == ends[x.mate[l]]}
    legs = {l: (l, 0) for l in x.legs}
    legs.update((m, (l, 1)) for l, m in two.items())
    hangs = lane_pads(x, S, bars, lines, legs)
    for x_ in xs:
        # (what an end with no via costs a net with a pad on another layer beside it: that pad says it now, but to a pair)
        x_.pull.difference_update((a.lane, a.end) for a in hangs if a.lane not in two)

    def table(x, R, e):
        """(lane, layer) -> what an end of the lane of bus x there costs by the edge point, all but the crowd"""
        s, memo = S[R.ref], {}
        pts = [divmod(int(c), s.nj) for c in s.edge]
        away = np.array([100.0 if e == 0 and R.face(p) == x.far_face[0] else 0.0 for p in pts])
        stands = round_room.Beside(x.pcb, x.layers, *planned(x.rules), edge=board_rules.edge_clear(x.pcb),
                                   skip={R.ref}, nets=set(x.nid.values())).spare([s.xy(int(c)) for c in s.edge])[0] < 0
        cost = AHEAD

        shut = {}

        def blocked(l, L):
            if (l, L) not in shut:
                shut[(l, L)] = np.array([x.front(l, e, L, p) == 2 for p in pts])
            return shut[(l, L)]

        def get(l, L):
            if (l, L) not in memo:
                f = away + np.array([cost[x.front(l, e, L, p)] for p in pts]) if x.front else away.copy()
                f = f + OS.SHUT * stands[:, x.layers.index(L)]
                if L == R.pad_layer and (l, e) in x.pull:
                    f = f + FL.PULL
                memo[(l, L)] = f
            return memo[(l, L)]
        faces = np.array([R.face(p) for p in pts])
        return get, faces, blocked
    tabs = {(id(x_), R.ref): table(x_, R, 0 if R is x_.A else 1) for x_ in xs for R in x_.Rs}
    gaps = {}
    over = {R.ref: (S[R.ref], bars) + tuple(np.asarray(v) for v in lines[R.ref]) for R in x.Rs}
    over_all, whole_ = list(over.values()), x
    for x, B in [(x_, B_) for x_ in xs for B_ in x_.Bs]:
        WR = way_round(x)
        sa, sb = S[x.A.ref], S[B.ref]
        pa, pb = [x.A.xy(divmod(int(c), sa.nj)) for c in sa.edge], [B.xy(divmod(int(c), sb.nj)) for c in sb.edge]
        qa, qb = [divmod(int(c), sa.nj) for c in sa.edge], [divmod(int(c), sb.nj) for c in sb.edge]
        oa = np.array([x.RW.source(q)[0] for q in qa])
        part = {L: [part_place(x.RW, B, q, L) for q in qb] for L in sb.lay}
        # (round every part's pads, or under one that stands in front of B, through its own lattice: `under`)
        front_of = {L: in_front(x, B, qb, L) for L in sb.lay}
        # (an end round a side, behind a part open there, too: counted round, the lanes' route would draw it straight under)
        below = {L: np.array([r is not None for r in v]) for L, v in front_of.items()}
        run, beside, W, _at = ways_on(x, B)
        run = {L: fixed(np.where(below[L][None], OS.SHUT, run[L]))[0] for L in sb.lay}
        ob = {L: np.array([p[0] for p in ps]) for L, ps in part.items()}
        for L, ps in part.items():
            WR.ends(B, L, ps)
        win = window(x, B)
        assert win.edge == [qa, qb]

        def free(lane, flat, win=win):
            return win.free(lane.net, flat)

        def change(lane, e, now=True, win=win, sides=(sa, sb)):
            return win.change(lane.net, e, [search[0].via_cost(s) if now else np.zeros(s.n) for s in sides])

        def sure(lane, w_ends, Ls, e, a, b, win=win, sides=(sa, sb)):
            ends = [([(s.rows[r], divmod(c, s.nj)) for r, c in pts], v) for s, (pts, v) in zip(sides, w_ends)]
            at = win.tips(ends)
            taken = [bool(s.Ov.get(c[0] * s.nj + c[1], set()) - {lane.key}) for s, c in zip(sides, at)]
            return win.sure(lane.net, ends, Ls, e, a, b, taken)

        def crowd(R, but, x=x):
            """layer -> what each edge point's face costs one lane more there (the lanes counted once for all layers)"""
            _g, faces, _b = tabs[id(x), R.ref]

            def taken():
                its = [(j, faces[w[4][e]], w[1][e]) for j, w in search[0].lanes_laid() if j not in whole_.src_of and R in ends[j]
                       for e in (0 if ends[j][0] is R else 1,)]         # (a line comes in at a chip, another lane of it goes on from there)
                return collections.Counter(k for _j, f, L in its for k in ((f, None), (f, L))), {j: ((f, None), (f, L)) for j, f, L in its}
            cnt, of = search[0].while_still(('crowd', id(x), R.ref), taken)
            if but in of:
                cnt = cnt - collections.Counter(of[but])
            whole = {f: max(0.0, cnt[(f, None)] + 1 - x.RM.cap(R, f)) for f in 'NESW'}

            def on(L, at=None):
                """...of edge point `at` alone, where one is named"""
                if at is not None:
                    f = faces[at]
                    return FL.CROWD * (whole[f] + max(0.0, cnt[(f, L)] + 1 - x.RM.cap(R, f, L))) if f in whole else 0.0
                out = np.zeros(len(faces))
                for f in 'NESW':
                    over = whole[f] + max(0.0, cnt[(f, L)] + 1 - x.RM.cap(R, f, L))
                    if over:
                        out[faces == f] = FL.CROWD * over
                return out
            return on

        def front(lane, A=x.A, B=B, x=x, crowd=crowd, at=None):
            """[{layer: [edge point] what an end there costs} at A, at B]; `at` ((layer, edge point) at either): of those two alone (asked of every lane that stands whenever the whole is summed up,
            all the points of a long connector on every layer for two of them were a twelfth of the search)"""
            got = []
            for e, R in enumerate((A, B)):
                get, more = tabs[id(x), R.ref][0], crowd(R, lane.key) if x.RM is not None else lambda L, _at=None: 0.0
                got.append({L: get(lane.key, L) + more(L) for L in x.layers if L in S[R.ref].lay} if at is None else float(get(lane.key, at[e][0])[at[e][1]] + more(*at[e])))
            return got

        def blocked(lane, A=x.A, B=B, x=x):
            return [{L: tabs[id(x), R.ref][2](lane.key, L) for L in x.layers if L in S[R.ref].lay} for R in (A, B)]

        def standing(lane, x=x):
            """{lane: (its place at the source, at the part, its layer)} of this bus's other lanes as they stand"""
            def places():
                now, A = {}, S[x.A.ref]
                for j, w in search[0].lanes_laid():
                    if own[j] is x:
                        R2 = ends[j][1]
                        s2 = S[R2.ref]
                        now[j] = (x.RW.source(divmod(int(A.edge[w[4][0]]), A.nj)), x.RW.part(R2, divmod(int(s2.edge[w[4][1]]), s2.nj), w[1][1], w[1][1] != R2.pad_layer), w[1][0])
                return now
            return {j: at for j, at in search[0].while_still(('places', id(x)), places).items() if j != lane.key}

        def beside_it(what, lane, x=x, standing=standing):
            """RoundWays' `what` ('others', 'boxes') of the lanes beside this one"""
            return search[0].while_still((what, id(x), lane.key), lambda: getattr(x.RW, what)(standing(lane)))

        def place(L, b, part=part):
            return (part[L][b][4],) + part[L][b][1:4] if L in part else None        # (RoundWays.part's own)

        def landing(lane, L, b, below=below, x=x, beside_it=beside_it, place=place):
            here = place(L, b)
            return FL.FRONT2 if here is not None and len(x.Bs) > 1 and not below[L][b] and x.RW.shut_in(beside_it('boxes', lane), here, L) else 0.0

        def later(lane, Ls, a, b, paid=0.0, A=x.A, B=B, pa=pa, pb=pb, qa=qa, x=x, beside_it=beside_it, place=place):
            # (WHAT STANDS IN THE BOX THE TWO ENDS SPAN on the pads' layer, a via an end to a model that knew no ways (lattice_ends.WAY), costs a lane nothing here: the way
            # between them is measured past it, lane_ways. As a single track's: a PAIR flat at an end is wider, and changes its layer nowhere on the way, so where the
            # lanes' route finds its layer too narrow for it there, it has no other)
            c, L = 0.0, Ls[1]
            for R, L_ in ((A, Ls[0]), (B, Ls[1])) if lane.legs == 2 else ():
                if x.WY and L_ == R.pad_layer and x.WY[L_].between(pa[a], pb[b]):
                    c += FL.WAY
            here = place(L, b)
            if not paid and here is not None and here[1] and x.RW.one(beside_it('others', lane), (x.RW.source(qa[a]), here, Ls[0])):
                c += FL.FRONT2
            return c
        gap = gaps[x.A.ref, B.ref] = OS.Gap(sa, sb, run, front, oa, ob, dive=DIVE, must=FL.FRONT2, short=win.short(), later=later, landing=landing, free=free, change=change, sure=sure,
                                            beside=beside, room=WR,
                                            behind={L: np.array([behind(x.RW, B.ref, p, L) for p in ps]) for L, ps in part.items()}, under=FL.VIA,
                                            thru=under(x, S, B, qb, front_of, over_all),
                                            passing=Passing(W, [over[R.ref] for R in every(x) if R not in (x.A, B)], before=(right_before(x, x.A, qa), right_before(x, B, qb))), ground=x.ground, blocked=blocked if x.front else None,
                                            bus=xs.index(x))
        gap.slot = 2 * planned(x.rules)[3] * FL.STEP_MM
        gap.front_b = {L: np.array([p[1] == 0 for p in ps]) for L, ps in part.items()}
        gap.front_at = lambda lane, ends, front=front: front(lane, at=ends)
        for t in [gap, *gap.thru]:
            if t.passing is not None:
                t.passing.many, t.passing.tells = len(xs) > 1, True
    x, goals, taken = whole_, {R.ref: {} for R in whole_.Rs}, {}
    copper = board_copper(x, S, []) if x.src_of else None
    kin = {l: gap_across(xs[0], S, x.src_of[l], x.dst_of[l], len(xs) + i, {x.nid[m] for m in (l, x.mate.get(l)) if m in x.src_of}, list(over.values()), copper)
           for i, l in enumerate(x.src_of)}
    for x_ in xs:
        if x_.A is not x.A:
            continue                # (from chip to chip: the short nets of both its parts are read in the orders of the buses that come to them)
        # (a short net at the source: in the order of the bus whose front its pad stands farthest out of)
        mine = {B.ref: gaps[x_.A.ref, B.ref] for B in x_.Bs}
        for ref, got in targets(x_, S, mine, {R.ref: boxes[R.ref] for R in x_.Rs}, over_all, set(x.nid.values()), {R.ref for R in x.Rs}, taken).items():
            for b, g in got.items():
                if b not in goals[ref] or g.out > goals[ref][b].out:
                    goals[ref][b] = g
    for R in x.Rs:
        s = S[R.ref]
        agents_of(s, {p for r, p in first if r == R.ref}, goals[R.ref], {R.ball[x.pads[l][e].pad_number] for l in x.src_of for e in (0, 1) if ends[l][e] is R},
                  via_of_own(R))
        at = {R.ball[x.pads[l][e].pad_number]: num[l] for l in x.legs for e in (0, 1) if ends[l][e] is R}
        for i, a in enumerate(a_ for a_ in s.agents if a_.start):
            a.num = at[a.key[1]] = len(num) + 1 + i
        whose(s, at)
        shut = shut_in(s)
        if shut:
            nm = {R.ball[p.pad_number]: p for p in R.pads}
            print(f'  ONE SEARCH {R.ref}: no way for them on the bare part, before any lane -- left to the steps after: '
                  + ', '.join(f'{nm[a.key[1]].pad_number} ({x.pcb.nets[a.net].name})' for a in shut), flush=True)
            s.agents = [a for a in s.agents if a not in shut]
    bus_events.doing('the pads beside the parts, and their ways on')
    pads = pads_of(x, S, bars, lines) + hangs
    for R in x.Rs:
        # (the place of a pad beneath an array that a field walled in is its party's to find: none kept for it beside)
        for it in [it for it in R.resv.items if isinstance(it[1], tuple) and it[1] and it[1][0] == 'pad']:
            del R.resv.items[it]
    lanes, of = [], {}
    for l in x.legs:
        es = []
        for e in (0, 1):
            s = S[ends[l][e].ref]
            st, more = lane_end(s, x.pads[l][e], x.pcb.nets[x.nid[l]], x.rules['via_size'])
            es.append((s, st, more))
        lanes.append(OS.Lane(l, x.nid[l], es, num[l]))
        of[l] = l
    # (a pair is one party of two legs: one_pairs)
    if two:
        by = {L.key: L for L in lanes}
        lanes = [as_pair(own[L.key], L, by[two[L.key]], kin.get(L.key)) if L.key in two else L for L in lanes if L.key not in two.values()]
        of.update((m, l) for l, m in two.items())

    matched = [list(dict.fromkeys(of[l] for l in g)) for x_ in xs for g in one_matched.groups_of(x_)]
    bytes_ = [list(dict.fromkeys(of[l] for l in g)) for x_ in xs for g in one_layer.bytes_of(x_, x_.ground)]

    def begun(order, known=None):
        """the search on all that is read, the lanes taken in `order`; `known`: Search's"""
        search[0] = OS.Search(list(S.values()), lanes, {l: kin.get(l) or gaps[ends[l][0].ref, ends[l][1].ref] for l in x.legs}, order, via=FL.VIA, pads=pads, known=known,
                              inside=getattr(xs[0], 'inside', False))
        for x_ in xs:
            way_round(x_).begin(search[0])
        if matched:
            search[0].set_matched(matched, one_matched.pace_of(xs[0], planned(x.rules)[0]), FL.STEP_MM)
        if bytes_:
            search[0].set_bytes(bytes_, one_layer.price_of(search[0].pace, FL.STEP_MM), DIVE[2], xs[0].poured)
        return search[0]
    known, boths = None, None
    if forks is not None:
        first = begun(list(x.legs))
        boths, known = leaving(x, S, first), asked_alike(first)
        first = search[0] = None            # (each copy begins one of its own)
        print(f'  ONE SEARCH: the board read once for every start, in {time.time() - t0:.1f} s', flush=True)
        start = forks.go()
        if start is None:
            return None
        for x_ in xs:
            x_.start, x_.legs = start, sorted(x_.legs, key=lambda l: x_.start_key(l, start))       # noqa: B023
        x.start, x.legs = start, [*(l for x_ in xs for l in x_.legs), *x.src_of]
        at = {l: i for i, l in enumerate(x.legs)}
        lanes.sort(key=lambda L: at[L.key])
        hangs.sort(key=lambda a: (isinstance(a, OS.Out), at[two[a.lane] if a.leg else a.lane]))
        pads[len(pads) - len(hangs):] = hangs
    order = []
    for x_ in xs:
        nat, rv = x_.nat, FL.rivers(x_.st) if x_.start not in (0, 1, 2, 3) else {}
        key = {0: lambda l: l, 1: lambda l: (nat[l][0], l), 2: lambda l: (-nat[l][0], l), 3: lambda l: (nat[l][1], l)}         # noqa: B023
        order += sorted(x_.legs, key=key.get(x_.start, lambda l: (rv.get(l, len(rv)), l)))          # noqa: B023
    order += list(x.src_of)
    print(f'  ONE SEARCH: {len(lanes)} lanes ({len(two)} of them pairs), other parties ' + ', '.join(f'{r} {len(s.agents)}' for r, s in S.items())
          + f', pads of other parts {sum(isinstance(a, OS.Pad) for a in pads)}, {sum(isinstance(a, OS.On) for a in pads)} with a way on to find; read in {time.time() - t0:.1f} s', flush=True)
    begun(order, known).tell = bus_events.search_progress('ends', f'order {x.start + 1}')
    search[0].tell('looking for places', len(order), len(order))
    search[0].set_leaving(leaving(x, S, search[0]) if boths is None else boths)
    ok = x.A.settled = search[0].run(told, len(search[0].lanes) if brief else None)
    if brief and not ok:
        return
    for _again in range(3) if ok else ():
        # (a ball let out on its own layer into a pocket between the lanes: nothing laid later reaches it. It takes a via instead)
        stuck = [a for a in shut_outside(x, S, search[0], xs[0].lane_ways.beside) if a.choices or a.walk is not None and a.walk.any()]
        if not stuck:
            break
        for a in stuck:
            a.flat = False
        ok_ = search[0].lay_again({a.key for a in stuck})
        nm = {(R.ref, R.ball[p.pad_number]): f'{R.ref}.{p.pad_number}' for R in x.Rs for p in R.pads}
        print(f'  ONE SEARCH: let out flat into a pocket between the lanes: {", ".join(nm[a.key] for a in stuck)} -- ' + ('by a via now' if ok_ else 'no other way for them'), flush=True)
        if not ok_:
            break
    x.A.no_room = search[0].no_room() if search[0].several else []
    if x.A.no_room:
        print(f'  ONE SEARCH: {len(x.A.no_room)} lane(s) cross another bus\'s where neither has room for a dive: {", ".join(x.A.no_room[:6])}', flush=True)
    if search[0].boths:
        print(f'  ONE SEARCH: pairs that leave apart: {search[0].told_apart(lambda n: x.pcb.nets[n].name) or "none"}', flush=True)
    x.A.ways = search[0].handed_on()
    x.A.kept_apart = search[0].kept_apart(planned(x.rules)[3] - 1e-3, x.src_of)
    x.A.kept_apart |= {m for l, m in two.items() if l in x.A.kept_apart}
    for R in x.Rs:
        out = write_back(S[R.ref], search[0], {l: (of[l], 0 if ends[l][0] is R else 1) for l in x.legs if R in ends[l] and l not in x.src_of},
                         {l: (of[l], 0 if ends[l][0] is R else 1, R.ball[x.pads[l][0 if ends[l][0] is R else 1].pad_number], x.nid[l]) for l in x.src_of if R in ends[l]})
        cut = sorted(FL.unserved(R) - R.un0)
        nm = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        print(f'  ONE SEARCH {R.ref}: {sum(k[0] != "#" for k in R.routes)} lanes, {len(out)} balls out on their own layer, '
              f'{len(R.resv.match)} of {len(R.resv.items)} kept places given; '
              f'cut off by today\'s plan {[nm.get(b, b) for b in cut]}; AUDIT {FL.audit(R)}', flush=True)
    without_way(xs)
    for R in x.Rs:
        nm = {R.ball[p.pad_number]: p for p in R.pads}
        for b, g in goals[R.ref].items():
            w = search[0].way.get((R.ref, b))
            print(f'  ONE SEARCH: {x.pcb.nets[nm[b].net_id].name} ({R.ref}.{nm[b].pad_number}) to its pad close by: '
                  + ('NO WAY' if w is None else 'by a via and out, the rest left to a later step' if w[5] is None else f'on {g.layer} all the way' if len(w[5]) < 3 else f'by a via and on {w[5][2]} to one at that pad'), flush=True)
    print(f'  ONE SEARCH: NO PLACE FOR A CHANGE OF LAYER ON ITS WAY: {[l for x_ in xs for l, r in between(x_, x.nid).items() if not r[1]]}', flush=True)
    for B in dict.fromkeys(x_.Bs[0] for x_ in xs):
        its = {l for x_ in xs if x_.Bs[0] is B for l in x_.legs}
        B.loose = [a.key[1] for a in hangs if a.lane in its and search[0].way.get(a.key) is None] \
            + [l for l in x.src_of if B is xs[0].Bs[0] and search[0].way.get(of[l]) is None]          # (a net between two parts with no way: nobody's lane)
        B.later = [round((w[0] - 2 * FL.VIA) / FL.STEP_MM, 3) for a in hangs if a.lane in its and a.at is not None for w in (search[0].way.get(a.key),)
                   if w is not None and w[6] == a.later]
    late = [a.key[1] for a in hangs if a.at is not None and search[0].way.get(a.key) is not None and search[0].way[a.key][6] == a.later]
    if late:
        print(f'  ONE SEARCH: pads on the lanes\' own nets left to the later steps, round what stands there: {", ".join(late)}', flush=True)
    x.A.bytes_said = [{'nets': [x.pcb.nets[x.nid[l]].name for l, k in of.items() if k in b], 'layer': L, 'price': round(search[0].off_price, 3), 'cost': cost}
                      for b, L, cost in search[0].bytes_said()]
    global LAST
    LAST = search[0]
    return ok


def without_way(xs):
    """the other nets that a search of the buses `xs` has left with no copper have no way: a lane of theirs is counted with the lanes (R.loose), and not once more at its other end (worth). It
    is so of a state another process has found, too, and has to be said where that is put on the arrays: twice counted, a field was not what it had been, and was searched again"""
    for x in xs:
        for R in x.Rs:
            x.walled0[R.ref] = [k for k in R.others if k not in R.routes]


def asked_alike(search):
    """WHAT EVERY START ASKS, WHATEVER ORDER IT TAKES THE LANES IN, asked once, before this process is copied for them (lattice_group.Forks): the ways between the parts, straight on
    and round what stands between, the trees they are made of, the passages they lead through; and what each lane would pay with nobody there (given back: Search's `known`). Every start
    worked all of it out for itself: on a large board a minute of each, and its tables stood four times in the memory. Read here they stand once, and nobody writes to them"""
    gaps = {id(g): g for g in search.gap_of.values()}.values()
    bus_events.doing('what every order of the lanes asks alike')
    for g in gaps:
        for p in (t.passing for t in (g, *g.thru)):
            if p is not None and isinstance(p.W, lane_ways.Between):
                p.read(search.several)
        g.shut = bool(g.ground)             # (as a search begins: Search.shut_ways)
    for W in {id(t.passing.W.W): t.passing.W.W for g in gaps for t in (g, *g.thru) if t.passing is not None and isinstance(t.passing.W, lane_ways.Between)}.values():
        W.settled()
    no_way = {k for k in bus_events.ticking(list(search.lanes)) if search.alone(k) >= OS.NONE}
    for g in gaps:
        g.shut = False
    return search._bare, no_way


class Window:
    """WHERE A LANE BETWEEN THE SOURCE AND PART B OF A BUS MAY CHANGE LAYER, as the lanes' route will read it (change_places): off
    an end with a via a face zone, off a flat one from the first place a via of its net stands on the way out. Asked for every
    two edge points at once at the ends' TIPS as they are drawn where a lane runs straight out -- nearer its pads by the steps
    short_gap_ends takes off --, and again of a way as found, exactly"""

    def __init__(self, x, B):
        self.x, self.B, self.R, self.near = x, B, (x.A, B), x.nears[B.ref]
        self.edge = [[p for p in ((i, j) for i in range(R.ni) for j in range(R.nj)) if R.edge(p)] for R in self.R]
        self.no, self._free, self._first, self._one = {}, {}, {}, {}
        self.grid = None

    def matrices(self):
        """(every tip against every other: built once, where a search asks)"""
        if self.grid is None:
            x = self.x
            at = [[self.back(R, q, self.near.get(R.ref)[3] * R.m) if FL.on_stretch(R, q, self.near.get(R.ref)) else q for q in qs]
                  for R, qs in zip(self.R, self.edge)]
            xy = [[R.xy(q) for q in qs] for R, qs in zip(self.R, at)]
            off = [change_places.Firsts(x.GP.stands, ps, [FL.NRMV[R.face(q)] for q in qs], x.GP.sz) for R, ps, qs in zip(self.R, xy, self.edge)]
            far = np.array([x.A.face(q) == x.far_face[0] for q in self.edge[0]])
            self.grid = x.GP.table(*xy), off, far, [np.array([q[0] * R.nj + q[1] for q in qs]) for R, qs in zip(self.R, at)]
        return self.grid

    @staticmethod
    def back(R, q, k):
        a, b = FL.NRMV[R.face(q)]
        return q[0] - k * a, q[1] - k * b

    def rooms(self, net):
        _t, off, far, _at = self.matrices()
        return np.where(far, np.inf, off[0].of(net)), off[1].of(net)

    def free(self, net, flat):
        """[a, b]: has a lane of `net` a place for a change at all, its ends flat or not"""
        if (net, flat) not in self._free:
            r = self.rooms(net)
            self._free[(net, flat)], = fixed(self.matrices()[0].has(*(r_ if f else None for r_, f in zip(r, flat))))
        return self._free[(net, flat)]

    def change(self, net, e, via):
        """[a, b]: one change between two flat ends (Gap.change): its via at tip e -- `via` [side][c] what one costs there --, or somewhere
        on the way, which the lanes' route has to find: dearer by a dive with no room, and none where the gap is short"""
        ok = self.free(net, (True, True))
        out = np.where(ok, FL.CHANGE, OS.SHUT) + self.no.get((net, e), 0.0)
        if e is None:
            return out + (OS.SHUT if self.short() else FL.TIGHT)
        r, at = self.rooms(net)[e], self.matrices()[3][e]
        c = np.where(r == 0, via[e][at], OS.SHUT)
        return out + (c[:, None] if e == 0 else c[None, :])

    def short(self):
        return bool(FL.SHORT) and self.x.aparts[self.B.ref] < FL.short_len(self.x.rules)

    def tips(self, ends):
        """the lattice points two ends [(points [(layer, point)], via)] are drawn to"""
        out = []
        for R, (ps, _v) in zip(self.R, ends):
            n = self.near.get(R.ref)
            out.append((FL.near_trim(R, {'pts': ps}, n[0], n[3] * R.m)[0] if FL.on_stretch(R, ps[-1][1], n) else ps)[-1][1])
        return out

    def exact(self, net, ends, stands=None, pair=False):
        """(the two tips in mm, how far off each a via first stands: inf for an end with a via, one by the source's far face, a pair's)"""
        xy, first = [], []
        for R, c, (ps, v) in zip(self.R, self.tips(ends), ends):
            face, t = R.face(ps[-1][1]), R.xy(c)
            xy.append(t)
            if v is not None or pair or R is self.x.A and face == self.x.far_face[0]:
                first.append(np.inf)
                continue
            key = (R.ref, c, face, net)
            if stands is not None or key not in self._first:
                got = float(change_places.first(stands or self.x.GP.stands, [t], [FL.NRMV[face]], net, self.x.GP.sz.zone, self.x.GP.sz)[0])
                if stands is not None:
                    first.append(got)
                    continue
                self._first[key] = got
            first.append(self._first[key])
        return xy, first

    def has(self, xy, first):
        key = (tuple(xy[0]), tuple(xy[1]))
        if key not in self._one:
            self._one[key] = self.x.GP.table(xy[:1], xy[1:])
        return bool(self._one[key].has([first[0]], [first[1]])[0, 0])

    def sure(self, net, ends, Ls, e, a, b, taken):
        """Gap.sure: of the way found; `taken` [tip]: another's copper keeps a via off it as things stand"""
        xy, first = self.exact(net, ends)
        now = [np.inf if t else f for t, f in zip(taken, first)]
        if Ls[0] == Ls[1]:
            return {}, self.has(xy, now)
        if not self.has(xy, first) or e is not None and first[e] != 0:
            self.no.setdefault((net, e), np.zeros((len(self.edge[0]), len(self.edge[1]))))[a, b] = OS.SHUT
            return None
        if e is None:
            return {}, self.has(xy, now)
        c = self.tips(ends)[e]
        now[e] = np.inf
        return {e: c[0] * self.R[e].nj + c[1]}, self.has(xy, now)


def window(x, B):
    got = x.__dict__.setdefault('windows', {})
    if B.ref not in got:
        got[B.ref] = Window(x, B)
    return got[B.ref]


# (WHAT STANDS STRAIGHT AHEAD OF AN END ON ITS LAYER, by lattice_ends.Fronts' level: blocked with no room for a via, no end; copper within reach, nothing.
# A model that knew no ways took that for a change of layer; here the way from that very end is measured past what stands, and a lane that has 1.6 mm turns)
AHEAD = (0.0, 0.0, FL.FRONT2)

# what a dive costs a lane by how many of its ends have a via, as the lanes' route prices it (whole_solve: a via each change, each via of
# a net past two five more): a flat one two changes, one with one via a change (its via end takes the other layer), one with two 2 + 2 x 5
# -- and TIGHT more, as a change that no tip holds a place for (Window.change): nobody has kept it room, the lanes' route has to find it
DIVE = tuple(n * FL.VIA + FL.TIGHT for n in (2, 1, 12))


def between(x, nid=None):
    """{lane: (the layers it runs on between its ends, has it a place for a change of layer)} of the field as it stands on the arrays, all
    its copper there: as the lanes' route finds it. `nid`: the nets of every bus's lanes laid with these"""
    tracks, vias, w = [], [], x.rules['fan_track']
    for R in x.Rs:
        for k, r in R.routes.items():
            net = (nid or x.nid)[k] if k in (nid or x.nid) else R.others[k][0]
            q = [R.xy(p) for _L, p in r['pts']]
            tracks += [(*a, *b, w, La, net) for a, b, (La, _p), (Lb, _q) in zip(q, q[1:], r['pts'], r['pts'][1:]) if La == Lb]
            if r['via'] is not None:
                vias.append((*R.xy(r['via']), x.rules['via_size'], net))
        vias += [(*R.xy(p), x.rules['via_size'], it[0]) for p, it in R.resv.match.items()]
    all_ = x.GP.stands.plus(vias, tracks, x.GP.hole)
    out = {}
    for l in x.legs:
        B = x.dst_of[l]
        a, b = x.A.routes.get(l), B.routes.get(l)
        if a is None or b is None:
            continue
        e, (La, Lb) = a.get('tip'), (a['exit'][0], b['exit'][0])
        on = (La,) if La == Lb else (Lb,) if e == 0 else (La,) if e == 1 else (La, Lb)
        if b.get('under') is not None:
            out[l] = on, False              # (its end stands at the front of the part it goes under, across a short gap)
            continue
        ends = [(r['pts'], r['via'] if e != k else r['exit'][1]) for k, r in enumerate((a, b))]
        out[l] = on, window(x, B).has(*window(x, B).exact(x.nid[l], ends, all_, l in x.mate))
    return out


class WayRound:
    """HOW MANY LANES FIT ON THE WAY ROUND THE PARTS of a bus, place by place and layer by layer (round_room), as the queue asks it: a
    lane that ends round a side rides the walk from that end of the front on. One that lies flat at an end is on its pads' layer all
    the way, one with a via at both ends on any. Where its layer is full it owes a dive (DIVE); where every layer
    is -- or its own, with no room for a change --, one of those that ride there must be put off. A pair rides as two lanes"""

    def __init__(self, x):
        self.x, G = x, x.RW.G
        names = {x.pcb.nets[n].name for n in x.nid.values()}
        beside = round_room.Beside(G.pcb, x.layers, *planned(x.rules), edge=board_rules.edge_clear(x.pcb),
                                   skip={R.ref for R in x.Rs}, nets={i for i, n in G.pcb.nets.items() if n.name in names})
        self.W = round_room.Round(beside, G.E.coords)
        self.f = {1: G.f0, 2: G.f1}
        s = self.W.s
        self.way = {1: np.argsort((G.f0 - s) % G.L, kind='stable'), 2: np.argsort((s - G.f1) % G.L, kind='stable')}
        self.rank = {k: np.argsort(v) for k, v in self.way.items()}
        self.row = {L: i for i, L in enumerate(x.layers)}
        self.at, self.search, self._got = {}, None, (None, None)

    def begin(self, search):
        """asked by `search` from here on: nothing of another's is kept"""
        self.search, self._got = search, (None, None)

    def ends(self, B, L, parts):
        """part B's edge points on layer L, by part_place: which side each lies round (0: the front), and how far on that way"""
        G, s = self.x.RW.G, self.W.s
        side = np.array([p[1] for p in parts])
        near = [int(np.argmin(np.minimum((s - p[4] - self.x.RW.cut) % G.L, (p[4] + self.x.RW.cut - s) % G.L))) for p in parts]
        self.at[(B.ref, L)] = side, np.array([self.rank[k][i] if k else 0 for k, i in zip(side.tolist(), near)])

    def held(self, Ls, B):
        """(the layer a lane by layers Ls to part B lies on from end to end, or None; it cannot leave it)"""
        A = self.x.A
        if Ls[0] != Ls[1] or (Ls[0] != A.pad_layer and Ls[1] != B.pad_layer):
            return None, False
        return self.row[Ls[0]], Ls[0] == A.pad_layer and Ls[1] == B.pad_layer and self.short(B)

    def short(self, B):
        return bool(FL.SHORT) and self.x.aparts[B.ref] < FL.short_len(self.x.rules)

    def ride(self, j, Ls, b):
        """(the side, how far on it, its layer, bound to it) of lane j ending at edge place b of its part, None in the front"""
        B = self.x.dst_of[j]
        side, on = self.at[(B.ref, Ls[1])]
        return (int(side[b]), int(on[b]), *self.held(Ls, B)) if side[b] else None

    def riders(self, but=None):
        return {j: r for j, w in self.search.lanes_laid() if j != but and j in self.x.nid and w[5]['thru'] is None
                for r in (self.ride(j, w[1], w[4][1]),) if r is not None}

    def room(self, side, riders):
        """[layer, place along the way]: what is left of each layer's room beside those held to it; [place]: of all beside all"""
        near = self.W.cap[:, self.way[side]]
        held, loose = np.zeros(near.shape, int), np.zeros(near.shape[1], int)
        for j, (k, on, L, _b) in riders.items():
            if k == side:
                (loose if L is None else held[L])[:on + 1] += self.search.lanes[j].legs if self.search is not None and j in self.search.lanes else 1
        left = np.maximum(near - held, 0)
        return left, left.sum(0) - loose

    def price(self, lane, Ls):
        """[b]: what the way round costs one lane more"""
        se = self.search
        if self._got[0] != (lane.key, se.asked):
            self._got = ((lane.key, se.asked), {})
        memo, B = self._got[1], self.x.dst_of[lane.key]
        L, bound = self.held(Ls, B)
        n = (Ls[0] != self.x.A.pad_layer) + (Ls[1] != B.pad_layer)
        if (L, bound, n) not in memo:
            if 'riders' not in memo:
                memo['riders'] = self.riders(lane.key)
            out = {}
            for k in (1, 2):
                left, every = self.room(k, memo['riders'])
                hard = every < lane.legs
                full = left[L] < lane.legs if L is not None else np.zeros(len(every), bool)
                pay = np.full(len(every), OS.SHUT)
                for j, (k2, on, L2, _b) in memo['riders'].items():
                    if k2 == k:
                        c = np.where(hard[:on + 1] | (L2 == L), se.p[j] if se.pen else se.pres, OS.SHUT)
                        pay[:on + 1] = np.minimum(pay[:on + 1], c)
                must = hard | full if bound else hard
                out[k] = np.minimum(np.maximum.accumulate(np.where(must, pay, 0.0)) + lane.legs * DIVE[n] * np.maximum.accumulate(full & ~must), OS.SHUT)
            memo[(L, bound, n)] = out
        got = memo[(L, bound, n)]
        side, on = self.at[(B.ref, Ls[1])]
        return np.where(side == 1, got[1][on], np.where(side == 2, got[2][on], 0.0))

    def over(self, lane, w):
        """the lanes that must be put off for this one to get round by way w: at each place with no room the one that costs least"""
        me, se, off = self.ride(lane.key, w[1], w[4][1]), self.search, set()
        if me is None:
            return off
        k, on, L, bound = me
        riders = self.riders(lane.key)
        while True:
            left, every = self.room(k, riders)
            bad = np.nonzero((every[:on + 1] < lane.legs) | (bound and L is not None and left[L][:on + 1] < lane.legs))[0]
            if not len(bad):
                return off
            i = int(bad[0])
            who = [j for j, r in riders.items() if r[0] == k and r[1] >= i and (every[i] < lane.legs or r[2] == L)]
            if not who:
                return off
            j = min(who, key=lambda j_: (se.p[j_], str(j_)))
            off.add(j)
            del riders[j]

    def short_of(self, rides):
        """(how many lanes have no room on any layer, [those that owe a dive]) of `rides` {lane: ride}, taken the shortest first"""
        none, dive, there = 0, [], {}
        for j in sorted(rides, key=lambda j_: (rides[j_][1], str(j_))):
            k, on, L, bound = rides[j]
            left, every = self.room(k, there)
            full = L is not None and bool((left[L][:on + 1] < 1).any())
            if (every[:on + 1] < 1).any() or full and bound:
                none += 1
            elif full:
                dive.append(j)
            there[j] = rides[j] if not full else (k, on, None, False)
        return none, dive


def way_round(x):
    if getattr(x, 'WR', None) is None:
        x.WR = WayRound(x)
    return x.WR


def planned(r):
    """(track, clearance, grid, pitch) the lanes' route plans its lanes at, by the rules `r` (braid's CLEAR, LANE_MIN)"""
    clr = r['clearance'] + rules.HUG_OVER
    return r['track'], clr, r.get('grid', 0.025), r['track'] + clr + 0.02


def side_bars(rules):
    """mm, centre to centre, on any two lattices: (another's track off a track; another's via off a track of the pads' layer, of another
    layer; another's via off a via) -- Array.near_tables' and via_pitch's own"""
    w, _s, _sp = RE.fine_rules(rules)
    clr, via, grid = rules['clearance'], rules['via_size'], rules.get('grid', 0.025)
    near = via / 2 + clr + w / 2
    return (w + clr + 0.005 + grid / 2, near, max(near, via / 2 + clr + 0.005 + rules['track'] / 2 + grid / 2), RE.via_pitch(via, clr, rules))


def targets(x, S, gaps, boxes, sides, lane_nets=None, refs=None, taken=None):
    """{part: {ball: Goal}}: THE SHORT NETS THAT ARE NO LANES -- each ball or pin of no poured net, no rail and no lane whose net's nearest other pad stands
    outside its part, on its pads' layer (or right beneath one that is): in the area of the bus's parts, where the bus's lanes pass, or no farther off than the two vias it saves
    are worth. It runs there.
    WHERE IT STANDS IN THE BUS'S ORDER: its pad between the parts as a lane that came to it; beside or behind its own part, as one that ends
    beyond every lane on that side -- a lane that leaves farther from the front than it does has to cross it, one nearer has not. `lane_nets`, `refs`:
    the lanes' nets and the parts of every bus laid with this one; `taken` {a pad's middle: pad_via's place at it} so far"""
    A, RW = x.A, x.RW
    hull = (min(b[0] for b in boxes.values()), min(b[1] for b in boxes.values()), max(b[2] for b in boxes.values()), max(b[3] for b in boxes.values()))
    refs, lane_nets, taken = refs or {R.ref for R in x.Rs}, lane_nets or set(x.nid.values()), {} if taken is None else taken
    inside = lambda q, b, e=0.0: b[0] + e <= q[0] <= b[2] - e and b[1] + e <= q[1] <= b[3] - e         # noqa: E731
    by = collections.defaultdict(list)
    for r, f in x.pcb.footprints.items():
        for p in f.pads:
            if p.net_id and p.pad_type != 'np_thru_hole':
                by[p.net_id].append((r, p))
    reach = 2 * FL.VIA / FL.STEP_MM
    copper = board_copper(x, S, [(hull[0] - reach, hull[1] - reach), (hull[2] + reach, hull[3] + reach)], max(x.rules['fan_track'], x.rules['track']))
    out, far_off = {R.ref: {} for R in x.Rs}, 1e6
    (x0, y0, x1, y1), sc = RW.SB, RW.scut
    front = (sc - y0) + (x1 - x0) + (y1 - y0) / 2           # (the middle of the source's front, and of the parts', in the bus's order)
    faced = RW.G.order((RW.G.f0 + ((RW.G.f1 - RW.G.f0) % RW.G.L) / 2) % RW.G.L, RW.cut)
    for R in x.Rs:
        s, pl = S[R.ref], R.pad_layer
        g = gaps[x.Bs[0].ref] if R is A else gaps[R.ref]
        pts = [s.xy(int(c)) for c in s.edge]
        U = np.array(pts, float)
        (xa, ya), (xb, yb) = s.xy(0), s.xy(s.n - 1)
        rim = (min(xa, xb), min(ya, yb), max(xa, xb), max(ya, yb))
        for q in R.pads:
            n = q.net_id
            if not n or n in lane_nets or n in R.plane_nets or n in rails_(R) or q.pad_number in R.served or R.ball[q.pad_number] in out[R.ref]:
                continue
            far = [(math.hypot(p.global_x - q.global_x, p.global_y - q.global_y), r, p) for r, p in by[n] if r != R.ref]
            if not far:
                continue
            _d, r, p = min(far, key=lambda t: (t[0], t[1], t[2].pad_number))
            if pl not in p.layers:
                # (one of the net on this layer right over that one -- a capacitor on the front, a choke on the back beneath it -- is the same place)
                _d, r, p = min((t for t in far if pl in t[2].layers and abs(t[2].global_x - p.global_x) < (t[2].size_x + p.size_x) / 2
                                and abs(t[2].global_y - p.global_y) < (t[2].size_y + p.size_y) / 2), key=lambda t: (t[0], t[1], t[2].pad_number), default=(_d, r, p))
            t = (p.global_x, p.global_y)
            if r in refs or pl not in p.layers or inside(t, boxes[R.ref]):
                continue
            past = x.along(t) > x.GP.face
            if not ((R is not A or past) and inside(t, hull)) and FL.STEP_MM * _d > 2 * FL.VIA:
                continue

            def ways(t, L, n=n, rim=rim, U=U):
                """([edge point] the price of the way from there to t on layer L, SHUT where none is clear of the board; [edge point, 2] its turn, t itself where it has none)"""
                T, ok = copper.ways(t, U, n, L)
                T[0, np.abs(T[0] - U).max(1) < 1e-9] = t
                # (out of the part's lattice at once, and not along its rim: what stands on that is the search's)
                d = T - U
                q = U + d * (0.05 / np.maximum(np.hypot(d[..., 0], d[..., 1]), 0.05))[..., None]
                ok &= ~((q[..., 0] >= rim[0] - 1e-6) & (q[..., 0] <= rim[2] + 1e-6) & (q[..., 1] >= rim[1] - 1e-6) & (q[..., 1] <= rim[3] + 1e-6))
                # (asked from the pad on: where both are clear the one that leaves the edge by its diagonal run)
                return np.where(ok.any(0), FL.STEP_MM * eight_ways.length(U, t), OS.SHUT), np.where(ok[1][:, None], T[1], T[0])
            run, turn = ways(t, pl)
            run, turn = np.minimum(run + rim_of(x, s)[0], OS.SHUT), {None: turn}
            # (one that stands on the lattice of another part is a party there: its via is its own to find)
            theirs = any(inside(t, FL.box_of(R2)) for R2 in every(x) if R2 is not R)
            if t not in taken:              # (one via at a pad, whoever comes)
                taken[t] = None if theirs else pad_via(x, p, t, [v[1] for v in taken.values() if v is not None], copper, pl)
            end = taken[t]
            # (...or by a via, on along another layer to that one)
            low = {}
            for L in s.rows[1:s.nl] if end is not None else ():
                on, turn[L] = ways(end[1], L)
                on = np.minimum(on * (1 + FL.VIA * off_planes(x)[L][1] / FL.STEP_MM) + rim_of(x, s)[s.row[L]] + FL.STEP_MM * math.dist(t, end[1]), OS.SHUT)
                if on.min() < OS.NONE:
                    low[L] = on
            if run.min() >= OS.NONE and not low:
                print(f'  ONE SEARCH: {x.pcb.nets[n].name} ({R.ref}.{q.pad_number}): no way clear to {r}.{p.pad_number} close by', flush=True)
                continue
            ft = RW.frame(t)
            oa, ob = RW.wf.perim_s(ft, RW.SB, sc), RW.G.order(RW.G.s(ft), RW.cut, ft)
            if R is A:
                at = (g.oa, np.full(len(pts), ob if past else -far_off if oa < front else far_off))
            else:
                at = (np.full(len(pts), oa if ft[0] < RW.box[R.ref][0] else -far_off if ob < faced else far_off), g.ob[pl])
            low = {L: (on, at if R is A else (at[0], g.ob[L])) for L, on in low.items() if R is A or L in g.ob}

            def points(i, L=None, turn=turn, to={None: t, **{L: end[1] for L in low}}, pts=pts):         # noqa: B006
                got, u = [], pts[i]
                for v in (tuple(turn[L][i].tolist()), tuple(to[L])):
                    k = math.ceil(math.dist(u, v) / 0.1 - 1e-9)
                    got += [(u[0] + (v[0] - u[0]) * j / k, u[1] + (v[1] - u[1]) * j / k) for j in range(1, k + 1)]
                    u = v
                return got
            # (ITS OWN VIA AND THE ONE AT THE PAD are two holes of one net: a via's pitch apart like any two. Where the pad stands that near the part, a
            # via at the rim stood in the one at the pad)
            room = None if end is None else np.hypot(*np.meshgrid(*[np.array([s.xy(c)[k] for c in cs]) - end[1][k] for k, cs in ((0, range(0, s.n, s.nj)), (1, range(s.nj)))],
                                                                  indexing='ij')).ravel() >= RE.via_pitch(x.rules['via_size'], x.rules['clearance'], x.rules) - 1e-6
            out[R.ref][R.ball[q.pad_number]] = OS.Goal(pl, run, at, g, points, end, (2 if theirs else 3) * FL.VIA, sides, x.along(t) - x.GP.face, theirs, low, room,
                                                         np.minimum(FL.STEP_MM * eight_ways.length(np.array(pts), t) + rim_of(x, s), OS.SHUT)[:s.nl], turn)
    return out


def pad_via(x, p, t, taken, copper, layer):
    """([(x, y)] the track on `layer` from pad p's middle t to the nearest place a via of its net stands clear of the copper of the board's other nets on every
    layer (`copper`: board_copper), of every via and of the vias `taken`, that place, where the track turns) or None: none within three vias of it"""
    via, clr = x.rules['via_size'], x.rules['clearance']
    vv, grid, reach = RE.via_pitch(via, clr, x.rules), x.rules.get('grid', 0.025), 3 * via
    pads = [o for f in x.pcb.footprints.values() for o in f.pads if o.net_id != p.net_id
            and math.hypot(o.global_x - t[0], o.global_y - t[1]) < reach + via + clr + RE.pad_reach(o)]
    vias = [(v.x, v.y) for v in x.pcb.vias] + list(taken)
    # (a track of another net on whatever layer, a lane an earlier bus laid among them: the via stood on one)
    wires = [((s.start_x, s.start_y), (s.end_x, s.end_y), via / 2 + clr + h - 1e-6) for s, h in copper.segs if s.net_id != p.net_id]
    boxes = [FL.box_of(R) for R in every(x)]
    k = int(reach / (2 * grid))
    for d, i, j in sorted((math.hypot(i, j), i, j) for i in range(-k, k + 1) for j in range(-k, k + 1)):
        q = (t[0] + i * 2 * grid, t[1] + j * 2 * grid)
        if d * 2 * grid > reach or any(math.hypot(q[0] - v[0], q[1] - v[1]) < vv for v in vias) \
                or any(b[0] <= q[0] <= b[2] and b[1] <= q[1] <= b[3] for b in boxes):
            continue
        if any(RE.pad_gap(o, q) < via / 2 + clr - 1e-6 for o in pads) or any(FL.seg_dist(q, a, b) < bar for a, b, bar in wires) \
                or any(math.hypot(q[0] - hx, q[1] - hy) < via / 2 - copper.half + need + r for hx, hy, r, need in copper.holes):
            continue
        for v in eight_ways.turn_of(t, q):
            if copper.clear(t, v, p.net_id, layer) and copper.clear(v, q, p.net_id, layer):
                return stepped([t, v, q]), q, v
    return None


def worth_of(xs):
    """(the worth of the field of the buses `xs`, laid in one queue: their own added up, what stands at a part of several of them counted once -- a via that two lanes of
    one line share, too --, and what two lanes of two of them owe where their ways meet, [each bus's own])"""
    x, lines, own, had = as_one(xs), [], [], []
    for x_ in xs:
        got = []
        own.append(worth(x_, x.nid, [R for R in x_.Rs if R not in had], got))
        had += x_.Rs
        lines.append(got)
    bad, vias, own_out, es = sum(w[0] for w in own), sum(w[1] for w in own), sum(w[2] for w in own), []
    out = own_out
    at = collections.Counter((R.ref, r['line'], r['via']) for R in x.Rs for r in R.routes.values() if r.get('line') is not None and r['via'] is not None)
    vias -= sum(n - 1 for n in at.values())
    for n, A in enumerate(lines):
        for l, at, x_ in A:
            for B in lines[n + 1:]:
                for m, at2, y_ in B:
                    if any(lane_ways.change_sides(at[L], at2[L], getattr(x, 'inside', False)) for L in at.keys() & at2.keys()):
                        out += 1
                        if OS.Gap.clash(x_, y_):
                            bad += 1
                        else:
                            es.append(((l, x_[2]), (m, y_[2])))
    return (bad, vias + (FL.VIA * (out - own_out) if len(x.layers) == 2 else dives(es)), out, round(sum(w[3] for w in own), 3)), own


def dives(es):
    """what the pairs of lanes `es` [((lane, what a dive costs it, None: it has none), the other's)] cost that stand out of order on one layer or meet there: a
    lane that dives does it once for all it lies across, the one that dives for the most of them at the least a pair first, then the rest"""
    x = 0.0
    while es:
        n = collections.Counter(p for e in es for p in e if p[1] is not None)
        top = min(n, key=lambda t: (t[1] / n[t], t[0]))
        es = [e for e in es if top[0] not in (e[0][0], e[1][0])]
        x += top[1]
    return x


def worth(x, nid=None, count=None, lines=None):
    """the field's worth as it stands on the arrays, least first, by the prices and the order the search chose it by: (what must not be --
    a lane without an end or without a way between them, a pad on its net that hangs on nothing, a party without copper that had some on the bare array, two lanes that cannot leave one layer out of order, an end
    with a blocked front, a lane with no room round a part --, vias at the ends and between them + what a lane pays that must dive (DIVE), runs
    beside a small part on its layer or on a plane's (ways_on), the pairs out of order on one layer, mm of its ways).
    ON TWO LAYERS THE VIAS ARE COUNTED: those at the ends and one for each lane that has to change its layer on the way -- for each pair out of order on one layer, for a lane that the way round a part or straight
    under one has no room for. The search's prices for a dive (DIVE: a lane with two vias at its ends twelve) and for a small part passed lead it to a field; what comes of it they do not say: the lanes' route
    has no price for small parts there, and a lane that must dive comes in on the other layer, one via. Over 128 pairs of boards of one bench whose lanes were laid with different vias the prices had 81 in the
    right order, the count 112. Over more layers the lanes' route does charge both, and the prices order boards no worse than the count. One of several buses:
    `nid` the nets of all their lanes, `count` the parts whose parties it counts, `lines` filled with (lane, {layer: its way's turns, a step inside its part before and after them}, as
    Gap.stand)"""
    bad, paid, mm, L, U, rides, cost_of, WR, ways, two = 0, [], 0.0, [], [], {}, {}, way_round(x), between(x, nid), len(x.layers) == 2
    together, long = one_matched.groups_of(x), {}
    drawn, pace = {l for g in together for l in g}, one_matched.pace_of(x, planned(x.rules)[0]) if together else None
    for l in x.legs:
        B = x.dst_of[l]
        a, b = x.A.routes.get(l), B.routes.get(l)
        if a is None or b is None:
            bad += 1
            continue
        (La, pa), (Lb, pb) = a['exit'], b['exit']
        on, free = ways[l]
        if b.get('under') is None:
            C, qc = B, pb
        else:
            C = next(R for R in x.Rs if R.ref == b['under']['part'])
            qc = min(rim(C), key=lambda q: np.hypot(*np.subtract(C.xy(q), b['under']['line'][-1])))
        run, cost, W, (at_a, at_c) = ways_on(x, C)
        i, j = at_a[tuple(pa)], at_c[tuple(qc)]
        bad += all(run[L_][i, j] >= OS.NONE for L_ in on)
        paid.append((a['via'] is not None) + (b['via'] is not None) + (La != Lb)
                    + min(x.plane[L_][0] + x.plane[L_][1] * min(float(W.length(L_)[i, j]), 1000.0) if two else cost[L_][i, j] for L_ in on))
        here = part_place(x.RW, B, pb, Lb)
        if b.get('under') is not None:
            here = (b['under']['at'], 0) + tuple(here[2:])
        if here[1]:
            WR.ends(B, 'here', [here])
            rides[l] = (here[1], int(WR.at[(B.ref, 'here')][1][0]), *WR.held((La, Lb), B))
            cost_of[l] = DIVE[(a['via'] is not None) + (b['via'] is not None)]
        n = (a['via'] is not None) + (b['via'] is not None) + (La != Lb and len(on) == 1)
        L.append((l, x.RW.source(pa)[0], here[0], set(on), DIVE[n] if free else None, window(x, B).short()))
        if lines is not None:
            # (as the search laid it: two lanes of two buses meet by the ways they take, and the shortest there is may be neither's)
            laid = {L_: np.array(b['way'][L_], float) for L_ in on if L_ in b.get('way', ())}
            on_ = [np.asarray(b['under']['line'][::-1], float).reshape(-1, 2), np.array([B.xy(pb)], float)] if b.get('under') is not None else []
            in_, out_ = (np.array([step_in(R, q)] if getattr(x, 'inside', False) else [], float).reshape(-1, 2) for R, q in ((x.A, pa), (B, pb)))
            lines.append((l, {L_: np.concatenate([in_, laid[L_] if L_ in laid else np.concatenate([p, *on_]), out_]) for L_ in on
                              for p in (W.points(L_, i, j),) if L_ in laid or p is not None},
                          (None, None, L[-1][4], L[-1][5])))
        far = behind(x.RW, B.ref, here, Lb)
        if here[1] == 0 or not np.isnan(far):
            U.append((l, x.RW.source(pa)[0], here[0] if here[1] == 0 else far, set(on), here[1] == 0))
        if x.front:
            bad += (x.front(l, 0, La, pa) == 2) + (x.front(l, 1, Lb, pb) == 2)
        far = min(float(W.length(L_)[i, j]) for L_ in on)
        if b.get('under') is not None:
            q = np.array([*b['under']['line'][::-1], B.xy(pb)], float)
            far += float(np.hypot(*(q[1:] - q[:-1]).T).sum())
        mm += min(far, 1000.0) + (len(a['pts']) - 1) * x.A.h / x.A.m + (len(b['pts']) - 1) * B.h / B.m
        if l in drawn:
            mid = min((pace.track[L_] * one_matched.mm_of(p) for L_, p in (b.get('way') or {}).items() if b.get('under') is None), default=min(far, 1000.0) * pace.track[Lb])
            long[l] = pace.lane(mid, (La, Lb), ((a['pts'], x.A.xy), (b['pts'], B.xy)), 1 + (x.mate.get(l) in drawn))
    # (added exactly: the process that forks its starts has the legs in another order than a start's own copy, and a field worth a last digit less there was searched once more)
    vias = math.fsum(paid)
    for R in x.Rs if count is None else count:
        bad += len(FL.unserved(R) - R.un0) + sum(1 for k in R.others if k not in R.routes and k not in x.walled0[R.ref])
        # (the pads that hang on the lanes: a via of their own, their tracks)
        hung = [t for t in (R.told[1] if getattr(R, 'told', None) is not None else ()) if isinstance(t[5], tuple)]
        vias += sum(t[4] is not None for t in hung)
        mm += sum(math.dist(p, q) for t in hung for p, q in zip(t[3], t[3][1:])) + sum((len(pts) - 1) * R.h / R.m for net, pts in (R.told[2] if hung else ()) if net in {t[1] for t in hung})
    ends = [B for B in x.Bs if count is None or B in count]
    bad += sum(len(getattr(B, 'loose', ())) for B in ends)
    # (the pads of the lanes' nets left to the later steps: two vias each, and how far off their lane they stand)
    late = [d for B in ends for d in getattr(B, 'later', ())]
    vias, mm = vias + 2 * FL.VIA * len(late), mm + sum(late)
    out = [(p, q) for i, p in enumerate(L) for q in L[i + 1:] if p[3] & q[3] and (p[1] - q[1]) * (p[2] - q[2]) < 0]
    clash = [OS.Gap.clash(p[2:], q[2:]) for p, q in out]
    bad += sum(clash)
    none, dive = WR.short_of(rides)
    bad += none
    dive = FL.VIA * (len(dive) + len(out)) if two else float(sum(cost_of[l] for l in dive)) + dives([((p[0], p[4]), (q[0], q[4])) for (p, q), c in zip(out, clash) if not c])
    # (...and a change of layer each for those that cross by the straight way under a part in front, `behind`)
    es = [(p[0], q[0]) for i, p in enumerate(U) for q in U[i + 1:] if p[4] != q[4] and p[3] & q[3] and (p[1] - q[1]) * (p[2] - q[2]) < 0]
    while es:
        n = collections.Counter(l for e in es for l in e)
        top = min(n, key=lambda l: (-n[l], str(l)))
        es, dive = [e for e in es if top not in e], dive + FL.VIA
    # (and what the groups that will be drawn out lack of their longest, one_matched; and each track of a byte that is not on its layer, one_layer)
    lack, on = sum(one_matched.lacking([long[l] for l in g if l in long]) for g in together), {p[0]: p[3] for p in L}
    off = sum(one_layer.tracks_off([(on[l], 1) for l in g if l in on], getattr(x, 'poured', ())) for g in one_layer.bytes_of(x, getattr(x, 'ground', ())))
    return bad, float(vias + dive + FL.VIA * FL.STEP_MM * lack + (one_layer.price_of(pace, FL.VIA * FL.STEP_MM) * off if off else 0.0)), len(out), round(mm, 3)
