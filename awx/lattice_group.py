"""lattice_group.py -- THE GROUP'S ENDS ON THE BALL LATTICE (the group's ends step with GROUP_ENDS_LATTICE=1:
group_ends.py prepares the board, then solve() here answers in place of the group's model).

Several buses leaving ONE source array, each to a ball array or to ROW parts (connectors, QFNs, a group of them),
whose pads' order is fixed. Every ball array is a lattice (lattice_ends.prepare).

A lane's place round an array is the arc along the array's edge; its TARGET there is where the straight line from the
array's middle to its other end -- that end's way out, its ball before it has one, or its pad -- crosses the edge. Its
cost at an array, in vias: its via there; one more where its layer is not its other end's; how far it leaves from its
target; one for each lane of its own bus and layer it leaves in the wrong order with.
A ROW PART's end is one of its pad's own escapes (the capture's list, geometry alone): the stub on the pad's layer
where the lane leaves the source on that layer, else a stub and a via where one stands clear of the ends already
taken -- taken pad by pad, nothing searched. A PAIR's legs take their stubs, side by side; a pair whose stubs toward
the source do not serve it takes escapes with a via, its two legs together on one layer, their exits side by side.
The source array first, every bus's lanes together; then each destination array and the row parts' ends, their
targets the source's ways out; then the source once more, and the row parts' ends once more.
Writes OUT as the group's model writes its result: OUT/shared_field.kicad_pcb (the board and the ends' copper) and
OUT/group.json (each bus's plan in its own frame, with the frame and the cuts)."""
import bisect
import collections
import copy
import json
import math
import os
import pickle
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import bus_events  # noqa: E402
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import part_rows as PT  # noqa: E402
import route_layers  # noqa: E402
from lattice_ends import ORTH, DIAG  # noqa: E402

WHY, LANE, BERTH = False, '', ''        # (a reader's: each state's defects; one lane's ways; one pad's ends -- by name)
ALIGN_MM = 0.2      # JUDGEMENT: a lane leaving away from its target round the array, a via's worth every 5 mm
CROSS, CHANGE = 1.0, 1.5     # (JUDGEMENT: a change of layer on the way, dearer than a via at an end)
BETWEEN = True      # two lanes of two BUSES out of order on one layer at the array they share: counted as two of one bus


def ring(R):
    """the array's edge as an arc: (s_of a point of the edge, the point where the ray from the middle to q meets it, P)"""
    x0, y0 = R.xy((0, 0))
    x1, y1 = R.xy((R.ni - 1, R.nj - 1))
    W, H = x1 - x0, y1 - y0
    P = 2 * (W + H)

    def s_of(q):
        d = {'N': abs(q[1] - y0), 'E': abs(q[0] - x1), 'S': abs(q[1] - y1), 'W': abs(q[0] - x0)}
        f = min(d, key=d.get)
        return {'N': q[0] - x0, 'E': W + (q[1] - y0), 'S': W + H + (x1 - q[0]), 'W': 2 * W + H + (y1 - q[1])}[f]

    def toward(q):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dx, dy = q[0] - cx, q[1] - cy
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return 0.0
        ts = []
        if dx > 1e-12:
            ts.append((x1 - cx) / dx)
        if dx < -1e-12:
            ts.append((x0 - cx) / dx)
        if dy > 1e-12:
            ts.append((y1 - cy) / dy)
        if dy < -1e-12:
            ts.append((y0 - cy) / dy)
        t = min(ts)
        return s_of((cx + t * dx, cy + t * dy))
    return s_of, toward, P


def frame_order(s, cut, P, arriving):
    """where a place s round an array of perimeter P stands in its bus's frame order (whole_frame.perim_s, perim_c):
    unrolled from the far face's cut there, `cut` -- the source's one way round, the destination's (`arriving`) the
    other, so a bus whose lanes keep their order from one array to the other reads the same order at both"""
    return (cut - s) % P if arriving else (s - cut) % P


def frame_crossed(here_k, here_j, there_k, there_j):
    """two lanes of one bus out of order: their frame orders here and at their other ends disagree"""
    return (here_k - here_j) * (there_k - there_j) < 0


def sweep(P, s, t, c):
    """how far round an array (mm, signed; P mm round it) a lane that leaves at s runs to where it is headed, t: the way
    that does not pass its bus's cut c -- a number each, or an array of them"""
    return ((t - c) % P) - ((s - c) % P)


def meets(P, sa, da, sb, db, tie):
    """which lanes of one row MEET which of another round an array (a matrix; P mm round it), as the group's own model
    reads two buses' lanes (group_ends.between_rows): each runs round the array from its exit (sa, sb) to where it is
    headed (da, db mm on: sweep), and two meet where those stretches overlap by more than `tie` -- they cross, one
    runs past the other's way out beside it, or the two ride one stretch of the edge. Two lanes out of one place, or
    into one heading, within a tie of each other, meet no one there"""
    la, lb = np.minimum(sa, sa + da) % P, np.minimum(sb, sb + db) % P
    a0, a1, b0, b1 = la[:, None] + tie, (la + np.abs(da))[:, None], lb[None, :] + tie, (lb + np.abs(db))[None, :]
    # (...b's stretch as it stands, a whole way round on, or one back)
    return ((a0 < b1) & (b0 < a1)) | (b0 + P < a1) | (a0 + P < b1)


def near(P, sa, sb, reach):
    """which exits of one row stand within `reach` (mm round the array, either way) of which of another (a matrix)"""
    return np.abs(((sa[:, None] - sb[None, :] + P / 2) % P) - P / 2) <= reach


# THE STARTS: a search lands where the order it takes the lanes in leads it -- on one board the same search on the same
# ends ranged from 53 to 148 crossings by that order alone. Each search is run from each of these orders, every one
# from the same prepared arrays, and the state its own measure rates best is kept (est(): what must not be, then the
# vias it predicts with two a dip, then the crossings)
START_NAMES = ('by name', 'by place across the trunk at the source', 'the same, the other way',
               'by place across the trunk at the destination', 'by rivers')
STARTS = len(START_NAMES)
STARTS_AT_ONCE = 4      # the starts searched side by side, each in a process of its own (a step's cap of four)
OPEN_JOIN = 2 * FL.VIA  # what a piece of a pour the field cuts off is worth in vias: a join the later steps find, two vias and a track (one_parties.Parties.join_later)
WALL_ROUNDS = 5         # the field laid again at most this often for the pads it walls in
FULL_AGAIN = 1          # ...of those, searched again from every start at most this often (a round laid again where it
                        # walls left more that must not be)
local_ = [None]         # (_solve's `prev`: the names of the routes a round laid again where it walls took off)
MORE_ROUNDS = 3         # the arrays laid in turn again at most this often while something that must not be is left


def answer_in_place(c_, fld, walls):
    """A FIELD ANSWERED WHERE IT RINGS A BALL IN OR CUTS AN ISLAND, NO LANE MOVED: round `c_`'s field as written at
    `fld` (c_['rings']: [(the ball 'REF.PAD' or the island 'NET@LAYER', its net, its lessons in turn)] -- the fewest
    of the field's vias whose moving frees it, a drop before another ball's escape, group_ends.field_walls' `every`;
    of several rings, a lesson that frees another of them too before one that frees it alone).
    Each lesson is tried as a move of those vias alone: the supply's plan gives each ball they served another place
    (c_['draw'], _solve's: replan -- a via of its net beside it, a strap, a free site, its pad, the site of another
    ball's via moved in turn; none of those left, an outer ball of a net with no pour no via, its own layer straight
    off the edge), the field is drawn again from the lanes as laid (lay) and asked again (`walls`:
    (parsed bare board, arrays, bus nets) -> (field_walls' answer, its `every`)). THE MOVE STANDS ONLY WHERE the ball
    is free, nothing is named that was not -- no other ball rung in, no pad walled in, no island cut: a move that
    passes its trouble on is no answer --, each bus's plan is as it was written and no ball is lost to the drawing;
    else that plan is ruled out and the next asked, at most group_ends.WALL_CANDS drawings a ball.
    The field is left drawn with the moves that stand (c_['moved']: what draws them again, c_['got']: what it then
    names); the keys of those no move answered are returned"""
    import contextlib
    import io
    import group_ends as ge
    lay_, replan_, plans_, lost_ = c_['draw']
    plans0, lost0 = json.dumps(plans_, sort_keys=True), set(lost_)
    pro_ = fld[:-len('.kicad_pcb')] + '.kicad_pro'
    pro0 = open(pro_).read() if os.path.isfile(pro_) else None
    steps, on_file, left = [], [[]], []         # (the moves that stand; those the field on file is drawn with)

    def draw(steps_):
        """the field drawn with the moves `steps_`: (what `walls` then names -- None where the drawing is not the
        plans as written --, its lessons, the balls the last move placed and how, said); None where the supply's
        plan has no such move"""
        got_ = replan_(steps_)
        if got_ is None:
            return None
        if pro0 is not None:
            # (the project as the first drawing left it: a drawing lowers its minimums to what it drew, never back)
            with open(pro_, 'w') as f_:
                f_.write(pro0)
        with contextlib.redirect_stdout(io.StringIO()):
            rc_, _bn, pl_, ls_ = lay_(moved=got_[0], stood=got_[1])
        on_file[0] = list(steps_)
        if rc_ != c_['rc'] or json.dumps(pl_, sort_keys=True) != plans0 or not set(ls_) <= lost0:
            return None, {}, got_[2], got_[3]
        return tuple(walls(c_['Bp'], c_['refs'], c_['bus'])[:2]) + (got_[2], got_[3])

    def in_turn(rings):
        """`rings` as they are asked: of two or more, each one's lessons with those that free another of them too
        first -- a via in the rings of two balls frees both by the one move, where the lesson of each alone moved
        two and, under an array with no site to spare, left the second no place"""
        if len(rings) < 2:
            return list(rings)
        rings = [(k_, n_, [list(w_) for w_ in l_]) for k_, n_, l_ in rings]
        sets_ = {k_: [frozenset(w_) for w_ in l_] for k_, _n, l_ in rings}

        def also(k_, w_):
            return sum(1 for j_, ls_ in sets_.items() if j_ != k_ and any(x_ <= frozenset(w_) for x_ in ls_))
        return [(k_, n_, sorted(l_, key=lambda w_: -also(k_, w_))) for k_, n_, l_ in rings]
    todo = in_turn(c_['rings'])
    while todo:
        key_, net_, lessons_ = todo.pop(0)
        now = {k_ for k_, *_r in c_['got']}
        done, n_ = None, 0
        for what_ in lessons_:
            no_ = {}
            while n_ < ge.WALL_CANDS:
                res_ = draw(steps + [(list(what_), no_)])
                if res_ is None:
                    break
                n_ += 1
                got2, more2, how_, said_ = res_
                if got2 is not None and key_ not in {k_ for k_, *_r in got2} and {k_ for k_, *_r in got2} <= now:
                    done = (list(what_), no_, got2, more2, said_)
                    break
                # (these places do not answer it: the plan ruled out, the next asked)
                no_ = {r_: set(v_) for r_, v_ in no_.items()}
                for r_, hw_ in how_.items():
                    no_.setdefault(r_, set()).add(frozenset((b_, pl_) for b_, (_w, pl_) in hw_.items()))
            if done or n_ >= ge.WALL_CANDS:
                break
        what_n = 'cuts in two' if '@' in key_ else 'rings in'
        if done:
            steps, c_['got'] = steps + [(done[0], done[1])], done[2]
            # (the rest asked of the field as it now stands: their lessons its own)
            todo = in_turn([(k_, n2_, done[3][k_]) for k_, n2_, kind_, _w in c_['got']
                            if kind_ == 'sites' and k_ in done[3] and k_ not in left])
            print(f'  {key_} ({net_}), which the field {what_n}: the via(s) on '
                  + ', '.join(f'({x_:.2f}, {y_:.2f})' for x_, y_ in done[0]) + ' moved, no lane touched -- '
                  + '; '.join(done[4]) + f'  [{n_} drawing(s)]', flush=True)
        else:
            left.append(key_)
            print(f'  {key_} ({net_}), which the field {what_n}: no move of the vias round it alone answers it'
                  f'  [{n_} drawing(s)]', flush=True)
    if on_file[0] != steps:
        draw(steps)
    c_['moved'] = steps
    return left


def legs_closed(Bp, rules, tracks, vias, legs, mate, nid, ends):
    """A PAIR'S LEGS AS FAR APART IN THE ARRAYS AS THEIR NET CLASS ASKS, not as the lattice's step is (pair_legs.closed), wherever nothing stands in between: `legs`
    {(leg, end): its points as drawn} among `tracks` (marked 'leg'), whose tracks and tips (`ends`) are put anew"""
    import pad_agents
    import pair_legs
    import pairs
    import rules as _rules
    act, name = _rules.active(), lambda k: Bp.nets[nid[k]].name          # noqa: E731
    w, clr = rules['fan_track'], rules['clearance']
    did, no = 0, []
    for (k, e), P in sorted(legs.items()):
        m = mate[k]
        if k > m or (m, e) not in legs:
            continue
        N = legs[(m, e)]
        pitch = max(pairs.space_of((name(k), name(m))) or 0.0, act.track + act.hug + math.sqrt(2) * act.grid)
        got = pair_legs.closed(P, N, pitch)
        if got is None:
            continue
        rest = [t for t in tracks if t.get('leg') not in ((k, e), (m, e))]
        xs, ys = zip(*[q for pts in (P, N) for _L, q in pts])
        copper = pad_agents._Copper(Bp, rules, (min(xs) - 1, min(ys) - 1, max(xs) + 1, max(ys) + 1))

        def fits(new):
            return all(copper.clear(a, b, n, L)
                       and all(t['net_id'] == n or t['layer'] != L or FL.seg_gap(a, b, t['start'], t['end']) >= w / 2 + t['width'] / 2 + clr - 1e-6 for t in rest)
                       and all(v['net_id'] == n or FL.seg_dist((v['x'], v['y']), a, b) >= w / 2 + v['size'] / 2 + clr - 1e-6 for v in vias)
                       for x in new for L, a, b, n in x) \
                and all(L != L2 or FL.seg_gap(a, b, a2, b2) >= w + clr - 1e-6 for L, a, b, _n in new[0] for L2, a2, b2, _m in new[1])
        # (from where they come together, or as soon past it as their own vias let them)
        later, new = 0, None
        while got is not None:
            new = [[(L1, p1, p2, nid[x]) for (L1, p1), (L2, p2) in zip(pts, pts[1:]) if L1 == L2 and math.dist(p1, p2) > 1e-6] for x, pts in zip((k, m), got)]
            if fits(new):
                break
            later += 1
            got = pair_legs.closed(P, N, pitch, later)
        if got is None:
            no.append(f'{name(k)} at {"the source" if e == 0 else "its part"}')
            continue
        tracks[:] = rest + [{'start': tuple(a), 'end': tuple(b), 'width': w, 'layer': L, 'net_id': n, 'leg': (x, e)} for x, ts in zip((k, m), new) for L, a, b, n in ts]
        for x, pts in zip((k, m), got):
            ends[x][e] = (tuple(pts[-1][1]), *ends[x][e][1:])
        did += 1
    if did or no:
        print(f'  legs of pairs drawn as near each other in the arrays as their class asks: {did} ends' + (f'; as the lattice has them, something stands between: {", ".join(no)}' if no else ''), flush=True)


def change_place(R, leg, want, R2=None, berth_via=None, holds=None):
    """VIA MUST HAVE ROOM: whether lane `leg`, its end at array R on another layer than its other end's (`want`), has a
    place for that change of layer where the lane is too short for one between its two parts (FL.short_len): the via
    of one of its two ends, where the lanes' route changes such a lane's layer (whole_solve's via ends), the end's run
    past that via moved onto the other end's layer standing where no other lane HOLDS it (FL.run_takes). A lane holds
    a layer at an end where its two ends both stand on it (`holds(R_, lane, L)`): it cannot leave it there for another,
    where a lane on two layers, or one that leaves on it and arrives on another, may. Its other end is another array's
    route (`R2`), or the end taken at a row part (`berth_via`: whether it has a via of its own -- such a via is a place).
    An end not laid yet is read as one. A lane whose every such run lies over a lane holding the layer it must take
    has none: no plan lays it"""
    here = R.routes.get(leg)
    if here is None or want is None:
        return True
    h = (lambda R_: None) if holds is None else (lambda R_: (lambda o, L: holds(R_, o, L)))
    if FL.run_takes(R, leg, want, h(R)):
        return True
    if R2 is not None:
        return leg not in R2.routes or FL.run_takes(R2, leg, here['exit'][0], h(R2))
    return berth_via is None or bool(berth_via)


def straight_runs(pts):
    """route points [(layer, point)] with every point inside a straight run on one layer left out"""
    out = []
    for q in pts:
        if len(out) > 1 and out[-2][0] == out[-1][0] == q[0]:
            (a, b), (c, d), (x, y) = out[-2][1], out[-1][1], q[1]
            if (c - a) * (y - d) == (d - b) * (x - c) and (c - a) * (x - c) + (d - b) * (y - d) > 0:
                out[-1] = q
                continue
        out.append(q)
    return out


def frame_pads(fp):
    """the two pads of footprint `fp` that place a bus's own frame (group.json's 'frame'): the first and the last by
    number of the pads a number names alone. The step's reader (group_ends.bus_stage) finds each again by its number,
    and a connector's locating holes have none -- all of them '': the first by number was one hole, the reader found
    the other, and the bus stopped there, its whole field laid for nothing"""
    n_of = collections.Counter(p.pad_number for p in fp.pads)
    sp_ = sorted((p for p in fp.pads if p.pad_number and n_of[p.pad_number] == 1), key=lambda p: p.pad_number)
    return sp_[0], sp_[-1]


def rows_shown(pcb, caps):
    """(the board `pcb` with each row of small parts the buses `caps` end on shown as one footprint, the captures so, [part_rows.Row]) -- and a card
    edge's two faces as two (part_rows.faces_of), the lanes' under the part's own name"""
    ends = collections.defaultdict(list)
    for cap in caps.values():
        for p in cap['st']['dst_pad'].values():
            ends[p.component_ref].append(p)
    two = PT.faces_of(pcb, ends)
    if two:
        print('  a row of pins on either face of the board, two parts to this model: ' + ', '.join(f'{r} (its lanes on {L})' for r, L in two.items()), flush=True)
        pcb = PT.split(pcb, two)
        caps = {bus: dict(cap, st=dict(cap['st'], pcb=PT.split(cap['st']['pcb'], two))) for bus, cap in caps.items()}
    rows = PT.rows_of(pcb, {p.component_ref: p.pad_number for cap in caps.values() for p in cap['st']['dst_pad'].values()})
    return PT.shown(pcb, rows), PT.shown_caps(caps, rows), rows


def dests_of_bus(cap):
    """the parts capture `cap`'s bus ends at: those among its destinations a lane of it ends on. (One no lane ends on -- its net has no lane any more --
    is a part like any other, no end that wants a lattice)"""
    st = cap['st']
    its = {p.component_ref for p in st['dst_pad'].values()}
    return [r for r in st.get('dests') or [st['dref']] if r in its] or [st['dref']]


def on_lattices(pcb, dests_of, drefs=()):
    """({bus: whether its lanes' ends at its destination are found on LATTICES}, {part: whether it is a row part}, the row
    parts with a lattice of their own) for the buses `dests_of` {bus: [its destination parts]} on `pcb` (`drefs`: the
    parts its lanes end at). A bus ends at an ARRAY where its destination is one part and that part a lattice of its
    own: a ball array, or a part with its pins in rows round it, RE.RowArray -- a group's ONE bus at several such parts,
    each an array, or, where every part of every bus is one, in the one search that lays them all together (lattice_ends.solve_group) --; else at ROW PARTS -- a group of parts, one row of pins -- by its pads' own escapes, the capture's
    `dmenu`. The one reading of it: the group's preparation asks it before a lane has an end (group_ends.main). On the board as the model has it: a row
    of small parts one of these row parts (rows_shown)"""
    import escape_moves as em
    refs = sorted(set(drefs) | {r_ for ds_ in dests_of.values() for r_ in ds_ if r_ in pcb.footprints})
    is_row = {r: em._row_pads(pcb.footprints[r]) is not None or hasattr(pcb.footprints[r], 'row_geometry') for r in refs}
    row_lat = {r for r in refs if is_row[r] and RE.pin_rows(pcb.footprints[r]) is not None}
    # (a ball array: its balls in two rows and two columns at least -- a part of two pads is none)
    grid = lambda f: min(len({round(getattr(p, k), 2) for p in f.pads if p.pad_type != 'np_thru_hole'}) for k in ('global_x', 'global_y')) > 1       # noqa: E731
    lat = {bus: all(r_ in row_lat or not is_row.get(r_, True) and grid(pcb.footprints[r_]) for r_ in ds_) for bus, ds_ in dests_of.items()}
    return {bus: lat[bus] and (len(ds_) == 1 or all(lat.values())) for bus, ds_ in dests_of.items()}, is_row, row_lat


def solve(cap_dir, board, out, passes=4, below=False):
    """the group's ends on the lattice: CAP_DIR's captures (DEST.ends.pkl, each bus's ends model's inputs as its own run
    built them), BOARD the board the group's step prepared; written to OUT as the group's model writes its result --
    OUT/shared_field.kicad_pcb and OUT/group.json. Returns 0, or group_ends.NO_ROOM (handed_on).

    A LANE THE FIELD GIVES NO END AT THESE SIZES -- a bus net with no end at one of its arrays, named in group.json
    (a bus's 'without') -- is the group's escalation's to answer where it has a rung below these sizes (`below`: the
    step's --rungs-below): NO_ROOM, nothing routed at them, the next rung laid from the start -- a finer via leaves a
    track room between two vias where this one did not. Where no rung is below, the field stands as laid, every lane
    with ends on it and the bus's nets with none HANDED ON, named: each bus's process refuses them (no ends in the
    group's model), its grade has them open, and the step's router routes them on the board the group hands on
    (route_bus.bus_leftovers), the chain after it. Never nothing routed for want of a lane's end.

    THE PADS THE FIELD WALLS IN (group_ends.field_walls, the step's own cage test: a decoupling capacitor's pad beneath
    an array, a test point's, caged by the field's copper): each one's lesson is the group's model's own -- the sites
    named are left to no other net's via, or the pad keeps a place for its own via -- and the field is laid again with
    them, at most WALL_ROUNDS times.
    LAID AGAIN WHERE IT WALLS, NOT EVERYWHERE: a round after the first starts from the field the round before laid --
    its lanes, its other nets' ways, its kept sites -- and takes off only what stands on the places now kept or ruled
    out, and lays that again round them (_solve's `prev`). Laid again from its start, one place kept beneath a
    capacitor's pad moved lanes across the whole array: the next field walled in another capacitor's pad four
    millimetres off, and the round after it left one of the bus's lanes with no way out.
    ...AND FROM EVERY START WHERE THAT CANNOT SERVE: a round laid again where it walls that leaves more that must not
    be (a lane with no way out, a pair apart) than the field it came from is not taken; the field is searched again
    from every start with every place kept so far kept from the outset -- the order the lanes leave in is the search's,
    and a lane the places leave no room for in one start's order has it in another's -- at most FULL_AGAIN times.
    The field laid at the end is the one worth the most of all the rounds laid: A ROUND THAT GIVES EVERY BUS NET ITS
    ENDS BEFORE ANY THAT LEAVES ONE WITHOUT -- the exit is decided on that alone (handed_on); ranked on what must not
    be as one count, a field a lane had no end on was laid, and its group sent a rung down, where a round before had
    given every net its ends --, then the fewest that must not be, then the fewest pads walled in and balls left no
    copper of their own (read back off the field as drawn), then its worth; its walled pads named, and such a ball
    named on the step's console. A round laid again is judged against the field it came from by the same first two:
    one that leaves a bus net with no end where that field gave every net its ends is not taken, one that gives every
    net its ends where that field left one without is.

    A BALL OF AN ARRAY THE FIELD RINGS IN, A SUPPLY ISLAND ITS VIAS CUT (field_walls' ball pass,
    group_ends.island_cuts) IS ANSWERED WHERE IT STANDS, NO LANE MOVED (answer_in_place): once no pad's lesson is
    left to lay the field again for, the few vias its lesson names are given other places by the supply's own plan,
    the field is drawn again from the same lanes and asked again, and the move stands only where it frees the ball
    and names nothing new. Laid again for it as for a pad, one ball's lesson moved the buses' ends: the loops and the
    routes after them ran on another field, slower, and nets the field as first laid had routed shipped open. Only a
    ball no such move answers has a pad's lesson, the field laid again where it walls. AN ISLAND THE ONE SEARCH'S FIELD CUTS, with a lesson or without, is no walled pad: each
    piece cut off is a join left to the later steps, at the price of any it leaves them (OPEN_JOIN), and the field is laid again for it while that gains.
    Counted as a walled pad where a lesson was left and as nothing where none was, it had a field of 124 vias and 8 crossings laid for one of 108 and none"""
    import contextlib
    import io
    import group_ends as ge
    ban, far, rc, chosen = {}, set(), 1, None
    prev = None         # (the last round taken: its state, worth, walled pads, and what it was laid with)
    rounds = []         # (every round laid)
    full, n_full = True, 0      # (this round searched from every start; how often after the first)
    fld = os.path.join(out, 'shared_field.kicad_pcb')

    def walls(Bp_, refs_, bus_):
        """(field_walls of the field as written, {a ringed ball's or a cut island's key: its lessons in turn}, {a cut island's: how many pieces more}) -- a
        supply pin of the group's row parts (group.json's 'rows') the field leaves no way named, the ends keeping the
        place in it already (field_walls' `rows`)"""
        more_, apart_ = {}, {}
        try:
            rows_ = json.load(open(os.path.join(out, 'group.json'))).get('rows') or []
        except (OSError, ValueError):
            rows_ = []
        with contextlib.redirect_stdout(io.StringIO()):
            got_ = ge.field_walls(Bp_, board, fld, sorted(refs_), bus_, every=more_, rows=rows_, apart=apart_)
        return got_, more_, apart_

    def bad_of(c_):
        # (WHAT A ROUND LEAVES THAT MUST NOT BE, first of all a bus net with no end: the step's exit is decided on that
        # alone -- handed_on: a rung below, or the net handed on --, so a round that gives every bus net its ends is
        # worth more than any round that leaves one without, whatever else either leaves; then the rest that must not
        # be, a lane with no way out, a pair apart)
        return (bool(c_['rc']), c_['w'][0])

    def key_of(c_):
        return bad_of(c_) + (len(c_['walled']) + len(c_['lost']), c_['w'][1] + OPEN_JOIN * sum(c_['apart'].values())) + tuple(c_['w'][2:])

    def one(c_):
        # (the field is the one search's: its state holds how the parts' lattices were told)
        return bool(c_['fin'] and c_['fin'][0]) and len(c_['fin'][0]) > 8 and c_['fin'][0][8] is not None

    def said_bad(c_):
        return f'{c_["w"][0]}' + (', a bus net with no end' if c_['rc'] else '')
    for rnd in range(WALL_ROUNDS + 1):
        seen, laid = None, None
        if full and STARTS > 1 and STARTS_AT_ONCE > 1:
            # (THE STARTS, SIDE BY SIDE: each searched in a process of its own; each process keeps the state of its
            # best, and the best of them all is laid here FROM THAT STATE -- put on the arrays as this process prepares
            # them and measured again, nothing searched twice)
            t_ = time.time()
            seen, kept = _measure_starts(cap_dir, board, out, passes, ban, far)
            for s_ in sorted(seen):
                print(f'  START {s_} ({START_NAMES[s_]}): (what must not be, vias + 2 x dips, crossings) {tuple(seen[s_][:3])}', flush=True)
            chosen = min(seen, key=lambda s_: (tuple(seen[s_]), s_))
            laid = kept.get(chosen)
            print(f'  the best of {len(seen)} starts, searched {min(STARTS_AT_ONCE, len(seen))} at once: {chosen} '
                  f'({START_NAMES[chosen]})  [{time.time() - t_:.1f} s]', flush=True)
        # (a round laid again where it walls takes the start the round before chose, from the field it laid)
        rc, Bp, refs, bus_names, s_got, w_got, fin, drw = _solve(cap_dir, board, out, passes, ban,
                                                                 starts=None if (full and seen is None) else [chosen],
                                                                 laid=laid, far=far,
                                                                 prev=None if full else prev['fin'])
        if not full and FL.CARRIED[0] is False:
            # (...NOTHING of the field before stands on the places now kept or ruled out: the lattice is as it was, and
            # the lesson -- a site ruled out the field drew a via of another net on -- is not in it. The start searched
            # whole with it. Laid where it walls, the field stood unchanged; drawn with the lesson it walled nothing,
            # but the bus's loop on it never passed, and an array ball was left walled in)
            print('  ...the start searched whole with them', flush=True)
            rc, Bp, refs, bus_names, s_got, w_got, fin, drw = _solve(cap_dir, board, out, passes, ban, starts=[chosen], far=far)
        if seen is not None and list(w_got) != list(seen[chosen]):
            # (the state put on this process's arrays is not worth what its own process measured: the two prepared
            # them differently -- said, and the start searched here as it would have been)
            print(f'  START {chosen} HERE IS NOT AS ITS OWN PROCESS FOUND IT: {tuple(w_got[:3])} against '
                  f'{tuple(seen[chosen][:3])} -- searched again here', flush=True)
            rc, Bp, refs, bus_names, s_got, w_got, fin, drw = _solve(cap_dir, board, out, passes, ban, starts=[chosen], far=far)
        chosen = s_got
        t0 = time.time()
        got, more, apart = walls(Bp, refs, bus_names)
        # (A BALL THE FIELD RINGS IN, AN ISLAND IT CUTS, each with a lesson: answered where it stands once no pad's
        # lesson is left, answer_in_place -- none of the pads a round is judged by, and no pad's lesson)
        ring = [(k_, n_, more[k_]) for k_, n_, kind_, _w in got if kind_ == 'sites' and k_ in more]
        cur = {'fin': fin, 'w': list(w_got), 'far': set(far), 'ban': dict(ban), 'start': chosen, 'rnd': rnd + 1,
               'rc': rc, 'Bp': Bp, 'refs': refs, 'bus': bus_names, 'draw': drw, 'got': got, 'rings': ring, 'moved': None,
               'walled': {k_ for k_, _n, kind_, _w in got if k_ not in more and kind_ != 'island'},
               # (the balls the field as drawn leaves no copper of their own -- read back off it, FL.read_back: weighed
               # with the pads it walls in, and named at the end)
               'lost': {f'{r_}.{n_}' for r_, n_ in drw[3]},
               'apart': apart}
        if not one(cur):
            cur['apart'] = {}
        rounds.append(cur)
        if not full and bad_of(cur) > bad_of(prev):
            # (THE ROUND LEFT MORE THAT MUST NOT BE -- a bus net with no end, a lane with no way out, a pair apart --
            # than the field it was laid from: not taken. Searched again from every start with every place kept so far,
            # while that is allowed)
            again_ = n_full < FULL_AGAIN and rnd < WALL_ROUNDS
            print(f'  the field laid again where it walls leaves more that must not be ({said_bad(cur)} against '
                  f'{said_bad(prev)}) -- not taken'
                  + ('; the field searched again from every start with the places kept so far' if again_ else ''), flush=True)
            if not again_:
                break
            full, n_full = True, n_full + 1
            continue
        by_name = {n_.name: i_ for i_, n_ in Bp.nets.items() if n_.name}
        new, pads_, said = {}, set(), []
        for key_, net_, kind_, what_ in got:
            if key_ in more:
                continue
            if kind_ in ('ball', 'island', 'pin'):
                # (a ball of an array no moving of the vias round it frees, a supply island none joins, a row part's own
                # supply pin -- the place in it kept already: no place of another part's pad to keep)
                said.append(f'{key_} ({net_}): NO WAY KEPT -- {what_}')
                continue
            if kind_ != 'sites':
                # (no other net's vias to move: the pad keeps a place for a via of its own -- beneath an array a
                # site of its net's, FL.prepare; within a row part's box the place in it, choose_berths)
                if key_ in far:
                    said.append(f'{key_} ({net_}): NO WAY KEPT -- {what_}; its own via\'s place kept already, walled all the same')
                else:
                    said.append(f'{key_} ({net_}): {what_} -- a place kept for its own via')
                    pads_.add(key_)
                continue
            fresh = {(round(x_, 3), round(y_, 3)): by_name.get(net_, 0) for x_, y_ in what_
                     if (round(x_, 3), round(y_, 3)) not in ban}
            said.append(f'{key_} ({net_}): the site(s) ' + ', '.join(f'({x_:.2f}, {y_:.2f})' for x_, y_ in what_)
                        + (' left to no other net\'s via' if fresh else ' ruled out already, walled all the same'))
            new.update(fresh)
        print(f'  the field walls in {len(got) - len(ring)} pad(s) later routes must reach'
              + (' -- ' + '; '.join(said) if said else '')
              + (f'; it rings in or cuts {len(ring)} with vias to move: ' + ', '.join(f'{k_} ({n_})' for k_, n_, _l in ring)
                 if ring else '') + f'  [{time.time() - t0:.1f} s]', flush=True)
        prev, full = cur, False
        if not (new or pads_) and ring and min(rounds, key=lambda c_: (key_of(c_), c_['rnd'])) is cur:
            # (no pad's lesson left to lay the field again for, and no round before it worth more: the balls it rings
            # in answered where they stand. One no such move answers has a pad's lesson, the field laid again)
            t0 = time.time()
            # (...by the one search whole: the drops of its balls go on from there, and a via moved under them stood on another's way on; the places go
            # back to the pour in the same queue, from the field as it stands)
            left_ = [k_ for k_, *_r in ring] if one(cur) else answer_in_place(cur, fld, walls)
            cur['walled'] |= set(left_) - set(cur['apart'])
            for key_, net_, kind_, what_ in cur['got']:
                if key_ in left_ and kind_ == 'sites':
                    new.update({(round(x_, 3), round(y_, 3)): by_name.get(net_, 0) for x_, y_ in what_
                                if (round(x_, 3), round(y_, 3)) not in ban})
            if not one(cur):
                print(f'  ...{len(ring) - len(left_)} of {len(ring)} answered where they stand, the lanes as laid'
                      f'  [{time.time() - t0:.1f} s]', flush=True)
        if not (new or pads_) or rnd == WALL_ROUNDS:
            break
        ban.update(new)
        far |= pads_
        print(f'  ...the field laid again where it walls them with {len(new)} more site(s) left to those pads\' own nets'
              + (f' and {len(pads_)} pad(s)\' own via places kept' if pads_ else '') + f' (round {rnd + 2})', flush=True)
    best = min(rounds, key=lambda c_: (key_of(c_), c_['rnd']))
    late = bool(best['rings']) and best['moved'] is None and not one(best)
    if best is not cur:
        # (the field worth the most is a round's before the last: laid again as it stood -- with the vias its balls'
        # answers moved, or those answers asked of it now)
        print(f'  the field worth the most is round {best["rnd"]}\'s ({said_bad(best)} that must not be'
              + ('' if best['rc'] else ', every bus net with its ends')
              + f', {len(best["walled"])} pad(s) walled in: {", ".join(sorted(best["walled"])) or "none"}'
              + (f', cut: {", ".join(sorted(best["apart"]))}' if best['apart'] else '') + ') -- laid as it stood', flush=True)
        got_ = _solve(cap_dir, board, out, passes, best['ban'], starts=[best['start']], laid=best['fin'], far=best['far'])
        rc, best['draw'] = got_[0], got_[7]
        if best['moved']:
            with contextlib.redirect_stdout(io.StringIO()):
                m_ = best['draw'][1](best['moved'])
                if m_ is not None:
                    best['draw'][0](moved=m_[0], stood=m_[1])
    if late:
        best['walled'] |= set(answer_in_place(best, fld, walls))
    if best['walled'] and (best is cur or late):
        print(f'  walled in all the same: {", ".join(sorted(best["walled"]))}', flush=True)
    if best['lost']:
        # (said where the step's console reads it: its own audit of the field failed, and the field is laid all the same)
        print(f'group ends: the field leaves {", ".join(sorted(best["lost"]))} no via and no strap of '
              f'{"its" if len(best["lost"]) == 1 else "their"} own -- no round of it serves every ball', flush=True)
    return handed_on(out, rc, below)


def handed_on(out, rc, below):
    """solve's exit for the field laid in OUT whose lay returned `rc` (0: every bus net has both ends; else some have
    none -- group.json's 'without', bus by bus): 0 where every net has its ends; group_ends.NO_ROOM where one has none
    and the group's escalation has a rung `below` these sizes; else 0, the field standing with the lanes that have ends
    and the rest handed on, each named on the console"""
    if not rc:
        return 0
    import group_ends as ge
    try:
        gb_ = json.load(open(os.path.join(out, 'group.json')))['buses']
    except (OSError, ValueError, KeyError):
        gb_ = {}
    left_ = {b_: v_['without'] for b_, v_ in sorted(gb_.items()) if v_.get('without')}
    said_ = '; '.join(f'{b_}: {", ".join(v_)}' for b_, v_ in left_.items()) or 'a bus net'
    if below:
        print(f'group ends: NO END AT THESE SIZES for {said_} -- a rung below', flush=True)
        return ge.NO_ROOM
    print(f'group ends: no end at these sizes, nor a rung below them, for {said_} -- the field laid with the lanes '
          f'that have ends, these HANDED ON to the router', flush=True)
    return 0


def _measure_starts(cap_dir, board, out, passes, ban, far=()):
    """({start: its worth (the search's est)}, {start: its state}) of the starts searched, STARTS_AT_ONCE side by side, each in a process of its
    own (lattice_group.py --measure), on the captures and the board as given (`ban`, `far`: _solve's), nothing laid; each one's console in
    OUT/starts/<start>.log, its state (the arrays', the ends at the row parts: _solve's `keep`) in OUT/starts/<start>.pkl, read back here.
    THE STARTS BEYOND THE FIRST STARTS_AT_ONCE ARE SEARCHED ONLY WHERE NONE OF THOSE LAID EVERYTHING: they run when the others are done, as
    long again as those took, and over 103 runs of all five the fifth was the best by itself in 14, by half a via a run.
    WHAT STANDS BETWEEN THE PARTS IS THE SAME TO ALL: each works out its share of it, and so does this process after them (lane_ways.pieces, in OUT/starts/ways)"""
    import subprocess

    import lane_ways
    wd = os.path.join(out, 'starts')
    lane_ways.KEPT[:] = os.path.join(wd, 'ways'), 0, 1
    os.makedirs(lane_ways.KEPT[0], exist_ok=True)
    jb = os.path.join(wd, 'ban.json')
    with open(jb, 'w') as f:
        json.dump({'ban': [[x_, y_, n_] for (x_, y_), n_ in sorted(ban.items())], 'far': sorted(far)}, f)
    seen, kept = {}, {}
    for at in range(0, STARTS, STARTS_AT_ONCE):
        if any(w_[0] == 0 for w_ in seen.values()):
            break
        procs = []
        for i in range(at, min(STARTS, at + STARTS_AT_ONCE)):
            res = os.path.join(wd, f'{i}.json')
            log_ = open(os.path.join(wd, f'{i}.log'), 'w')
            procs.append((i, subprocess.Popen([sys.executable, '-u', '-X', 'utf8', os.path.abspath(__file__), '--measure', cap_dir,
                                               board, res, jb, str(passes), str(i)], stdout=log_, stderr=subprocess.STDOUT), res, log_))
        for i, p_, res, log_ in procs:
            rc_ = p_.wait()
            log_.close()
            if rc_:
                raise SystemExit(f'lattice_group: a process of starts ended {rc_} -- {log_.name}')
            with open(res) as f:
                seen.update({int(k_): v_ for k_, v_ in json.load(f).items()})
            with open(res[:-len('.json')] + '.pkl', 'rb') as f:
                k_ = pickle.load(f)
            if k_:
                kept[k_['start']] = k_['state']
            if i not in seen:
                raise SystemExit(f'lattice_group: start {i} was not searched -- {log_.name}')
    return seen, kept


def kinds_priced(opts, copper_of, rivals, kinds_clash, no_end):
    """AN END'S OPTIONS PRICED FOR THE CLASH OF TWO KINDS OF NETS IT WOULD CAUSE (choose_berths): `opts` [(price, ...)]
    the end's options, cheapest first; `copper_of(opt)` an option's copper; `rivals` [(end, [(price, copper)])] each end
    of the other kind with its options clear of the board, cheapest first; `kinds_clash(copper, end, copper_j)` whether
    the pair's extra alone makes the two clash. Each option dearer by what it costs every rival: the price of the
    rival's cheapest option it leaves clear, less the price of its cheapest -- so the end that causes a clash pays for
    it, as any end pays for its own way, and not the ends it would meet. Never past an end at all (`no_end`): a lane with
    ends to take takes one. Returns the options so priced, cheapest first (the order kept among equals)"""
    out = []
    for o in opts:
        cu = copper_of(o)
        pen = 0.0
        for j, cj in rivals:
            if not cj:
                continue
            free = next((c_j for c_j, cu_j in cj if not kinds_clash(cu, j, cu_j)), no_end)
            pen += free - cj[0][0]
        out.append((min(o[0] + pen, max(o[0], no_end - 1.0)),) + tuple(o[1:]))
    return sorted(out, key=lambda t_: t_[0])


def _solve(cap_dir, board, out, passes, ban, starts=None, measure_only=False, laid=None, keep=None, far=(), prev=None,
           claim=None):
    """one laying of the group's ends (solve): `ban` {(x, y): net} the points no via of another net may stand on;
    `starts` the starts searched (START_NAMES; all where None), the best by its worth laid. Returns (0 or 1, the board
    parsed, the arrays' references, the bus nets' full names, the start laid, its worth, its state as `laid` takes it)
    -- or, `measure_only`, {start: its worth} and nothing laid, the best start and its state left in `keep`
    ({'start', 'state'}).
    `laid`: such a state of the one start named, found by another process on the same captures, board and `ban` -- put
    on the arrays as prepared here and measured, nothing searched.
    `prev`: the state a round before laid with less kept (`far`) or ruled out (`ban`) -- put on the arrays as prepared
    here, what stands on a place now kept or ruled out taken off, and only that laid again (the start named's search
    otherwise as it runs, its passes over the lanes taken off alone).
    `claim` (measure_only): asked of each start before it is searched -- False: it is passed over.
    The last returned is the field's own drawing, for solve's local answer to a ball it rings in: (lay, replan, the
    plans as written, the balls read back unjoined) -- lay() draws the field again from the lanes as laid with the
    supply's plan replan() gives, a few of its vias moved"""
    starts_ = list(range(STARTS)) if starts is None else list(starts)
    local_[0] = FL.CARRIED[0] = None
    os.makedirs(out, exist_ok=True)
    from kicad_parser import parse_kicad_pcb
    import escape_moves as em
    import pairs as _pairs
    import group_ends as ge
    import whole_ends as we
    import whole_frame as wf
    Bp = parse_kicad_pcb(board)
    caps = {f[:-9]: pickle.load(open(os.path.join(cap_dir, f), 'rb')) for f in sorted(os.listdir(cap_dir)) if f.endswith('.ends.pkl')}
    # (A ROW OF SMALL PARTS IS ONE PART HERE, in this model alone: whatever is handed on names the real ones)
    B0 = Bp
    Bp, caps, part_rows = rows_shown(Bp, caps)
    if part_rows:
        print('  rows of small parts, each one part to this model: ' + ', '.join(f'{w_.name} ({len(w_.refs)}, its lanes\' pads to {w_.out})' for w_ in part_rows), flush=True)
    env = next(iter(caps.values()))['env']
    # (the run's numbers; the pair table's file, rules.Rules.pairs, is the lanes' and not the lattice's: the field is laid
    # at one clearance, pair_rules.field_boxes)
    rules = {k_: float(v) for k_, v in (kv.split('=', 1) for kv in env['AWX_RULES'].split()) if k_ != 'pairs'}
    # (...and the pair table, where the board's rules space two kinds of nets apart: two row-part ends of two kinds
    # held its extra farther apart, choose_berths -- a row part stands in no ball field. None: every pair at `clr`)
    from urllib.parse import unquote
    import types as _types
    import pair_rules as _pr
    PAIRS_ = _pr.pair_view(_types.SimpleNamespace(pairs=next((unquote(kv.split('=', 1)[1]) for kv in
                                                                env['AWX_RULES'].split() if kv.startswith('pairs=')),
                                                               None)))
    NET_NAME_ = {i_: n_.name for i_, n_ in Bp.nets.items()} if PAIRS_ is not None else {}

    def pair_extra(n1, n2, t1='track', t2='track'):
        """what the board's rules ask between copper of nets n1 and n2 (ids) over the run's clearance"""
        return PAIRS_.delta(NET_NAME_.get(n1, ''), NET_NAME_.get(n2, ''), t1, t2) if PAIRS_ is not None else 0.0
    layers = env['ROUTE_LAYERS'].split(',')
    t0 = time.time()
    same = lambda pad: next(q for q in Bp.footprints[pad.component_ref].pads if q.pad_number == pad.pad_number)
    lanes, pads, bus_of, mate = [], {}, {}, {}
    for bus, cap in caps.items():
        st = cap['st']
        for l_ in st['src_pad']:
            if l_ in st['dst_pad']:
                k = (bus, l_)
                lanes.append(k)
                pads[k] = (same(st['src_pad'][l_]), same(st['dst_pad'][l_]))
                bus_of[k] = bus
        _nm, prs = _pairs.members(list(st['launch']))
        for pn, nn in prs.values():
            if (bus, pn) in pads and (bus, nn) in pads:
                mate[(bus, pn)], mate[(bus, nn)] = (bus, nn), (bus, pn)
    sref = next(iter(caps.values()))['st']['sref']
    bus_events.for_group(sref)          # (a start's own process says how far it is)
    # (each lane's ball's place across its bus's trunk -- the line from the source's middle to the middle of the bus's
    # other ends -- at each end: the starts' orders)
    acr = {}
    for bus in caps:
        mb_ = [k for k in lanes if k[0] == bus]
        c0_ = tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in Bp.footprints[sref].pads]))
        c1_ = (sum(pads[k][1].global_x for k in mb_) / len(mb_), sum(pads[k][1].global_y for k in mb_) / len(mb_))
        n_ = math.hypot(c1_[0] - c0_[0], c1_[1] - c0_[1]) or 1.0
        N_ = (-(c1_[1] - c0_[1]) / n_, (c1_[0] - c0_[0]) / n_)
        for k in mb_:
            for e_, c_ in ((0, c0_), (1, c1_)):
                acr[(k, e_)] = (pads[k][e_].global_x - c_[0]) * N_[0] + (pads[k][e_].global_y - c_[1]) * N_[1]

    river = {(bus, n_): i_ for bus, cap in caps.items() for n_, i_ in FL.rivers(cap['st']).items()}

    def start_key(k, start):
        """lane k's place in the order of start `start` (START_NAMES): its bus first; a pair at its first leg's place"""
        g_ = min(k, mate.get(k, k))
        if start == 4:
            return (bus_of[k], river.get(k, len(river)), k)
        if not start:
            return (bus_of[k], g_, k)
        u_ = acr[(g_, 0 if start in (1, 2) else 1)]
        return (bus_of[k], -u_ if start == 2 else u_, g_, k)
    zones = getattr(Bp, 'zones', []) or []
    plane_nets = route_layers.poured_nets(Bp)
    cu_ = list(Bp.board_info.copper_layers)
    zl = {z.layer for z in zones if z.layer not in (cu_[0], cu_[-1])}     # (an INNER layer with a pour is a plane)
    cen = lambda ref: tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in Bp.footprints[ref].pads]))
    drefs = sorted({pads[k][1].component_ref for k in lanes})
    dests_of = {bus: dests_of_bus(cap) for bus, cap in caps.items()}
    arr_bus, is_row, row_lat = on_lattices(Bp, dests_of, drefs)
    several = {bus for bus in caps if arr_bus[bus] and len(dests_of[bus]) > 1}
    # (THE TIE VIAS' SITES, as the group's model stands them in: a destination array's ball with a pad of its own net
    # under it on the other side -- a termination's under a clock ball -- is tied to it by a via at the ball, laid with
    # the field (group_ends.lay_ties); its site stands here as a via of its net on the board the arrays are read
    # from, so every other lane goes round it on every layer, and the ball's own lane may take it as the via in its pad.
    # Without them a bus's clock pair was laid end to end and left open at its termination)
    import fanout_from_plan as ffp
    from coherent_nets import by_key
    byk0 = by_key(Bp)
    board_vias = [(v.x, v.y, v.net_id) for v in Bp.vias]     # (the vias the board carries, before any is stood in)
    carried = list(Bp.vias)
    ties_of = []
    for bus, cap in caps.items():
        if arr_bus[bus]:
            nms_ = [n for n in cap['st']['launch'] if n in byk0]
            for ref_ in dests_of[bus]:
                in_ = nms_ if bus not in several else [n for n in nms_ if (bus, n) in pads and pads[(bus, n)][1].component_ref == ref_]
                dpad_ = {n: next((p for p in byk0[n][1].pads if p.component_ref == ref_), None) for n in in_}
                ties_of.append((in_, ref_))
                Bp.vias = list(Bp.vias) + ffp.tie_stand_ins(Bp, in_, byk0, dpad_)
    # (each bus's own FRAME: the board turned by quarter turns -- its capture's board against the bare one, by the
    # source's pads)
    tf = {}
    for bus, cap in caps.items():
        cp = {p.pad_number: (p.global_x, p.global_y) for p in cap['st']['pcb'].footprints[sref].pads}
        bp = {p.pad_number: (p.global_x, p.global_y) for p in Bp.footprints[sref].pads}
        ks = sorted(cp)[:1] + sorted(cp)[len(cp) // 2:len(cp) // 2 + 1] + sorted(cp)[-1:]
        for k_ in range(4):
            def rot(q, k_=k_):
                x, y = q
                for _ in range(k_):
                    x, y = -y, x
                return (x, y)
            a_ = rot(cp[ks[0]])
            sh = (bp[ks[0]][0] - a_[0], bp[ks[0]][1] - a_[1])
            if all(math.hypot(rot(cp[n_])[0] + sh[0] - bp[n_][0], rot(cp[n_])[1] + sh[1] - bp[n_][1]) < 2e-3 for n_ in ks):
                tf[bus] = (k_, sh)
        if bus not in tf:
            raise SystemExit(f'lattice_group: {bus}: no quarter turn brings its capture\'s frame to the board')

    def to_board(bus, q):
        k_, sh = tf[bus]
        x, y = q
        for _ in range(k_):
            x, y = -y, x
        return (x + sh[0], y + sh[1])

    def vec_frame(bus, v):
        x, y = v
        for _ in range((4 - tf[bus][0]) % 4):
            x, y = -y, x
        return (x, y)

    def to_frame(bus, q):
        sh = tf[bus][1]
        return vec_frame(bus, (q[0] - sh[0], q[1] - sh[1]))
    berth = {}          # lane -> its row part's end as taken: {'move', 'layer' (the lane's), 'tracks', 'via', 'exit'}
    allc = (sum(pads[k][1].global_x for k in lanes) / len(lanes), sum(pads[k][1].global_y for k in lanes) / len(lanes))
    arrays = {}
    for ref, oc in [(sref, allc)] + [(r_, cen(sref)) for bus in caps if arr_bus[bus] for r_ in dests_of[bus]]:
        R = RE.lattice_of(Bp, ref, layers, rules, oc, pairs=bool(mate), partners=next((dests_of[bus] for bus in several if ref in dests_of[bus]), None),
                          bus={p_.net_id for ps_ in pads.values() for p_ in ps_}) \
            if ref in row_lat else RE.Array(Bp, ref, layers, rules, oc, pairs=bool(mate))
        # (the sites a walled pad's lesson names: a via there of that pad's own net alone)
        RE.leave_sites((R,), ban)
        bus_pads = {(ref, pads[k][e].pad_number) for k in lanes for e in (0, 1) if pads[k][e].component_ref == ref}
        R.far_keep = frozenset(far)         # (the pads beneath it the field walled in: FL.prepare)
        FL.prepare(R, Bp, layers, rules, bus_pads, plane_nets, 1.0)
        R.s_of, R.toward, R.P = ring(R)
        R.s = {n: R.s_of(R.xy(n)) for i in range(R.ni) for j in range(R.nj) for n in [(i, j)] if R.edge(n)}
        R.face_of = {n: R.face(n) for n in R.s}     # (each edge point's face)
        R.inner = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in zl] or [l_ for l_ in layers if l_ != R.pad_layer]
        if FL.PLANE:
            pour_ = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in R.inner]
            R.inner = R.inner + pour_
            R.dear = {l_: FL.PLANE for l_ in pour_}
        R.at = {n: i_ for i_, n in enumerate(R.s)}  # (...and the edge's points in a row, their places round it beside them)
        R.s_row = np.array([R.s[n] for n in R.s])
        arrays[ref] = R
    # (WHICH WAY ROUND THE SOURCE each bus's lanes go: the cut on the face turned from the bus's part -- a lane that
    # leaves by that face on one side of it goes round the source by that side. A y of the bus's own frame, the plan's
    # `src_cut` -- the face's middle, the one side every reader of a far-face tooth takes -- and its place round the
    # source's lattice)
    scut, cut_s = {}, {}
    for bus, cap in caps.items():
        sb_ = wf.box_of(cap['st']['pcb'], sref)
        scut[bus] = float((sb_[1] + sb_[3]) / 2 + we.SRC_TIE)
        cut_s[bus] = arrays[sref].s_of(to_board(bus, (sb_[0], scut[bus])))
    nid = {k: pads[k][0].net_id for k in lanes}
    # (THE FRAME'S OWN ORDERS, whole_frame: the lanes' route unrolls a bus's teeth round the source from its far
    # face's cut (perim_s) and its berths round the destination from its far face's (perim_c), and two lanes cross
    # where the two orders disagree. A bus between two arrays is judged here by those orders -- each array's edge
    # unrolled from the cut's place on it, the source's one way round and the destination's the other -- not by each
    # lane's place against the place facing its other end, the short way round. Between two arrays far apart the
    # two readings agree; between two that stand close, the places facing the other ends crowd onto one stretch of
    # each array and say little of the order the route will lay the lanes in: a bus of 38 lanes over a gap of three
    # millimetres was handed ends its route's first plan priced at 1130 vias-worth, and at 538 judged this way; the
    # board's other array bus at 86, and 68)
    ORD = {}
    for bus, cap in caps.items():
        if arr_bus[bus] and bus not in several:
            fp_, dref_ = cap['st']['pcb'], cap['st']['dref']
            SBf, DBf = wf.box_of(fp_, sref), wf.box_of(fp_, dref_)
            # (...the destination's cut a hair off its far face's middle, as the source's is: a lane that arrives
            # exactly at the middle stands on one side of it for every reader -- at the cut itself it was first in
            # this order and last in the route's, out of order with every lane of its bus there and with none here)
            ORD[bus] = (arrays[sref].s_of(to_board(bus, (SBf[0], (SBf[1] + SBf[3]) / 2 + we.SRC_TIE))),
                        arrays[dref_].s_of(to_board(bus, (DBf[2], (DBf[1] + DBf[3]) / 2 + we.SRC_TIE))))
    # (THE GAP'S ROOM, gap_over: each such bus's gap between its two arrays, and what a crossing takes in it)
    GAPS = {bus: FL.Gap(wf.box_of(Bp, sref), wf.box_of(Bp, caps[bus]['st']['dref'])) for bus in ORD}
    gap_sz = FL.gap_sizes(rules)
    # (...and WHERE ITS ENDS ARE HANDED ON, FL.short_gap_ends: a bus whose gap between its two arrays' rims is under
    # the length that leaves a single lane's change of layer a place has its ends on each array's stretch facing the
    # other drawn nearer their outer row where the field is drawn (lay), searched on the rim all the same. A pair's legs
    # keep the rim: the pair is laid coupled from its tips, and one point in its end connector has no pose between the
    # ring's vias)
    NEAR_AT = {bus: {r_: FL.short_gap_ends(arrays[sref], arrays[r_], rules) for r_ in dests_of[bus]} for bus in caps if arr_bus[bus]}

    def near_of(k, e_):
        """the stretch, and the points nearer, of lane k's end e_ (FL.short_gap_ends) -- None: the rim"""
        return None if k in mate or k[0] not in NEAR_AT else NEAR_AT[k[0]][pads[k][1].component_ref].get(pads[k][e_].component_ref)

    def frame_key(k, e_, s_):
        """where lane k's end e_ stands in its bus's frame order, by its place s_ round that end's array: unrolled from
        the far face's cut there, the source's one way round and the destination's the other (whole_frame.perim_s,
        perim_c)"""
        return frame_order(s_, ORD[k[0]][e_], arrays[pads[k][e_].component_ref].P, e_ == 1)
    n_pads = collections.Counter(q_.net_id for fp_ in Bp.footprints.values() for q_ in fp_.pads)
    # (THE WAY BETWEEN A LANE'S EXITS on the pads' layer, FL.WAY: keep-outs and parts of more than two pads -- no pad of
    # the group's own parts)
    own_refs = {sref} | {r_ for cap in caps.values() for r_ in (cap['st'].get('dests') or [cap['st']['dref']])}
    pl0 = next((l_ for l_ in Bp.footprints[sref].pads[0].layers if l_ in layers), layers[0])
    WYS = {L_: FL.Ways(env, Bp, layers, L_, rules, own_refs) for L_ in dict.fromkeys([pl0] + [R.pad_layer for R in arrays.values()])} \
        if FL.WAY else None
    # (THE ROOM IN FRONT OF A FACE, FL.CROWD: the lanes a face holds by the depth in front of it)
    RM = FL.Rooms(Bp, rules, own_refs) if FL.CROWD else None
    if RM is not None and WYS is not None:
        for L_, wy_ in WYS.items():
            RM.keepouts(L_, wy_.boxes)
    # (A BUS NET WITH A PAD OF ANOTHER PART ON ANOTHER LAYER BESIDE ITS BALL, FL.PULL: that end has a via)
    pull = set()
    if FL.PULL:
        for k in lanes:
            for e in (0, 1):
                b_ = pads[k][e]
                if b_.component_ref not in arrays:
                    continue
                plk = arrays[b_.component_ref].pad_layer
                R_ = arrays[b_.component_ref]
                (bx0, by0), (bx1, by1) = R_.xy((2 * R_.m, 2 * R_.m)), R_.xy((R_.ni - 1 - 2 * R_.m, R_.nj - 1 - 2 * R_.m))
                if any(q.net_id == nid[k] and not q.drill and plk not in q.layers and '*.Cu' not in q.layers
                       and bx0 - R_.ptx <= q.global_x <= bx1 + R_.ptx and by0 - R_.pty <= q.global_y <= by1 + R_.pty
                       for ref_, fp_ in Bp.footprints.items() if ref_ not in own_refs for q in fp_.pads):
                    pull.add((k, e))
    # (THE FRONT OF AN EXIT, FL.FRONT: what stands in the straight run out of an array on a layer, as the standard ends
    # model reads it -- a lane's end there costs a via more, or is barred where none fits before the block)
    FR = FL.Fronts(env, Bp, set(nid.values())) if FL.FRONT else None
    fskip = {(bus, e): FR.skip(cap['st'], e) for bus, cap in caps.items() for e in (0, 1)} if FR else {}
    class _Names(dict):
        """a lane's name in an array's routes, made once"""
        def __missing__(self, k):
            v = self[k] = f'{k[0]}:{k[1]}'
            return v
    key_name = _Names().__getitem__
    name_key = {key_name(k): k for k in lanes}
    circ = lambda R, x, y: ((x - y + R.P / 2) % R.P) - R.P / 2

    def other_end(k, e):
        """what stands at lane k's OTHER end than e: (a point to aim at, its layer or None)"""
        o = 1 - e
        pad = pads[k][o]
        R2 = arrays.get(pad.component_ref) if (o == 0 or arr_bus[k[0]]) else None
        if R2 is None:
            if k in berth:
                return berth[k]['exit'], berth[k]['layer']
            L = next((l_ for l_ in pad.layers if l_ in layers), None) if not pad.drill else None
            return (pad.global_x, pad.global_y), L
        r = R2.routes.get(key_name(k))
        if r is None:
            return (pad.global_x, pad.global_y), None
        return R2.xy(r['exit'][1]), r['exit'][0]

    def off(R, k, e):
        """how far (mm) lane k's other end stands off array R (its end e): the gap between R's box and the other end's
        array's box -- a row part's: the lane's own exit there -- across or along, the larger. The length a lane has
        for a change of layer (FL.short_len), as the lanes' route measures its window: outside both arrays, whatever
        face the lane leaves by -- one off a side face runs along that face to the gap and has the gap, no more"""
        o = 1 - e
        R2 = arrays.get(pads[k][o].component_ref) if (o == 0 or arr_bus[k[0]]) else None
        q = other_end(k, e)[0]
        return FL.box_gap(FL.box_of(R), FL.box_of(R2) if R2 is not None else (q[0], q[1], q[0], q[1]))

    def end_geom(k, e):
        """lane k's end e as it stands, on the board: (its exit point, its escape direction), or None"""
        pad = pads[k][e]
        R2 = arrays.get(pad.component_ref) if (e == 0 or arr_bus[k[0]]) else None
        if R2 is not None:
            r = R2.routes.get(key_name(k))
            return None if r is None else (R2.xy(r['exit'][1]), FL.NRMV[R2.face(r['exit'][1])])
        b_ = berth.get(k)
        if b_ is None:
            return None
        d = em.DIRS.get(b_['move'].direction)
        if d is None:
            return None
        x, y = d
        for _ in range(tf[k[0]][0]):            # (the move stands in its bus's own frame: turned back to the board's)
            x, y = -y, x
        return b_['exit'], (x, y)

    def pair_hand(k, e, at=None):
        """the hand of lane k's pair at its end e (FL.hand_sign), k's own exit and direction `at` where given; 0 where
        an end is not laid"""
        m2 = mate.get(k)
        if m2 is None:
            return 0
        g1, g2 = (at or end_geom(k, e)), end_geom(m2, e)
        if g1 is None or g2 is None:
            return 0
        a_, b_ = (g1[0], g2[0]) if k < m2 else (g2[0], g1[0])
        return FL.hand_sign(g1[1], a_, b_, arriving=(e == 1))

    EXIT_MEMO, EXIT_N, EXIT_MEMO_MAX = {}, [0, 0], 40000    # (make_exit: a lane's prices by all they are read off)

    def solve_array(R, e, mine, log, start=0, measure=False, one=None):
        """every lane of `mine` routed out of array R (their end e), then again in passes; the state kept by est().
        `measure`: nothing routed -- the array's worth as it stands, against the lanes' other ends as they stand now.
        `one` (a lane, a layer): that lane alone laid again, held to that layer -- True where it stands on it"""
        tgt, want = {}, {}
        for k in mine:
            q, L = other_end(k, e)
            tgt[k], want[k] = R.toward(q), L
        far = {}
        for k in mine:
            # (no way out by the face turned away from where the lane goes)
            st_ = tgt[k]
            far[k] = (st_ + R.P / 2) % R.P
        # (a lane between two arrays: its OTHER end's place in its bus's frame order -- where that end is laid, its
        # exit's; else its ball's, seen from that array's middle)
        okt = {}
        for k in mine:
            if k[0] in ORD:
                R2_ = arrays[pads[k][1 - e].component_ref]
                r2_ = R2_.routes.get(key_name(k))
                okt[k] = frame_key(k, 1 - e, R2_.s[r2_['exit'][1]] if r2_ is not None else
                                   R2_.toward((pads[k][1 - e].global_x, pads[k][1 - e].global_y)))

        def framed(k, j):
            """whether lanes k and j are read by their bus's frame order: one bus's, between two arrays"""
            return k in okt and j in okt and k[0] == j[0]

        # (THE GAP'S ROOM, FL.gap_over. Each such lane's OTHER end as it stands -- fixed while this array is laid: seen
        # from the source, the side of the destination it arrives on and, on the near face, where its stretch of the
        # gap ends; seen from the destination, where its stretch starts)
        gfar = {}
        for k in okt:
            R2_ = arrays[pads[k][1 - e].component_ref]
            r2_ = R2_.routes.get(key_name(k))
            s2_ = R2_.s[r2_['exit'][1]] if r2_ is not None else R2_.toward((pads[k][1 - e].global_x, pads[k][1 - e].global_y))
            u2_ = GAPS[k[0]].u(FL.ring_xy(R2_, s2_))
            gfar[k] = (GAPS[k[0]].side(FL.ring_face(R2_, s2_), s2_ % R2_.P < ORD[k[0]][1] % R2_.P), u2_) if e == 0 else u2_
        gpos = {k: i_ for i_, k in enumerate(mine)}

        def gap_row(k, s_):
            """lane k's stretch of its bus's gap with its end here at the place s_: (the side of the destination it
            arrives on, where the stretch starts, where it ends on the near face -- None on a ring)"""
            G_, q_ = GAPS[k[0]], FL.ring_xy(R, s_)
            if e == 0:
                return gfar[k][0], G_.u(q_), (gfar[k][1] if gfar[k][0] == 0 else None)
            sd_ = G_.side(FL.ring_face(R, s_), s_ % R.P < ORD[k[0]][1] % R.P)
            return sd_, gfar[k], (G_.u(q_) if sd_ == 0 else None)

        def gap_keys(k, s_):
            """lane k's places in its bus's order, (at the source, at the destination), its end here at the place s_"""
            return (frame_key(k, e, s_), okt[k]) if e == 0 else (okt[k], frame_key(k, e, s_))

        gap_at = {}

        def gap_now():
            """{lane: the crossings it must make in its bus's gap that the gap does not hold} as the lanes stand here
            -- read once a version of the array's routes"""
            v_ = gap_at.get(R.ver)
            if v_ is None:
                v_, E_ = {}, exits()
                for bus_ in sorted({k[0] for k in okt} - groomy):
                    ks = [k for k in mine if k in okt and k[0] == bus_ and E_[k]]
                    if len(ks) < 2:
                        continue
                    rows, keys = [gap_row(k, E_[k][1]) for k in ks], [gap_keys(k, E_[k][1]) for k in ks]
                    h_ = min((r_[2] for r_ in rows if r_[2] is not None), default=GAPS[bus_].hbox)
                    got = FL.gap_over(np.array([a_ for a_, _b in keys], dtype=float), np.array([b_ for _a, b_ in keys], dtype=float),
                                      np.array([r_[0] for r_ in rows]), np.array([r_[1] for r_ in rows], dtype=float),
                                      np.array([h_ if r_[2] is None else r_[2] for r_ in rows], dtype=float),
                                      np.array([lay_ix[E_[k][0]] for k in ks]), np.array([bool(is_short[k]) for k in ks]),
                                      gap_sz)
                    v_.update({k: n_ for k, n_ in zip(ks, got.tolist()) if n_})
                gap_at.clear()
                gap_at[R.ver] = v_
            return v_

        def crossed(k, sk, j, sj):
            """whether lanes k and j, leaving here at the places sk and sj, are out of order: by their bus's frame
            (frame_key) where they are one bus's between two arrays, else by each one's place against the place
            facing its other end, the short way round"""
            if framed(k, j):
                return frame_crossed(frame_key(k, e, sk), frame_key(j, e, sj), okt[k], okt[j])
            return circ(R, sk, sj) * circ(R, tgt[k], tgt[j]) < 0

        def crossed_all(ks, s_):
            """crossed() of every two of the lanes ks at the places s_ (an array), a matrix"""
            hP_ = R.P / 2
            t_ = np.array([tgt[k] for k in ks])
            m_ = ((((s_[:, None] - s_[None, :] + hP_) % R.P) - hP_) * (((t_[:, None] - t_[None, :] + hP_) % R.P) - hP_) < 0)
            fr_ = np.array([k in okt for k in ks])
            if fr_.any():
                g_ = np.array([bus_ix[bus_of[k]] for k in ks])
                u_ = np.array([frame_key(k, e, s) if k in okt else 0.0 for k, s in zip(ks, s_.tolist())])
                o_ = np.array([okt.get(k, 0.0) for k in ks])
                m_ = np.where(fr_[:, None] & fr_[None, :] & (g_[:, None] == g_[None, :]),
                              (u_[:, None] - u_[None, :]) * (o_[:, None] - o_[None, :]) < 0, m_)
            return m_
        pl, inner = R.pad_layer, R.inner
        WY = WYS[pl] if WYS is not None else None
        nlay = 1 + len(inner)
        # (A CROSSING NEEDS ROOM: two lanes out of order on one layer are on two where they cross, so one of them
        # changes layer before it -- and they cross before the shorter of the two ends. A lane too short for a change
        # (FL.SHORT: its whole length inside the arrays' face zones) leaves the crossing no room for that change, its
        # own or the other lane's: such a crossing costs FL.TIGHT more -- a price, not a rule)
        lay_ix = {L: i_ for i_, L in enumerate([pl] + inner)}
        bus_ix = {b_: i_ for i_, b_ in enumerate(sorted({bus_of[k] for k in mine}))}
        is_short = {k: bool(FL.SHORT) and off(R, k, e) < FL.short_len(rules, k in mate) for k in mine}
        # (A GAP WITH ROOM FOR EVERY TWO OF ITS BUS'S LANES TO CROSS A PITCH APART, wherever they leave and arrive, holds
        # whatever they ask of it: nothing of that bus is counted, FL.gap_roomy)
        groomy = set()
        for bus_ in sorted({k[0] for k in okt}):
            ks_ = [k for k in mine if k in okt and k[0] == bus_]
            if ks_:
                R2_ = arrays[pads[ks_[0]][1 - e].component_ref]
                if FL.gap_roomy(GAPS[bus_], FL.box_of(R if e == 0 else R2_), FL.box_of(R2_ if e == 0 else R), len(ks_),
                                any(is_short[k] for k in ks_), gap_sz):
                    groomy.add(bus_)
        row_bus = {k: e == 0 and not arr_bus[k[0]] for k in mine}       # (the lanes that end at a row part, seen from the source)
        # (TWO BUSES' LANES MEET ROUND THE ARRAY THEY SHARE, FL.MEET: the source, where more buses than one leave it)
        meet = e == 0 and len(bus_ix) > 1

        def met(s_, t_, ks, b_, l_, r_):
            """the meetings of two buses' lanes round this array as they stand, counted -- (all of them; those of two
            lanes that leave it on one layer, their exits near each other; of those, the ones where neither has a via:
            FL.MEET): the lanes `ks`, their exits' places s_, where they are headed t_, their buses b_, their layers
            l_, whether each has no via r_ (arrays, in the lanes' order)"""
            d_ = sweep(R.P, s_, t_, np.array([cut_s[bus_of[k]] for k in ks]))
            m_ = np.triu(meets(R.P, s_, d_, s_, d_, wf.TIE_MM) & (b_[:, None] != b_[None, :]), 1)
            n_ = m_ & near(R.P, s_, s_, ge.NEAR_EXITS) & (l_[:, None] == l_[None, :])
            return int(m_.sum()), int(n_.sum()), int((n_ & r_[:, None] & r_[None, :]).sum())

        def tight(k):
            """lane k, out of this array, too short for a change of layer (False where it has no route)"""
            return is_short[k] and key_name(k) in R.routes

        def far_rigid(k):
            """lane k's OTHER end cannot leave its layer: at an array, an end with no via (on the pads' layer); at a
            row part, a stub on a pad whose every escape is a stub"""
            if row_bus[k]:
                b_ = berth.get(k)
                return b_ is not None and not b_['move'].vias \
                    and not any(m_.vias for m_ in caps[k[0]]['st']['dmenu'].get(k[1], ()))
            R2 = arrays.get(pads[k][1 - e].component_ref)
            r2 = R2.routes.get(key_name(k)) if R2 is not None else None
            return r2 is not None and r2['via'] is None

        name_k = {key_name(k_): k_ for k_ in mine}

        def holds(R_, o, L):
            """lane `o` holds layer L at array R_ (change_place): it leaves R_ on L, and its other end -- a row part's
            end taken, else its route at the other array -- stands on L too"""
            k_ = name_k.get(o)
            r_ = R_.routes.get(o)
            if k_ is None or r_ is None or r_['exit'][0] != L:
                return False
            if R_ is R:
                return want[k_] == L
            r0_ = R.routes.get(o)
            return r0_ is not None and r0_['exit'][0] == L

        def change_site(k):
            """change_place of lane k here, against its other end as it stands: another array's route, or the end taken
            at a row part"""
            o = 1 - e
            R2 = arrays.get(pads[k][o].component_ref) if (o == 0 or arr_bus[k[0]]) else None
            b_ = berth.get(k) if R2 is None else None
            return change_place(R, key_name(k), want[k], R2, None if b_ is None else b_['via'] is not None, holds)

        ex_at = [None, None, None]      # (the routes' version; each lane's exit at it; what the faces' counts count at it)
        face_of = R.face_of

        def exits():
            """{lane of `mine`: its exit here (layer, place round the array, a via?), None where it has no route} -- read
            once a version of the array's routes; and with them, for the faces' counts, each lane's (face, None) and
            (face, layer) in the lanes' order"""
            if ex_at[0] != R.ver:
                rts, s_, d_, fk_ = R.routes, R.s, {}, []
                for k_ in mine:
                    r = rts.get(key_name(k_))
                    if r is None:
                        d_[k_] = None
                    else:
                        L_, p_ = r['exit']
                        d_[k_] = (L_, s_[p_], 1 if r['via'] is not None else 0)
                        f_ = face_of[p_]
                        fk_.append((f_, None))
                        fk_.append((f_, L_))
                ex_at[:] = [R.ver, d_, fk_]
            return ex_at[1]

        def exit_of(k):
            if ex_at[0] != R.ver:
                exits()
            try:
                return ex_at[1][k]
            except KeyError:        # (a lane of none of `mine`)
                r = R.routes.get(key_name(k))
                return None if r is None else (r['exit'][0], R.s[r['exit'][1]], 1 if r['via'] is not None else 0)

        def between_(E_, p_, n_):
            """another lane's exit on the pair's layer BETWEEN its two exits -- a pair is one lane: the braid's own test of
            a field (a pair split by another lane's end on its layer between its tips), asked here of every state"""
            ea, eb = E_[p_], E_[n_]
            if nlay > 2 and ea[2] and eb[2]:
                # (a pair with a via at both legs, on more routing layers than two: the lanes' route chooses its layer
                # there. On two layers an end's layer is the one it is laid on, via or none)
                return []
            w_ = abs(circ(R, ea[1], eb[1]))
            out_ = []
            for o, eo in E_.items():
                if o in (p_, n_) or not eo or eo[0] != ea[0]:
                    continue
                om_ = mate.get(o)
                if nlay > 2 and eo[2] and (om_ is None or (E_.get(om_) and E_[om_][2])):
                    continue            # (...and so with the lane between, a via at each of its legs)
                da, db = abs(circ(R, eo[1], ea[1])), abs(circ(R, eo[1], eb[1]))
                if da > 1e-6 and db > 1e-6 and da + db <= w_ + 1e-6:
                    out_.append(o)
            return out_

        def face_count(but=None):
            """the lanes each face of this array holds: {(face, None): on every layer, (face, layer): on that layer}"""
            exits()
            # (every lane's two, counted in the lanes' order -- the counts stand in the order they were first met, and
            # what sums over them sums in it; lane `but`'s own two taken off)
            cnt = collections.Counter(ex_at[2])
            r_ = R.routes.get(key_name(but)) if but is not None else None
            if r_ is not None:
                for key_ in ((R.face(r_['exit'][1]), None), (R.face(r_['exit'][1]), r_['exit'][0])):
                    cnt[key_] -= 1
                    if not cnt[key_]:
                        del cnt[key_]
            return cnt

        def over_room():
            """the lanes the faces hold over their room, summed (FL.Rooms)"""
            return sum(max(0.0, n_ - RM.cap(R, f_, L_)) for (f_, L_), n_ in face_count().items()) if RM is not None else 0.0

        def way_blocked(k):
            """lane k's end here rigid -- on the pads' layer, no via -- with a keep-out or a part between its exits"""
            r = R.routes.get(key_name(k))
            return bool(WY is not None and r is not None and r['exit'][0] == pl and WY.between(R.xy(r['exit'][1]), other_end(k, e)[0]))

        def flev(k, L=None, p=None):
            """the level of lane k's exit (as it stands, or at p on L): 0 clear, 1 a via before the block, 2 blocked"""
            if FR is None:
                return 0
            if p is None:
                r = R.routes.get(key_name(k))
                if r is None:
                    return 0
                L, p = r['exit']
            return FR.level(R, fskip[(k[0], e)], nid[k], L, p)

        def make_exit(k):
            m_ = mate.get(k)
            em_ = exit_of(m_) if m_ else None
            hfar = pair_hand(k, 1 - e) if (FL.HANDS and m_) else 0
            oxy = other_end(k, e)[0]
            bxy = (pads[k][e].global_x, pads[k][e].global_y)
            cn_ = face_count(but=k) if RM is not None else None
            # (the bus's other lanes' ends here; which of those lanes are too short for a change; the layer each
            # arrives on at a row part, None for one that ends at an array)
            oth, oth_t, oth_w = [], [], []
            ob_ = []            # (...and of the OTHER buses' lanes: where each leaves, how far round it runs, its layer, has it no via)
            for j in mine:
                if j != k and (BETWEEN or bus_of[j] == bus_of[k]):
                    ej_ = exit_of(j)
                    if ej_:
                        oth.append((ej_, tgt[j], okt[j] if framed(k, j) else None))
                        oth_t.append(tight(j))
                        oth_w.append(want[j] if row_bus[j] else None)
                        if meet and bus_of[j] != bus_of[k]:
                            ob_.append((ej_[1], sweep(R.P, ej_[1], tgt[j], cut_s[bus_of[j]]), lay_ix[ej_[0]], not ej_[2]))
            xb_ = []            # (the meetings each place of the edge would make, counted when the first is asked for)
            short_ = is_short[k]
            far_rg = short_ and far_rigid(k)
            # (the pair's hand with this leg's end at p: pair_hand's own arithmetic, its mate's end read once -- it
            # stands where it stands while this leg is laid)
            g2_ = end_geom(m_, e) if (FL.HANDS and m_) else None

            def hand_at(p):
                if g2_ is None:
                    return 0
                xy_ = R.xy(p)
                a_, b_ = (xy_, g2_[0]) if k < m_ else (g2_[0], xy_)
                return FL.hand_sign(FL.NRMV[R.face(p)], a_, b_, arriving=(e == 1))
            gaps = collections.defaultdict(list)
            for p_, n_ in ((x, mate[x]) for x in mine if x in mate and x < mate[x] and x != k and mate[x] != k):
                ea, eb = exit_of(p_), exit_of(n_)
                if ea and eb and ea[0] == eb[0]:
                    gaps[ea[0]].append((abs(circ(R, ea[1], eb[1])), ea[1], eb[1]))
            # (THE PRICES OF A LANE WHOSE EVERYTHING STANDS AS IT STOOD -- its other end, its mate's, the other lanes'
            # ends here and their targets, the faces' counts: taken as they were priced then, EXIT_MEMO, with the
            # function that priced them (what it reads is what the key holds). A pass that moves nothing lays every
            # lane again to the same prices, and a lane tried on a layer and taken back is laid again as before. Not a
            # lane held to a layer: its price reads the array's free points as they stand)
            # (THE GAP'S ROOM for this lane's crossings at a place, gap_one: its bus's other lanes as they stand -- read
            # off their ends here and at their other array, which the key below holds -- built when first asked for)
            gO = []

            def gap_at_place(L, s_):
                if k[0] in groomy:
                    return 0
                if not gO:
                    js_ = [j for j in mine if j != k and j in okt and j[0] == k[0] and exit_of(j)]
                    rows_, keys_ = [gap_row(j, exit_of(j)[1]) for j in js_], [gap_keys(j, exit_of(j)[1]) for j in js_]
                    gO.append((FL.gap_others(np.array([a_ for a_, _b in keys_], dtype=float),
                                             np.array([b_ for _a, b_ in keys_], dtype=float),
                                             np.array([r_[0] for r_ in rows_], dtype=int),
                                             np.array([r_[1] for r_ in rows_], dtype=float),
                                             np.array([np.nan if r_[2] is None else r_[2] for r_ in rows_], dtype=float),
                                             np.array([lay_ix[exit_of(j)[0]] for j in js_], dtype=int), nlay,
                                             np.array([bool(is_short[j]) for j in js_], dtype=bool),
                                             np.array([gpos[k] > gpos[j] for j in js_], dtype=bool)),
                               min((r_[2] for r_ in rows_ if r_[2] is not None), default=None)))
                o_, h_ = gO[0]
                sd_, en_, end_ = gap_row(k, s_)
                if end_ is not None:
                    h_ = end_ if h_ is None else min(h_, end_)
                elif h_ is None:
                    h_ = GAPS[k[0]].hbox
                src_, dst_ = gap_keys(k, s_)
                return FL.gap_one(o_, src_, dst_, sd_, en_, h_ if end_ is None else end_, lay_ix[L], bool(short_), h_, gap_sz)
            tbl = key_ = None
            if k not in only:
                key_ = (R.ref, e, k, tgt[k], okt.get(k), want[k], far[k], oxy, em_, hfar, short_, far_rg, g2_, tuple(oth), tuple(oth_t),
                        tuple(oth_w), None if cn_ is None else frozenset(cn_.items()),
                        tuple((L_, tuple(v_)) for L_, v_ in gaps.items()))
                had = EXIT_MEMO.get(key_)
                EXIT_N[0] += 1
                if had is not None:
                    EXIT_N[1] += 1
                    tbl_, price_ = had

                    def cost_had(L, p):
                        c = tbl_.get((L, p))
                        if c is None:
                            c = tbl_[(L, p)] = price_(L, p)
                        return c
                    return cost_had
                if len(EXIT_MEMO) >= EXIT_MEMO_MAX:
                    EXIT_MEMO.clear()
                tbl = {}
            # (THE CROSSINGS A PLACE MAKES with the bus's other lanes of its layer, counted by position: a lane whose
            # target stands on one side of this lane's and whose exit would stand on the other -- the same count as
            # lane by lane, read off two sorted lists a layer)
            xs_, xt_ = {}, {}           # (...xt_: the same of the lanes too short for a change alone)
            # (...xw_, xwt_: of the lanes that ARRIVE ON THIS LANE'S LAYER AT A ROW PART -- by their layer here, and
            # under None all of them: out of order with one of those leaving here on another layer, one of the two
            # changes before they cross, FL.XPART)
            xw_, xwt_ = {}, {}
            wk_ = want[k] if row_bus[k] else None
            for (ej, tj, oj), sj_, wj_ in zip(oth, oth_t, oth_w):
                if oj is not None:
                    # (a lane of this one's bus between two arrays: by the frame's order -- its place unrolled, under
                    # its layer and which of the two comes first at their other ends)
                    a_ = okt[k] - oj
                    if a_:
                        xs_.setdefault((ej[0], a_ > 0, 0), []).append(frame_key(k, e, ej[1]))
                        if sj_:
                            xt_.setdefault((ej[0], a_ > 0, 0), []).append(frame_key(k, e, ej[1]))
                    continue
                a_ = circ(R, tgt[k], tj)
                if a_:
                    xs_.setdefault((ej[0], a_ > 0), []).append(ej[1] % R.P)
                    if sj_:
                        xt_.setdefault((ej[0], a_ > 0), []).append(ej[1] % R.P)
                    if wk_ is not None and wj_ == wk_:
                        for key_ in ((None, a_ > 0), (ej[0], a_ > 0)):
                            xw_.setdefault(key_, []).append(ej[1] % R.P)
                            if sj_:
                                xwt_.setdefault(key_, []).append(ej[1] % R.P)
            for v_ in list(xs_.values()) + list(xt_.values()) + list(xw_.values()) + list(xwt_.values()):
                v_.sort()
            hP_ = R.P / 2
            P_ = R.P
            # (circ, written out: ((x - y + P/2) % P) - P/2 -- the same operations, so the same doubles)
            if em_:
                # (the pair's: each other lane's end, a layer, with how far round it stands from the mate's end -- read
                # once a route, not at each point the route prices)
                e1_ = em_[1]
                bet_ = collections.defaultdict(list)
                for ej, _t, _o in oth:
                    bet_[ej[0]].append((ej[1], abs(((ej[1] - e1_ + hP_) % P_) - hP_)))

            def ncross(L, s_, of=xs_):
                s0 = s_ % R.P
                n = 0
                for pos_ in (True, False):
                    xs = of.get((L, pos_))
                    if not xs:
                        continue
                    r0 = bisect.bisect_right(xs, s0)
                    hi = s0 + hP_
                    ahead = (bisect.bisect_right(xs, hi) - r0) if hi < R.P else (len(xs) - r0 + bisect.bisect_right(xs, hi - R.P))
                    # (ahead: the exits within half the way round after this place; a lane whose target is after this
                    # lane's crosses it where its exit is NOT ahead -- and the other way about)
                    n += ahead if pos_ else (len(xs) - ahead - (r0 - bisect.bisect_left(xs, s0)))
                if k in okt:
                    # (...and its own bus's lanes between the two arrays, by the frame's order: one whose other end
                    # comes before this lane's crosses it where it stands after this place here, and the other way)
                    u0 = frame_key(k, e, s_)
                    xa, xb = of.get((L, True, 0)), of.get((L, False, 0))
                    if xa:
                        n += len(xa) - bisect.bisect_right(xa, u0)
                    if xb:
                        n += bisect.bisect_left(xb, u0)
                return n

            def price(L, p):
                s_ = R.s[p]
                # (WHAT ASKS A LANE FOR A CHANGE OF LAYER -- a via before a blocked front, a pair's crossover, a part in
                # a rigid end's way, its ends on two layers, a crossing on one -- costs FL.TIGHT more where the lane has
                # no room for one: one price for each of them)
                lv_c = flev(k, L, p)
                c = ALIGN_MM * abs(((s_ - tgt[k] + hP_) % P_) - hP_) + (0.0, FL.FRONT, FL.FRONT2)[lv_c] \
                    + (FL.TIGHT if (lv_c == 1 and short_) else 0.0)
                if FL.BACK and FL.behind(R, p, bxy, oxy) > FL.BACK:
                    c += 100.0                  # (an end behind its ball on the way to the lane's other end)
                if L == pl and (k, e) in pull:
                    c += FL.PULL                # (no via where a pad of the net on another layer wants one)
                if RM is not None:
                    f_ = R.face(p)
                    c += FL.CROWD * (max(0.0, cn_[(f_, None)] + 1 - RM.cap(R, f_)) + max(0.0, cn_[(f_, L)] + 1 - RM.cap(R, f_, L)))
                if FL.HANDS and hfar and em_ and hand_at(p) * hfar < 0:
                    # (its pair's legs in opposite order at the two ends: a crossover -- a short lane's pair has no
                    # room for one, FL.HANDS)
                    c += FL.FRONT2 if short_ else FL.HANDS
                if WY is not None and L == pl and WY.between(R.xy(p), oxy):
                    # (a rigid end with a keep-out or a part between it and the lane's other end)
                    c += FL.WAY + (FL.TIGHT if short_ else 0.0)
                if k in only:
                    # (a pair laid together: on the one layer asked, and its first leg where the second has a place
                    # beside it -- a free point of the edge two steps off at most, by the same face)
                    if L != only[k]:
                        c += 200.0
                    elif m_ is not None and not em_ and not any(
                            q_ != p and R.edge(q_) and R.face(q_) == R.face(p) and q_ in R.free[L] and R.occ[L].get(q_) is None
                            for d_ in (-2, -1, 1, 2) for q_ in ((p[0] + d_, p[1]), (p[0], p[1] + d_))):
                        c += 30.0
                if abs(((s_ - far[k] + hP_) % P_) - hP_) < R.P / 8:
                    c += 100.0
                if want[k] is not None and L != want[k]:
                    # (...and where one of the two ends cannot leave its layer -- this one with no via, the other
                    # rigid -- there is no way to lay the lane at all: priced as a front blocked with no room for a via)
                    c += CHANGE + ((FL.FRONT2 if (L == pl or far_rg) else FL.TIGHT) if short_ else 0.0)
                nx_ = ncross(L, s_)
                c += CROSS * nx_
                if k in okt:
                    # (...and the crossings it must make in the gap between its two arrays, whatever the layers, that
                    # its stretch of the gap does not hold: what must not be -- priced as an end that cannot be laid)
                    c += FL.FRONT2 * gap_at_place(L, s_)
                if ob_:
                    # (THE OTHER BUSES' LANES IT WOULD MEET on its way round the array from here: each, whatever the
                    # two's layers, FL.MEET; one on this lane's layer with its exit near, a change of layer with no
                    # room for it, FL.TIGHT more -- and where neither has a via, an end that cannot be laid, FL.FRONT2)
                    if not xb_:
                        so_ = np.array([o_[0] for o_ in ob_])
                        mt_ = meets(R.P, R.s_row, sweep(R.P, R.s_row, tgt[k], cut_s[bus_of[k]]), so_,
                                    np.array([o_[1] for o_ in ob_]), wf.TIE_MM)
                        nr_ = mt_ & near(R.P, R.s_row, so_, ge.NEAR_EXITS)
                        lo_ = np.array([o_[2] for o_ in ob_])
                        xb_.extend((mt_.sum(axis=1).tolist(),
                                    [(nr_ & (lo_ == i_)[None, :]).sum(axis=1).tolist() for i_ in range(nlay)],
                                    (nr_ & ((lo_ == 0) & np.array([o_[3] for o_ in ob_]))[None, :]).sum(axis=1).tolist()))
                    at_ = R.at[p]
                    c += FL.MEET * xb_[0][at_] + FL.TIGHT * xb_[1][lay_ix[L]][at_]
                    if L == pl:
                        c += (FL.FRONT2 - FL.TIGHT) * xb_[2][at_]
                if nx_ and (short_ or xt_):
                    # (...and a crossing with no room for the change it asks: FL.TIGHT more)
                    c += FL.TIGHT * (nx_ if short_ else ncross(L, s_, xt_))
                if xw_:
                    # (out of order with a lane that arrives on this lane's layer at a row part and leaves here on
                    # another: one change between the two -- with no room for it where either is too short)
                    nw_ = ncross(None, s_, xw_) - ncross(L, s_, xw_)
                    if nw_:
                        c += FL.XPART * nw_ + FL.TIGHT * (nw_ if short_ else ncross(None, s_, xwt_) - ncross(L, s_, xwt_))
                if em_:
                    dse = abs(((s_ - e1_ + hP_) % P_) - hP_)
                    c += (50.0 if L != em_[0] else 0.0) + (50.0 if dse > 2.2 * max(R.hx, R.hy) else 0.0)
                    # (another lane's end on this layer between this leg's end and its mate's, the ends counted)
                    for pj, dje in bet_.get(L, ()):
                        djs = abs(((pj - s_ + hP_) % P_) - hP_)
                        if min(djs, dje) < dse and djs + dje <= dse + 1e-6:
                            c += 50.0
                for w_, sa, sb in gaps.get(L, ()):
                    if abs(((s_ - sa + hP_) % P_) - hP_) + abs(((s_ - sb + hP_) % P_) - hP_) <= w_ + 1e-6:
                        c += 50.0
                return c
            if tbl is None:
                return price
            EXIT_MEMO[key_] = (tbl, price)

            def cost(L, p):
                c = tbl.get((L, p))
                if c is None:
                    c = tbl[(L, p)] = price(L, p)
                return c
            return cost

        def escape(key):
            net, pds = R.others[key]
            forbid = set()
            for _ in range(4):
                best = None
                for pad in pds:
                    r = FL.route(R, key, pad, net, layers, pl, inner, lambda L, p: 0.0, forbid)
                    if r is not None and (best is None or r['cost'] < best['cost']):
                        best = r
                if best is None:
                    return False
                hold = FL.held_by(R, best)
                FL.put(R, key, best)
                ok_, cut = FL.settle(R, hold)
                if ok_:
                    return True
                FL.rip(R, key)
                forbid |= {p for _L, p in best['pts'][1:]} & (hold | {q_ for h_ in hold | cut for q_ in FL.around(R, h_)})
                if best['via'] is not None:
                    forbid.add(best['via'])
            return False

        budget = [600]
        n_evict = [0]
        only = {}           # lane -> the one layer its exit may take (a pair laid together, pair_fix)

        def blockers(s_):
            """the lanes that keep a via off site s_: a track on it on some layer, a via on it or a step beside it -- and,
            where the rules leave no room beside a via, a track a step beside it with a via past that"""
            if R.near is not None:
                # (FINE: a track too near a via there on some layer, a via too near one there)
                return ({R.occ[L].get(s_) for L in R.occ} | {R.vias.get(s_)} | {R.vias.get((s_[0] + a_, s_[1] + c_)) for a_, c_ in R.vnear}
                        | {R.occ[L].get((s_[0] + a_, s_[1] + c_)) for L in R.occ for a_, c_ in FL.near_tv(R, L, s_)}) - {None}
            out_ = {R.occ[L].get(s_) for L in R.occ} | {R.vias.get(s_)} | {R.vias.get((s_[0] + a_, s_[1] + c_)) for a_, c_ in ORTH}
            if R.tight:
                for a_, c_ in ORTH:
                    nb, far_ = (s_[0] + a_, s_[1] + c_), (s_[0] + 2 * a_, s_[1] + 2 * c_)
                    if far_ in R.vias or far_ in R.resv.match:
                        out_ |= {R.occ[L].get(nb) for L in R.occ}
            return out_ - {None}

        def do(k, deep=0, inn=None):
            name = key_name(k)
            old = FL.rip(R, name)
            forbid = set()
            ballp = R.ball[pads[k][e].pad_number]
            inn = inner if inn is None else inn
            for attempt in range(8):
                push = attempt >= 5 and deep <= 1 and budget[0] > 0
                r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=push)
                if r is None and attempt < 5 and deep <= 1 and budget[0] > 0:
                    forbid = set()
                    r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=True)
                if r is None:
                    break
                if attempt == 0 and not push and deep == 0 and budget[0] > 0 and want[k] is not None and r['exit'][0] != want[k]:
                    # (ITS OTHER END'S LAYER KEPT FROM IT BY ANOTHER LANE: where its way through the lanes is cheaper
                    # than the way round them onto another layer, that lane is moved -- and laid again after it)
                    r2 = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=True)
                    if r2 is not None and r2['exit'][0] == want[k] and r2['cost'] < r['cost'] - 0.5:
                        r = r2
                if attempt == 0 and not push and deep == 0 and budget[0] > 0 and r['cost'] >= FL.FRONT2:
                    # (ITS CHEAPEST WAY STANDS ON WHAT MUST NOT BE -- a short pair's legs in opposite order at its two
                    # ends, a front blocked -- with every other way through another lane's copper: the others are
                    # asked to move, where its way through them is the cheaper. Without it a short pair's leg held to
                    # an inner layer came back on the pads' layer each time, the price of the layer it was held to
                    # paid: its via had a place only where its mate and another lane stood, and the route never
                    # moved them)
                    r2 = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=True)
                    if r2 is not None and r2['cost'] < r['cost'] - 0.5:
                        r = r2
                mv = FL.moved_by(R, name, r, layers)
                if any(v_[0] != '#' for v_ in mv):
                    budget[0] -= 1
                sn_ = FL.state(R)
                olds = {m_: FL.rip(R, m_) for m_ in mv}
                used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
                hold = FL.held_by(R, r)
                FL.put(R, name, r)
                ok, cut = FL.settle(R, hold)
                if hold and not ok and not cut and deep <= 1 and budget[0] > 0:
                    # (A SUPPLY GROUP'S SITE TAKEN AND NONE OTHER FREE: a lane standing on another of its sites makes
                    # room -- it is taken off, the group takes that site, and the lane is routed again with the rest)
                    for _t in range(3):
                        stuck = [R.resv.match[s_] for s_ in sorted(hold) if s_ in R.resv.match
                                 and not any(s2 not in used and s2 not in R.resv.match and not FL.taken(R, s2) for s2 in R.resv.items[R.resv.match[s_]])]
                        best_ = None
                        for it_ in stuck:
                            for s2 in R.resv.items[it_]:
                                if s2 in used or s2 in hold:
                                    continue
                                bl = blockers(s2) - {name}
                                if bl and all((b_ in name_key or b_[0] == '#') and b_ not in olds for b_ in bl) \
                                        and (best_ is None or len(bl) < len(best_)):
                                    best_ = bl
                        if not best_:
                            break
                        for b_ in best_:
                            olds[b_] = FL.rip(R, b_)
                        mv = mv | best_
                        budget[0] -= 1
                        ok, cut = FL.settle(R, hold)
                        if ok:
                            n_evict[0] += 1
                        if ok or cut:
                            break
                if cut:
                    hold = hold | {q_ for b_ in cut for q_ in FL.around(R, b_)}
                if ok:
                    for m_ in sorted(mv, key=lambda v: (v[0] == '#', v)):
                        if not (escape(m_) if m_[0] == '#' else do(name_key[m_], deep + 1)):
                            ok = False
                            break
                if ok:
                    return True
                # (undo, exactly: the array as it stood before this try)
                FL.restore(R, sn_)
                clash = {p for o_ in olds.values() if o_ for _L, p in o_['pts'][1:]} | {o_['via'] for o_ in olds.values() if o_ and o_['via']}
                beside = {q_ for h_ in hold for q_ in FL.beside_site(R, h_)}
                forbid |= ((used & (hold | beside | clash)) - {ballp}) or ({r['via']} if r['via'] is not None else used - {ballp})
            if old is not None:
                FL.put(R, name, old)
            return False

        est_at = {}

        def est():
            """the array's worth as it stands (est_now) -- read once a version of its routes: while this array is
            laid nothing else it is read off moves (the lanes' other ends, the ends at the row parts)"""
            v_ = est_at.get(R.ver)
            if v_ is None:
                v_ = est_at[R.ver] = est_now()
            return v_

        x_pairs = [()]              # (est_now's lanes out of order on one layer, as it last counted them)

        def est_now():
            miss = sum(1 for k in mine if key_name(k) not in R.routes)
            lost = sum(1 for key in R.others if key not in R.routes and key not in walled0)
            cutn = 0        # (no supply ball is cut off in any state: the one gate every change passes holds that, FL.settle)
            v = x = nblk = 0
            fine = 0.0
            E = {k: exit_of(k) for k in mine}
            edges = []
            for k in mine:
                ek = E[k]
                if not ek:
                    continue
                lv_ = flev(k)
                # (an end with a blocked front, or a rigid end with something between, weighs what its exit is charged)
                v += ek[2] + (1 if want[k] is not None and ek[0] != want[k] else 0) + (max(FL.FRONT, 1) if lv_ == 1 else 0)
                nblk += lv_ == 2
                asks_ = int(want[k] is not None and ek[0] != want[k]) + int(lv_ == 1)
                if way_blocked(k):
                    v += max(FL.WAY, 1)
                    asks_ += 1
                if (k, e) in pull and R.routes[key_name(k)]['via'] is None:
                    v += 1
                    nblk += 1                   # (a via that must be: only this step can leave that pad one)
                if FL.HANDS and k in mate and k < mate[k] and pair_hand(k, e) * pair_hand(k, 1 - e) < 0:
                    # (a crossover; a short lane's pair has no room for one -- what must not be, not a change asked)
                    v += FL.FRONT2 if is_short[k] else 2
                    asks_ += 0 if is_short[k] else 1
                if asks_ and is_short[k]:
                    v += FL.TIGHT * asks_           # (each change of layer asked of a lane with no room for one)
                    if want[k] is not None and ek[0] != want[k] and (ek[2] == 0 or far_rigid(k)):
                        v += FL.FRONT2 - FL.TIGHT   # (...its ends on two layers and one of them rigid: no way to lay it)
                    elif want[k] is not None and ek[0] != want[k] and not change_site(k):
                        # (...and VIA MUST HAVE ROOM: no place for its change -- each via end's run lies where another
                        # lane holds the layer it must take -- what must not be)
                        nblk += 1
                fine += ALIGN_MM * abs(circ(R, ek[1], tgt[k])) + R.step * len(R.routes[key_name(k)]['pts'])
            # (the lanes out of order on one layer, every two of them at once: circ's own operations on arrays, the
            # pairs in the order the lanes stand in `mine`)
            ks = [k for k in mine if E[k]]
            if len(ks) > 1:
                s_ = np.array([E[k][1] for k in ks])
                l_ = np.array([lay_ix[E[k][0]] for k in ks])
                x_ = crossed_all(ks, s_)
                m_ = (l_[:, None] == l_[None, :]) & x_
                b_ = np.array([bus_ix[bus_of[k]] for k in ks])
                if not BETWEEN:
                    m_ &= b_[:, None] == b_[None, :]
                ii_, jj_ = np.nonzero(np.triu(m_, 1))
                edges = [(ks[i_], ks[j_]) for i_, j_ in zip(ii_.tolist(), jj_.tolist())]
                if meet:
                    # (...and the lanes of two buses that meet round the array, as their exits are charged: FL.MEET
                    # each whatever their layers; on one layer with their exits near, FL.TIGHT more; neither with a
                    # via, FL.FRONT2)
                    t_ = np.array([tgt[k] for k in ks])
                    n_met, n_near, n_rig = met(s_, t_, ks, b_, l_, np.array([E[k][0] == pl and not E[k][2] for k in ks]))
                    v += FL.MEET * n_met + FL.TIGHT * n_near + (FL.FRONT2 - FL.TIGHT) * n_rig
                if FL.SHORT and edges:
                    T = {k: tight(k) for k in {n_ for ed in edges for n_ in ed}}
                    v += FL.TIGHT * sum(1 for k, j in edges if T[k] or T[j])   # (crossings with no room for their change)
                if e == 0 and any(row_bus[k] for k in ks):
                    # (...and the lanes out of order that leave here on two layers and ARRIVE ON ONE AT A ROW PART: one
                    # change between the two, FL.XPART -- with no room for it, FL.TIGHT more)
                    w_ = np.array([lay_ix[want[k]] if (row_bus[k] and want[k] is not None) else -1 - i_ for i_, k in enumerate(ks)])
                    mw_ = (l_[:, None] != l_[None, :]) & (w_[:, None] == w_[None, :]) & x_
                    if not BETWEEN:
                        mw_ &= b_[:, None] == b_[None, :]
                    ii_, jj_ = np.nonzero(np.triu(mw_, 1))
                    part = [(ks[i_], ks[j_]) for i_, j_ in zip(ii_.tolist(), jj_.tolist())]
                    v += FL.XPART * len(part)
                    if FL.SHORT:
                        v += FL.TIGHT * sum(1 for k, j in part if tight(k) or tight(j))
            x = len(edges)
            x_pairs[0] = edges
            cover, es = 0, list(edges)
            while es:
                top = collections.Counter(n_ for ed in es for n_ in ed).most_common(1)[0][0]
                es = [ed for ed in es if top not in ed]
                cover += 1
            split = 0
            for p_ in mine:
                n_ = mate.get(p_)
                if n_ and p_ < n_ and E[p_] and E[n_]:
                    if E[p_][0] != E[n_][0] or abs(circ(R, E[p_][1], E[n_][1])) > 2.2 * max(R.hx, R.hy) or between_(E, p_, n_):
                        split += 1
            # (...and the crossings in the gap between a bus's two arrays that the gap does not hold: what must not be)
            gapn = sum(gap_now().values())
            return (miss + lost + cutn + split + nblk + gapn, v + 2 * cover + FL.CROWD * over_room(), x, round(fine, 6))

        snap = lambda: FL.state(R)                  # noqa: E731
        back = lambda sn: FL.restore(R, sn)         # noqa: E731  (exact, and a state may be gone back to more than once)
        snap_of = lambda sn: sn                     # noqa: E731

        def split_now(p_):
            ea, eb = exit_of(p_), exit_of(mate[p_])
            if not (ea and eb) or ea[0] != eb[0] or abs(circ(R, ea[1], eb[1])) > 2.2 * max(R.hx, R.hy):
                return True
            return bool(between_({k: exit_of(k) for k in mine}, p_, mate[p_]))

        def pair_fix(among=None):
            """A PAIR NOT SIDE BY SIDE, LAID TOGETHER: both legs taken off, then laid on one layer -- each layer in turn,
            each leg first in turn -- the first where the second has a place beside it; the first state with the pair
            side by side that is worth more than the state it came from is kept (est: a split pair must not be).
            `among`: the pairs of these legs alone, and only those not one lane (a mend after lanes were laid again)"""
            n_ok = 0
            for p_ in order:
                n_ = mate.get(p_)
                if n_ is None or not p_ < n_ or n_ not in tgt:
                    continue
                if among is not None:
                    if (p_ not in among and n_ not in among) or not split_now(p_):
                        continue
                # (a pair with a defect here: its legs not side by side, an end with a blocked front or with something
                # between its exits, or its legs in opposite order at its two ends)
                elif not (split_now(p_) or flev(p_) or flev(n_) or way_blocked(p_) or way_blocked(n_)
                          or (FL.HANDS and pair_hand(p_, e) * pair_hand(p_, 1 - e) < 0)):
                    continue
                was, sn = est(), snap()
                best_ = None
                for Lp in [pl] + inner:
                    if best_ is not None and best_[0] < was:
                        break
                    for first, second in ((p_, n_), (n_, p_)):
                        if best_ is not None and best_[0] < was:
                            break
                        back(snap_of(sn))
                        FL.rip(R, key_name(first))
                        FL.rip(R, key_name(second))
                        only[first] = only[second] = Lp
                        budget[0] = 100
                        ok_ = do(first) and do(second)
                        if ok_ and split_now(p_):
                            ok_ = do(first)
                        del only[first], only[second]
                        if ok_ and key_name(first) in R.routes and key_name(second) in R.routes:
                            e_ = est()
                            if best_ is None or e_ < best_[0]:
                                best_ = (e_, snap())
                if best_ is not None and best_[0] < was:
                    back(best_[1])
                    n_ok += 1
                else:
                    back(sn)
            return n_ok

        def short2(k):
            """lane k too short for a change of layer, its end here not on its other end's layer"""
            r_ = R.routes.get(key_name(k))
            return r_ is not None and want[k] is not None and r_['exit'][0] != want[k] and is_short[k]

        def room2(k):
            """the lanes of its bus that lane k is out of order with on one layer here, one of the two too short for a
            change: crossings with no room"""
            ek = exit_of(k)
            if not FL.SHORT or not ek:
                return []
            tk_ = tight(k)
            wk_ = want[k] if row_bus[k] else None
            return [j for j in mine if j != k and (BETWEEN or bus_of[j] == bus_of[k]) and (tk_ or tight(j))
                    for ej in (exit_of(j),) if ej and (ej[0] == ek[0] or (wk_ is not None and row_bus[j] and want[j] == wk_))
                    and crossed(k, ek[1], j, ej[1])]

        near_at = {}

        def near2(k):
            """lane k runs round this array past the way out of a lane of ANOTHER bus on its own layer, their exits
            near each other (FL.MEET): a crossing with no room for its change, as room2's -- read once a version of
            the array's routes, every lane's at once"""
            if not meet:
                return False
            v_ = near_at.get(R.ver)
            if v_ is None:
                E_ = exits()
                ks = [j for j in mine if E_[j]]
                s_ = np.array([E_[j][1] for j in ks])
                d_ = sweep(R.P, s_, np.array([tgt[j] for j in ks]), np.array([cut_s[bus_of[j]] for j in ks]))
                l_, b_ = np.array([lay_ix[E_[j][0]] for j in ks]), np.array([bus_ix[bus_of[j]] for j in ks])
                m_ = meets(R.P, s_, d_, s_, d_, wf.TIE_MM) & near(R.P, s_, s_, ge.NEAR_EXITS) \
                    & (b_[:, None] != b_[None, :]) & (l_[:, None] == l_[None, :]) & (np.abs(d_)[:, None] >= np.abs(d_)[None, :])
                near_at.clear()
                v_ = near_at[R.ver] = {j for j, a_ in zip(ks, m_.any(axis=1).tolist()) if a_}
            return k in v_

        def ask2(k):
            """lane k too short for a change of layer and asked for one here some other way: a via before a blocked
            front, a part in its rigid end's way, its pair's legs in opposite order at their two ends"""
            if not is_short[k] or key_name(k) not in R.routes:
                return False
            return flev(k) == 1 or way_blocked(k) \
                or bool(FL.HANDS and k in mate and pair_hand(k, e) * pair_hand(k, 1 - e) < 0)

        n_route0 = FL.N_ROUTE[0]
        if not hasattr(R, 'walled0'):
            R.walled0 = [key for key in R.others if key not in R.routes and not escape(key)]    # (on the bare array, once)
        walled0 = R.walled0
        def rooms():
            """{lane: room2 finds it a lane} -- every lane's crossings with no room at once: room2's own test of each
            two lanes, circ's operations on arrays as est() counts the lanes out of order"""
            E_ = exits()
            ks = [k for k in mine if E_[k]]
            if not FL.SHORT or len(ks) < 2:
                return {}
            s_ = np.array([E_[k][1] for k in ks])
            l_ = np.array([lay_ix[E_[k][0]] for k in ks])
            T_ = np.array([is_short[k] for k in ks])
            # (a lane that arrives on a layer at a row part: that layer -- with one of those on it, a crossing whatever
            # the two leave here on)
            w_ = np.array([lay_ix[want[k]] if (row_bus[k] and want[k] is not None) else -1 for k in ks])
            m_ = ((l_[:, None] == l_[None, :]) | ((w_[:, None] >= 0) & (w_[:, None] == w_[None, :]))) \
                & (T_[:, None] | T_[None, :]) & crossed_all(ks, s_)
            if not BETWEEN:
                b_ = np.array([bus_ix[bus_of[k]] for k in ks])
                m_ &= b_[:, None] == b_[None, :]
            return dict(zip(ks, m_.any(axis=1).tolist()))

        if measure:
            if measure == 'pairs':
                # (...'pairs': the lanes out of order on one layer here, every two of them -- the crossings of est's
                # count, for each bus's own share of them, _solve)
                est_now()
                return list(x_pairs[0])
            # (...'who': with the lanes that have a change or a crossing with no room for it here)
            if measure != 'who':
                return est()
            w_all, rm_ = est(), rooms()
            return w_all, {k for k in mine if short2(k) or rm_.get(k, False) or ask2(k)}
        if one is not None:
            # (ONE LANE LAID ON ONE LAYER -- its end here; the caller lays its other end on the same layer and keeps
            # the two where the whole state is worth more: a lane's two ends chosen together)
            k1, L1 = one
            m1 = mate.get(k1)
            if m1 is None or m1 not in tgt:
                only[k1] = L1
                budget[0] = 100
                ok1 = do(k1)
                del only[k1]
                r1 = R.routes.get(key_name(k1))
                return bool(ok1) and r1 is not None and r1['exit'][0] == L1
            # (a PAIR's leg: its two legs taken off and laid together on that layer, each first in turn, as pair_fix
            # lays a pair -- the first lay with the two side by side stands)
            sn1 = snap()
            for first, second in ((k1, m1), (m1, k1)):
                back(snap_of(sn1))
                FL.rip(R, key_name(first))
                FL.rip(R, key_name(second))
                only[first] = only[second] = L1
                budget[0] = 100
                ok1 = do(first) and do(second)
                if ok1 and split_now(k1):
                    ok1 = do(first)
                del only[first], only[second]
                ra, rb = R.routes.get(key_name(first)), R.routes.get(key_name(second))
                if ok1 and ra is not None and rb is not None and ra['exit'][0] == L1 == rb['exit'][0] and not split_now(k1):
                    return True
            back(snap_of(sn1))
            return False
        order = sorted(mine, key=lambda k: start_key(k, start))
        for k in order:
            if key_name(k) not in R.routes:
                do(k)
        hist = [est()]
        if local_[0] is not None:
            # (A ROUND LAID AGAIN WHERE IT WALLS: the passes over the lanes it took off alone -- every other lane
            # stands as the round before laid it)
            order = [k for k in order if key_name(k) in local_[0]]
        for _p in range(passes):
            moved = 0
            for k in order:
                before = R.routes.get(key_name(k))
                was, sn = est(), snap()
                do(k)
                if est() > was:
                    back(sn)
                moved += R.routes.get(key_name(k)) is not before and (before is None or R.routes[key_name(k)]['pts'] != before['pts'])
            hist.append(est())
            if not moved:
                break
        n_pair = pair_fix()
        hist.append(est())
        # (the last repairs: a leg still in is forced through the others, and they are routed again)
        for rnd in range(3):
            gone = [k for k in mine if key_name(k) not in R.routes]
            if not gone:
                break
            budget[0] = 300
            kept = set()
            queue = list(gone)
            for _it in range(60):
                if not queue:
                    break
                k = queue.pop(0)
                if do(k):
                    continue
                name = key_name(k)
                r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inner, make_exit(k), set(), push=True, keep=kept)
                if r is None:
                    continue
                mv = FL.moved_by(R, name, r, layers)
                for m_ in mv:
                    FL.rip(R, m_)
                hold = FL.held_by(R, r)
                FL.put(R, name, r)
                if not FL.settle(R, hold)[0]:
                    FL.rip(R, name)
                    for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                        (escape(m_) if m_[0] == '#' else do(name_key[m_]))
                    continue
                kept.add(name)
                for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                    if m_[0] == '#':
                        escape(m_)
                    elif not do(name_key[m_]):
                        queue.append(name_key[m_])
        # (WHAT MUST NOT BE, ITS NEIGHBOURHOOD LAID AGAIN WITH IT FIRST: a leg still in, another net the lanes wall in, a
        # lane too short for the change its ends ask, A PAIR THAT IS NOT ONE LANE -- its legs on two layers, apart, or
        # another lane's end between them -- the lanes and the other nets' ways that pass near its ball(s) are taken
        # off, it takes its way (a pair both legs on one layer, each layer in turn), then the other nets theirs, then
        # the lanes again -- the ball with the fewest sites a via fits on first, then the deepest; kept where fewer
        # things that must not be are left)
        n_local = 0
        ver, failed_at = [0], {}        # (the state's count of repairs kept; what failed, at which count: not tried again on it)
        # (A PAIR'S REPAIR COSTS NO MORE THAN THE SEARCH IT REPAIRS: the pairs' neighbourhoods -- and those of the lanes
        # in crossings with no room -- are laid again for at most as many routes as this array's own passes asked for:
        # counted, not timed, so a run is the same on any load)
        work_pass, work_pair = FL.N_ROUTE[0] - n_route0, [0]

        def hard_(j):
            bj = R.ball[pads[j][e].pad_number]
            return (sum(1 for a_, c_ in DIAG if R.valid((bj[0] + R.m * a_, bj[1] + R.m * c_), nid[j])),
                    -min(bj[0], bj[1], R.ni - 1 - bj[0], R.nj - 1 - bj[1]), key_name(j))
        for rnd in range(3):
            bad = [('leg', k) for k in mine if key_name(k) not in R.routes] \
                + [('other', key) for key in R.others if key not in R.routes and key not in walled0] \
                + [('short', k) for k in mine if short2(k)] \
                + [('room', k) for k in mine if room2(k) or near2(k) or k in gap_now()] \
                + ([('pair', k) for k in mine if mate.get(k) and k < mate[k] and split_now(k)] if rnd < 2 else [])
            if not bad:
                break
            for kind, it in bad:
                if (it in R.routes if kind == 'other' else (key_name(it) in R.routes) if kind == 'leg'
                        else not split_now(it) if kind == 'pair' else not (room2(it) or near2(it) or it in gap_now()) if kind == 'room'
                        else not short2(it)):
                    continue
                if kind in ('pair', 'room') and (failed_at.get(it) == ver[0] or work_pair[0] >= work_pass):
                    continue
                n_r0 = FL.N_ROUTE[0]
                was, sn = est(), snap()
                bs_ = [R.ball[p_.pad_number] for p_ in R.others[it][1]] if kind == 'other' else \
                    [R.ball[pads[j_][e].pad_number] for j_ in ((it, mate[it]) if kind == 'pair' else (it,))]
                rad = 6 if kind == 'pair' else 6 + 4 * rnd      # (a pair's neighbourhood: the lanes beside it, no wider)
                by_ = lambda r_: any(abs(p_[0] - b_[0]) <= rad and abs(p_[1] - b_[1]) <= rad for _L, p_ in r_['pts'] for b_ in bs_)   # noqa: E731
                its_ = () if kind == 'other' else (it, mate[it]) if kind == 'pair' else (it,)
                near_ = [j for j in mine if j not in its_ and key_name(j) in R.routes and by_(R.routes[key_name(j)])]
                oth_ = [key for key in R.others if (kind, it) != ('other', key) and key in R.routes and by_(R.routes[key])]
                for j in near_:
                    FL.rip(R, key_name(j))
                for key in oth_:
                    FL.rip(R, key)
                budget[0] = 300
                if kind == 'short':
                    # (the short lane first, held to its other end's layer; then the lanes that stood in its way)
                    FL.rip(R, key_name(it))
                    only[it] = want[it]
                    ok_k = do(it)
                    del only[it]
                elif kind == 'room':
                    # (the lane first, the lanes near it off: it takes a layer its crossings leave it room on)
                    FL.rip(R, key_name(it))
                    ok_k = do(it)
                elif kind == 'pair':
                    # (the pair first, BOTH LEGS ON ONE LAYER -- each layer in turn, each leg first in turn -- then the rest;
                    # the state worth the most of those where the pair is one lane)
                    n_ = mate[it]
                    FL.rip(R, key_name(it))
                    FL.rip(R, key_name(n_))
                    base_, best_ = snap(), None
                    lays_ = list(dict.fromkeys([l_ for l_ in (want[it], want[n_], pl) if l_ is not None] + [pl] + inner))[:2]
                    for Lp, first, second in [(Lp, a_, b_) for Lp in lays_ for a_, b_ in ((it, n_), (n_, it))]:
                        if best_ is not None and best_[0] < was:
                            break               # (the first state worth more than the one it came from is taken)
                        if True:
                            back(base_)
                            only[first] = only[second] = Lp
                            budget[0] = 300
                            ok_k = do(first) and do(second)
                            del only[first], only[second]
                            if not ok_k or split_now(it):
                                continue
                            for key in oth_:
                                escape(key)
                            for j in sorted(near_, key=hard_):
                                do(j)
                            for key in oth_:
                                if key not in R.routes:
                                    escape(key)
                            # (...and the pairs among the lanes laid again, each leg by itself, are made one lane again)
                            if est()[0]:
                                pair_fix(among=set(near_))
                            if WHY:
                                log(f'       the pair {key_name(it)} on {Lp}, {key_name(first)} first: est {est()[:2]} (was {was[:2]}); '
                                    f'still not one lane: {split_now(it)}; not out {[key_name(j) for j in mine if key_name(j) not in R.routes][:6]}')
                            if best_ is None or est() < best_[0]:
                                best_ = (est(), snap())
                    if WHY and best_ is None:
                        log(f'       the pair {key_name(it)}: on no layer are both legs out side by side with its neighbourhood off')
                    ok_k = best_ is not None
                    back(best_[1] if best_ else sn)
                else:
                    ok_k = do(it) if kind == 'leg' else escape(it)
                if kind != 'pair':
                    for key in oth_:
                        escape(key)
                    for j in sorted(near_, key=hard_):
                        do(j)
                    for key in oth_:
                        if key not in R.routes:
                            escape(key)
                if WHY:
                    log(f'       local, round {rnd} for {kind} {it if kind == "other" else key_name(it)}: {len(near_)} lanes + {len(oth_)} other nets taken off '
                        f'within {rad}; it is {"out" if ok_k else "NOT out"}; after: not out {[key_name(j) for j in mine if key_name(j) not in R.routes][:6]}, '
                        f'est {est()[:2]} (was {was[:2]})')
                if kind in ('pair', 'room'):
                    work_pair[0] += FL.N_ROUTE[0] - n_r0
                if est() < was:
                    n_local += 1
                    ver[0] += 1
                else:
                    back(sn)
                    failed_at[it] = ver[0]
        n_pair += pair_fix()
        hist.append(est())
        for b_ in FL.audit(R)[:6]:
            log(f'  AUDIT FAILED {R.ref}: {b_}')
        if LANE:
            # (ONE LANE'S END HERE, ASKED: as it stands, and its cheapest way on the pads' layer alone and on any layer,
            # the others in place -- with what each exit is charged)
            for k in mine:
                if LANE not in k[1]:
                    continue
                name = key_name(k)
                r0_ = R.routes.get(name)
                ex_ = make_exit(k)
                q_, Lq_ = other_end(k, e)
                log(f'     LANE {name} at {R.ref} (ball {pads[k][e].pad_number} at {pads[k][e].global_x:.2f},{pads[k][e].global_y:.2f}); its other end at ({q_[0]:.2f}, {q_[1]:.2f}) on {Lq_}; '
                    + ('not out' if r0_ is None else f'now out on {r0_["exit"][0]} by {R.face(r0_["exit"][1])} at {R.xy(r0_["exit"][1])[0]:.2f},{R.xy(r0_["exit"][1])[1]:.2f}, via {r0_["via"]}, {len(r0_["pts"])} points, exit charged {ex_(*r0_["exit"]):.2f}'))
                old_ = FL.rip(R, name)
                for tag_, inn_, push_ in (('on the pads\' layer alone', [], False), ('on the pads\' layer alone, through the lanes', [], True), ('on any layer', inner, False)):
                    r_ = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn_, ex_, set(), push=push_)
                    log(f'        {tag_}: ' + ('NO WAY' if r_ is None else f'cost {r_["cost"]:.2f}, out on {r_["exit"][0]} by {R.face(r_["exit"][1])} at {R.xy(r_["exit"][1])[0]:.2f},{R.xy(r_["exit"][1])[1]:.2f}, '
                        f'via {r_["via"]}, {len(r_["pts"])} points, exit charged {ex_(*r_["exit"]):.2f}, front level {flev(k, *r_["exit"])}, moves {sorted(FL.moved_by(R, name, r_, layers))[:5]}, holds {len(FL.held_by(R, r_))} kept site(s)'))
                    if r_ is not None:
                        num_ = {R.ball[p_.pad_number]: p_.pad_number for p_ in R.pads}
                        for s_ in sorted(FL.held_by(R, r_)):
                            it_ = R.resv.match[s_]
                            log(f'           holds site {s_} kept for net {Bp.nets[it_[0]].name} (ball {num_.get(it_[1])}); that ball\'s other sites: '
                                + str([(s2, 'no via fits' if not R.valid(s2, it_[0]) else 'kept for ' + Bp.nets[R.resv.match[s2][0]].name if s2 in R.resv.match else 'under copper ' + str(sorted({str(R.occ[L_].get(s2)) for L_ in R.occ if R.occ[L_].get(s2)} | ({str(R.vias[s2])} if s2 in R.vias else set()))) if FL.taken(R, s2) else 'free')
                                       for s2 in R.resv.items[it_] if s2 != s_]))
                        log(f'           its way: {[(L_[:2], p_) for L_, p_ in r_["pts"]]}')
                if old_ is not None:
                    FL.put(R, name, old_)
        E = {k: exit_of(k) for k in mine}
        byl = collections.Counter(E[k][0] for k in mine if E[k])
        top = sum(1 for k in mine if E[k] and E[k][0] == pl and not E[k][2])
        log(f'  {R.ref}: {len(mine)} legs of {len({bus_of[k] for k in mine})} bus(es); (must-not-be, vias, same-layer crossings) by pass: '
            + ' -> '.join(str(h[:3]) for h in hist))
        if okt:
            gn_ = gap_now()
            log(f'     crossings in the gap between the arrays that the gap does not hold: {sum(gn_.values())} '
                f'{sorted((key_name(k), n_) for k, n_ in gn_.items())[:8]}')
        sp_ = [(key_name(p_), E[p_][0], E[mate[p_]][0], round(abs(circ(R, E[p_][1], E[mate[p_]][1])), 2),
                pads[p_][e].pad_number, pads[mate[p_]][e].pad_number) for p_ in mine
               if p_ in mate and p_ < mate[p_] and E[p_] and E[mate[p_]]
               and (E[p_][0] != E[mate[p_]][0] or abs(circ(R, E[p_][1], E[mate[p_]][1])) > 2.2 * max(R.hx, R.hy))]
        if sp_:
            log(f'     PAIRS NOT SIDE BY SIDE ({len(sp_)}): (leg, its layer, its mate\'s, mm apart round the array, the two balls) {sp_[:12]}')
        if RM is not None:
            fc_ = face_count()
            log('     room in front of its faces (lanes it holds on every layer / on the pads\' layer; lanes leaving by it): '
                + '; '.join(f'{f_} {min(RM.cap(R, f_), 999):.1f} / {min(RM.cap(R, f_, pl), 999):.1f}, {fc_[(f_, None)]}' for f_ in 'NESW') + f'; over {over_room():.1f}')
        if FL.PULL:
            np_ = [key_name(k) for k in mine if (k, e) in pull and E[k] and R.routes[key_name(k)]['via'] is None]
            log(f'     ends whose net has a pad on another layer beside the ball: {sum(1 for k in mine if (k, e) in pull)}; with no via there: {len(np_)} {np_[:8]}')
        if FL.HANDS:
            oh_ = [key_name(k) for k in mine if k in mate and k < mate[k] and pair_hand(k, e) * pair_hand(k, 1 - e) < 0]
            log(f'     pairs with opposite hands at their two ends: {len(oh_)} {oh_[:10]}')
        if len(bus_ix) > 1:
            ks_ = [k for k in mine if E[k]]
            s_, t_ = np.array([E[k][1] for k in ks_]), np.array([tgt[k] for k in ks_])
            l_, b_ = np.array([lay_ix[E[k][0]] for k in ks_]), np.array([bus_ix[bus_of[k]] for k in ks_])
            x2_ = (l_[:, None] == l_[None, :]) & (b_[:, None] != b_[None, :]) \
                & ((((s_[:, None] - s_[None, :] + R.P / 2) % R.P) - R.P / 2) * (((t_[:, None] - t_[None, :] + R.P / 2) % R.P) - R.P / 2) < 0)
            log(f'     lanes of two buses out of order on one layer here: {int(np.triu(x2_, 1).sum())} pair(s)'
                + ('' if BETWEEN else ' (not counted in the state\'s worth)')
                + ('; meetings of two buses\' lanes round it, whatever their layers: {}; on one layer, their exits near: {}; of those, '
                   'neither with a via: {}'.format(*met(s_, t_, ks_, b_, l_, np.array([E[k][0] == pl and not E[k][2] for k in ks_])))
                   if meet else ''))
        if FL.SHORT:
            nr_ = sorted({tuple(sorted((key_name(k), key_name(j)))) for k in mine for j in room2(k)})
            nv_ = [key_name(k) for k in mine if short2(k) and E[k][2] and not far_rigid(k) and not change_site(k)]
            log(f'     lanes too short for a change of layer (their two parts under {FL.short_len(rules):.2f} mm apart): '
                f'{sum(1 for k in mine if tight(k))}; with ends on two layers: {[key_name(k) for k in mine if short2(k)][:12]}'
                + (f', of them with no place for the change (what must not be): {nv_[:12]}' if nv_ else '')
                + f'; out of order on one layer with one of them -- crossings with no room: {len(nr_)} {nr_[:8]}; '
                f'asked for a change some other way (a blocked front, a part in the way, a pair\'s hands): '
                f'{[key_name(k) for k in mine if ask2(k)][:12]}')
        if WY is not None:
            wb_ = [(key_name(k), WY.between(R.xy(R.routes[key_name(k)]['exit'][1]), other_end(k, e)[0])[:2]) for k in mine
                   if E[k] and E[k][0] == pl and WY.between(R.xy(R.routes[key_name(k)]['exit'][1]), other_end(k, e)[0])]
            log(f'     rigid ends with something between the lane\'s exits on {pl}: {len(wb_)} {wb_[:8]}')
        if FR:
            fb_ = [(key_name(k), E[k][0], flev(k)) for k in mine if E[k] and flev(k)]
            log(f'     ends with a blocked front: {sum(1 for x_ in fb_ if x_[2] == 1)} with room for a via before the block, '
                f'{sum(1 for x_ in fb_ if x_[2] == 2)} with none {fb_[:10]}  [{FR.n} fronts read so far, {FR.t:.1f} s]')
        log(f'     ends by layer {dict(byl)}; on the pads\' layer with no via {top}; not out {[key_name(k) for k in mine if not E[k]][:8]}; '
            f'other nets walled by the lanes {sum(1 for key in R.others if key not in R.routes and key not in walled0)} '
            f'({len(walled0)} on the bare array of {len(R.others)}); supply balls cut off {len(FL.unserved(R) - R.un0)}; '
            f'lanes taken off a supply group\'s site to make room: {n_evict[0]} time(s); a stuck leg\'s neighbourhood laid again: {n_local} kept; '
            f'pairs not side by side laid together: {n_pair} kept; '
            f'PAIRS NOT SIDE BY SIDE, OR WITH ANOTHER LANE BETWEEN THEIR LEGS: {[key_name(k) for k in mine if mate.get(k) and k < mate[k] and split_now(k)]}')
        if WHY:
            # (WHY a leg is not out: its way on the array as the board alone leaves it -- no lane, no site held -- and
            # its way through the lanes as they stand, which of them it would move)
            for k in mine:
                if E[k]:
                    continue
                name = key_name(k)
                pad = pads[k][e]
                b0 = R.ball[pad.pad_number]
                sv = (R.routes, R.occ, R.vias, R.resv.match, R.ver)
                R.routes, R.occ, R.vias, R.resv.match, R.ver = {}, {L: {} for L in layers}, {}, {}, next(FL._VER)
                rb = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, set())
                rs = FL.route(R, name, pad, nid[k], layers, pl, [], lambda L, p: 0.0, set())
                # (...and alone among the supply groups' kept sites: no lane, the sites as they are kept now)
                R.routes, R.occ, R.vias, R.resv.match, R.ver = {}, {L: {} for L in layers}, {}, dict(sv[3]), next(FL._VER)
                fb_ = set()
                for t_ in range(6):
                    ra = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, fb_)
                    if ra is None:
                        log(f'       alone, try {t_}: NO WAY (forbidden {sorted(fb_)[:10]})')
                        break
                    hd = FL.held_by(R, ra)
                    un_ = FL.unserved(R)
                    FL.put(R, name, ra)
                    keep_ = dict(R.resv.match)
                    gu = R.resv.give_up(hd, lambda s_: FL.taken(R, s_)) if hd else True
                    cut_ = FL.unserved(R) - un_ - R.un0
                    log(f'       alone, try {t_}: {[(L_[:3], p_) for L_, p_ in ra["pts"]]} via {ra["via"]}; holds {sorted(hd)} -> '
                        f'{"given up" if gu else "CANNOT be given up: " + str([(s_, keep_[s_], [(s2, "free" if not FL.taken(R, s2) and s2 not in R.resv.match else "kept" if s2 in R.resv.match else "taken") for s2 in R.resv.items[keep_[s_]]]) for s_ in sorted(hd) if s_ in keep_][:3])}; '
                        f'cuts off {sorted(cut_)[:4]}')
                    FL.rip(R, name)
                    R.resv.match = keep_
                    if gu and not cut_:
                        break
                    fb_ |= ({p_ for _L, p_ in ra['pts'][1:]} & (hd | {q_ for h_ in hd | cut_ for q_ in FL.around(R, h_)})) or {ra['via']} if ra['via'] else set(p_ for _L, p_ in ra['pts'][1:3])
                R.routes, R.occ, R.vias, R.resv.match, R.ver = sv
                rp = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, set(), push=True)
                sites = [(b0[0] + R.m * a_, b0[1] + R.m * c_) for a_, c_ in DIAG]
                log(f'     WHY {name} ({R.ref}.{pad.pad_number}, ball {b0}): bare array -- '
                    + ('NO WAY' if rb is None else f'{len(rb["pts"])} points, via {rb["via"]}, out on {rb["exit"][0]}')
                    + (', on the pads\' layer NO WAY' if rs is None else f', on the pads\' layer {len(rs["pts"])} points')
                    + f'; sites beside it a via fits on {[s_ for s_ in sites if R.valid(s_, nid[k])]}, held for supply {[s_ for s_ in sites if s_ in R.resv.match]}, '
                    f'taken {[(s_, R.vias.get(s_) or [R.occ[L].get(s_) for L in layers if R.occ[L].get(s_)]) for s_ in sites if FL.taken(R, s_)]}; through the lanes -- '
                    + ('NO WAY' if rp is None else f'cost {rp["cost"]:.1f}, moves {sorted(FL.moved_by(R, name, rp, layers))[:8]}, holds {len(FL.held_by(R, rp))} supply site(s)'))
        return hist[-1]

    log = print
    S0 = arrays[sref]
    src_l = list(lanes)
    via_s, clr, trk = rules['via_size'], rules['clearance'], rules['fan_track']
    FAR = {'left': (-1, 0), 'right': (1, 0), 'up': (0, -1), 'down': (0, 1)}

    def seg_seg(a_, b_, c_, d_):
        """the least distance between segments a-b and c-d"""
        ccw = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])     # noqa: E731
        if ccw(a_, b_, c_) * ccw(a_, b_, d_) < 0 and ccw(c_, d_, a_) * ccw(c_, d_, b_) < 0:
            return 0.0
        return min(FL.seg_dist(a_, c_, d_), FL.seg_dist(b_, c_, d_), FL.seg_dist(c_, a_, b_), FL.seg_dist(d_, a_, b_))

    def copper_of(bus, m, L):
        """a row part's escape `m` as copper on the board, its lane on layer L: (tracks [(a, b, layer)], its via or None)
        -- the stub on its pad's layer; past its via, the run on the lane's"""
        site = tuple(m.site) if m.vias and m.site is not None else None
        at = lambda p_: site is not None and math.hypot(p_[0] - site[0], p_[1] - site[1]) < 1e-6    # noqa: E731
        tr, past = [], False
        for p_, q_, Lg in m.legs:
            past = past or at(p_)
            if math.hypot(q_[0] - p_[0], q_[1] - p_[1]) > 1e-6:
                tr.append((to_board(bus, p_), to_board(bus, q_), L if (Lg == m.layer and (past or not m.vias)) else Lg))
            past = past or at(q_)
        return tr, (to_board(bus, site) if site is not None else None)

    berth_cu, berth_ok = {}, {}         # (an escape's copper on a layer, and whether the board's own copper clears it: the same every call)
    berth_bx = {}                       # (...and the box that copper stands in, by its tracks' list)
    berth_re = {}                       # bus -> (some lanes' ends chosen again, the ends held, the ends put back): its last choose_berths'

    def choose_berths(bus, quiet=False):
        """each lane of a bus that ends at row parts takes one of its pad's escapes, pad by pad along the rows: the
        stub alone where the lane leaves the source on the pad's layer, else the cheapest escape with a via that
        stands clear of the ends taken before it (then the lane keeps its layer); else the stub, the lane to change.
        A pair's legs take stubs alone, and escapes with a via only the two together (pairs_by_via).
        Returns what the bus's ends cost in all. `quiet`: nothing logged"""
        log = (lambda *a_, **k_: None) if quiet else print
        dm = caps[bus]['st']['dmenu']
        src_c = to_frame(bus, cen(sref))
        mine = [k for k in lanes if k[0] == bus]
        got, paid, n = {}, {}, collections.Counter()      # (lane -> the end it took: its copper and net; -> its price)

        hug_ = 0.005 + rules.get('grid', 0.025) / 2
        # (an end's stub is its lane's last stretch: measured at the LANE's width where that is the wider -- a lane 0.15
        # wide come onto a 0.12 stub stood 9 um inside the bar from the via of the pad beside it, "ends crowded")
        trk_l = max(trk, rules.get('track', trk))

        # (the widest bar _clash2 holds two ends' copper to: two ends whose boxes stand farther apart than it are clear
        # of each other, and are not measured track by track)
        # (two vias held apart by RE.via_pitch -- a via and the clearance, or the run's drill and the board's
        # hole-to-hole rule, the larger -- as every via the lattices place is: held to the copper alone, a connector's two
        # staggered rows of ends took vias 0.67 mm apart where the board's 0.5 mm between two 0.2 mm holes asks 0.7)
        vv_ = RE.via_pitch(via_s, clr, rules)
        far_ = max(vv_, via_s / 2 + clr + trk_l / 2 + hug_, trk_l + clr + hug_) + 1e-6
        if PAIRS_ is not None:
            far_ += PAIRS_.largest()

        def box(tr, via):
            """the box an end's copper stands in -- its tracks' ends, its via; () where it has none"""
            b_ = berth_bx.get(id(tr))
            if b_ is None:
                qs = [q_ for a_, b2_, _L in tr for q_ in (a_, b2_)] + ([via] if via is not None else [])
                b_ = berth_bx[id(tr)] = (min(q_[0] for q_ in qs), min(q_[1] for q_ in qs),
                                         max(q_[0] for q_ in qs), max(q_[1] for q_ in qs)) if qs else ()
            return b_

        def clash(tr, via, net, every=False):
            """the lanes whose ends taken this copper is not clear of: the first met, or (`every`) each of them"""
            hit = []
            bx = box(tr, via)
            for k2, (tr2, via2, net2) in got.items():
                if net2 == net:
                    continue
                if hit and not every:
                    break
                bx2 = box(tr2, via2)
                if not bx or not bx2 or bx2[0] - bx[2] > far_ or bx[0] - bx2[2] > far_ or bx2[1] - bx[3] > far_ or bx[1] - bx2[3] > far_:
                    continue
                if _clash2(tr, via, tr2, via2, net, net2):
                    hit.append(k2)
            return hit

        def _clash2(tr, via, tr2, via2, net=None, net2=None):
            # (at the bar the lanes' route's own audit holds an end to -- the hug clearance and half a grid step
            # off the grid, plan_audit's static and pitch bars -- not the bare rule: a stub 9 um short of it between
            # two neighbours' vias was "ends crowded", no solve's to move)
            # (...two vias at the rule itself: a row of pads 0.4 mm apart takes a 0.3 via each at 0.09, and held
            # wider every second pad of a connector's far row lost its escape and took the stub turned away)
            # (two kinds of nets the board's rules space apart: each bar the rule's extra over the clearance, pair_extra)
            xvv = xtv = xvt = xtt = 0.0
            if PAIRS_ is not None and net is not None and net2 is not None:
                xvv, xtv = pair_extra(net, net2, 'via', 'via'), pair_extra(net2, net, 'track', 'via')
                xvt, xtt = pair_extra(net, net2, 'track', 'via'), pair_extra(net, net2)
            if via is not None and via2 is not None and math.hypot(via[0] - via2[0], via[1] - via2[1]) < max(vv_, via_s + clr + xvv) - 1e-6:
                return True
            if via is not None and any(FL.seg_dist(via, a_, b_) < via_s / 2 + clr + trk_l / 2 + hug_ + xtv - 1e-6 for a_, b_, _L in tr2):
                return True
            if via2 is not None and any(FL.seg_dist(via2, a_, b_) < via_s / 2 + clr + trk_l / 2 + hug_ + xvt - 1e-6 for a_, b_, _L in tr):
                return True
            if any(L1 == L2 and seg_seg(a_, b_, c_, d_) < trk_l + clr + hug_ + xtt - 1e-6 for a_, b_, L1 in tr for c_, d_, L2 in tr2):
                return True
            return False

        def options(k, by_via=False):
            """lane k's ends at its pad, the cheapest first: (cost, its place in the menu, the move, the lane's layer
            there). A stub on its own layer; an escape with a via on the layer the lane leaves the source on -- and,
            dearer by a change, on each other layer but the pad's own: a pad whose every escape toward the source on
            the lane's layer stands on an end already taken has another layer to take before the stub turned away
            from the source, which the lanes' route has no plan for under its own part. A PAIR's leg: its stubs alone
            -- or (`by_via`) its escapes with a via alone, which its pair takes together (pair_by_via)"""
            r = S0.routes.get(key_name(k))
            Lw = r['exit'][0] if r is not None else None
            padL = next((l_ for l_ in pads[k][1].layers if l_ in layers), None)
            # (a lane too short for a change of layer -- its pad nearer the source than a change needs: an end turned
            # away has it round its part across the lanes between, where a crossing has no room -- FL.TIGHT more)
            pq_ = (pads[k][1].global_x, pads[k][1].global_y)
            short_k = bool(FL.SHORT) and FL.box_gap(FL.box_of(S0), pq_ + pq_) < FL.short_len(rules, k in mate)
            opts = []
            for m in dm.get(k[1], ()):
                fx, fy = FAR[m.direction]
                away = 3.0 if fx * (src_c[0] - m.exit_pt[0]) + fy * (src_c[1] - m.exit_pt[1]) < 0 else 0.0
                away += FL.TIGHT if (away and short_k) else 0.0
                # (a STUB turned away holds the lane to its pad's layer past its own part: dearer than the escape
                # with a via turned the same way, whose lane the route lays on a layer of its own under the part)
                away += 3.0 if (away and not m.vias) else 0.0
                ln = sum(math.hypot(q_[0] - p_[0], q_[1] - p_[1]) for p_, q_, _L in m.legs)
                if k in mate and bool(m.vias) != by_via:
                    Ls = []                 # (a pair's legs: stubs on the pads' layer, side by side -- or both by a via)
                elif not m.vias:
                    Ls = [m.layer]
                else:
                    Ls = ([Lw] if Lw not in (None, padL) else []) + [l_ for l_ in [S0.pad_layer] + S0.inner if l_ not in (Lw, padL)]
                for L in Ls:
                    c = m.vias + (CHANGE if Lw is not None and L != Lw else 0.0) + S0.__dict__.get('dear', {}).get(L, 0.0) + away + 0.05 * ln \
                        + (0.01 if m.vias and m.layer != L else 0.0)
                    opts.append((c, len(opts), m, L))
            return Lw, sorted(opts, key=lambda o: o[:2])
        # (the pad with the fewest ends toward the source first -- a connector's far row, whose every way passes under
        # the part -- then along the rows)
        # (THE BOARD'S OWN COPPER BESIDE AN END: an escape was measured on the layer its menu laid it on; laid on another
        # layer it is measured again, against every other net's pad there -- a run under a connector on the far side's
        # layer met the capacitors standing on that side)
        refs_ = {pads[k][1].component_ref for k in mine}
        bx_ = [(min(p_.global_x for r_ in refs_ for p_ in Bp.footprints[r_].pads) - 6, min(p_.global_y for r_ in refs_ for p_ in Bp.footprints[r_].pads) - 6),
               (max(p_.global_x for r_ in refs_ for p_ in Bp.footprints[r_].pads) + 6, max(p_.global_y for r_ in refs_ for p_ in Bp.footprints[r_].pads) + 6)]
        stat_ = [(p_, RE.pad_reach(p_), bool(p_.drill) or '*.Cu' in p_.layers, frozenset(p_.layers), p_.net_id)
                 for fp_ in Bp.footprints.values() for p_ in fp_.pads
                 if p_.pad_type != 'np_thru_hole' and bx_[0][0] <= p_.global_x <= bx_[1][0] and bx_[0][1] <= p_.global_y <= bx_[1][1]]

        # (RE.pad_gap measures a pad only where its copper can reach within a millimetre of the point; past that it
        # answers with a distance greater still, clear of any bar here. The pads that far from an end's via and from
        # each of its tracks -- by their centres, all at once -- are so of every point asked: left out before any is)
        st_x, st_y = np.array([p_.global_x for p_, *_r in stat_]), np.array([p_.global_y for p_, *_r in stat_])
        st_r = np.array([rch_ for _p, rch_, *_r in stat_])
        # (a pad's own clearance above the board's -- RE.pad_more -- kept off every other net's end as check_drc grades it)
        st_more = [RE.pad_more(p_, clr) for p_, *_r in stat_]
        st_far = max(1.0, via_s / 2 + clr + max(st_more, default=0.0), trk / 2 + clr + max(st_more, default=0.0)) + 1e-6

        # (...and THE BOARD'S OWN HOLES -- its vias', its drilled pads' -- each the board's hole-to-hole rule off an end's
        # via's hole, whatever the two nets: copper of one net may overlap, drills may not)
        h2h_ = rules.get('hole_to_hole', 0.0)
        holes_ = [(v_.x, v_.y, (v_.drill or 0.0) / 2) for v_ in Bp.vias
                  if bx_[0][0] <= v_.x <= bx_[1][0] and bx_[0][1] <= v_.y <= bx_[1][1]] \
            + [((p_.global_x if getattr(p_, 'hole_x', None) is None else p_.hole_x),
                (p_.global_y if getattr(p_, 'hole_y', None) is None else p_.hole_y), p_.drill / 2)
               for fp_ in Bp.footprints.values() for p_ in fp_.pads
               if p_.drill and bx_[0][0] <= p_.global_x <= bx_[1][0] and bx_[0][1] <= p_.global_y <= bx_[1][1]] \
            if h2h_ > 0 else []
        hl_x = np.array([h_[0] for h_ in holes_])
        hl_y = np.array([h_[1] for h_ in holes_])
        hl_r = np.array([h_[2] for h_ in holes_])

        def static_clash(tr, via, net):
            if via is not None and holes_ and bool(np.any(np.hypot(hl_x - via[0], hl_y - via[1]) - hl_r
                                                          < rules.get('via_drill', 0.0) / 2 + h2h_ - 1e-6)):
                return True
            if not stat_:
                return False
            near = np.zeros(len(stat_), bool)
            if via is not None:
                near |= np.hypot(st_x - via[0], st_y - via[1]) - st_r <= st_far
            for a_, b_, _L in tr:
                vx, vy = b_[0] - a_[0], b_[1] - a_[1]
                L2 = vx * vx + vy * vy
                t_ = np.clip(((st_x - a_[0]) * vx + (st_y - a_[1]) * vy) / L2, 0.0, 1.0) if L2 >= 1e-12 else 0.0
                near |= np.hypot(st_x - a_[0] - t_ * vx, st_y - a_[1] - t_ * vy) - st_r <= st_far
            # (each pad measured as the board is graded: RE.pad_gap)
            for p_, rch_, dr_, ls_, pn_ in (stat_[n_] for n_ in np.nonzero(near)[0].tolist()):
                if pn_ == net:
                    continue
                e_ = RE.pad_more(p_, clr)
                if via is not None and RE.pad_gap(p_, via, rch_, st_far) < via_s / 2 + clr + e_ - 1e-6:
                    return True
                for a_, b_, L_ in tr:
                    if not (dr_ or L_ in ls_):
                        continue
                    n_ = max(1, int(math.hypot(b_[0] - a_[0], b_[1] - a_[1]) / 0.02))
                    for i_ in range(n_ + 1):
                        q_ = (a_[0] + (b_[0] - a_[0]) * i_ / n_, a_[1] + (b_[1] - a_[1]) * i_ / n_)
                        if RE.pad_gap(p_, q_, rch_, st_far) < trk / 2 + clr + e_ - 1e-6:
                            return True
            return False
        # (A PAD OF ANOTHER PART WITHIN A ROW PART'S OWN BOX, ON ANOTHER FACE, THAT THE FIELD WALLED IN (`far`) -- a
        # capacitor between a connector's two rows, on the side its pins are not: its way out is a via of its own net
        # in it, through every layer. The place is kept: an end whose copper, on any layer, stands within a via's bar
        # of it is set aside as one that meets the board's own copper is. Unkept, every pin of the far row took a via
        # between the rows and a track across to the source's side, one a pin pitch, and no via fitted anywhere among
        # them: the pad shipped walled in, with no other net's via beside it for the step's lesson to name)
        kept_ = []
        if FL.FARPAD and far:
            bus_nets_ = set(nid.values())
            for r_ in sorted(refs_):
                ps_ = Bp.footprints[r_].pads
                on_ = {l_ for p_ in ps_ for l_ in p_.layers}
                x0_, x1_ = min(p_.global_x for p_ in ps_), max(p_.global_x for p_ in ps_)
                y0_, y1_ = min(p_.global_y for p_ in ps_), max(p_.global_y for p_ in ps_)
                for p_, _rch, dr_, ls_, pn_ in stat_:
                    if f'{p_.component_ref}.{p_.pad_number}' not in far \
                            or not pn_ or pn_ in bus_nets_ or dr_ or (ls_ & on_) or p_.component_ref in refs_ or n_pads[pn_] < 2 \
                            or not (x0_ <= p_.global_x <= x1_ and y0_ <= p_.global_y <= y1_):
                        continue
                    q_ = (p_.global_x, p_.global_y)
                    if all(o_n == pn_ or RE.pad_gap(o_p, q_, o_r, st_far) >= via_s / 2 + clr + RE.pad_more(o_p, clr) - 1e-6
                           for o_p, o_r, _d, _l, o_n in stat_):
                        kept_.append((q_, pn_))
        # (...AND A ROW PART'S OWN SUPPLY PIN whose net pours on none of the pin's layers -- a ground pin of a fine-pitch
        # connector between its signal pins, the plane on an inner layer: its way to its net is a via of its own IN the
        # pin, through every layer, and the place is kept from the first lay, as the human board keeps it (a via in
        # nearly every such pin). Unkept, the ends took the column under the pin -- the one no signal pin of the row
        # needs -- for an inner pin's run back past the row on an inner layer: no via fitted in the pin or beside it,
        # and its net shipped open)
        poured_ = collections.defaultdict(set)
        for z_ in Bp.zones or ():
            if z_.net_id:
                poured_[z_.net_id].add(z_.layer)
        bus_nets_ = set(nid.values())
        for r_ in sorted(refs_):
            for p_ in Bp.footprints[r_].pads:
                pn_ = p_.net_id
                if not pn_ or pn_ in bus_nets_ or not poured_.get(pn_) or n_pads[pn_] < 2 or p_.drill \
                        or p_.pad_type == 'np_thru_hole' or poured_[pn_] & set(p_.layers):
                    continue
                q_ = (p_.global_x, p_.global_y)
                if all(o_n == pn_ or RE.pad_gap(o_p, q_, o_r, st_far) >= via_s / 2 + clr + RE.pad_more(o_p, clr) - 1e-6
                           for o_p, o_r, _d, _l, o_n in stat_):
                    kept_.append((q_, pn_))

        def place_clash(tr, via, net):
            """this copper stands within a via's bar of a place kept for another net's pad (kept_)"""
            for q_, pn_ in kept_:
                if pn_ == net:
                    continue
                if via is not None and math.hypot(via[0] - q_[0], via[1] - q_[1]) < vv_ - 1e-6:
                    return True
                if any(FL.seg_dist(q_, a_, b_) < via_s / 2 + clr + trk_l / 2 - 1e-6 for a_, b_, _L in tr):
                    return True
            return False
        order = sorted(mine, key=lambda k: (pads[k][1].component_ref, sum(1 for c_, _i, m_, L_ in options(k)[1] if c_ < 3.0 and not m_.vias) > 0,
                                             round(pads[k][1].global_x, 3), round(pads[k][1].global_y, 3)))
        for k in order:
            berth.pop(k, None)
        opt_of = {k: options(k) for k in order}
        NO_END = 50.0

        def copper(k, i_, m, L):
            if (k, id(m), L) not in berth_cu:
                berth_cu[(k, id(m), L)] = copper_of(bus, m, L)
            return berth_cu[(k, id(m), L)]

        def static_ok(k, i_, m, L):
            if (k, id(m), L) not in berth_ok:
                cu_ = copper(k, i_, m, L)
                berth_ok[(k, id(m), L)] = not static_clash(*cu_, nid[k]) and not place_clash(*cu_, nid[k])
            return berth_ok[(k, id(m), L)]

        # (TWO KINDS OF NETS THE BOARD'S RULES SPACE APART -- PAIRS_ -- AT A ROW PART: a clash the pair's extra alone
        # makes, two ends clear of each other at the run's own clearance, is a matter between BOTH ends, answered at the
        # least cost. Each end is priced dearer by what it costs the lanes of the other kind: for each, the price of
        # its cheapest end clear of this one less the price of its cheapest end. So the end that keeps the other kind's
        # ends off their cheapest pays for it, as any end pays for its own way, and not the ends it would meet -- one
        # ordinary lane's run along a row is priced at every end of the other kind it would turn away)
        def kind_clash(k, tr, via, j, trj, vj):
            return (nid[k] != nid[j] and _clash2(tr, via, trj, vj, nid[k], nid[j])
                    and not _clash2(tr, via, trj, vj))

        def kind_priced(k, opts):
            if PAIRS_ is None or not opts:
                return opts
            others = [j for j in mine if j != k and j in raw_of and (
                pair_extra(nid[k], nid[j]) or pair_extra(nid[k], nid[j], 'via', 'via')
                or pair_extra(nid[k], nid[j], 'track', 'via') or pair_extra(nid[j], nid[k], 'track', 'via'))]
            if not others:
                return opts
            rivals = [(j, [(c_j, copper(j, i_j, m_j, L_j)) for c_j, i_j, m_j, L_j in raw_of[j][1]
                           if static_ok(j, i_j, m_j, L_j)]) for j in others]
            return kinds_priced(opts, lambda o_: copper(k, *o_[1:]), rivals,
                                lambda cu_, j, cu_j: kind_clash(k, cu_[0], cu_[1], j, cu_j[0], cu_j[1]), NO_END)

        if PAIRS_ is not None:
            raw_of = dict(opt_of)
            opt_of = {k: (opt_of[k][0], kind_priced(k, opt_of[k][1])) for k in order}

        def put(k, c_, m, L, tr, via):
            berth[k] = {'move': m, 'layer': L, 'tracks': tr, 'via': via, 'exit': to_board(bus, m.exit_pt)}
            got[k], paid[k] = (tr, via, nid[k]), c_

        def drop(k):
            berth.pop(k, None), got.pop(k, None), paid.pop(k, None)

        def take(k, count=False):
            """lane k takes its cheapest end clear of the board's copper and of the ends taken"""
            dbg_ = count and BERTH and BERTH in k[1]
            for c_, i_, m, L in opt_of[k][1]:
                tr, via = copper(k, i_, m, L)
                if not static_ok(k, i_, m, L):
                    n['an end set aside: not clear of the board\'s own copper'] += count
                    continue
                if clash(tr, via, nid[k]):
                    n['an end set aside: not clear of one taken'] += count
                    if dbg_:
                        log(f'          {m.direction} on {L}: not clear of an end taken')
                    continue
                put(k, c_, m, L, tr, via)
                return True
            return False
        for k in order:
            Lw, opts = opt_of[k]
            if BERTH and BERTH in k[1]:
                log(f'       BERTH {k[1]} pad {pads[k][1].component_ref}.{pads[k][1].pad_number} at ({pads[k][1].global_x:.2f}, {pads[k][1].global_y:.2f}); the lane leaves the source on {Lw}; '
                    f'its options: {[(round(c_, 2), m_.direction, m_.vias, L_, tuple(round(x_, 2) for x_ in to_board(bus, m_.exit_pt))) for c_, _i2, m_, L_ in opts]}')
            take(k, count=True)

        # (A PAIR WHOSE STUBS DO NOT SERVE IT -- a leg with no end, or one whose stub is turned away from the source: a
        # part stands in front of its pads, a pair's room past their stubs' ends is not there, and its stubs toward the
        # source are in no menu -- takes ESCAPES WITH A VIA, ITS TWO LEGS TOGETHER: on one layer, their exits side by
        # side as their pads stand -- no farther apart, in the pads' order -- so the pair leaves its part as one lane, as
        # its stubs would have had it. The cheapest such two clear of the board's own copper, of the ends taken and of
        # each other, where they cost less than what the legs had. Its legs' ends are then one: neither is chosen
        # again alone (better, rechoose))
        def turned(k):
            fx_, fy_ = FAR[berth[k]['move'].direction]
            e_ = berth[k]['move'].exit_pt
            return fx_ * (src_c[0] - e_[0]) + fy_ * (src_c[1] - e_[1]) < 0

        def pair_by_via(a, b):
            """the pair's legs a, b -- neither with an end -- each on an escape with a via, the two together (above):
            True, or False with nothing taken"""
            pa, pb = pads[a][1], pads[b][1]
            ux, uy = pa.global_x - pb.global_x, pa.global_y - pb.global_y
            apart = math.hypot(ux, uy) + 1e-6
            va_, vb_ = options(a, by_via=True)[1], options(b, by_via=True)[1]
            best = None
            for ca, ia, ma, La in va_:
                if not vb_ or (best is not None and ca + vb_[0][0] >= best[0] - 1e-9):
                    break
                if not static_ok(a, ia, ma, La):
                    continue
                tra, via_a = copper(a, ia, ma, La)
                if clash(tra, via_a, nid[a]):
                    continue
                ea = to_board(bus, ma.exit_pt)
                for cb, ib, mb, Lb in vb_:
                    if best is not None and ca + cb >= best[0] - 1e-9:
                        break
                    eb = to_board(bus, mb.exit_pt)
                    dx, dy = ea[0] - eb[0], ea[1] - eb[1]
                    if Lb != La or math.hypot(dx, dy) > apart or dx * ux + dy * uy <= 0 or not static_ok(b, ib, mb, Lb):
                        continue
                    trb, via_b = copper(b, ib, mb, Lb)
                    if clash(trb, via_b, nid[b]) or _clash2(tra, via_a, trb, via_b):
                        continue
                    best = (ca + cb, (ca, ma, La, tra, via_a), (cb, mb, Lb, trb, via_b))
            if best is None:
                return False
            put(a, *best[1])
            put(b, *best[2])
            return True

        def pairs_by_via(among=None):
            """each pair of the bus (`among`: of these legs) whose stubs do not serve it, on escapes with a via where
            it has them (pair_by_via) and they cost less: how many"""
            n_ = 0
            for a in order:
                b = mate.get(a)
                if b is None or b not in opt_of or order.index(b) < order.index(a) or (among is not None and a not in among and b not in among):
                    continue
                if all(k_ in berth and not turned(k_) for k_ in (a, b)):
                    continue
                was_, h_ = paid.get(a, NO_END) + paid.get(b, NO_END), hold()
                drop(a), drop(b)
                if pair_by_via(a, b) and paid[a] + paid[b] < was_ - 1e-9:
                    n_ += 1
                else:
                    back_to(h_)
            return n_

        def as_one(k):
            """lane k is a pair's leg on an escape with a via: its end and its mate's are one (pair_by_via)"""
            return k in mate and k in berth and bool(berth[k]['move'].vias)
        # (A WAY BACK: the pads take their ends one after another, and a lane whose cheaper ends all stood on ends taken
        # before it was left a dear one -- turned away from the source, to round its part across the lanes between. Such
        # a lane takes a cheaper end; each lane standing on it moves on to a free end of about its own price, or takes one
        # in its turn from the lanes on that -- a chain along the row to the first pad with an end to spare, as a row's
        # far pads shift one place each. Kept where the bus's ends cost less in all, else as it was; the work counted)
        total = lambda: sum(paid.get(k_, NO_END) for k_ in mine)        # noqa: E731
        hold = lambda: ({k_: berth[k_] for k_ in mine if k_ in berth}, dict(got), dict(paid))    # noqa: E731
        work = [0]

        def back_to(h_):
            for k_ in mine:
                berth.pop(k_, None)
            berth.update(h_[0])
            got.clear(), got.update(h_[1]), paid.clear(), paid.update(h_[2])
        n_via = pairs_by_via()

        def better(k, old_k, allow, seen, depth=0):
            """lane k (off its end, which cost old_k) on another, the lanes that stood on that one moved on in their turn
            -- each to a free end, or onto one more lane's -- with the ends of them all costing no more than they did
            plus `allow` (below zero: less): True, or False with nothing changed"""
            if depth > 24 or work[0] > 1500:
                return False
            h_ = hold()
            for c_, i_, m, L in opt_of[k][1]:
                slack = old_k + allow - c_          # (what the lanes moved on may cost more in all)
                if slack < -1e-9:
                    break
                if not static_ok(k, i_, m, L):
                    continue
                work[0] += 1
                tr, via = copper(k, i_, m, L)
                bl = clash(tr, via, nid[k], every=True)
                if not any(b_ in seen or as_one(b_) for b_ in bl):
                    was_b = {b_: paid[b_] for b_ in bl}
                    for b_ in bl:
                        drop(b_)
                    put(k, c_, m, L, tr, via)
                    ok_ = True
                    for b_ in sorted(bl, key=order.index):
                        p0_ = sum(paid.values())
                        if not (take(b_) and paid[b_] - was_b[b_] <= slack + 1e-9):
                            drop(b_)
                            if not better(b_, was_b[b_], slack, seen | {k} | set(bl), depth + 1):
                                ok_ = False
                                break
                        slack -= sum(paid.values()) - p0_ - was_b[b_]
                    if ok_:
                        return True
                    back_to(h_)
            return False
        n_back = 0
        for _rnd in range(3):
            moved_ = 0
            for k in sorted(mine, key=lambda k_: (-(paid.get(k_, NO_END) - (opt_of[k_][1][0][0] if opt_of[k_][1] else 0.0)), order.index(k_))):
                if as_one(k):
                    continue
                opts = opt_of[k][1]
                have = paid.get(k, NO_END)
                if not opts or have - opts[0][0] < CHANGE - 1e-9:
                    break                           # (every lane left has an end within a change of its cheapest)
                was_t, h0_ = total(), hold()
                drop(k)
                # (...by half a change at the least: not a shuffle for a hair of copper)
                if better(k, have, -CHANGE / 2, {k}) and total() < was_t - 1e-9:
                    moved_ += 1
                    n_back += 1
                else:
                    back_to(h0_)
            if not moved_:
                break
        away_ = []
        for k in order:
            b_ = berth.get(k)
            if b_ is None:
                n['NO END'] += 1
                continue
            m, L, Lw = b_['move'], b_['layer'], opt_of[k][0]
            fx_, fy_ = FAR[m.direction]
            if fx_ * (src_c[0] - m.exit_pt[0]) + fy_ * (src_c[1] - m.exit_pt[1]) < 0:
                n['TURNED AWAY from the source'] += 1
                away_.append(f'{k[1]} ({pads[k][1].component_ref}.{pads[k][1].pad_number})')
            n['with a via' if m.vias else ('stub' if Lw in (None, L) else 'stub, the lane to change layer')] += 1
        if n_back:
            n['a dear end changed for a cheaper, the ends in its way chosen again'] = n_back
        if n_via:
            n['pairs whose stubs do not serve them, their two legs on escapes with a via together'] = n_via
        if away_:
            log(f'  {bus}: ends turned away from the source: {away_[:12]}')
        log(f'  {bus}: {len(mine)} ends at row parts -- {dict(n)}; lanes\' layers there {dict(collections.Counter(b_["layer"] for k_, b_ in berth.items() if k_[0] == bus))}')

        def rechoose(ks):
            """lanes `ks` -- their layers at the source have changed -- choose their ends again, every other lane's as
            it stands: what the bus's ends then cost in all"""
            # (a pair on escapes with a via is chosen again whole)
            ks = set(ks) | {mate[k_] for k_ in ks if as_one(k_)}
            for k_ in ks:
                drop(k_)
                opt_of[k_] = options(k_)
            if PAIRS_ is not None:
                raw_of.update({k_: opt_of[k_] for k_ in ks})
                for k_ in ks:
                    opt_of[k_] = (opt_of[k_][0], kind_priced(k_, opt_of[k_][1]))
            for k_ in sorted(ks, key=order.index):
                take(k_)
            pairs_by_via(among=ks)
            return total()
        berth_re[bus] = (rechoose, hold, back_to)
        return total()

    one_ = next(iter(caps)) if len(caps) == 1 else None
    # (SEVERAL BUSES, every part of theirs on a lattice: in one queue, solve_group)
    joint_, own_ = all(arr_bus.values()), {}
    if joint_:
        # ONE BUS BETWEEN TWO BALL ARRAYS: its lanes lined up with each other at both -- one order kept from array to
        # array (lattice_ends.solve_pair) -- where a group's lanes each aim at their own other end
        best_, seen_ = None, {}
        for start_ in starts_:
            if claim is not None and not claim(start_):
                continue
            if one_ is None:
                Rs_, w_, own_ = FL.solve_group(caps, Bp, rules, layers, ban=ban, start=start_, laid=laid, far=far,
                                               prev=prev if laid is None else None)
            else:
                Rs_, w_ = FL.solve_pair(caps[one_], Bp, rules, layers, ban=ban, start=start_, laid=laid, far=far,
                                        prev=prev if laid is None else None)
            seen_[start_] = list(w_)
            print(f'  START {start_} ({START_NAMES[start_]}): (what must not be, vias + 2 x dips, crossings) {w_[:3]}'
                  + ('  -- its state as its own process found it, put on the arrays here' if laid is not None else ''), flush=True)
            if best_ is None or w_ < best_[0]:
                best_ = (w_, start_, Rs_, own_)
        if measure_only:
            if keep is not None and best_ is not None:
                keep.update(start=best_[1], state=tuple(FL.state(R_) for R_ in best_[2]))
            return seen_
        w_, s_best, Rs_, own_ = best_
        bus_at = {l_: bus for bus, l_ in lanes}
        fin_ = tuple(FL.state(R_) for R_ in Rs_)        # (as solve_pair's `laid` takes it: before the lanes are renamed)
        for R_ in Rs_:
            R_.routes = {(k_ if str(k_).startswith('#') else key_name((bus_at[k_], k_))): r_ for k_, r_ in R_.routes.items()}
            R_.ver = next(FL._VER)
        arrays = {R_.ref: R_ for R_ in Rs_}
        print(f'PAIR OF ARRAYS {sref} -> {", ".join(drefs)}: {len(lanes)} legs; the best of {len(starts_)} start(s) {s_best} ({START_NAMES[s_best]}), {w_[:3]}; '
              f'not out {sum(1 for k in lanes for e_ in (0, 1) if key_name(k) not in arrays[pads[k][e_].component_ref].routes)}; ENDS FOUND IN {time.time() - t0:.1f} s')
    else:
        # (EACH ARRAY READ BARE FIRST: the ways out the other nets' balls with no via place need are laid on the bare
        # array, before any lane, and those it walls in by itself are told from those the lanes wall in -- solve_array's
        # `walled0`. What stands then is EVERY start's beginning, whichever process searches it and whatever start ran
        # there before: read inside the first start's own search, the ways stood on the arrays for that start alone, and
        # the next one in its process laid its lanes where they would have stood)
        solve_array(S0, 0, src_l, log, starts_[0], measure=True)
        for bus in caps:
            if arr_bus[bus]:
                solve_array(arrays[caps[bus]['st']['dref']], 1, [k for k in lanes if k[0] == bus], log, starts_[0], measure=True)
        base_ = {ref: FL.state(R) for ref, R in arrays.items()}
        best_, seen_ = None, {}
        for start_ in starts_:
            if claim is not None and not claim(start_):
                continue
            for ref, R in arrays.items():
                FL.restore(R, base_[ref])
            berth.clear()
            if prev is not None and laid is None:
                # (A ROUND LAID AGAIN WHERE IT WALLS: the field the round before laid put on the arrays as read bare, the
                # kept sites it matched carried where they still stand, the places now kept -- a walled pad's own via's --
                # cleared of every route standing on them or a via's bar from them, and the vias ruled out taken off; the
                # items matched again; and only what was taken off laid again below, the passes over it alone)
                gone_, said_ = set(), []
                for ref, R in arrays.items():
                    new_, got_, un_ = FL.carry_over(R, prev[0][ref], ban, {key_name(k_): key_name(m_) for k_, m_ in mate.items()})
                    gone_ |= got_
                    if new_ or got_:
                        said_.append(f'{ref}: {len(new_)} kept item(s) new, {len(got_)} route(s) taken off'
                                     + (f', unmatched still {un_}' if un_ else ''))
                berth.update(prev[1])
                local_[0] = gone_
                print(f'  the field the round before laid, put on the arrays and laid again where it walls: '
                      + ('; '.join(said_) or 'nothing stands on the places kept'), flush=True)
                FL.CARRIED[0] = bool(said_)
            if laid is not None:
                # (the start's state as its own process found it: the arrays', the ends at the row parts -- put here,
                # and the whole measured as that process measured it)
                for ref, R in arrays.items():
                    FL.restore(R, laid[0][ref])
                berth.update(laid[1])
                res = dict(laid[2])
                for bus in caps:
                    if arr_bus[bus]:
                        ref = caps[bus]['st']['dref']
                        res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log, start_, measure=True)
                res[sref] = solve_array(S0, 0, src_l, log, start_, measure=True)
                w_ = tuple(sum(v[i] for v in res.values()) for i in range(4))
                seen_[start_] = list(w_)
                print(f'  START {start_} ({START_NAMES[start_]}): (what must not be, vias + 2 x dips, crossings) {w_[:3]}'
                      '  -- its state as its own process found it, put on the arrays here', flush=True)
                best_ = (w_, start_, {ref: FL.state(R) for ref, R in arrays.items()}, dict(berth), dict(res))
                continue
            n_start_ = FL.N_ROUTE[0]
            r0 = solve_array(S0, 0, src_l, log, start_)
            res = {sref: r0}
            for bus in caps:
                if arr_bus[bus]:
                    ref = caps[bus]['st']['dref']
                    res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log, start_)
                else:
                    choose_berths(bus)

            def again():
                # (the source again: its targets the other ends as they stand now -- and the other ends once more, to
                # the source's ways out as they are)
                res[sref] = solve_array(S0, 0, src_l, log, start_)
                for bus in caps:
                    if arr_bus[bus]:
                        ref = caps[bus]['st']['dref']
                        res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log, start_)
                    else:
                        choose_berths(bus)

            def whole():
                # (the whole state's worth: each array's as they ALL stand now -- an array laid before another was laid
                # again was measured against ends that have moved since)
                for bus in caps:
                    if arr_bus[bus]:
                        ref = caps[bus]['st']['dref']
                        res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log, start_, measure=True)
                res[sref] = solve_array(S0, 0, src_l, log, start_, measure=True)
                return tuple(sum(v[i] for v in res.values()) for i in range(4))
            again()
            w_ = whole()
            # (WHAT MUST NOT BE LEFT BETWEEN TWO ARRAYS -- an end laid to another's layer that has moved since: the
            # arrays in turn again, at most MORE_ROUNDS times, while the whole state is worth more for it; the best kept.
            # AT NO MORE THAN THE SEARCH'S OWN COST: for as many routes as the two rounds before asked for -- counted,
            # not timed, so a run is the same on any load)
            work0_ = FL.N_ROUTE[0] - n_start_
            for _more in range(MORE_ROUNDS):
                if not w_[0] or FL.N_ROUTE[0] - n_start_ >= 2 * work0_:
                    break
                keep_ = ({ref: FL.state(R) for ref, R in arrays.items()}, dict(berth), dict(res))
                again()
                w2_ = whole()
                if w2_ < w_:
                    w_ = w2_
                    continue
                for ref, R in arrays.items():
                    FL.restore(R, keep_[0][ref])
                berth.clear()
                berth.update(keep_[1])
                res.clear()
                res.update(keep_[2])
                break
            # (A LANE'S TWO ENDS CHOSEN TOGETHER, where its two arrays stand too near for a change of layer between
            # them: laid array by array, each end took its layer against the other as it then stood, and a lane was
            # left on two layers, or out of order on one with a neighbour, with no room to mend either. Each such
            # lane is laid on each layer in turn AT BOTH ENDS; the state worth the most is kept where it is worth
            # more than the one it came from. At no more than the search's own cost, counted in routes -- its OWN count:
            # sharing the rounds' before it, a start whose rounds had used theirs up chose no lane's ends together)
            n_tog, n_two0 = 0, FL.N_ROUTE[0]
            for bus in caps:
                if not arr_bus[bus] or not FL.SHORT:
                    continue
                ref = caps[bus]['st']['dref']
                D_, mine_b = arrays[ref], [k for k in lanes if k[0] == bus]
                if FL.box_gap(FL.box_of(S0), FL.box_of(D_)) >= FL.short_len(rules):
                    continue

                def worth():
                    ws_, who_s = solve_array(S0, 0, src_l, log, start_, measure='who')
                    wd_, who_d = solve_array(D_, 1, mine_b, log, start_, measure='who')
                    return tuple(a_ + b_ for a_, b_ in zip(ws_, wd_)), (who_s | who_d) & set(mine_b)
                was_, who_ = worth()
                tried_ = set()
                while who_ - tried_ and FL.N_ROUTE[0] - n_two0 < work0_:
                    k = min(who_ - tried_)
                    tried_ |= {k, mate.get(k, k)}
                    keep_ = (FL.state(S0), FL.state(D_))
                    best_k = None
                    lay_s = lambda L_: solve_array(S0, 0, src_l, log, start_, one=(k, L_))       # noqa: E731
                    lay_d = lambda L_: solve_array(D_, 1, mine_b, log, start_, one=(k, L_))      # noqa: E731
                    # (the layers its two ends stand on first -- one end brought to the other's; the rest only where
                    # neither served: most lanes are mended there, at a third of the lays)
                    own_ = [L_ for L_ in dict.fromkeys(R_.routes[key_name(k)]['exit'][0] for R_ in (S0, D_) if key_name(k) in R_.routes)]
                    cand_ = own_ + [L_ for L_ in [S0.pad_layer] + S0.inner if L_ not in own_]
                    # (a PAIR's arrays in either order: the end laid second takes its hands from the first)
                    for first_, second_ in ((lay_s, lay_d), (lay_d, lay_s))[:2 if k in mate else 1]:
                        if best_k is not None:
                            break
                        for i_c, L_ in enumerate(cand_):
                            if best_k is not None and i_c >= len(own_):
                                break
                            FL.restore(S0, keep_[0])
                            FL.restore(D_, keep_[1])
                            ok_a = first_(L_)
                            ok_b = bool(ok_a) and second_(L_)
                            if LANE and LANE in k[1]:
                                log(f'       LANE {k[1]} its two ends on {L_} ({"source" if first_ is lay_s else "other end"} first): '
                                    f'{"laid" if ok_a else "NO WAY"} / {"laid" if ok_b else ("NO WAY" if ok_a else "-")}'
                                    + (f'; the state then {tuple(round(v_, 2) for v_ in worth()[0][:3])} against {tuple(round(v_, 2) for v_ in was_[:3])}' if ok_b else ''))
                            if not ok_b:
                                continue
                            w2_, who2_ = worth()
                            if w2_ < was_ and (best_k is None or w2_ < best_k[0]):
                                best_k = (w2_, who2_, FL.state(S0), FL.state(D_))
                    if best_k is not None:
                        was_, who_ = best_k[:2]
                        FL.restore(S0, best_k[2])
                        FL.restore(D_, best_k[3])
                        n_tog += 1
                        tried_ = set()              # (the state has moved: every lane left may be tried on it)
                    else:
                        FL.restore(S0, keep_[0])
                        FL.restore(D_, keep_[1])
            # (...and a lane that ends at a ROW PART: its end at the source laid on each layer in turn and its bus's
            # ends at the row parts chosen again to it -- a stub that cannot leave its pad's layer has the source come to
            # it, an escape with a via goes to the source's -- kept where the source's state and the bus's ends together
            # are worth more. The same count of its own)
            n_row, n_row0 = 0, FL.N_ROUTE[0]
            for bus in caps:
                if arr_bus[bus] or not FL.SHORT:
                    continue
                mine_b = [k for k in lanes if k[0] == bus]

                def worth_r(tot_):
                    ws_, who_s = solve_array(S0, 0, src_l, log, start_, measure='who')
                    return (ws_[0], ws_[1] + tot_) + tuple(ws_[2:]), who_s & set(mine_b)
                # (a bus with no such lane is left as it stands)
                if not (solve_array(S0, 0, src_l, log, start_, measure='who')[1] & set(mine_b)):
                    continue
                tot0_ = choose_berths(bus, quiet=True)
                re_, hold_, back_ = berth_re[bus]
                lay_of = lambda: {k_: (S0.routes[key_name(k_)]['exit'][0] if key_name(k_) in S0.routes else None)   # noqa: E731
                                  for k_ in mine_b}
                was_, who_ = worth_r(tot0_)
                tried_ = set()
                while who_ - tried_ and FL.N_ROUTE[0] - n_row0 < work0_:
                    k = min(who_ - tried_)
                    tried_ |= {k, mate.get(k, k)}
                    keep_ = (FL.state(S0), hold_())
                    lay0_ = lay_of()
                    best_k = None
                    # (the layer its end at the row part stands on first, then the rest only where that did not serve)
                    own_ = [berth[k]['layer']] if k in berth else []
                    for i_c, L_ in enumerate(own_ + [L_ for L_ in [S0.pad_layer] + S0.inner if L_ not in own_]):
                        if best_k is not None and i_c >= len(own_):
                            break
                        FL.restore(S0, keep_[0])
                        back_(keep_[1])
                        if not solve_array(S0, 0, src_l, log, start_, one=(k, L_)):
                            continue
                        # (the ends of the lanes whose layer at the source has changed, this one's and any it moved)
                        lay1_ = lay_of()
                        w2_, who2_ = worth_r(re_([k_ for k_ in mine_b if lay1_[k_] != lay0_[k_]]))
                        if LANE and LANE in k[1]:
                            log(f'       LANE {k[1]} its end at the source on {L_}, its bus\'s ends at the row parts chosen again: '
                                f'the state then {tuple(round(v_, 2) for v_ in w2_[:3])} against {tuple(round(v_, 2) for v_ in was_[:3])}')
                        if w2_ < was_ and (best_k is None or w2_ < best_k[0]):
                            best_k = (w2_, who2_, FL.state(S0), hold_())
                    if best_k is not None:
                        was_, who_ = best_k[:2]
                        FL.restore(S0, best_k[2])
                        back_(best_k[3])
                        n_row += 1
                        tried_ = set()
                    else:
                        FL.restore(S0, keep_[0])
                        back_(keep_[1])
            if n_tog or n_row:
                w_ = whole()
                log(f'  lanes laid again with their two ends on one layer, chosen together: {n_tog} kept; '
                    f'lanes to row parts laid again at the source, their bus\'s ends chosen again: {n_row} kept')
            seen_[start_] = list(w_)
            log(f'  routes asked for: {FL.N_ROUTE[0] - n_start_}; lanes priced {EXIT_N[0]}, {EXIT_N[1]} of them with everything '
                f'their prices are read off as it stood before -- those prices taken again')
            EXIT_N[:] = [0, 0]
            print(f'  START {start_} ({START_NAMES[start_]}): (what must not be, vias + 2 x dips, crossings) {w_[:3]}', flush=True)
            if best_ is None or w_ < best_[0]:
                best_ = (w_, start_, {ref: FL.state(R) for ref, R in arrays.items()}, dict(berth), dict(res))
        if measure_only:
            if keep is not None and best_ is not None:
                keep.update(start=best_[1], state=tuple(best_[2:]))
            return seen_
        w_, s_best, st_, bt_, res = best_
        fin_ = (st_, dict(bt_), dict(res))         # (as the `laid` path takes it)
        for ref, R in arrays.items():
            FL.restore(R, st_[ref])
        berth.clear()
        berth.update(bt_)
        print(f'  the best of {len(starts_)} start(s): {s_best} ({START_NAMES[s_best]}), {w_[:3]}', flush=True)
        dt = time.time() - t0
        vias = sum(v[1] for v in res.values())
        print(f'GROUP {sref} -> {", ".join(drefs)}: {len(lanes)} legs, {len(caps)} buses; at arrays {[b_ for b_ in caps if arr_bus[b_]]}, at row parts '
              f'{[b_ for b_ in caps if not arr_bus[b_]]}; vias + changes + 2 x dips counted at the arrays {vias}; not out {sum(v[0] for v in res.values())}; '
              f'ENDS FOUND IN {dt:.1f} s')
    # (EACH BUS'S OWN CROSSINGS AS THESE ENDS COUNT THEM: two of its lanes out of order on one layer, at the source and
    # at its array -- est's pairs, the bus's own; one bus between two arrays, its own search's count. Written beside
    # its plan, and told with the count its lanes' solve reads in its own frame once that solve has built it
    # (negotiated_buses.tell_crossings): where the two stand far apart the ends were chosen blind to what the lanes
    # then have to cross. Read off the state as it stands; nothing is laid by it)
    x_bus = collections.Counter()
    if joint_:
        x_bus.update({bus: int(own_[bus][2] if own_ else w_[2]) for bus in caps})
    else:
        mute_ = lambda *a_, **k_: None      # noqa: E731
        for k_, j_ in solve_array(S0, 0, src_l, mute_, measure='pairs'):
            if k_[0] == j_[0]:
                x_bus[k_[0]] += 1
        for bus in caps:
            if arr_bus[bus]:
                x_bus[bus] += len(solve_array(arrays[caps[bus]['st']['dref']], 1, [k for k in lanes if k[0] == bus],
                                              mute_, measure='pairs'))
    # ---- the ends as copper on the bare board, and each bus's plan in its own frame
    as_laid = {ref: FL.state(R) for ref, R in arrays.items()}       # (the lanes as laid: what every drawing starts from)
    left0 = {ref: set(FL.serve(R)[2]) for ref, R in arrays.items()} if FL.SUPPLY_DRAWN else {}
    drawn_ = []

    def lay(moved=None, stood=None):
        """THE FIELD DRAWN from the lanes as laid: the supply balls' and the other balls' copper as planned
        (lattice_ends.serve) -- or, `moved` {array: a plan}, that plan with a few vias moved (serve's `again`: the
        local answer to a ball the field rings in, solve) -- with the lanes' and each bus's plan in its own frame,
        written to OUT. `stood` {array: sites}: the sites those vias stood on. A ball such a plan leaves no via
        that the plan as laid gave one is an outer ball left its own layer straight off the edge (R.no_via), read
        back apart. (0 or 1 as solve's, the bus nets' full names, the plans as written, the balls read back not
        joined to a via that neither the bare array cuts off nor the plan left so)"""
        if drawn_:
            for ref, R in arrays.items():
                FL.restore(R, as_laid[ref])
        drawn_.append(1)
        NRM = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}
        tracks, vias_, ends = [], [], {}
        nearer = {}             # (lane, end) -> how far (mm) its tip stands in from its exit on the edge
        ends_at = {}            # (the lanes drawn on under a part to its near face: that part)
        under_ = []
        legs_ = {}              # ((a pair's leg, end) -> its points as drawn)
        mate2, nid2, over_ = dict(mate), dict(nid), []        # (...with those of the pairs between two parts of the group, by their nets; each such leg's track over from the one to the other)
        need = via_s / 2 + clr + trk / 2
        for ref, R in arrays.items():
            left_ = ()
            if FL.SUPPLY_DRAWN:
                # (the supply balls' copper first: a lane's track beside one of its vias is then drawn a hair off it too)
                plan_ = (moved or {}).get(ref)
                R.no_via = set(plan_[2]) - left0[ref] if plan_ is not None else set()
                t_, v_, left_ = FL.supply_copper(R, rules, plan=plan_)
                tracks += t_
                vias_ += v_
                tp_, vp_ = FL.pads_copper(R, rules)
                tracks += tp_
                vias_ += vp_
                print(f'  {ref}: {sum(1 for b_, net_ in R.sup.items() if net_ in R.plane_nets)} supply balls -- {len(v_)} vias '
                      f'({sum(1 for x_ in v_ if x_["size"] < via_s - 1e-6)} finer, in a pad), {len(t_)} stubs and straps, {len(left_)} left unserved')
            pushes = {}
            # (FINE: no track drawn off a via -- a point too near one was closed while it stood, R.near)
            pbn_ = getattr(R, 'pb_near', None) or {}
            # (...a via moved off its site, `stood`: a track beside that site stays the hair off it that it was drawn,
            # where no via standing asks one of it -- the lanes as they were drawn, to the hair)
            was_ = [s_ for s_ in sorted((stood or {}).get(ref, ())) if s_ not in R.vias]
            for vp in (list(R.vias) + was_ if R.near is None else ()):
                for b_, (a_, c_) in enumerate(ORTH):
                    dl, dl2 = FL.via_off(rules, R.hx if a_ else R.hy, R.hy if a_ else R.hx)
                    if dl <= 0 and dl2 <= 0:
                        continue
                    pt_ = (vp[0] + a_, vp[1] + c_)
                    q, vq = R.xy(pt_), R.xy(vp)
                    if vp not in R.vias and any(v_ in R.vias for v_ in ((pt_[0] + x_, pt_[1] + y_) for x_, y_ in ORTH)):
                        continue
                    # (the layers where the lanes' audit's hair would draw a track there into a pad: the pads' layer's alone)
                    near_ = frozenset(L_ for L_, v_ in pbn_.items() if v_.get(pt_, 0) >> b_ & 1)
                    pushes.setdefault((round(q[0], 4), round(q[1], 4)), []).append(((round(vq[0], 4), round(vq[1], 4)), (a_, c_), max(dl, 0.0), max(dl2, 0.0), near_))

            def off_(q_, own, L_=None, lane=True):
                """point q_ drawn a hair off each via beside it but its lane's own -- on a layer other than the pads', by
                what the lanes' route's audit asks of a lane beside a via (FL.via_off), but where that would draw it into a
                pad (R.pb_near): there by the pads' layer's hair. What is no bus's `lane` asks that audit nothing: as far off as the copper has to
                stand, no more -- moved for the one via it stood as near again to the next"""
                ps_ = [(d_[0][0] * d_[i_], d_[0][1] * d_[i_])
                       for vk_, *d_ in pushes.get((round(q_[0], 4), round(q_[1], 4)), ()) if vk_ != own
                       for i_ in (1 if (not lane or L_ is None or L_ == R.pad_layer or L_ in d_[3]) else 2,)]
                return (q_[0] + sum(d_[0] for d_ in ps_), q_[1] + sum(d_[1] for d_ in ps_))

            def draw(r, net_, pad=None, leg=None, lane=False):
                """route r drawn as net_'s copper: its tracks, a hair off each via beside them but its own, and its via;
                the points as drawn. `leg`: whose, a pair's leg's to be drawn nearer its mate (legs_closed); `lane`: a bus's"""
                vq = R.xy(r['via']) if r['via'] is not None else None
                own = (round(vq[0], 4), round(vq[1], 4)) if vq is not None else None
                pts = []
                if R.kind == 'row':
                    # (a pin's stub to its ball, and each straight run one track: the lattice's steps are fine)
                    st_ = R.pad_stub(pad) if pad is not None else None
                    if st_ is not None:
                        tracks.append({'start': tuple(st_[0]), 'end': tuple(st_[1]), 'width': trk, 'layer': R.pad_layer, 'net_id': net_})
                    r = dict(r, pts=straight_runs(r['pts']))
                for i_, (L, p) in enumerate(r['pts']):
                    q = R.xy(p)
                    pts.append((L, tuple(q) if (i_ == 0 or (round(q[0], 4), round(q[1], 4)) == own) else off_(q, own, L, lane)))
                for (L1, p1), (L2, p2) in zip(pts, pts[1:]):
                    if L1 == L2 and math.hypot(p2[0] - p1[0], p2[1] - p1[1]) > 1e-6:
                        tracks.append({'start': tuple(p1), 'end': tuple(p2), 'width': trk, 'layer': L1, 'net_id': net_, **({'leg': leg} if leg else {})})
                if vq is not None:
                    vias_.append({'x': vq[0], 'y': vq[1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_})
                return pts
            for net_, pts_ in R.told[2] if R.told is not None and FL.SUPPLY_DRAWN else ():
                # (the way on from the via of a pad no pour joins)
                draw({'pts': pts_, 'via': None}, net_)
            # (every via the field has here, [(its middle, how far off it the lanes' route stays, its net)]: an end is drawn nearer its row by them)
            net_of_, off_via_ = {key_name(k_): nid[k_] for k_ in lanes}, {}
            for x_, y_, z_, n_ in ([(v_.x, v_.y, v_.size, v_.net_id) for v_ in Bp.vias] + [(v_['x'], v_['y'], v_['size'], v_['net_id']) for v_ in vias_]
                                   + [(*R.xy(r_['via']), via_s, net_of_.get(k_, (R.others.get(k_) or (None,))[0])) for k_, r_ in R.routes.items() if r_['via'] is not None]):
                off_via_[(x_, y_), n_] = FL.lane_off(rules, z_)(x_, y_)

            def short_(p_, n_):
                """how much nearer than the lanes' route draws one an end of net n_ at p_ stands to another's via"""
                return max((o_ - math.dist(R.xy(p_), q_) for (q_, m_), o_ in off_via_.items() if m_ != n_), default=-1.0)
            for k in lanes:
                for e in (0, 1):
                    if pads[k][e].component_ref != ref or (e == 1 and not arr_bus[k[0]]):
                        continue
                    r = R.routes.get(key_name(k))
                    if r is None:
                        continue
                    nr_ = near_of(k, e)
                    if nr_ is not None and FL.on_stretch(R, r['exit'][1], nr_):
                        # (an end on a short gap's stretch: drawn its points nearer its outer row, as far as its own
                        # copper allows. Its copper and its plan's end are the one route drawn here, so every reader
                        # after the hand-over -- the relayer's runs, the layers' bans and separations, the walls --
                        # reads the end as it stands)
                        tp_ = FL.near_trim(R, r, nr_[0], nr_[3] * R.m, lambda p_, n_=nid[k]: short_(p_, n_))[0]
                        if len(tp_) < len(r['pts']):
                            q0_, q1_ = R.xy(r['exit'][1]), R.xy(tp_[-1][1])
                            nearer[(k, e)] = math.hypot(q0_[0] - q1_[0], q0_[1] - q1_[1])
                            r = dict(r, pts=tp_)
                    pts = draw(r, nid[k], pads[k][e], (k, e) if k in mate and r.get('under') is None else None, lane=True)
                    if k in mate and r.get('under') is None:
                        legs_[(k, e)] = pts
                    ends.setdefault(k, [None, None])[e] = (pts[-1][1], r['exit'][0], vec_frame(k[0], NRM[R.face(r['exit'][1])]))
                    if r.get('under') is not None:
                        # (A LANE UNDER A PART IN FRONT OF ITS OWN: its copper goes on through that part's lattice, as the search laid
                        # it, and ends at its near face -- to the lanes' route an end of that part, one_search.Through)
                        w_, C_ = r['under'], arrays[r['under']['part']]
                        nc_ = None if k in mate or k[0] not in NEAR_AT else NEAR_AT[k[0]][C_.ref].get(C_.ref)
                        line_ = [tuple(map(float, q_)) for q_ in w_['line']]
                        out_ = np.array(w_['out'], float)
                        under_.append((k, tuple(pts[-1][1]), line_, out_, nc_[3] * C_.m if nc_ is not None else 0, r['exit'][0]))
                        ends_at[k] = w_['part']
            # (A BALL OF ANOTHER NET THE ARRAY GIVES NO VIA PLACE, still unserved: its way out of the array, drawn as the
            # lanes' are -- FL.CUT_OUT)
            cut_ = getattr(R, 'cutout', None) or {}
            R.cutout_drawn = set()
            for key_, b_ in sorted(cut_.items()):
                if key_ in R.routes and (b_ in left_ or b_ in R.let or R.told is not None):         # (the one search's: what is laid is drawn)
                    # (a part's read plainly from its pad's middle on, as a lane's)
                    r_, n_ = R.routes[key_], R.others[key_][0]
                    leg_ = (('#', n_), r_['end_of']) if r_.get('mate') is not None else None
                    pts_ = draw(r_, n_, R.others[key_][1][0] if getattr(R, 'searched', False) else None, leg_)
                    if leg_ is not None:
                        legs_[leg_], nid2[leg_[0]], mate2[leg_[0]] = pts_, n_, ('#', r_['mate'])
                        ends.setdefault(leg_[0], [None, None])[leg_[1]] = (pts_[-1][1], pts_[-1][0])
                        if r_.get('on'):
                            over_.append((leg_[0], r_['on'][-1]))
                        R.cutout_drawn.add(b_)
                        continue
                    on_ = pts_[-1][1]
                    for q_ in R.routes[key_].get('on') or ():
                        # (...and on to the pad close by, or the part, it goes to)
                        tracks.append({'start': tuple(on_), 'end': tuple(q_), 'width': trk, 'layer': pts_[-1][0], 'net_id': R.others[key_][0]})
                        on_ = q_
                    if R.routes[key_].get('end'):
                        # (...or by a via at the ball and one at that pad)
                        line_, v_ = R.routes[key_]['end']
                        tracks.append({'start': tuple(line_[0]), 'end': tuple(v_), 'width': trk, 'layer': R.pad_layer, 'net_id': R.others[key_][0]})
                        # (...one for all of its net that come there)
                        if not any(u_['net_id'] == R.others[key_][0] and math.hypot(u_['x'] - v_[0], u_['y'] - v_[1]) < 1e-6 for u_ in vias_):
                            vias_.append({'x': v_[0], 'y': v_[1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': R.others[key_][0]})
                    R.cutout_drawn.add(b_)
            if cut_:
                print(f'  {ref}: balls the bare array gives no via place: {len(cut_)}; ways out of the array drawn {len(R.cutout_drawn)}'
                      + (f'; no way {sorted(k_ for k_ in cut_ if k_ not in R.routes)}' if any(k_ not in R.routes for k_ in cut_) else ''), flush=True)
        for k, from_, line_, out_, k_, L_ in under_:
            # (drawn as near its outer row as that part's own lanes are, where the vias beside it let it)
            line_ = FL.drawn_in(line_, out_, k_, [(v_.x, v_.y) for v_ in Bp.vias if v_.net_id != nid[k]] + [(v_['x'], v_['y']) for v_ in vias_ if v_['net_id'] != nid[k]],
                                via_s / 2 + clr + trk / 2)
            for q0_, q1_ in zip([from_] + line_, line_):
                if math.hypot(q0_[0] - q1_[0], q0_[1] - q1_[1]) > 1e-6:
                    tracks.append({'start': q0_, 'end': q1_, 'width': trk, 'layer': L_, 'net_id': nid[k]})
            ends[k][1] = (line_[-1], L_, vec_frame(k[0], tuple(int(v_) for v_ in out_)))
        for k, b_ in berth.items():
            for p_, q_, L_ in b_['tracks']:
                tracks.append({'start': tuple(p_), 'end': tuple(q_), 'width': trk, 'layer': L_, 'net_id': nid[k]})
            if b_['via'] is not None:
                vias_.append({'x': b_['via'][0], 'y': b_['via'][1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid[k]})
            ends.setdefault(k, [None, None])[1] = (b_['exit'], b_['layer'], FAR[b_['move'].direction])
        legs_closed(Bp, rules, tracks, vias_, legs_, mate2, nid2, ends)
        for k, to_ in over_:
            a_, b_ = ends[k]
            tracks.append({'start': tuple(a_[0]), 'end': tuple(b_[0] if b_ is not None else to_), 'width': trk, 'layer': a_[1], 'net_id': nid2[k]})
        out_g = {'buses': {}, 'arrays': {}, 'status': 'the lattice\'s ends'}
        for bus, cap in caps.items():
            st = cap['st']
            plan = {'ends': {}, 'tooth_layer': {}, 'dest_layer': {}, 'tooth_dir': {}, 'stub_dir': {}, 'chi': int(st['chi']),
                    'end_layers': {}, 'nets': [], 'front': {},
                    # (the lanes whose layers are what keeps them off another bus's stay on them: the bus's own solve knows nothing of the other)
                    'held_layers': [nm for nm in st['launch'] if nm in getattr(arrays[sref], 'kept_apart', ())]}
            for nm in st['launch']:
                e = ends.get((bus, nm))
                if not e or e[0] is None or e[1] is None:
                    continue
                plan['nets'].append(nm)
                plan['ends'][nm] = [list(to_frame(bus, e[0][0])), list(to_frame(bus, e[1][0]))]
                plan['tooth_layer'][nm], plan['dest_layer'][nm] = e[0][1], e[1][1]
                plan['tooth_dir'][nm], plan['stub_dir'][nm] = [int(round(v)) for v in e[0][2]], [int(round(v)) for v in e[1][2]]
                plan['end_layers'][nm] = [None, None]
                for e_ in (0, 1):
                    # (each end's front, told to the bus's own solve: FL.told_front)
                    R_ = arrays.get(pads[(bus, nm)][e_].component_ref) if (e_ == 0 or arr_bus[bus]) else None
                    r_ = R_.routes.get(key_name((bus, nm))) if R_ is not None else None
                    if r_ is None:
                        continue
                    plan['end_layers'][nm][e_] = FL.told_front(FR, R_, fskip.get((bus, e_)), nid[(bus, nm)], r_['via'] is not None, r_['exit'][1], layers)
                    if (bus, nm) in ends_at and e_ == 1:
                        # (its way under that part is laid on this layer: the end is on no other, and stands at that part's front)
                        plan['end_layers'][nm][1] = [r_['exit'][0]]
            # (THE CUTS, as the group's model gives them to the bus's own frame, each read off the bus's own board: the shared
            # source's far face's -- its middle, by the one side every reader takes; the destination's -- a ball array's
            # middle, a row part's the one its own capture's run chose; and to a destination of SEVERAL PARTS each lane's
            # WAY IN: the place on the group's walk nearest its berth)
            # (...on the real parts: the frame of the lanes that follow is built on them)
            real_ = st.get('real', st)
            fpcb = real_['pcb']
            sb_ = wf.box_of(fpcb, sref)
            plan['src_cut'] = scut[bus]
            dests_ = list(real_.get('dests') or [real_['dref']])
            if arr_bus[bus] and bus not in several and st['dref'] not in row_lat:
                db_ = wf.box_of(fpcb, st['dref'])
                plan['dest_cut'] = float((db_[1] + db_[3]) / 2 + we.SRC_TIE)
            else:
                c_ = (cap.get('last') or {}).get('cut')
                if c_ is not None:
                    plan['dest_cut'] = [c_[0]] + [float(v) for v in c_[1:]] if isinstance(c_, (list, tuple)) else float(c_)
                if len(dests_) > 1 or wf.group_of_one(fpcb, dests_, sref):
                    G_ = wf.Group(fpcb, dests_, ((sb_[0] + sb_[2]) / 2, (sb_[1] + sb_[3]) / 2))
                    if 'dest_cut' not in plan and row_lat.intersection(dests_of[bus]):
                        # (...AND WHERE THE WALK IS CUT, the middle of its stretch turned from the source: the lanes' order
                        # was counted there (lattice_ends.RoundWays). Not told, the frame took a cut of its own by the
                        # room round the parts, past a lane that comes in by the other end -- that lane then went round
                        # across every other, and a field with no crossing had no plan)
                        plan['dest_cut'] = ['P'] + [float(v) for v in G_.pt(FL.RoundWays.middle(G_))]

                    def way_in(nm):
                        # (A BERTH ON THE SIDE TURNED FROM THE SOURCE -- a far row's pad, its via beyond the row -- IS COME AT UNDER ITS OWN PART, straight back along its stub to the
                        # front, where a layer is open along that line: the place on the walk nearest the berth is behind the part, and told that, its lane ran round the part's end
                        # across every lane between)
                        p_, b_ = tuple(plan['ends'][nm][1]), berth.get((bus, nm))
                        if arr_bus[bus] and bus not in several:
                            return G_.s(p_)         # (a row part's own lattice: its ends stand on the edge it leaves by)
                        o_ = G_.options(p_, tuple(plan['stub_dir'][nm]), PT.part_of(pads[(bus, nm)][1]), plan['dest_layer'][nm], bool(b_ and b_['via']))
                        if arr_bus[bus]:
                            # (one of several parts' lattices: the way from its edge into the open -- under what stands in
                            # front of it where a layer is open there, else the shortest)
                            return next((w_ for w_ in o_ if w_[0] == 'straight'), o_[0])[1]
                        return next((w_[1] for w_ in o_ if w_[0] == 'under'), None) or G_.s(p_)
                    plan['dest_entry'] = {nm: list(G_.pt(G_.s(tuple(plan['ends'][nm][1])) if (bus, nm) in ends_at else way_in(nm))) for nm in plan['nets']}
                    # (an end at a row it goes on under: at the part of it nearest)
                    near_ = lambda nm, ref: min(PT.parts([ref], part_rows), key=lambda r_: min(math.dist(plan['ends'][nm][1], (p_.global_x, p_.global_y))       # noqa: E731
                                                                                              for p_ in fpcb.footprints[r_].pads))
                    plan['ends_at'] = {nm: near_(nm, ends_at[(bus, nm)]) for nm in plan['nets'] if (bus, nm) in ends_at}
            # (the bus's own frame, which two of the source's pads place)
            fr = {p.pad_number: list(to_frame(bus, (p.global_x, p.global_y))) for p in frame_pads(Bp.footprints[sref])}
            # (the bus's crossings and its lanes with ends on two layers, as these ends count them: the group's
            # model's own keys, read where the bus's ends are laid for its lanes and by tell_crossings)
            out_g['buses'][bus] = {'plan': plan, 'src': sref, 'frame': fr, 'state': {}, 'crossings': int(x_bus[bus]),
                                   'changes': sum(1 for nm in plan['nets']
                                                  if plan['tooth_layer'][nm] != plan['dest_layer'][nm])}
            nl = [nm for nm in st['launch'] if nm not in plan['ends']]
            if nl:
                # (the bus's nets the field gives no end at these sizes, named: solve's to answer -- a rung below, or
                # handed on to the router)
                out_g['buses'][bus]['without'] = nl
            print(f'  {bus}: {len(plan["nets"])} of {len(st["launch"])} nets with both ends' + (f'; WITHOUT: {nl[:10]}' if nl else '')
                  + f'; teeth by layer {dict(collections.Counter(plan["tooth_layer"].values()))}, berths {dict(collections.Counter(plan["dest_layer"].values()))}, '
                  f'ends on two layers {sum(1 for nm in plan["nets"] if plan["tooth_layer"][nm] != plan["dest_layer"][nm])}'
                  + (f'; held to their layers, a lane of another bus there {len(plan["held_layers"])}' if plan['held_layers'] else ''))
            if any(v_ for d_ in NEAR_AT.get(bus, {}).values() for v_ in d_.values()):
                # (a short gap's ends nearer their arrays: the stretches, and the ends drawn in on each)
                dn_ = collections.Counter((pads[k][e_].component_ref, round(v_, 3)) for (k, e_), v_ in nearer.items()
                                          if k[0] == bus)
                print(f'  {bus}: its gap is short -- ends nearer their outer row on '
                      + '; '.join(f'{r_}\'s {v_[0]} face {v_[1]:.2f}..{v_[2]:.2f} by {v_[3]} point(s)'
                                  for d_ in NEAR_AT[bus].values() for r_, v_ in d_.items() if v_)
                      + f': drawn in {dict(sorted(dn_.items()))}')
        from kicad_writer import add_tracks_and_vias_to_pcb
        from copy_board import copy_board
        import shutil
        bare2, fld = os.path.join(out, 'bare.kicad_pcb'), os.path.join(out, 'shared_field.kicad_pcb')
        copy_board(board, bare2)
        lost_ = FL.read_back(list(arrays.values()), tracks, vias_) if FL.SUPPLY_DRAWN else []
        # (EACH TRACK AT THE WIDTH THE BOARD'S RULES BIND ITS NET TO on its layer -- a supply ball's stub, a strap,
        # another net's way out, drawn wider than the escapes' track where its own net's rule asks it:
        # route_bus.rule_widths)
        import route_bus as rb_w
        tracks = rb_w.rule_widths(Bp, tracks)
        # (A VIA THE BOARD ALREADY CARRIES at a site serves its net there: none is laid on it again -- a bus laid again on
        # a board that keeps the group's other buses found every other ball's via standing, and laid each a second time)
        n_was = len(vias_)
        vias_ = [v_ for v_ in vias_ if not any(n_ == v_['net_id'] and math.hypot(x_ - v_['x'], y_ - v_['y']) < 1e-3
                                               for x_, y_, n_ in board_vias)]
        if len(vias_) < n_was:
            print(f'  vias the board already carries at their sites, not laid again: {n_was - len(vias_)}')
        add_tracks_and_vias_to_pcb(bare2, fld, tracks, vias_, [], net_id_to_name={i: n.name for i, n in Bp.nets.items()})
        # (against the vias the board carries: one laid on the site of a tie's stand-in is this step's, not the board's)
        as_it_came = copy.copy(Bp)
        as_it_came.vias = carried
        FL.declare_under_solder(fld, as_it_came)
        said_t = []
        n_tie = len(ge.lay_ties(fld, ties_of, said_t))
        if n_tie or said_t:
            print(f'  ties under the destinations\' balls: {n_tie} via(s) laid' + (' -- ' + '; '.join(said_t[:6]) if said_t else ''))
        if os.path.isfile(bare2[:-10] + '.kicad_pro') and not os.path.isfile(fld[:-10] + '.kicad_pro'):
            shutil.copyfile(bare2[:-10] + '.kicad_pro', fld[:-10] + '.kicad_pro')
        # (THE PROJECT'S MINIMUMS FOLLOW WHAT WAS DRAWN, lower only -- a via laid in a pad on a finer rung of the fab ladder is
        # graded at its own size, as a route step's writeback does for one it lays: field_ties.floors_to_drawn)
        import field_ties as ft_
        low_ = ft_.floors_to_drawn(fld, tracks, vias_)
        if low_:
            print(f'  the project\'s minimums lowered to what was drawn: {low_[0]} -> {low_[1]}')
        bus_names = sorted({cap['st']['byname'][n_][1].name for cap in caps.values() for n_ in cap['st']['launch']
                            if n_ in cap['st']['byname']})
        # (THE GROUP'S ROW PARTS -- its buses' destinations that are no array -- and WHAT EACH ONE'S SUPPLY PINS KEEP, as
        # the field leaves it: route_bus.kept_ways, told to the lanes where every stage reads the bench
        # (joint_lanes.kept). The ends keep the place in such a pin (choose_berths' kept_); the lanes keep every layer's
        # copper off that place, as the ends do, and their vias and their tracks on the pin's layer off its way into the
        # strip behind it)
        import contextlib
        import io
        import route_bus as rb_
        out_g['rows'] = sorted({r_ for cap in caps.values() for r_ in (cap['st'].get('dests') or [cap['st']['dref']])}
                               - set(arrays))
        with contextlib.redirect_stdout(io.StringIO()):
            fpcb_ = parse_kicad_pcb(fld)
        out_g['kept'] = rb_.kept_ways(fpcb_, out_g['rows'], set(bus_names), via_s, clr)
        if out_g['kept']:
            n_k = collections.Counter(k_['kind'] for k_ in out_g['kept'])
            print(f'  what the row parts\' supply pins keep, told to the lanes: {n_k["place"]} place(s) in a pin, '
                  f'{n_k["way"]} way(s) into the strip')
        with open(os.path.join(out, 'group.json'), 'w') as fh_w_:
            json.dump(out_g, fh_w_, indent=1)
        print(f'  drawn: {len(tracks)} tracks, {len(vias_)} vias -> {fld}; plans -> {out}/group.json  [{time.time() - t0:.1f} s in all]')
        rc = 0 if all(len(gb_['plan']['nets']) == len(caps[b_]['st']['launch']) for b_, gb_ in out_g['buses'].items()) else 1
        return rc, bus_names, out_g, lost_

    def replan(steps):
        """THE SUPPLY'S PLAN WITH A FEW VIAS MOVED (lattice_ends.serve's `again`), on the lanes as laid: `steps`
        [(the points [(x, y)] of vias of the plan as it then stands, {array: the places {(ball, place)} not to take})]
        in turn, each giving the balls those vias served other places, on no site a step before it cleared --
        ({array: its plan}, {array: the sites cleared}, {array: {ball: (how, its place)}} the last step's, the same
        said), as lay() takes the first two; None where a point holds no via of the plan, or a ball so moved is left
        with no copper"""
        plan, bar, how, said_ = {}, collections.defaultdict(set), {}, []
        for ref, R in arrays.items():
            FL.restore(R, as_laid[ref])
            plan[ref] = FL.serve(R)
        for spots, no in steps:
            at = {}
            for ref, R in arrays.items():
                for s_ in plan[ref][0]:
                    q_ = R.xy(s_)
                    at[(round(q_[0], 3), round(q_[1], 3))] = (ref, s_)
            hit = [at.get((round(x_, 3), round(y_, 3))) for x_, y_ in spots]
            if None in hit:
                return None
            how, said_ = {}, []
            for ref in sorted({r_ for r_, _s in hit}):
                R = arrays[ref]
                bar[ref] |= {s_ for r_, s_ in hit if r_ == ref}
                got_ = FL.serve(R, again=(plan[ref], bar[ref], (no or {}).get(ref, ())))
                if got_ is None:
                    return None
                plan[ref], how[ref] = got_
                num = {R.ball[p_.pad_number]: p_ for p_ in R.pads}
                for b_, (way_, pl_) in sorted(how[ref].items()):
                    q_ = R.xy(pl_) if pl_ is not None else None
                    said_.append(f'{ref}.{num[b_].pad_number} ({num[b_].net_name}) to {way_}'
                                 + (f', ({q_[0]:.2f}, {q_[1]:.2f})' if q_ else ''))
        return {ref: plan[ref] for ref in bar}, dict(bar), how, said_
    rc, bus_names, plans_, lost_0 = lay()
    local_[0] = None
    B0.vias = Bp.vias           # (with the ties' stand-ins)
    return rc, B0, PT.parts(list(arrays), part_rows), bus_names, s_best, list(w_), fin_, (lay, replan, plans_, lost_0)


if __name__ == '__main__' and sys.argv[1:2] == ['--measure']:
    # (a process of starts, _measure_starts: CAP_DIR BOARD RESULT.json BAN.json PASSES START,START.. -- under the
    # group's settings as the step's group_ends sets them before its ends, the starts named searched, their worths
    # written, and beside them the state of the best of them)
    cap_dir_, board_, res_, jb_, passes_, sts_ = sys.argv[2:8]
    import awx_settings
    import group_ends as ge_
    first_ = next(pickle.load(open(os.path.join(cap_dir_, f_), 'rb')) for f_ in sorted(os.listdir(cap_dir_)) if f_.endswith('.ends.pkl'))
    with awx_settings.given({k_: v_ for k_, v_ in first_['env'].items() if k_ not in ge_.OWN_KEYS}):
        import rules as rules_
        rules_.install_defaults()
        import whole_ends as we_
        import fanout_from_plan as fp_
        we_.OPP_SOFT = True
        we_.JOINT_X_LAYERS = True
        we_.FRONT_REACH = fp_.PAIR_EXIT_REACH = ge_.EXIT_REACH
        with open(jb_) as f_:
            d_ = json.load(f_)
        ban_ = {(x_, y_): n_ for x_, y_, n_ in d_['ban']}
        keep_ = {}
        import lane_ways as lw_
        lw_.KEPT[:] = os.path.join(os.path.dirname(res_), 'ways'), int(sts_.split(',')[0]) % STARTS_AT_ONCE, STARTS_AT_ONCE
        os.makedirs(lw_.KEPT[0], exist_ok=True)
        seen_ = _solve(cap_dir_, board_, os.path.dirname(res_), int(passes_), ban_,
                       starts=[int(s_) for s_ in sts_.split(',')], measure_only=True, keep=keep_, far=set(d_['far']))
    with open(res_[:-len('.json')] + '.pkl', 'wb') as f_:
        pickle.dump(keep_, f_)
    with open(res_, 'w') as f_:
        json.dump({str(k_): v_ for k_, v_ in seen_.items()}, f_)
