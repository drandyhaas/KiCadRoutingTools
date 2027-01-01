"""lattice_group.py -- THE GROUP'S ENDS ON THE BALL LATTICE (the group's ends step: group_ends.py prepares
the board, then solve() here finds every end and lays the field).

Several buses leaving ONE source array, each to a ball array or to ROW parts (connectors, QFNs, a group of them),
whose pads' order is fixed. Every ball array is a lattice (lattice_ends.prepare).

A lane's place round an array is the arc along the array's edge; its TARGET there is where the straight line from the
array's middle to its other end -- that end's way out, its ball before it has one, or its pad -- crosses the edge. Every
part of the group is laid at once, by one negotiated search (one_sides.search_group): the source array with every bus's
lanes, each destination array and each row part, a lane's two ends priced together (one_search, one_buses, one_pairs).
Writes OUT/shared_field.kicad_pcb (the board and the ends' copper) and
OUT/group.json (each bus's plan in its own frame, with the frame and the cuts)."""
import collections
import contextlib
import copy
import gc
import io
import json
import math
import os
import pickle
import signal
import sys
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import board_rules  # noqa: E402
import bus_events  # noqa: E402
import eight_ways  # noqa: E402
import held  # noqa: E402
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import one_buses  # noqa: E402
import one_layer  # noqa: E402
import part_rows as PT  # noqa: E402
import rules as rules_  # noqa: E402
from lattice_ends import ORTH  # noqa: E402

ALIGN_MM = 0.2      # JUDGEMENT: a lane leaving away from its target round the array, a via's worth every 5 mm
CROSS, CHANGE = 1.0, 1.5     # (JUDGEMENT: a change of layer on the way, dearer than a via at an end)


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
            new = [[(L1, a, b, nid[x]) for (L1, p1), (L2, p2) in zip(pts, pts[1:]) if L1 == L2 for q in (eight_ways.drawn([p1, p2]),) for a, b in zip(q, q[1:]) if math.dist(a, b) > 1e-6]
                   for x, pts in zip((k, m), got)]
            if fits(new):
                break
            later += 1
            got = pair_legs.closed(P, N, pitch, later)
        if got is None:
            no.append(f'{name(k)} at {"the source" if e == 0 else "its part"}')
            continue
        tracks[:] = rest + [{'start': tuple(a), 'end': tuple(b), 'width': w, 'layer': L, 'net_id': n, 'leg': (x, e)} for x, ts in zip((k, m), new) for L, a, b, n in ts]
        for x, pts, was in zip((k, m), got, (P, N)):
            ends[x][e] = (tuple(pts[-1][1]), *ends[x][e][1:])
            tracks += followed(rest, nid[x], was, pts, w)
        did += 1
    if did or no:
        print(f'  legs of pairs drawn as near each other in the arrays as their class asks: {did} ends' + (f'; as the lattice has them, something stands between: {", ".join(no)}' if no else ''), flush=True)


def followed(rest, net, was, now, width):
    """[the tracks] that take each track of `net` among `rest` that ended on its leg as that `was` drawn, [(layer, (x, y))], on to where it stands `now`: a pad that hangs on it"""
    def nearest(q, pts, L):
        got = (math.inf, None)
        for (L1, a), (L2, b) in zip(pts, pts[1:]):
            if L1 == L2 == L:
                dx, dy = b[0] - a[0], b[1] - a[1]
                t = min(1.0, max(0.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / ((dx * dx + dy * dy) or 1.0)))
                p = (a[0] + t * dx, a[1] + t * dy)
                got = min(got, (math.dist(p, q), p))
        return got
    out = []
    for q, L in sorted({(tuple(t[e]), t['layer']) for t in rest if t['net_id'] == net for e in ('start', 'end')}):
        (d0, _p), (d1, p) = nearest(q, was, L), nearest(q, now, L)
        if d0 < 1e-6 < d1 < math.inf:
            out += eight_ways.tracks([q, p], width, L, net)
    return out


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


def place(net, *ends, layer=None):
    """where a piece of `net`'s copper stands: a via's one place, a track's two ends on its layer, whichever way round -- the same as drawn and as its file has it, to the nanometre
    (a point just half way between two places was one's as drawn and the other's as read back, and the piece nobody's)"""
    return net, layer, frozenset((round(round(float(x), 6), 4), round(round(float(y), 6), 4)) for x, y in ends)


def drawn_once(tracks, vias, nets):
    """(tracks, vias, {place: [the buses whose lanes stand there]}) THE COPPER OF A LINE'S TWO LANES (`nets`) at the ball they have in common, drawn by each: once, and whose it is.
    The buses' own steps are told (group_ends.whose): to each what another's lane alone stands on is a stranger's"""
    out, whose = ([], []), {}
    for its, to, at in ((tracks, out[0], lambda t: place(t['net_id'], t['start'], t['end'], layer=t['layer'])), (vias, out[1], lambda v: place(v['net_id'], (v['x'], v['y'])))):
        for t in its:
            bus = (t.get('lane') or (t.get('leg') or (None,))[0] or (None,))[0]
            if t['net_id'] in nets and bus is not None:
                had = whose.setdefault(at(t), [])
                had.append(bus)
                if len(had) > 1:
                    continue
            to.append(t)
    return (*out, whose)


def told_whose(field, whose, names):
    """{net: {uuid of a piece of it on the board `field`: [the buses whose lanes stand on it]}} of the places `whose` (drawn_once), `names` {net id: what the buses call it}. WHAT TWO
    LANES STAND ON IS LOCKED on the field: no bus's step moves the via the other's lane has there too (negotiated_buses.merge unlocks it)"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(field)
    at = [(s.uuid, place(s.net_id, (s.start_x, s.start_y), (s.end_x, s.end_y), layer=s.layer)) for s in pcb.segments] + [(v.uuid, place(v.net_id, (v.x, v.y))) for v in pcb.vias]
    told = collections.defaultdict(dict)
    for u, p in at:
        if p in whose:
            told[names[p[0]]][u] = sorted(set(whose[p]))
    import group_ends
    group_ends.lock(field, {u for its in told.values() for u, of in its.items() if len(of) > 1})
    return told


def held_off(field, pcb, tracks, vias, held, keep):
    """(tracks, vias, {net name: pieces gone}) THE DRAWN COPPER (`tracks`, `vias`, as it went to the board file `field`) LESS WHAT STANDS NEARER THAN A NET CLASS ASKS:
    `held` {net id: mm}, the nets whose class asks more than the field's one clearance (board_rules.hold_classes), by the check the step is graded by. Of two pieces of
    copper the one whose net asks more goes, of a piece beside a pad that piece: whole, from its pin on. The pin is left to the fan-out of its part and the route step,
    which hold each net at its class. Nothing of a net of `keep` goes (net ids: the lanes', a pair's, a poured net's, whose drops are the step's to lay). Where the
    check gives no verdict nothing goes: the grade of the lanes' board has the last word"""
    import subprocess
    import field_ties
    import whole_route as wr
    from coherent_nets import net_patterns
    said, clr = field[:-len('.kicad_pcb')] + '.classes.json', rules_.active().clearance
    if os.path.exists(said):
        os.remove(said)             # (a round before this one's)
    subprocess.run([sys.executable, os.path.join(HERE, '..', 'py_router', 'check_drc.py'), field, *wr.DRC_TOL, '--max-print', '0', '--json', said,
                    '--nets', *net_patterns([pcb.nets[i].name for i in sorted(held)])], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        with open(said, encoding='utf-8') as fh:
            rows = [r for r in json.load(fh).get('items') or () if not r.get('accepted') and (r.get('required_mm') or 0.0) > clr + 1e-6]
    except (OSError, ValueError):
        print('  whether the field keeps the net classes was not told: check_drc gave nothing to read', flush=True)
        return tracks, vias, {}
    at = lambda *qs: frozenset((round(x, 3), round(y, 3)) for x, y in qs)       # noqa: E731
    by = collections.defaultdict(list)          # {(net, its ends): [(a track or a via, its piece)]}
    for piece in field_ties.pieces_of(tracks, vias):
        for o in piece if piece[0]['net_id'] not in keep else ():
            by[pcb.nets[o['net_id']].name, at((o['x'], o['y'])) if 'x' in o else at(o['start'], o['end'])].append((o, piece))
    gone, told = set(), collections.Counter()
    for r in rows:
        locs = [at(*zip(v[::2], v[1::2])) for v in (r.get(k) or () for k in ('seg_loc', 'via_loc', 'loc1', 'loc2'))]
        its = [t for n in (r.get('net1'), r.get('net2')) for q in locs for t in by.get((n, q), ())]
        if not its or any(id(o) in gone for o, _p in its):
            continue
        o, piece = max(its, key=lambda t: (held.get(t[0]['net_id'], 0.0), t[0]['net_id']))
        gone.update(id(x) for x in piece)
        told[pcb.nets[o['net_id']].name] += 1
    return [t for t in tracks if id(t) not in gone], [v for v in vias if id(v) not in gone], dict(told)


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


def is_row(fp):
    """whether part `fp` has its pins in rows, or a run of them (on the board as the search has it: rows_shown)"""
    import escape_moves as em
    return em._row_pads(fp) is not None or hasattr(fp, 'row_geometry')


def on_lattice(fp):
    """whether part `fp`'s pads are read as a lattice of its own: a ball array's -- balls in two rows and two columns at least -- or pins in rows round
    it (lattice_array.pin_rows). (On the board as the search has it: a row of small parts one part, a card edge's two faces two -- rows_shown)"""
    if is_row(fp):
        return RE.pin_rows(fp) is not None
    return min(len({round(getattr(p, k), 2) for p in fp.pads if p.pad_type != 'np_thru_hole'}) for k in ('global_x', 'global_y')) > 1


def takes(pcb, ref, pads):
    """whether the search takes part `ref` of `pcb` as the end of a bus whose lanes come to its `pads`: that part, or the face of it they stand on, is a lattice"""
    two = PT.faces_of(pcb, {ref: list(pads)})
    return on_lattice((PT.split(pcb, two) if two else pcb).footprints[ref])


def solve(cap_dir, board, out, below=False, own=(), copies=False, after=None):
    """the group's ends on the lattice: CAP_DIR's captures (DEST.ends.pkl, each bus as its own run read it),
    BOARD the board the group's step prepared; written to
    OUT/shared_field.kicad_pcb and OUT/group.json. Returns 0, or group_ends.NO_ROOM (handed_on). `own` ['REF.PAD']: balls and pins of the parts that a lay before this one let
    out on their own layer and shut in with its lanes (route_bus._lay_taught): once no other lesson is left, that is on the field that lay had, each gets a via of its own and the
    search goes on from there: so the field stays the one the lanes are known to go through, but for them. (Given from the start it was another field, dearer pours cut in it.)
    `copies` (may_fork): the starts searched by copies of this process, the board read once for them all (Forks), and not each by a process of its own; they end alike.
    `after`: the directory of a lay before this one of the same buses on the same board at the same sizes: nothing is searched, the best of its starts that it did not lay is laid (starts_left).

    A LANE THE FIELD GIVES NO END AT THESE SIZES -- a bus net with no end at one of its arrays, named in group.json
    (a bus's 'without') -- is the group's escalation's to answer where it has a rung below these sizes (`below`: the
    step's --rungs-below): NO_ROOM, nothing routed at them, the next rung laid from the start -- a finer via leaves a
    track room between two vias where this one did not. Where no rung is below, the field stands as laid, every lane
    with ends on it and the bus's nets with none HANDED ON, named: each bus's process refuses them (no ends in
    group.json), its grade has them open, and the step's router routes them on the board the group hands on
    (route_bus.bus_leftovers), the chain after it. Never nothing routed for want of a lane's end.

    THE PADS THE FIELD WALLS IN (group_ends.field_walls, the step's own cage test: a decoupling capacitor's pad beneath
    an array, a test point's, caged by the field's copper): each one's lesson is -- the sites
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

    A BALL OF AN ARRAY THE FIELD RINGS IN (field_walls' ball pass): once no pad's lesson is left to lay the field again for, its sites are left to
    no other net and the search goes on. AN ISLAND THE FIELD CUTS (group_ends.island_cuts), with a lesson or without, is no walled pad: each piece cut
    off is a join left to the later steps, at the price of any it leaves them (OPEN_JOIN), and worth a try: the field goes on for its lesson in as many placings as it has lanes,
    or stays as it was. Left alone, one such piece of a radio's ground, 13 of 796 parties from whole, shipped a capacitor open; laid for to the end, two of them took a group of
    seven buses 1300 s, past its hour, and were cut all the same.
    Counted as a walled pad where a lesson was left and as nothing where none was, it had a field of 124 vias and 8 crossings laid for one of 108 and none.
    BUT AN ISLAND WITH LOADS on such a piece (capacitors, a feed: island_cuts' `loads`) counts as a pad walled in, as the step's grade counts them once the lanes stand
    across their ways: a round is judged by it, and the field is laid again for its lesson"""
    import contextlib
    import io
    import group_ends as ge
    ban, far, rc, chosen, own, since = {}, set(), 1, None, set(own), 0
    prev = None         # (the last round taken: its state, worth, walled pads, and what it was laid with)
    rounds = []         # (every round laid)
    full, n_full = True, 0      # (this round searched from every start; how often after the first)
    was = None                  # ({start: its worth}, as the last search from every start found them)
    fld = os.path.join(out, 'shared_field.kicad_pcb')

    def walls(Bp_, refs_, bus_):
        """(field_walls of the field as written, {a ringed ball's or a cut island's key: its lessons in turn}, {a cut island's: how many pieces more}, {...: its loads cut off})"""
        more_, apart_, loads_ = {}, {}, {}
        with contextlib.redirect_stdout(io.StringIO()):
            got_ = ge.field_walls(Bp_, board, fld, sorted(refs_), bus_, every=more_, apart=apart_, loads=loads_)
        return got_, more_, apart_, loads_

    def bad_of(c_):
        # (WHAT A ROUND LEAVES THAT MUST NOT BE, first of all a bus net with no end: the step's exit is decided on that
        # alone -- handed_on: a rung below, or the net handed on --, so a round that gives every bus net its ends is
        # worth more than any round that leaves one without, whatever else either leaves; then the rest that must not
        # be, a lane with no way out, a pair apart)
        return (bool(c_['rc']), c_['w'][0])

    def key_of(c_):
        return bad_of(c_) + (len(c_['walled']) + len(c_['lost']) + len(c_['loads']), c_['w'][1] + OPEN_JOIN * sum(c_['apart'].values())) + tuple(c_['w'][2:])

    def said_bad(c_):
        return f'{c_["w"][0]}' + (', a bus net with no end' if c_['rc'] else '')
    last, brief = WALL_ROUNDS + bool(own), False

    def on(new, pads_, rnd, brief_=False):
        """the round after `rnd` made ready for its lessons, or for the balls a lay before shut in; False: nothing left to lay the field again for"""
        nonlocal own, since, ban, far, chosen, prev, brief
        if own and (not (new or pads_) or rnd == last - 1):
            # (THE BALLS THE LANES SHUT IN: a round of their own, on the field worth the most so far, which is the one that lay had)
            prev = min(rounds, key=lambda c_: (key_of(c_), c_['rnd']))
            new, pads_, own, since, ban, far, chosen, brief_ = {}, own, set(), len(rounds), dict(prev['ban']), set(prev['far']), prev['start'], False
            print(f'  the balls the lanes of the lay before shut in ({", ".join(sorted(pads_))}): a via of their own each, on the field of round {prev["rnd"]}', flush=True)
        if not (new or pads_) or rnd == last:
            return False
        brief = brief_
        ban.update(new)
        far |= pads_
        print(f'  ...the field laid again where it walls them with {sum(len(k_) == 2 for k_ in new)} more site(s) left to those pads\' own nets'
              + (f', {sum(len(k_) == 4 for k_ in new)} way(s) kept for their pours' if any(len(k_) == 4 for k_ in new) else '')
              + (f' and {len(pads_)} pad(s)\' own via places kept' if pads_ else '') + (', in as many placings as it has lanes or not at all' if brief else '')
              + f' (round {rnd + 2})', flush=True)
        return True
    for rnd in range(last + 1):
        seen, laid = None, None
        if after and full and not n_full:
            seen = starts_left(after)
            chosen = best_of(seen)
            laid = kept_state(after, chosen)
            print(f'  START {chosen} ({START_NAMES[chosen]}), the best of those that the lay before this one searched and did not lay: {WORTH_SAYS} '
                  f'{tuple(seen[chosen][:3])}', flush=True)
        search = full and seen is None and STARTS > 1 and STARTS_AT_ONCE > 1
        forks = Forks(out, was) if copies and search else None
        if forks is None and search:
            # (THE STARTS, SIDE BY SIDE: each searched in a process of its own; each process keeps the state of its
            # best, and the best of them all is laid here FROM THAT STATE -- put on the arrays as this process prepares
            # them and measured again, nothing searched twice)
            t_ = time.time()
            seen, kept = _measure_starts(cap_dir, board, out, ban, far, was)
            for s_ in sorted(seen):
                print(f'  START {s_} ({START_NAMES[s_]}): {WORTH_SAYS} {tuple(seen[s_][:3])}', flush=True)
            chosen = best_of(seen)
            laid = kept.get(chosen)
            print(f'  the best of {len(seen)} starts, searched {min(STARTS_AT_ONCE, len(seen))} at once: {chosen} '
                  f'({START_NAMES[chosen]})  [{time.time() - t_:.1f} s]', flush=True)
        # (a round laid again where it walls takes the start the round before chose, from the field it laid)
        laid_ = _solve(cap_dir, board, out, ban, starts=[0] if forks is not None else None if (full and seen is None) else [chosen], laid=laid, far=far, prev=None if full else prev['fin'], forks=forks, brief=brief)
        if laid_ is None:
            print('  ...they are not settled in so many: the field stands as it was, the pieces cut left to the later steps to join', flush=True)
            ban = dict(prev['ban'])
            if not on({}, set(), rnd):
                break
            continue
        rc, Bp, refs, bus_names, s_got, w_got, fin, lost = laid_
        seen = forks.seen if forks is not None else seen
        chosen = forks.chosen if forks is not None else chosen
        was = seen if search else was
        if seen is not None and list(w_got) != list(seen[chosen]):
            # (the state put on this process's arrays is not worth what its own process measured: the two prepared
            # them differently -- said, and the start searched here as it would have been)
            print(f'  START {chosen} HERE IS NOT AS ITS OWN PROCESS FOUND IT: {tuple(w_got[:3])} against '
                  f'{tuple(seen[chosen][:3])} -- searched again here', flush=True)
            rc, Bp, refs, bus_names, s_got, w_got, fin, lost = _solve(cap_dir, board, out, ban, starts=[chosen], far=far)
        chosen = s_got
        t0 = time.time()
        bus_events.doing('which pads the ends wall in')
        got, more, apart, loads = walls(Bp, refs, bus_names)
        # (A BALL THE FIELD RINGS IN, AN ISLAND IT CUTS, each with a lesson: answered once no pad's
        # lesson is left -- none of the pads a round is judged by, and no pad's lesson)
        ring = [(k_, n_, more[k_]) for k_, n_, kind_, _w in got if kind_ == 'sites' and k_ in more]
        # (...of the islands those that leave a LOAD on another piece than their balls: once the lanes are laid across its ways to them the step's grade counts it as a pad
        # walled in, and sends the group a rung finer for it. Pieces with nothing but balls on them are joins the later steps make: they get a try, `alone`)
        alone = all(k_ in apart and k_ not in loads for k_, _n, _l in ring)
        cur = {'fin': fin, 'w': list(w_got), 'far': set(far), 'ban': dict(ban), 'start': chosen, 'rnd': rnd + 1,
               'rc': rc, 'Bp': Bp, 'refs': refs, 'bus': bus_names, 'got': got,
               'walled': {k_ for k_, _n, kind_, _w in got if k_ not in more and kind_ != 'island'},
               # (the balls the field as drawn leaves no copper of their own -- read back off it, FL.read_back: weighed
               # with the pads it walls in, and named at the end)
               'lost': {f'{r_}.{n_}' for r_, n_ in lost},
               'apart': apart, 'loads': loads}
        rounds.append(cur)
        if not full and bad_of(cur) > bad_of(prev):
            # (THE ROUND LEFT MORE THAT MUST NOT BE -- a bus net with no end, a lane with no way out, a pair apart --
            # than the field it was laid from: not taken. Searched again from every start with every place kept so far,
            # while that is allowed)
            again_ = n_full < FULL_AGAIN and rnd < last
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
            if kind_ in ('ball', 'island'):
                # (a ball of an array no moving of the vias round it frees, a supply island none joins: no place of another
                # part's pad to keep)
                said.append(f'{key_} ({net_}): NO WAY KEPT -- {what_}')
                continue
            if kind_ == 'runs':
                # (a ball's drop the runs shut off its pour: a way for the pour kept on its layer, RE.leave_ways)
                L_, pts_, near_ = what_
                fresh = {(a_, b_, L_, near_): by_name.get(net_, 0) for a_, b_ in zip(pts_, pts_[1:]) if (a_, b_, L_, near_) not in ban}
                said.append(f'{key_} ({net_}): its drop shut off its pour by the runs beside it -- a way for the pour on {L_} ' + ' to '.join(f'({x_:.2f}, {y_:.2f})' for x_, y_ in pts_)
                            + (' kept' if fresh else ' kept already, walled all the same'))
                new.update(fresh)
                continue
            if kind_ != 'sites':
                # (no other net's vias to move: the pad keeps a place for a via of its own -- beneath an array a
                # site of its net's, FL.prepare)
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
                 if ring else '')
              + (f'; loads off their balls: {", ".join(f"{k_} ({len(v_)}: {v_[0]})" for k_, v_ in sorted(loads.items()))}' if loads else '') + f'  [{time.time() - t0:.1f} s]', flush=True)
        prev, full, brief_ = cur, False, False
        if not (new or pads_) and ring and min(rounds, key=lambda c_: (key_of(c_), c_['rnd'])) is cur:
            # (no pad's lesson left to lay the field again for, and no round before it worth more: the balls it rings in, by the search whole -- the
            # drops of its balls go on from there, and a via moved under them stood on another's way on --, and the places go back to the pour in
            # the same queue, from the field as it stands)
            brief_, left_ = alone, [k_ for k_, *_r in ring]
            for key_, net_, kind_, what_ in cur['got']:
                if key_ in left_ and kind_ == 'sites':
                    new.update({(round(x_, 3), round(y_, 3)): by_name.get(net_, 0) for x_, y_ in what_
                                if (round(x_, 3), round(y_, 3)) not in ban})
        if not on(new, pads_, rnd, brief_):
            break
    rounds = rounds[since:] or rounds           # (a field without the lay's lesson is the one it had)
    best = min(rounds, key=lambda c_: (key_of(c_), c_['rnd']))
    if best is not cur:
        # (the field worth the most is a round's before the last: laid again as it stood)
        print(f'  the field worth the most is round {best["rnd"]}\'s ({said_bad(best)} that must not be'
              + ('' if best['rc'] else ', every bus net with its ends')
              + f', {len(best["walled"])} pad(s) walled in: {", ".join(sorted(best["walled"])) or "none"}'
              + (f', cut: {", ".join(sorted(best["apart"]))}' if best['apart'] else '') + ') -- laid as it stood', flush=True)
        rc = _solve(cap_dir, board, out, best['ban'], starts=[best['start']], laid=best['fin'], far=best['far'])[0]
    os.makedirs(os.path.join(out, 'starts'), exist_ok=True)
    its_ = {c_['start'] for c_ in rounds}
    with open(os.path.join(out, 'starts', 'laid.json'), 'w', encoding='utf-8') as f:
        json.dump(sorted(its_), f)
    if after:                                   # (and of the search they were taken from: starts_left)
        with open(os.path.join(after, 'starts', 'laid.json'), encoding='utf-8') as f:
            its_ |= set(json.load(f))
        with open(os.path.join(after, 'starts', 'laid.json'), 'w', encoding='utf-8') as f:
            json.dump(sorted(its_), f)
    if best['walled'] and best is cur:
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


def may_fork(one_thread):
    """whether a process may go on as several copies of itself (Forks): not on Windows; and on a Mac only where its libraries have one thread each (`one_thread`; negotiated_buses
    starts group_ends.py so) -- Accelerate's threads do not live on in a copy, and the first product of two matrices there ends it"""
    return hasattr(os, 'fork') and (sys.platform != 'darwin' or one_thread)


#: What the first three figures of a start's worth are (one_sides.worth), on the console
WORTH_SAYS = '(what must not be, what it will cost in vias, pairs out of order on one layer)'


def best_of(seen):
    """the start worth the most of those searched, `seen` {start: its worth}"""
    return min(seen, key=lambda s_: (tuple(seen[s_]), s_))


def starts_left(group):
    """{start: its worth} of the starts that the lay of the group's ends in the directory `group` searched and did not lay, those out that leave more that must not be than one it laid: each as its
    own process or copy wrote it there (_measure_starts, Forks.done), and which were laid (solve). None where it says of none"""
    def read(name):
        try:
            with open(os.path.join(group, 'starts', name), encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}
    seen = {i: w[str(i)] for i in range(STARTS) for w in [read(f'{i}.json')] if str(i) in w}
    laid = [i for i in read('laid.json') if i in seen]
    return {i: w for i, w in seen.items() if laid and i not in laid and w[0] <= max(seen[k][0] for k in laid)}


def kept_state(group, start):
    """the state of a start as its own process or copy left it in the directory `group` of the group's ends"""
    with open(os.path.join(group, 'starts', f'{start}.pkl'), 'rb') as f:
        got = pickle.load(f)
    return got['state'] if isinstance(got, dict) else got[1]


def batches(seen, again, was=None):
    """[([start], told)] THE STARTS SEARCHED SIDE BY SIDE, a lot at a time once the one before has ended; what came of those is read in `seen` {start: worth}. The first STARTS_AT_ONCE.
    THE STARTS BEYOND THEM ONLY WHERE NONE OF THOSE LAID EVERYTHING: they take as long again as those took, and over 103 runs of all five the fifth was the best by itself in 14, by half a
    via a run. SEARCHED AGAIN, with some places more kept, those that were worth the most the time before, `was` {start: worth}, are the first, and the ones beyond them are left where one
    of these leaves no more that must not be than any did then. And THE BEST ONE ONCE MORE, `told`, where on its field two lanes of two buses cross and neither has room for a dive (`again`: Search.no_room): with that known from its first
    round on (one_buses.Buses.dives_told); then the next, if that is the best now and has such a crossing too"""
    order = sorted(range(STARTS), key=lambda s_: (s_ not in was, tuple(was.get(s_, ())), s_)) if was else list(range(STARTS))
    enough = min(w_[0] for w_ in was.values()) if was else 0
    for at in range(0, STARTS, STARTS_AT_ONCE):
        if any(w_[0] <= enough for w_ in seen.values()):
            break
        yield order[at:at + STARTS_AT_ONCE], False
    done = set()
    while seen and best_of(seen) in again - done:
        done.add(best_of(seen))
        yield [best_of(seen)], True


class Forks:
    """THE STARTS SEARCHED FROM ONE READING OF THE BOARD, STARTS_AT_ONCE side by side: the board read, this process goes on as so many copies of itself (go), each with a start of its
    own; each one's console in OUT/starts/<start>.log, its worth and its state, as _measure_starts' processes leave them, beside it. The process itself waits, and has the best one's
    state (`best`) put on the arrays it has read. Four processes that each read the board held four boards, and a fifth reading put the best one's state on.
    A START THAT ENDS BY AN ERROR is said (start_lost), and the others go on: each has whole ends of its own"""

    def __init__(self, out, was=None):
        self.wd, self.mine, self.seen, self.best, self.chosen, self.was = os.path.join(out, 'starts'), None, {}, None, None, was
        os.makedirs(self.wd, exist_ok=True)

    def share(self, work):
        """`work` done here and by three copies of this process at once (at_once), each beginning at another part of what lane_ways.pieces keeps"""
        import lane_ways
        folder, others, many = os.path.join(self.wd, 'ways'), [], self.at_once(STARTS_AT_ONCE)
        os.makedirs(folder, exist_ok=True)
        lane_ways.KEPT[:] = folder, 0, many
        _still()
        for i in range(1, many):
            pid = os.fork()
            if not pid:
                bus_events.hush()
                try:
                    os.dup2(os.open(os.devnull, os.O_WRONLY), 1)
                    lane_ways.KEPT[1] = i
                    work()
                finally:
                    os._exit(0)
            others.append(pid)
        work()
        for pid in others:              # (whatever it still is at is done)
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        lane_ways.KEPT[1:] = 0, 1

    @staticmethod
    def at_once(many):
        """how many of `many` copies to let work at a time: all of them -- fewer where the machine has no memory left for each to come to hold what this process holds now and half as much
        again (measured on eight boards: 1.0 to 1.9 times it; the pages of the process are a copy's own as soon as it reads what stands on them). They know nothing of one another: each ends as it would beside the others, only later"""
        held.give_back()
        each = (held.holds() or 0) * 3 // 2 or None
        got = many if each is None else held.side_by_side(many, each)
        if got < many:
            print(f'  {got} at a time, not {many}: the machine has {held.left() / 2**30:.1f} GB of memory left, and each may come to hold {each / 2**30:.1f}', flush=True)
        return got

    SETTLED, looked = 30.0, 0.0     # (s; and when it was last asked)

    def one_more(self, its):
        """whether there is room for one start more beside those that run, `its` {pid: (start, since when)}: asked SETTLED after the last was begun, and again every SETTLED, by what each has to
        itself by then (held.own) and comes to at the most, twice that. How much it will be nobody can say before it runs: from half of what the process holds that it is a copy of to half as
        much again, which at_once takes for each"""
        if not its or time.time() - max(self.looked, *(t for _i, t in its.values())) < self.SETTLED:
            return False
        self.looked = time.time()
        each, free = [held.own(pid) for pid in its], held.left(its)
        return free is None or free > sum(each) + 2 * max(each)

    def go(self):
        """the start this copy is to search; None in the process itself, once every copy has ended"""
        import braid
        kept, again, t0 = {}, set(), time.time()
        braid.forget_obstacles()            # (what stands round the ends is read by now)
        for todo, told in batches(self.seen, again, self.was):
            its, many = {}, self.at_once(len(todo))
            while todo or its:
                if todo and (len(its) < many or self.one_more(its)):
                    _still()
                    i = todo.pop(0)
                    pid = os.fork()
                    if not pid:
                        bus_events.hush()           # (its search has words of its own: search_progress)
                        log = os.open(os.path.join(self.wd, f'{i}.log'), os.O_WRONLY | os.O_CREAT | (os.O_APPEND if told else os.O_TRUNC), 0o644)
                        os.dup2(log, 1)
                        os.dup2(log, 2)
                        self.mine, one_buses.Buses.dives_told = i, told
                        return i
                    its[pid] = i, time.time()
                    continue
                pid, status = next(((p, st) for p in its for q, st in (os.waitpid(p, os.WNOHANG),) if q), (None, None))
                if pid is None:
                    time.sleep(0.2)
                    continue
                i, rc = its.pop(pid)[0], os.waitstatus_to_exitcode(status)
                if rc:
                    start_lost(i, rc, os.path.join(self.wd, f'{i}.log'))
                    continue
                with open(os.path.join(self.wd, f'{i}.pkl'), 'rb') as f:
                    worth, state, no_room = pickle.load(f)
                if told and worth[0] > self.seen[i][0]:
                    continue                        # (not all find a way then: it stays as it was)
                self.seen[i], kept[i] = worth, state
                again |= {i} if no_room else set()
        if not self.seen:
            raise SystemExit(f'lattice_group: every start ended by an error -- {self.wd}')
        for s_ in sorted(self.seen):
            print(f'  START {s_} ({START_NAMES[s_]}): {WORTH_SAYS} {tuple(self.seen[s_][:3])}', flush=True)
        gc.unfreeze()
        self.chosen = best_of(self.seen)
        self.best = kept[self.chosen]
        print(f'  the best of {len(self.seen)} starts, searched {min(STARTS_AT_ONCE, len(self.seen))} at once: {self.chosen} ({START_NAMES[self.chosen]})  [{time.time() - t0:.1f} s]', flush=True)
        return None

    def done(self, worth, state, no_room=()):
        """a copy's end; `no_room` Search.no_room's"""
        with open(os.path.join(self.wd, f'{self.mine}.pkl'), 'wb') as f:
            pickle.dump((list(worth), state, bool(no_room)), f)
        with open(os.path.join(self.wd, f'{self.mine}.json'), 'w') as f:
            json.dump({str(self.mine): list(worth)}, f)
        sys.stdout.flush()
        os._exit(0)


def start_lost(i, rc, log):
    """start `i` ended by an error (`rc`), its console `log`: said so that the step's own console has it too (negotiated_buses hands on what begins so), with what it said last"""
    with open(log, errors='replace') as f:
        last = ([ln.strip() for ln in f if ln.strip()] or ['nothing said'])[-1]
    print(f'group ends: START {i} ({START_NAMES[i]}) ENDED BY AN ERROR ({rc}), the best of the others is taken: {last[:120]} -- {os.path.basename(os.path.dirname(log))}/{os.path.basename(log)}', flush=True)


def _still():
    """before a copy is made: nothing half written, what stands left out of the collector's rounds, which would write to all of it in every copy, and what was freed given back, which each
    copy would have as its own the moment it used it again"""
    for f in (sys.stdout, sys.stderr, sys.__stdout__, sys.__stderr__):
        if f is not None:
            f.flush()
    gc.collect()
    held.give_back()
    gc.freeze()


def _measure_starts(cap_dir, board, out, ban, far=(), was=None):
    """({start: its worth (the search's est)}, {start: its state}) of the starts searched (batches), side by side, each in a process of its
    own (lattice_group.py --measure), on the captures and the board as given (`ban`, `far`: _solve's), nothing laid; each one's console in
    OUT/starts/<start>.log, its state (the arrays', the ends at the row parts: _solve's `keep`) in OUT/starts/<start>.pkl, read back here.
    WHAT STANDS BETWEEN THE PARTS IS THE SAME TO ALL: each works out its share of it, and so does this process after them (lane_ways.pieces, in OUT/starts/ways)"""
    import subprocess

    import lane_ways
    wd = os.path.join(out, 'starts')
    lane_ways.KEPT[:] = os.path.join(wd, 'ways'), 0, 1
    os.makedirs(lane_ways.KEPT[0], exist_ok=True)
    jb = os.path.join(wd, 'ban.json')
    with open(jb, 'w') as f:
        json.dump({'ban': [[*at_, n_] for at_, n_ in sorted(ban.items(), key=lambda t_: (len(t_[0]), t_[0]))], 'far': sorted(far)}, f)
    seen, kept, again = {}, {}, set()
    for todo, told in batches(seen, again, was):
        procs = []
        for i in todo:
            res = os.path.join(wd, f'{i}.json')
            log_ = open(os.path.join(wd, f'{i}.log'), 'a' if told else 'w')
            procs.append((i, subprocess.Popen([sys.executable, '-u', '-X', 'utf8', os.path.abspath(__file__), '--measure', cap_dir,
                                               board, res, jb, str(i), *(['told'] if told else [])], stdout=log_, stderr=subprocess.STDOUT), res, log_))
        for i, p_, res, log_ in procs:
            rc_ = p_.wait()
            log_.close()
            if rc_:
                start_lost(i, rc_, log_.name)
                continue
            with open(res) as f:
                its = {int(k_): v_ for k_, v_ in json.load(f).items()}
            if told and its[i][0] > seen[i][0]:
                continue                            # (Forks.go: not all find a way then)
            seen.update(its)
            with open(res[:-len('.json')] + '.pkl', 'rb') as f:
                k_ = pickle.load(f)
            if k_:
                kept[k_['start']] = k_['state']
                again |= {k_['start']} if k_['no_room'] else set()
            if i not in seen:
                raise SystemExit(f'lattice_group: start {i} was not searched -- {log_.name}')
    if not seen:
        raise SystemExit(f'lattice_group: every start ended by an error -- {wd}')
    return seen, kept


def _solve(cap_dir, board, out, ban, starts=None, measure_only=False, laid=None, keep=None, far=(), prev=None,
           claim=None, forks=None, brief=False):
    """one laying of the group's ends (solve): `ban` {(x, y): net} the points no via of another net may stand on, and {((x, y), (x, y), layer, reach): net} the
    ways kept for a net's pour, no other's track nearer (lattice_array.leave_ways);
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
    `forks` (Forks): every start searched by a copy of this process, and the best one's state laid here.
    `brief` (with `prev`): in as many placings as there are lanes, or not at all -- None then, and nothing written.
    The last returned: the balls read back unjoined off the field as drawn"""
    starts_ = list(range(STARTS)) if starts is None else list(starts)
    os.makedirs(out, exist_ok=True)
    from kicad_parser import parse_kicad_pcb
    import escape_moves as em
    import pairs as _pairs
    import group_ends as ge
    import whole_frame as wf
    Bp = parse_kicad_pcb(board)
    caps = {f[:-9]: pickle.load(open(os.path.join(cap_dir, f), 'rb')) for f in sorted(os.listdir(cap_dir)) if f.endswith('.ends.pkl')}
    # (the group's source's own buses first, those from chip to chip after them)
    sref = ge.source_of(caps)
    caps = dict(sorted(caps.items(), key=lambda t: t[1]['st']['sref'] != sref))
    src_of = {bus: cap['st']['sref'] for bus, cap in caps.items()}
    # (THE NETS OF A CLASS THAT ASKS MORE THAN THE FIELD'S ONE CLEARANCE: their pads ask it, and what is drawn of them nearer goes again, held_off)
    lane_nets = {cap['st']['byname'][n_][1].name for cap in caps.values() for n_ in cap['st']['launch'] if n_ in cap['st']['byname']}
    held_ = board_rules.hold_classes(Bp, {i_ for i_, n_ in Bp.nets.items() if n_.name in lane_nets})
    # (A ROW OF SMALL PARTS IS ONE PART HERE, in this model alone: whatever is handed on names the real ones)
    B0 = Bp
    Bp, caps, part_rows = rows_shown(Bp, caps)
    if part_rows:
        print('  rows of small parts, each one part to this model: ' + ', '.join(f'{w_.name} ({len(w_.refs)}, its lanes\' pads to {w_.out})' for w_ in part_rows), flush=True)
    env = next(iter(caps.values()))['env']
    # (the run's numbers; the pair table's file, rules.Rules.pairs, is the lanes' and not the lattice's: the field is laid
    # at one clearance, pair_rules.field_boxes)
    rules = {k_: float(v) for k_, v in (kv.split('=', 1) for kv in env['AWX_RULES'].split()) if k_ != 'pairs'}
    layers = env['ROUTE_LAYERS'].split(',')
    t0 = time.time()
    same = lambda pad: next(q for q in Bp.footprints[pad.component_ref].pads if q.pad_number == pad.pad_number)
    lanes, pads, mate = [], {}, {}
    for bus, cap in caps.items():
        st = cap['st']
        for l_ in st['src_pad']:
            if l_ in st['dst_pad']:
                k = (bus, l_)
                lanes.append(k)
                pads[k] = (same(st['src_pad'][l_]), same(st['dst_pad'][l_]))
        _nm, prs = _pairs.members(list(st['launch']))
        for pn, nn in prs.values():
            if (bus, pn) in pads and (bus, nn) in pads:
                mate[(bus, pn)], mate[(bus, nn)] = (bus, nn), (bus, pn)
    bus_events.for_group(sref)          # (a start's own process says how far it is)
    bus_events.doing('reading what stands round the parts')
    drefs = sorted({pads[k][1].component_ref for k in lanes})
    dests_of = {bus: dests_of_bus(cap) for bus, cap in caps.items()}
    row_lat = {r_ for ds_ in dests_of.values() for r_ in ds_ if is_row(Bp.footprints[r_])}
    off_ = sorted({r_ for ds_ in dests_of.values() for r_ in ds_ if not on_lattice(Bp.footprints[r_])})
    if off_:
        raise SystemExit(f'group ends: {", ".join(off_)}: neither a ball array nor pins in rows -- no lattice to find the bus\'s ends on')
    # (THE TIE VIAS' SITES: a destination array's ball with a pad of its own net
    # under it on the other side -- a termination's under a clock ball -- is tied to it by a via at the ball, laid with
    # the field (group_ends.lay_ties); its site stands here as a via of its net on the board the arrays are read
    # from, so every other lane goes round it on every layer, and the ball's own lane may take it as the via in its pad.
    # Without them a bus's clock pair was laid end to end and left open at its termination)
    import fanout_from_plan as ffp
    from coherent_nets import by_key
    byk0 = by_key(Bp)
    board_vias = [(v.x, v.y, v.net_id) for v in Bp.vias]     # (the vias the board carries, before any is stood in)
    carried = list(Bp.vias)
    ties_of, tied = [], set()
    for bus, cap in caps.items():
        nms_ = [n for n in cap['st']['launch'] if n in byk0]
        # (...and so is the ball a line goes on from, at the part a bus from chip to chip begins; each once)
        for ref_ in dests_of[bus] + [src_of[bus]] * (src_of[bus] != sref):
            in_ = nms_ if len(dests_of[bus]) == 1 else [n for n in nms_ if (bus, n) in pads and pads[(bus, n)][1].component_ref == ref_]
            in_ = [n for n in in_ if (ref_, n) not in tied]
            tied.update((ref_, n) for n in in_)
            dpad_ = {n: next((p for p in byk0[n][1].pads if p.component_ref == ref_), None) for n in in_}
            ties_of.append((in_, ref_))
            Bp.vias = list(Bp.vias) + ffp.tie_stand_ins(Bp, in_, byk0, dpad_)
    # (each bus's own FRAME: the board turned by quarter turns -- its capture's board against the bare one, by the
    # source's pads)
    tf = {}
    for bus, cap in caps.items():
        cp = {p.pad_number: (p.global_x, p.global_y) for p in cap['st']['pcb'].footprints[src_of[bus]].pads}
        bp = {p.pad_number: (p.global_x, p.global_y) for p in Bp.footprints[src_of[bus]].pads}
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


    def vec_frame(bus, v):
        x, y = v
        for _ in range((4 - tf[bus][0]) % 4):
            x, y = -y, x
        return (x, y)

    def to_frame(bus, q):
        sh = tf[bus][1]
        return vec_frame(bus, (q[0] - sh[0], q[1] - sh[1]))
    # (WHICH WAY ROUND THE SOURCE each bus's lanes go: the cut on the face turned from the bus's part -- a lane that
    # leaves by that face on one side of it goes round the source by that side. A y of the bus's own frame, the plan's
    # `src_cut`: the face's middle, the one side every reader of a far-face tooth takes)
    scut = {}
    for bus, cap in caps.items():
        sb_ = wf.box_of(cap['st']['pcb'], src_of[bus])
        scut[bus] = float((sb_[1] + sb_[3]) / 2 + wf.SRC_TIE)
    nid = {k: pads[k][0].net_id for k in lanes}
    # (THE FRONT OF AN EXIT, FL.FRONT: what stands in the straight run out of an array on a layer, as the standard ends
    # model reads it -- a lane's end there costs a via more, or is barred where none fits before the block)
    FR = FL.Fronts(env, Bp, set(nid.values())) if FL.FRONT else None
    fskip = {(bus, e): FR.skip(cap['st'], e) for bus, cap in caps.items() for e in (0, 1)} if FR else {}
    key_name = lambda k: f'{k[0]}:{k[1]}'       # noqa: E731  (a lane's name in an array's routes)


    via_s, clr, trk = rules['via_size'], rules['clearance'], rules['fan_track']
    one_ = next(iter(caps)) if len(caps) == 1 else None
    # (SEVERAL BUSES, every part of theirs on a lattice: in one queue, solve_group)
    own_ = {}
    # ONE BUS BETWEEN TWO BALL ARRAYS: its lanes lined up with each other at both -- one order kept from array to
    # array (lattice_ends.solve_pair) -- where a group's lanes each aim at their own other end
    best_, seen_ = None, {}
    for start_ in starts_:
        if claim is not None and not claim(start_):
            continue
        try:
            if one_ is None:
                Rs_, w_, own_ = FL.solve_group(caps, Bp, rules, layers, ban=ban, start=start_, laid=laid, far=far,
                                               prev=prev if laid is None else None, forks=forks, brief=brief)
            else:
                Rs_, w_ = FL.solve_pair(caps[one_], Bp, rules, layers, ban=ban, start=start_, laid=laid, far=far,
                                        prev=prev if laid is None else None, forks=forks, brief=brief)
            if w_ is None:
                return None
            start_ = start_ if forks is None else forks.chosen if forks.mine is None else forks.mine
            seen_[start_] = list(w_)
            print(f'  START {start_} ({START_NAMES[start_]}): {WORTH_SAYS} {w_[:3]}'
                  + ('  -- its state as its own process found it, put on the arrays here' if laid is not None or forks is not None and forks.mine is None else ''), flush=True)
            if forks is not None and forks.mine is not None:
                forks.done(w_, tuple(FL.state(R_) for R_ in Rs_), Rs_[0].no_room)
        except BaseException:
            if forks is None or forks.mine is None:
                raise
            traceback.print_exc()           # (a copy never goes on past its search)
            sys.stderr.flush()
            os._exit(1)
        if best_ is None or w_ < best_[0]:
            best_ = (w_, start_, Rs_, own_)
    if measure_only:
        if keep is not None and best_ is not None:
            keep.update(start=best_[1], state=tuple(FL.state(R_) for R_ in best_[2]), no_room=bool(best_[2][0].no_room))
        return seen_
    w_, s_best, Rs_, own_ = best_
    bus_events.doing('the ends laid as the search found them')
    in_queue = FL.lane_names(caps)
    lane_at = {n_: k for k, n_ in in_queue.items()}
    fin_ = tuple(FL.state(R_) for R_ in Rs_)        # (as solve_pair's `laid` takes it: before the lanes are renamed)
    for R_ in Rs_:
        R_.routes = {(k_ if str(k_).startswith('#') else key_name(lane_at[k_])): r_ for k_, r_ in R_.routes.items()}
        R_.ver = next(FL._VER)
    arrays = {R_.ref: R_ for R_ in Rs_}
    print(f'PAIR OF ARRAYS {sref} -> {", ".join(drefs)}: {len(lanes)} legs; the best of {len(starts_)} start(s) {s_best} ({START_NAMES[s_best]}), {w_[:3]}; '
          f'not out {sum(1 for k in lanes for e_ in (0, 1) if key_name(k) not in arrays[pads[k][e_].component_ref].routes)}; ENDS FOUND IN {time.time() - t0:.1f} s')
    # (WHERE ITS ENDS ARE HANDED ON, FL.short_gap_ends: a bus whose gap between its two arrays' rims is under
    # the length that leaves a single lane's change of layer a place has its ends on each array's stretch facing the
    # other drawn nearer their outer row where the field is drawn (lay), searched on the rim all the same. A pair's legs
    # keep the rim: the pair is laid coupled from its tips, and one point in its end connector has no pose between the
    # ring's vias)
    NEAR_AT = {bus: {r_: FL.short_gap_ends(arrays[src_of[bus]], arrays[r_], rules) for r_ in dests_of[bus]} for bus in caps}

    def near_of(k, e_):
        """the stretch, and the points nearer, of lane k's end e_ (FL.short_gap_ends) -- None: the rim"""
        return None if k in mate else NEAR_AT[k[0]][pads[k][1].component_ref].get(pads[k][e_].component_ref)

    # (EACH BUS'S OWN CROSSINGS AS THESE ENDS COUNT THEM: two of its lanes out of order on one layer, at the source and
    # at its array -- est's pairs, the bus's own; one bus between two arrays, its own search's count. Written beside
    # its plan, and told with the count its lanes' solve reads in its own frame once that solve has built it
    # (negotiated_buses.tell_crossings): where the two stand far apart the ends were chosen blind to what the lanes
    # then have to cross. Read off the state as it stands; nothing is laid by it)
    x_bus = {bus: int(own_[bus][2] if own_ else w_[2]) for bus in caps}
    # ---- the ends as copper on the bare board, and each bus's plan in its own frame
    NRM = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}
    tracks, vias_, ends = [], [], {}
    nearer = {}             # (lane, end) -> how far (mm) its tip stands in from its exit on the edge
    ends_at = {}            # (the lanes drawn on under a part to its near face: that part)
    under_ = []
    legs_ = {}              # ((a pair's leg, end) -> its points as drawn)
    mate2, nid2, over_ = dict(mate), dict(nid), []        # (...with those of the pairs between two parts of the group, by their nets; each such leg's track over from the one to the other)
    for ref, R in arrays.items():
        left_ = ()
        if FL.SUPPLY_DRAWN:
            # (the supply balls' copper first: a lane's track beside one of its vias is then drawn a hair off it too)
            t_, v_, left_ = FL.supply_copper(R, rules)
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
        for vp in (list(R.vias) if R.near is None else ()):
            for b_, (a_, c_) in enumerate(ORTH):
                dl, dl2 = FL.via_off(rules, R.hx if a_ else R.hy, R.hy if a_ else R.hx)
                if dl <= 0 and dl2 <= 0:
                    continue
                pt_ = (vp[0] + a_, vp[1] + c_)
                q, vq = R.xy(pt_), R.xy(vp)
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

        def draw(r, net_, pad=None, leg=None, lane=None):
            """route r drawn as net_'s copper: its tracks, a hair off each via beside them but its own, and its via;
            the points as drawn. `leg`: whose, a pair's leg's to be drawn nearer its mate (legs_closed); `lane`: the bus's lane (its bus, its net) it is"""
            its = {'lane': lane} if lane else {}
            of = {**({'leg': leg} if leg else {}), **its}
            vq = R.xy(r['via']) if r['via'] is not None else None
            own = (round(vq[0], 4), round(vq[1], 4)) if vq is not None else None
            pts = []
            if R.kind == 'row':
                # (a pin's stub to its ball, and each straight run one track: the lattice's steps are fine)
                st_ = R.pad_stub(pad) if pad is not None else None
                if st_ is not None:
                    # (no part of a pair's leg as it is drawn nearer its mate: the pad stays where it is)
                    tracks.extend(eight_ways.tracks(st_, trk, R.pad_layer, net_, **its))
                r = dict(r, pts=straight_runs(r['pts']))
            for i_, (L, p) in enumerate(r['pts']):
                q = R.xy(p)
                pts.append((L, tuple(q) if (i_ == 0 or (round(q[0], 4), round(q[1], 4)) == own) else off_(q, own, L, lane)))
            for (L1, p1), (L2, p2) in zip(pts, pts[1:]):
                if L1 == L2:
                    # (a hair off a via at the one point and not at the other: straight, but for a jog between the two)
                    tracks.extend(eight_ways.tracks([p1, p2], trk, L1, net_, **of))
            if vq is not None:
                vias_.append({'x': vq[0], 'y': vq[1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_, **of})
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
                if pads[k][e].component_ref != ref:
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
                pts = draw(r, nid[k], pads[k][e], (k, e) if k in mate and r.get('under') is None else None, lane=k)
                if k in mate and r.get('under') is None:
                    legs_[(k, e)] = pts
                ends.setdefault(k, [None, None])[e] = (pts[-1][1], r['exit'][0], vec_frame(k[0], NRM[R.face(r['exit'][1])]))
                if r.get('under') is not None:
                    # (A LANE UNDER A PART IN FRONT OF ITS OWN: its copper goes on through that part's lattice, as the search laid
                    # it, and ends at its near face -- to the lanes' route an end of that part, one_search.Through)
                    und_, C_ = r['under'], arrays[r['under']['part']]
                    nc_ = None if k in mate else NEAR_AT[k[0]][C_.ref].get(C_.ref)
                    line_ = [tuple(map(float, q_)) for q_ in und_['line']]
                    out_ = np.array(und_['out'], float)
                    under_.append((k, tuple(pts[-1][1]), line_, out_, nc_[3] * C_.m if nc_ is not None else 0, r['exit'][0]))
                    ends_at[k] = und_['part']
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
                        over_.append((leg_[0], r_['on']))
                    R.cutout_drawn.add(b_)
                    continue
                on_ = list(R.routes[key_].get('on') or ())
                if on_:
                    # (...and on to the pad close by, or the part, it goes to: from where it comes out, a hair off a via there or not, on to the line it was found by within the first step)
                    u_ = R.xy(r_['pts'][-1][1])
                    far_ = math.dist(u_, on_[0])
                    s_ = min(1.0, max(R.hx, R.hy) / far_) if far_ > 1e-9 else 1.0
                    tracks += eight_ways.tracks([pts_[-1][1], (u_[0] + (on_[0][0] - u_[0]) * s_, u_[1] + (on_[0][1] - u_[1]) * s_), *on_], trk, pts_[-1][0], R.others[key_][0])
                if R.routes[key_].get('end'):
                    # (...or by a via at the ball and one at that pad)
                    line_, v_, turn_ = R.routes[key_]['end']
                    tracks += eight_ways.tracks([line_[0], turn_, v_], trk, R.pad_layer, R.others[key_][0])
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
        tracks += eight_ways.tracks([from_, *line_], trk, L_, nid[k], lane=k)
        ends[k][1] = (line_[-1], L_, vec_frame(k[0], tuple(int(v_) for v_ in out_)))
    legs_closed(Bp, rules, tracks, vias_, legs_, mate2, nid2, ends)
    for k, on_ in over_:
        # (from the one part's lattice over to the other's by the turn it was found by, the legs a hair nearer each other by now)
        a_, b_ = ends[k]
        p_, q_ = tuple(a_[0]), tuple(b_[0] if b_ is not None else on_[-1])
        tracks += eight_ways.tracks([p_, min(eight_ways.turn_of(p_, q_), key=lambda v_: math.dist(v_, on_[0])), q_], trk, a_[1], nid2[k])
    out_g = {'buses': {}, 'arrays': {}, 'status': 'the lattice\'s ends'}
    if getattr(arrays[sref], 'bytes_said', ()):
        out_g['bytes'] = arrays[sref].bytes_said
    for bus, cap in caps.items():
        st = cap['st']
        plan = {'ends': {}, 'tooth_layer': {}, 'dest_layer': {}, 'tooth_dir': {}, 'stub_dir': {}, 'chi': int(st['chi']),
                'end_layers': {}, 'nets': [], 'front': {},
                # (the lanes whose layers are what keeps them off another bus's stay on them: the bus's own solve knows nothing of the other)
                'held_layers': [nm for nm in st['launch'] if in_queue.get((bus, nm)) in getattr(arrays[sref], 'kept_apart', ())]}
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
                R_ = arrays[pads[(bus, nm)][e_].component_ref]
                r_ = R_.routes.get(key_name((bus, nm)))
                if r_ is None:
                    continue
                plan['end_layers'][nm][e_] = FL.told_front(FR, R_, fskip.get((bus, e_)), nid[(bus, nm)], r_['via'] is not None, r_['exit'][1], layers)
                if (bus, nm) in ends_at and e_ == 1:
                    # (its way under that part is laid on this layer: the end is on no other, and stands at that part's front)
                    plan['end_layers'][nm][1] = [r_['exit'][0]]
        # (THE CUTS, given to the bus's own frame, each read off the bus's own board: the shared
        # source's far face's -- its middle, by the one side every reader takes; the destination's -- a ball array's
        # middle, a row part's the one its own capture's run chose; and to a destination of SEVERAL PARTS each lane's
        # WAY IN: the place on the group's walk nearest its berth)
        # (...on the real parts: the frame of the lanes that follow is built on them)
        real_ = st.get('real', st)
        fpcb = real_['pcb']
        sb_ = wf.box_of(fpcb, src_of[bus])
        plan['src_cut'] = scut[bus]
        dests_ = list(real_.get('dests') or [real_['dref']])
        if len(dests_of[bus]) == 1 and st['dref'] not in row_lat:
            db_ = wf.box_of(fpcb, st['dref'])
            plan['dest_cut'] = float((db_[1] + db_[3]) / 2 + wf.SRC_TIE)
        else:
            if len(dests_) > 1 or wf.group_of_one(fpcb, dests_, src_of[bus]):
                G_ = wf.Group(fpcb, dests_, ((sb_[0] + sb_[2]) / 2, (sb_[1] + sb_[3]) / 2))
                if 'dest_cut' not in plan and row_lat.intersection(dests_of[bus]):
                    # (...AND WHERE THE WALK IS CUT, the middle of its stretch turned from the source: the lanes' order
                    # was counted there (lattice_ends.RoundWays). Not told, the frame took a cut of its own by the
                    # room round the parts, past a lane that comes in by the other end -- that lane then went round
                    # across every other, and a field with no crossing had no plan)
                    plan['dest_cut'] = ['P'] + [float(v) for v in G_.pt(FL.RoundWays.middle(G_))]

                def way_in(nm):
                    p_ = tuple(plan['ends'][nm][1])
                    if len(dests_of[bus]) == 1:
                        return G_.s(p_)         # (a row part's own lattice: its ends stand on the edge it leaves by)
                    # (one of several parts' lattices: the way from its edge into the open -- under what stands in
                    # front of it where a layer is open there, else the shortest)
                    o_ = G_.options(p_, tuple(plan['stub_dir'][nm]), PT.part_of(pads[(bus, nm)][1]), plan['dest_layer'][nm], False)
                    return next((w_ for w_ in o_ if w_[0] == 'straight'), o_[0])[1]
                plan['dest_entry'] = {nm: list(G_.pt(G_.s(tuple(plan['ends'][nm][1])) if (bus, nm) in ends_at else way_in(nm))) for nm in plan['nets']}
                # (an end at a row it goes on under: at the part of it nearest)
                near_ = lambda nm, ref: min(PT.parts([ref], part_rows), key=lambda r_: min(math.dist(plan['ends'][nm][1], (p_.global_x, p_.global_y))       # noqa: E731
                                                                                          for p_ in fpcb.footprints[r_].pads))
                plan['ends_at'] = {nm: near_(nm, ends_at[(bus, nm)]) for nm in plan['nets'] if (bus, nm) in ends_at}
        stay_ = one_layer.stay(plan, {nm: st['byname'][nm][1].name for nm in plan['nets'] if nm in st['byname']}, out_g.get('bytes', ()))
        if stay_:
            plan['stay'] = stay_
        # (the bus's own frame, which two of the source's pads place)
        fr = {p.pad_number: list(to_frame(bus, (p.global_x, p.global_y))) for p in frame_pads(Bp.footprints[src_of[bus]])}
        # (the bus's crossings and its lanes with ends on two layers, as these ends count them: the group's
        # model's own keys, read where the bus's ends are laid for its lanes and by tell_crossings)
        out_g['buses'][bus] = {'plan': plan, 'src': src_of[bus], 'frame': fr, 'crossings': int(x_bus[bus]),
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
        if any(v_ for d_ in NEAR_AT[bus].values() for v_ in d_.values()):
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
    tracks, vias_, whose = drawn_once(tracks, vias_, {nid[k] for k in lanes if in_queue[k] != k[1]})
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
    if held_:
        shutil.copyfile(bare2[:-10] + '.kicad_pro', fld[:-10] + '.kicad_pro')         # (the classes it is asked by)
        tracks, vias_, off_c = held_off(fld, Bp, tracks, vias_, held_, {*nid.values(), *nid2.values(), *(z_.net_id for z_ in Bp.zones or ())})
        if off_c:
            print(f'  nearer than its net class asks, taken off the field, its pin left to the fan-out of its part and the route step: '
                  + ', '.join(f'{n_} ({k_} piece{"s" * (k_ > 1)})' for n_, k_ in sorted(off_c.items())), flush=True)
            add_tracks_and_vias_to_pcb(bare2, fld, tracks, vias_, [], net_id_to_name={i: n.name for i, n in Bp.nets.items()})
    if whose:
        out_g['whose'] = told_whose(fld, whose, {nid[k]: k[1] for k in lanes})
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
    with open(os.path.join(out, 'group.json'), 'w') as fh_w_:
        json.dump(out_g, fh_w_, indent=1)
    print(f'  drawn: {len(tracks)} tracks, {len(vias_)} vias -> {fld}; plans -> {out}/group.json  [{time.time() - t0:.1f} s in all]')
    rc = 0 if all(len(gb_['plan']['nets']) == len(caps[b_]['st']['launch']) for b_, gb_ in out_g['buses'].items()) else 1

    B0.vias = Bp.vias           # (with the ties' stand-ins)
    return rc, B0, PT.parts(list(arrays), part_rows), bus_names, s_best, list(w_), fin_, lost_


if __name__ == '__main__' and sys.argv[1:2] == ['--measure']:
    # (a process of starts, _measure_starts: CAP_DIR BOARD RESULT.json BAN.json START,START.. [told] -- under the
    # group's settings as the step's group_ends sets them before its ends, the starts named searched, their worths
    # written, and beside them the state of the best of them; `told`: batches')
    cap_dir_, board_, res_, jb_, sts_ = sys.argv[2:7]
    one_buses.Buses.dives_told = sys.argv[7:8] == ['told']
    import awx_settings
    import group_ends as ge_
    first_ = next(pickle.load(open(os.path.join(cap_dir_, f_), 'rb')) for f_ in sorted(os.listdir(cap_dir_)) if f_.endswith('.ends.pkl'))
    with awx_settings.given({k_: v_ for k_, v_ in first_['env'].items() if k_ not in ge_.OWN_KEYS}):
        import rules as rules_
        rules_.install_defaults()
        import fanout_from_plan as fp_
        fp_.PAIR_EXIT_REACH = ge_.EXIT_REACH
        with open(jb_) as f_:
            d_ = json.load(f_)
        ban_ = {tuple(tuple(q_) if isinstance(q_, list) else q_ for q_ in at_): n_ for *at_, n_ in d_['ban']}
        keep_ = {}
        import lane_ways as lw_
        lw_.KEPT[:] = os.path.join(os.path.dirname(res_), 'ways'), int(sts_.split(',')[0]) % STARTS_AT_ONCE, STARTS_AT_ONCE
        os.makedirs(lw_.KEPT[0], exist_ok=True)
        seen_ = _solve(cap_dir_, board_, os.path.dirname(res_), ban_,
                       starts=[int(s_) for s_ in sts_.split(',')], measure_only=True, keep=keep_, far=set(d_['far']))
    with open(res_[:-len('.json')] + '.pkl', 'wb') as f_:
        pickle.dump(keep_, f_)
    with open(res_, 'w') as f_:
        json.dump({str(k_): v_ for k_, v_ in seen_.items()}, f_)
