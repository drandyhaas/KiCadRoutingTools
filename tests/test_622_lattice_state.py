#!/usr/bin/env python3
"""The lattice ends' compiled state (grid_router.LatticeState, awx/lattice_ends.py): an array's live state -- each
layer's tracks, the vias -- kept as arrays between calls by the version of the array's routes, and what every lane
laid asks of it answered off them.

  python3 tests/test_622_lattice_state.py

The Python keeps the state in dicts and gives every set of routes a version (a new number at each lane put or taken
off; a state gone back to has the one it had). The compiled state follows each put and rip point by point and goes
back by undoing them, so nothing is read off the dicts again; and it answers, exactly as the Python's own functions:

1. the arrays stand as the dicts do after every put, rip and restore (LatticeState.differs);
2. the balls the plan of the other balls' copper leaves with none: lattice_ends.serve's third answer, which stays the
   reference (LatticeState.unserved);
3. the kept sites a lane's copper keeps a via off, in the kept sites' own order: lattice_ends.taken of each
   (LatticeState.taken_of);
4. a lane's way out: the same way, with the same exits priced in the same order, as the route that reads the dicts at
   the call (grid_router.lattice_route) -- also where it is answered off a search kept from an earlier call on the
   same state, which a lane laid again on a state that has not moved is;
5. the walk goes as the search goes -- lanes put and taken off, and a state gone back to that the state it stands in
   came from -- so the arrays are read off the dicts once an array;
6. a state the arrays cannot go back to by undoing -- one they had gone back past, or one from elsewhere (no version
   of this process: a start's, handed over) -- is read off the dicts, with the same answers;
7. an array let go of is freed, its compiled state and the searches kept in it with it: the state holds nothing that
   holds the array (the via sites' test is the array's own; a kept search holds the sites asked, not the test);
8. a lane laid with leave to push between two sites along a row or a column, each kept for a via or carrying another
   lane's, on an array where a track half a pitch from a via does not clear it, moves the vias there
   (lattice_ends.moved_by), wherever else its way runs.

The whole walk runs six times: on balls at a pitch where two lanes' tracks a step apart always clear
(lattice_ends.nb_rules asks nothing), and at one so fine that they clear only where neither is drawn off a via toward
the other -- so 3 and 4 hold the compiled state to the Python's own answers where that rule keeps a via off a site and
a lane off a point, and where a track a step beside a via, drawn off it, would come too near a pad, so that the via's
site and the track are kept apart (lattice_array.pushed_into_pad) -- that one twice, with the run's via and with a
fine via two sites a row apart can both carry (two of the run's vias there are nearer than via_pitch, so 8 has its
lanes between two vias only with the fine one); and on the FINE lattice (lattice_array.FINE: a line
more between every two, where a gap holds two tracks or more), once with two tracks between two balls, once with two
between two vias and not between two balls, and once with three between two balls -- so 3 and 4 hold it where the
near tables (lattice_ends.fine_args) keep a via off a site and a lane off a point, where a ball's first step on the
diagonal is two points long, and where that step passes nearer a point of the gap's lines than either of its ends
stands, the point held as the lane's own (lattice_ends.diag_shadow).

A gap goes fine only where it holds its tracks with a step of the run's own grid to spare (lattice_array.Array): one
that holds two by less stays on the half-pitch lattice, the same gap on a finer grid goes fine, and one that holds two
with exactly a step over goes fine, its two lines two lanes' spacing apart.

Then a diff pair on the fine lattice (lattice_ends.couple), on an array whose gaps hold a pair at its own pitch: two
balls side by side leave the array coupled -- a start between them, each leg on one line of the gap, the two the
pair's own pitch apart (lattice_array.fine_rules) wherever both run and never nearer; the compiled state follows both
legs put; and a pair left coupled is never moved by another lane (lattice_ends.route keeps it), even one laid with
leave to push and priced to leave the array where the pair does.
"""
import contextlib
import gc
import io
import os
import pickle
import random
import sys
import tempfile
import weakref

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import grid_router  # noqa: E402
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
SEEN = {}   # (each walk's lattice points a ball's first diagonal step shadows, put; kept sites the push rule took)
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
NA, NB = 10, 8


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(pitch, pad_d):
    """two ball arrays side by side, balls `pad_d` across at `pitch`: sixteen bus nets between them, a poured net (GND,
    its pour on In1.Cu) and a net with several balls and no pour (VDD) on each, the rest of the balls a net of their
    own"""
    names = ['GND', 'VDD'] + [f'B{i}' for i in range(16)]
    net_of = {}
    for ref, n in (('U1', NA), ('U2', NB)):
        k = 0
        for i in range(n * n):
            r, c = divmod(i, n)
            if (r + 2 * c) % 5 == 0:
                net_of[(ref, i)] = 'GND'
            elif (r * 3 + c) % 7 == 0:
                net_of[(ref, i)] = 'VDD'
            elif k < 16 and 1 <= r < n - 1 and (r + c) % 2:
                net_of[(ref, i)] = f'B{k}'
                k += 1
            else:
                names.append(f'{ref}_{i}')
                net_of[(ref, i)] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}

    def pads(ref, n):
        return '\n'.join(f'    (pad "{i}" smd circle (at {(i % n) * pitch:.3f} {(i // n) * pitch:.3f}) '
                         f'(size {pad_d} {pad_d}) (layers "F.Cu" "F.Mask") (net {num[net_of[(ref, i)]]} '
                         f'"{net_of[(ref, i)]}"))' for i in range(n * n))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{pads('U1', NA)}
  )
  (footprint "t:BGA" (layer "F.Cu") (at 24 10.8)
    (property "Reference" "U2" (at 0 -2) (layer "F.SilkS"))
{pads('U2', NB)}
  )
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 40 2) (xy 40 26) (xy 2 26))))
  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
""", [f'B{i}' for i in range(16)]


def run(pitch, pad_d, tag, rules=None):
    """the walk on two arrays of balls `pad_d` across at `pitch`; the checks named with `tag`. Returns whether the
    rule for two tracks a step apart asked anything of the arrays (lattice_ends.nb_rules), and whether both arrays'
    lattices are fine (and where their gaps' middles stand: 'mid' between two balls, 'ball' between two vias)"""
    with tempfile.TemporaryDirectory() as td:
        text, bus = board(pitch, pad_d)
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(text)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        by_name = {n.name: i for i, n in pcb.nets.items()}
        cen = lambda ref: tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in pcb.footprints[ref].pads]))   # noqa: E731
        plane_nets = {z.net_id for z in pcb.zones}
        bus_ids = {by_name[b] for b in bus}
        arrays, lanes = {}, {}
        for ref, other in (('U1', 'U2'), ('U2', 'U1')):
            R = RE.Array(pcb, ref, LAYERS, rules or RULES, cen(other))
            bus_pads = {(ref, p.pad_number) for p in pcb.footprints[ref].pads if p.net_id in bus_ids}
            with contextlib.redirect_stdout(io.StringIO()):
                FL.prepare(R, pcb, LAYERS, rules or RULES, bus_pads, plane_nets, 1.0)
            arrays[ref] = R
            lanes[ref] = [(pcb.nets[p.net_id].name, p) for p in pcb.footprints[ref].pads if p.net_id in bus_ids]
    nb_on = all(R_.nb for R_ in arrays.values())
    fine = sorted({g_[0] for R_ in arrays.values() if R_.m > 1 for g_ in R_.gaps.values() if g_}) \
        if all(R_.m > 1 for R_ in arrays.values()) else None

    pl = arrays['U1'].pad_layer
    inner = [l_ for l_ in LAYERS if l_ != pl]

    def price(asked):
        """an exit's price, any number that is the same at every asking -- and the askings, in order"""
        def cost(L, p):
            asked.append((L, p))
            return ((p[0] * 31 + p[1] * 17 + len(L) * 7 + LAYERS.index(L) * 5) % 23) * 0.37
        return cost

    def dict_route(R, leg, pad, net, inn, exit_cost, forbid, push):
        """lattice_ends.route by the route that reads the dicts at the call"""
        ball = R.ball[pad.pad_number]
        lay = [pl] + list(inn)
        lr = FL._route_static(R, list(dict.fromkeys(list(LAYERS) + lay)))
        vc = lr['via'].setdefault(net, __import__('numpy').zeros(R.ni * R.nj, 'uint8'))
        got = grid_router.lattice_route(R.ni, R.nj, ball, lay, list(LAYERS), lr['free'], lr['cut'], lr['pat'], vc.copy(),
                                        R.valid, net, R.occ, R.vias, R.resv.match, forbid, (), leg, push, R.tight,
                                        list(R.vnear), R.step, [0.0 for _L in lay], FL.RING / R.m, FL.SOFT, FL.RIP, FL.SITEC,
                                        FL.VIA, FL.INPAD, FL.PAT, FL.pat_site(R, ball), FL.VIA_BESIDE, exit_cost,
                                        [R.nb[L_] for L_ in LAYERS] if R.nb else [], (R.hx, R.hy),
                                        FL.fine_args(R, LAYERS) if R.near is not None else None,
                                        FL.push_args(R, LAYERS) if R.pb else [])
        if got is None:
            return None
        cost, pts, via, (xl, xi, xj) = got
        return {'cost': cost, 'pts': [(lay[li], (i, j)) for li, i, j in pts], 'via': via, 'exit': (lay[xl], (xi, xj))}

    rng = random.Random(622)
    n = {'state': 0, 'left': 0, 'taken': 0, 'route': 0, 'steps': 0, 'cut': 0, 'laid': 0, 'again': 0, 'shadow': 0,
         'pushed': 0, 'between': 0}
    bad = {k: [] for k in ('state', 'left', 'taken', 'route', 'between')}

    def between(R, name, r):
        """the points of a lane's way (its ball aside) standing between two sites, along a row or a column, each kept
        for a via or carrying another lane's, one of them at least a via -- on an array where a track half a pitch
        from a via does not clear it"""
        if not R.tight:
            return []
        out = []
        other = lambda q: R.vias.get(q) not in (None, name)   # noqa: E731
        for _L, p in r['pts'][1:]:
            for (a1, b1), (a2, b2) in (((1, 0), (-1, 0)), ((0, 1), (0, -1))):
                qs = ((p[0] + a1, p[1] + b1), (p[0] + a2, p[1] + b2))
                if all(q in R.resv.match or other(q) for q in qs) and any(other(q) for q in qs):
                    out.append(p)
        return out
    snaps = {ref: [] for ref in arrays}

    def read(R, where):
        """the compiled state against the Python's own, as the array stands"""
        n['steps'] += 1
        if R.lat.differs(R.ver, R.occ, R.vias):
            bad['state'].append(where)
        n['state'] += 1
        if FL.unserved(R) != set(FL.serve(R)[2]):
            bad['left'].append(where)
        n['left'] += 1
        held = [s for s in R.resv.match if FL.taken(R, s)]
        if R.lat.taken_of(R.ver, R.occ, R.vias, R.resv.match) != held:
            bad['taken'].append(where)
        n['taken'] += 1
        if R.pb:
            # (the kept sites taken only because a track beside them would be drawn off their via into a pad)
            pb_, R.pb = R.pb, {}
            n['pushed'] += len(set(held) - {s for s in R.resv.match if FL.taken(R, s)})
            R.pb = pb_

    def lay(R, name, pad, where, inn=None, push=False, forbid=()):
        """lane `name` laid as the search lays one: off, its way out, the lanes in its way off, put, through the gate"""
        FL.rip(R, name)
        a1, a2 = [], []
        want = dict_route(R, name, pad, pad.net_id, inner if inn is None else inn, price(a1), set(forbid), push)
        r = FL.route(R, name, pad, pad.net_id, LAYERS, pl, inner if inn is None else inn, price(a2), set(forbid),
                     push=push)
        n['route'] += 1
        if r != want or a1 != a2:
            bad['route'].append(where)
        if r is None:
            return
        sn = FL.state(R)
        n['between'] += len(between(R, name, r))
        for m_ in FL.moved_by(R, name, r, LAYERS):
            FL.rip(R, m_)
        hold = FL.held_by(R, r)
        FL.put(R, name, r)
        if between(R, name, r):
            bad['between'].append(where)
        n['laid'] += 1
        n['shadow'] += len(FL.diag_shadow(R, r['pts']))
        read(R, where + ' put')
        if not FL.settle(R, hold)[0]:
            n['cut'] += 1
            FL.restore(R, sn)
            read(R, where + ' taken back')

    for ref, R in arrays.items():
        read(R, f'{ref} bare')
        for name, pad in lanes[ref]:
            lay(R, name, pad, f'{ref} {name} first')
        for step in range(260):
            name, pad = rng.choice(lanes[ref])
            what = rng.random()
            if what < 0.55:
                lay(R, name, pad, f'{ref} {name} step {step}', inn=[] if rng.random() < 0.2 else None,
                    push=rng.random() < 0.3,
                    forbid=[(rng.randrange(R.ni), rng.randrange(R.nj)) for _ in range(rng.choice((0, 0, 3)))])
            elif what < 0.65:
                FL.rip(R, name)
                read(R, f'{ref} {name} off, step {step}')
            elif what < 0.8:
                snaps[ref].append(FL.state(R))
            elif snaps[ref]:
                # (back to a state this one came from; the states kept since are no longer on its way)
                k_ = rng.randrange(len(snaps[ref]))
                FL.restore(R, snaps[ref][k_])
                del snaps[ref][k_ + 1:]
                read(R, f'{ref} gone back, step {step}')
        # (every lane laid again on the state as it stands, twice over: the second time nothing has moved)
        for _again in (0, 1):
            for name, pad in lanes[ref]:
                if name in R.routes:
                    was = R.routes[name]
                    lay(R, name, pad, f'{ref} {name} again')
                    n['again'] += R.routes.get(name, {}).get('pts') == was['pts']

    check(f'{tag}1. the arrays stand as the dicts do after every put, rip and restore ({n["state"]} readings, '
          f'{n["laid"]} lanes put, {n["cut"]} taken back at the gate)', not bad['state'] and n['laid'] > 100,
          bad['state'][:3])
    check(f'{tag}2. the balls left with no copper are serve()\'s ({n["left"]} states)', not bad['left'], bad['left'][:3])
    check(f'{tag}3. the kept sites under copper are taken()\'s, in the kept sites\' order ({n["taken"]} states)',
          not bad['taken'], bad['taken'][:3])
    check(f'{tag}4. a lane\'s way out, and the exits priced on the way, are the dict-reading route\'s ({n["route"]} '
          'routes)', not bad['route'], bad['route'][:3])
    loads, asked, kept = (sum(R_.lat.counts[i] for R_ in arrays.values()) for i in range(3))
    check(f'{tag}4. ...also off a search kept from an earlier call on the same state ({kept} of {asked} routes; '
          f'{n["again"]} lanes laid again came out as they stood)', kept > 0 and n['again'] > 0,
          (kept, asked, n['again']))
    check(f'{tag}5. the arrays were read off the dicts once an array', loads == len(arrays), loads)
    check(f'{tag}8. a lane laid between two sites kept for a via or carrying another lane\'s, where a track beside a '
          f'via does not clear it, moves the vias there ({n["between"]} such points laid)', not bad['between'],
          bad['between'][:3])
    SEEN[tag] = (n['shadow'], n['pushed'], n['between'])
    R = arrays['U1']
    name, pad = lanes['U1'][0]
    # (a state the arrays went back past: sn2 came after sn1, and is not on the way of the state gone back to)
    sn1 = FL.state(R)
    lay(R, name, pad, 'U1 on from a state kept', push=True)
    FL.rip(R, lanes['U1'][1][0])
    sn2 = FL.state(R)
    FL.restore(R, sn1)
    read(R, 'U1 gone back')
    FL.restore(R, sn2)
    read(R, 'U1 to a state gone back past')
    lay(R, name, pad, 'U1 after a state gone back past')
    check(f'{tag}6. a state the arrays had gone back past is read off the dicts, with the same answers',
          R.lat.counts[0] == 2 and not any(bad.values()), (R.lat.counts, {k: v[:2] for k, v in bad.items() if v}))
    # (a state from elsewhere: as it comes out of a pickle, its version another process's)
    FL.restore(R, pickle.loads(pickle.dumps(FL.state(R))))
    read(R, 'U1 a state from elsewhere')
    lay(R, name, pad, 'U1 after a state from elsewhere')
    check(f'{tag}6. ...and so is a state from elsewhere', R.lat.counts[0] == 3 and not any(bad.values()),
          (R.lat.counts, {k: v[:2] for k, v in bad.items() if v}))
    check(f'{tag}audit: each array\'s state holds', not any(FL.audit(R_) for R_ in arrays.values()),
          [FL.audit(R_)[:2] for R_ in arrays.values()])
    gone = [weakref.ref(R_) for R_ in arrays.values()]
    del R, arrays
    gc.collect()
    check(f'{tag}7. an array let go of is freed, its compiled state with it', not any(r_() is not None for r_ in gone),
          [r_() is not None for r_ in gone])
    return nb_on, fine


# (0.8 mm pitch: two tracks a step apart clear whatever the vias; 0.5 mm: they clear only where neither is drawn off a
# via toward the other)
check('0.8 mm: the rule for two tracks a step apart asks nothing', run(0.8, 0.4, '[0.8 mm] ') == (False, None))
# (...at 0.5 mm a via that two sites a row apart can both carry, as a fine-pitch array's via is: two 0.45 mm vias 0.5 mm
# apart overlap each other's clearance, and no via stands on two such sites -- via_pitch)
FINE_VIA = dict(RULES, via_size=0.35, via_drill=0.2)
check('0.5 mm: the rule for two tracks a step apart asks of both arrays', run(0.5, 0.3, '[0.5 mm] ') == (True, None))
# (...a line a hair either side of each ball's, clear of the via beyond: lattice_array.Array.gaps)
check('0.5 mm, a fine via: a line either side of the balls\' own on both arrays, the rule for two tracks a step apart its near tables\'',
      run(0.5, 0.3, '[0.5 mm, fine via] ', FINE_VIA) == (False, ['ball']))
# (...and with no finer lattice asked for: the rule for two tracks a step apart)
FINE, RE.FINE = RE.FINE, 0
check('0.5 mm, a fine via, half pitches alone: the rule for two tracks a step apart asks of both arrays',
      run(0.5, 0.3, '[0.5 mm, half pitches] ', FINE_VIA) == (True, None))
RE.FINE = FINE
# (1.27 mm, 0.6 mm balls: two tracks between two balls; 1.15 mm, 0.7 mm balls: two between two vias, none between two
# balls -- each the fine lattice, the rule for two tracks a step apart its near tables')
check('1.27 mm: two tracks between two balls, the fine lattice on both arrays',
      run(1.27, 0.6, '[1.27 mm] ') == (False, ['mid']))
check('1.15 mm: two tracks between two vias, not between two balls, the fine lattice on both arrays',
      run(1.15, 0.7, '[1.15 mm] ') == (False, ['ball']))
check('1.27 mm, 0.35 mm balls: three tracks between two balls, the fine lattice on both arrays',
      run(1.27, 0.35, '[1.27 mm, three] ') == (False, ['mid']))
# (so 1, 3 and 4 above held the compiled state to the Python's own answers where a lane's first diagonal step off its
# ball shadows a point of the gap's lines (lattice_ends.diag_shadow, the near tables' `td`), and where a track a step
# beside a via, drawn off it, would come too near a pad, so that via's site is taken (lattice_array.pushed_into_pad))
check('three tracks between two balls: lanes laid with points their first diagonal step shadows, held as their own',
      SEEN['[1.27 mm, three] '][0] > 0, SEEN)
check('0.5 mm, half pitches alone: lanes laid with leave to push between two sites, a via on one of them at least',
      SEEN['[0.5 mm, half pitches] '][2] > 0, SEEN['[0.5 mm, half pitches] '])
check('0.5 mm: kept sites taken because a track beside them would be drawn off their via into a pad',
      SEEN['[0.5 mm] '][1] > 0, SEEN)


def array_at(pitch, pad_d, rules, pairs=False):
    """U1 of the walk's board, balls `pad_d` across at `pitch`, as lattice_array builds it under `rules`"""
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(pitch, pad_d)[0])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    return RE.Array(pcb, 'U1', LAYERS, rules, (0.0, 0.0), pairs=pairs)


# (A GRID STEP TO SPARE. 1.1 mm, 0.5 mm balls: two tracks fit between two balls with 12.5 um over, and between two vias
# with 20 um over -- each less than the run's grid step (25 um), so the lattice stays the half-pitch one. On a run whose
# grid is 10 um the same gap goes fine: the step is the run's own. 1.27 mm, 0.645 mm balls: two fit between two balls
# with exactly a step over, and go fine; a pair at its own pitch does not fit there with a step over, so the gap
# holds two tracks, not the pair. A fine gap's two lines stand two lanes' spacing apart, the step of spare left to the
# walls)
_w, _s, _sp = RE.fine_rules(RULES)
_R = array_at(1.1, 0.5, RULES)
check(f"1.1 mm, 0.5 mm balls: two tracks fit with less than a grid step ({RULES['grid']} mm) to spare -- the half-pitch "
      f"lattice", _R.m == 1 and not any(_R.gaps.values()), (_R.m, _R.gaps))
_R = array_at(1.1, 0.5, dict(RULES, grid=0.01))
check("1.1 mm, 0.5 mm balls on a 0.01 mm grid: a grid step to spare, the fine lattice between two balls",
      _R.m == 2 and _R.gaps[0] and _R.gaps[0][0] == 'mid', (_R.m, _R.gaps))
for _pr in (False, True):
    _R = array_at(1.27, 0.645, RULES, pairs=_pr)
    _g = _R.gaps[0]
    check(f"1.27 mm, 0.645 mm balls{', a bus with pairs' if _pr else ''}: two tracks with exactly a grid step to spare "
          f"-- the fine lattice, two lines two lanes' spacing apart"
          f"{' (no pair: it fits with less than a step over)' if _pr else ''}",
          _R.m == 2 and _g and _g[0] == 'mid' and _g[2] == 2 and _g[4:] == (False,) and abs(2 * _g[1] - _s) < 1e-9
          and _g[1] + RULES['grid'] <= _g[3] + 1e-4, (_R.m, _R.gaps))


def pair_walk(pitch, pad_d, tag):
    """a pair of two balls side by side, of nets of their own, on U1 built for a bus with pairs (its gaps' lines a
    pair's pitch apart where a gap holds it): laid coupled, then every bus lane laid again with leave to push"""
    import math
    with tempfile.TemporaryDirectory() as td:
        text, bus = board(pitch, pad_d)
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(text)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        by_name = {n.name: i for i, n in pcb.nets.items()}
        cen = lambda ref: tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in pcb.footprints[ref].pads]))   # noqa: E731
        bus_ids = {by_name[b] for b in bus}
        fp = pcb.footprints['U1']
        own = {int(p.pad_number): p for p in fp.pads if pcb.nets[p.net_id].name.startswith('U1_')}
        # (two balls side by side in a row, of nets of their own, two balls or more in from every side)
        i0 = next(i for i in sorted(own) if i + 1 in own and 2 <= i % NA < NA - 3 and 2 <= i // NA < NA - 2)
        pp, pn = own[i0], own[i0 + 1]
        R = RE.Array(pcb, 'U1', LAYERS, RULES, cen('U2'), pairs=True)
        bus_pads = {('U1', p.pad_number) for p in fp.pads if p.net_id in bus_ids} | {('U1', pp.pad_number), ('U1', pn.pad_number)}
        with contextlib.redirect_stdout(io.StringIO()):
            FL.prepare(R, pcb, LAYERS, RULES, bus_pads, {z.net_id for z in pcb.zones}, 1.0)
    pl = R.pad_layer
    inner = [l_ for l_ in LAYERS if l_ != pl]
    w, _s, sp = RE.fine_rules(RULES)
    check(f"{tag}the array built for pairs: its gaps' lines a pair's pitch apart ({sp:.4f} mm) on the pads' layer",
          R.m > 1 and R.gaps[0] and R.gaps[0][0] == 'mid' and R.gaps[0][4:] == (True,) and abs(2 * R.gaps[0][1] - sp) < 1e-9,
          R.gaps)
    bp, bn = R.ball[pp.pad_number], R.ball[pn.pad_number]
    st, why = FL.couple_starts(R, bp, bn, pl, [])
    check(f"{tag}two balls side by side may start coupled between them on the pads' layer",
          bool(st) and all(s_[0] == pl for s_ in st), why)
    flat = lambda L, p: ((p[0] * 31 + p[1] * 17) % 23) * 0.01      # noqa: E731
    got, mv = FL.couple(R, 'PP', 'PN', bp, bn, pp.net_id, pn.net_id, pl, [], flat, flat)
    check(f'{tag}the pair laid coupled', got is not None, mv)
    if got is None:
        return

    def legs_apart(rp, rn):
        """(the least distance from a point of P's track to N's track on its layer, the length of P's track that runs
        the pair's pitch from N's, P's track's whole length), mm -- the balls' own pad copper left out"""
        def poly(r):
            q, out = r['pts'], []
            for (La, a), (Lb, b) in zip(q, q[1:]):
                if La == Lb:
                    out.append((La, R.xy(a), R.xy(b)))
            return out

        def dseg(x, a, b):
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x[0] - a[0]) * dx + (x[1] - a[1]) * dy) / L2))
            return math.hypot(x[0] - a[0] - t * dx, x[1] - a[1] - t * dy)
        P, Nn = poly(rp), poly(rn)
        least, cpl, tot = 1e9, 0.0, 0.0
        for L, a, b in P:
            n_ = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.01))
            for k in range(n_):
                t = (k + 0.5) / n_
                x = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                if math.hypot(x[0] - R.xy(bp)[0], x[1] - R.xy(bp)[1]) <= pad_d / 2:
                    continue
                d = min((dseg(x, c, e) for L2, c, e in Nn if L2 == L), default=1e9)
                ln = math.hypot(b[0] - a[0], b[1] - a[1]) / n_
                tot += ln
                least = min(least, d)
                cpl += ln if abs(d - sp) <= 1e-6 else 0.0
        return least, cpl, tot
    least, cpl, tot = legs_apart(got['PP'], got['PN'])
    check(f"{tag}its legs never nearer than the pair's pitch, and coupled at it most of the way "
          f'(least {least:.4f} mm, {cpl:.2f} of {tot:.2f} mm coupled)', least >= sp - 1e-6 and cpl >= 0.6 * tot,
          (least, cpl, tot))
    for o_ in sorted(mv):
        FL.rip(R, o_)
    hold = FL.held_by(R, got['PP']) | FL.held_by(R, got['PN'])
    FL.put(R, 'PP', got['PP'])
    FL.put(R, 'PN', got['PN'])
    R.coupled.update(PP='PN', PN='PP')
    ok_, _cut = FL.settle(R, hold)
    check(f"{tag}the pair put: the compiled state stands as the dicts do, the kept sites under copper taken()'s, the "
          'state holds', ok_ and not R.lat.differs(R.ver, R.occ, R.vias)
          and R.lat.taken_of(R.ver, R.occ, R.vias, R.resv.match) == [s_ for s_ in R.resv.match if FL.taken(R, s_)]
          and not FL.audit(R), (ok_, FL.audit(R)[:2]))
    was = (R.routes['PP'], R.routes['PN'])
    # (every other lane priced to leave where the pair leaves: its cheapest way out is through the pair)
    ex_ = {tuple(got['PP']['exit']), tuple(got['PN']['exit'])}
    toward = lambda L, p: 0.0 if (L, p) in ex_ else 30.0      # noqa: E731
    n_laid, n_moved = 0, 0
    for p in fp.pads:
        if p.net_id not in bus_ids:
            continue
        name = pcb.nets[p.net_id].name
        FL.rip(R, name)
        r = FL.route(R, name, p, p.net_id, LAYERS, pl, inner, toward, set(), push=True)
        if r is None:
            continue
        mvd = FL.moved_by(R, name, r, LAYERS)
        n_moved += any(m_ in ('PP', 'PN') for m_ in mvd)
        sn = FL.state(R)
        for m_ in mvd:
            FL.rip(R, m_)
        hold = FL.held_by(R, r)
        FL.put(R, name, r)
        if FL.settle(R, hold)[0]:
            n_laid += 1
        else:
            FL.restore(R, sn)       # (through the gate, as the search lays a lane)
    check(f'{tag}a pair left coupled is never moved by another lane, laid with leave to push ({n_laid} lanes laid)',
          n_laid > 8 and n_moved == 0 and (R.routes.get('PP'), R.routes.get('PN')) == was, (n_laid, n_moved))
    check(f'{tag}audit: the state holds with the pair and the lanes laid round it', not FL.audit(R), FL.audit(R)[:2])


pair_walk(1.27, 0.6, '[pair 1.27 mm] ')
try:
    grid_router.LatticeState(4, 4, list(LAYERS), True, [], [(0.21, 0.1, 0.1)], (0.25, 0.25))
    check('the compiled state refuses the rule given for fewer layers than its array has', False)
except ValueError as e:
    check('the compiled state refuses the rule given for fewer layers than its array has', 'layers' in str(e), str(e))

print(f'{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
