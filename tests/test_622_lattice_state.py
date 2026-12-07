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
   holds the array (the via sites' test is the array's own; a kept search holds the sites asked, not the test).

The whole walk runs twice: on balls at a pitch where two lanes' tracks a step apart always clear (lattice_ends.nb_rules
asks nothing), and at one so fine that they clear only where neither is drawn off a via toward the other -- so 3 and 4
hold the compiled state to the Python's own answers where that rule keeps a via off a site and a lane off a point.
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


def run(pitch, pad_d, tag):
    """the walk on two arrays of balls `pad_d` across at `pitch`; the checks named with `tag`. Returns whether the
    rule for two tracks a step apart asked anything of the arrays (lattice_ends.nb_rules)"""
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
            R = RE.Array(pcb, ref, LAYERS, RULES, cen(other))
            bus_pads = {(ref, p.pad_number) for p in pcb.footprints[ref].pads if p.net_id in bus_ids}
            with contextlib.redirect_stdout(io.StringIO()):
                FL.prepare(R, pcb, LAYERS, RULES, bus_pads, plane_nets, 1.0)
            arrays[ref] = R
            lanes[ref] = [(pcb.nets[p.net_id].name, p) for p in pcb.footprints[ref].pads if p.net_id in bus_ids]
    nb_on = all(R_.nb for R_ in arrays.values())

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
                                        list(R.vnear), R.step, [0.0 for _L in lay], FL.RING, FL.SOFT, FL.RIP, FL.SITEC,
                                        FL.VIA, FL.INPAD, FL.PAT, FL.pat_site(R, ball), FL.VIA_BESIDE, exit_cost,
                                        [R.nb[L_] for L_ in LAYERS] if R.nb else [], (R.hx, R.hy))
        if got is None:
            return None
        cost, pts, via, (xl, xi, xj) = got
        return {'cost': cost, 'pts': [(lay[li], (i, j)) for li, i, j in pts], 'via': via, 'exit': (lay[xl], (xi, xj))}

    rng = random.Random(622)
    n = {'state': 0, 'left': 0, 'taken': 0, 'route': 0, 'steps': 0, 'cut': 0, 'laid': 0, 'again': 0}
    bad = {k: [] for k in ('state', 'left', 'taken', 'route')}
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
        if R.lat.taken_of(R.ver, R.occ, R.vias, R.resv.match) != [s for s in R.resv.match if FL.taken(R, s)]:
            bad['taken'].append(where)
        n['taken'] += 1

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
        for m_ in FL.moved_by(R, name, r, LAYERS):
            FL.rip(R, m_)
        hold = FL.held_by(R, r)
        FL.put(R, name, r)
        n['laid'] += 1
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
    return nb_on


# (0.8 mm pitch: two tracks a step apart clear whatever the vias; 0.5 mm: they clear only where neither is drawn off a
# via toward the other)
check('0.8 mm: the rule for two tracks a step apart asks nothing', not run(0.8, 0.4, '[0.8 mm] '))
check('0.5 mm: the rule for two tracks a step apart asks of both arrays', run(0.5, 0.3, '[0.5 mm] '))
try:
    grid_router.LatticeState(4, 4, list(LAYERS), True, [], [(0.21, 0.1, 0.1)], (0.25, 0.25))
    check('the compiled state refuses the rule given for fewer layers than its array has', False)
except ValueError as e:
    check('the compiled state refuses the rule given for fewer layers than its array has', 'layers' in str(e), str(e))

print(f'{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
