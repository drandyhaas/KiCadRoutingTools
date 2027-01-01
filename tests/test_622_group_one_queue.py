#!/usr/bin/env python3
"""Two buses off one array, each to a connector of its own, laid in one queue (awx/lattice_ends.solve_group, one_sides.search_group).

  python3 tests/test_622_group_one_queue.py

The array in the middle, one connector far to its east, the other close on its west, so that the middle of the two parts lies east of the array.
1. both buses' lanes stand in the one search, and every net has both its ends;
2. each bus's lanes leave the array by the face that looks at its own connector, not by one turned from the middle of all the parts;
3. each bus's plan is its own frame's, and the ends of the one are no worse for the other: no lane of either has more than a via at an end;
4. the part of the one is a third part to the lanes of the other: what stands on its lattice is in their way;
5. a strap resistor's pad on a lane's net -- one under the array on the other face, one in the open between two parts -- hangs on its lane: a party, drawn joined
   to one of the lane's pins, its via and its track in the field's worth, no price beside that on an end with no via;
6. a differential pair in each bus, one by its net class and one by its nets' names: a party each, as far apart as its own bus says;
7. a pad far off every part gets no track: its lane keeps a way out;
8. a net between the two connectors, none of the array's (a pair's two as near each other as their class asks): where the two stand so near that their lattices lie over each other, a lane of its own in the same queue,
   drawn whole from pin to pin, clear of all else; a couple of such nets side by side;
9. laid again with a place ruled out since: the search goes on from the ways it left, and only those that lost theirs, and what hangs on them, are laid again; briefly (in as many
   placings as there are lanes) alike where that is enough, and where it is not nothing is handed back;
10. every track of the field, whoever's, runs in one of the eight directions;
11. THE BOARD READ ONCE FOR EVERY START (lattice_group.Forks): each start searched by a copy of the process that read it ends as it does where it reads the board itself, the best
    one's state stands on the arrays afterwards, each one's console is its own; the best one is searched once more, by a copy told of it, where two lanes of two buses cross on its field
    with no room for a dive; a copy that fails is named with its console, and never comes back into the step;
12. WHAT IS THE SAME IN ALL THE STARTS STANDS ONCE: the two buses read the board between the parts once for both; the starts one at a time, two or four, end alike to the last place; and
    a copy that writes to a table all of them read ends by an error that says so, with nobody's numbers changed;
13. LAID ONCE MORE FROM THE NEXT BEST START (group_ends.py --after=the folder of the lay before): nothing is searched, the field is that of the best start that the first lay did not lay, every net with
    both its ends, its worth what its own search had found; a start that leaves more that must not be than the one laid is none to go on with;
14. WHICH START IS LAID, ON TWO LAYERS: the one that will cost the fewest vias, counted (one_sides.worth): those at its ends, one for each lane whose two ends stand on two layers, and one for each two
    lanes out of order on one layer, whether of one bus or of two; nothing for a run beside small parts, which the lanes' route has no price for there. By what the search pays to lead a lane somewhere
    the starts stood in the wrong order for one pair of laid boards in three. Over more layers the search's prices stand.
"""
import contextlib
import io
import json
import math
import os
import pickle
import subprocess
import sys
import tempfile
import traceback

os.environ['VECLIB_MAXIMUM_THREADS'] = '1'         # (before a library is loaded: 11 makes copies of this process, lattice_group.may_fork)
try:
    import ortools  # noqa: F401  (the group's ends import CP-SAT)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), AWX]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402
from check_connected import check_net_connectivity  # noqa: E402
from check_drc import run_drc  # noqa: E402
import eight_ways  # noqa: E402
import lane_ways  # noqa: E402
import numpy as np  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP = 12, 0.4                      # a connector: ROWS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.23, 2.71
UX, UY, X_OF = 18.0, 15.0, {'J1': 33.0, 'J2': 9.0}
# net -> (its ball (column, row) of the array, its connector, its pin (row 0: the near one, its place in the row))
BUS = {'A0': ((5, 1), 'J1', (0, 3)), 'A1': ((5, 2), 'J1', (0, 5)), 'A2': ((4, 3), 'J1', (0, 7)), 'A3': ((5, 4), 'J1', (1, 8)),
       'B0': ((0, 1), 'J2', (0, 3)), 'B1': ((0, 2), 'J2', (0, 5)), 'B2': ((1, 3), 'J2', (0, 7)), 'B3': ((0, 4), 'J2', (1, 8))}
# (a strap resistor's pads on the lanes' nets: (x, y, layer))
STRAP = {'R1': (UX + 0.8, UY - 0.8, 'B.Cu', 'A1'), 'R2': (12.6, 15.6, 'F.Cu', 'B2')}
FAR = {'TP1': (UX, 28.6, 'F.Cu', 'A3')}           # (a test point far off every part, on a lane's net)
# (with a differential pair in each: the one's by its net class, 0.35 apart, the other's by its nets' names, as far apart as the run's tracks need)
PAIRS = {'P': ('A_P_1', 'A_N_1'), 'Q': ('B_P', 'B_N')}
WITH = {**{nm: BUS[nm] for nm in ('A0', 'A3', 'B0', 'B3')}, 'A_P_1': ((5, 2), 'J1', (0, 5)), 'A_N_1': ((5, 3), 'J1', (0, 6)), 'B_P': ((0, 2), 'J2', (0, 5)), 'B_N': ((0, 3), 'J2', (0, 6))}
# (two single nets and a pair from the one connector to the other, no ball's: name -> its pin there, its pin here)
ACROSS = {'C0': ((1, 10), (0, 10)), 'D_P': ((1, 1), (0, 1)), 'D_N': ((1, 2), (0, 2))}
PROJECT = {'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'diff_pair_gap': 0.13, 'diff_pair_width': 0.1},
                                        {'name': 'DP', 'clearance': 0.1, 'track_width': 0.1, 'diff_pair_gap': 0.25, 'diff_pair_width': 0.1}],
                            'netclass_patterns': [{'netclass': 'DP', 'pattern': nm} for nm in PAIRS['P']]}}
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2', '--via-size', '0.45']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def straight(fld):
    """(whether every track on `fld` runs in one of the eight directions, those that do not)"""
    off = [(fld.nets[s.net_id].name, s.layer, *(round(v, 3) for v in (s.start_x, s.start_y, s.end_x, s.end_y))) for s in fld.segments if not s.graphic
           if not eight_ways.straight((s.start_x, s.start_y), (s.end_x, s.end_y), 1e-3)]
    return bool(fld.segments) and not off, off[:4]


def board(BUS=BUS, across={}, X_OF=X_OF):
    num = {nm: i + 1 for i, nm in enumerate([*BUS, *across])}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    ball_net = {b: nm for nm, (b, _j, _p) in BUS.items()}
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(r - (N - 1) / 2) * PITCH:.3f}) '
        f'(size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") {net(ball_net.get((c, r)))})' for r in range(N) for c in range(N))

    def conn(ref):
        pin_net, out = {p: nm for nm, (_b, j, p) in BUS.items() if j == ref}, 1 if X_OF[ref] > UX else -1
        pin_net.update({ps[ref != 'J1']: nm for nm, ps in across.items()})
        pins = '\n'.join(
            f'    (pad "{2 * i + 1 + row}" smd rect (at {out * (-1 if row == 0 else 1) * ROW_GAP / 2:.3f} {(i - (ROWS - 1) / 2) * RP:.3f}) '
            f'(size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask" "B.Paste") {net(pin_net.get((row, i)))})' for row in (0, 1) for i in range(ROWS))
        return f"""  (footprint "t:CONN" (layer "B.Cu") (at {X_OF[ref]} {UY})
    (property "Reference" "{ref}" (at 0 -4) (layer "B.SilkS"))
{pins}
  )"""
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    straps = '\n'.join(f'''  (footprint "t:R" (layer "{L}") (at {x} {y}) (property "Reference" "{ref}" (at 0 -1) (layer "{L[0]}.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "{L}" "{L[0]}.Mask") {net(nm)}))''' for ref, (x, y, L, nm) in {**STRAP, **FAR}.items() if nm in num)
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at {UX} {UY})
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{balls}
  )
{conn('J1')}
{conn('J2')}
{straps}
  (gr_rect (start 0 0) (end 44 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, what, want):
    """a step of the bus step run as it runs it: its exit 0 and the file it must leave, else a BROKEN TEST. (what it said)"""
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8', errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {what} left no result (exit {r.returncode})\n' + ((r.stdout or '') + (r.stderr or ''))[-2500:])
    evidence(want, what)
    return r.stdout or ''


def env_():
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    return {**env, 'ROUTE_LAYERS': 'F.Cu,B.Cu,In1.Cu,In2.Cu', 'KRT_NO_PCBNEW': '1', 'PYTHONDONTWRITEBYTECODE': '1'}


def group(td, text, project=None):
    """the two buses' capture and their group's ends: (what its searches said, group.json's plans, its folder)"""
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(text)
    if project:
        with open(inp[:-3] + 'pro', 'w') as fh:
            json.dump(project, fh)
    env = env_()
    for j in X_OF:
        step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, f'{j}.kicad_pcb'), '--src', 'U1', '--dest', j, '--json-out', os.path.join(td, f'{j}.json'), '--inproc'] + RULE, {**env, 'ENDS_CAPTURE': caps},
             f'the capture of the bus to {j}', os.path.join(caps, f'{j}.ends.pkl'))
    step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends', os.path.join(grp, 'group.json'))
    said = ''.join(open(os.path.join(grp, 'starts', f), encoding='utf-8').read() for f in sorted(os.listdir(os.path.join(grp, 'starts'))) if f.endswith('.log'))
    with open(os.path.join(grp, 'group.json')) as fh:
        plans = {j: b['plan'] for j, b in json.load(fh)['buses'].items()}
    return said, plans, grp, caps, inp


with tempfile.TemporaryDirectory() as td:
    said, plans, grp, caps, inp = group(td, board())
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        fld = parse_kicad_pcb(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the group\'s field'))
    check('1. both buses\' lanes stand in the one search', f'ONE SEARCH: {len(BUS)} lanes' in said, said[-600:])
    ends = {nm: p['ends'][nm] for p in plans.values() for nm in p['ends']}
    check('1. ...and every net has both its ends', sorted(plans) == sorted(X_OF) and sorted(ends) == sorted(BUS) and all(len(e) == 2 for e in ends.values()), (sorted(plans), sorted(ends)))
    # ---- 13
    import lattice_group as LG
    seen = {i: json.load(open(os.path.join(grp, 'starts', f'{i}.json')))[str(i)] for i in range(4)}
    first, left = LG.best_of(seen), LG.starts_left(grp)
    check('13. the lay says which start it laid; the others are there to go on with', json.load(open(os.path.join(grp, 'starts', 'laid.json'))) == [first]
          and left == {i: w for i, w in seen.items() if i != first and w[0] <= seen[first][0]} and left, (first, seen, left))
    two, nxt = os.path.join(td, 'group2'), LG.best_of(left)
    told = step([os.path.join(AWX, 'group_ends.py'), caps, two, f'--board={inp}', f'--after={grp}'], env_(), 'the second lay', os.path.join(two, 'group.json'))
    ends2 = {nm: p['ends'][nm] for b in json.load(open(os.path.join(two, 'group.json')))['buses'].values() for p in [b['plan']] for nm in p['ends']}
    check('13. the next best start laid, nothing searched, every net with both its ends', f'START {nxt} (' in told and 'did not lay' in told and 'searched 4 at once' not in told
          and sorted(ends2) == sorted(BUS) and all(len(e) == 2 for e in ends2.values()) and json.load(open(os.path.join(two, 'starts', 'laid.json'))) == [nxt], told[-1500:])
    check('13. ...and it is none of those left for a lay after it', json.load(open(os.path.join(grp, 'starts', 'laid.json'))) == sorted([first, nxt]) and nxt not in LG.starts_left(grp) and set(LG.starts_left(grp)) == set(left) - {nxt}, LG.starts_left(grp))
    check('13. ...its worth what its own search had found', 'IS NOT AS ITS OWN PROCESS FOUND IT' not in told and str(tuple(seen[nxt][:3])) in told, (seen[nxt], told[-900:]))
    with open(os.path.join(grp, 'starts', f'{nxt}.json'), 'w') as fh:
        json.dump({str(nxt): [seen[first][0] + 1, *seen[nxt][1:]]}, fh)
    with open(os.path.join(grp, 'starts', 'laid.json'), 'w') as fh:
        json.dump([first], fh)
    check('13. a start that leaves more that must not be than the one laid is none to go on with', nxt not in LG.starts_left(grp) and LG.starts_left(os.path.join(td, 'nowhere')) == {})
    # (by the copper on the board, no frame in it: how far out of the array each net's tracks reach on either side of it)
    half = (N - 1) / 2 * PITCH
    out = {nm: [max((d * (x - UX) - half for s in fld.segments if fld.nets[s.net_id].name == nm for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))
                     if abs(x - UX) < half + 1.5 and abs(y - UY) < half + 1.5), default=-9.0) for d in (1, -1)] for nm in BUS}
    wrong = {nm: [round(v, 2) for v in o] for nm, o in out.items() if (o[0] > 0.2) != (BUS[nm][1] == 'J1') or (o[1] > 0.2) != (BUS[nm][1] == 'J2')}
    check('2. each lane leaves the array by the face that looks at its own connector', not wrong, wrong)
    n = {nm: sum(fld.nets[v.net_id].name == nm for v in fld.vias) for nm in BUS}
    check('3. no lane has more than a via at an end', max(n.values()) <= 2 and sum(n.values()) <= 2 * len(BUS), n)

    by = {p.component_ref + '.' + p.pad_number: p for f in fld.footprints.values() for p in f.pads}
    joined = {}
    for ref, (_x, _y, _L, nm) in STRAP.items():
        nid = next(i for i, q in fld.nets.items() if q.name == nm)
        (c, r_), j, (row, i) = BUS[nm]
        joined[ref] = [check_net_connectivity(nid, [q for q in fld.segments if q.net_id == nid], [v for v in fld.vias if v.net_id == nid], [by[ref + '.1'], by[pin]], [],
                                              pcb_data=fld)['connected'] for pin in (f'U1.{chr(65 + r_)}{c + 1}', f'{j}.{2 * i + 1 + row}')]
    check('5. each strap\'s pad is joined to a pin of its lane by the copper as drawn', all(any(v) for v in joined.values()), joined)

    # (the search itself, in this process: what each bus's lanes read of the other's part)
    import awx_settings
    import lattice_ends as FL
    import lattice_group as LG
    import one_sides as SI
    cap = {j: pickle.load(open(os.path.join(caps, f'{j}.ends.pkl'), 'rb')) for j in X_OF}
    e = cap['J1']['env']
    rules = {k: float(v) for k, v in (kv.split('=', 1) for kv in e['AWX_RULES'].split()) if k != 'pairs'}
    kept, one_queue = [], SI.search_group
    SI.search_group = lambda xs, *more: (kept.append((xs, [set(x.pull) for x in xs])), one_queue(xs, *more))[1]
    with contextlib.redirect_stdout(io.StringIO()), awx_settings.given(e):
        import rules as RU
        RU.install_defaults()
        FL.solve_group(cap, parse_kicad_pcb(inp), rules, e['ROUTE_LAYERS'].split(','))
    Q = SI.LAST
    third = {j: ([t[0].name for t in g.passing.sides], sorted(g.passing.W.W.boxes)) for j in X_OF for g in [next(Q.gap_of[nm] for nm in BUS if BUS[nm][1] == j)]}
    check('4. each bus\'s lanes have the other\'s part as a third part', third == {'J1': (['J2'], ['J1', 'J2', 'U1']), 'J2': (['J1'], ['J1', 'J2', 'U1'])}, third)
    own_ = [lane_ways.Ways(x.lane_ways.beside, x.lane_ways.boxes, x.lane_ways.body, x.lane_ways.own, x.lane_ways.shut, x.lane_ways.lanes) for x in kept[-1][0]]
    check('12. what stands between the parts is read once for both buses, and says what each would read for itself', len({id(x.lane_ways) for x in kept[-1][0]}) == 1 and len(kept[-1][0]) == 2
          and all(np.array_equal(o.between(w.src, w.P, w.to, w.Q, w.marks).length(L, r), w.length(L, r)) for o, x in zip(own_, kept[-1][0]) for _r, _o, w, _a in x.way_to.values()
                  for L in x.layers for r in (False, True)), [id(x.lane_ways) for x in kept[-1][0]])
    hang = {k[1]: a.lane for k, a in Q.others.items() if isinstance(a, SI.OS.Hang) and Q.way.get(k) is not None}
    out = {k[1]: (a.lane, Q.own(k)) for k, a in Q.others.items() if isinstance(a, SI.OS.Out) and Q.way.get(k) is not None}
    hang = {k: v for k, v in hang.items() if k not in out}
    check('5. ...each a party of the one search, on its own lane', hang == {'R1.1': 'A1', 'R2.1': 'B2'}, hang)
    check('7. a pad far off every part has no track of the search\'s: its lane keeps a way out, and nothing of its price is the way beyond', sorted(out) == ['A3'] and out['A3'][0] == 'A3'
          and 0.0 <= out['A3'][1] < 4.0 and not any(t[0].startswith('TP1') for x in kept[-1][0] for R in x.Rs for t in R.told[1]), out)
    xs, was = kept[-1]
    at = {k: Q.way['pad', k][8] for k in hang}
    hung = {k: (s_.rows[r_], divmod(c_, s_.nj)) in s_.R.routes[hang[k]]['hung'] for k, (s_, r_, c_) in at.items()}
    check('5. ...and where it hangs is said of its lane\'s end (near_trim keeps that point)', hung and all(hung.values()), (hung, at))
    check('5. ...the price a pad on another layer puts on an end with no via is not asked beside it', any(('A1', 0) in p for p in was) and not any(('A1', 0) in x.pull for x in xs), was)
    w, told = SI.worth_of(xs)[0], {R.ref: R.told for x in xs for R in x.Rs}
    own = sum(Q.way['pad', k][2] is not None for k in hang)
    mm = 2 * sum(Q.own(('pad', k)) for k in hang) - 2 * own          # (a millimetre is half a via; the search's to the pad's rim, the worth's to its middle)
    for x in xs:
        for R in x.Rs:
            R.told = (R.told[0], [t for t in R.told[1] if not isinstance(t[5], tuple)], R.told[2], *R.told[3:])
    w0 = SI.worth_of(xs)[0]
    for x in xs:
        x.Bs[0].loose = ['R1.1'] if 'A1' in x.legs else []
    w1 = SI.worth_of(xs)[0]
    held_ = [(R, FL.state(R)) for x in xs for R in x.Rs]
    for x in xs:
        x.Bs[0].loose = []
    for R, s_ in held_:
        FL.restore(R, s_)
    check('5. ...told in the arrays\' state: put on them again it is worth the same (the best start\'s was searched a second time)', SI.worth_of(xs)[0] == w1, (SI.worth_of(xs)[0], w1))
    check('5. ...its via and its track count in the worth, one that hangs on nothing as what must not be', w[1] - w0[1] == own and mm - 0.02 < w[3] - w0[3] < mm + 0.71 and mm > 0.1
          and w1[0] == w0[0] + 1, (w, w0, w1, own, mm))
    # (a net between two of the parts with no way: said with the lanes, and not once more at its ball)
    R = xs[0].Bs[0]
    R.others['#0.none'] = 0, []
    twice = SI.worth_of(xs)[0]
    SI.without_way(xs)
    once = SI.worth_of(xs)[0]
    del R.others['#0.none']
    SI.without_way(xs)
    check('5. ...another net that the search has left with no way counts once, with the lanes, not again at its ball', (twice[0], once, SI.worth_of(xs)[0]) == (w1[0] + 1, w1, w1), (twice, once, w1))
    # (the price of room is no round number: added one by one, two orders of the legs came out a last digit apart)
    x_, sums = xs[0], set()
    legs, ways_ = x_.legs, dict(x_.way_to)
    x_.way_to.update((r_, (run_, {L: c_ + (1 + np.arange(c_.size).reshape(c_.shape) % 7) / 10 for L, c_ in cost_.items()}, *more_)) for r_, (run_, cost_, *more_) in ways_.items())
    for n in range(len(legs)):
        x_.legs = [*legs[n:], *legs[:n]]
        sums.add(SI.worth_of(xs)[0][1])
    x_.legs = legs
    x_.way_to.update(ways_)
    check('5. ...the same to the last digit whatever order its legs stand in: the process that forks its starts has them in another than a start\'s own copy', len(legs) > 3 and len(sums) == 1, sums)
    # (the way each lane was laid is said at its end, and two lanes of two buses meet by those ways, not by the shortest there are)
    far = {l: x.dst_of[l].routes[l] for x in xs for l in x.legs}
    laid = {l: {L: [tuple(map(float, q)) for q in pts] for L, pts in Q.between(l, Q.way[l])} for l in far}
    check('8. each lane\'s end says by which way it was laid', all(far[l].get('way') == laid[l] and laid[l] for l in far), {l: r.get('way') for l, r in far.items()})
    (a_, b_), were = ([next(l for l in x.legs) for x in xs], {})
    for l, line in ((a_, [(0.0, 0.0), (9.0, 9.0)]), (b_, [(0.0, 9.0), (9.0, 0.0)])):
        were[l] = far[l]['way']
        far[l]['way'] = {L: line for L in xs[0].layers}
    w2 = SI.worth_of(xs)[0]
    far[b_]['way'] = {L: [(0.0, 9.0), (-9.0, 0.0)] for L in xs[0].layers}
    w3 = SI.worth_of(xs)[0]
    one = far[a_]['exit'][0] == far[b_]['exit'][0]
    check('8. ...and the field is worth what those ways owe where they meet', w3[2] == 0 and w2[2] == int(one) and (w2[1] > w3[1] or w2[0] > w3[0]) == one, (w2, w3, one))
    for l, v in were.items():
        far[l]['way'] = v

    class Past:
        """the ways to a part, `n` groups of small parts beside each of them on its layer"""
        def __init__(self, W, n):
            self.W, self.n = W, n

        def __getattr__(self, name):
            return getattr(self.W, name)

        def passes(self, L):
            return np.full(np.shape(self.W.length(L)), self.n)

    def read_on(layers, n=0):
        """the field's worth as one of the `layers`' number, `n` groups of small parts beside every way"""
        were_ = [(x.layers, dict(x.way_to)) for x in xs]
        for x, (_all, to) in zip(xs, were_):
            x.layers = layers
            x.way_to.update({r: (run_, SI.priced(x, Past(W_, n))[1], Past(W_, n), at_) for r, (run_, _cost, W_, at_) in to.items()})
        try:
            return SI.worth_of(xs)[0]
        finally:
            for x, (all_, to) in zip(xs, were_):
                x.layers = all_
                x.way_to.update(to)

    four = xs[0].layers
    two, w4 = four[:2], read_on(four)
    w = read_on(two)
    lanes_ = sum(len(x.legs) for x in xs)
    ends = sum((a['via'] is not None) + (far[l]['via'] is not None) + (a['exit'][0] != far[l]['exit'][0]) for x in xs for l in x.legs for a in (x.A.routes[l],))
    hung_, late_ = (sum(n) for n in zip(*((sum(t[4] is not None for t in R.told[1] if isinstance(t[5], tuple)), len(getattr(R, 'later', ()))) for x in xs for R in x.Rs)))
    check('14. on two layers a field is worth its vias: at its ends and at the pads that hang on its lanes, one for each pair out of order, two for a pad left to a later step', ends > 0
          and abs(w[1] - ends - hung_ - w[2] - 2 * late_) < 1e-9, (w, ends, hung_, late_))
    check('14. ...a run beside small parts nothing, as the lanes\' route has it there; over four layers its two vias a lane', read_on(two, 1) == w and len(four) == 4
          and abs(read_on(four, 1)[1] - w4[1] - 2 * lanes_) < 1e-9, (w, read_on(two, 1), w4, read_on(four, 1), lanes_))
    on_ = {l: on for x in xs for l, (on, _free) in SI.between(x, {k: n_ for y in xs for k, n_ in y.nid.items()}).items()}
    pair_ = next(((l, m) for x in xs for l in x.legs for m in x.legs if l < m and set(on_[l]) & set(on_[m]) and far[l]['exit'][0] == far[m]['exit'][0]), None)
    if pair_ is None:
        raise SystemExit(f'BROKEN TEST: no two lanes of one bus on one layer: {on_}')
    l, m = pair_
    far[l]['exit'], far[m]['exit'] = far[m]['exit'], far[l]['exit']
    w5 = read_on(two)
    far[l]['exit'], far[m]['exit'] = far[m]['exit'], far[l]['exit']
    check('14. ...two lanes of one bus that come in at each other\'s places: a via more for each pair then out of order', w5[2] > w[2] and abs(w5[1] - w[1] - (w5[2] - w[2])) < 1e-9, (w, w5))
    seen_ = {0: [0, 60.0, 2, 900.0], 1: [0, 58.0, 9, 950.0], 2: [1, 40.0, 0, 800.0], 3: [0, 58.0, 9, 951.0]}
    check('14. ...and the start with the fewest is laid, but none that leaves more that must not be', LG.best_of(seen_) == 1 and LG.best_of({k: v for k, v in seen_.items() if k != 1}) == 3, LG.best_of(seen_))

with tempfile.TemporaryDirectory() as td:
    said, plans, grp, caps, inp = group(td, board(WITH), PROJECT)
    cap = {j: pickle.load(open(os.path.join(caps, f'{j}.ends.pkl'), 'rb')) for j in X_OF}
    e, bp = cap['J1']['env'], parse_kicad_pcb(inp)
    rules = {k: float(v) for k, v in (kv.split('=', 1) for kv in e['AWX_RULES'].split()) if k != 'pairs'}
    out = io.StringIO()
    with contextlib.redirect_stdout(out), awx_settings.given(e):
        RU.install_defaults()
        lay = lambda **kw: FL.solve_group(cap, bp, rules, e['ROUTE_LAYERS'].split(','), **kw)           # noqa: E731
        Rs, w0, _own = lay()
        was, st = dict(SI.LAST.way), pickle.loads(pickle.dumps(tuple(FL.state(R) for R in Rs)))
        _Rs, w1, _own = lay(prev=st)
        same = {k for k, w in SI.LAST.way.items() if w is not None and (w[:2], w[4]) == (was[k][:2], was[k][4])}, len(was)
        real, called = SI.without_way, []
        SI.without_way = lambda xs: called.append([len(R.routes) for x in xs for R in x.Rs]) or real(xs)
        put_on = lay(laid=st)[1]
        SI.without_way = real
        # (the place of one lane's via at the array ruled out)
        k, i, v = next((k, i, v) for k, w in sorted(was.items(), key=str) if k in SI.LAST.lanes for i, (_pts, v) in enumerate(w[2]) if v is not None)
        at = SI.LAST.lanes[k].ends[i][0].xy(int(v))
        _Rs, w2, _own = lay(prev=st, ban={(round(at[0], 4), round(at[1], 4)): 0})
        now = SI.LAST.way
        Rb, wb, _own = lay(prev=st, ban={(round(at[0], 4), round(at[1], 4)): 0}, brief=True)
        brief = Rb[0].settled, wb, {k_: (w[:2], w[4]) for k_, w in SI.LAST.way.items() if w is not None}, {k_: (w[:2], w[4]) for k_, w in now.items() if w is not None}
        Rn, wn, _own = lay(prev=st, ban={(round(float(q[0]), 4), round(float(q[1]), 4)): 0 for s_ in SI.LAST.sides for q in map(s_.xy, range(s_.n))}, brief=True)
        none = Rn[0].settled, wn
    check('11. a state put on the arrays is worth what the search that found it said, the nets it left with no way read off it too (counted at each of their balls, a start was searched twice)',
          tuple(put_on) == tuple(w0) and len(called) == 1 and min(called[0]) > 0, (w0, put_on, called))
    if LG.may_fork(True):
        with contextlib.redirect_stdout(io.StringIO()), awx_settings.given(e):
            alone = {}
            for s_ in range(LG.STARTS_AT_ONCE):
                Rs, w_, _own = lay(start=s_)
                alone[s_] = list(w_), repr([sorted(R.routes.items()) for R in Rs])
            its = [None]            # (the copies at work, for what stands in for a piece of the search in one of them)

            def by_copies():
                forks = its[0] = LG.Forks(td)
                try:
                    Rs, w_, _own = lay(forks=forks)
                    if forks.mine is not None:
                        print(repr([sorted(R.routes.items()) for R in Rs]))
                        sys.stdout = sys.__stdout__
                        print(f'start {forks.mine} by a copy' + (', told' if SI.OS.Search.dives_told else ''), flush=True)
                        forks.done(w_, tuple(FL.state(R) for R in Rs), Rs[0].no_room)
                except BaseException:
                    if forks.mine is not None:
                        traceback.print_exc()
                        os._exit(1)
                    raise
                return forks, Rs, w_
            forks, Rs, w_ = by_copies()
        best = min(alone, key=lambda s_: (tuple(alone[s_][0]), s_))
        check('11. each start searched by a copy of the process that read the board is worth what it is where it reads the board itself, and more than one was',
              forks.seen == {s_: v_[0] for s_, v_ in alone.items()} and len(alone) == 4, (forks.seen, alone))
        check('11. ...the best one\'s ways stand on the arrays, exactly', forks.chosen == best and list(w_) == alone[best][0] and repr([sorted(R.routes.items()) for R in Rs]) == alone[best][1], (forks.chosen, best))
        check('11. ...each one\'s console is its own', all(open(os.path.join(td, 'starts', f'{s_}.log')).read().startswith(f'start {s_} by a copy') for s_ in alone),
              {s_: open(os.path.join(td, 'starts', f'{s_}.log')).read()[:80] for s_ in alone})
        no_room, SI.OS.Search.no_room = SI.OS.Search.no_room, lambda self: [] if its[0].mine != best or self.dives_told else ['one', 'other']
        with contextlib.redirect_stdout(io.StringIO()), awx_settings.given(e):
            told = by_copies()[0]
        SI.OS.Search.no_room = no_room
        logs = {s_: open(os.path.join(td, 'starts', f'{s_}.log')).read() for s_ in alone}
        check('11. ...the best one alone is searched once more, told of a crossing with no room for a dive on its field', logs == {
              s_: f'start {s_} by a copy\n' + f'start {s_} by a copy, told\n' * (s_ == best) for s_ in alone} and {s_: v_ for s_, v_ in told.seen.items() if s_ != best} == {
              s_: v_[0] for s_, v_ in alone.items() if s_ != best} and told.chosen == LG.best_of(told.seen) and not SI.OS.Search.dives_told, (told.seen, logs))
        # (one at a time, two; then one of the four writes to a table of all)
        their, at_once, run = [], LG.Forks.at_once, SI.OS.Search.run
        for many in (1, 2):
            LG.Forks.at_once = staticmethod(lambda n, many=many: min(n, many))
            with contextlib.redirect_stdout(io.StringIO()), awx_settings.given(e):
                f_, Rs_, wf = by_copies()
            their.append((f_.seen == forks.seen, f_.chosen == best, list(wf) == list(w_), repr([sorted(R.routes.items()) for R in Rs_]) == alone[best][1]))
        check('12. ...one at a time, or two, they end as four at once do', all(all(v) for v in their), their)
        # (thought one at a time; and one more each time those that run leave room for it, or none do)
        settled, left, their = LG.Forks.SETTLED, LG.held.left, []
        LG.Forks.at_once, LG.Forks.SETTLED = staticmethod(lambda n: 1), 0.0
        for room in (1 << 50, 0):
            beside = []
            LG.held.left = lambda copies=(), room=room, beside=beside: beside.append(len(copies)) or room
            with contextlib.redirect_stdout(io.StringIO()), awx_settings.given(e):
                f_, Rs_, _w = by_copies()
            their.append((f_.seen == forks.seen, f_.chosen == best, max(beside)))
        LG.Forks.at_once, LG.Forks.SETTLED, LG.held.left = staticmethod(at_once), settled, left
        check('12. ...and one is begun beside those that run as soon as what they hold leaves room for it, not before', their == [(True, True, LG.STARTS_AT_ONCE - 1), (True, True, 1)], their)

        def spoilt(self, *a_):
            if its[0].mine == 0:
                next(g for g in self.gap_of.values() if g.passing is not None).passing.W.length('B.Cu')[0, 0] = 0.0
            return run(self, *a_)
        SI.OS.Search.run = spoilt
        with contextlib.redirect_stdout(io.StringIO()) as told, awx_settings.given(e):
            f_, _Rs, _w = by_copies()
        SI.OS.Search.run = run
        line = [ln for ln in told.getvalue().splitlines() if ln.startswith('group ends: START ')]
        check('12. ...a copy that writes to a table they all read ends by an error that says so, the others as ever', len(line) == 1 and 'START 0 ' in line[0] and 'read-only' in line[0]
              and f_.seen == {s_: v for s_, v in forks.seen.items() if s_}, (line, f_.seen, forks.seen))
        for every in (False, True):
            with contextlib.redirect_stdout(io.StringIO()) as told:
                bad, said_ = LG.Forks(td), None
                try:
                    if bad.go() is not None:
                        print('no room left', file=sys.__stdout__, flush=True)
                        os._exit(3 if every or bad.mine == 2 else 0)
                except SystemExit as err:
                    said_ = str(err)
            lines = [ln for ln in told.getvalue().splitlines() if ln.startswith('group ends: START 2 ')]
            if every:
                check('11. ...every one of them, and there are no ends: the group ends so', said_ is not None and 'every start ended by an error' in said_ and not bad.seen, (said_, bad.seen))
                continue
            check('11. ...one that ends by an error is named, with what it said last and its console, and the best of the others is taken', said_ is None and sorted(bad.seen) == [0, 1, 3]
                  and bad.chosen == min((0, 1, 3), key=lambda s_: (tuple(alone[s_][0]), s_)) and len(lines) == 1 and all(t_ in lines[0] for t_ in ('(3)', 'no room left', '2.log')), (said_, bad.seen, lines))
    text = out.getvalue()
    check('9. nothing changed: every way as it was, and nobody asked again', same[0] == set(was) and w1[:3] == w0[:3] and 'went on from the field before: 0 of' in text, (same, w0, w1, [ln for ln in text.splitlines() if 'went on' in ln]))
    moved = {q for q, w in now.items() if w is None or was[q] is None or (w[1], w[4], w[2]) != (was[q][1], was[q][4], was[q][2])}
    check('9. ...briefly alike', brief[0] and list(brief[1]) == list(w2) and brief[2] == brief[3], (brief[:2], w2))
    check('9. ...no via anywhere: not settled in so many, and nothing handed back', none == (False, None), none)
    check('9. a lane\'s via ruled out: that lane laid again by another place, all still laid, few others moved', w2[0] == 0 and k in moved and now[k][2][i][1] != v and len(moved) <= len(was) // 2, (w2, k, moved))

with tempfile.TemporaryDirectory() as td:
    said, plans, _grp, _caps, _inp = group(td, board(WITH), PROJECT)
    seen = [ln for ln in said.splitlines() if 'ONE SEARCH:' in ln and 'of them pairs' in ln]
    check('6. a pair in each bus: one party each', bool(seen) and all(f'{len(WITH) - 2} lanes (2 of them pairs)' in ln for ln in seen), seen or said[-800:])
    ends = {nm: p['ends'][nm] for p in plans.values() for nm in p['ends']}
    lay = {nm: (p['tooth_layer'][nm], p['dest_layer'][nm]) for p in plans.values() for nm in p['ends']}
    apart = {k: [round(max(abs(ends[a][e][0] - ends[b][e][0]), abs(ends[a][e][1] - ends[b][e][1])), 2) for e in (0, 1)] for k, (a, b) in PAIRS.items()} if set(ends) == set(WITH) else ends
    check('6. ...its legs beside each other at both ends, on one layer, no nearer than its own bus says', set(ends) == set(WITH) and all(0.23 - 1e-6 <= v <= 0.61 for vs in apart.values() for v in vs)
          and min(apart['P']) >= 0.35 - 1e-6 and all(lay[a] == lay[b] for a, b in PAIRS.values()), (apart, lay))

# 8: the one connector close behind the other, their lattices over each other: the first's far row looks at the second's near one
CLOSE = {'J1': 26.0, 'J2': 26.0 + ROW_GAP + PAD_L + 1.1}
with tempfile.TemporaryDirectory() as td:
    said, plans, grp, caps, inp = group(td, board(BUS, ACROSS, CLOSE), dict(PROJECT, net_settings=dict(PROJECT['net_settings'], netclass_patterns=[{'netclass': 'DP', 'pattern': nm} for nm in ('D_P', 'D_N')])))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        fld = parse_kicad_pcb(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the group\'s field'))
        rows = run_drc(os.path.join(grp, 'shared_field.kicad_pcb'), clearance=0.1, quiet=True)
    got = {}
    for nm in ACROSS:
        nid = next(i for i, q in fld.nets.items() if q.name == nm)
        segs, vias = [q for q in fld.segments if q.net_id == nid], [v for v in fld.vias if v.net_id == nid]
        got[nm] = check_net_connectivity(nid, segs, vias, fld.nets[nid].pads, [], pcb_data=fld)['connected'], len(vias), round(sum(math.hypot(q.end_x - q.start_x, q.end_y - q.start_y) for q in segs), 2)
    check('8. nets between two connectors close by: whole in the field, flat, straight over', all(v[0] and v[1] == 0 and v[2] < 4.0 for v in got.values()), got)
    legs = [[((q.start_x, q.start_y), (q.end_x, q.end_y)) for q in fld.segments if fld.nets[q.net_id].name == nm] for nm in ('D_P', 'D_N')]
    pts = [(a[0] + (b[0] - a[0]) * k / 40, a[1] + (b[1] - a[1]) * k / 40) for a, b in legs[0] for k in range(41)]
    near = [min(FL.seg_dist(q, a, b) for a, b in legs[1]) for q in pts]
    check('8. ...the two of a pair drawn as near as its class asks on the way over, not as the pins stand', 0.35 - 1e-3 <= min(near) < 0.37 and sorted(near)[len(near) // 3] < 0.38, (min(near), sorted(near)[::12]))
    mine = [r for r in rows if set(ACROSS) & {r.get('net1'), r.get('net2')}]
    check('8. ...with nothing of another net nearer than the clearance', not mine, mine[:3])
    check('10. every track of the field runs in one of the eight directions', *straight(fld))
with tempfile.TemporaryDirectory() as td:
    said, plans, grp, caps, inp = group(td, board(BUS, ACROSS))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        fld = parse_kicad_pcb(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the group\'s field'))
    pins = {f'{q.component_ref}.{q.pad_number}': any(s.net_id == q.net_id and abs(s.start_x - q.global_x) < 0.5 and abs(s.start_y - q.global_y) < 0.5 for s in fld.segments)
            for n in fld.nets.values() if n.name in ACROSS for q in n.pads}
    check('8. ...their pins, no lanes\' now, let out by ways of their own, and those drawn', len(pins) == 6 and all(pins.values()), pins)
    check('10. ...of this one too', *straight(fld))
    check('8. ...and with the array between them no lanes of the search\'s', 'between two of the parts' not in said and all(set(p['ends']) <= set(BUS) for p in plans.values()), said[-300:])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
