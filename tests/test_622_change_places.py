#!/usr/bin/env python3
"""Where a lane may change layer between its two ends: the search of the ends and the lanes' solve read one function
(awx/change_places.py; awx/lattice_ends.py: first_off, has_room; awx/whole_solve.py: via_room, the windows).

  python3 tests/test_622_change_places.py [FIELD ...]

The ends' search gives a lane two ends on two layers where its way has a place for the change, and the solve grants the
change or has no plan. Each had a reading of its own: the ends' knew no hole on the board, counted the steps from another
start (a lane whose window is narrower than a step has its one place or none by that alone), and took a pad in the way
by its copper where the solve takes a circle round it (whole_frame.via_cut_items). On a made board -- a ball array and a
two-row connector a short way from it, pads of other parts between them, a wide hole rule -- the group's ends are found,
and then:

1. what the ends said of every lane (a place for a change on its way, or none) is what the solve's own window says of
   the field they drew;
2. read off that field by change_places.Gap, a change stands as far off each end as the solve has it, every lane's
   first place is the solve's to the step, its last one too where it goes straight, and no place is promised that the
   solve has shut;
3. the board tests what it should: lanes with a place and lanes with none, first places at an end itself and moved along
   by a hole alone, stretches shut by another part's pad;
4. the table of every way out against every way in says for each two what is said when they are asked alone, and the
   first places read for every net at once are those read for one;
5. where two lanes have no room to cross before one of them ends, their crossing's window is held open, and as wide as the crossings that share a lane with it
   need one after the other (no_room).

FIELD: a recorded bus folder to read the same way (bus/run.json, bus/run/chain.json, bus/run/r1/fo.*, group/group.json)."""
import ast
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path[:0] = [AWX, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]


def solve_windows(out):
    """(run in a process of its own, as the solve's) the solve's model built for the bus of the environment, and stopped
    before any search: each lane's window as its rows have it, to `out`"""
    import runpy
    from ortools.sat.python import cp_model
    import cp_seed

    class Built(Exception):
        pass

    def stop(*_a, **_k):
        raise Built()
    cp_model.CpSolver.solve = cp_model.CpSolver.Solve = cp_seed.solve_apart = stop
    os.chdir(AWX)
    sys.argv, L = ['whole_solve.py', os.devnull], None
    try:
        runpy.run_path('whole_solve.py', run_name='__main__')
    except Built:
        tb = sys.exc_info()[2]
        while tb:
            if {'CDOM', 'VCUTS', 'TVIA', 'DOG'} <= set(tb.tb_frame.f_locals):
                L = tb.tb_frame.f_locals
            tb = tb.tb_next
    Q, got = L['Q'], {}
    for n in L['M']:
        if n in L['prs']:
            continue
        lo, hi = L['CDOM'][n][0], L['CDOM'][n][1] - 1
        may = {x for x in range(lo, hi + 1)}
        for c in L['VCUTS']:
            if c['lane'] == n:
                may -= {x for x in range(Q(c['u'] - c['w']) + 1, Q(c['u'] + c['w']))
                        if not (c.get('built', 0) and any(a <= x <= b for a, b in L['DOG'].get(n, ())))}
        got[n] = {'lo': int(lo), 'hi': int(hi), 'open': len(may), 'via': [bool(L['via_end'](n, k)) for k in (0, 1)],
                  'far': n in L['FAR'], 'round': bool(L['Fr'].cls.get(n)), 'room': [float(L['VIN0'][n]), float(L['VIN1'][n])]}
    with open(out, 'w') as f:
        json.dump(got, f)


if len(sys.argv) == 3 and sys.argv[1] == '--windows':
    solve_windows(sys.argv[2])
    sys.exit(0)
try:
    import ortools  # noqa: F401
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)
import numpy as np  # noqa: E402
import whole_frame as wf  # noqa: E402  (before the rules: it reads none here)
import change_places  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
FREE = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_', 'SOLVE_', 'WHOLE_'))}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def compare(td, board, plan, src, dest, rules, env):
    """[(lane, what the ends' reading of the drawn field says (first, last, open places, first place off each end), the
    solve's window)], and the Gap and the ends it was asked of"""
    out, dests = os.path.join(td, 'windows.json'), wf.bd.dest_refs(dest)
    r = subprocess.run([sys.executable, os.path.abspath(__file__), '--windows', out], env={
        **env, 'BENCH': board, 'NETS': ','.join(plan['nets']), 'DEST': dest, 'STAGE_CACHE': '0', 'SOLVE_UNPROVED': '1',
        'SOLVE_CROWD': '1', 'PYTHONDONTWRITEBYTECODE': '1'}, capture_output=True, text=True, timeout=900)
    if r.returncode or not os.path.isfile(out):
        raise SystemExit('BROKEN TEST: the solve\'s model was not built\n' + (r.stdout + r.stderr)[-2500:])
    with open(out) as f:
        W = json.load(f)
    pcb = parse_kicad_pcb(board)
    nid = {}
    for i, n in pcb.nets.items():
        nid.setdefault(n.name.split('/')[-1], i)
        nid[n.name] = i
    E, names, net = plan['ends'], list(W), lambda n: nid.get(n, nid.get(n.split('/')[-1]))
    box = wf.grown(wf.box_of(pcb, src), [E[n][0] for n in names])
    way = (1.0, 0.0)
    if len(dests) == 1 and not wf.group_of_one(pcb, dests, src):          # (a trunk from middle to middle, whole_frame)
        db = wf.grown(wf.box_of(pcb, dests[0]), [E[n][1] for n in names])
        d = (db[0] + db[2] - box[0] - box[2], db[1] + db[3] - box[1] - box[3])
        way = (d[0] / math.hypot(*d), d[1] / math.hypot(*d))
    gap = change_places.Gap(pcb, rules, box, way, {src, *dests})
    rows, rooms = [], []
    for n in names:
        w = W[n]
        off = [[np.inf] if w['via'][k] or (k == 0 and w['far']) else
               gap.first([E[n][k]], [plan[('tooth_dir', 'stub_dir')[k]][n]], net(n)) for k in (0, 1)]
        lo, hi, k_ = (int(v[0, 0]) for v in gap.table([E[n][0]], [E[n][1]]).places(*off))
        rows.append((n, (lo, hi, k_, float(off[0][0]), float(off[1][0])), w))
        rooms.append([float(o[0]) for o in off])
    return rows, gap, ([E[n][0] for n in names], [E[n][1] for n in names], np.array(rooms),
                       [[plan[d_][n] for n in names] for d_ in ('tooth_dir', 'stub_dir')], [net(n) for n in names][:12])


def agree(tag, rows, gap):
    """the checks of 2 on one field"""
    far = lambda v: gap.sz.zone if v == np.inf else v           # noqa: E731
    wrong = [(n, e, w) for n, e, w in rows if any(abs(far(e[3 + k]) - w['room'][k]) > 1e-9 for k in (0, 1))]
    check(f'{tag}: how far off each of its ends a change stands, the same for every lane', not wrong, wrong[:3])
    has = lambda lo, hi: lo <= hi           # noqa: E731
    check(f'{tag}: {len(rows)} lanes: a window or none, the same for every lane',
          not [n for n, e, w in rows if has(*e[:2]) != has(w['lo'], w['hi'])],
          [(n, e, w) for n, e, w in rows if has(*e[:2]) != has(w['lo'], w['hi'])][:3])
    both = [(n, e, w) for n, e, w in rows if has(*e[:2]) and has(w['lo'], w['hi'])]
    check(f'{tag}: ...the first place the same step at all {len(both)} that have one', all(e[0] == w['lo'] for _n, e, w in both),
          [(n, e, w) for n, e, w in both if e[0] != w['lo']][:3])
    check(f'{tag}: ...no place promised that the solve has shut', not [n for n, e, w in both if e[2] and not w['open']],
          [(n, e, w) for n, e, w in both if e[2] and not w['open']][:3])
    held = [n for n, e, w in both if w['open'] and not e[2]]
    print(f'     ({tag}: places the solve has and the ends do not count on: {len(held)} {held[:8]}; lanes that go round: {sum(w["round"] for _n, _e, w in rows)})')
    return both


# ---- the made board
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP, ROW_GAP = 12, 0.5, 2.4        # the connector: ROWS pins a row
UX, UY, JX, JY = 10.0, 15.0, 16.7, 15.0
# net -> (its ball (column, row), its pin (row: 0 the near one, its place in the row)): two pairs of them out of order
BUS = {'L0': ((5, 0), (0, 2)), 'L1': ((4, 0), (0, 1)), 'L2': ((4, 1), (0, 3)), 'L3': ((4, 2), (1, 4)), 'L4': ((5, 2), (0, 6)),
       'L5': ((5, 3), (0, 5)), 'L6': ((4, 3), (1, 7)), 'L7': ((4, 4), (0, 8)), 'L8': ((4, 5), (1, 9)), 'L9': ((5, 5), (0, 10))}
GROUND = {'balls': [(5, 1), (5, 4), (3, 2), (3, 3)], 'pins': [(0, 0), (0, 4), (0, 7), (1, 5), (1, 11), (0, 11)]}
BETWEEN = [(13.0, 12.7), (13.7, 14.9)]                             # (another part's two pads, on the other face)
SPEC = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'hole_to_hole': 0.5}


def board():
    num = {nm: i + 1 for i, nm in enumerate([*BUS, 'GND', 'X1', 'X2'])}
    ball = {**{b: nm for nm, (b, _p) in BUS.items()}, **{b: 'GND' for b in GROUND['balls']}}
    pin = {**{p: nm for nm, (_b, p) in BUS.items()}, **{p: 'GND' for p in GROUND['pins']}}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    balls = '\n'.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(r - (N - 1) / 2) * PITCH:.3f}) '
                      f'(size 0.5 0.5) (layers "F.Cu" "F.Mask") {net(ball.get((c, r)))})' for r in range(N) for c in range(N))
    pins = '\n'.join(f'    (pad "{2 * i + 1 + row}" smd rect (at {(-1 if row == 0 else 1) * ROW_GAP / 2:.3f} {(i - (ROWS - 1) / 2) * RP:.3f}) '
                     f'(size 0.7 0.25) (layers "F.Cu" "F.Mask") {net(pin.get((row, i)))})' for row in (0, 1) for i in range(ROWS))
    cap = '\n'.join(f'    (pad "{i + 1}" smd rect (at {x - 13.7:.3f} {y - 15:.3f}) (size 0.4 0.4) (layers "B.Cu" "B.Mask") {net(f"X{i + 1}")})'
                    for i, (x, y) in enumerate(BETWEEN))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(f'  (net {i} "{nm}")' for nm, i in num.items())}
  (footprint "t:BGA" (layer "F.Cu") (at {UX} {UY})
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:CONN" (layer "F.Cu") (at {JX} {JY})
    (property "Reference" "J1" (at 0 -4) (layer "F.SilkS"))
{pins}
  )
  (footprint "t:CAP" (layer "B.Cu") (at 13.7 15)
    (property "Reference" "C1" (at 0 0) (layer "B.SilkS"))
{cap}
  )
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, want):
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8', errors='replace',
                       env=env, timeout=900)
    if r.returncode or not os.path.isfile(want):
        raise SystemExit(f'BROKEN TEST: {os.path.basename(argv[0])} left no {os.path.basename(want)} (exit {r.returncode})\n'
                         + ((r.stdout or '') + (r.stderr or ''))[-2500:])
    evidence(want, os.path.basename(want))
    return r.stdout


def made():
    with tempfile.TemporaryDirectory() as td:
        inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
        os.makedirs(caps)
        with open(inp, 'w') as f:
            f.write(board())
        with open(inp[:-len('pcb')] + 'pro', 'w') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': SPEC['hole_to_hole']}}}}, f)
        env = {**FREE, 'ROUTE_LAYERS': 'F.Cu,B.Cu,In1.Cu,In2.Cu', 'KRT_NO_PCBNEW': '1', 'PYTHONDONTWRITEBYTECODE': '1'}
        step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1', '--json-out', os.path.join(td, 'bus.json'), '--inproc', '--clearance-ceiling', str(SPEC['clearance']), '--fanout-track-width',
              str(SPEC['track']), '--track-width', str(SPEC['track']), '--via-drill', str(SPEC['via_drill']), '--via-size', str(SPEC['via_size'])],
             {**env, 'ENDS_CAPTURE': caps}, os.path.join(caps, 'J1.ends.pkl'))
        say = step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, os.path.join(grp, 'group.json'))
        with open(os.path.join(grp, 'group.json')) as f:
            G = json.load(f)
        yield td, grp, G, say, env



def main():
    for fld in sys.argv[1:]:
        r1 = os.path.join(fld, 'bus', 'run', 'r1')
        with open(os.path.join(fld, 'bus', 'run.json')) as f:
            env = json.load(f)['settings']
        with open(os.path.join(fld, 'bus', 'run', 'chain.json')) as f:
            ch = json.load(f)
        with open(os.path.join(fld, 'group', 'group.json')) as f:
            src = next(iter(json.load(f)['buses'].values()))['src']
        with open(os.path.join(r1, 'fo.plan.json')) as f:
            plan = json.load(f)
        with open(os.path.join(r1, 'nets.lines')) as f:
            plan['nets'] = [ln.strip() for ln in f if ln.strip()]
        rules = {k: float(v) for k, v in (t.split('=') for t in env['AWX_RULES'].split())}
        env = {k: v for k, v in {**env, **ch['settings']}.items() if k.startswith(('AWX_', 'GROUP_', 'ROUTE_', 'BRAID_', 'SOLVE_'))}
        env.pop('GROUP_ENDS', None)
        with tempfile.TemporaryDirectory() as td:
            rows, gap, asked = compare(td, os.path.join(r1, 'fo.kicad_pcb'), plan, src, ch['dest'], rules, {**FREE, **env})
        agree(os.path.basename(os.path.normpath(fld)), rows, gap)
        table(gap, asked)
    if len(sys.argv) > 1:
        return
    for td, grp, G, say, env in made():
        plan = G['buses']['J1']['plan']
        with open(os.path.join(td, 'bus.bus', 'run.json')) as f:
            line = json.load(f)['settings']['AWX_RULES']
        rules = {k: float(v) for k, v in (t.split('=') for t in line.split())}
        # (what the ends said of their lanes, in the log of the start that was kept)
        kept = re.search(r'the best of .* starts[^:]*: ([0-9]+) ', say).group(1)
        # (a process makes several starts, one after another in its one log: this start's own line, the last before its worth is told)
        logs = [os.path.join(grp, 'starts', f) for f in sorted(os.listdir(os.path.join(grp, 'starts'))) if f.endswith('.log')]
        told = []
        for path in logs:
            with open(path) as f:
                told.append(re.split(rf'^  START {kept} ', f.read(), flags=re.M))
        said = next(t[0] for t in told if len(t) > 1)
        none = ast.literal_eval(re.findall(r'NO PLACE FOR A CHANGE OF LAYER ON ITS WAY: (\[.*?\])', said)[-1])
        fld = os.path.join(grp, 'shared_field.kicad_pcb')
        with open(fld[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
            json.dump({**plan, 'escape': True}, f)
        rows, gap, asked = compare(td, fld, plan, 'U1', 'J1', rules, {**env, 'AWX_RULES': line})
        check('1. what the ends said of their lanes is the solve\'s window: no place for a change', sorted(none) ==
              sorted(n for n, _e, w in rows if not w['open']), (none, [(n, w) for n, _e, w in rows if not w['open']]))
        both = agree('2. the made board', rows, gap)
        check('2. ...and the last place too where the lane goes straight', all(e[1] == w['hi'] for _n, e, w in both if not w['round']),
              [(n, e, w) for n, e, w in both if not w['round'] and e[1] != w['hi']])
        off = [v for _n, e, _w in rows for v in e[3:]]
        check('3. the board has lanes with a place and one with none; first places at an end itself, and none; '
              'a stretch shut by a pad', 0 < len(both) < len(rows) and 0.0 in off and np.inf in off
              and any(e[2] < e[1] - e[0] + 1 for _n, e, _w in both), rows)
        table(gap, asked)


def table(gap, asked):
    """4: everything at once, against each asked alone"""
    P, Q, rooms, ways, nets = asked
    T, bad = gap.table(P, Q), []
    few = lambda n: range(0, n, max(1, n // 7))         # noqa: E731
    alone = {(i, j): gap.table([P[i]], [Q[j]]) for i in few(len(P)) for j in few(len(Q))}
    for f0, f1 in ((0, 0), (0, 1), (1, 0), (1, 1)):
        r0, r1 = (rooms[:, k] if f else None for k, f in ((0, f0), (1, f1)))
        lo, hi, k = T.places(r0, r1)
        if ((k > 0) != T.has(r0, r1)).any():
            bad.append('has() is not places() > 0')
        for (i, j), t in alone.items():
            one = t.places(None if r0 is None else r0[i:i + 1], None if r1 is None else r1[j:j + 1])
            if [int(v[0, 0]) for v in one] != [int(np.broadcast_to(v, k.shape)[i, j]) for v in (lo, hi, k)]:
                bad.append((i, j))
    all_ = [T.places(), T.places(rooms[:, 0], rooms[:, 1])]
    held, change_places.HELD = change_places.HELD, 1            # (its steps read for one way out at a time)
    try:
        for r, had in zip(((None, None), (rooms[:, 0], rooms[:, 1])), all_):
            if not all((np.asarray(u) == v).all() for u, v in zip(had, gap.table(P, Q).places(*r))):
                bad.append('a part at a time it says otherwise')
    finally:
        change_places.HELD = held
    check(f'4. every way out against every way in at once ({len(P)} x {len(Q)}): the same as each two alone', not bad, bad[:5])
    back = [gap.table([P[0]], [(P[0][0] - gap.trunk[0] * d, P[0][1] - gap.trunk[1] * d)]) for d in np.arange(0.5, 4.0, gap.sz.step / 2)]
    check('4. ...and a lane that has to go back along the trunk has none, however far back', not any(int(t.places()[2][0, 0]) or t.has()[0, 0] for t in back))
    bad, moved = [], 0
    for ends, w in ((P, ways[0]), (Q, ways[1])):
        # (and of ends all along the edge either side of these: a hole there keeps some of them a little way out)
        aside = np.arange(-1.2, 1.21, 0.1)
        ends, w = [(e[0] - v[1] * a, e[1] + v[0] * a) for e, v in zip(ends, w) for a in aside], [v for v in w for _a in aside]
        F = change_places.Firsts(gap.stands, ends, w, gap.sz)
        bad += [n for n in nets if (F.of(n) != gap.first(ends, w, n)).any()]
        moved += sum(int(((np.asarray(F.of(n)) > 0) & (np.asarray(F.of(n)) < 1)).sum()) for n in nets)
    check(f'4. ...and the first place off every end and of those beside it, for each of the {len(nets)} nets, {moved} of them a little way along', not bad and moved > 0, (bad[:5], moved))
    # (three lanes that turn off 0.05 mm before a fourth one's end begins; a fifth pair elsewhere with none either, and one with room. In whole steps, one after the other)
    step = 0.045
    win = {**{(k, 'd'): (21.612, 21.559) for k in 'abc'}, ('e', 'f'): (30.0, 29.0), ('a', 'g'): (22.0, 23.0), ('g', 'h'): (25.0, 25.05)}
    held = change_places.no_room(win, step)
    places = {k: [n for n in range(int(lo / step) - 1, int(hi / step) + 2) if lo <= n * step <= hi] for k, (lo, hi) in held.items()}
    row = [k for k in held if 'd' in k]
    ordered = any(x < y < z for x in places[row[0]] for y in places[row[1]] for z in places[row[2]])
    check('5. three crossings with no room on one lane have a place each, one after the other; one with none has one; those with room are left alone',
          set(held) == {('a', 'd'), ('b', 'd'), ('c', 'd'), ('e', 'f')} and ordered and all(places.values()) and all(lo <= min(win[k]) and hi > max(win[k]) for k, (lo, hi) in held.items()), (held, places))


if __name__ == '__main__':
    main()
    print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
    sys.exit(1 if BAD else 0)
