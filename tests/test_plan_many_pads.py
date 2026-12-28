#!/usr/bin/env python3
"""A signal of many pads is a net of the plan as any other, gives way first, and a planned route is kept as far as it
reaches (py_router/plan_together.py: `yields`, plan_run's `_planned_parts`;
py_router/route.py and single_ended_loop.py lay and finish them; with KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_many_pads.py

The plan routes a run's signals with one another in view, lays them first and lets no net searched after them take
one up. A signal of more than six pads was left out of it as "a rail" -- though a rail is a net with a pour or a width
of its own, and those are left out by name -- and a route that reached all of its net's pieces but one was thrown
away whole. Such a net was then the search's: after the planned routes, and beside the supply nets, whose taps take a
searched route up for their own. Now such a net is planned with the others and gives way to them: what stands clear of
them is laid first and held as a planned route is. A leg with no way but across a route is the search's, as the whole
net was.

Each board is drawn here, one copper layer (no via: what a track crosses, it cannot pass).

THE ROW. The seven-pad signal S has its pads in a row; the two-pad signals A and B stand clear of it.

1. route.py with the plan: S is routed whole by the plan with A and B -- three nets planned, three laid by the plan
   --, every net joined, check_drc clean. Before the rule the plan was made of A and B alone, and S was the search's,
   held by nothing.

THE POCKET. A pad E of the seven-pad signal S stands in a pocket of wall pads open to the south; S's six other pads
stand in a row below. The two-pad signal A has a pad either side of the pocket's mouth, so its way runs across it.

2. KICAD_PLAN_MAX_PADS=6 (the cap of a step that runs the plan for its own ends): S is left out, the plan of A and B
   alone, E apart behind A's route when the passes of the step are done -- the control, which holds on a tree without
   the rule too.

THE SEALED PAD. The four-pad signal T has three pads in a row and a fourth, X, ringed by wall pads: no way to it on
this layer. B is the plan's second net; R, a net with a width of its own, its third.

3. the plan (plan_run on the parsed board): T's route is kept as far as it reaches -- `_planned_parts` holds it, its
   copper joins the three pads of the row --, B is routed whole, and the plan says so. Before the rule T's route was
   thrown away whole ("not reaching every pad") with the three pads it reached.
4. route.py on that board, in this process: T's kept copper is laid before the run routes anything, T is finished
   by the search, and T is held as a planned net is (plan_together.KEPT); its three pads end joined, X alone apart. R is
   routed by its plan, at the width it asks for.

THE DOOR. A wall from edge to edge with one door a track wide. The two-pad signal A runs through the door, its one
way. The seven-pad signal Q has six pads in a row on A's near side and its seventh beyond the door: its one way
there is the door too. B is the plan's second net.

5. the plan: Q gives way to A: it is routed as far as its legs reach before the one that would cross A's route -- the six
   pads of its row, held in `_planned_parts` --, the plan says so, and A and B are whole, as in the plan made without Q
   (KICAD_PLAN_MAX_PADS=6). Before the rule no such net was asked.

THE PAD BESIDE. Two layers. The seven-pad signal L has six pads on the back and one, L0, on the front, walled in
there; a pad of the planned signal X stands a fifth of a millimetre from L0, and a wall pad on the back leaves a via
in L0 one place only -- the half next to X's pad, nearer it than the clearance.

6. the plan: L is a net of it, its six pads joined, and no via it lays for L stands nearer X's pad than the clearance.
   (Asked after the others, its own copper's ground was opened to it then, and with it a place that another planned net's
   pad reaches: the plan laid L's via there, a short on the board.)
"""
import contextlib
import io
import os
import re
import runpy
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]
TRACK = CLEAR = 0.15
STEP = 0.1
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY',
         'KICAD_PLAN_ROUNDS', 'KICAD_PLAN_MAX_PADS')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path, pads):
    """a board 20 x 20 mm: `pads` [(ref, x, y, net name, size x, size y)], SMD on the front -- or, a seventh item
    'B.Cu', on the back"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, sx, sy, *back in pads:
        cu = 'B.Cu' if back else 'F.Cu'
        L += [f'\t(footprint "synth:P" (layer "{cu}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{cu}" "{cu[0]}.Mask") (net {nid[net]} "{net}") (uuid "{U()}"))',
              '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def pocket():
    """E of S in a pocket open to the south, S's six other pads in a row below over a wall from edge to edge; A's pads
    either side of the mouth; the passage over the pocket's back, a track wide, under a wall from edge to edge with
    two doors, B's pads in the doors; a wall in the room beyond, which makes B's way there the long one"""
    pads = [('E', 10.0, 10.0, 'S', 0.4, 0.4),
            ('WN', 10.0, 9.25, 'W', 2.0, 0.6), ('WE', 10.75, 10.1, 'W', 0.6, 1.0), ('WW', 9.25, 10.1, 'W', 0.6, 1.0),
            ('A1', 7.0, 10.9, 'A', 0.4, 0.4), ('A2', 13.0, 10.9, 'A', 0.4, 0.4),
            ('WS', 10.0, 14.725, 'W', 19.8, 0.55),
            ('WT1', 2.875, 8.05, 'W', 5.55, 0.4), ('WT2', 10.0, 8.05, 'W', 7.3, 0.4),
            ('WT3', 17.125, 8.05, 'W', 5.55, 0.4),
            ('B1', 6.0, 8.05, 'B', 0.4, 0.4), ('B2', 14.0, 8.05, 'B', 0.4, 0.4),
            ('WL', 10.0, 4.55, 'W', 0.4, 5.9)]
    pads += [(f'S{k}', round(7.5 + k, 1), 14.0, 'S', 0.4, 0.4) for k in range(6)]
    return pads


def sealed():
    """T's three pads in a row and its fourth, X, ringed by eight wall pads a clearance off it; B; R (a width of
    its own on the route's command line)"""
    pads = [('T1', 3.0, 16.0, 'T', 0.4, 0.4), ('T2', 5.0, 16.0, 'T', 0.4, 0.4), ('T3', 7.0, 16.0, 'T', 0.4, 0.4),
            ('X', 15.0, 15.0, 'T', 0.6, 0.6),
            ('B1', 3.0, 3.0, 'B', 0.4, 0.4), ('B2', 6.0, 3.0, 'B', 0.4, 0.4),
            ('R1', 12.0, 4.0, 'R', 0.6, 0.6), ('R2', 16.0, 4.0, 'R', 0.6, 0.6)]
    k = 0
    for dx in (-0.85, 0, 0.85):
        for dy in (-0.85, 0, 0.85):
            if dx or dy:
                pads.append((f'W{k}', round(15 + dx, 2), round(15 + dy, 2), 'W', 0.6, 0.6))
                k += 1
    return pads


def row():
    """S's seven pads in a row; A's and B's pads clear of it"""
    pads = [('A1', 3.0, 6.0, 'A', 0.4, 0.4), ('A2', 9.0, 6.0, 'A', 0.4, 0.4),
            ('B1', 3.0, 3.0, 'B', 0.4, 0.4), ('B2', 6.0, 3.0, 'B', 0.4, 0.4)]
    pads += [(f'S{k}', round(4.0 + k, 1), 12.0, 'S', 0.4, 0.4) for k in range(7)]
    return pads


def beside():
    """two layers. The seven-pad signal L: six pads in a row on the back, and L0 on the front, walled in there on
    three sides; on the fourth, a fifth of a millimetre off, a pad of the two-pad signal X. A wall pad on the back
    under L0's far half: the one place in L0 for a via clear of it is the half next to X's pad"""
    pads = [(f'L{k}', round(6.0 + k, 1), 6.0, 'L', 0.4, 0.4, 'B.Cu') for k in range(1, 7)]
    pads += [('L0', 10.0, 10.0, 'L', 0.6, 0.6),
             ('X1', 10.8, 10.0, 'X', 0.6, 0.6), ('X2', 14.0, 10.0, 'X', 0.4, 0.4),
             ('WN', 10.0, 9.15, 'W', 2.6, 0.6), ('WS', 10.0, 10.85, 'W', 2.6, 0.6), ('WW', 9.15, 10.0, 'W', 0.6, 1.1),
             ('WB', 9.25, 10.0, 'W', 1.0, 1.6, 'B.Cu'),
             ('B1', 3.0, 3.0, 'B', 0.4, 0.4), ('B2', 6.0, 3.0, 'B', 0.4, 0.4)]
    return pads


def door():
    """a wall from edge to edge with one door a track wide at (10, 10); A's pads far either side of it; Q's six
    pads in a row west of the wall and its seventh east of it; B"""
    pads = [('WU', 10.0, 4.875, 'W', 0.4, 9.55), ('WD', 10.0, 15.125, 'W', 0.4, 9.55),
            ('A1', 1.5, 10.0, 'A', 0.4, 0.4), ('A2', 18.5, 10.0, 'A', 0.4, 0.4),
            ('B1', 3.0, 3.0, 'B', 0.4, 0.4), ('B2', 6.0, 3.0, 'B', 0.4, 0.4)]
    pads += [(f'Q{k}', round(4.0 + k, 1), 12.0, 'Q', 0.4, 0.4) for k in range(6)]
    pads.append(('Q6', 11.5, 12.0, 'Q', 0.4, 0.4))
    return pads


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def joined_pads(board, net, tracks=None):
    """the pads of `net` on `board` (a path, or a parsed board with `tracks` the copper to read), by joined piece:
    [sorted part names]"""
    import check_connected as cc
    from kicad_parser import parse_kicad_pcb
    p = quiet(parse_kicad_pcb, board) if isinstance(board, str) else board
    i = {n.name: k for k, n in p.nets.items()}[net]
    segs = [s for s in p.segments if s.net_id == i] if tracks is None else list(tracks)
    r = quiet(cc.check_net_connectivity, i, segs, [v for v in p.vias if v.net_id == i], p.nets[i].pads, [],
              pcb_data=p)
    if r.get('connected'):
        return [sorted(q.component_ref for q in p.nets[i].pads)]
    comp = r.get('pad_components') or {}
    by = {}
    for q in p.nets[i].pads:
        loc = next((k for k in comp if abs(k[0] - q.global_x) < 1e-3 and abs(k[1] - q.global_y) < 1e-3
                    and k[3] == q.component_ref), None)
        by.setdefault(comp.get(loc, 'main') if loc is not None else 'main', []).append(q.component_ref)
    return sorted((sorted(v) for v in by.values()), key=lambda v: (-len(v), v))


def route_args(b_in, out, nets, extra=()):
    return [b_in, out, '--nets', *nets, '--layers', 'F.Cu', '--clearance', str(CLEAR), '--track-width', str(TRACK),
            '--via-size', '0.5', '--via-drill', '0.3', '--grid-step', str(STEP), *extra]


with tempfile.TemporaryDirectory() as td:
    # ---- the row: 1
    b_in = os.path.join(td, 'row.kicad_pcb')
    write_board(b_in, row())

    def route(tag, env):
        out = os.path.join(td, f'{tag}.kicad_pcb')
        e = {k: v for k, v in os.environ.items() if k not in KNOBS}
        e.update(env)
        r = subprocess.run([sys.executable, tool('route.py')] + route_args(b_in, out, ['A', 'B', 'S']), env=e,
                           capture_output=True, text=True)
        return out, r.stdout + r.stderr

    out, log = route('planned', {'KICAD_PLAN_TOGETHER': '1'})
    made = os.path.isfile(out)
    line = next((ln for ln in log.splitlines() if ln.startswith('Plan:')), '(no plan line)')
    pieces = {n: joined_pads(out, n) for n in 'ABS'} if made else {}
    d = subprocess.run([sys.executable, tool('check_drc.py'), out, '--clearance', str(CLEAR)], capture_output=True,
                       text=True) if made else None
    drc = 'clean' if d is not None and d.returncode == 0 else ((d.stdout + d.stderr)[-300:] if d else '(no board)')
    why = ''
    m = re.search(r'Plan: (\d+) of (\d+) net', line)
    if made and m and m.group(2) != '3':
        why = (f"S, a signal of seven pads, was left out of the plan (made of {m.group(2)} net(s)) and routed by the "
               f"search, held by nothing; ")
    check('1. the row, route.py with the plan: the seven-pad signal is routed whole by the plan with the two '
          'others, every net joined, check_drc clean',
          made and 'Plan: 3 of 3 net(s)' in line and log.count('Routed by the plan') == 3
          and all(len(pieces[n]) == 1 for n in 'ABS') and drc == 'clean',
          (why + line + f'; check_drc {drc}') if made else log[-600:])
    # ---- the pocket: 2
    b_in = os.path.join(td, 'pocket.kicad_pcb')
    write_board(b_in, pocket())
    out, log = route('capped', {'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_MAX_PADS': '6'})
    line = next((ln for ln in log.splitlines() if ln.startswith('Plan:')), '(no plan line)')
    pieces = joined_pads(out, 'S') if os.path.isfile(out) else []
    # (what the step asks once more at its end is what its passes left open: pour_cut_exchange, which joins E with A
    # laid again round it, where there is a KiCad to ask)
    left = next((ln for ln in log.splitlines() if ln.startswith('Open nets: asking for')), '(no net asked for at the end)')
    check('2. the control, KICAD_PLAN_MAX_PADS=6: the seven-pad signal is left out, the plan made of the two others, '
          'and E is apart behind the route across its mouth when the passes of the step are done',
          'Plan: 2 of 2 net(s)' in line and left.startswith('Open nets: asking for S together'), f'{line}; {left}; S in {pieces}')

    # ---- the sealed pad: 3, 4
    b_in = os.path.join(td, 'sealed.kicad_pcb')
    write_board(b_in, sealed())
    import env_knobs
    import plan_together as pt
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            pcb = parse_kicad_pcb(b_in)
            cfg = GridRouteConfig(layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                                  grid_step=STEP)
            ids = {n.name: i for i, n in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in ('B', 'T')])
        line = next((ln for ln in buf.getvalue().splitlines() if ln.startswith('Plan:')), '(no plan line)')
        parts = getattr(cfg, '_planned_parts', None) or {}
        whole = getattr(cfg, '_planned_routes', None) or {}
        t_cu = parts.get(ids['T'], {}).get('new_segments') or []
        row = joined_pads(pcb, 'T', t_cu) if t_cu else []
        why = ''
        if ids['T'] not in parts:
            why = ('T\'s route was thrown away whole' + (' ("not reaching every pad")' if 'not reaching every pad'
                                                           in line else '') + ', the three pads of its row with it; ')
        check('3. the sealed pad, the plan: T\'s route is kept as far as it reaches -- its copper joins the row\'s '
              'three pads, X apart --, B is routed whole, and the plan says so',
              ids['T'] in parts and ids['T'] not in whole and ids['B'] in whole
              and row == [['T1', 'T2', 'T3'], ['X']] and 'Plan: 1 of 2 net(s)' in line
              and '1 laid as far as its route reaches' in line, why + f'{line}; T by its kept copper: {row}')
    finally:
        os.environ.pop('KICAD_PLAN_TOGETHER', None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()

    out = os.path.join(td, 'sealed_out.kicad_pcb')
    argv, env0 = sys.argv, {k: os.environ.get(k) for k in KNOBS}
    for k in KNOBS:
        os.environ.pop(k, None)
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    pt.KEPT.clear()
    buf = io.StringIO()
    try:
        sys.argv = ['route.py'] + route_args(b_in, out, ['B', 'T', 'R'], ['--power-nets', 'R',
                                                                         '--power-nets-widths', '0.3'])
        with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
            try:
                runpy.run_path(tool('route.py'), run_name='__main__')
            except SystemExit:
                pass
    finally:
        sys.argv = argv
        for k, v in env0.items():
            os.environ.pop(k, None)
            if v is not None:
                os.environ[k] = v
        env_knobs.refresh()
    log = buf.getvalue()
    order = [m.group(1) for m in re.finditer(r'^\[\d+/\d+[^\]]*\] Routing (\S+)', log, re.M)]
    laid = re.search(r'^Plan: 1 route\(s\) kept as far as they reach laid', log, re.M)
    first = log.find('] Routing ')
    row = joined_pads(out, 'T') if os.path.isfile(out) else []
    wide = set()
    if os.path.isfile(out):
        done = quiet(parse_kicad_pcb, out)
        wide = {round(s.width, 3) for s in done.segments if done.nets[s.net_id].name == 'R'}
    check('4. the sealed pad, route.py: T\'s kept copper is laid before the run routes anything, T is finished by '
          'the search and held as a planned net is; its row ends joined; R is planned, at its width',
          bool(laid) and 0 <= laid.start() < first and 'T' in order and {'R', 'T'} <= pt.KEPT
          and row == [['T1', 'T2', 'T3'], ['X']] and wide == {0.3},
          f"laid before routing: {bool(laid) and 0 <= laid.start() < first}; the run's order {order}; held: "
          f"{sorted(pt.KEPT)}; T in {row}; R's widths {sorted(wide)}" + ('' if os.path.isfile(out) else '; no board: ' + log[-400:]))

    # ---- the door: 5
    b_in = os.path.join(td, 'door.kicad_pcb')
    write_board(b_in, door())

    def planned(**knobs):
        """plan_run on the door board -> (the plan's lines, {net: its planned tracks}, the nets kept in part)"""
        old_ = {k: os.environ.pop(k, None) for k in KNOBS}
        os.environ.update({'KICAD_PLAN_TOGETHER': '1', **{k: str(v) for k, v in knobs.items()}})
        env_knobs.refresh()
        try:
            buf_ = io.StringIO()
            with contextlib.redirect_stdout(buf_):
                pcb_ = parse_kicad_pcb(b_in)
                cfg_ = GridRouteConfig(layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5,
                                       via_drill=0.3, grid_step=STEP)
                ids_ = {n.name: i for i, n in pcb_.nets.items()}
                pt.plan_run(pcb_, cfg_, [(n, ids_[n]) for n in ('A', 'B', 'Q')])
            name_ = {i: n for n, i in ids_.items()}
            shape = lambda r: sorted((round(g.start_x, 3), round(g.start_y, 3), round(g.end_x, 3),   # noqa: E731
                                      round(g.end_y, 3)) for g in r['new_segments'])
            return ([ln for ln in buf_.getvalue().splitlines() if ln.startswith('Plan:')],
                    {name_[i]: shape(r) for i, r in (getattr(cfg_, '_planned_routes', None) or {}).items()},
                    sorted(name_[i] for i in (getattr(cfg_, '_planned_parts', None) or {})))
        finally:
            for k in KNOBS:
                os.environ.pop(k, None)
            os.environ.update({k: v for k, v in old_.items() if v is not None})
            env_knobs.refresh()

    lines, routes, parts = planned()
    lines6, routes6, _p6 = planned(KICAD_PLAN_MAX_PADS=6)
    said = next((ln for ln in lines if '1 laid as far as its route reaches' in ln), '')
    check('5. the door, the plan: the seven-pad signal gives way to the route in the door -- routed as far as its free '
          'ways reach, the six pads of its row --, and the two others are whole, as without it',
          bool(said) and parts == ['Q'] and sorted(routes) == sorted(routes6) == ['A', 'B'],
          f"{said or 'the signal of many pads is not said to be laid in part: ' + '; '.join(lines[:1])}"
          + f'; planned {sorted(routes)}, in part {parts} (with the cap {sorted(routes6)})')

    # ---- the pad beside: 6
    b_in = os.path.join(td, 'beside.kicad_pcb')
    write_board(b_in, beside())
    old_ = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    try:
        buf_ = io.StringIO()
        with contextlib.redirect_stdout(buf_):
            pcb_ = parse_kicad_pcb(b_in)
            cfg_ = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5,
                                   via_drill=0.3, grid_step=STEP)
            ids_ = {n.name: i for i, n in pcb_.nets.items()}
            pt.plan_run(pcb_, cfg_, [(n, ids_[n]) for n in ('B', 'X', 'L')])
        laid = [r for src in ('_planned_routes', '_planned_parts')
                for i, r in (getattr(cfg_, src, None) or {}).items() if i == ids_['L']]
        vias = [(round(v.x, 3), round(v.y, 3)) for r in laid for v in r['new_vias']]
        row6 = [g for g in joined_pads(pcb_, 'L', [s for r in laid for s in r['new_segments']]) if len(g) > 1] if laid else []
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old_.items() if v is not None})
        env_knobs.refresh()
    # (a via's copper to X1's: X1 the square 10.5..11.1 by 9.7..10.3)
    gap = [round(max(max(10.5 - x, x - 11.1, 0.0), max(9.7 - y, y - 10.3, 0.0)) - 0.25, 3) for x, y in vias]
    near = [(v, g) for v, g in zip(vias, gap) if g < CLEAR - 1e-6]
    check('6. the pad beside: the seven-pad signal is planned, its six pads in a row joined, and no via the plan lays for it '
          'stands nearer another planned net\'s pad than the clearance',
          row6 == [[f'L{k}' for k in range(1, 7)]] and not near,
          (f'the plan laid its via at {near[0][0]}, {near[0][1]} mm from the pad of the net beside it ({CLEAR} '
           f'required): the place, inside its own pad, was opened to it though that pad reaches it'
           if near else f'its pads joined {row6}') + f'; its vias {vias}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
