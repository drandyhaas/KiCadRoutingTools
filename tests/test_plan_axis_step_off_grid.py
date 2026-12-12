#!/usr/bin/env python3
"""The route step's plan never takes an AXIS step that passes inside the reach of copper standing off the grid
(py_router/plan_together.py: plan_base, _paint; routing_utils.axis_gap_cells).

  python3 tests/test_plan_axis_step_off_grid.py

The plan's tables close a cell where its centre is nearer the copper than the reach, a cell at exactly the reach
open, and its search takes a step between two open cells -- a diagonal only where the two cells beside it are open
too, an axis step on its two ends alone. Round a via, or the end of a track, whose centre is off the grid, the reach's
chord along a grid line can fall between two centres: both read open, and the step between them passes inside the
reach. Measured in a chain: a GND via at (108.26, 120.674), 0.45 mm, reach 0.375 mm on a 0.1 mm grid -- the cells
(108.2, 120.3) and (108.3, 120.3) stand 0.3788 and 0.3761 mm from it, open; the plan ran a track straight along
y 120.3, 0.374 mm from it, and KiCad graded the via 0.0990 mm off the track against a 0.1000 mm clearance. Another
route of the plan ran a pitch below, so no shift of the cleanup could clear it.

1. the plan's base map round a via off the grid: no axis step with both ends open passes inside its reach -- and no
   cell is closed that no such step needs;
2. ...and round a track whose ends stand off the grid;
3. the plan's paint (a planned net's own copper, on a table a track's steps are taken on) the same, for both;
4. route.py with KICAD_PLAN_TOGETHER=1, the chain's geometry: a net whose straight way runs between a via off the grid
   and another net's track a pitch away is routed by the plan, joined, and check_drc finds nothing at margin 0.
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import run_utils  # noqa: E402

BAD = []
N = [0]
STEP, TRACK, CLR, VIA, DRILL = 0.1, 0.1, 0.1, 0.45, 0.2
VIA_REACH = VIA / 2 + CLR + TRACK / 2          # 0.375 mm
TRK_REACH = TRACK / 2 + CLR + TRACK / 2        # 0.2 mm
GV = (105.06, 103.374)                          # the via: off the grid, as the chain's (108.26, 120.674)
GT = ((101.005, 104.95), (103.005, 104.95))     # a track whose ends stand off the grid


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def board(path, parts=('via', 'track', 'route')):
    """(100, 101)-(110, 106), F.Cu and B.Cu, with `parts`: 'via' -- net GND, the via GV; 'track' -- net T, the track
    GT; 'route' -- net F, a track on F.Cu along y 102.8 from x 102 to 108 (a pitch below y 103), net SIG, a pad at
    (101, 103) and one at (109, 103), and net S2, a pad at (101, 105.3) and one at (109, 105.3) (the plan plans two nets
    or none)."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {n: i + 1 for i, n in enumerate(['GND', 'T', 'F', 'SIG', 'S2'])}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]
    for ref, x, y, net in ((('P1', 101, 103, 'SIG'), ('P2', 109, 103, 'SIG'), ('P3', 101, 105.3, 'S2'),
                            ('P4', 109, 105.3, 'S2')) if 'route' in parts else ()):
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.35 0.35) (layers "F.Cu" "F.Mask") (net {nets[net]} "{net}") '
              f'(uuid "{U()}"))', '\t)']
    if 'via' in parts:
        L.append(f'\t(via (at {GV[0]} {GV[1]}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") '
                 f'(net {nets["GND"]}) (uuid "{U()}"))')
    for (x1, y1), (x2, y2), net in ((GT[0], GT[1], 'T'), ((102, 102.8), (108, 102.8), 'F')):
        if (net == 'T') != ('track' in parts) or (net == 'F' and 'route' not in parts):
            continue
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "F.Cu") (net {nets[net]}) '
                 f'(uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((100, 101), (110, 101)), ((110, 101), (110, 106)), ((110, 106), (100, 106)),
                               ((100, 106), (100, 101))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def steps_inside(closed, core, reach, lo, hi):
    """the axis steps of the window lo..hi (cells) with both ends open (`closed(i, j)` False) that pass nearer the
    copper `core` ((x, y) a via's centre, or ((x1, y1), (x2, y2)) a track) than `reach`; and the cells closed that are
    no such step's end and whose centre stands at the reach or further"""
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance

    def dist_step(a, b):
        (ax, ay), (bx, by) = (a[0] * STEP, a[1] * STEP), (b[0] * STEP, b[1] * STEP)
        if isinstance(core[0], tuple):
            (x1, y1), (x2, y2) = core
            return segment_to_segment_distance(ax, ay, bx, by, x1, y1, x2, y2)
        return point_to_segment_distance(core[0], core[1], ax, ay, bx, by)

    def dist_cell(c):
        return dist_step(c, c)
    bad, needed = [], set()
    for i in range(lo[0], hi[0] + 1):
        for j in range(lo[1], hi[1] + 1):
            for b in ((i + 1, j), (i, j + 1)):
                a = (i, j)
                d = dist_step(a, b)
                if d < reach - 1e-6 and dist_cell(a) >= reach - 1e-6 and dist_cell(b) >= reach - 1e-6:
                    needed.update((a, b))
                    if not closed(*a) and not closed(*b):
                        bad.append((a, b, d))
    extra = [(i, j) for i in range(lo[0], hi[0] + 1) for j in range(lo[1], hi[1] + 1)
             if closed(i, j) and dist_cell((i, j)) >= reach - 1e-6 and (i, j) not in needed]
    return bad, extra


def say(bad, extra, what, reach):
    out = []
    for a, b, d in bad[:3]:
        out.append(f'the step ({a[0] * STEP:.1f}, {a[1] * STEP:.1f})-({b[0] * STEP:.1f}, {b[1] * STEP:.1f}), open at '
                   f'both ends, passes {d:.4f} mm from the {what}, {1000 * (reach - d):.2f} um inside its {reach} mm reach')
    if extra:
        out.append(f'{len(extra)} cell(s) closed past the reach that no step needs, e.g. '
                   f'({extra[0][0] * STEP:.1f}, {extra[0][1] * STEP:.1f})')
    return '; '.join(out)


G = lambda v: int(round(v / STEP))  # noqa: E731
with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    import plan_together as pt
    layers = ['F.Cu', 'B.Cu']
    cfg = GridRouteConfig(layers=layers, clearance=CLR, track_width=TRACK, via_size=VIA, via_drill=DRILL,
                          grid_step=STEP)

    def parsed(tag, parts):
        path = os.path.join(td, f'{tag}.kicad_pcb')
        board(path, parts)
        q = quiet(parse_kicad_pcb, path)
        return q, {n.name: i for i, n in q.nets.items()}

    # ---- 1 and 2: the plan's base map, the via's and the track's nets not planned (each alone on its board)
    pcb, ids = parsed('via', ('via',))
    base = quiet(pt.plan_base, pcb, cfg, [])
    r = 6
    lo, hi = (G(GV[0]) - r, G(GV[1]) - r), (G(GV[0]) + r, G(GV[1]) + r)
    bad, extra = steps_inside(lambda i, j: base.is_blocked(i, j, 0), GV, VIA_REACH, lo, hi)
    check('1. the plan\'s base map: no axis step open at both ends passes inside a via\'s reach, the via off the grid',
          not bad and not extra, say(bad, extra, 'via', VIA_REACH))
    pcb, ids = parsed('track', ('track',))
    base = quiet(pt.plan_base, pcb, cfg, [])
    lo, hi = (G(GT[0][0]) - 4, G(GT[0][1]) - 4), (G(GT[1][0]) + 4, G(GT[1][1]) + 4)
    bad, extra = steps_inside(lambda i, j: base.is_blocked(i, j, 0), GT, TRK_REACH, lo, hi)
    check('2. ...nor inside a track\'s, its ends off the grid', not bad and not extra,
          say(bad, extra, 'track', TRK_REACH))

    # ---- 3: the plan's paint, the via's and the track's nets planned
    pcb, ids = parsed('both', ('via', 'track'))
    I0, J0 = G(100) - 2, G(101) - 2
    Wn, Hn = G(110) - I0 + 3, G(106) - J0 + 3
    try:
        own = pt._paint(pcb, {ids['GND'], ids['T']}, layers, TRACK, CLR, STEP, I0, J0, Wn, Hn, axis_steps=True)
    except TypeError as e:                       # (a paint with no reading of an axis step)
        own = pt._paint(pcb, {ids['GND'], ids['T']}, layers, TRACK, CLR, STEP, I0, J0, Wn, Hn)
        print(f'     (the paint takes no axis_steps: {e})')

    def painted(i, j, nid):
        return own[0, j - J0, i - I0] not in (0, nid)
    lo, hi = (G(GV[0]) - r, G(GV[1]) - r), (G(GV[0]) + r, G(GV[1]) + r)
    bad, extra = steps_inside(lambda i, j: painted(i, j, ids['SIG']), GV, VIA_REACH, lo, hi)
    bad2, extra2 = steps_inside(lambda i, j: painted(i, j, ids['SIG']), GT, TRK_REACH,
                                (G(GT[0][0]) - 4, G(GT[0][1]) - 4), (G(GT[1][0]) + 4, G(GT[1][1]) + 4))
    check('3. the plan\'s paint of a planned net\'s via and track: no axis step open at both ends to another net passes '
          'inside their reach', not (bad or extra or bad2 or extra2),
          '; '.join(s for s in (say(bad, extra, 'via', VIA_REACH), say(bad2, extra2, 'track', TRK_REACH)) if s))

    # ---- 4: route.py, the plan on
    b_in = os.path.join(td, 'in.kicad_pcb')
    board(b_in, ('via', 'route'))
    out = os.path.join(td, 'out.kicad_pcb')
    e = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    e['KICAD_PLAN_TOGETHER'] = '1'
    p = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), b_in, out, '--nets', 'SIG', 'S2',
                        '--layers', 'F.Cu', '--clearance', str(CLR), '--track-width', str(TRACK),
                        '--via-size', str(VIA), '--via-drill', str(DRILL), '--grid-step', str(STEP)],
                       env=e, capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
    log = p.stdout + p.stderr
    acc = run_utils._accident(log)
    if acc or p.returncode != 0:
        check('4. route.py ran', False, f'BROKEN TEST, not a verdict: route.py '
              f'{"died from " + repr(acc) if acc else "exited " + str(p.returncode)}: {log[-800:]}')
    else:
        run_utils.evidence(out, 'the routed board')
        import check_connected as cc
        q = quiet(parse_kicad_pcb, out)
        sid = {n.name: k for k, n in q.nets.items()}['SIG']
        joined = quiet(cc.check_net_connectivity, sid, [s for s in q.segments if s.net_id == sid],
                       [v for v in q.vias if v.net_id == sid], q.nets[sid].pads, [], pcb_data=q).get('connected')
        d = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), out, '--clearance', str(CLR),
                            '--clearance-margin', '0', '--nets', 'SIG', 'S2'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
        dlog = d.stdout + d.stderr
        acc = run_utils._accident(dlog)
        drc = ('BROKEN: check_drc died from ' + repr(acc)) if acc else \
            ('clean' if d.returncode == 0 else
             ' | '.join(ln.strip() for ln in dlog.splitlines() if 'Overlap' in ln or '<->' in ln)[:400])
        check('4. route.py with the plan: the net between a via off the grid and a track a pitch away is routed by '
              'the plan, joined, and check_drc at margin 0 finds nothing',
              log.count('Routed by the plan') == 2 and joined and drc == 'clean',
              f'{log.count("Routed by the plan")} of 2 net(s) by the plan, SIG joined {joined}, check_drc: {drc}')

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
if BAD:
    print('FAILED: ' + '; '.join(BAD))
    sys.exit(1)
