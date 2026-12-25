#!/usr/bin/env python3
"""The route step's plan joins a net's pieces as the grade counts them (py_router/plan_together.py: net_pieces).

  python3 tests/test_plan_pieces_as_graded.py

The plan had a reading of its own: a piece was what ends that coincide join, and a pad that a point of it stands on. So each
barrel standing in one mounting pad was a piece, and the plan joined them with a track on the pad, round the hole. The
boards are drawn here, four copper layers, and the plan is the route step's own, run in this process.

1. A mounting pad with a ring of barrels in it, all of one net, and a pad of the net beside it: two pieces, one leg, no track of
   it on the mounting pad but the way in. (Control: the barrels moved off the pad are pieces of their own.)
2. A track that ends on another's body, one that ends a hair from another's end and one that ends beside a via's centre join
   what they reach: nothing for the plan to join. (Control: the track ended short of the other leaves two pieces.)
3. An exposed pad that stands on barrels of its poured net is given no via. (Control: with no barrel in it, it is.)
4. A net's drawn copper is copper of its pieces from end to end: a stroke drawn through a strip where no track may stand
   carries its net across, joined at its two ends. (Control: without the stroke the net has no way.)
"""
import contextlib
import io
import math
import os
import re
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import env_knobs                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from art_terminals import add_art_terminals                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
TRACK = CLEAR = 0.15
VIA, DRILL = 0.5, 0.3


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, pads, tracks=(), vias=(), pour=None, drawn=(), shut=None):
    """a 20 x 20 mm board: `pads` [(ref, x, y, net, size, drill)], round and plated with a drill, square on the front with
    none, those of one ref one part's; `tracks` [(net, layer, x1, y1, x2, y2)]; `vias` [(net, x, y)]; `pour`: a net poured on
    In1.Cu all over; `drawn`: strokes with a net, as `tracks`; `shut` (x1, x2): no track or via between them, on any layer"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref in dict.fromkeys(p[0] for p in pads):
        mine = [p for p in pads if p[0] == ref]
        x0, y0 = mine[0][1:3]
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x0} {y0})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))']
        for _r, x, y, net, size, drill in mine:
            kind = (f'thru_hole circle (at {x - x0:.4f} {y - y0:.4f}) (size {size} {size}) (drill {drill}) (layers "*.Cu" "*.Mask")' if drill
                    else f'smd rect (at {x - x0:.4f} {y - y0:.4f}) (size {size} {size}) (layers "F.Cu")')
            L.append(f'\t\t(pad "1" {kind} (net {nid[net]} "{net}") (uuid "{U()}"))')
        L.append('\t)')
    for net, layer, x1, y1, x2, y2 in tracks:
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    for net, x, y in vias:
        L.append(f'\t(via (at {x} {y}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net {nid[net]}) (uuid "{U()}"))')
    for net, layer, x1, y1, x2, y2 in drawn:
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.2) (type solid)) (layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    if shut:
        L.append(f'\t(zone (net 0) (net_name "") (layers "F.Cu" "In1.Cu" "In2.Cu" "B.Cu") (uuid "{U()}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)'
                 ' (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))'
                 f' (polygon (pts (xy {shut[0]} -1) (xy {shut[1]} -1) (xy {shut[1]} 21) (xy {shut[0]} 21))))')
    if pour:
        L.append(f'\t(zone (net {nid[pour]}) (net_name "{pour}") (layer "In1.Cu") (uuid "{U()}") (hatch edge 0.5) (connect_pads yes (clearance 0.15))'
                 ' (min_thickness 0.15) (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))'
                 ' (polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5))))')
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L + [')']) + '\n')


def plan(path, nets, poured=()):
    """the plan of `nets` on the board, the pads of `poured` with it -> (the board, its ids by name, {net: its result}, what it printed)"""
    old = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_PLAN')}
    os.environ.update(KICAD_PLAN_TOGETHER='1', KICAD_PLAN_TAPS='1', KICAD_PLAN_TAPS_CUT='3')
    env_knobs.refresh()
    said = io.StringIO()
    try:
        with contextlib.redirect_stdout(said):
            pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items()}
            add_art_terminals(pcb)               # (as a route run does: a terminal for each drawn island)
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL, grid_step=0.1)
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets], tap_ids=[ids[n] for n in poured])
        return pcb, ids, {n: (getattr(cfg, '_planned_routes', None) or {}).get(ids[n]) for n in nets}, said.getvalue()
    finally:
        for k in [k for k in os.environ if k.startswith('KICAD_PLAN')]:
            os.environ.pop(k)
        os.environ.update(old)
        env_knobs.refresh()


def pieces(pcb, nid):
    """the net's pieces as lists of its pads' places"""
    got = pt.net_pieces(pcb, nid, list(LAYERS), [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid])
    return sorted(sorted((round(q.global_x, 2), round(q.global_y, 2)) for q in pads) for pads, _at in got)


def long(segs, within=None):
    d = lambda s: math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)     # noqa: E731
    on = lambda x, y: math.hypot(x - within[0], y - within[1]) < within[2]     # noqa: E731
    return sum(d(s) for s in segs if within is None or (on(s.start_x, s.start_y) and on(s.end_x, s.end_y)))


OTHER = [('Q1', 3, 17, 'B', 0.6, 0), ('Q2', 12, 17, 'B', 0.6, 0)]         # (a plan is made of two nets at least)
RING = [(2.4 * math.cos(k * math.pi / 4), 2.4 * math.sin(k * math.pi / 4)) for k in range(8)]
with tempfile.TemporaryDirectory() as tmp:
    f = os.path.join(tmp, 'b.kicad_pcb')

    print('1. a mounting pad with a ring of barrels in it')
    # (the first pad of the part a barrel, as the library draws it: the order the old reading took the pads in)
    ring = [('H1', 6 + x, 6 + y, 'A', 0.8, 0.5) for x, y in RING]
    mount = ring[:4] + [('H1', 6, 6, 'A', 6.4, 3.2)] + ring[4:]
    board(f, mount + [('R1', 16, 6, 'A', 0.6, 0)] + OTHER)
    pcb, ids, got, _said = plan(f, ['A', 'B'])
    check('the nine pads of the mounting part are one piece, the pad beside it another', len(pieces(pcb, ids['A'])) == 2, pieces(pcb, ids['A']))
    segs = (got['A'] or {}).get('new_segments') or []
    check('the plan has the net', bool(segs))
    check('one way between the two and no more', long(segs) < 11, f'{long(segs):.1f} mm for a gap of 10 between the centres')
    check('no track round the hole', long(segs, (6, 6, 3.2)) < 3.2, f'{long(segs, (6, 6, 3.2)):.1f} mm on the mounting pad')
    board(f, [('H%d' % k, 6 + 2 * x, 6 + 2 * y, 'A', 0.8, 0.5) for k, (x, y) in enumerate(RING)] + [('H9', 6, 6, 'A', 6.4, 3.2)] + OTHER)
    pcb, ids, got, _said = plan(f, ['A', 'B'])
    check('(control: eight barrels off the pad are pieces of their own)', len(pieces(pcb, ids['A'])) == 9, len(pieces(pcb, ids['A'])))

    print('2. tracks that meet other than end on end')
    three = [('R1', 4, 4, 'A', 0.6, 0), ('R2', 14, 4, 'A', 0.6, 0), ('R3', 9, 9, 'A', 0.6, 0)] + OTHER
    straight = ('A', 'F.Cu', 4, 4, 14, 4)
    for what, tracks, vias, n in (
            ("a track that ends on another's body", [straight, ('A', 'F.Cu', 9, 9, 9, 4.05)], [], 1),
            ('a track that ends a hair from another\'s end', [('A', 'F.Cu', 4, 4, 9, 4), ('A', 'F.Cu', 9.03, 4, 14, 4), ('A', 'F.Cu', 9, 9, 9, 4)], [], 1),
            ("a track that ends beside a via's centre", [('A', 'F.Cu', 4, 4, 9, 4), ('A', 'B.Cu', 9.1, 4, 14, 4), ('A', 'F.Cu', 9, 9, 9, 4)], [('A', 9, 4), ('A', 14, 4)], 1),
            ('(control: a track that ends short of the other)', [straight, ('A', 'F.Cu', 9, 9, 9, 4.6)], [], 2)):
        board(f, three, tracks, vias)
        pcb, ids, got, _said = plan(f, ['A', 'B'])
        check(f'{what}: {n} piece(s)', len(pieces(pcb, ids['A'])) == n, pieces(pcb, ids['A']))
        check('   the plan lays ' + ('nothing' if n == 1 else 'the way that lacks'), bool((got['A'] or {}).get('new_segments')) == (n > 1))

    print('3. an exposed pad on barrels of its poured net')
    barrels = [('U1', 10 + x, 10 + y, 'G', 0.5, 0.3) for x in (-0.8, 0.8) for y in (-0.8, 0.8)]
    asked = lambda said: int((re.search(r'(\d+) of (\d+) supply pad', said) or [0, 0, 0])[2])     # noqa: E731
    for what, extra, n in (('with four barrels in it: no via asked for', barrels, 0), ('(control: with none, one)', [], 1)):
        # (the pad first: a barrel listed before it took it into its own piece, and that one is joined to every layer)
        board(f, [('U1', 10, 10, 'G', 3.0, 0)] + extra + [('R1', 4, 4, 'A', 0.6, 0), ('R2', 14, 4, 'A', 0.6, 0)] + OTHER, pour='G')
        pcb, ids, got, said = plan(f, ['A', 'B'], ['G'])
        check(what, asked(said) == n, said.strip().split('\n')[-1])

    print('4. a stroke drawn through a strip where no track may stand')
    two = [('R1', 4, 10, 'A', 0.6, 0), ('R2', 16, 10, 'A', 0.6, 0), ('Q1', 3, 17, 'B', 0.6, 0), ('Q2', 7, 17, 'B', 0.6, 0),
           ('Q3', 3, 3, 'C', 0.6, 0), ('Q4', 7, 3, 'C', 0.6, 0)]
    for what, drawn, way in (('its net is carried across', [('A', 'F.Cu', 8, 10, 12, 10)], True), ('(control: with none, the net has no way)', [], False)):
        board(f, two, drawn=drawn, shut=(9, 11))
        pcb, ids, got, said = plan(f, ['A', 'B', 'C'])
        segs = (got['A'] or {}).get('new_segments') or []
        ends = {(round(x, 2), round(y, 2)) for s in segs for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))}
        check(what, bool(segs) == way and (not way or {(8.0, 10.0), (12.0, 10.0)} <= ends), sorted(ends))
        check('   and no track of it stands in the strip', not any(min(s.start_x, s.end_x) < 11 and max(s.start_x, s.end_x) > 9 for s in segs))

print(f'{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
