#!/usr/bin/env python3
"""The route step's plan spaces its routes at a rule region's values inside the region (py_router/plan_together.py:
_Regions, _plan_regions, _paint, plan_routes).

  python3 tests/test_plan_region_spacing.py

A `.kicad_dru` clearance or track_width rule scoped by a rule area or by a part's courtyard is held by position in
the run's search. The plan compared two of its routes at the run's one pitch, and painted the planned nets' own
copper at the run's one clearance: two routes planned side by side through a region stood a pitch apart inside it,
nearer than the region's clearance, and the board failed the rule in KiCad.

A board of one layer pair, a rule area across its middle, 0.1 mm tracks at 0.1 mm clearance on a 0.1 mm grid:

1. two nets whose straight ways run a pitch apart (0.2 mm, centre to centre) cross the area:
   - with no rule both are planned straight, a pitch apart all the way (the fixture exercises the rule);
   - under a clearance rule of 0.15 mm in the area the two stand its clearance apart inside it, and a pitch apart at
     their pads, outside it;
   - under a track_width minimum of 0.15 mm in the area -- a track is drawn that wide inside -- the two keep the
     run's clearance at that width;
2. a planned net's own pad in the area, another net's straight way exactly the run's clearance off it: under the
   clearance rule the way keeps the area's clearance from the pad;
3. the classes on the plan's grid: a cell in the area and in its ring reads the area's values, a cell away from it
   the run's, and the run's own pitch and reaches come back to the bit for two cells outside every region;
4. routes that cross the edge of the area near one another are all kept. The plan's last check carried the area's
   values half a cell past the last cell that has them, and left a route out for a hundredth of a millimetre that
   no rule asks there: 28 of 300 such boards lost one, and one real board 10 of its 56 nets.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

BAD = []
H_, TRACK, CLR, VIA, DRILL = 0.1, 0.1, 0.1, 0.45, 0.2
RULE_C, RULE_W = 0.15, 0.15
X0, Y0, X1, Y1 = 118.0, 118.0, 134.0, 128.0
AREA = (124.5, 119.0, 127.5, 127.0)             # the rule area
INSIDE = (125.2, 126.8)                          # x well inside it
YA, YB = 123.0, 123.2                            # the two nets' pads: a pitch apart
PAD = 0.1


def check(what, ok, detail=''):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def board(path, pads, rule=None):
    """the board at `path`: `pads` [(reference, x, y, net, size)] on F.Cu, the rule area, and beside it the rules
    file `rule` (the constraints of one rule conditioned on the area; None: no rules file)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    names = sorted({p[3] for p in pads})
    nets = {n: i + 1 for i, n in enumerate(names)}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]
    for ref, x, y, net, size in pads:
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              f'(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size {size} {size}) (layers "F.Cu" "F.Mask") '
              f'(net {nets[net]} "{net}") (uuid "{U()}"))', '\t)']
    ax0, ay0, ax1, ay1 = AREA
    L.append(f'\t(zone (layer "F.Cu") (uuid "{U()}") (name "ROOM")\n'
             '\t\t(hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
             '\t\t(keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
             '\t\t(fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
             f'\t\t(polygon (pts (xy {ax0} {ay0}) (xy {ax1} {ay0}) (xy {ax1} {ay1}) (xy {ax0} {ay1}))))')
    for (x1, y1), (x2, y2) in (((X0, Y0), (X1, Y0)), ((X1, Y0), (X1, Y1)), ((X1, Y1), (X0, Y1)), ((X0, Y1), (X0, Y0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')
    if rule is not None:
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as f:
            f.write(f'(version 1)\n(rule tight {rule}\n  (condition "A.insideArea(\'ROOM\')"))\n')


def plan(path, names):
    """the board planned: ({net name: its way's points [(x, y, layer index)]}, the plan's report, the config)"""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    import plan_together as pt
    pcb = quiet(parse_kicad_pcb, path)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLR, track_width=TRACK, via_size=VIA, via_drill=DRILL,
                          grid_step=H_)
    quiet(install_layer_clearances, cfg, None, None, pcb)
    ids = {n.name: i for i, n in pcb.nets.items()}
    nets = [ids[n] for n in names]
    routes, rep = quiet(pt.plan_routes, pcb, cfg, nets, quiet(pt.plan_base, pcb, cfg, nets))
    ways = {n: [(gx * H_, gy * H_, li) for w, *_e in routes.get(ids[n]) or [] for gx, gy, li in w] for n in names}
    return ways, rep, cfg


def apart(wa, wb, lo, hi):
    """the least distance, centre to centre, between two ways' points on one layer with x in [lo, hi]"""
    return min((math.hypot(a[0] - b[0], a[1] - b[1]) for a in wa for b in wb
                if a[2] == b[2] and lo <= a[0] <= hi and lo <= b[0] <= hi), default=None)


TWO = [('A1', 120.0, YA, 'A', PAD), ('A2', 132.0, YA, 'A', PAD), ('B1', 120.0, YB, 'B', PAD), ('B2', 132.0, YB, 'B', PAD)]

with tempfile.TemporaryDirectory() as td:
    # ---- 1: two routes side by side through the area
    p0 = os.path.join(td, 'plain.kicad_pcb')
    board(p0, TWO)
    ways, rep, _cfg = plan(p0, ['A', 'B'])
    d_in = apart(ways['A'], ways['B'], *INSIDE)
    check('1. LIVENESS: with no rule both nets are planned, a pitch apart through the area',
          ways['A'] and ways['B'] and d_in is not None and abs(d_in - (TRACK + CLR)) < 1e-6,
          f'{d_in} mm centre to centre inside the area; the plan {dict((k, rep[k]) for k in ("planned", "shared", "close"))}')

    pc = os.path.join(td, 'clearance.kicad_pcb')
    board(pc, TWO, f'(constraint clearance (min {RULE_C}mm))')
    ways, rep, cfg = plan(pc, ['A', 'B'])
    check('1. LIVENESS: the board\'s rule area is a region of the run', getattr(cfg, 'area_clearance', None) is not None)
    d_in, d_out = apart(ways['A'], ways['B'], *INSIDE), apart(ways['A'], ways['B'], X0, 121.0)
    check('1. under the area\'s clearance rule both nets are still planned', bool(ways['A'] and ways['B']),
          f'the plan {dict((k, rep[k]) for k in ("planned", "shared", "close", "boxed"))}')
    need = RULE_C + TRACK
    check(f'   ...and stand its clearance apart inside the area ({need:g} mm centre to centre or more)',
          d_in is None or d_in >= need - 1e-6,
          f'a planned route {d_in:.4f} mm from another inside the area, centre to centre: {d_in - TRACK:.4f} mm '
          f'edge to edge under a {RULE_C:g} mm rule' if d_in is not None and d_in < need - 1e-6 else '')
    check('   ...and a pitch apart at their pads, outside it', d_out is not None and abs(d_out - (TRACK + CLR)) < 1e-6,
          f'{d_out}')

    pw = os.path.join(td, 'width.kicad_pcb')
    board(pw, TWO, f'(constraint track_width (min {RULE_W}mm))')
    ways, rep, cfg = plan(pw, ['A', 'B'])
    d_in = apart(ways['A'], ways['B'], *INSIDE)
    need = CLR + RULE_W
    check('1. under the area\'s track_width minimum both nets are still planned', bool(ways['A'] and ways['B']),
          f'the plan {dict((k, rep[k]) for k in ("planned", "shared", "close", "boxed"))}')
    check(f'   ...and keep the clearance at the width they are drawn at inside ({need:g} mm centre to centre or more)',
          d_in is None or d_in >= need - 1e-6,
          f'a planned route {d_in:.4f} mm from another inside the area, centre to centre: drawn {RULE_W:g} mm wide '
          f'there they stand {d_in - RULE_W:.4f} mm apart at a {CLR:g} mm clearance'
          if d_in is not None and d_in < need - 1e-6 else '')

    # ---- 2: a planned net's own pad in the area, another net's straight way exactly the clearance off it
    big = 0.3
    yc = YA + big / 2 + CLR + TRACK / 2            # the pad's centre: its edge the clearance off A's straight track
    pads = [('A1', 120.0, YA, 'A', PAD), ('A2', 132.0, YA, 'A', PAD),
            ('C1', 126.0, yc, 'C', big), ('C2', 126.0, 126.0, 'C', big)]
    for label, rule, want in (('with no rule the way passes the pad at the run\'s clearance', None, CLR),
                              ('under the clearance rule the way keeps the area\'s clearance from the pad',
                               f'(constraint clearance (min {RULE_C}mm))', RULE_C)):
        pp = os.path.join(td, f'pad{want}.kicad_pcb')
        board(pp, pads, rule)
        ways, rep, _cfg = plan(pp, ['A', 'C'])
        gap = min((math.hypot(x - 126.0, y - yc) for x, y, li in ways['A'] if li == 0), default=None)
        gap = None if gap is None else gap - big / 2 - TRACK / 2
        ok = gap is not None and (abs(gap - want) < 1e-6 if rule is None else gap >= want - 1e-6)
        check(('2. LIVENESS: ' if rule is None else '2. ') + label, ok,
              (f'the way stands {gap:.4f} mm off the pad, edge to edge' + (f', under a {RULE_C:g} mm rule' if rule else ''))
              if gap is not None else f'no way planned: {dict((k, rep[k]) for k in ("planned", "boxed"))}')

    # ---- 3: the classes on the plan's grid
    import plan_together as pt
    mk = getattr(pt, '_plan_regions', None)
    check('3. the plan reads the run\'s rule regions onto its grid', mk is not None)
    if mk is not None:
        _w, _r, cfg = plan(pc, ['A', 'B'])
        G = lambda v: int(round(v / H_))  # noqa: E731
        I0, J0 = G(X0), G(Y0)
        Wn, Hn = G(X1) - I0 + 1, G(Y1) - J0 + 1
        rg = mk(cfg, ['F.Cu', 'B.Cu'], TRACK, CLR, VIA, H_, I0, J0, Wn, Hn)
        at = lambda x, y, li=0: int(rg.cls[li, G(y) - J0, G(x) - I0])  # noqa: E731
        ring = cfg.area_clearance.regions[0].ring
        check('   a cell in the area, and one within its ring, read the area\'s clearance',
              rg is not None and rg.c[at(126.0, 123.0)] == RULE_C and rg.c[at(AREA[0] - ring / 2, 123.0)] == RULE_C,
              f'{rg and (rg.c, at(126.0, 123.0), at(AREA[0] - ring / 2, 123.0))}')
        check('   a cell away from it, and one on a layer it is not drawn on, read the run\'s',
              at(120.0, 123.0) == 0 and at(126.0, 123.0, 1) == 0, f'{at(120.0, 123.0)}, {at(126.0, 123.0, 1)}')
        check('   two cells outside every region keep the run\'s own pitch and reaches, to the bit',
              rg.tt(0, 0) == TRACK + CLR and rg.vt(0, 0) == VIA / 2.0 + CLR + TRACK / 2.0
              and rg.vv(0, 0) == max(VIA + CLR, DRILL + (getattr(cfg, 'hole_to_hole_clearance', 0.0) or 0.0)),
              f'{rg.tt(0, 0)!r}, {rg.vt(0, 0)!r}, {rg.vv(0, 0)!r}')
        k = at(126.0, 123.0)
        check('   a track in the area and one outside it keep the area\'s clearance from one another',
              abs(rg.tt(k, 0) - (RULE_C + TRACK)) < 1e-12 and abs(rg.vt(0, k) - (VIA / 2 + RULE_C + TRACK / 2)) < 1e-12,
              f'{rg.tt(k, 0)}, {rg.vt(0, k)}')
        nodru = os.path.join(td, 'plain.kicad_pcb')
        _w, _r, cfg0 = plan(nodru, ['A', 'B'])
        check('   a board with no such rule has no classes: the plan as it was',
              mk(cfg0, ['F.Cu', 'B.Cu'], TRACK, CLR, VIA, H_, I0, J0, Wn, Hn) is None)

    # ---- 4: three routes across the area's edge near one another
    edge = [('A1', 122.0, 126.5, 'A', 0.2), ('A2', 128.5, 125.5, 'A', 0.2), ('B1', 123.8, 127.0, 'B', 0.2),
            ('B2', 129.4, 122.5, 'B', 0.2), ('C1', 123.0, 121.0, 'C', 0.2), ('C2', 126.0, 126.5, 'C', 0.2)]
    pe = os.path.join(td, 'edge.kicad_pcb')
    board(pe, edge, '(constraint clearance (min 0.18mm)) (constraint track_width (min 0.16mm))')
    ways, rep, _cfg = plan(pe, ['A', 'B', 'C'])
    check('4. three routes across the edge of the area are all kept', rep['planned'] == 3 and not rep['close'],
          f'the plan {dict((k, rep[k]) for k in ("planned", "shared", "close", "boxed"))}')

print()
print('PASS' if not BAD else f'FAILED ({len(BAD)}):\n' + '\n'.join(f'  - {b}' for b in BAD))
sys.exit(1 if BAD else 0)
