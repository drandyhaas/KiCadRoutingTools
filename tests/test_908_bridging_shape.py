#!/usr/bin/env python3
"""A part's copper SHAPE that touches pads of two nets is the net of neither (#908's two-net rule, of a shape).

    python3 tests/test_908_bridging_shape.py

#908 lifts a part's own net-less copper for the net of the pad it touches, per SEGMENT, so the copper cannot seal
that pad; a segment touching pads of two nets is lifted for neither (a bridge: each net routed into it and the two
met inside net-less copper). A drawn POLYGON is one item in KiCad but several segments here: a part's body drawn in
copper between its two pads, its west edge on one pad, its east edge on the other. No one edge touches both, so each
edge was lifted for its own pad's net, a via of that net was laid in its pad 0.079 mm beside the polygon's edge, and
KiCad graded it -- a clearance violation against `Polygon [<no net>]` -- while check_drc, which lends the shape both
pads' nets, saw nothing.

The rule: the nets a shape touches are the union over its pieces (one shape: the pieces that share its uuid). A shape
touching pads of two or more nets that no declared tie groups is lifted for none of them, and a track or a via of
either net beside it is graded as KiCad grades it. A pad's own contact with the shape stays the part's (the footprint
draws it), and a shape touching one net's pads keeps its lift and its accepted row, as before.

1. the lift: no piece of the two-net polygon is lifted; the same polygon touching one pad keeps the lift;
2. the router's map, prepared for the first pad's net: a via beside the two-net polygon has no place; beside the
   one-pad polygon it has;
3. check_drc: the via beside the two-net polygon is a violation against the polygon, the pads' own contact with it is
   not; beside the one-pad polygon the via is the part's own copper (no violation), as before.
"""
import contextlib
import io
import json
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

BAD, N = [], [0]
CLR, TRACK, VIA, DRILL = 0.1, 0.1, 0.45, 0.2
FX, FY = 105.0, 105.0                        # the part's place
POLY = (-0.9, -0.5, 0.9, 0.5)                # the shape (part frame), 0.15 mm over each pad's inner edge
VIA_AT = (FX - 1.2, FY - 0.3)                # on the grid, in the first pad, 0.075 mm from the shape (clearance 0.1)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, bridging=True, via=True):
    """a two-layer board: part U1, pads 1 (net A) at -2 mm and 2 (net B) at +2 mm, 2.5 x 1.8 mm, and a filled copper
    polygon between them -- `bridging`: over both pads' inner edges; else over pad 1's alone. `via`: a via of net A at
    VIA_AT. Nets A and B each have a test point off the part."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    x0, y0, x1, y1 = POLY if bridging else (POLY[0], POLY[1], 0.6, POLY[3])
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "A")', '\t(net 2 "B")',
         f'\t(footprint "synth:D" (layer "F.Cu") (uuid "{U()}") (at {FX} {FY})',
         f'\t\t(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(fp_poly (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1})) '
         f'(stroke (width 0.1) (type solid)) (fill yes) (layer "F.Cu") (uuid "{U()}"))',
         f'\t\t(pad "1" smd rect (at -2 0) (size 2.5 1.8) (layers "F.Cu" "F.Mask") (net 1 "A") (uuid "{U()}"))',
         f'\t\t(pad "2" smd rect (at 2 0) (size 2.5 1.8) (layers "F.Cu" "F.Mask") (net 2 "B") (uuid "{U()}"))',
         '\t)']
    for ref, x, net, nid in (('TP1', 100.5, 'A', 1), ('TP2', 109.5, 'B', 2)):
        L += [f'\t(footprint "synth:TP" (layer "F.Cu") (uuid "{U()}") (at {x} 108.5)',
              f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {nid} "{net}") '
              f'(uuid "{U()}"))', '\t)']
    if via:
        L.append(f'\t(via (at {VIA_AT[0]} {VIA_AT[1]}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") '
                 f'(net 1) (uuid "{U()}"))')
    for (a, b), (c, d) in (((99, 101), (111, 101)), ((111, 101), (111, 110)), ((111, 110), (99, 110)),
                           ((99, 110), (99, 101))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    import check_drc as CD
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map, build_layer_map, GridCoord
    from routing_context import prepare_obstacles_inplace

    pcbs = {}
    for tag, bridging in (('two', True), ('one', False)):
        path = os.path.join(td, f'{tag}.kicad_pcb')
        board(path, bridging=bridging)
        pcbs[tag] = (path, quiet(parse_kicad_pcb, path))
    gs = {t: [s for s in p.segments if getattr(s, 'graphic', False) and getattr(s, 'owner_ref', '') == 'U1']
          for t, (_f, p) in pcbs.items()}
    if not all(gs.values()):
        check('the fixture: the polygon parses as the part\'s copper', False, f'{ {t: len(v) for t, v in gs.items()} }')
        sys.exit(1)

    # ---- 1: the lift
    own2 = CD.graphic_own_pad_nets(pcbs['two'][1])
    own1 = CD.graphic_own_pad_nets(pcbs['one'][1])
    lifted = [sorted(own2[id(g)]) for g in gs['two'] if id(g) in own2]
    check('1. no piece of the polygon touching pads of two nets is lifted for either', not lifted, f'lifted: {lifted}')
    check('   ...and the polygon touching one pad keeps its lift for that pad\'s net',
          any(own1.get(id(g)) == frozenset({1}) for g in gs['one']), f'{[own1.get(id(g)) for g in gs["one"]]}')

    # ---- 2: the router's map, prepared for net A: a via at VIA_AT
    cfg = GridRouteConfig(layers=list(pcbs['two'][1].board_info.copper_layers), clearance=CLR, track_width=TRACK,
                          via_size=VIA, via_drill=DRILL, grid_step=0.1)
    coord = GridCoord(cfg.grid_step)

    def via_free(tag):
        _f, pcb = pcbs[tag]
        vx = [v for v in pcb.vias if v.net_id == 1]
        pcb.vias = [v for v in pcb.vias if v.net_id != 1]       # (the place asked, the via not on it)
        try:
            obs = quiet(build_base_obstacle_map, pcb, cfg, [1, 2])
            quiet(prepare_obstacles_inplace, obs, pcb, cfg, 1, [1, 2], [], {}, build_layer_map(cfg.layers), {})
            gx, gy = coord.to_grid(*VIA_AT)
            return not obs.is_via_blocked(gx, gy)
        finally:
            pcb.vias += vx
    check('2. the map prepared for net A: no via beside the two-net polygon', not via_free('two'))
    check('   ...a via beside the one-pad polygon, as before', via_free('one'))

    # ---- 3: check_drc
    def drc(tag):
        out = os.path.join(td, f'{tag}.json')
        p = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), pcbs[tag][0],
                            '--clearance', str(CLR), '--json', out], capture_output=True, text=True,
                           encoding='utf-8', errors='replace', cwd=ROOT)
        acc = run_utils._accident(p.stdout + p.stderr)
        if acc or not os.path.isfile(out):
            return None, f'BROKEN TEST: check_drc {"died from " + repr(acc) if acc else "wrote no json"}'
        with open(out) as f:
            return json.load(f), ''
    d2, why = drc('two')
    if d2 is None:
        check('3. check_drc ran', False, why)
    else:
        vs = [v for v in d2.get('items') or [] if not v.get('accepted')]
        via_rows = [v for v in vs if v.get('type') == 'via-segment' and 'U1' in str(v.get('item2', ''))]
        pad_rows = [v for v in vs if v.get('type') == 'pad-segment' and 'U1' in str(v.get('item2', ''))]
        check('3. check_drc: the via beside the two-net polygon is a violation against it',
              len(via_rows) == 1, f'{len(via_rows)} row(s): {via_rows[:1]}')
        check('   ...and the pads\' own contact with the polygon is not', not pad_rows, f'{pad_rows[:1]}')
    d1, why = drc('one')
    if d1 is None:
        check('   check_drc ran on the one-pad board', False, why)
    else:
        vs = [v for v in d1.get('items') or [] if not v.get('accepted')]
        check('   ...beside the one-pad polygon the via is the part\'s own copper, no violation, as before',
              not [v for v in vs if 'U1' in str(v.get('item2', ''))], f'{[v for v in vs][:2]}')

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
