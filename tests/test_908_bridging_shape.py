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
draws it), and a shape touching one net's pads keeps its accepted row; the router keeps that net off it too where its
pad has a landing beside it (check_drc.graphic_open_nets), a gap's last question apart.

1. the lift: no piece of the two-net polygon is lifted; the same polygon touching one pad keeps the lift;
2. the router's map, prepared for the first pad's net: a via beside the two-net polygon has no place; beside the
   one-pad polygon neither, but for the last question it has;
3. check_drc: the via beside the two-net polygon is a violation against the polygon, the pads' own contact with it is
   not; beside the one-pad polygon the via is the part's own copper (no violation), as before.
4. a shape that COVERS a pad of one net and touches a pad of another (a printed antenna: its feed pad under the
   polygon, its ground pad at the polygon's edge). KiCad reports every connection to the covered pad, so the footprint
   forces the contact: the pieces of the shape within that pad are lifted for its net and no other piece; the router's
   map lets the pad's net onto the pad and keeps it off the shape beyond it; check_drc accepts a track landing on the
   pad, clear of the rest of the shape, as a named, counted row (forced-contact), and still refuses a track or a via
   of that net on the shape outside the pad, or on the pad within the clearance of the shape beyond it.
5. leak rows: the checks of 4 run against a lift that leaks past the pad (every piece of the shape lifted, and a
   checker that accepts any contact of the pad's net) and must fail there.
6. the copper-to-hole grade of a part's own copper against the hole of its own plated pad (the shape touching pads of
   two nets and reaching into that pad's drill): an accepted, counted row ('own-part-hole', KiCad's hole_clearance
   only under --all-track-errors), no violation; the same polygon drawn by ANOTHER part beside that hole, a board-level
   shape there, and a routed track of another net inside the hole clearance are each still a violation.
7. leak rows: the checks of 6 run against a waiver that leaks to another part's copper, to board-level art, and to
   any copper, and must fail there.
8. a part whose copper touches the pads of ONE net (#995): against the hole of its own plated pad of that net, the
   'own-part-hole' row; against another part's plated pad hole of that net, 0.15 mm off, an accepted, counted
   'footprint-own-copper' row (KiCad reports it as hole_clearance); the same hole on another net, a violation.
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

    def via_free(tag, last=False):
        from mask_openings import lifted
        _f, pcb = pcbs[tag]
        vx = [v for v in pcb.vias if v.net_id == 1]
        pcb.vias = [v for v in pcb.vias if v.net_id != 1]       # (the place asked, the via not on it)
        if last:
            with lifted(pcb):
                return via_free(tag)
        try:
            obs = quiet(build_base_obstacle_map, pcb, cfg, [1, 2])
            quiet(prepare_obstacles_inplace, obs, pcb, cfg, 1, [1, 2], [], {}, build_layer_map(cfg.layers), {})
            gx, gy = coord.to_grid(*VIA_AT)
            return not obs.is_via_blocked(gx, gy)
        finally:
            pcb.vias += vx
    check('2. the map prepared for net A: no via beside the two-net polygon', not via_free('two'))
    check('   ...nor beside the one-pad polygon', not via_free('one'))
    check('   ...where the last question opens it to the pad\'s net, and not the two-net one', via_free('one', last=True) and not via_free('two', last=True))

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


# ---- 4 and 5: a shape covering one pad and touching another (the antenna case)
AFX, AFY = 105.0, 105.0                      # the part's place: pad 1 (net F) at its origin, 0.5 x 0.5
APOLY = (-0.25, -0.25, 2.55, 2.0)            # the shape (part frame): pad 1 under it whole, pad 2 under it in part


def antenna(path, tracks=(), vias=()):
    """a two-layer board: part U2, pad 1 (net F) 0.5 x 0.5 at its origin, pad 2 (net G) 0.9 x 0.5 at (2.1, -0.2),
    and a filled copper polygon drawn at stroke 0 over the whole of pad 1 and part of pad 2; test points of F and G
    off the part. `tracks` [((x0, y0), (x1, y1))] and `vias` [(x, y)] of net F."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    x0, y0, x1, y1 = APOLY
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "F")', '\t(net 2 "G")',
         f'\t(footprint "synth:ANT" (layer "F.Cu") (uuid "{U()}") (at {AFX} {AFY})',
         f'\t\t(property "Reference" "U2" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(fp_poly (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1})) '
         f'(stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{U()}"))',
         f'\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 1 "F") (uuid "{U()}"))',
         f'\t\t(pad "2" smd rect (at 2.1 -0.2) (size 0.9 0.5) (layers "F.Cu" "F.Mask") (net 2 "G") (uuid "{U()}"))',
         '\t)']
    for ref, x, y, net, nid in (('TP3', 105.0, 101.0, 'F', 1), ('TP4', 109.5, 101.0, 'G', 2)):
        L += [f'\t(footprint "synth:TP" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {nid} "{net}") '
              f'(uuid "{U()}"))', '\t)']
    for (a, b), (c, d) in tracks:
        L.append(f'\t(segment (start {a} {b}) (end {c} {d}) (width {TRACK}) (layer "F.Cu") (net 1) (uuid "{U()}"))')
    for (a, b) in vias:
        L.append(f'\t(via (at {a} {b}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net 1) (uuid "{U()}"))')
    for (a, b), (c, d) in (((99, 99), (111, 99)), ((111, 99), (111, 110)), ((111, 110), (99, 110)),
                           ((99, 110), (99, 99))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


LAND = [((AFX, AFY - 3.5), (AFX, AFY))]                     # from the test point down onto pad 1, as KiCad flags
THROUGH = [((AFX, AFY + 1.8), (AFX, AFY))]                 # onto pad 1 across the shape beyond it
OFF_PAD_VIA = (AFX + 1.0, AFY + 1.0)                       # on the shape, 0.75 mm off the pad
ON_PAD_VIA = (AFX, AFY)                                    # on the pad, its ring 0.025 mm from the shape beyond it


def antenna_checks(td, tag, leak_lift=False, leak_check=False):
    """rows 4 (or, leaking, the same checks for 5): {name: passed}"""
    from kicad_parser import parse_kicad_pcb
    import check_drc as CD
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map, build_layer_map, GridCoord
    from routing_context import prepare_obstacles_inplace
    got = {}
    keep_fw, keep_fc = CD.forced_pad_windows, CD._forced_contact
    if leak_lift:
        def leaky(pcb):
            out = keep_fw(pcb)
            for ws in out.values():
                for w in ws:
                    w.within = [s for s in pcb.segments if getattr(s, 'graphic', False)
                                and getattr(s, 'owner_ref', '') == w.pad.component_ref]
                    w.poly = w.shape        # (the window the whole shape: nothing held beyond the pad)
            return out
        CD.forced_pad_windows = leaky
    if leak_check:
        CD._forced_contact = lambda g, net, geom, need: next(
            (w.pad for w in CD._FORCED_WINDOWS.get(CD._graphic_shape_key(g) or ('item', id(g)), [])
             if w.net_id == net), None)
    try:
        bare = os.path.join(td, f'{tag}_bare.kicad_pcb')
        antenna(bare)
        pcb = quiet(parse_kicad_pcb, bare)
        own = CD.graphic_own_pad_nets(pcb)
        gs = [s for s in pcb.segments if getattr(s, 'graphic', False) and getattr(s, 'owner_ref', '') == 'U2']
        lifted = {id(g): own.get(id(g)) for g in gs if own.get(id(g))}
        pad1 = next(p for p in pcb.footprints['U2'].pads if p.pad_number == '1')
        from check_pads import pad_outline_polygon
        from shapely.geometry import Point, Polygon
        pp = Polygon(pad_outline_polygon(pad1)).buffer(1e-6)
        from shapely.geometry import LineString
        got['lift: only pieces along pad 1, for F alone'] = bool(lifted) and all(
            v == frozenset({1}) and LineString([(g.start_x, g.start_y), (g.end_x, g.end_y)]).intersection(pp).length
            > 1e-6 for g in gs for v in [lifted.get(id(g))] if v)
        got['lift: no piece for G'] = not any(2 in v for v in lifted.values())
        cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=CLR, track_width=TRACK,
                              via_size=VIA, via_drill=DRILL, grid_step=0.05)
        coord = GridCoord(cfg.grid_step)
        obs = quiet(build_base_obstacle_map, pcb, cfg, [1, 2])
        quiet(prepare_obstacles_inplace, obs, pcb, cfg, 1, [1, 2], [], {}, build_layer_map(cfg.layers), {})
        cell = lambda x, y: obs.is_blocked(*coord.to_grid(x, y), 0)       # noqa: E731
        got['map for F: pad 1 reached from off the shape'] = not cell(AFX, AFY) and not cell(AFX, AFY - 0.3)
        got['map for F: the shape beyond the pad closed'] = cell(AFX, AFY + 0.4) and cell(AFX + 1.0, AFY + 1.0) \
            and cell(AFX + 1.0, AFY - 0.25) and obs.is_via_blocked(*coord.to_grid(*OFF_PAD_VIA))
        got['map for F: no via on the pad, its ring within the clearance of the shape beyond'] = \
            obs.is_via_blocked(*coord.to_grid(*ON_PAD_VIA))

        def rows(name, **k):
            path = os.path.join(td, f'{tag}_{name}.kicad_pcb')
            antenna(path, **k)
            vs = quiet(CD.run_drc, path, clearance=CLR)
            bad = [v for v in vs if not v.get('accepted') and 'U2' in str(v.get('item2', ''))]
            forced = [v for v in vs if v.get('accepted') == 'forced-contact']
            return bad, forced
        bad, forced = rows('land', tracks=LAND)
        got['check: a track landing on pad 1 off the rest of the shape -- accepted, named, counted'] = \
            not bad and len(forced) == 1 and forced[0].get('pad_ref') == 'U2.1'
        from pad_contact import forced_contacts
        said = [forced_contacts(quiet(parse_kicad_pcb, os.path.join(td, f'{tag}_{n}.kicad_pcb')))
                for n in ('land', )]
        got['route step: the landing disclosed (forced_contacts)'] = said == [[{'pad': 'U2.1', 'net': 'F'}]]
        bad, forced = rows('through', tracks=THROUGH)
        got['check: a track onto pad 1 across the shape beyond it -- refused'] = bool(bad) and not forced
        bad, forced = rows('offvia', vias=[OFF_PAD_VIA])
        got['check: a via of F on the shape outside the pad -- refused'] = bool(bad) and not forced
        got['route step: no forced contact disclosed for a via beside the pad'] = \
            forced_contacts(quiet(parse_kicad_pcb, os.path.join(td, f'{tag}_offvia.kicad_pcb'))) == []
        bad, forced = rows('onvia', vias=[ON_PAD_VIA])
        got['check: a via on pad 1 within the clearance of the shape beyond -- refused'] = bool(bad) and not forced
    finally:
        CD.forced_pad_windows, CD._forced_contact = keep_fw, keep_fc
    return got


with tempfile.TemporaryDirectory() as td:
    for name, ok in antenna_checks(td, 'ant').items():
        check('4. ' + name, ok)
    # 5: each leak must fail a check of 4 that guards it
    leak = antenna_checks(td, 'leaklift', leak_lift=True)
    check('5. a lift leaking past the pad fails a check of the map (the shape beyond the pad open to F)',
          not (leak['map for F: the shape beyond the pad closed']
               and leak['map for F: no via on the pad, its ring within the clearance of the shape beyond']), f'{leak}')
    leak = antenna_checks(td, 'leakcheck', leak_check=True)
    check('5. a checker accepting any contact of F fails the refusal checks',
          not (leak['check: a track onto pad 1 across the shape beyond it -- refused']
               and leak['check: a via of F on the shape outside the pad -- refused']), f'{leak}')


HX, HY, HCL = 104.0, 105.0, 0.2                 # the part's place; the board's copper-to-hole clearance
HPOLY = ((0.0, -0.2), (2.1, -0.2), (2.1, 0.2), (0.0, 0.2))   # (part frame) from pad 1 to pad 2's drill centre


def part_hole(path, owner='part', track=False):
    """a two-layer board: part U5, pad 1 (net F) 0.5 x 0.5 at its origin, pad 2 (net G) a plated 0.9 x 0.5 pad,
    drill 0.3, at (2.1, 0), and a filled stroke-0 polygon on the front from pad 1 to the centre of pad 2's drill --
    drawn by U5 (`owner` 'part'), by another part U6 at the same place whose one pad (net H) is off the polygon
    ('other'), or by the board ('board'). `track`: a back-layer track of net H passing 0.12 mm from that drill."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    pts = ' '.join(f'(xy {x} {y})' for x, y in HPOLY)
    poly = f'(pts {pts}) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{U()}")'
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "F")', '\t(net 2 "G")', '\t(net 3 "H")',
         f'\t(footprint "synth:ANT" (layer "F.Cu") (uuid "{U()}") (at {HX} {HY})',
         f'\t\t(property "Reference" "U5" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))']
    if owner == 'part':
        L.append(f'\t\t(fp_poly {poly})')
    L += [f'\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 1 "F") (uuid "{U()}"))',
          f'\t\t(pad "2" thru_hole rect (at 2.1 0) (size 0.9 0.5) (drill 0.3) (layers "*.Cu" "*.Mask") '
          f'(net 2 "G") (uuid "{U()}"))', '\t)']
    if owner == 'other':
        L += [f'\t(footprint "synth:ART" (layer "F.Cu") (uuid "{U()}") (at {HX} {HY})',
              f'\t\t(property "Reference" "U6" (at 0 2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(fp_poly {poly})',
              f'\t\t(pad "1" smd rect (at -2 1.5) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 3 "H") (uuid "{U()}"))',
              '\t)']
    if owner == 'board':
        bpts = ' '.join(f'(xy {HX + x} {HY + y})' for x, y in HPOLY)
        L.append(f'\t(gr_poly (pts {bpts}) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{U()}"))')
    if track:
        L.append(f'\t(segment (start {HX + 1.4} {HY + 0.32}) (end {HX + 2.8} {HY + 0.32}) (width {TRACK}) '
                 f'(layer "B.Cu") (net 3) (uuid "{U()}"))')
    for (a, b), (c, d) in (((99, 99), (111, 99)), ((111, 99), (111, 110)), ((111, 110), (99, 110)),
                           ((99, 110), (99, 99))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def part_hole_checks(td, tag, waiver=None):
    """rows 6 (or, with a leaking `waiver` for check_drc.own_part_hole, the same checks for 7): {name: passed}"""
    import check_drc as CD
    keep = CD.own_part_hole
    if waiver is not None:
        CD.own_part_hole = waiver
    got = {}
    try:
        def rows(name, **k):
            path = os.path.join(td, f'{tag}_{name}.kicad_pcb')
            part_hole(path, **k)
            vs = quiet(CD.run_drc, path, clearance=CLR, hole_clearance=HCL)
            hole = [v for v in vs if v.get('type') == 'track-hole' and v.get('hole_ref') == 'U5.2']
            return [v for v in hole if not v.get('accepted')], [v for v in hole if v.get('accepted') == 'own-part-hole']
        bad, own = rows('own')
        got["own part: the polygon against its own pad's hole accepted and named, no violation"] = (
            not bad and len(own) == 1 and own[0].get('owner_ref') == 'U5'
            and own[0].get('kicad_class') == 'hole_clearance'
            and '--all-track-errors' in own[0].get('kicad_report', '') and 'no pose' in own[0].get('why', ''))
        bad, own = rows('other', owner='other')
        got["another part's polygon beside that hole: still a violation"] = bool(bad) and not own
        bad, own = rows('board', owner='board')
        got['a board-level shape there: still a violation'] = bool(bad) and not own
        bad, own = rows('track', track=True)
        got["a routed track of another net inside the hole clearance: still a violation, the part's own row kept"] = (
            any(v.get('net2') == 'H' for v in bad) and len(own) == 1)
    finally:
        CD.own_part_hole = keep
    return got


with tempfile.TemporaryDirectory() as td:
    for name, ok in part_hole_checks(td, 'ph').items():
        check('6. ' + name, ok)
    # counted: the CLI's JSON summary
    path = os.path.join(td, 'ph_own.kicad_pcb')
    out = os.path.join(td, 'ph_own.json')
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), path, '--clearance', str(CLR),
                        '--hole-clearance', str(HCL), '--json', out], capture_output=True, text=True, timeout=600)
    summ = json.load(open(out)) if os.path.isfile(out) else {}
    check('6. own part: counted in the JSON summary (own_part_hole 1, violations 0) and named in the warnings',
          summ.get('own_part_hole') == 1 and summ.get('violations') == 0 and "PART'S OWN DRAWING" in r.stdout,
          f"{ {k: summ.get(k) for k in ('own_part_hole', 'violations')} } rc {r.returncode}")
    # 7: each leak must fail a check of 6 that guards it
    leak = part_hole_checks(td, 'leakpart', waiver=lambda c, k: bool(
        getattr(c, 'graphic', False) and not c.net_id and (getattr(c, 'owner_ref', '') or '')))
    check("7. a waiver leaking to another part's copper fails its check",
          not leak["another part's polygon beside that hole: still a violation"], f'{leak}')
    leak = part_hole_checks(td, 'leakboard', waiver=lambda c, k: bool(getattr(c, 'graphic', False) and not c.net_id))
    check('7. a waiver leaking to board-level art fails its check',
          not leak['a board-level shape there: still a violation'], f'{leak}')
    # ...and routed copper is not asked about: no waiver can let it pass
    leak = part_hole_checks(td, 'leakany', waiver=lambda c, k: True)
    check('7. a waiver that says yes to any copper lets no routed track pass',
          leak["a routed track of another net inside the hole clearance: still a violation, the part's own row kept"],
          f'{leak}')


def one_net(path, case):
    """a two-layer board: part U7 draws a filled stroke-0 copper tab over its own pad 1 (net G), so its copper touches
    one net; 0.15 mm off the tab's edge, the hole of a plated pad (drill 0.5, ring 0.05): U7's own pad 2 on G
    (`case` 'ownpad'), another part J7's pad on G ('other'), or J7's pad on another net H ('othernet')."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    pin = '(size 0.6 0.6) (drill 0.5) (layers "*.Cu" "*.Mask")'
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "G")', '\t(net 2 "H")',
         f'\t(footprint "synth:TAB" (layer "F.Cu") (uuid "{U()}") (at {HX} {HY})',
         f'\t\t(property "Reference" "U7" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(fp_poly (pts (xy -0.5 -0.5) (xy 1.5 -0.5) (xy 1.5 0.5) (xy -0.5 0.5)) (stroke (width 0) (type solid)) '
         f'(fill yes) (layer "F.Cu") (uuid "{U()}"))',
         f'\t\t(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "G") (uuid "{U()}"))']
    if case == 'ownpad':
        L.append(f'\t\t(pad "2" thru_hole circle (at 1.9 0) {pin} (net 1 "G") (uuid "{U()}"))')
    L.append('\t)')
    if case in ('other', 'othernet'):
        nid, net = (1, 'G') if case == 'other' else (2, 'H')
        L += [f'\t(footprint "synth:PIN" (layer "F.Cu") (uuid "{U()}") (at {HX + 1.9} {HY})',
              f'\t\t(property "Reference" "J7" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" thru_hole circle (at 0 0) {pin} (net {nid} "{net}") (uuid "{U()}"))', '\t)']
    for (a, b), (c, d) in (((99, 99), (111, 99)), ((111, 99), (111, 110)), ((111, 110), (99, 110)),
                           ((99, 110), (99, 99))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


with tempfile.TemporaryDirectory() as td:
    import check_drc as CD
    got = {}
    for case in ('ownpad', 'other', 'othernet'):
        path = os.path.join(td, f'one_{case}.kicad_pcb')
        one_net(path, case)
        out = os.path.join(td, f'one_{case}.json')
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), path, '--clearance',
                            str(CLR), '--hole-clearance', str(HCL), '--json', out],
                           capture_output=True, text=True, timeout=600)
        summ = json.load(open(out)) if os.path.isfile(out) else {}
        hole = [v for v in summ.get('items', []) if v.get('type') == 'track-hole']
        got[case] = (summ, hole, r.stdout)
    summ, hole, _o = got['ownpad']
    check("8. a one-net part's copper against its own pad's hole: the own-part-hole row, counted",
          [(v.get('accepted'), v.get('hole_ref')) for v in hole] == [('own-part-hole', 'U7.2')]
          and summ.get('own_part_hole') == 1 and summ.get('violations') == 0, f'{hole}')
    summ, hole, o = got['other']
    check("8. ... against another part's hole of its net: an accepted footprint-own-copper row, named and counted",
          [(v.get('accepted'), v.get('hole_ref'), v.get('owner'), v.get('kicad_class')) for v in hole]
          == [('footprint-own-copper', 'J7.1', 'U7', 'hole_clearance')]
          and summ.get('violations') == 0 and summ.get('own_part_hole') == 0
          and summ.get('footprint_own_copper', 0) >= 1 and 'a hole of that net' in o, f'{hole}')
    summ, hole, _o = got['othernet']
    check('8. ... the same hole on another net: a violation',
          [(v.get('accepted'), v.get('hole_ref'), v.get('net1')) for v in hole] == [(None, 'J7.1', 'H')]
          and summ.get('violations', 0) >= 1, f'{hole}')

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
