#!/usr/bin/env python3
"""A part's copper SHAPE is one shape on both parse paths: the live path gives
every piece its shape's uuid, as the text parser does.

A drawn polygon is one item in KiCad and several perimeter segments here. Which
pieces make one shape is read off their shared uuid (check_drc._graphic_shape_key),
and since the two-net shape rule (#908 of a shape) and the forced pad windows,
the ROUTER reads it too: a shape touching pads of two nets is lifted for neither
(check_drc.graphic_own_pad_nets, which the obstacle map stamps), and a pad such
a shape covers is reached through a window of it (forced_pad_windows). The text
parser gave each piece the shape's `(uuid ...)`; the live path
(kicad_parser.pcbnew_graphic_copper, the GUI's build_pcb_data_from_board) gave
none, so on the GUI every edge of a polygon was a shape of its own: a polygon
between two pads of different nets, each edge touching one, was lifted edge by
edge for each pad's net, and the GUI's router could lay a via of one of them
beside the polygon where the CLI's could not.

One board -- a polygon bridging two pads of two nets, a polygon over one pad's
edge, a polygon covering one pad and touching another, and a board-level
polygon -- is read by both paths, and:

  1. both paths read the same copper pieces;
  2. every live piece carries its shape's uuid, the text path's;
  3. the pieces make the same shapes on both paths (_graphic_shape_key);
  4. the own-pad lift is the same on both paths: no piece of the bridging
     polygon is lifted, the one-pad polygon is lifted for its pad's net;
  5. the bridging pieces (graphic_bridges) and the forced pad windows
     (forced_pad_windows, with the pieces along each) are the same.

ipc-migration: the live path here is the KIPY builder
(`kicad_parser.build_pcb_data_from_board` over a kipy board, whose copper
graphics come from `kipy_graphic_copper`), not main's pcbnew one, so the
live board is the same board built by hand from REAL kipy objects
(tests/gui_parity/kipy_hand_board.py, as tests/test_1279_kipy_builder_parity.py
builds its own), each polygon carrying the uuid its text block carries, and
the builder runs with the adapter naming the text file as the open document.
It runs in-process under any python with kipy, else re-execs into KiCad's
(headless_plan.reexec_into_kicad), and exits 77 (SKIP) only when there is
none. NOT COVERED: that a live KiCad hands a footprint's shape over IPC with
the uuid its file carries (nothing here talks to KiCad).

    python3 tests/test_graphic_shape_uuid_pcbnew.py
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import uuid

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(TESTS_DIR, 'gui_parity'))

from run_utils import evidence  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77

TWO_PADS = (('1', (-2, 0), (2.5, 1.8), 1, 'A'), ('2', (2, 0), (2.5, 1.8), 2, 'B'))
#: (ref, x, y, polygon (x0, y0, x1, y1) in the part's frame, pads, stroke)
PARTS = (('U1', 105, 105, (-0.9, -0.5, 0.9, 0.5), TWO_PADS, 0.1),
         ('U2', 115, 105, (-0.9, -0.5, 0.6, 0.5), TWO_PADS, 0.1),
         ('U3', 105, 115, (-0.25, -0.25, 2.55, 2.0),
          (('1', (0, 0), (0.5, 0.5), 1, 'A'), ('2', (2.1, -0.2), (0.9, 0.5), 2, 'B')), 0))
BOARD_POLY = ((120, 112), (124, 112), (124, 116), (120, 116))
EDGE = (((98, 100), (128, 100)), ((128, 100), (128, 120)),
        ((128, 120), (98, 120)), ((98, 120), (98, 100)))


def _rect(x0, y0, x1, y1):
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def board_text(shape_uuid):
    """Three parts and a board-level polygon on F.Cu. U1: pads 1 (net A) and 2
    (net B) 4 mm apart, a filled polygon over both pads' inner edges, no one
    edge touching both. U2: the same pads, the polygon over pad 1's edge alone.
    U3: pad 1 (net A) wholly under a filled polygon that also covers part of
    pad 2 (net B). `shape_uuid`: {ref or 'board': the polygon's uuid}, shared
    with the kipy board."""
    U = lambda: str(uuid.uuid4())  # noqa: E731

    def part(ref, x, y, poly, pads, stroke):
        pts = ' '.join(f'(xy {px} {py})' for px, py in _rect(*poly))
        out = [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
               f'\t\t(property "Reference" "{ref}" (at 0 -2.5 0) (layer "F.SilkS") (uuid "{U()}") '
               '(effects (font (size 0.5 0.5) (thickness 0.08))))',
               f'\t\t(fp_poly (pts {pts}) '
               f'(stroke (width {stroke}) (type solid)) (fill yes) (layer "F.Cu") (uuid "{shape_uuid[ref]}"))']
        for num, (px, py), (sx, sy), nid, net in pads:
            out.append(f'\t\t(pad "{num}" smd rect (at {px} {py}) (size {sx} {sy}) '
                       f'(layers "F.Cu" "F.Mask") (net {nid} "{net}") (uuid "{U()}"))')
        return out + ['\t)']

    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) '
         '(3 "B.Mask" user) (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "A")', '\t(net 2 "B")']
    for spec in PARTS:
        L += part(*spec)
    pts = ' '.join(f'(xy {x} {y})' for x, y in BOARD_POLY)
    L.append(f'\t(gr_poly (pts {pts}) '
             f'(stroke (width 0.1) (type solid)) (fill yes) (layer "F.Cu") (uuid "{shape_uuid["board"]}"))')
    for (a, b), (c, d) in EDGE:
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    return '\n'.join(L) + '\n'


def kipy_board(shape_uuid):
    """The same board as REAL kipy objects, in the board frame."""
    import kipy_hand_board as kh
    bt = kh.bt
    b = kh.HandBoard(('A', 'B'))
    for ref, x, y, (x0, y0, x1, y1), pads, stroke in PARTS:
        fp = b.footprint(ref, (x, y))
        items = [kh.polygon([(x + px, y + py) for px, py in _rect(x0, y0, x1, y1)],
                            bt.BL_F_Cu, stroke, True, shape_uuid[ref])]
        for num, (px, py), size, _nid, net in pads:
            items.append(kh.smd_pad(num, (x + px, y + py), b.nets[net], bt.PSS_RECTANGLE, size))
        kh.add_items(fp, items)
    b.shapes.append(kh.polygon(BOARD_POLY, bt.BL_F_Cu, 0.1, True, shape_uuid['board']))
    for a, c in EDGE:
        b.edge_line(a, c)
    return b


def sig(s):
    ends = sorted([(round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))])
    return '%s|%s|%s' % (getattr(s, 'owner_ref', '') or '-', s.layer, ends)


def read(p):
    import check_drc as CD
    gs = [s for s in p.segments if getattr(s, 'graphic', False)]
    name = lambda n: p.nets[n].name if n in p.nets else str(n)  # noqa: E731
    shapes = {}
    for g in gs:
        shapes.setdefault(CD._graphic_shape_key(g) or ('item', id(g)), []).append(sig(g))
    own = CD.graphic_own_pad_nets(p)
    bridges = CD.graphic_bridges(p)
    by_id = {id(g): g for g in gs}
    windows = sorted('%s.%s:%s:%d' % (w.pad.component_ref, w.pad.pad_number, name(w.net_id), len(w.within))
                     for ws in CD.forced_pad_windows(p).values() for w in ws)
    return {'pieces': sorted(sig(g) for g in gs),
            'uuid': {sig(g): (g.uuid or '').lower() for g in gs},
            'shapes': sorted(sorted(v) for v in shapes.values()),
            'lift': {sig(g): sorted(name(n) for n in own[id(g)]) for g in gs if id(g) in own},
            'bridges': sorted(sig(by_id[i]) for i in bridges if i in by_id),
            'windows': windows}


def main():
    try:
        import kipy_hand_board  # noqa: F401
    except Exception as e:                                       # noqa: BLE001
        import headless_plan
        headless_plan.reexec_into_kicad(os.path.abspath(__file__))
        print(f"SKIP: kipy is not importable ({type(e).__name__}: {e}) and no KiCad python "
              f"with it was found; install kicad-python, which requirements.txt lists on this branch")
        return SKIP_EXIT
    from kicad_parser import parse_kicad_pcb
    import kipy_hand_board as kh
    d = tempfile.mkdtemp(prefix='tgsu_')
    try:
        shape_uuid = {k: str(uuid.uuid4()) for k in ('U1', 'U2', 'U3', 'board')}
        src = os.path.join(d, 'shapes.kicad_pcb')
        with open(src, 'w', encoding='utf-8', newline='\n') as f:
            f.write(board_text(shape_uuid))
        evidence(src, 'the shapes board')
        with contextlib.redirect_stdout(io.StringIO()):
            text = parse_kicad_pcb(src)
            live = kh.build(kipy_board(shape_uuid), src)
        t, lv = read(text), read(live)
        fails = []

        def ck(name, cond, detail=''):
            print(f"  {'PASS' if cond else 'FAIL'}  {name}" + ('' if cond else f'  [{detail}]'))
            if not cond:
                fails.append(name)

        u1 = [p for p in t['pieces'] if p.startswith('U1|')]
        u2 = [p for p in t['pieces'] if p.startswith('U2|')]
        # (the fixture: the text path is the reference the live path is held to)
        ck('the fixture: each part polygon and the board polygon parse as four pieces',
           len(u1) == 4 and len(u2) == 4 and len(t['pieces']) == 16, str(len(t['pieces'])))
        ck('the fixture: the text path reads U1\'s polygon as one shape, lifted for neither net',
           sorted(u1) in t['shapes'] and not any(p in t['lift'] for p in u1), json.dumps(t['lift']))
        ck('1. both paths read the same copper pieces', t['pieces'] == lv['pieces'],
           json.dumps(sorted(set(t['pieces']) ^ set(lv['pieces'])))[:600])
        missing = sorted(p for p in t['pieces'] if not lv['uuid'].get(p))
        ck('2. every live piece carries its shape\'s uuid, the text path\'s',
           not missing and lv['uuid'] == t['uuid'], f'{len(missing)} without one: {missing[:3]}')
        ck('3. the pieces make the same shapes on both paths', lv['shapes'] == t['shapes'],
           f'text {len(t["shapes"])} shape(s), live {len(lv["shapes"])}')
        ck('4. the own-pad lift is the same on both paths', lv['lift'] == t['lift'],
           f'text {json.dumps(t["lift"])} live {json.dumps(lv["lift"])}'[:800])
        ck('   ...no piece of the bridging polygon is lifted on the live path',
           not any(p in lv['lift'] for p in u1), json.dumps({p: lv['lift'][p] for p in u1 if p in lv['lift']}))
        ck('   ...and the one-pad polygon keeps its lift for its pad\'s net on the live path',
           any(lv['lift'].get(p) == ['A'] for p in u2), json.dumps({p: lv['lift'].get(p) for p in u2}))
        ck('5. the bridging pieces are the same on both paths', lv['bridges'] == t['bridges'],
           f'text {len(t["bridges"])} live {len(lv["bridges"])}')
        ck('   ...and the forced pad windows', lv['windows'] == t['windows'] and t['windows'],
           f'text {t["windows"]} live {lv["windows"]}')
        print(f'{10 - len(fails)}/10 checks passed')
        return 1 if fails else 0
    finally:
        shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
