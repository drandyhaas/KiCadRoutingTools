#!/usr/bin/env python3
"""An array ball's escape is not offered where its via would stand on foreign filled copper (awx/joint_escape.py).

  python3 tests/test_622_escape_filled_copper.py

A ball's escape may drop a via -- in its own pad, or a dog-bone's beside it -- and a via spans the stack. Where a
drawn, filled copper shape of ANOTHER net lies under that site on any layer (a rail's fill drawn on the far side of
the board beneath the array), the via shorts the two nets. An escape's obstacle model reads a drawn shape as the
strokes of its OUTLINE: a track that crosses the outline is refused, a via wholly inside it -- its escape running
on under the shape, or on another layer -- is not. The interior is asked of check_drc.FilledCopperGate, as a row
part's escapes already ask it.

On a real array's menus (a slice of its nets, every move kind), with one of the slice's nets drawn as a filled
shape on the far layer under the WHOLE array and the ground round it, so that no escape crosses its outline:

1. the check bites: without the shape a ball of another net is offered moves with a via;
2. with the shape, no ball is offered a move whose via the gate refuses;
3. ...and that ball still has moves (its surface escapes);
4. the ball of the shape's OWN net keeps its whole menu;
5. ...its net is not refused a via by the shape.
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
AWX = os.path.join(ROOT, 'awx')
sys.path.insert(0, AWX)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.chdir(AWX)

import joint_escape as je  # noqa: E402
from check_drc import FilledCopperGate  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BOARD = os.path.join(AWX, 'fb_t2q_pairs.kicad_pcb')
REF = 'DU1'
N_NETS = 20
GROW = 8.0              # mm: the drawn shape, the array's own box and this much round it -- every escape ends inside
FAIL = []


def check(ok, what):
    print(('ok    ' if ok else 'FAIL  ') + what)
    if not ok:
        FAIL.append(what)


def quiet_parse(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def menus(pcb, nets):
    with contextlib.redirect_stdout(io.StringIO()):
        return je.build_menus(pcb, REF, [], nets, ['F.Cu', 'B.Cu'], climb=2, street=2)


def sites(bm, k):
    return sorted({(round(m.site[0], 4), round(m.site[1], 4)) for m in bm.menu[k] if m.site is not None})


pcb = quiet_parse(BOARD)
foot = pcb.footprints[REF]
by_net = {}
for p in foot.pads:
    if p.net_name:
        by_net.setdefault(p.net_name, []).append(p)
nets = sorted(n for n, ps in by_net.items() if len(ps) == 1)[:N_NETS]
bm0 = menus(pcb, nets)
with_site = [k for k in bm0.menu if sites(bm0, k)]
check(len(with_site) >= 2, f'the fixture: {len(with_site)} ball(s) of the slice offered a move with a via')
if len(with_site) >= 2:
    k_hit = with_site[0]
    pad_hit = bm0.items[k_hit][1]
    sx, sy = sites(bm0, k_hit)[0]
    far = max(with_site[1:], key=lambda k: (bm0.items[k][1].global_x - sx) ** 2 + (bm0.items[k][1].global_y - sy) ** 2)
    # (the shape's net: the far ball's -- a net the array fans, as the ball's own is)
    rail = pcb.nets[bm0.items[far][1].net_id]
    xs_, ys_ = [q.global_x for q in foot.pads], [q.global_y for q in foot.pads]
    x0, y0, x1, y1 = min(xs_) - GROW, min(ys_) - GROW, max(xs_) + GROW, max(ys_) + GROW
    poly = (f'\t(gr_poly\n\t\t(pts (xy {x0:.4f} {y0:.4f}) (xy {x1:.4f} {y0:.4f}) '
            f'(xy {x1:.4f} {y1:.4f}) (xy {x0:.4f} {y1:.4f}))\n'
            f'\t\t(stroke (width 0) (type solid))\n\t\t(fill yes)\n\t\t(layer "B.Cu")\n'
            f'\t\t(net "{rail.name}")\n\t\t(uuid "{uuid.uuid4()}")\n\t)\n')
    txt = open(BOARD, encoding='utf-8').read()
    end = txt.rstrip().rfind(')')
    with tempfile.TemporaryDirectory() as td:
        b = os.path.join(td, 'filled.kicad_pcb')
        with open(b, 'w', encoding='utf-8') as f:
            f.write(txt[:end] + poly + txt[end:])
        pcb1 = quiet_parse(b)
        gate = FilledCopperGate(pcb1)
        check(bool(gate), 'the fixture: the drawn square is read as filled copper')
        sz = bm0.sz
        size = 2 * min([sz['vr']] + [r for r, _d in sz.get('drop_vias') or ()])
        refused = lambda k, s: gate.via_hit(s[0], s[1], size, bm0.items[k][1].net_id, sz['cl']) is not None  # noqa: E731
        check(refused(k_hit, (sx, sy)),
              f"1. without the shape {k_hit} is offered a via at ({sx}, {sy}), which the gate refuses over the shape")
        bm1 = menus(pcb1, nets)
        bad = [(k, s) for k in bm1.menu for s in sites(bm1, k) if refused(k, s)]
        check(not bad, f'2. with the shape no ball is offered a move whose via the gate refuses -- {bad[:3]}')
        check(len(bm1.menu[k_hit]) > 0 and len(bm1.menu[k_hit]) < len(bm0.menu[k_hit]),
              f'3. {k_hit} keeps its other moves ({len(bm0.menu[k_hit])} -> {len(bm1.menu[k_hit])})')
        check(len(bm1.menu[far]) == len(bm0.menu[far]) and sites(bm1, far) == sites(bm0, far),
              f"4. the ball of the shape's own net ({far}) keeps its whole menu")
        check(gate.via_hit(sx, sy, size, rail.net_id, sz['cl']) is None,
              "5. ...and its net is not refused a via by the shape")

print(f'{"FAILED: " + str(len(FAIL)) if FAIL else "all checks passed"}')
sys.exit(1 if FAIL else 0)
