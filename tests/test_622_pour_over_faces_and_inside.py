#!/usr/bin/env python3
"""A pour drawn over a board's faces and its inner layers in ONE zone is no join of the pads beneath a part
(awx/field_ties.py: _zone_blocks, without_outer_pours, tied_by_copper).

  python3 tests/test_622_pour_over_faces_and_inside.py

The ties of a group's supply pads are asked for on a view of the board without the outer pours of a net poured inside too: a
pad such a pour alone joins is a pad to tie, by a via to its plane, since the lanes cut the pour on its face. Zones were read
off the text, a layer list taken as written. A ground over the faces and the inner layers in one zone -- as many a board has
it -- is not `on the faces alone`, so it stayed whole in the view; so did KiCad 6's `F&B.Cu`, and any zone of a file indented
with spaces. Every ground pad was taken for joined, none given its via, and nothing said.

1. one zone over the faces and an inner layer: it is left the inner one, its fill with it, the faces' fills gone;
2. the same whatever the spelling: `*.Cu`, names without quotes, a file indented with spaces;
3. both faces in one zone (`F&B.Cu`, or named), the net poured inside by another: that zone goes;
4. a net poured on the faces alone keeps its pour -- unless it is named -- and a zone on inner layers, a rule area, a
   footprint's own pour and a mask opening are not touched;
5. on a board: a capacitor's ground pad with no via is NOT tied, under such a pour as under two zones; with a via beside it
   it is, by the inner layer.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router')]
import field_ties as ft  # noqa: E402

BAD, N = [], [0]


def check(what, got, want):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f' -- got {got}, not {want}'))


SQ = '(polygon (pts (xy 1 1) (xy 39 1) (xy 39 19) (xy 1 19)))'
STACK = '(layers\n\t\t(0 "F.Cu" signal)\n\t\t(1 "In1.Cu" signal)\n\t\t(2 "In2.Cu" signal)\n\t\t(31 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)'


def zone(layers, net='GND', fills=(), more=''):
    """a pour of `net` on `layers`, the token as the file writes it, with a stored fill on each of `fills`"""
    f = ''.join(f'\n\t\t(filled_polygon\n\t\t\t(layer "{la}")\n\t\t\t(pts (xy 1 1) (xy 39 1) (xy 39 19)))' for la in fills)
    return f'\n\t(zone\n\t\t(net {dict(GND=1, RAIL=2)[net]})\n\t\t(net_name "{net}")\n\t\t{layers}\n\t\t(hatch edge 0.5){more}\n\t\t{SQ}{f}\n\t)'


def after(zones, also=(), spaces=False):
    """(how many zones the view loses or cuts, [(net, the layers it pours on)] left) and the text left"""
    text = f'(kicad_pcb\n\t(version 20241229)\n\t{STACK}' + zones + '\n)\n'
    if spaces:
        text = text.replace('\t', '  ')
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, 'b.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(text)
        n = ft.without_outer_pours(p, ['F.Cu', 'B.Cu'], also)
        with open(p, encoding='utf-8') as f:
            text = f.read()
    return (n, sorted((nm, sorted(ls)) for _a, _b, nm, ls in ft._zone_blocks(text))), text


got, text = after(zone('(layers "F.Cu" "In1.Cu" "B.Cu")', fills=('F.Cu', 'In1.Cu', 'B.Cu')))
check('1. a pour over the faces and an inner layer in one is left the inner one', got, (1, [('GND', ['In1.Cu'])]))
check('1. ...and its fill, the faces\' gone', [text.count(f'(filled_polygon\n\t\t\t(layer "{la}")') for la in ('F.Cu', 'In1.Cu', 'B.Cu')], [0, 1, 0])
check('2. `*.Cu`: every inner layer', after(zone('(layers *.Cu)'))[0], (1, [('GND', ['In1.Cu', 'In2.Cu'])]))
check('2. names without quotes', after(zone('(layers F.Cu In2.Cu)'))[0], (1, [('GND', ['In2.Cu'])]))
check('2. a file indented with spaces', after(zone('(layers "F.Cu" "In1.Cu" "B.Cu")'), spaces=True)[0], (1, [('GND', ['In1.Cu'])]))
for token in ('(layers F&B.Cu)', '(layers "F&B.Cu")', '(layers "F.Cu" "B.Cu")'):
    check(f'3. both faces in one zone, {token}, the net poured inside by another', after(zone(token) + zone('(layer "In1.Cu")'))[0],
          (1, [('GND', ['In1.Cu'])]))
check('4. a net poured on the faces alone keeps its pour', after(zone('(layers F&B.Cu)', 'RAIL'))[0], (0, [('RAIL', ['B.Cu', 'F.Cu'])]))
check('4. ...unless it is named', after(zone('(layers F&B.Cu)', 'RAIL'), {'RAIL'})[0], (1, []))
AREA = '\n\t(zone\n\t\t(net 0)\n\t\t(net_name "")\n\t\t(layers "F.Cu" "In1.Cu")\n\t\t(keepout (tracks not_allowed) (vias allowed))\n\t\t' + SQ + '\n\t)'
OWN = '\n\t(footprint "t:P"\n\t\t(layer "F.Cu")' + zone('(layers "F.Cu" "In1.Cu")').replace('\n\t', '\n\t\t') + '\n\t)'
still = zone('(layers "In1.Cu" "In2.Cu")') + AREA + OWN + zone('(layer "F.Mask")')
got, text = after(still)
check('4. a zone inside, a rule area, a footprint\'s own pour and a mask opening are not touched', (got[0], still in text), (0, True))


# ---- 5. a tie asked for or not
def board(zones, via):
    """a ground pad of C1 on the front, bare but for a stub and a via with `via`, and J1's ground pin through the board"""
    pad = lambda n, kind, x, size, la, net: (f'(pad "{n}" {kind} rect (at {x} 0) (size {size} {size}) '                      # noqa: E731
                                             f'{"(drill 0.6) " if kind == "thru_hole" else ""}(layers {la}) (net {net}))')
    fps = (f'\n\t(footprint "t:C"\n\t\t(layer "F.Cu")\n\t\t(at 10 10)\n\t\t(property "Reference" "C1" (at 0 -2) (layer "F.SilkS"))\n\t\t'
           + pad(1, 'smd', -0.5, 0.6, '"F.Cu" "F.Mask"', '2 "RAIL"') + '\n\t\t' + pad(2, 'smd', 0.5, 0.6, '"F.Cu" "F.Mask"', '1 "GND"') + '\n\t)'
           + '\n\t(footprint "t:J"\n\t\t(layer "F.Cu")\n\t\t(at 30 10)\n\t\t(property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))\n\t\t'
           + pad(1, 'thru_hole', 0, 1.2, '"*.Cu" "*.Mask"', '1 "GND"') + '\n\t)')
    tie = ('\n\t(segment (start 10.5 10) (end 11.5 10) (width 0.2) (layer "F.Cu") (net 1) (uuid "s1"))'
           '\n\t(via (at 11.5 10) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1) (uuid "v1"))') if via else ''
    return (f'(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n\t(general (thickness 1.6))\n\t{STACK}\n\t(setup (pad_to_mask_clearance 0))'
            f'\n\t(net 0 "")\n\t(net 1 "GND")\n\t(net 2 "RAIL"){fps}{tie}{zones}'
            '\n\t(gr_rect (start 0 0) (end 40 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')


def tied(zones, via=False):
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        p = os.path.join(td, 'b.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board(zones, via))
        return ft.tied_by_copper(p, [q for q in ft._load(p).footprints['C1'].pads if q.net_name == 'GND'])


apart, whole = zone('(layer "F.Cu")') + zone('(layer "In1.Cu")') + zone('(layer "B.Cu")'), zone('(layers "F.Cu" "In1.Cu" "B.Cu")')
check('5. a bare ground pad under three zones, one a layer: not tied', tied(apart), set())
check('5. ...under one zone over all three: not tied either', tied(whole), set())
check('5. ...with a via beside it: tied, by the inner layer', (tied(apart, True), tied(whole, True)), ({('C1', '2')}, {('C1', '2')}))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
