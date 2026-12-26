#!/usr/bin/env python3
"""#1313: on a board that declares no stackup a via has the height KiCad gives
it there.

KiCad measures such a board through a default stackup it makes from the
board's thickness: 0.035 mm a copper layer, 0.01 mm a solder mask, the rest
shared evenly between the copper layers. The measure here charged its vias
nothing, so a net with two through vias read 3.16 mm short of KiCad's figure
on a 1.6 mm board, and a group matched by it was not matched for KiCad.

Checks, every height as kicad-cli 10.0.6 reported it for these very boards
(a 20 mm track with one via halfway, `length_out_of_range`'s actual less 20):
  1. two and four layers, the masks there or not, no thickness declared
     (KiCad takes 1.6 mm), a thickness its copper alone uses up;
  2. the router's own route length charges a through via the same height;
  3. a declared stackup is read as it was, and a board that declares none
     still says so: no impedance is worked out on a default.

    python3 tests/test_1313_via_height_without_stackup.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))

import net_queries as nq                               # noqa: E402
from kicad_parser import parse_kicad_pcb               # noqa: E402
from synth import RoutingBoard                         # noqa: E402

failures = []
TWO, FOUR = ('F.Cu', 'B.Cu'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
THICK = '(thickness 1.6) '
MASKS = '(39 "F.Mask" user) (38 "B.Mask" user) '
OWN = ('(stackup (layer "F.Cu" (type "copper") (thickness 0.05))'
       ' (layer "dielectric 1" (type "core") (thickness 0.7))'
       ' (layer "B.Cu" (type "copper") (thickness 0.05)))')

#: (what, layers, what the board's text says otherwise, kicad-cli 10.0.6's
#: height of a via between the layers' first and second, first and third, ...)
BOARDS = [
    ('two layers', TWO, {}, [1.58]),
    ('no thickness declared', TWO, {THICK: ''}, [1.58]),
    ('four layers', FOUR, {}, [0.5325, 1.0475, 1.58, 0.515, 1.0475, 0.5325]),
    ('no solder masks', FOUR, {MASKS: ''},
     [0.5392, 1.0608, 1.6, 0.5217, 1.0608, 0.5392]),
    ('thinner than its copper', FOUR, {THICK: '(thickness 0.1) '},
     [0.0325, 0.0475, 0.08, 0.015, 0.0475, 0.0325]),
    ('a stackup of its own', TWO, {'(setup ': f'(setup {OWN} '}, [0.8]),
]


def check(label, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'} {label}  {'' if ok else detail}")
    if not ok:
        failures.append(label)


def text(layers, otherwise):
    """a net for every two of `layers`: 10 mm of track on each, a via between"""
    b, n = RoutingBoard(w=40, h=40, layers=layers), 0
    for i, a in enumerate(layers):
        for z in layers[i + 1:]:
            net, y, n = f'V{n}', 5 + 4 * n, n + 1
            b.pad(f'A{n}', 5, y, net, tht=True)
            b.pad(f'B{n}', 25, y, net, tht=True)
            b.seg(5, y, 15, y, net, layer=a)
            b.seg(15, y, 25, y, net, layer=z)
            b.via(15, y, net)
    out = b.text()
    for was, now in otherwise.items():
        assert was in out, was
        out = out.replace(was, now, 1)
    return out


def main():
    nq.use_length_measure_release('10.0.6')
    with tempfile.TemporaryDirectory() as td:
        for what, layers, otherwise, kicad in BOARDS:
            path = os.path.join(td, 'board.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text(layers, otherwise))
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items()}
            got = [round(nq.net_match_length(pcb, ids[f'V{k}']) - 20, 4)
                   for k in range(len(kicad))]
            check(f'{what}: the heights KiCad reports', got == kicad, f'{got}, KiCad {kicad}')
            through = ids[f'V{layers.index("B.Cu") - 1}']
            own = nq.calculate_route_length(
                [s for s in pcb.segments if s.net_id == through],
                [v for v in pcb.vias if v.net_id == through], pcb) - 20
            check(f'{what}: the router charges a through via that',
                  abs(own - kicad[layers.index('B.Cu') - 1]) < 1e-4, str(own))
            declared = len(pcb.board_info.stackup)
            check(f'{what}: the board is said to declare what it declares',
                  declared == (3 if OWN in ''.join(otherwise.values()) else 0), str(declared))


if __name__ == '__main__':
    main()
    print('ok' if not failures else f'FAILED: {failures}')
    sys.exit(1 if failures else 0)
