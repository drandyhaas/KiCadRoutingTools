#!/usr/bin/env python3
"""The bus step's tie pass keeps a tie whose run ends on a via's RIM (awx/field_ties.py: pieces, _pass).

  python3 tests/test_622_tie_run_on_via_rim.py

The pass runs route.py on a copy of the board and keeps, of the copper it lays, the pieces that reach a pad to tie. A
run may end 0.15 mm off the centre of a 0.3 mm via: its copper is inside the barrel by about half its width, and the graders,
the router and KiCad read the two joined. Read by whether the end's centre stands on the via, the run was a piece of its
own that reached no pad: it was left out, the via and the stub on the pad were kept and counted a tie, and the net shipped
open at that pad.

1. pieces: items whose copper touches are one piece -- a run ending on a via's rim, a run ending on another run's edge;
   copper that does not touch is not, nor copper of another net or of another layer;
2. _pass on a made board, route.py's answer given: the whole tie is kept, and the pad it counts tied is tied on the board
   it writes (tied_by_copper).
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router', 'tests')]
import field_ties as ft  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from kicad_writer import add_tracks_and_vias_to_pcb  # noqa: E402
from synth import board_text, footprint_text, make_seg, make_via  # noqa: E402

fails = []
WID, SIZE = 0.09, 0.3


def check(what, got, want):
    print(f'{"ok  " if got == want else "FAIL"} {what}: {got}' + ('' if got == want else f', wanted {want}'))
    if got != want:
        fails.append(what)


def S(x1, y1, x2, y2, net=1, layer='B.Cu'):
    return make_seg(x1, y1, x2, y2, net_id=net, width=WID, layer=layer)


def one(segs, vias):
    return len({pc for _k, _o, pc in ft.pieces(segs, vias)}) == 1


via = make_via(5.0, 5.0, net_id=1, size=SIZE, drill=0.15)
check('1. a run ending on the via\'s rim is one piece with it', one([S(1, 5, 4.85, 5)], [via]), True)
check('1. ...one ending where the two only just touch no longer', one([S(1, 5, 5 - (SIZE + WID) / 2, 5)], [via]), False)
check('1. ...one of another net at the rim is none', one([S(1, 5, 4.85, 5, net=2)], [via]), False)
check('1. a run ending on another run\'s edge is one piece with it', one([S(1, 5, 4.92, 5), S(5, 1, 5, 9)], []), True)
check('1. ...on another layer is none', one([S(1, 5, 4.92, 5), S(5, 1, 5, 9, layer='F.Cu')], []), False)

# 2. U1's pad with the lane's own run and via; R1's pad 10 mm on, to be tied: route.py lays a run on B.Cu from the lane's
# via that ends on the rim of the via beside R1's pad, and a stub from that via to the pad
td = tempfile.mkdtemp(prefix='tie_rim.')
try:
    text = board_text(footprint_text('U1', 10, 10, pad_net=1) + footprint_text('R1', 20, 10, pad_net=1), nets=(0, 1))
    raw, field = os.path.join(td, 'raw.kicad_pcb'), os.path.join(td, 'field.kicad_pcb')
    with open(raw, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        a = parse_kicad_pcb(raw)
    at = {r: a.footprints[r].pads[0] for r in ('U1', 'R1')}
    (ux, uy), (rx, ry) = ((p.global_x, p.global_y) for p in at.values())
    trk = lambda x1, y1, x2, y2, lay: {'start': (x1, y1), 'end': (x2, y2), 'width': WID, 'layer': lay, 'net_id': 1}  # noqa: E731
    v = lambda x, y: {'x': x, 'y': y, 'size': SIZE, 'drill': 0.15, 'layers': ['F.Cu', 'B.Cu'], 'net_id': 1}     # noqa: E731
    names = {i: n.name for i, n in a.nets.items()}
    tie = [trk(ux + 2, uy, rx - 1.5 - SIZE / 2 - 0.01, ry, 'B.Cu'), trk(rx - 1.5, ry, rx, ry, 'F.Cu')]

    def run(argv, **_k):
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(argv[argv.index('--output') - 1], argv[argv.index('--output') + 1], tie,
                                       [v(rx - 1.5, ry)], [], net_id_to_name=names)
        return types.SimpleNamespace(returncode=0, stdout='', stderr='')
    with contextlib.redirect_stdout(io.StringIO()):
        add_tracks_and_vias_to_pcb(raw, field, [trk(ux, uy, ux + 2, uy, 'F.Cu')], [v(ux + 2, uy)], [], net_id_to_name=names)
    ft.subprocess = types.SimpleNamespace(run=run)
    with contextlib.redirect_stdout(io.StringIO()):
        got = ft._pass(field, {names[1]}, [at['R1']], ())
    check('2. the pass keeps the whole tie, run, via and stub', (got['segments'], got['vias']), (2, 1))
    check('2. ...and the pad it counts tied is tied on the board', (got['tied'], ft.tied_by_copper(field, [at['R1']])),
          ([('R1', '1')], {('R1', '1')}))
finally:
    shutil.rmtree(td, ignore_errors=True)

print('FAIL: ' + '; '.join(fails) if fails else 'PASS: a tie whose run ends on a via\'s rim is one piece with the via')
sys.exit(1 if fails else 0)
