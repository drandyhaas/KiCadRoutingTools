#!/usr/bin/env python3
"""route_planes --keep-copper: the pour is made round the board's copper and lays, bridges, cleans or moves none of it.

  python3 tests/test_planes_keep_copper.py

A synthetic 4-layer board whose poured net already carries copper of its own, as a board does after a step has
routed it: two tracks whose ends miss each other by 50 um (a soft joint), a dead-end stub, and a via. Poured the
plain way, the planes step joins the soft joint with a bridge of its own and cleans the net's copper -- its
default, which this test also holds, so a run that changes nothing cannot pass as keeping the copper. Poured with
--keep-copper, every track and via of the board comes out exactly as it went in, and the pours are still made.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence, run_step     # noqa: E402
from synth import RoutingBoard               # noqa: E402


def board(path):
    b = RoutingBoard(w=40, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    b.pad('P1', 10, 10, 'PWR')
    b.pad('P2', 20, 10, 'PWR')
    b.pad('P3', 30, 20, 'PWR')
    b.pad('G1', 5, 25, 'GND')
    b.pad('G2', 35, 5, 'GND')
    b.seg(10, 10, 15, 10, 'PWR', w=0.25)
    b.seg(15.05, 10, 20, 10, 'PWR', w=0.25)        # (a soft joint: its end misses the other's by 50 um)
    b.seg(20, 10, 20, 14, 'PWR', w=0.25)           # (a dead end)
    b.seg(30, 20, 30, 22, 'PWR', w=0.25)
    b.via(30, 22, 'PWR')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    segs = sorted((s.layer, round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4),
                   s.net_id, round(s.width, 4)) for s in pcb.segments)
    vias = sorted((round(v.x, 4), round(v.y, 4), v.net_id, round(v.size, 4), round(v.drill, 4)) for v in pcb.vias)
    return segs, vias, len(pcb.zones)


def pour(src, dst, *extra):
    return run_step([os.path.join(ROOT, 'py_router', 'route_planes.py'), src, dst,
                     '--nets', 'GND', 'PWR', '--plane-layers', 'In1.Cu', 'In2.Cu', '--clearance', '0.15', *extra],
                    outputs=[dst])[1]


def main():
    tmp = tempfile.mkdtemp(prefix='keep_copper_')
    try:
        src = evidence(board(os.path.join(tmp, 'in.kicad_pcb')))
        s0, v0, _z = copper(src)
        plain, kept = os.path.join(tmp, 'plain.kicad_pcb'), os.path.join(tmp, 'kept.kicad_pcb')
        pour(src, plain)
        s1, v1, z1 = copper(plain)
        assert z1 >= 2, f'the plain pour made {z1} zone(s)'
        assert (s1, v1) != (s0, v0), 'the plain pour should bridge and clean the net\'s copper (its default)'
        print(f'OK  the plain pour changes the board\'s copper, as it does by default ({len(s0)} -> {len(s1)} tracks)')
        out = pour(src, kept, '--keep-copper')
        s2, v2, z2 = copper(kept)
        assert z2 == z1, f'the pours must still be made: {z2} zone(s) v {z1}'
        assert s2 == s0, f'--keep-copper changed the tracks:\n  in  {s0}\n  out {s2}'
        assert v2 == v0, f'--keep-copper changed the vias:\n  in  {v0}\n  out {v2}'
        assert 'Closed' not in out and 'Plane cleanup' not in out, out[-1500:]
        print('OK  --keep-copper leaves every track and via as it was, and pours')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
