#!/usr/bin/env python3
"""route_planes --via-place: a place where a via of a net is to stand seeds that net's share of a split layer.

  python3 tests/test_planes_via_place.py

Two nets share In1.Cu on a synthetic 4-layer board: one (BG) with pads spread over the board, poured as the layer's
background, the other (RG) with three pads in a row, poured as a region round them. A place deep in the background's
share, far from every pad of the region's net:

1. without a seed, the pour that fills there is the background's;
2. with `--via-place RG:In1.Cu:X,Y` the region's net reaches it: the highest-priority outline there is the region's,
   and the run says the place joined its spines;
3. a place naming a net that is no net of a layer several nets share in the run is not seeded: the run says so
   (ignored) and pours exactly what it pours without it;
4. a spec that is no NET:LAYER:X,Y is refused for that reason.
"""
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import check, evidence, run_step     # noqa: E402
from synth import RoutingBoard                      # noqa: E402

PLACE = (30.0, 22.0)


def board(path):
    b = RoutingBoard(w=40, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    for i, (x, y) in enumerate(((3, 3), (37, 3), (3, 27), (37, 27), (20, 25), (30, 25), (34, 20))):
        b.pad('B%d' % i, x, y, 'BG')
    for i, x in enumerate((6, 10, 14)):
        b.pad('R%d' % i, x, 8, 'RG')
    b.pad('S1', 20, 15, 'SOLO')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


def pour(src, dst, *extra):
    argv = [os.path.join(ROOT, 'py_router', 'route_planes.py'), src, dst,
            '--nets', 'BG', 'RG', 'SOLO', '--plane-layers', 'In1.Cu', 'In1.Cu', 'In2.Cu', '--clearance', '0.15',
            *extra]
    return run_step(argv, outputs=[dst])[1]


def owner(path, layer, x, y):
    """the net whose pour outline fills at (x, y) on LAYER: the highest priority outline there"""
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    from check_connected import point_in_polygon
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    zs = [z for z in pcb.zones if z.layer == layer and len(z.polygon) >= 3 and point_in_polygon(x, y, z.polygon)]
    return max(zs, key=lambda z: z.priority or 0).net_name if zs else None


def zones_of(path):
    text = open(path, encoding='utf-8').read()
    return sorted(re.sub(r'\(uuid "[^"]*"\)', '', z) for z in re.findall(r'\(zone\b.*?\(polygon.*?\)\s*\)', text, re.S))


def main():
    tmp = tempfile.mkdtemp(prefix='via_place_')
    try:
        src = board(os.path.join(tmp, 'in.kicad_pcb'))
        evidence(src)
        plain, seeded, ignored = (os.path.join(tmp, f'{n}.kicad_pcb') for n in ('plain', 'seeded', 'ignored'))
        pour(src, plain)
        assert owner(plain, 'In1.Cu', *PLACE) == 'BG', \
            f'the place should lie in the background without a seed: {owner(plain, "In1.Cu", *PLACE)}'
        out = pour(src, seeded, '--via-place', 'RG:In1.Cu:%s,%s' % PLACE)
        assert re.search(r"Net 'RG': 1 via place\(s\) on In1\.Cu join its spines", out), out[-2000:]
        assert owner(seeded, 'In1.Cu', *PLACE) == 'RG', \
            f'the seed should bring the region to the place: {owner(seeded, "In1.Cu", *PLACE)}'
        print('OK  a seed place moves its net\'s region to it')
        out = pour(src, ignored, '--via-place', 'SOLO:In2.Cu:%s,%s' % PLACE)
        assert 'not a net of a layer several nets share in this run -- no split to seed, ignored' in out, out[-2000:]
        assert zones_of(ignored) == zones_of(plain), 'a place naming no split must change no pour'
        print('OK  a place naming no split is ignored, said so, and pours what it pours without it')
        check([sys.executable, os.path.join(ROOT, 'py_router', 'route_planes.py'), src, os.path.join(tmp, 'x.kicad_pcb'),
               '--nets', 'BG', 'RG', '--plane-layers', 'In1.Cu', 'In1.Cu', '--via-place', 'RG-30-22'],
              refuse='expected NET:LAYER:X,Y', code=1)
        print('OK  a malformed place is refused for that reason')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
