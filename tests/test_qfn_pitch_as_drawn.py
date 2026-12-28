#!/usr/bin/env python3
"""THE PITCH OF A ROW PART IS THE ONE ITS PINS STAND AT (awx/lattice_array.pin_pitch).

  python3 tests/test_qfn_pitch_as_drawn.py

A footprint drawn in mils, or to a thousandth of a millimetre, has gaps that alternate about its pitch: 0.4978 and 0.5004 mm for 0.5.
The lattice took the smallest gap for the pitch. That is no multiple of 0.1 mm, so it was laid on a grid of 0.05, with six times the
points, and stepped by it its lines ran off the outer pins. One part in thirteen of our boards was laid so.

1. The gaps of a row: one pitch as it is; the mean of gaps that alternate, on the multiple of 0.05 mm beside it; a gap where pins are
   missing left out; a pitch of its own (0.508 mm) kept.
2. A 0.5 mm QFN-64 drawn in tenths of a mil: pitch 0.5, the grid and the points of the same part drawn exactly; every lane out, clean.
"""
import contextlib
import io
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from test_qfn_lattice_dru_rules import bench, drc, fanout  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


def in_mils(src, dst, ref):
    """SRC with the pads of part REF moved onto a grid of a tenth of a mil"""
    with open(src, encoding='utf-8') as fh:
        t = fh.read()
    a = t.rindex('(footprint', 0, t.index(f'(property "Reference" "{ref}"'))
    b = t.find('\n  (footprint', a + 10) % (len(t) + 1)
    on = lambda v: f'{round(float(v) / 0.00254) * 0.00254:.5f}'          # noqa: E731
    part = re.sub(r'(\(pad "[^"]*" \w+ \w+ \(at )([-\d.]+) ([-\d.]+)', lambda m: f'{m[1]}{on(m[2])} {on(m[3])}', t[a:b])
    with open(dst, 'w', encoding='utf-8') as fh:
        fh.write(t[:a] + part + t[b:])
    from copy_board import copy_siblings
    with contextlib.redirect_stdout(io.StringIO()):
        copy_siblings(src, dst)
    return dst


def main():
    import lattice_array as RE
    import lattice_qfn as LQ
    import qfn_lattice as QL
    from kicad_parser import parse_kicad_pcb
    of = getattr(RE, 'pin_pitch', min)
    for gaps, want in (([0.5] * 5, 0.5), ([0.49784, 0.50038, 0.50038, 0.50038, 0.50038, 0.50038], 0.5), ([0.5, 1.0, 0.5], 0.5), ([0.508] * 4, 0.508), ([0.65, 1.95], 0.65)):
        check(f'1. gaps {sorted(set(gaps))}: a pitch of {want}', abs(of(gaps) - want) < 1e-9, of(gaps))
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        its = {}
        for name, path in (('exact', raw), ('mils', in_mils(raw, os.path.join(td, 'mils.kicad_pcb'), spec['ref']))):
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
                fp = pcb.footprints[spec['ref']]
                geo, grid = RE.qfn_geometry(fp), QL.grid_for(pcb, spec['ref'])
                sizes = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
                R = LQ.QfnLanes(pcb, spec['ref'], list(pcb.board_info.copper_layers), QL.lattice_rules(sizes, grid, {}), log=lambda *_a: None).R
            ys = sorted(p.global_y for p in geo['faces']['W'])
            its[name] = (tuple(round(p, 6) for p in geo['pitch']), grid, R.ni, R.nj, len({round(b - a, 4) for a, b in zip(ys, ys[1:])}))
        check('2. drawn in mils: gaps of two lengths', its['mils'][4] == 2 and its['exact'][4] == 1, its)
        check('2. ...the pitch, the grid and the points of the part drawn exactly', its['mils'][:4] == its['exact'][:4] and its['exact'][0] == (0.5, 0.5), its)
        out = os.path.join(td, 'mils_fan.kicad_pcb')
        js, _log = fanout(os.path.join(td, 'mils.kicad_pcb'), out, spec)
        r = js['fanout_paths'][spec['ref']]
        check('2. ...every lane out, clean', r.get('path') == 'lattice' and r['out'] == r['lanes'] > 50 and not any(drc(out).values()), (r, drc(out)))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
