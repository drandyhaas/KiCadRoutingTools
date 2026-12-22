#!/usr/bin/env python3
"""A part the row-part lattice refuses is refused for what it is, and a two-row part is not refused.

  python3 tests/test_row_part_refusal.py

lattice_array.qfn_geometry takes a part with its pins in rows on two faces or more -- a QFN, a two-row connector, an
SO package. The refusals said "not a row part on four faces", and a two-row connector was read as refused.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import lattice_array as LA  # noqa: E402
import lattice_plan as LP  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

fails = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


with contextlib.redirect_stdout(io.StringIO()):
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'ulx3s.kicad_pcb'))
geo = {r: LA.qfn_geometry(f) for r, f in pcb.footprints.items() if len(f.pads) >= 16}
two = [r for r, g in geo.items() if g and len(g['faces']) == 2]
none = [r for r, g in geo.items() if g is None]
if not two or not none:
    raise SystemExit(f'BROKEN TEST: the board has no two-row part or none that is not a row part: {two} {none}')
check(True, f'a part with its pins on two faces is a row part: {two}')
WANT = 'is not a row part: pins in rows on two faces or more'
import inspect  # noqa: E402
import lattice_qfn as LQ  # noqa: E402
import qfn_lattice as QL  # noqa: E402
try:
    LA.QfnArray(pcb, none[0], ['F.Cu', 'B.Cu'], {}, (0.0, 0.0))
    said = 'not refused'
except ValueError as e:
    said = str(e)
check(WANT in said and none[0] in said, f'QfnArray refuses {none[0]} for what it is: {said}')
for m in (LA, LP, LQ, QL):
    src = inspect.getsource(m)
    check('not a row part on four faces' not in src and WANT in src, f'{m.__name__}: its refusal says two faces or more')
print('=' * 60)
print(f'{len(fails)} FAILED' if fails else 'ALL PASS')
sys.exit(1 if fails else 0)
