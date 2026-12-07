#!/usr/bin/env python3
"""A net's track components from its own bucketed copper are the ones read
off the board.

The exact-fill debris sweep (`kicad_exact_fill.exact_unconnected`) asks
`kicad_oracle._net_track_components` for every net; each call filtered every
track and via of the board for the net's, as the sweep had done itself just
before. The sweep now buckets the board's copper by net once and hands each
net its bucket (`net_copper`).

Checks, on an in-repo routed board, for every net with copper:
  1. with the bucket the function returns what it returns without: the same
     component label per segment and via, the same segment and via objects
     in the same order, the same lengths per component;
  2. the board has nets of more than one component and nets with vias (the
     labels are not all trivial);
  3. another net's bucket gives a different answer (the check can tell).

    python3 tests/test_track_components_net_copper.py
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_oracle import _net_track_components  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def key(res):
    cs, cv, segs, vias, cl = res
    return (list(cs), list(cv), [id(s) for s in segs], [id(v) for v in vias],
            sorted((str(k), round(v, 9)) for k, v in cl.items()))


assert os.path.getsize(BOARD) > 0
with contextlib.redirect_stdout(io.StringIO()):
    pcb = parse_kicad_pcb(BOARD)
segs_of, vias_of = {}, {}
for s in pcb.segments:
    segs_of.setdefault(s.net_id, []).append(s)
for v in pcb.vias:
    vias_of.setdefault(v.net_id, []).append(v)
nets = sorted(n for n in set(segs_of) | set(vias_of) if n)
same, multi, with_vias, other_differs = True, 0, 0, 0
prev = None
for n in nets:
    bucket = (segs_of.get(n, []), vias_of.get(n, []))
    ref = key(_net_track_components(pcb, n))
    got = key(_net_track_components(pcb, n, net_copper=bucket))
    same = same and ref == got
    multi += len(set(ref[0])) > 1
    with_vias += bool(ref[3])
    if prev is not None:
        other_differs += key(_net_track_components(pcb, n, net_copper=prev)) != ref
    prev = bucket
ok(f'1: the bucketed copper gives the board\'s own answer on {len(nets)} nets', same)
ok('2: nets of several components and nets with vias are among them',
   multi > 0 and with_vias > 10, f'{multi} split, {with_vias} with vias')
ok('3: another net\'s bucket changes the answer', other_differs > len(nets) // 2,
   f'{other_differs}')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
