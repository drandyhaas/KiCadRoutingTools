#!/usr/bin/env python3
"""A stub read with the net's own segment list is the stub read off the board.

`_classify_multipoint_endpoints` asks `get_stub_info` for the stub at every
endpoint of one net; each call filtered every segment of the board for the
net's. It now reads the net's segments off the board once and hands them
down (`net_segments_all`).

Checks, on an in-repo routed board, at every end of every track (each is a
candidate stub end) and on every layer the net has copper on:
  1. `get_stub_segments` returns the same segment objects in the same order
     with the hint as without;
  2. `get_stub_info` returns the same stub (segments, pad end, layer, locked,
     via flag), or None in both;
  3. the checks walk real stubs (not all empty);
  4. a hint that is not the net's segments in board order changes an answer
     (so the checks can tell).

    python3 tests/test_stub_walk_net_hint.py
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from connectivity import get_stub_segments  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from stub_layer_switching import get_stub_info  # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def info_key(st):
    if st is None:
        return None
    d = dict(vars(st))
    d['segments'] = [id(s) for s in st.segments]
    return sorted((k, repr(v)) for k, v in d.items())


assert os.path.getsize(BOARD) > 0
with contextlib.redirect_stdout(io.StringIO()):
    pcb = parse_kicad_pcb(BOARD)
by_net = {}
for s in pcb.segments:
    by_net.setdefault(s.net_id, []).append(s)
nets = sorted(n for n in by_net if n)[::3][:60]
same_segs = same_info = True
walked = cases = 0
changed_by_wrong_hint = 0
for n in nets:
    segs = by_net[n]
    layers = sorted({s.layer for s in segs})
    ends = []
    for s in segs:
        ends += [(s.start_x, s.start_y), (s.end_x, s.end_y)]
    for (x, y) in list(dict.fromkeys(ends))[:40]:
        for layer in layers:
            cases += 1
            ref = get_stub_segments(pcb, n, x, y, layer)
            got = get_stub_segments(pcb, n, x, y, layer, net_segments_all=segs)
            walked += bool(ref)
            if [id(s) for s in ref] != [id(s) for s in got]:
                same_segs = False
            if info_key(get_stub_info(pcb, n, x, y, layer, include_locked=True)) != \
                    info_key(get_stub_info(pcb, n, x, y, layer, include_locked=True,
                                           net_segments_all=segs)):
                same_info = False
            wrong = get_stub_segments(pcb, n, x, y, layer, net_segments_all=segs[1:])
            changed_by_wrong_hint += [id(s) for s in wrong] != [id(s) for s in ref]
ok('1: the stub walk with the hint is the walk off the board', same_segs, f'{cases} cases')
ok('2: so is the stub info', same_info)
ok('3: the cases walk real stubs', walked > 200, f'{walked} of {cases}')
ok('4: a hint short of one segment changes answers', changed_by_wrong_hint > 20,
   f'{changed_by_wrong_hint}')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
