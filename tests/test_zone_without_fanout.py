#!/usr/bin/env python3
"""A ball array without a fan-out is no shut zone for the nets that end in it.

The pair step and the route step let no track and no via into the pad field of
a ball array: the fan-out leads every ball out of it to a stub, and the zone
keeps its room. A part that looks like one and got no fan-out (a connector of
four rows of round pads) had the zone all the same, so that its pads were shut
in: no pair found a way out of it, and its nets went singly or stayed open. The
rule for balls deep inside an array did not help, for no pad of four rows is
that deep.

  1. which zones a run sets up: none for such a part where a net of the run
     ends in it, one where the part has a stub on any pad, or the run's nets
     end elsewhere;
  2. route_diff.py from the inner rows of such a part: every pair coupled.

    python3 tests/test_zone_without_fanout.py
"""
import contextlib
import io
import json
import os
import re
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402
from routing_common import setup_bga_exclusion_zones  # noqa: E402
from run_utils import check, evidence  # noqa: E402

FAILS = []
ROWS, COLS, X0, Y0 = (0.0, 0.95, 2.55, 3.5), 12, 10.0, 8.0
#: (pair, the row its two pads are in, the column of its first)
PAIRS = (('USB', 1, 2), ('CLK', 2, 5), ('LAN', 1, 8))


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def board(path):
    """a connector of four rows of round pads, three pairs in its inner rows, and a flat connector for them 15 mm on"""
    nets = ['', 'GND'] + [f'{p}_{s}' for p, _r, _c in PAIRS for s in 'PN'] + [f'S{i}' for i in range(ROWS.__len__() * COLS)]
    of = {(r, c + k): f'{p}_{s}' for p, r, c in PAIRS for k, s in enumerate('PN')}
    num = {n: i for i, n in enumerate(nets)}
    pads = ''.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {ROWS[r]} {c * 0.635:g}) (size 0.356 0.356) (layers "F.Cu" "F.Mask") '
                   f'(net {num[of.get((r, c), f"S{r * COLS + c}")]} "{of.get((r, c), f"S{r * COLS + c}")}"))\n'
                   for r in range(len(ROWS)) for c in range(COLS))
    far = ''.join(f'    (pad "{i + 1}" smd rect (at 0 {i * 0.5:g}) (size 1.2 0.28) (layers "F.Cu" "F.Mask") (net {num[n]} "{n}"))\n'
                  for i, n in enumerate(n for p, _r, _c in PAIRS for n in (f'{p}_P', f'{p}_N')))
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                 '  (setup (pad_to_mask_clearance 0))\n'
                 + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(nets))
                 + f'  (footprint "t:BGA-48_4x12" (layer "F.Cu") (at {X0} {Y0})\n    (property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))\n{pads}  )\n'
                 + f'  (footprint "t:FLAT" (layer "F.Cu") (at {X0 + 18} {Y0 + 2})\n    (property "Reference" "J2" (at 0 -2) (layer "F.SilkS"))\n{far}  )\n'
                 + '  (gr_rect (start 2 2) (end 36 22) (layer "Edge.Cuts") (stroke (width 0.05) (type default)))\n)\n')
    return path


def zones(pcb, names):
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        got = setup_bga_exclusion_zones(pcb, None, None, selected_net_ids=[i for i, n in pcb.nets.items() if n.name in names])
    return len(got), said.getvalue()


def main():
    with tempfile.TemporaryDirectory() as td:
        path = board(os.path.join(td, 'b.kicad_pcb'))
        pcb = parse_kicad_pcb(path)
        own = [f'{p}_{s}' for p, _r, _c in PAIRS for s in 'PN']
        print('1. which zones a run sets up')
        n, said = zones(pcb, own)
        ok(n == 0 and 'J1: zone DISABLED -- it has no fan-out' in said, f'no fan-out, and nets of the run end in it: {n} zones')
        n, said = zones(pcb, ['S0', 'S1'])
        ok(n == 1, f'the nets of the run have one pad each, nothing to lay: {n} zone')
        pad = next(p for p in pcb.footprints['J1'].pads if p.net_name == 'USB_P')
        pcb.segments.append(Segment(pad.global_x, pad.global_y, pad.global_x - 1.5, pad.global_y, 0.1, 'F.Cu', pad.net_id))
        n, said = zones(pcb, own)
        ok(n == 1, f'a stub leads out of one pad: {n} zone')
        print('2. the pairs from its inner rows')
        out = os.path.join(td, 'o.kicad_pcb')
        r = check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), path, out, '--nets', *own, '--track-width', '0.1',
                   '--diff-pair-gap', '0.1', '--clearance', '0.1', '--via-size', '0.45', '--via-drill', '0.2', '--grid-step', '0.05',
                   '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], accept=True, timeout=600)
        evidence(out, 'the routed board')
        got = json.loads(re.findall(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)[-1])
        ok(sorted(got['routed_diff_pairs']) == sorted(p for p, _r, _c in PAIRS), f"coupled: {got['routed_diff_pairs']}")
    if FAILS:
        print(f'\nFAILED: {len(FAILS)}')
        return 1
    print('\nALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
