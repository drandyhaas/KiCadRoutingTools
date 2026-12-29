#!/usr/bin/env python3
"""The islands of a net's copper are the checker's: joined where copper touches on a layer both have.

list_nets.net_islands joined two items where a point of the one came near a point of the other. It read no layer: a track on
F.Cu and one on B.Cu that end at one point, with no via there, were one island, and net_forensics.py called the net "fully connected"
where check_connected.py calls it open. It knew no track that ends on the middle of another, and to it a pad reached as far round as
its longer side. Its other reader, check_reachability.py, looks for the nearest other island and then found none, or the wrong one.

    python3 tests/test_net_islands_by_the_checker.py
"""
import contextlib
import io
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from check_connected import check_net_connectivity  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from list_nets import net_islands  # noqa: E402

FAILS = []
BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "A") (net 2 "B")
  (footprint "t:P" (layer "F.Cu") (uuid "0a000000-0000-4000-8000-000000000001") (at 5 5)
    (property "Reference" "J1" (at 0 0) (layer "F.SilkS") (uuid "0b000000-0000-4000-8000-000000000001"))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "A") (uuid "0c000000-0000-4000-8000-000000000001"))
    (pad "2" smd rect (at 0 10) (size 6 0.6) (layers "F.Cu") (net 2 "B") (uuid "0c000000-0000-4000-8000-000000000002")))
  (footprint "t:Q" (layer "B.Cu") (uuid "0a000000-0000-4000-8000-000000000002") (at 25 5)
    (property "Reference" "J2" (at 0 0) (layer "B.SilkS") (uuid "0b000000-0000-4000-8000-000000000002"))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu") (net 1 "A") (uuid "0c000000-0000-4000-8000-000000000003")))
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))
%s
)
'''
TRACK = '  (segment (start %g %g) (end %g %g) (width 0.2) (layer "%s") (net %d) (uuid "0d000000-0000-4000-8000-0000000000%02d"))'
VIA = '  (via (at %g %g) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net %d) (uuid "0e000000-0000-4000-8000-0000000000%02d"))'


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def main():
    import tempfile
    two = [TRACK % (5, 5, 15, 5, 'F.Cu', 1, 1), TRACK % (15, 5, 25, 5, 'B.Cu', 1, 2)]
    rows = (('two tracks on two layers that end at one point, no via', 1, two, 2),
            ('the same with a via there', 1, two + [VIA % (15, 5, 1, 3)], 1),
            ('a track that ends on the middle of another', 1, two[:1] + [TRACK % (10, 5, 10, 9, 'F.Cu', 1, 2), VIA % (10, 9, 1, 3), TRACK % (10, 9, 25, 5, 'B.Cu', 1, 4)], 1),
            ('a track that ends 1 mm above a pad 6 mm long', 2, [TRACK % (5, 14, 5, 9, 'F.Cu', 2, 5)], 2),
            ('... and one that ends in it, 2.5 mm from its middle', 2, [TRACK % (7.5, 15, 7.5, 9, 'F.Cu', 2, 5)], 1))
    with tempfile.TemporaryDirectory(prefix='t_islands_') as d:
        path = os.path.join(d, 'b.kicad_pcb')
        for what, net, copper, want in rows:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(BOARD % '\n'.join(copper))
            with contextlib.redirect_stdout(io.StringIO()):
                got = net_islands(parse_kicad_pcb(path), net)
            check(f'{what}: {want} island(s)', len(got) == want, f'{len(got)}: ' + ' | '.join(' '.join(k for k, _o, _p in c) for c in got))
        with open(path, 'w', encoding='utf-8') as f:
            f.write(BOARD % '\n'.join(two))
        said = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_tools', 'net_forensics.py'), path, '--nets', 'A'], capture_output=True, text=True).stdout
        check('net_forensics.py does not call that net fully connected', 'fully connected' not in said and '2 island(s)' in said, said[-160:])
    # every net of a routed board: the pads hang together here as the checker says, its pours left out
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'rp2350_fpga_eensy_prePlane.kicad_pcb'))
    odd = []
    for i, n in pcb.nets.items():
        pads = [p for fp in pcb.footprints.values() for p in fp.pads if p.net_id == i]
        if i and len(pads) > 1:
            its = check_net_connectivity(i, [s for s in pcb.segments if s.net_id == i], [v for v in pcb.vias if v.net_id == i], pads, [], pcb_data=pcb)
            ours = {frozenset(id(o) for k, o, _p in c if k == 'pad') for c in net_islands(pcb, i)} - {frozenset()}
            if (len(ours) == 1) != bool(its['connected']):
                odd.append(n.name)
    check('on a whole board a net is one island where the checker calls it connected', not odd and len(pcb.nets) > 20, f'{len(pcb.nets)} nets, odd: {odd[:5]}')
    print('\nFAILED: ' + ', '.join(FAILS) if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
