#!/usr/bin/env python3
"""A pad with a bare hole in its middle that asks more room round itself than the pad is wide: the feed of a patch antenna (Pad.ring_in_pad).

  python3 tests/test_a_hole_in_the_middle_of_its_pad.py

The part's maker gives the hole of the antenna's pin a clearance of 0.9 mm, and the pad round it is 1.25 mm in radius, the hole 0.6: the ring
covers the pad. KiCad holds it against the pad's own net as well, so by the letter no copper reaches the pad. Its designer joined it and
excluded the findings; our router left the net open.

1. both nets are routed: the antenna's to its pad, with what KiCad reports of it (one hole_clearance a track) accepted, counted and named;
2. another net keeps the ring from the hole, though the pad declares no clearance: with the ring gone from the hole, the pad asks for it;
3. the parser hands the ring to the pad there alone: not where the pad is wider than the ring, nor where the hole stands beside the pad;
4. BY LAYER: the pad is on B.Cu alone, so on F.Cu the ring is the hole's own still. Net B, its pads on F.Cu 1 mm beside the hole's middle, bows
   round it there as it does on B.Cu, and KiCad finds nothing of it on either layer; a track of the feed itself in the ring is a finding on
   F.Cu, KiCad's and ours, and an accepted contact on B.Cu; a fan-out's via and stub ask the hole for the ring too.
"""
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from geometry_utils import point_to_segment_distance                    # noqa: E402
from kicad_parser import parse_kicad_pcb                                # noqa: E402
from run_utils import evidence, tool                                    # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


# net B has to pass the antenna: a wall of keep-out above it, the board's edge below
BOARD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "FEED") (net 2 "B")
(footprint "t:ANT" (layer "F.Cu") (at 10 10) (property "Reference" "AE1" (at 0 0) (layer "F.SilkS"))
 (pad "" np_thru_hole circle (at %s) (size 1.2 1.2) (drill 1.2) (layers "*.Mask") (clearance 0.9))
 (pad "1" smd circle (at 0 0) (size %s %s) (layers "B.Cu" "B.Mask") (net 1 "FEED")))
(footprint "t:C1" (layer "F.Cu") (at 10 4) (property "Reference" "C1" (at 0 0) (layer "F.SilkS"))
 (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu" "B.Mask") (net 1 "FEED")))
(footprint "t:R1" (layer "F.Cu") (at 3 12) (property "Reference" "R1" (at 0 0) (layer "F.SilkS"))
 (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu" "B.Mask") (net 2 "B")))
(footprint "t:R2" (layer "F.Cu") (at 17 12) (property "Reference" "R2" (at 0 0) (layer "F.SilkS"))
 (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu" "B.Mask") (net 2 "B")))
(gr_rect (start 0 0) (end 20 13.5) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))'''


def board(td, name, hole='0 0', pad=2.5):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(BOARD % (hole, pad, pad))
    return path


def run(*args):
    r = subprocess.run([sys.executable, '-X', 'utf8', tool(args[0]), *args[1:]], capture_output=True, text=True, timeout=600)
    return r.returncode, r.stdout + r.stderr


def hole_and_pad(path):
    pcb = parse_kicad_pcb(path)
    h, q = sorted(pcb.footprints['AE1'].pads, key=lambda p: p.pad_number)
    return h, q, pcb


with tempfile.TemporaryDirectory() as tmp:
    src, out = board(tmp, 'in'), os.path.join(tmp, 'out.kicad_pcb')
    rc, log = run('route.py', src, out, '--nets', 'FEED', 'B', '--layers', 'B.Cu', '--clearance', '0.15', '--track-width', '0.2')
    pcb = parse_kicad_pcb(evidence(out))
    check('1. both nets are joined', run('check_connected.py', out)[0] == 0, log[-600:])
    check('1. the run names the contact', 'A HOLE IN THE PAD on the board this run ships: 1 pad(s)' in log and 'AE1.1 [FEED], 0.9 mm' in log)
    rc, said = run('check_drc.py', out, '--clearance', '0.15')
    check('1. our check accepts it, counts it and finds nothing else', rc == 0 and 'NO DRC VIOLATIONS FOUND' in said and 'A HOLE IN THE PAD: ' in said, said[-900:])
    gap = lambda net: min(point_to_segment_distance(10, 10, s.start_x, s.start_y, s.end_x, s.end_y) - s.width / 2 - 0.6             # noqa: E731
                          for s in pcb.segments if pcb.nets[s.net_id].name == net)
    check("1. the antenna's track keeps off the hole what any track keeps", 0.2 - 1e-3 <= gap('FEED') < 0.65, gap('FEED'))
    check('2. the other net keeps the ring', gap('B') >= 0.9 - 1e-3, gap('B'))
    check('2. ...and goes by the antenna, not round the board', gap('B') < 1.6, gap('B'))
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if cli:
        import json
        j = os.path.join(tmp, 'k.json')
        subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', j, out], capture_output=True)
        v = [x for x in json.load(open(evidence(j)))['violations'] if x['type'] in ('hole_clearance', 'clearance', 'shorting_items', 'hole_to_hole')]
        check('1. KiCad reports the feed at the hole and nothing else', v and {x['type'] for x in v} == {'hole_clearance'}
              and all('[FEED]' in ' '.join(i['description'] for i in x['items']) for x in v), v)
    h, q, _ = hole_and_pad(src)
    check('3. the ring is the pad\'s: 1.5 mm from the middle, the pad 1.25', (h.ring_in_pad, h.local_clearance) == (0.9, 0.0) and math.isclose(q.local_clearance, 0.25, abs_tol=1e-6),
          (h.ring_in_pad, h.local_clearance, q.local_clearance))
    for what, args in (('a pad wider than the ring', dict(pad=3.2)), ('a hole beside the pad', dict(hole='2.4 0'))):
        h, q, _ = hole_and_pad(board(tmp, 'other', **args))
        check(f'3. {what}: both as they were', (h.ring_in_pad, h.local_clearance, q.local_clearance) == (0.0, 0.9, 0.0), (h.ring_in_pad, h.local_clearance, q.local_clearance))

    for layer in ('F.Cu', 'B.Cu'):
        text = BOARD % ('0 0', 2.5, 2.5)
        for x in (3, 17):
            text = text.replace(f'(at {x} 12)', f'(at {x} 11)')
        head, tail = text.split('(footprint "t:R1"')
        path, done = os.path.join(tmp, layer[0] + '_in.kicad_pcb'), os.path.join(tmp, layer[0] + '_out.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(head + '(footprint "t:R1"' + tail.replace('"B.Cu" "B.Mask"', f'"{layer}" "{layer[0]}.Mask"'))
        rc, log = run('route.py', path, done, '--nets', 'B', '--layers', layer, '--clearance', '0.15', '--track-width', '0.2')
        pcb = parse_kicad_pcb(evidence(done))
        its = [s for s in pcb.segments if pcb.nets[s.net_id].name == 'B']
        check(f'4. {layer}: net B is joined and keeps the ring', its and gap('B') >= 0.9 - 1e-3 and run('check_drc.py', done, '--clearance', '0.15')[0] == 0,
              (gap('B') if its else 'open', log[-500:]))
        feed = os.path.join(tmp, layer[0] + '_feed.kicad_pcb')
        with open(path, encoding='utf-8') as f:
            text = f.read().rstrip()
        with open(feed, 'w', encoding='utf-8') as f:
            f.write(text[:-1] + f'(segment (start 6 10.9) (end 14 10.9) (width 0.2) (layer "{layer}") (net 1) (uuid "00000000-0000-0000-0000-000000000001")))')
        rc, said = run('check_drc.py', feed, '--clearance', '0.15')
        check(f"4. {layer}: the feed's own track in the ring is {'a finding' if layer == 'F.Cu' else 'an accepted contact'}",
              (rc != 0 and 'A HOLE IN THE PAD: ' not in said) if layer == 'F.Cu' else (rc == 0 and 'A HOLE IN THE PAD: ' in said), said[-700:])
        if cli:
            found = []
            for board_ in (done, feed):
                subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', j, board_], capture_output=True)
                # (of the tracks: now and then KiCad finds the hole beside its own part's pad as well, by the order of the numbers
                # it gives items that have none in the file, anew each time it reads it)
                found.append(sum(x['type'] == 'hole_clearance' and any(i['description'].startswith('Track') for i in x['items'])
                                 for x in json.load(open(evidence(j)))['violations']))
            check(f'4. {layer}: KiCad finds nothing of net B at the hole, and the track of the feed', found == [0, 1], found)
    from bga_fanout.geometry import via_clears_pad_rects
    from kicad_parser import hole_ring_on
    h, q, _ = hole_and_pad(src)
    check('4. the hole asks its ring on F.Cu and of a via, not on B.Cu', (hole_ring_on(h, 'F.Cu'), hole_ring_on(h), hole_ring_on(h, 'B.Cu')) == (0.9, 0.9, 0.0),
          (hole_ring_on(h, 'F.Cu'), hole_ring_on(h), hole_ring_on(h, 'B.Cu')))
    check("4. a fan-out's via keeps it", [via_clears_pad_rects(10 + 0.6 + d + 0.25, 10, 0.25, 0.15, [h]) for d in (0.88, 0.92)] == [False, True])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
