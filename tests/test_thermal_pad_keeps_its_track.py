#!/usr/bin/env python3
"""A track beside a pad its pour joins by thermal spokes is not called redundant.

KiCad clears a ring round such a pad, the zone's thermal gap wide, and joins the
pad by the spokes whose ends find fill. The ring can cut a pour in two, and no
spoke need reach one of the pieces. At the end of a route step the tracks that a
pour makes redundant go (pcb_modification.prune_pour_redundant_tracks), held to
the joins KiCad's fill is sure to make (plane_fill_model.trusted_zone_model);
that model took the pad for part of the fill. On a designer's ground pour two
short tracks that tied a capacitor to a via went that way, after KiCad had called
the board whole with them, and it shipped with a link open.

On one pour (G, on the back), with a solid joint and with thermal spokes:

  1. two vias of G joined by a track past a pad of G, in a channel between two
     walls of another net: solid, the pour joins them, and the track goes;
     thermal, the pad's ring fills the channel, its upper spoke ends at a stub of
     the wall, and the track stays
  2. a pad and a via of G joined by a track in the open pour, where all four
     spokes find fill: the track goes either way
  3. two vias joined by a track with no pad near: it goes either way
  4. the model's word on 1 and 2 beside KiCad's own fill, where KiCad is
  5. a pad's own values: a track from a pad to a via 1.5 mm off goes under the
     pour's gap of 0.5 mm and stays under the pad's own of 2.2, whose ring holds
     the via; a track from a round pad inside a wall open to one side goes where
     a spoke points through the opening, and stays where the part is turned by 30
     degrees and none does. KiCad, where it is, finds nothing unconnected after

    python3 tests/test_thermal_pad_keeps_its_track.py
"""
import contextlib
import io
import math
import os
import re
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

from kicad_parser import parse_kicad_pcb                         # noqa: E402
from pcb_modification import prune_pour_redundant_tracks         # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def own_values(tmp):
    from kicad_exact_fill import find_kicad_python
    from kicad_oracle import find_kicad_cli, links_on_the_board
    kicad = find_kicad_python() is not None and find_kicad_cli() is not None
    path = os.path.join(tmp, 'own.kicad_pcb')
    turn = [math.radians(a) for a in range(95, 371, 5)]
    wall = [(10 + 1.62 * math.cos(a), 10 + 1.62 * math.sin(a)) for a in turn]
    far = ('Q', 3, 3, 'G', 'th', 1.6, 1.6)
    via = '\t(via (at 11.5 11.5) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1) (uuid "00000000-0000-0000-0000-000000000009"))\n'
    for what, pads, walls, own, more, track, stays in (
            ("5. a pad under the pour's gap", [('P', 10, 10, 'G', 'B.Cu', 1.2, 1.2), ('V', 11.5, 11.5, 'G', 'F.Cu', .5, .5), far], [], '', via, (11.5, 11.5), False),
            ('   one with a gap of its own', [('P', 10, 10, 'G', 'B.Cu', 1.2, 1.2), ('V', 11.5, 11.5, 'G', 'F.Cu', .5, .5), far], [], '(thermal_gap 2.2) ', via, (11.5, 11.5), True),
            ('   a round pad with a spoke through the opening', [('P', 10, 10, 'G', 'th', 1.6, 1.6), far, ('W', 17, 3, 'S', 'F.Cu', .5, .5)], wall, '', '', (12.5, 13), False),
            ('   the same turned by 30 degrees', [('P', 10, 10, 'G', 'th', 1.6, 1.6), far, ('W', 17, 3, 'S', 'F.Cu', .5, .5)], wall, 'turn', '', (12.5, 13), True)):
        write_board(path, pads, [('G', 'B.Cu', FULL)], [(*a, *b, 'S', 'B.Cu') for a, b in zip(walls, walls[1:])] + [(10, 10, *track, 'G', 'B.Cu')])
        text = open(path).read().replace('(connect_pads yes', '(connect_pads').replace('(thermal_gap 0.3) (thermal_bridge_width 0.3)', '(thermal_gap 0.5) (thermal_bridge_width 0.5)')
        head, body = text.split('(at 10 10)', 1)
        if own == 'turn':
            text = head + '(at 10 10 30)' + re.sub(r'(\(pad "1" \w+ \w+ \(at 0 0)\)', r'\1 30)', body, count=1)
        else:
            text = head + '(at 10 10)' + body.replace('(net 1 "G")', own + '(net 1 "G")', 1)
        text = text.rstrip()[:-1] + more
        open(path, 'w').write(text + ')\n')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        gone = prune_pour_redundant_tracks(pcb, {1})[0]
        check(f"{what}: its track {'stays' if stays else 'goes'}", len(gone) == (not stays), gone)
        if kicad:
            if gone:
                line = next(ln for ln in text.splitlines(True) if '(segment' in ln and '(net 1)' in ln)
                open(path, 'w').write(text.replace(line, '') + ')\n')
            with contextlib.redirect_stdout(io.StringIO()):
                left = links_on_the_board(path)
            check('      and KiCad finds G whole', left is not None and 'G' not in left, left)


def main():
    tmp = tempfile.mkdtemp(prefix='thermal_')
    try:
        # the channel: walls of S at x 8.6 and 11.4, the pad P (1.2 wide) in its middle, a stub off the right wall over it;
        # the upper via leads to a pad on the front
        pads = [('P', 10, 10, 'G', 'B.Cu', 1.2, 1.2), ('Q', 4, 16, 'G', 'B.Cu', 1.0, 1.0), ('Y', 16, 4, 'G', 'th', 1.0, 1.0),
                ('V', 9.2, 8.4, 'G', 'F.Cu', .5, .5),
                ('S1', 8.6, 5, 'S', 'B.Cu', .3, .3), ('S2', 11.4, 5, 'S', 'B.Cu', .3, .3)]
        walls = [(8.6, 5, 8.6, 15, 'S', 'B.Cu'), (11.4, 5, 11.4, 15, 'S', 'B.Cu'), (8.6, 5, 11.4, 5, 'S', 'B.Cu'),
                 (9.7, 8.6, 11.4, 8.6, 'S', 'B.Cu')]
        tracks = {'past': [(9.2, 8.4, 9.2, 11.6)], 'pad': [(4, 16, 5.5, 16)], 'open': [(14, 16, 16, 16)]}
        vias = [(9.2, 8.4), (9.2, 11.6), (5.5, 16), (14, 16), (16, 16)]
        boards = {}
        for joint in ('solid', 'thermal'):
            path = boards[joint] = os.path.join(tmp, joint + '.kicad_pcb')
            write_board(path, pads, [('G', 'B.Cu', FULL)], walls + [(*t, 'G', 'B.Cu') for ts in tracks.values() for t in ts])
            text = open(path).read()
            if joint == 'thermal':
                assert text.count('(connect_pads yes') == 1
                text = text.replace('(connect_pads yes', '(connect_pads')
            text = text.replace('(thermal_gap 0.3)', '(thermal_gap 0.5)').rstrip()[:-1] + ''.join(
                f'\t(via (at {x} {y}) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1) (uuid "00000000-0000-0000-0000-00000000000{i}"))\n'
                for i, (x, y) in enumerate(vias)) + ')\n'
            with open(path, 'w') as f:
                f.write(text)
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
            g = next(i for i, n in pcb.nets.items() if n.name == 'G')
            assert g == 1 and pcb.zones[0].thermal_gap == 0.5
            gone = {(round(s.start_x, 3), round(s.start_y, 3)) for s in prune_pour_redundant_tracks(pcb, {g})[0]}
            print(joint)
            for n, (k, what) in enumerate((('past', 'the track past the pad'), ('pad', 'the track from a pad to its via'),
                                           ('open', 'the track with no pad near')), 1):
                goes = joint == 'solid' or k != 'past'
                check(f"{n}. {what} {'goes' if goes else 'stays'}", (tracks[k][0][:2] in gone) == goes, gone)

        from kicad_exact_fill import find_kicad_python, refill_islands
        if find_kicad_python() is None:
            print('4. not asked: no KiCad here')
        else:
            from check_connected import point_in_polygon
            from plane_fill_model import trusted_zone_model
            isl = refill_islands(boards['thermal']).get(('G', 'B.Cu')) or []
            ring = [(.23 * a, .23 * b) for a, b in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))]
            theirs = [{k for k, q in enumerate(isl) if any(point_in_polygon(x + dx, y + dy, q) for dx, dy in ring)} for x, y in vias[:3]]
            m = trusted_zone_model(pcb, pcb.zones[0], {})
            ours = [m.query_component(x, y) for x, y in vias[:3]]
            check("4. KiCad's fill has the via above the pad on a piece of its own, and so has the model",
                  not theirs[0] & theirs[1] and theirs[1] and ours[0] != ours[1], (theirs, ours))
            of = {p.component_ref: m.pad_pieces(p) for p in pcb.pads_by_net[g]}
            check('   the pad past which the track runs does not join the piece above it; one in the open pour joins the pour',
                  ours[0] not in of['P'] and of['Q'] == (ours[2],), (of, ours))
        own_values(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
