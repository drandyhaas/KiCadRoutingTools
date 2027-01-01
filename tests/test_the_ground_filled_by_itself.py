#!/usr/bin/env python3
"""ground_finish.Fills: KiCad fills the pours that have changed since the last question alone, and says of them what it says of the whole board.

  python3 tests/test_the_ground_filled_by_itself.py          (exit 77 without a pcbnew of KiCad 10 or later)

A board of 30 x 20 mm, two grounds and a supply. The ground is poured on both faces. Over it on the front lies the supply's pour, cut by a line into the part that its pad is in and one that
hangs on nothing, a hole of the ground in that; on the back a second ground's, cut the same way. KiCad leaves both loose parts out, and the ground gets there. A field of the ground hangs on
nothing in a ring of tracks: a via ties it.

1. the board as it is, one face farther off than the other, and with two vias on it: the fill by parts is the one of the whole board to 0.02 mm2 on each face, and as many links are missing;
2. of the second of those the supply's pour, which has not changed, is not filled again, and what has been filled is not filled for the same text;
3. of two pours with one uuid neither is lost: the fill is that of the whole board, once more too;
4. the step makes the same board as with a KiCad that fills the whole board for each question, as those without such a pcbnew do, says the same of it, and lets KiCad fill it whole less often;
5. a zone that the file gives no uuid (an old board's teardrop in the solder mask) has another at each reading: the step is done all the same.
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import ground_finish as GF  # noqa: E402
import kicad_exact_fill as KF  # noqa: E402
import kicad_oracle  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from synth import RoutingBoard  # noqa: E402

BAD, N = [], [0]
POURS = (('GND', 'F.Cu', 0, (0.3, 0.3, 29.7, 19.7)), ('GND', 'B.Cu', 0, (0.3, 0.3, 29.7, 19.7)), ('VCC', 'F.Cu', 2, (16, 2, 28, 9)), ('AGND', 'B.Cu', 1, (2, 11, 13, 18)))
UID = [f'aaaaaaaa-0000-4000-8000-00000000000{k}' for k in range(len(POURS))]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def written(path):
    b = RoutingBoard(30, 20)
    for net in ('GND', 'VCC', 'AGND', 'T'):
        b.net(net)
    for ref, x, y, net in (('J1', 5, 5, 'GND'), ('J2', 15, 12, 'GND'), ('J3', 24.5, 5, 'GND'), ('P1', 18, 5, 'VCC'), ('P2', 4, 15, 'AGND')):
        b.pad(ref, x, y, net, 1.7, 1.7, tht=True)
    b.seg(21, 0.5, 21, 11, 'T')
    b.seg(8, 9, 8, 19.4, 'T', layer='B.Cu')
    b.ring([(9, 2), (14, 2), (14, 7), (9, 7)], 'T')
    text = b.text()
    zones = ''.join(f'  (zone (net {["", "GND", "VCC", "AGND"].index(net)}) (net_name "{net}") (layer "{layer}") (uuid "{uid}") (hatch edge 0.5) (priority {first}) (connect_pads yes (clearance 0.1)) '
                    f'(min_thickness 0.1)\n    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))\n'
                    for uid, (net, layer, first, (x0, y0, x1, y1)) in zip(UID, POURS))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:text.rstrip().rindex(')')] + zones + ')\n')
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.1, "min_resolved_spokes": 2}}}, "net_settings": {"classes": [{"name": "Default", "clearance": 0.1}]}}')
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    from ground_ties import with_vias
    from kicad_parser import Via
    if kicad_oracle.find_kicad_cli(warn=False) is None:
        print('SKIP: no KiCad')
        return 77
    with tempfile.TemporaryDirectory(prefix='ground_parts_') as td:
        path = written(os.path.join(td, 'b.kicad_pcb'))
        pcb, nets = read(path), {'GND', 'AGND'}
        with open(path, encoding='utf-8') as f:
            text = f.read()
        fills, real, given = GF.Fills(path, pcb, nets), KF.refill_changed, []

        def noted(*a, **k):
            got = real(*a, **k)
            given.append(got and {u for u, (_net, fill, _sure) in got[0].items() if fill is not None})
            return got
        KF.refill_changed = noted
        try:
            first = GF.Said(text, path, nets, fills=fills, links=True)
            if not fills.apart:
                print('SKIP: no pcbnew of KiCad 10 to fill some pours alone')
                return 77
            ids = {n.name: i for i, n in pcb.nets.items()}
            vias = [Via(x=x, y=y, size=0.5, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=ids['GND']) for x, y in ((26, 7), (11, 16))]
            farther = GF.drawn(text, {UID[1]: 0.25})
            tied = with_vias(farther, pcb, vias)
            for what, board in (('as it is', text), ('one face farther off', farther), ('two vias on it', tied)):
                if board is tied:
                    pcb.vias.extend(vias)
                    fills.tie(now.fill, vias, SimpleNamespace(obstacle_clearance=lambda _n: 0.1, layer_clearance=lambda _l, mm: mm))
                now, whole = first if board is text else GF.Said(board, path, nets, fills=fills, links=True), GF.Said(board, path, nets, fills=GF.Fills(path, None, nets))
                apart = {l: round(now.ground(l).symmetric_difference(whole.ground(l)).area, 3) for l in ('F.Cu', 'B.Cu')}
                check(f'1. {what}: the same fill, the same links', max(apart.values()) <= 0.02 and now.open == whole.open is not None and now.fill.report is None, (apart, now.open, whole.open))
            check('2. what has not changed is not filled again', given[0] == set(UID) and UID[2] not in given[1] and UID[1] in given[1], given)
            n = len(given)
            GF.Said(tied, path, nets, fills=fills)
            check('2. ...nor what is known', len(given) == n, given[n:])
            twin, double = GF.Fills(path, read(path), nets), text.replace(UID[1], UID[0])
            for again in range(2):
                now, whole = GF.Said(double, path, nets, fills=twin, links=True), GF.Said(double, path, nets, fills=GF.Fills(path, None, nets))
                apart = {l: round(now.ground(l).symmetric_difference(whole.ground(l)).area, 3) for l in ('F.Cu', 'B.Cu')}
                check('3. two pours with one uuid' + ', once more' * again, max(apart.values()) <= 0.02 and min(whole.ground(l).area for l in apart) > 100 and now.open == whole.open and twin.apart,
                      (apart, now.open, whole.open))
            got, drc = {}, kicad_oracle.refilled_drc
            for way in ('by parts', 'whole'):
                asked = [0]

                def counted(*a, **k):
                    asked[0] += not k.get('filled')
                    return drc(*a, **k)
                KF.refill_changed, kicad_oracle.refilled_drc = noted if way == 'by parts' else lambda *a, **k: None, counted
                try:
                    with contextlib.redirect_stdout(io.StringIO()):
                        got[way] = *GF.finish(text, read(path), nets, path, '', 0.5, 0.3), asked[0]
                finally:
                    kicad_oracle.refilled_drc = drc
            nameless = '  (zone (net 0) (net_name "") (layer "F.Mask") (hatch none 0.1) (connect_pads (clearance 0.1)) (min_thickness 0.1)\n    (fill yes) (polygon (pts (xy 20 14) (xy 22 14) (xy 22 16) (xy 20 16))))\n'
            masked = os.path.join(td, 'm.kicad_pcb')
            shutil.copy(path[:-len('kicad_pcb')] + 'kicad_pro', masked[:-len('kicad_pcb')] + 'kicad_pro')
            with open(masked, 'w', encoding='utf-8') as f:
                f.write(text[:text.rstrip().rindex(')')] + nameless + ')\n')
            KF.refill_changed = real
            with open(masked, encoding='utf-8') as f, contextlib.redirect_stdout(io.StringIO()):
                _new, old = GF.finish(f.read(), read(masked), nets, masked, '', 0.5, 0.3)
        finally:
            KF.refill_changed = real
        (one, did, few), (two, said, many) = got['by parts'], got['whole']
        bare = lambda t: re.sub(r'\(uuid "[^"]*"\)', '', t)                       # noqa: E731
        same = [k for k in said if k not in ('fills', 'mm2')]
        check('4. the step makes the same board both ways', bare(one) == bare(two) != bare(text) and did['ties'] and did['spokes'], did)
        check('4. ...says the same of it', {k: did[k] for k in same} == {k: said[k] for k in same} and all(abs(a - b) <= 1 for l in said['mm2'] for a, b in zip(did['mm2'][l], said['mm2'][l])), (did, said))
        check('4. ...and has it filled whole less often', few < many, (few, many))
        check('5. a zone without a uuid: done all the same', old['ties'] == did['ties'] and old['spokes'] == did['spokes'], old)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
