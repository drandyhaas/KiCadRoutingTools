#!/usr/bin/env python3
"""ground_finish.Fills: the whole board is filled for each question of the ground's last step, and every field of its grounds is told, also those that go.

  python3 tests/test_the_ground_filled_by_itself.py

A board of 30 x 20 mm, two grounds and a supply. The ground is poured on both faces. Over it on the front lies the supply's pour, cut by a line into the part that its pad is in and one that
hangs on nothing, a hole of the ground in that; on the back a second ground's, cut the same way. Both loose parts go, and the ground gets there. A field of the ground hangs on nothing in a
ring of tracks: a via ties it.

1. the fields that hang on nothing are told apart: they are among all fields, and not in what stays; the supply's, which is no ground, is not there at all;
2. the ground gets where the other ground's loose part was, and stands beside that part where every field is asked for as if it stayed;
3. no text is filled twice for the same question; a via in the loose field holds it;
4. of two pours with one uuid neither is lost;
5. the step ties the ground and gives its pins spokes; so it does where the file gives a zone no uuid (an old board's teardrop in the solder mask has another at each reading).
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import ground_finish as GF  # noqa: E402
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
    from shapely import Point, Polygon

    from ground_ties import with_vias
    from kicad_parser import Via
    with tempfile.TemporaryDirectory(prefix='ground_parts_') as td:
        path = written(os.path.join(td, 'b.kicad_pcb'))
        pcb, nets = read(path), {'GND', 'AGND'}
        with open(path, encoding='utf-8') as f:
            text = f.read()
        fills = GF.Fills(path, nets)
        in_ring, in_supply, in_second = (11.5, 4.5), (26, 7), (11, 16)                # (in the ring of tracks; in the supply's loose part; in the second ground's)

        def has(its, net, layer, at):
            return any(Polygon(p).buffer(0).contains(Point(at)) for n, l, p in its if (n, l) == (net, layer))

        def quiet(call, *a, **k):
            with contextlib.redirect_stdout(io.StringIO()):
                return call(*a, **k)
        first = quiet(GF.Said, text, path, nets, fills=fills)
        stays = [(net, layer, p) for _u, net, layer, p in fills.left(first.fill)]
        every = [(net, layer, p) for net, its in first.fill.its.values() for layer, _goes, p in its]
        check('1. a field that hangs on nothing is told, and does not stay', has(every, 'GND', 'F.Cu', in_ring) and not has(stays, 'GND', 'F.Cu', in_ring))
        check("1. ...so is the second ground's loose part", has(every, 'AGND', 'B.Cu', in_second) and not has(stays, 'AGND', 'B.Cu', in_second))
        check("1. the supply's is not there, and the ground is in its place", not has(every, 'VCC', 'F.Cu', in_supply) and has(stays, 'GND', 'F.Cu', in_supply))
        check("2. the ground is where the second one's loose part was", has(stays, 'GND', 'B.Cu', in_second))
        held = quiet(fills.ask, text, every=True)
        fields = [(net, layer, p) for (net, layer), its in fills.fields_of(held).items() for p in its]
        check('2. ...and beside it where every field is to stay', has(fields, 'AGND', 'B.Cu', in_second) and not has(fields, 'GND', 'B.Cu', in_second) and has(fields, 'GND', 'F.Cu', in_ring))
        check('3. each question is filled for once', first.fill.anew and held.anew and not quiet(fills.ask, text).anew and not quiet(fills.ask, text, every=True).anew)
        ids = {n.name: i for i, n in pcb.nets.items()}
        pcb.vias.extend(Via(x=x, y=y, size=0.5, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=ids['GND']) for x, y in (in_ring, in_second))
        tied = quiet(fills.ask, with_vias(text, pcb, pcb.vias[-2:]))
        check('3. a via holds the field, and another text is filled anew', tied.anew and has([(net, layer, p) for _u, net, layer, p in fills.left(tied)], 'GND', 'F.Cu', in_ring))
        bare = ''.join(text[a:b] for a, b in zip([0] + [b for _a, b in GF.blocks(text)[2:]], [a for a, _b in GF.blocks(text)[2:]] + [len(text)]))
        check('3. one fill does for both questions where nothing lies beneath a field that goes', quiet(fills.ask, bare).anew and not quiet(fills.ask, bare, every=True).anew)
        double = quiet(GF.Said, text.replace(UID[1], UID[0]), path, nets, fills=fills)
        area = {l: [round(said.ground(l).area, 3) for said in (first, double)] for l in ('F.Cu', 'B.Cu')}
        check('4. two pours with one uuid: the ground and the links are the same', all(a == b > 100 for a, b in area.values()) and first.open == double.open is not None, (area, first.open, double.open))
        new, did = quiet(GF.finish, text, read(path), nets, path, '', 0.5, 0.3)
        check('5. the step ties the ground and gives its pins spokes', did['ties'] and did['spokes'] and did['open'] and did['open'][1] <= did['open'][0] and new != text, did)
        nameless = '  (zone (net 0) (net_name "") (layer "F.Mask") (hatch none 0.1) (connect_pads (clearance 0.1)) (min_thickness 0.1)\n    (fill yes) (polygon (pts (xy 20 14) (xy 22 14) (xy 22 16) (xy 20 16))))\n'
        masked = os.path.join(td, 'm.kicad_pcb')
        shutil.copy(path[:-len('kicad_pcb')] + 'kicad_pro', masked[:-len('kicad_pcb')] + 'kicad_pro')
        with open(masked, 'w', encoding='utf-8') as f:
            f.write(text[:text.rstrip().rindex(')')] + nameless + ')\n')
        with open(masked, encoding='utf-8') as f:
            _new, old = quiet(GF.finish, f.read(), read(masked), nets, masked, '', 0.5, 0.3)
        check('5. ...and with a zone without a uuid', old['ties'] == did['ties'] and old['spokes'] == did['spokes'], old)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
