#!/usr/bin/env python3
"""No pour between a card edge's contact fingers and the board's edge (py_router/pour_last.py, finger_strips).

  python3 tests/test_no_pour_before_the_fingers.py

The edge past the fingers is bevelled: copper there is laid bare just where the socket's springs come over it. Tracks and vias
were kept out of the whole strip, from the fingers' inner ends to past the edge (net_keepouts.derive_finger_bands), pours only
out of the fingers and half a millimetre round them -- so the ground stood in front of every finger that ends farther from the
edge, as the stock PCI Express edges do -- and the pour laid before the routing did not ask at all.

The board is test_2022's: four fingers on the front, ending 1.4 mm short of the bottom edge; here the third is ground, with two
ground pads elsewhere.

1. the field: the fingers' face alone, from half a millimetre inside their inner ends to the edge, the gaps between them too;
   none on a board without such a part;
2. the pour step's ground on the front keeps out of it, for a dialog as for the file, and is whole on the back;
3. the board routes whole: the ground finger gets its way to the pour from its inner end, and nothing lies in the strip;
4. the pour laid last keeps out of it on the front and covers the back;
5. of a part the board has on record as a card's edge, drawn with plain pads, the same.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _p))

import test_2022_finger_band as band                             # noqa: E402
from run_utils import evidence, tool                             # noqa: E402

RUN_ALL_TIMEOUT = 300
FAILS = []


def check(what, ok, detail=''):
    print(('ok   ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail != '' else ''))
    if not ok:
        FAILS.append(what)


def run(name, *argv):
    r = subprocess.run([sys.executable, tool(name), *argv], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if 'Traceback' in r.stderr:
        raise SystemExit(f'BROKEN TEST: {name}: {r.stderr[-1500:]}')
    return r


def main():
    from shapely.geometry import Polygon, box
    from shapely import union_all
    from pour_last import finger_strips
    x = [band.PLUG_AT[0] + dx for dx in band.FINGER_X]
    strip = box(x[0] - 0.75, band.INNER, x[3] + 0.75, 20)                        # from the inner ends to the edge
    front = box(x[0] - 0.75, band.OUTER, x[3] + 0.75, 20)

    with tempfile.TemporaryDirectory(prefix='before_fingers_') as td:
        at = lambda n: os.path.join(td, n + '.kicad_pcb')                      # noqa: E731

        def board(name, edit=lambda t: t):
            band.write_board(at(name), extra=band._pad('G1', 5, 5, 'GND') + band._pad('G2', 25, 5, 'GND', 'B.Cu'))
            with open(at(name), encoding='utf-8') as f:
                text = edit(f.read().replace('(net "N3")', '(net "GND")'))
            with open(at(name), 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
            return band.parse(at(name))

        def poured(path, layer):
            return union_all([Polygon(z.polygon, z.holes).buffer(0) for z in band.parse(evidence(path)).zones if z.layer == layer])

        # 1
        pcb = board('card')
        its = finger_strips(pcb)
        whole = box(x[0] - 1.24, band.INNER - 0.49, x[3] + 1.24, 20)
        check('1. the field of the fingers, on their face alone', list(its) == ['F.Cu'] and its['F.Cu'].covers(whole)
              and not its['F.Cu'].intersects(box(0, 0, 30, band.INNER - 0.51)), {k: [round(v, 2) for v in g.bounds] for k, g in its.items()})
        plain = board('plain', lambda t: t.replace(' connect rect', ' smd rect').replace('"Test:Plug"', '"Test:Part"').replace(
            '(attr exclude_from_pos_files board_only)', '(attr smd)'))
        check('1. ...none of a part that nothing marks', finger_strips(plain) == {}, finger_strips(plain))

        # 2
        run('route_planes.py', at('card'), at('planes'), '--nets', 'GND', 'GND', '--plane-layers', 'F.Cu', 'B.Cu')
        shape = poured(at('planes'), 'F.Cu')
        check('2. the pour step keeps out of it', shape.area > 300 and not shape.intersects(its['F.Cu'].buffer(-0.01)),
              f"{shape.area:.0f} mm2, in the strip {shape.intersection(strip).area:.2f}, before the fingers {shape.intersection(front).area:.2f}")
        check('2. ...on their face alone', poured(at('planes'), 'B.Cu').covers(box(x[0], 13, x[3], 19)))
        from route_planes import create_plane
        with contextlib.redirect_stdout(io.StringIO()):
            res = create_plane(at('card'), '', ['GND'], ['F.Cu'], return_results=True, dry_run=True)
        data = next(r for r in res if isinstance(r, list) and r and isinstance(r[0], dict) and 'polygon_points' in r[0])
        got = union_all([Polygon(z['polygon_points'], z.get('holes') or ()) for z in data if z['layer'] == 'F.Cu'])
        check('2. ...for a dialog too', got.area > 300 and not got.intersects(its['F.Cu'].buffer(-0.01)))

        # 3
        run('route.py', at('planes'), at('routed'), '--nets', '*')
        said = run('check_connected.py', at('routed'))
        check('3. the board routes whole', said.returncode == 0, said.stdout.strip().split('\n')[-1][:160])
        pcb = band.parse(evidence(at('routed')))
        gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
        inside = [s for s in pcb.segments if s.net_id == gnd and s.layer == 'F.Cu' and max(s.start_y, s.end_y) > band.OUTER]
        check('3. ...with nothing of the ground before the fingers', not inside, len(inside))

        # 4
        run('route.py', at('card'), at('bare'), '--nets', 'SIG', 'N2')
        run('pour_last.py', at('bare'), at('last'), '--net', 'GND')
        shape, back = poured(at('last'), 'F.Cu'), poured(at('last'), 'B.Cu')
        check('4. the pour laid last keeps out of it', shape.area > 300 and not shape.intersects(its['F.Cu'].buffer(-0.01)),
              f"{shape.area:.0f} mm2, before the fingers {shape.intersection(front).area:.2f}")
        check('4. ...and covers the back', back.covers(box(x[0], 13, x[3], 19)))

        # 5
        from card_edges import save_card_edges
        with open(at('plain')[:-3] + 'pro', 'w', encoding='utf-8') as f:
            f.write('{}')
        save_card_edges(at('plain'), {'J1': 'a card edge, said by the test'})
        its = finger_strips(band.parse(at('plain')))
        check('5. of a part on record the same', list(its) == ['F.Cu'] and its['F.Cu'].covers(whole), {k: g.bounds for k, g in its.items()})
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
