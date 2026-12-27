#!/usr/bin/env python3
"""Where a supply is left narrower than asked: which net, how long, how narrow, at which pad (#1872).

  python3 tests/test_narrow_places.py      (about 5 s)

A route step, the finishing step (--rails-only) and autoroute.py name the places in their last lines, the worst first.

1. The places of a drawn board (rail_widths.narrow_places): a thin stretch that goes on through a via is one place, on
   both layers; a thin track into a pad names the pad; a track a little under the width asked for comes last, however long;
   a neck at a pad no longer than a pad's neck is none, nor is anything of a net with a pour.
2. route.py whole, a supply asked for at 2 mm through a corridor that holds 0.8 mm: the last lines name the place, the
   summary holds it, and the engine call the plugin makes returns the same.
3. The finishing step on that board: the same place, in its last lines and its summary."""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402

BAD = []


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


def text(nets, pads, copper='', size=(50, 30)):
    """a two-layer board: `nets` the names, `pads` [(part, net, x, y, width, height, drill)]"""
    out = ''
    for ref, net, x, y, w, h, drill in pads:
        kind = f'thru_hole rect (at 0 0) (size {w} {h}) (drill {drill}) (layers "*.Cu")' if drill else f'smd rect (at 0 0) (size {w} {h}) (layers "F.Cu")'
        out += (f' (footprint "t:P" (layer "F.Cu") (at {x} {y})\n  (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n'
                f'  (pad "1" {kind} (net {nets.index(net) + 1} "{net}")))\n')
    return ('(kicad_pcb\n (version 20221018)\n (generator "t")\n (general (thickness 1.6))\n'
            ' (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n (net 0 "")\n'
            + ''.join(f' (net {i + 1} "{n}")\n' for i, n in enumerate(nets))
            + f' (gr_rect (start 0 0) (end {size[0]} {size[1]}) (layer "Edge.Cuts") (width 0.1))\n' + out + copper + ')\n')


def track(x1, y1, x2, y2, w, net, layer='F.Cu'):
    return f' (segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "{layer}") (net {net}))\n'


def drawn(tmp):
    from kicad_parser import parse_kicad_pcb
    from rail_widths import narrow_places, said_places
    pads = [('J1', '+12V', 5, 10, 3, 3, 0), ('J2', '+12V', 45, 10, 3, 3, 1), ('U1', '+12V', 15, 20, 0.3, 1, 0),
            ('U2', '+12V', 5, 20, 1, 1, 0), ('J3', '+12V', 35, 25, 2, 2, 0),
            ('C1', 'GND', 5, 27, 1, 1, 0), ('C2', 'GND', 25, 27, 1, 1, 0)]
    copper = (track(5, 10, 15, 10, 2, 1) + track(15, 10, 25, 10, 0.25, 1)                             # through a via ..
              + ' (via (at 25 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))\n'
              + track(25, 10, 30, 10, 0.5, 1, 'B.Cu') + track(30, 10, 45, 10, 2, 1, 'B.Cu')           # .. and on: 15 mm
              + track(15, 10, 15, 17, 2, 1) + track(15, 17, 15, 20, 0.3, 1)                           # a neck of a pad's own width
              + track(5, 10, 5, 14, 2, 1) + track(5, 14, 5, 20, 0.25, 1)                              # 6 mm into U2
              + track(15, 25, 35, 25, 1.9, 1)                                                         # 20 mm a little under it
              + track(5, 27, 25, 27, 0.1, 2)
              + ' (zone (net 2) (net_name "GND") (layer "B.Cu") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2)\n'
                '  (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 1 1) (xy 49 1) (xy 49 29) (xy 1 29))))\n')
    path = os.path.join(tmp, 'drawn.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text(['+12V', 'GND'], pads, copper))
    pcb = parse_kicad_pcb(path)
    of = lambda net: narrow_places(pcb, [s for s in pcb.segments if s.net_id == net], net, 2.0)      # noqa: E731
    got = of(1)
    brief = [(p['mm'], p['narrowest_mm'], p['layers'], p['pads']) for p in got]
    check('1. a thin stretch on through a via is one place, and the worst comes first',
          brief[:1] == [(15.0, 0.25, ['F.Cu', 'B.Cu'], [])] and got[0]['at'] == [20.0, 10.0], got)
    check('1. a thin track into a pad names the pad', brief[1:2] == [(6.0, 0.25, ['F.Cu'], ['U2.1'])], got)
    check('1. a track a little under the width comes last, however long', brief[2:] == [(20.0, 1.9, ['F.Cu'], ['J3.1'])], got)
    check('1. ...and nothing else: no neck at a pad, no longer than a pad may have', len(got) == 3, got)
    check('1. nothing of a net with a pour', of(2) == [], of(2))
    said = said_places([('+12V', 2.0, p) for p in got], most=2)
    check('1. said in one line', said == '+12V 15 mm down to 0.25 of 2 mm round (20, 10) (F/B); +12V 6 mm down to 0.25 of 2 mm at U2.1 (F); 1 more', said)


def corridor(path):
    """+12V from one pad to another through a corridor 8 mm long that holds a 0.8 mm track, one layer to route on"""
    pads = [('J1', '+12V', 5, 10, 3, 3, 0), ('J2', '+12V', 35, 10, 3, 3, 0)]
    for k, y in enumerate((4.4, 15.6)):
        pads += [(f'W{2 * k + 1}', 'SIG', 20, y, 8, 10, 0)]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text(['+12V', 'SIG'], pads, size=(40, 20)))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        drawn(tmp)
        src, out, end = (os.path.join(tmp, n) for n in ('in.kicad_pcb', 'out.kicad_pcb', 'end.kicad_pcb'))
        corridor(src)
        args = ['--nets', '+12V', '--layers', 'F.Cu', '--track-width', '0.25', '--clearance', '0.2']
        wide = ['--power-nets', '+12V', '--power-nets-widths', '2.0']

        def run(*argv):
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), *argv], capture_output=True, text=True,
                               encoding='utf-8', errors='replace', timeout=600)
            return r.stdout + r.stderr
        js = os.path.join(tmp, 'o.json')
        log = run(src, out, *args, *wide, '--json-out', js)
        evidence(out, 'the routed board')
        with open(js, encoding='utf-8') as f:
            row = json.load(f)['power_widths']['+12V']
        one = row.get('narrow_places') or [{}]
        check('2. the control: the corridor is narrower than asked, and the net goes through it', 0.25 < row['min_mm'] < 0.9 and row['length_mm'] > 25, row)
        check('2. the summary holds the place', len(one) == 1 and 8 <= one[0].get('mm', 0) <= 16 and one[0]['narrowest_mm'] == row['min_mm']
              and one[0]['layers'] == ['F.Cu'] and one[0]['pads'] == [], one)
        line = next((q for q in log.splitlines() if 'the worst first' in q), '')
        check('2. ...and the last lines name it', f"+12V {one[0].get('mm', 0):g} mm down to {row['min_mm']:g} of 2 mm round (" in line, line)
        import route
        with contextlib.redirect_stdout(io.StringIO()):
            got = route.batch_route(src, '', ['+12V'], return_results=True, layers=['F.Cu'], track_width=0.25, clearance=0.2,
                                    power_nets=['+12V'], power_nets_widths=[2.0])[3]
        theirs = ((got.get('power_widths') or {}).get('+12V') or {}).get('narrow_places')
        check("2. the plugin's engine call returns the same place", theirs == one, (theirs, one))
        log = run(out, end, '--rails-only')
        said = next((json.loads(q[len('JSON_SUMMARY: '):]) for q in log.splitlines() if q.startswith('JSON_SUMMARY: ')), {})
        left = ((said.get('rail_widths') or {}).get('narrow_places') or {}).get('+12V') or []
        check('3. the finishing step names what it leaves', len(left) == 1 and left[0]['layers'] == ['F.Cu'] and left[0]['mm'] <= one[0]['mm'] + 0.05
              and any('narrow still' in q and '+12V' in q for q in log.splitlines()), (left, log[-900:]))
    print(f'FAILED: {len(BAD)}: {BAD}' if BAD else 'PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
