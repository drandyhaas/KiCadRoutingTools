#!/usr/bin/env python3
"""A run of one net of a width of its own is planned as a run of many is (#1983, #1872).

  python3 tests/test_plan_a_wide_net_alone.py      (about 5 s)

The plan of all nets together (py_router/plan_together.py) took two nets or more, so a supply routed in a step of its own
was the search's: that asks for the whole width, and where a long edge has no way at it for the run's track -- a 2 mm
supply through a gap that holds 1.6 mm was laid at 0.25 mm there. The plan finds the way with as little of it narrow as
there is and draws it as wide as it fits.

1. route.py, +12V alone at 2 mm, 24 mm from pad to pad through a gap that holds 1.6 mm: planned, nothing under 1 mm.
2. The engine call the plugin makes ships the same widths.
3. Where nothing is in the way it is 2 mm from pad to pad.
4. Control: a net of the run's own width alone is the search's, as before; no plan is made for it."""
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
from test_narrow_places import text                                      # noqa: E402

BAD = []


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


def board(path, gap):
    """+12V from one pad to another; GAP: how far apart the two walls between them stand (None: no wall)"""
    pads = [('J1', '+12V', 5, 10, 3, 3, 0), ('J2', '+12V', 29, 10, 3, 3, 0)]
    if gap:
        h = 10 - gap / 2
        pads += [('W1', 'SIG', 17, h / 2, 3, h, 0), ('W2', 'SIG', 17, 20 - h / 2, 3, h, 0)]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text(['+12V', 'SIG'], pads, size=(34, 20)))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        def run(name, gap, *wide):
            src, out, js = (os.path.join(tmp, name + e) for e in ('.kicad_pcb', '_out.kicad_pcb', '.json'))
            board(src, gap)
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, out, '--nets', '+12V', '--layers', 'F.Cu',
                                '--track-width', '0.25', '--clearance', '0.2', '--json-out', js, *wide],
                               capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=600)
            evidence(out, f'{name}: the routed board')
            with open(js, encoding='utf-8') as f:
                doc = json.load(f)
            return src, (doc.get('power_widths') or {}).get('+12V') or {}, doc.get('routed_single'), r.stdout + r.stderr
        wide = ('--power-nets', '+12V', '--power-nets-widths', '2.0')
        src, row, routed, log = run('gap', 2.0, *wide)
        check('1. +12V alone is planned', 'Plan: 1 of 1 net(s)' in log and routed == ['+12V'], (routed, log[-600:]))
        check('1. ...as wide as it fits in the gap, and at 2 mm beside it', 1.0 <= (row.get('min_mm') or 0) <= 1.6
              and row['by_width_mm'].get('2', 0) >= 15, row)
        import route
        with contextlib.redirect_stdout(io.StringIO()):
            got = route.batch_route(src, '', ['+12V'], return_results=True, layers=['F.Cu'], track_width=0.25, clearance=0.2,
                                    power_nets=['+12V'], power_nets_widths=[2.0])[3]
        theirs = (got.get('power_widths') or {}).get('+12V') or {}
        check("2. the plugin's engine call ships the same widths", theirs.get('by_width_mm') == row.get('by_width_mm'), (theirs, row))
        _src, row, routed, _log = run('free', None, *wide)
        check('3. with nothing in the way: 2 mm from pad to pad', routed == ['+12V'] and row.get('min_mm') == 2.0, row)
        _src, _row, routed, log = run('thin', 2.0)
        check('4. control: a net of the width of the run alone is the search\'s', routed == ['+12V'] and 'Plan: ' not in log, log[-600:])
    print(f'FAILED: {len(BAD)}: {BAD}' if BAD else 'PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
