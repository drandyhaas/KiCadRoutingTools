#!/usr/bin/env python3
"""#1394: a route that fails AFTER the rip ladder ripped nets does not say
"no rippable blockers", is not called boxed in by static obstacles, and the
box-in hint never advises a clearance or track wider than the run's own.

Rows:
  1. `static_boxin_hint` advises a clearance / track only when it is NARROWER
     than the run's: a run at 0.09 / 0.0762 gets the grid advice alone, a run
     at 0.2 / 0.2 is still offered 0.15 / 0.15.
  2. A pad no rip can free: another net's track runs past the only opening of
     the wall round it, and beyond that track a second wall is closed, with a
     plate of other copper beneath it all. The ladder rips the track and still
     fails, whatever the router learns (a real board stood here until every net
     of it routed). Every "All rip-up attempts failed" is followed by an HONEST
     line -- the main pass's "ROUTE FAILED - ripping N blocker net(s) (...) did
     not free a path", or a re-route's "RIP-RESTORE" of the victim -- never by
     "no rippable blockers found" or a "search exhausted" static verdict.

    python3 tests/test_1394_ladder_failure_message.py     (a few seconds)
"""
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

os.environ['KICAD_PLAN_TOGETHER'] = '0'     # (what the search says when its rip ladder fails)

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from routing_diagnostics import static_boxin_hint               # noqa: E402



def _pad(num, x, y, w, h, net, layer='F.Cu'):
    return (f'  (pad "{num}" smd rect (at {x} {y}) (size {w} {h}) '
            f'(layers "{layer}") (net "{net}") (uuid "{net}{num}{x}{y}"))\n')


def _part(ref, x, y, pads):
    return (f' (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'  (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            + ''.join(pads) + ' )\n')


#: P2.1 stands in a wall open to the right; WAY's track runs from pad to pad
#: past the opening, with room for that one track; the wall beyond is closed.
BOARD = ("""(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))
 (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))
 (setup (pad_to_mask_clearance 0))
 (gr_rect (start 0 0) (end 30 16) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
"""
         + _part('P1', 4, 8, [_pad(1, 0, 0, 0.6, 0.6, 'SHUT')])
         + _part('P2', 22, 8, [
             _pad(1, 0, 0, 0.6, 0.6, 'SHUT'),
             _pad(2, -0.9, 0, 0.6, 2.4, 'WALL'), _pad(3, 0, -0.9, 2.4, 0.6, 'WALL'),
             _pad(4, 0, 0.9, 2.4, 0.6, 'WALL'),
             _pad(5, 1.55, -2.5, 0.3, 0.3, 'WAY'), _pad(6, 1.55, 2.5, 0.3, 0.3, 'WAY'),
             _pad(7, 0.05, -3.3, 4.9, 0.6, 'WALL'), _pad(8, 0.05, 3.3, 4.9, 0.6, 'WALL'),
             _pad(9, -2.1, 0, 0.6, 7.2, 'WALL'), _pad(10, 2.2, 0, 0.6, 7.2, 'WALL'),
             _pad(11, 0.05, 0, 6.1, 8.4, 'PLATE', 'B.Cu')])
         + ')\n')

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def main():
    res = {'iterations_forward': 30, 'iterations_backward': 0}
    fine = SimpleNamespace(grid_step=0.1, clearance=0.09, track_width=0.0762)
    wide = SimpleNamespace(grid_step=0.1, clearance=0.2, track_width=0.2)
    h = static_boxin_hint(res, fine)
    check('1. a run at 0.09 / 0.0762 is not advised a wider clearance or track',
          '--clearance' not in h and '--track-width' not in h and '--grid-step 0.05' in h, h)
    h = static_boxin_hint(res, wide)
    check('1. a run at 0.2 / 0.2 is still offered 0.15 / 0.15',
          '--clearance 0.15' in h and '--track-width 0.15' in h, h)

    tmp = tempfile.mkdtemp(prefix='t1394_')
    board = os.path.join(tmp, 'shut_in.kicad_pcb')
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(BOARD)
    r = subprocess.run(
        [sys.executable, '-X', 'utf8', 'py_router/route.py', board,
         os.path.join(tmp, 'out.kicad_pcb'), '--nets', 'SHUT', 'WAY',
         '--track-width', '0.2', '--clearance', '0.15', '--via-size', '0.5',
         '--via-drill', '0.3', '--layers', 'F.Cu', 'B.Cu', '--max-ripup', '5'],
        cwd=ROOT, capture_output=True, text=True, encoding='utf-8', errors='replace')
    lines = (r.stdout + r.stderr).splitlines()
    after = [i for i, l in enumerate(lines)
             if 'All rip-up attempts failed: Restoring' in l]
    nxt = [lines[j] for i in after for j in range(i + 1, min(i + 3, len(lines)))
           if 'ROUTE FAILED' in lines[j]]
    check('2. the repro hit a ladder failure', bool(after), f'{len(after)} ladder failure(s)')

    def honest(i):
        follow = lines[i + 1:i + 3]
        return any(re.search(r'ROUTE FAILED - ripping \d+ blocker net\(s\) \(.*\) '
                             r'did not free a path', l) or 'RIP-RESTORE' in l
                   for l in follow)
    dishonest = [lines[i] for i in after if not honest(i)]
    check('2. every ladder failure is followed by an honest line (the ripped '
          'nets named, or the victim\'s restore)', bool(after) and not dishonest,
          str(dishonest[:2]))
    check('2. no "no rippable blockers found" follows a ladder failure',
          not any('no rippable blockers found' in l for l in nxt), str(nxt[:2]))
    bad = [lines[j] for i in after for j in range(i + 1, min(i + 4, len(lines)))
           if 'search exhausted' in lines[j] or '--clearance 0.15' in lines[j]]
    check('2. no static box-in verdict or wider-clearance advice after a ladder failure',
          not bad, str(bad[:1])[:200])

    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL OK')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
