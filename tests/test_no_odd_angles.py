#!/usr/bin/env python3
"""Every track longer than a grid step runs at a multiple of 45 degrees.

A track at any other angle was joined and not routed, and nothing said so:
KiCad allows any angle, so no DRC names it, and the one tool that lists them
was run by nobody.

1. geometry_utils.odd_angle_tracks: which track counts -- longer than the grid
   step, its end beside its direction by more than rounding leaves; not a drawn
   shape, not one that lies in the board the run was given.
2. py_tools/check_orthonormal.py says it with its exit code, and --baseline
   leaves the author's own tracks out.
3. autoroute.py on in-repo boards with pin-row parts, pairs, pours and taps:
   none on the board it ships, however short, by its own count and by this one;
   the step that laid one is named.

`run_all` runs it as RUN_ALL_PARTS units: `--part I/N` routes every N-th of
BOARDS from the I-th, the first with 1 and 2 besides.
"""
import argparse
import glob
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from geometry_utils import odd_angle_tracks, off_eight_directions  # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from run_utils import check, evidence                        # noqa: E402

RUN_ALL_PARTS = 3
BOARDS = ('watchy', 'esp_prog', 'lvds_converter_dualclk', 'qfn_csi_underpad_diff', 'qfn_diffpair_escape')
GRID = 0.1
FAILED = []


def say(name, ok, got=''):
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f' -- got {got}'))
    if not ok:
        FAILED.append(name)


def seg(x0, y0, x1, y1, layer='F.Cu', graphic=False):
    return SimpleNamespace(start_x=x0, start_y=y0, end_x=x1, end_y=y1, layer=layer, net_id=1, graphic=graphic)


def rule():
    d = 1 / math.sqrt(2)
    say('1. a track along any of the eight directions stands beside none of them',
        all(off_eight_directions(5 * x, 5 * y) < 1e-12 for x, y in ((1, 0), (0, -1), (-1, 0), (d, d), (d, -d), (-d, d))))
    say('1. ...and one between two of them by how far its end stands off the nearer',
        abs(off_eight_directions(10, 1) - 1) < 1e-12 and abs(off_eight_directions(-10, 9) - 1 / math.sqrt(2)) < 1e-12,
        (off_eight_directions(10, 1), off_eight_directions(-10, 9)))
    slant, long_, short, hair, drawn = (seg(0, 0, 1, .3), seg(0, 5, 30, 5.2), seg(3, 3, 3.09, 3.03),
                                        seg(0, 7, 4, 7.004), seg(0, 9, 5, 7, graphic=True))
    pcb = SimpleNamespace(segments=[slant, long_, short, hair, drawn, seg(1, 1, 4, 1), seg(1, 1, 2, 2)])
    got = [s for _d, _o, s in odd_angle_tracks(pcb, GRID)]
    say('1. counted: one that slants, however little for its length; not one within a grid step, not what rounding leaves, not a drawn shape',
        got == [long_, slant], got)
    given = SimpleNamespace(segments=[seg(1, .3, 0, 0), seg(0, 5, 30, 5.2, layer='B.Cu')])
    got = [s for _d, _o, s in odd_angle_tracks(pcb, GRID, before=given)]
    say('1. ...nor one that lies in the board the run was given, whichever end it starts from; on another layer it is another', got == [long_], got)


def tool(tmp):
    src = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
    text = open(evidence(src), encoding='utf-8').read()
    i = text.rindex(')')
    odd = os.path.join(tmp, 'odd.kicad_pcb')
    with open(odd, 'w', encoding='utf-8') as fh:
        fh.write(text[:i] + '\t(segment\n\t\t(start 1 1)\n\t\t(end 4 2)\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n\t\t(net 0)\n\t)\n)\n')
    argv = [sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_tools', 'check_orthonormal.py'), odd]
    check(argv, refuse='FOUND 1 track(s)', code=1)
    say('2. the tool reports a slanted track by its exit code', True)
    r = check([*argv, '--baseline', odd], accept=True)
    say('2. ...and none against a board that has it already', 'NO track' in r.stdout, r.stdout[-300:])


def runs(tmp, boards):
    for name in boards:
        src = evidence(os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb'))
        out = os.path.join(tmp, name + '.kicad_pcb')
        r = subprocess.run([sys.executable, '-u', '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), src, out],
                           capture_output=True, text=True)
        m = re.search(r'^AUTOROUTE_SUMMARY: (\{.*\})$', r.stdout, re.M)
        if r.returncode or not m:
            say(f'3. {name}: a run to look at', False, (r.returncode, r.stdout[-400:], r.stderr[-400:]))
            continue
        given = parse_kicad_pcb(src)
        count = lambda f: odd_angle_tracks(parse_kicad_pcb(f), 0.0, before=given)          # noqa: E731
        found, by = count(out), []
        if found:
            seen = 0
            for step in sorted(glob.glob(os.path.join(out + '.autoroute', 'step*.kicad_pcb'))):
                n = len(count(step))
                if n > seen:
                    by.append((os.path.basename(step)[:-len('.kicad_pcb')], n - seen))
                seen = n
        say(f'3. {name}: no track of the board it ships slants', not found,
            (len(found), [(round(d, 2), round(o, 3), s.layer, s.start_x, s.start_y) for d, o, s in found[:4]], 'laid by', by))
        say(f'3. ...and its own summary says so', json.loads(m.group(1)).get('odd_angle_tracks') == len(found),
            json.loads(m.group(1)).get('odd_angle_tracks'))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--part', default='1/1', help='I/N: every N-th board from the I-th')
    i, n = (int(v) for v in ap.parse_args().part.split('/'))
    with tempfile.TemporaryDirectory() as tmp:
        if i == 1:
            rule()
            tool(tmp)
        runs(tmp, BOARDS[i - 1::n])
    print(f'{len(FAILED)} failed')
    sys.exit(1 if FAILED else 0)
