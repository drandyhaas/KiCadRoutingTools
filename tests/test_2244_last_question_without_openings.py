#!/usr/bin/env python3
"""Issue 2244: the last question of a net, asked without the mask openings of other nets' pads, is asked of maps without them
(mask_openings.lifted).

  python3 tests/test_2244_last_question_without_openings.py

The rescue keeps its maps by net, copper and rung (net_rescue._pristine_rescue_map). With the openings lifted it was given the map it
had made with them, and a net that had to pass one stayed open. Rungs enough push that map out, so --escalation fab joined it.

1. under fine and under coarse rules, a net whose only way lies through the opening of another net's pad is joined under
   --escalation board, and kicad-cli's DRC names that opening and nothing else.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
import run_utils                                                # noqa: E402
from kicad_oracle import find_kicad_cli                         # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

RULES = dict(fine=dict(track=0.127, clearance=0.15, via=0.45, drill=0.2, h2h=0.2),
             hostile=dict(track=0.2, clearance=0.2, via=0.6, drill=0.3, h2h=0.25))
KINDS = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'hole_to_hole', 'track_width',
         'via_diameter', 'drill_out_of_range', 'annular_width', 'copper_edge_clearance'}
BAD = []


def project(r):
    return dict(
        board=dict(design_settings=dict(rules=dict(
            min_clearance=r['clearance'], min_track_width=r['track'], min_via_diameter=r['via'],
            min_through_hole_diameter=r['drill'], min_hole_clearance=0.2, min_hole_to_hole=r['h2h'],
            min_copper_edge_clearance=0.2))),
        meta=dict(filename='b.kicad_pro', version=1),
        net_settings=dict(classes=[dict(name='Default', clearance=r['clearance'], track_width=r['track'],
                                        via_diameter=r['via'], via_drill=r['drill'])], meta=dict(version=3)))


def check(ok, what):
    print(('   ok   ' if ok else '   FAIL ') + what)
    if not ok:
        BAD.append(what)


def board(path, r):
    """A from left to right, B's pad 0.03 mm past the clearance from its straight way and opened by 0.3 mm; B's locked tracks leave
    no other way"""
    top = 10 + r['track'] / 2 + r['clearance'] + 0.03
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('U1', 20, round(top + 3, 4), 'B', sx=6, sy=6)
    up = 10 - r['track'] / 2 - r['clearance'] - 0.03
    b.seg(20, 0.6, 20, round(up - 0.2, 4), 'B', w=0.4, locked=True)
    b.seg(20, round(top + 3, 4), 20, 19.4, 'B', w=0.4, locked=True)
    b.seg(20, 0.6, 20, 19.4, 'B', w=0.4, layer='B.Cu', locked=True)
    b.via(20, 0.9, 'B', size=r['via'], drill=r['drill'], locked=True)
    b.via(20, 19.1, 'B', size=r['via'], drill=r['drill'], locked=True)
    t = b.text().replace('(property "Reference" "U1"', '(solder_mask_margin 0.3)\n    (property "Reference" "U1"')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(t)
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(project(r), f)
    return path


def route(src, dst, r):
    shutil.copy(src[:-3] + 'pro', dst[:-3] + 'pro')
    run = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), src, dst, '--nets', 'A',
                          '--escalation', 'board', '--track-width', str(r['track']), '--clearance', str(r['clearance']),
                          '--via-size', str(r['via']), '--via-drill', str(r['drill']),
                          '--hole-to-hole-clearance', str(r['h2h']), '--board-edge-clearance', '0.2'],
                         capture_output=True, text=True, encoding='utf-8')
    if run.returncode or not os.path.exists(dst):
        raise SystemExit(f'BROKEN TEST: route.py rc {run.returncode}: {run.stdout[-600:]} {run.stderr[-600:]}')
    return dst


def drc(path):
    """(copper and mask faults by kind, open), or None without kicad-cli"""
    cli = os.environ.get('KICAD_CLI') or find_kicad_cli(warn=False)
    if not cli:
        return None
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '-o', path + '.json', path], capture_output=True)
    with open(path + '.json', encoding='utf-8') as f:
        d = json.load(f)
    n = {}
    for v in d['violations']:
        if v['type'] in KINDS | {'solder_mask_bridge'}:
            n[v['type']] = n.get(v['type'], 0) + 1
    # (B's pads and walls are not what is routed)
    return n, sum('[A]' in i['description'] for v in d['unconnected_items'] for i in v['items'])


def main():
    with tempfile.TemporaryDirectory() as td:
        def one(tag):
            r = RULES[tag]
            return drc(route(board(os.path.join(td, f'{tag}.kicad_pcb'), r), os.path.join(td, f'{tag}-out.kicad_pcb'), r))
        with ThreadPoolExecutor(2) as pool:
            res = list(pool.map(one, RULES))
        for tag, got in zip(RULES, res):
            if got is None:
                print(f'   SKIP 1. {tag}: no kicad-cli')
            else:
                check(not got[1] and set(got[0]) == {'solder_mask_bridge'}, f'1. {tag}: joined: {got}')
    print(f'{len(BAD)} failed' if BAD else 'not run: no kicad-cli' if None in res else 'all passed')
    return 1 if BAD else 77 if None in res else 0


if __name__ == '__main__':
    sys.exit(main())
