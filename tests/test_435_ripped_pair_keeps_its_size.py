"""#435: a pair that is ripped and laid again keeps the width and gap of its class.

With --track-width and --diff-pair-gap omitted each pair of a call is built at
its own net class's diff_pair_width / diff_pair_gap, on obstacle maps made for
it. The loop that lays a ripped pair again read the call's settings and maps
instead, so such a pair came back at the DEFAULT class's width and gap: a pair
of a class sized for its impedance shipped at another one, and nothing said so.

The board is tests/fixtures/pose_heads (six pairs between two arrays, in each
other's way), its project a Default class at 0.2 / 0.25 mm and a class PAIR at
0.13 / 0.16 mm that holds the six. Several of them are ripped for another and
laid again. Every track the step lays for a pair must be 0.13 mm wide, and two
members side by side 0.29 mm apart. The run's count of successes is that of the
pairs it joined: a route taken up for another was subtracted twice, when it was
ripped and when the other was laid, and the count ended near zero or below.

    python3 tests/test_435_ripped_pair_keeps_its_size.py
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import run_utils  # noqa: E402
from test_diff_dru_layer_widths import _coupled_pitches  # noqa: E402

FIXTURE = os.path.join(HERE, 'fixtures', 'pose_heads', 'bench.kicad_pcb')
WIDTH, GAP = 0.13, 0.16
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(run_utils.evidence(path))


def main():
    from net_queries import find_differential_pairs
    with tempfile.TemporaryDirectory(prefix='krt435_') as td:
        board, out = os.path.join(td, 'b.kicad_pcb'), os.path.join(td, 'o.kicad_pcb')
        shutil.copy(run_utils.evidence(FIXTURE), board)
        # (a ground, as every board has one: beside a pair room is kept for its vias, and so the six stand in each other's way as they did)
        x1, y1 = parse(board).board_info.board_bounds[2:]
        with open(board, encoding='utf-8') as fh:
            text = fh.read().rstrip()
        with open(board, 'w', encoding='utf-8') as fh:
            fh.write(text[:-1] + f'(footprint "t:G1" (layer "B.Cu") (at {x1 - 1} {y1 - 1}) (property "Reference" "G1" (at 0 -2) (layer "B.SilkS"))\n'
                     ' (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu" "B.Mask") (net "GND")))\n)\n')
        given = parse(board)
        pairs = find_differential_pairs(given, ['*'])
        nets = {n: k for k, p in pairs.items() for n in (p.p_net_name, p.n_net_name)}
        size = {'clearance': 0.12, 'track_width': 0.2, 'via_diameter': 0.5, 'via_drill': 0.3}
        with open(os.path.join(td, 'b.kicad_pro'), 'w', encoding='utf-8') as fh:
            json.dump({'net_settings': {
                'classes': [dict(size, name='Default', diff_pair_width=0.2, diff_pair_gap=0.25),
                            dict(size, name='PAIR', priority=0, diff_pair_width=WIDTH,
                                 diff_pair_gap=GAP)],
                'netclass_patterns': [{'netclass': 'PAIR', 'pattern': n} for n in nets]}}, fh)
        r = subprocess.run([sys.executable, '-X', 'utf8',
                            os.path.join('py_router', 'route_diff.py'), board, out,
                            '--nets', *nets], capture_output=True, text=True, cwd=REPO)
        again = set(re.findall(r'Re-routing ripped diff pair (\S+)', r.stdout))
        assert len(pairs) == 6 and len(again) >= 3 and 'REROUTE RETRY SUCCESS' in r.stdout, (
            f"BROKEN TEST: no pair was ripped and laid again: {sorted(again)}\n"
            f"{(r.stdout + r.stderr)[-900:]}")
        had = {(s.start_x, s.start_y, s.end_x, s.end_y) for s in given.segments}
        got = parse(out)
        laid = {}
        for s in got.segments:
            name = got.nets[s.net_id].name if s.net_id in got.nets else ''
            if name in nets and (s.start_x, s.start_y, s.end_x, s.end_y) not in had:
                laid.setdefault(nets[name], set()).add(round(s.width, 3))
        print(f"{len(again)} of the 6 pairs were ripped and laid again")
        said = json.loads(re.findall(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)[-1])
        ok(said['successful'] == len(said['routed_diff_pairs']) >= 5,
           f"the run counts the pairs it joined: {said['successful']} of 6, "
           f"{said['routed_diff_pairs']}")
        ok(set(laid) == set(pairs) and all(w == {WIDTH} for w in laid.values()),
           f"every track laid for a pair is at its class's {WIDTH} mm: "
           f"{ {k: sorted(v) for k, v in sorted(laid.items())} }")
        pitches = _coupled_pitches(got, WIDTH)
        ok(pitches and sum(abs(p - WIDTH - GAP) <= 0.002 for p in pitches) > len(pitches) / 2,
           f"and its members lie {WIDTH + GAP:g} mm apart ({len(pitches)} stretches)")
    if FAILS:
        print(f'FAIL: {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
