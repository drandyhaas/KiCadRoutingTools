#!/usr/bin/env python3
"""A pair whose net class states a width and a gap of its own is laid at them (list_nets.own_pair_size, route_diff, diff_pair_loop.at_class_sizes).

  python3 tests/test_pair_own_class.py

A class of its own is a statement, for a pair mostly the sizes of its impedance; the Default class is a wish. So the width and the gap of a call of the pair
step stand for the Default class, as its --clearance does:

1. which class states sizes: not the Default, none with the Default's or with the 0.2 / 0.25 mm that KiCad fills in, none that leaves one of the two unset;
2. in one call at 0.13 / 0.13 a pair of such a class has the class's sizes, along its whole way and at its pads; the others have the call's;
3. where the class's sizes do not fit the pair is laid at the call's, coupled all the way. So is one whose parts stand too near for its own sizes and not for the
   call's: how long a pair has to be grows with them. A way round is taken for its own sizes as far as they are worth one, a change of layer;
4. none loses its partner to the width of another: all are laid at the call's sizes first, and those ways are the net below. Of two pairs through one gap both get
   their own sizes where it holds two wide ones, one where it holds a wide and a narrow one, none where it holds two narrow ones, and both stay coupled;
5. --impedance solves the widths of the whole call: then the class's sizes do not count.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from list_nets import classes_that_ask_more, own_pair_size  # noqa: E402
from run_utils import evidence, tool  # noqa: E402

FAILED, RUN = [], [0]


def check(what, ok, got=''):
    RUN[0] += 1
    print(f"  {'ok  ' if ok else 'FAIL'} {what}" + ('' if ok or got == '' else f'\n         {got}'))
    if not ok:
        FAILED.append(what)


def text(pairs, apart=1.0, wall=None, mm=30, pitch=5.0, end=29.5):
    """A board of 40 x 30 mm: PAIRS [name], each from two pads of J1 to two of J2, `mm` on, `apart` from pad to pad, PITCH from pair to pair. WALL: how wide the
    gap is that a bar across the way of the pairs leaves on the front, half way; on the back it leaves none. END: down to where the bar goes, there is a way round
    it above the lower edge"""
    nets = {f'{n}_{s}': 2 * i + k + 1 for i, n in enumerate(pairs) for k, s in enumerate('PN')}
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "")\n']
    out += [f' (net {i} "{n}")\n' for n, i in nets.items()] + [f' (net {len(nets) + 1} "WALL")\n']
    for k, ref in enumerate(('J1', 'J2')):
        pads = ''.join(f'  (pad "{i}" smd rect (at 0 {(i - 1) // 2 * pitch + (i - 1) % 2 * apart}) (size 1 0.3) (layers "F.Cu") (net {i} "{n}"))\n' for n, i in nets.items())
        out.append(f' (footprint "t:{ref}" (layer "F.Cu") (at {5 + mm * k} 8) (property "Reference" "{ref}")\n{pads} )\n')
    if wall:
        mid = 8 + (apart + (len(pairs) - 1) * pitch) / 2
        for layer, bars in (('F.Cu', ((0.5, mid - wall / 2 - 0.1), (mid + wall / 2 + 0.1, end))), ('B.Cu', ((0.5, end),))):
            for y0, y1 in bars:
                out.append(f' (segment (start 20 {y0}) (end 20 {y1}) (width 0.2) (layer "{layer}") (net {len(nets) + 1}) (uuid "{len(out):08x}-0000-4000-8000-000000000000"))\n')
    return ''.join(out) + ' (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1)) (layer "Edge.Cuts"))\n)\n'


DEFAULT = {'name': 'Default', 'clearance': 0.1, 'track_width': 0.15, 'diff_pair_width': 0.15, 'diff_pair_gap': 0.15, 'via_diameter': 0.45, 'via_drill': 0.2}
CLASSES = [DEFAULT, dict(DEFAULT, name='90ohm', track_width=0.25, diff_pair_width=0.3, diff_pair_gap=0.2), dict(DEFAULT, name='stock', diff_pair_width=0.2, diff_pair_gap=0.25)]


def staged(d, pairs, **board):
    """the board of `text` and its project, in the folder D"""
    src = os.path.join(d, 'b.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(text(pairs, **board))
    with open(src[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': CLASSES, 'netclass_patterns': [{'netclass': '90ohm', 'pattern': 'HS*'}, {'netclass': 'stock', 'pattern': 'ST*'}]}}, f)
    return src


def routed(pairs, *more, **board):
    """({pair: [(mm, width, layer)] of its tracks}, {pair: the gap where its lines run side by side}, the summary, the log)"""
    with tempfile.TemporaryDirectory() as d:
        src, out = staged(d, pairs, **board), os.path.join(d, 'o.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route_diff.py'), src, out, '--nets', *[f'{n}_*' for n in pairs], '--track-width', '0.13', '--diff-pair-gap', '0.13',
                            '--clearance-ceiling', '0.1', '--no-gnd-vias', *more], capture_output=True, text=True, encoding='utf-8', cwd=ROOT)
        if r.returncode:
            raise AssertionError(f'BROKEN TEST: route_diff.py exited {r.returncode}:\n{(r.stdout + r.stderr)[-1500:]}')
        pcb = parse_kicad_pcb(evidence(out, 'routed board'))
        summary = json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)[-1])
    ids, tracks, gaps = {n.name: i for i, n in pcb.nets.items()}, {}, {}
    for n in pairs:
        p, q = ([s for s in pcb.segments if s.net_id == ids[f'{n}_{x}']] for x in 'PN')
        tracks[n] = [(round(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y), 3), round(s.width, 3), s.layer) for s in p + q]
        level = [(abs(a.start_y - b.start_y) - a.width / 2 - b.width / 2) for a in p for b in q
                 if a.layer == b.layer and a.start_y == a.end_y and b.start_y == b.end_y and abs(a.end_x - a.start_x) > 5 and abs(b.end_x - b.start_x) > 5]
        gaps[n] = round(min(level), 3) if level else None
    return tracks, gaps, summary, r.stdout


print('1. which class states sizes')
classes = {c['name']: c for c in [*CLASSES, dict(DEFAULT, name='as Default'), dict(DEFAULT, name='no gap', diff_pair_width=0.3, diff_pair_gap=None), dict(DEFAULT, name='zero', diff_pair_width=0, diff_pair_gap=0.3)]}
check('one with a width and a gap of its own', own_pair_size('90ohm', classes) == (0.3, 0.2), own_pair_size('90ohm', classes))
check("not the Default, KiCad's own numbers, the Default's again, one that leaves one unset, none at all",
      [own_pair_size(n, classes) for n in ('Default', 'stock', 'as Default', 'no gap', 'zero', 'gone')] == [None] * 6)

with tempfile.TemporaryDirectory() as folder:
    of = classes_that_ask_more(staged(folder, ['HS', 'ST', 'PL']), dict(enumerate(('HS_P', 'HS_N', 'ST_P', 'PL_P'))), 'diff_pair')
check('the function that says which classes count has it, with its nets', of == {'90ohm': {'diff_pair': (0.3, 0.2), 'nets': ['HS_N', 'HS_P']}}, of)

print('2. in one call at 0.13 / 0.13')
tracks, gaps, summary, log = routed(['HS', 'ST', 'PL'])
wide = lambda n: {w for _mm, w, _l in tracks[n]}                               # noqa: E731
check('the pair of the class has its width all along, and its gap', wide('HS') == {0.3} and gaps['HS'] == 0.2, (wide('HS'), gaps))
check("the pair of a class with KiCad's numbers and the one of the Default class have the call's", wide('ST') == wide('PL') == {0.13} and gaps['ST'] == gaps['PL'] == 0.13, (wide('ST'), wide('PL'), gaps))
check('all coupled', {r['outcome'] for r in summary['pair_reports']} == {'coupled'}, summary['pair_reports'])
narrower = lambda summary: {r['net_name']: r for r in (summary.get('design_rules') or {}).get('narrowed') or () if r['kind'] == 'track_width'}      # noqa: E731
check('nothing is said to be narrower than asked', not narrower(summary), narrower(summary))

print('3. where they do not fit')
tracks, gaps, summary, log = routed(['HS'], wall=0.7)           # (two lines of 0.3 with 0.2 between and 0.1 beside want 1.0 mm, two of 0.13 with 0.13 want 0.59)
check("coupled at the call's sizes, all along", summary['pair_reports'][0]['outcome'] == 'coupled' and wide('HS') == {0.13} and gaps['HS'] == 0.13, (summary['pair_reports'][0]['outcome'], wide('HS'), gaps))
for end, want, says in ((12, 0.3, 'a way round of a few mm is taken at its own sizes'), (24, 0.13, "a way round that costs more than a change of layer is not: the call's, through the gap")):
    tracks, gaps, summary, log = routed(['HS'], wall=0.7, end=end)
    check(says, summary['pair_reports'][0]['outcome'] == 'coupled' and wide('HS') == {want}, (summary['pair_reports'][0]['outcome'], wide('HS'), round(sum(mm for mm, _w, _l in tracks['HS']), 1)))
tracks, gaps, summary, log = routed(['HS'], mm=4.2, apart=0.5)   # (five times four of its spreads: 5 mm at the class's sizes, 3 at the call's)
check('a pair of 4.2 mm is coupled', summary['pair_reports'][0]['outcome'] == 'coupled', (summary['pair_reports'][0]['outcome'], summary['pair_reports'][0].get('failure_reason')))

print('4. two pairs through one gap')
# (a wide one takes 0.8 mm of it, a narrow one 0.39, and 0.1 stays free on every side)
for gap, want in ((3.0, [0.3, 0.3]), (1.7, [0.13, 0.3]), (1.15, [0.13, 0.13])):
    tracks, gaps, summary, log = routed(['HS1', 'HS2'], wall=gap, apart=0.5, pitch=1.2)
    got = sorted(max(wide(n)) if len(wide(n)) == 1 else -1 for n in ('HS1', 'HS2'))
    check(f'a gap of {gap} mm: ' + ('both at their own sizes' if want[0] == 0.3 else "one at its own, the other at the call's" if want[1] == 0.3 else "both at the call's") + ', both coupled',
          got == want and {r['outcome'] for r in summary['pair_reports']} == {'coupled'}, (got, {n: wide(n) for n in tracks}, [r['outcome'] for r in summary['pair_reports']], re.findall('The pairs once more.*', log)))

print('5. --impedance')
tracks, gaps, summary, log = routed(['HS'], '--impedance', '90')
check("the call's widths, solved", 0.3 not in wide('HS'), wide('HS'))

print(f'{RUN[0] - len(FAILED)}/{RUN[0]} checks passed')
sys.exit(1 if FAILED else 0)
