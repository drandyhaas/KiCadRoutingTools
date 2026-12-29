#!/usr/bin/env python3
"""Two pads with no net, in two different parts, are graded as KiCad grades them (#2327).

  python3 tests/test_check_drc_no_net_pairs.py

The pad-to-pad pass skipped a pair of one net, as two pads of a net may touch, and net 0 counted as one net. For KiCad net 0
is no net: two such pads too close are a clearance error. On the 404 corpus boards this finds 32 pairs on 3 boards
(openmux_potentio 24, urchin 4, urchin_kb 4), every one of them in kicad-cli's list and none extra.

Those pairs are copper the board came with. With --baseline, a pad-pad row whose two parts stand exactly as they do on the
baseline board is accepted (`inherited-pad-pad`), as the other rows a board came with are; a pair that a moved part has
brought nearer stays a violation, and so does every pair without --baseline.

The board: A1.1 and B1.1, two no-net SMD pads 0.05 mm apart; H1 and H2, two unplated holes with copper rings, 0.10 mm apart;
C1.1 and D1.1, two pads of net S1 that touch. kicad-cli 10.0.8 reports the first two pairs (clearance, actual 0.05 mm and
0.10 mm) and not the third.

1. Without --baseline: two pad-pad rows (A1-B1, H1-H2), not the S1 pair.
2. With the board itself as --baseline: no pad-pad violation, the two rows accepted `inherited-pad-pad`.
3. With a baseline where B1 stood 3 mm away: A1-B1 stays a violation (B1 was moved), H1-H2 is accepted.
4. A no-net pad beside a pad of a net (E1.1, F1.1): a violation as before, accepted with the board as --baseline.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


HEAD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "S1")
'''
TAIL = '(gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))\n'


def fp(ref, x, y, pad):
    return (f'(footprint "t:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 -3) (layer "F.SilkS"))\n '
            + pad + ')\n')


def smd(net=''):
    return f'(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask"){net})'


RING = '(pad "" np_thru_hole circle (at 0 0) (size 1.2 1.2) (drill 0.6) (layers "*.Cu" "*.Mask"))'
S1 = ' (net 1 "S1")'


def board(b1_x=11.05):
    return (HEAD
            + fp('A1', 10, 10, smd()) + fp('B1', b1_x, 10, smd())
            + fp('H1', 10, 20, RING) + fp('H2', 11.3, 20, RING)
            + fp('C1', 20, 10, smd(S1)) + fp('D1', 21, 10, smd(S1))
            + fp('E1', 20, 20, smd()) + fp('F1', 21.05, 20, smd(S1))
            + TAIL)


def drc(tmp, name, text, baseline=None):
    p = os.path.join(tmp, name + '.kicad_pcb')
    with open(p, 'w') as f:
        f.write(text)
    with open(p[:-10] + '.kicad_pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2}]}}, f)
    out = p[:-10] + '.json'
    cmd = [sys.executable, '-X', 'utf8', tool('check_drc.py'), p, '--clearance-margin', '0', '--quiet', '--json', out]
    if baseline:
        cmd += ['--baseline', baseline]
    subprocess.run(cmd, capture_output=True, text=True)
    with open(out) as f:
        items = json.load(f).get('items', [])

    def pair(v):
        return '-'.join(sorted(r.split('.')[0] for r in (v['pad_ref'], v['pad_ref2'])))
    rows = [v for v in items if v['type'] == 'pad-pad' and not v.get('own_footprint')]
    return (sorted(pair(v) for v in rows if not v.get('accepted')),
            sorted(pair(v) for v in rows if v.get('accepted') == 'inherited-pad-pad'), p)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        bad, acc, given = drc(tmp, 'given', board())
        check('without --baseline: A1-B1 and H1-H2 (no net) and E1-F1 are violations, the S1 pair is not',
              bad == ['A1-B1', 'E1-F1', 'H1-H2'] and acc == [], f'violations {bad}, accepted {acc}')

        bad, acc, _ = drc(tmp, 'self', board(), baseline=given)
        check('with the board itself as --baseline: no pad-pad violation',
              bad == [], f'violations {bad}')
        check('... and the three pairs accepted as inherited-pad-pad',
              acc == ['A1-B1', 'E1-F1', 'H1-H2'], f'accepted {acc}')

        _, _, before = drc(tmp, 'before', board(b1_x=14.05))
        bad, acc, _ = drc(tmp, 'moved', board(), baseline=before)
        check('B1 moved next to A1 since the baseline: A1-B1 stays a violation',
              bad == ['A1-B1'], f'violations {bad}')
        check('... and the pairs whose parts stayed put are accepted',
              acc == ['E1-F1', 'H1-H2'], f'accepted {acc}')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks pass')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
