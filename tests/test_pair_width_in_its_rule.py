#!/usr/bin/env python3
"""A differential pair is laid at a width the board's track_width rules allow it, and keeps its gap.

  python3 tests/test_pair_width_in_its_rule.py

With no --track-width a pair took its net class's pair width, and no rule was asked: under a (max ...) the coupled run was drawn wider
than the rule allows, and under a (min ...) the pair was laid narrower and widened after, out of its gap. Two pairs, USB and ETH, 0.2 mm
wide and 0.15 mm apart by their class; the rule binds USB alone.

1. route_diff.py draws USB at the rule's width, legs and all, its gap as it was, and check_drc finds no track outside the rule: a maximum
   and a minimum, for the net and for the pair, the width left to the class or given. ETH is as it was. CONTROL: with no rule USB is too;
2. a pair laid again at the sizes its wider class states goes no further than a maximum its rule sets for the pair;
3. the run says so.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'tests')]
from run_utils import check, evidence                                   # noqa: E402
from synth import RoutingBoard                                          # noqa: E402
from kicad_parser import parse_kicad_pcb                                # noqa: E402

GAP, fails = 0.15, []
NET, PAIR = "A.NetName == 'USB_*'", "A.inDiffPair('USB')"


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def routed(td, name, window, condition, *options, wide=None):
    """({pair: (its widths, its gap)}, the tracks outside a rule, what the run says). `wide`: the pair width of USB's own class"""
    b = RoutingBoard(w=40, h=30)
    for base, y in (('USB', 10), ('ETH', 20)):
        for s, d in (('P', -0.5), ('N', 0.5)):
            for ref, x in (('J', 5), ('K', 30)):
                b.pad(ref + base + s, x, y + d, f'{base}_{s}', sx=0.6, sy=0.4)
    src, out = (os.path.join(td, name + end) for end in ('.kicad_pcb', '_out.kicad_pcb'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    for path in (src, out) if window else ():
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write(f'(version 1)\\n(rule "w" (constraint track_width {window}) (condition "{condition}"))\\n')
    sizes = {'clearance': 0.1, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'diff_pair_width': 0.2, 'diff_pair_gap': GAP}
    nets = {'classes': [{'name': 'Default', **sizes}]}
    if wide:
        nets['classes'].append({'name': 'Wide', **sizes, 'diff_pair_width': wide})
        nets['netclass_patterns'] = [{'netclass': 'Wide', 'pattern': 'USB_*'}]
    with open(src[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1}}}, 'net_settings': nets}, f)
    said = check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), src, out, '--nets', 'USB_*', 'ETH_*', *options], accept=True).stdout
    with contextlib.redirect_stdout(io.StringIO()):
        import check_drc
        p = parse_kicad_pcb(evidence(out))
        bad = [v for v in check_drc.run_drc(out, clearance=0.1, clearance_margin=0.0, quiet=True) if v['type'] in ('track-width', 'segment-segment')]
    got = {}
    for base in ('USB', 'ETH'):
        own = [s for s in p.segments if p.nets[s.net_id].name.startswith(base)]
        run = {p.nets[s.net_id].name: s for s in own if abs(s.end_x - s.start_x) > 10 and abs(s.end_y - s.start_y) < 1e-6}
        gap = (round(abs(run[base + '_P'].start_y - run[base + '_N'].start_y) - (run[base + '_P'].width + run[base + '_N'].width) / 2, 3)
               if len(run) == 2 else None)
        got[base] = sorted({round(s.width, 3) for s in own}), gap
    return got, bad, [line.strip() for line in said.splitlines() if 'track_width rules' in line]


def main():
    given = ('--track-width', '0.2', '--diff-pair-gap', str(GAP))
    with tempfile.TemporaryDirectory(prefix='pairwidth_') as td:
        got, bad, said = routed(td, 'none', '', '')
        ok(got == {'USB': ([0.2], GAP), 'ETH': ([0.2], GAP)} and not bad and not said, f'1. CONTROL: no rule: both at 0.2 -- {got}, {bad}, {said}')
        got, bad, _said = routed(td, 'fine', '(max 0.12mm)', PAIR)
        ok(got['USB'] == ([0.12], GAP) and not bad, f'1. a maximum below the 0.127 mm a fab asks of two layers at no extra charge: 0.12 -- {got}, {bad}')
        for window, width in (('(max 0.15mm)', 0.15), ('(min 0.3mm)', 0.3)):
            for what, condition, options in (('the net', NET, ()), ('the pair', PAIR, ()), ('the pair, the width given', PAIR, given)):
                got, bad, said = routed(td, 'rule', window, condition, *options)
                ok(got == {'USB': ([width], GAP), 'ETH': ([0.2], GAP)} and not bad, f'1. a rule of {window} for {what}: {width}, and the gap is {GAP} -- {got}, {bad}')
                if not options:
                    ok(len(said) == 1 and said[0].startswith('USB: track width 0.2 mm') and f'to {width} mm' in said[0], f'3. ...and the run says so -- {said}')
        got, bad, _said = routed(td, 'wide', '(max 0.3mm)', PAIR, *given, wide=0.4)
        ok(got['USB'] == ([0.3], GAP) and not bad, f'2. a class of 0.4 under a maximum of 0.3 for the pair: 0.3 -- {got}, {bad}')
        got, bad, _said = routed(td, 'finewide', '(max 0.12mm)', PAIR, wide=0.4)
        ok(got['USB'] == ([0.12], GAP) and not bad, f'2. ...and under one of 0.12: 0.12 -- {got}, {bad}')
        got, bad, _said = routed(td, 'free', '', '', *given, wide=0.4)
        ok(0.4 in got['USB'][0] and not bad, f'2. CONTROL: with no rule it is laid at 0.4 -- {got}, {bad}')
    print(f'{len(fails)} FAILED' if fails else 'PASSED')
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
