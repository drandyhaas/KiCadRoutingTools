#!/usr/bin/env python3
"""A via in the solder-mask opening of a pad of its OWN net is named (check_drc `via-beside-own-pad`, mask_openings.own_rows).

The pad's solder can reach the via's ring there, and where the opening reaches
the drilled hole, run into it. Nothing is shorted and KiCad says nothing, so
the rows are published accepted and the board stays clean.

The pads are 1 x 1 mm with a mask expansion of 0.2 mm, the vias 0.4 / 0.2 mm:

  1. ring in the opening; hole in it; ring 1 um short of its edge; clear of
     it; the other side of the board; a blind via that does not reach the pad's
     side; another net's (that is `mask-opening`)
  2. a via in the pad, and one in its paste opening (the pad's own, or a
     separate pad of paste alone without a number) are not repeated here; one
     in the paste of the pad next to it is named beside this one
  3. a filled and capped via is `protected-`, by itself or by the board's setup
  4. --baseline: a via it had there is `inherited-`; one a moved part came to
     stand beside is not, nor one on a board that had it filled and capped
  5. the command: exit 0, the line, and the counts in the JSON

    python3 tests/test_vias_beside_their_own_pad.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from check_drc import run_drc                                    # noqa: E402

FAILS = []
VII = '(capping yes) (filling yes)'


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def via(x, y, net='A', spec='', kind='', layers='"F.Cu" "B.Cu"'):
    return f' (via {kind} (at {x} {y}) (size 0.4) (drill 0.2) (layers {layers}) {spec} (net "{net}"))\n'


def pad(num, x, net='A', layers='"F.Cu" "F.Mask"', size='1 1'):
    return f'  (pad "{num}" smd rect (at {x} 0) (size {size}) (layers {layers}) (net "{net}"))\n'


def board(work, name, vias, pads=None, at=10, setup=''):
    """U1 at (AT, 10): pad 1 of net A in its middle, bare of paste, unless PADS says otherwise"""
    path = os.path.join(work, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (general (thickness 1.6)) (paper "A4")\n'
                ' (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (2 "B.Cu" signal) (13 "F.Paste" user) (1 "F.Mask" user)\n'
                '  (3 "B.Mask" user) (25 "Edge.Cuts" user))\n'
                f' (setup (pad_to_mask_clearance 0.2) {setup})\n'
                ' (gr_rect (start 0 0) (end 40 20) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts"))\n'
                f' (footprint "L:P" (layer "F.Cu") (at {at} 10)\n'
                '  (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS"))\n'
                + (pads or pad('1', 0)) + ' )\n' + ''.join(vias) + ')\n')
    return path


def rows(path, **kw):
    """[(accepted class, x of the via, pad, hole in the opening)], and the faults"""
    got = run_drc(path, clearance=0.1, clearance_margin=0.0, check_sizes=False, quiet=True, print_summary=False, **kw)
    return (sorted((r['accepted'], r['via_loc'][0], r['pad_ref'], r['hole_open']) for r in got if r['type'] == 'via-beside-own-pad'),
            [r for r in got if not r.get('accepted')])


def main():
    new, kept, had = 'via-beside-own-pad', 'protected-via-beside-own-pad', 'inherited-via-beside-own-pad'
    with tempfile.TemporaryDirectory() as work:
        # the pad's copper ends at 10.5, its opening at 10.7
        for what, vias, want in (
                ('the ring in the opening', [via(10.85, 10)], [(new, 10.85, 'U1.1', False)]),
                ('the hole in it too', [via(10.75, 10)], [(new, 10.75, 'U1.1', True)]),
                ('the ring 1 um in', [via(10.899, 10)], [(new, 10.899, 'U1.1', False)]),
                ('the ring 1 um clear', [via(10.901, 10)], []),
                ('a blind via from the other side', [via(10.75, 10, kind='blind', layers='"In1.Cu" "B.Cu"')], []),
                ('a via in the pad', [via(10.3, 10)], []),
                ('a via with its middle on the pad\'s edge', [via(10.5, 10)], [])):
            got, bad = rows(board(work, 'one', vias))
            check(f'1. {what}: {len(want)} row(s), and no fault', got == want and not bad, (got, bad))
        got, _bad = rows(board(work, 'back', [via(10.75, 10)], pads=pad('1', 0, layers='"B.Cu" "B.Mask"')))
        check('1. a pad on the back is asked on the back', got == [(new, 10.75, 'U1.1', True)], got)
        got, _bad = rows(board(work, 'other', [via(10.85, 10, net='B')]))
        check('1. another net\'s via is no row of these', got == [], got)

        paste = '"F.Cu" "F.Mask" "F.Paste"'
        for what, pads, want in (
                ('its own paste', pad('1', 0, layers=paste), []),
                ('paste of a pad without a number', pad('1', 0) + '  (pad "" smd rect (at 0 0) (size 1 1) (layers "F.Paste"))\n', []),
                ('the paste of the pad beside it', pad('1', 0) + pad('2', 1.3, layers=paste), [(new, 10.65, 'U1.1', True)])):
            got, _bad = rows(board(work, 'paste', [via(10.65, 10)], pads=pads))
            check(f'2. a via in {what}: {len(want)} row(s)', got == want, got)

        for what, spec, setup in (('its own', VII, ''), ("the board's setup", '', VII)):
            got, bad = rows(board(work, 'vii', [via(10.75, 10, spec=spec)], setup=setup))
            check(f'3. filled and capped by {what}: protected', got == [(kept, 10.75, 'U1.1', True)] and not bad, (got, bad))

        now = board(work, 'now', [via(10.75, 10)])
        for what, base, want in (
                ('had it there', board(work, 'b1', [via(10.75, 10)]), had),
                ('had the part elsewhere', board(work, 'b2', [via(10.75, 10)], at=20), new),
                ('had no via', board(work, 'b3', []), new),
                ('had it filled and capped', board(work, 'b4', [via(10.75, 10, spec=VII)]), new)):
            got, _bad = rows(now, baseline=base)
            check(f'4. the baseline {what}: {want}', got == [(want, 10.75, 'U1.1', True)], got)

        out = os.path.join(work, 'out.json')
        some = board(work, 'some', [via(10.75, 10), via(9.15, 10), via(10, 10.75, spec=VII)])
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), some, '--clearance', '0.1', '--json', out],
                           capture_output=True, text=True, encoding='utf-8')
        with open(out, encoding='utf-8') as f:
            d = json.load(f)
        check('5. exit 0 and the line', r.returncode == 0 and '2 (1 with the hole itself in the opening), 1 filled+capped' in r.stdout,
              (r.returncode, r.stdout[-600:]))
        check('5. the counts in the JSON', d['vias_beside_own_pad'] == dict(new=2, hole_open=1, protected=1, inherited=0)
              and 'via-beside-own-pad' not in d['by_type'], (d['vias_beside_own_pad'], d['by_type']))
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
