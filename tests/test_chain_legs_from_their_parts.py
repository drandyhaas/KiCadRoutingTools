#!/usr/bin/env python3
"""The legs of a pair of several terminals: from where each sets out, and at what price (diff_pair_multipoint._route_chain_attempt).

  python3 -X utf8 tests/test_chain_legs_from_their_parts.py

A pair runs from a chip through a protection part to a plug. The protection part stands 3 mm beside the plug, and the signal has to go through it: laid from the
chip to both, the part hangs on a stub as long as the way, and the surge passes it by.

1. THE SECOND LEG SETS OUT FROM THE PART THE FIRST CAME TO. Where a part's escape ends was found by following its copper to the far end, and the leg that has come
   to it is copper too: its far end is the chip, and from there the second leg was laid, beside the first. It happened where the first leg ends on the middle of
   the pads, as the single ends of a hybrid do. A fan-out stub that stood there before is still followed to its end.
2. A LEG AT ANY PRICE IS NONE: one that asks for more track than two single lines straight from pad to pad would, a mm side by side counting once, is asked for by the
   other orders of the chain first. Where none does better it is laid all the same, unless it asks for more than a change of layer costs, a via a line, on top.
3. A LEG WITHOUT A WAY DOES NOT TAKE THE CHAIN WITH IT where it is shorter than what can be laid: it is left to the next route step, as one too short to couple is.
   Where the long leg has none, the whole pair is left.
"""
import contextlib
import io
import json
import math
import os
import re
import runpy
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
import diff_pair_multipoint as M  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

NETS = ['', 'LINE_P', 'LINE_N']
CHIP, PART, PLUG = 4, 30, 33.4          # (x of the three)
FAILS = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail != '' and not cond else ''))
    if not cond:
        FAILS.append(name)


def board(path, stub=0.0):
    """each part two pads of the pair, P above N, the plug's on the other side of the board; STUB: mm of track that stand on the chip's pads already, towards the
    others"""
    out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")',
           ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0))']
    out += [f' (net {i} "{n}")' for i, n in enumerate(NETS)]
    for ref, x, side in (('U1', CHIP, 'F'), ('D1', PART, 'F'), ('J1', PLUG, 'B')):
        pads = ''.join(f'  (pad "{i}" smd rect (at 0 {y}) (size 0.5 0.4) (layers "{side}.Cu" "{side}.Mask") (net {i} "{NETS[i]}"))\n' for i, y in ((1, -0.4), (2, 0.4)))
        out.append(f' (footprint "synth:{ref}" (layer "{side}.Cu") (uuid "{ref}") (at {x} 10)\n  (property "Reference" "{ref}" (at 0 -2) (layer "{side}.Mask"))\n{pads})')
    if stub:
        out += [f' (segment (start {CHIP} {10 + y}) (end {CHIP + stub} {10 + y}) (width 0.15) (layer "F.Cu") (net {i}) (uuid "s{i}"))' for i, y in ((1, -0.4), (2, 0.4))]
    out.append(' (gr_rect (start 0 0) (end 40 20) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e")))')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(out) + '\n')
    return path


def laid(td, tag, hybrid=lambda leg, way: way, stub=0.0, last_coupled=False):
    """The step in this process, no leg with a coupled route of its own, the one to the plug excepted where LAST_COUPLED, so that each is a hybrid as HYBRID(the
    leg, its way) gives it -> (its report of the pair, {net: its tracks}, its log, [x from where the leg to the plug was asked for])"""
    real, froms = (M.route_diff_pair_with_obstacles, M._route_direct_coupled_middle), []

    def asked(endpoints):
        if abs(endpoints[1][5] - PLUG) < 1:
            froms.append(round(endpoints[0][5], 2))

    def search(*a, endpoints=None, **k):
        asked(endpoints)
        return real[0](*a, endpoints=endpoints, **k) if last_coupled and abs(endpoints[1][5] - PLUG) < 1 else {'failed': True, 'iterations': 1}

    def middle(pcb, pair, config, obstacles, layers, **k):
        # (the parts the leg joins, by its pads)
        leg = tuple(p.component_ref for p in k['terminal_pads'][pair.p_net_id])
        asked(k['endpoints'])
        return hybrid(leg, real[1](pcb, pair, config, obstacles, layers, **k))
    M.route_diff_pair_with_obstacles, M._route_direct_coupled_middle = search, middle
    out, was, said = os.path.join(td, f'{tag}_o.kicad_pcb'), sys.argv, io.StringIO()
    sys.argv = [os.path.join(REPO, 'py_router', 'route_diff.py'), board(os.path.join(td, f'{tag}_i.kicad_pcb'), stub), out, '--nets', *NETS[1:], '--ordering', 'original',
                '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.15', '--diff-pair-gap', '0.15', '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3', '--no-gnd-vias']
    try:
        with contextlib.redirect_stdout(said), contextlib.suppress(SystemExit):
            runpy.run_path(sys.argv[0], run_name='__main__')
    finally:
        sys.argv = was
        M.route_diff_pair_with_obstacles, M._route_direct_coupled_middle = real
    log = said.getvalue()
    rows = re.findall(r'^JSON_SUMMARY: (\{.*\})', log, re.M)
    if not rows:
        raise SystemExit('BROKEN TEST: route_diff said no summary:\n' + log[-1500:])
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(out if os.path.exists(out) else os.path.join(td, f'{tag}_i.kicad_pcb'))
    ids = {n.name: i for i, n in pcb.nets.items()}
    return json.loads(rows[-1])['pair_reports'][0], {n: [s for s in pcb.segments if s.net_id == ids[n]] for n in NETS[1:]}, log, froms


mm = lambda its, a=0.0, b=99.0: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in its if min(s.start_x, s.end_x) >= a - 0.3 and max(s.start_x, s.end_x) <= b + 0.3)      # noqa: E731


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. from where the second leg sets out')
        for stub, coupled in ((0.0, True), (0.0, False), (2.0, False)):
            said, copper, log, froms = laid(td, f'stub{stub:g}{coupled}', stub=stub, last_coupled=coupled)
            check('the pair is laid whole, ' + ('the first leg as a hybrid' if coupled else 'both legs as hybrids') + (', from the ends of the stubs on the chip' if stub else ''),
                  said['incomplete_members'] == [] and log.count('via hybrid') == 2 - coupled, (said['outcome'], said['incomplete_members'], log.count('via hybrid')))
            # Mutation: the leg laid just before followed as if it were the part's stub -- the last leg asked for from the chip, at 4 mm.
            check('...the last leg from the part beside the plug', set(froms) == {PART}, froms)
            check('...3 mm of it', all(mm([s for s in its if s.layer == 'B.Cu']) < PLUG - PART + 2 for its in copper.values()),
                  {n: round(mm([s for s in its if s.layer == 'B.Cu']), 1) for n, its in copper.items()})
            check('...so that either line runs its way once', all(PLUG - CHIP - 0.6 < mm(its) < PLUG - CHIP + 3 for its in copper.values()), {n: round(mm(its), 1) for n, its in copper.items()})
        print('2. a leg at any price')

        def dear(more, both=True):
            """the leg between the part and the plug with MORE mm on one line, out and back; BOTH: whichever of the two it sets out from, else from the part alone"""
            def way_of(leg, way):
                if way and (set(leg) == {'D1', 'J1'} if both else leg == ('D1', 'J1')):
                    out, back = ((PART, PART - more / 2), (PART - more / 2, PART))
                    return dict(way, new_segments=way['new_segments'] + [Segment(start_x=x, start_y=9.6, end_x=u, end_y=9.6, width=0.15, layer='F.Cu', net_id=1) for x, u in (out, back)])
                return way
            return way_of

        said, copper, log, _froms = laid(td, 'dear1', dear(12, both=False))
        # Mutation: the first order that has a way at all taken -- 12 mm more on LINE_P.
        check('one order asks for 12 mm more, the other for its due: that one is laid', said['incomplete_members'] == [] and 'as a hybrid asks for' in log
              and all(PLUG - CHIP - 0.6 < mm(its) < PLUG - CHIP + 3 for its in copper.values()), {n: round(mm(its), 1) for n, its in copper.items()})
        said, copper, log, _froms = laid(td, 'dear2', dear(12))
        # Mutation: refused for good at that limit -- the plug's pads left open.
        check('every order asks for 12 mm more: the leg is laid all the same, and said', said['incomplete_members'] == [] and 'is laid all the same' in log, (said['incomplete_members'], said['outcome']))
        said, copper, log, _froms = laid(td, 'dear3', dear(20))
        check('for 20 mm more: it is not', 'as a hybrid asks for' in log and not any(s.layer == 'B.Cu' for s in copper['LINE_P']), [s.layer for s in copper['LINE_P']])
        check('...and the leg before it stays', all(PART - CHIP - 0.6 < mm(its, CHIP, PART) < PART - CHIP + 2 for its in copper.values()), {n: round(mm(its), 1) for n, its in copper.items()})
        print('3. a leg without a way')
        said, copper, log, _froms = laid(td, 'short', lambda leg, way: None if set(leg) == {'D1', 'J1'} else way)
        check('a short one is left, the long one laid', said['outcome'] == 'partial' and 'left to single lines' in log
              and all(PART - CHIP - 0.6 < mm(its) < PART - CHIP + 2 for its in copper.values()), (said['outcome'], {n: round(mm(its), 1) for n, its in copper.items()}))
        said, copper, log, _froms = laid(td, 'long', lambda leg, way: way if set(leg) == {'D1', 'J1'} else None)
        check('without the long one no leg is laid as a pair', said['outcome'] == 'deferred' and 'via hybrid' not in log.split('deferring the whole pair')[-1], said['outcome'])
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
