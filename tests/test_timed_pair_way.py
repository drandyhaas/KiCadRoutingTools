#!/usr/bin/env python3
"""A pair that other nets are timed to, a memory's strobe or clock, is not led a long way round to save its vias: each of the
others is drawn out to it afterwards (diff_pair_routing.route_diff_pair_with_obstacles, match_lengths.timed_pairs). And one that
is shorter than its group can be is drawn out at once, while the ground beside it is free (match_lengths.leads_first).

  python3 tests/test_timed_pair_way.py

The board, two layers, drawn here: a controller and a memory 16 mm apart, a byte with its strobe and a few commands between
them, and a wall of copper across the front with the only way round it 24 mm longer. Under it the back is free.

1. which pairs have others timed to them, how many, and how long the longest straight way in the group is
2. the pair step leads the strobe under the wall, with vias, and says why
3. the same pair in the same place by a name that times nothing to it goes round, as it always has, and is asked for once
4. of two ways the one is taken that comes to less with the others: a second no shorter, or one of too many vias, is not
5. a way no longer than the longest straight one is not asked for again, nor is a pair without others: it is routed under the
   very settings of the run
6. a second ask that finds none leaves the first
7. without the wall, and one net of the byte ending at the other end of the memory: the strobe is drawn out to the straight way
   of that net, by meanders of both its lines, and nothing comes too near to anything
8. not so the pair by a name that times nothing to it, nor where the run is told which nets to match, nor one that is longer already"""
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

RUN_ALL_FAST_OK = True

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import diff_pair_routing as DR                                       # noqa: E402
import match_lengths as ML                                           # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb               # noqa: E402
from routing_config import GridRouteConfig                           # noqa: E402

FAIL = []


def ok(what, good, got=''):
    print(f"  {'PASS' if good else 'FAIL'}: {what}" + ('' if good else f'  -- got {got}'))
    if not good:
        FAIL.append(what)


BYTE = ['DQ0', 'DQ1', 'DQ2', 'DQ3', 'DQS_P', 'DQS_N', 'DQ4', 'DQ5', 'DQ6', 'DQ7', 'DM']
REST = ['A0', 'A1', 'A2', 'CAS', 'RAS', 'WE']
WALL = (1.0, 26.0)                  # from here to there across the front, 20 x 40 mm


def board(path, prefix='DDR_', name=lambda n: n, wall=True, parts=(('U1', 8.0, BYTE + REST), ('U2', 24.0, BYTE + REST)), begun=()):
    """BEGUN: nets with a short track at their pad on U1, so that no pair pays for crossing the line they are still to take (obstacle_costs.links_to_come)"""
    nets = ['', 'WALL', *(prefix + name(n) for n in BYTE + REST)]
    out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")', ' (general (thickness 1.6)) (paper "A4")',
           ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user)\n )', ' (setup (pad_to_mask_clearance 0))']
    out += [f' (net {i} "{n}")' for i, n in enumerate(nets)]
    for ref, x, order in parts:
        pads = [f'  (pad "{i}" smd rect (at 0 {(i - 1) * 0.8:.1f}) (size 0.5 0.4) (layers "F.Cu" "F.Mask") (net {nets.index(prefix + name(n))} "{prefix + name(n)}"))'
                for i, n in enumerate(order, 1)]
        out.append(f' (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} 6)\n  (property "Reference" "{ref}" (at 0 -1) (layer "F.Mask"))\n' + '\n'.join(pads) + ')')
    y0, y1 = WALL
    if wall:
        out.append(f' (footprint "synth:W" (layer "F.Cu") (uuid "W1") (at 16 {(y0 + y1) / 2})\n  (property "Reference" "W1" (at 0 0) (layer "F.Mask"))\n'
                   f'  (pad "1" smd rect (at 0 0) (size 0.6 {y1 - y0}) (layers "F.Cu" "F.Mask") (net 1 "WALL")))')
    for n in begun:
        y = 6 + (BYTE + REST).index(n) * 0.8
        out.append(f' (segment (start 8 {y:.1f}) (end 7.4 {y:.1f}) (width 0.2) (layer "F.Cu") (net {nets.index(prefix + name(n))}) (uuid "{n}"))')
    out.append(' (gr_rect (start 0 0) (end 32 40) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e")))')
    open(path, 'w', encoding='utf-8').write('\n'.join(out) + '\n')
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def laid(td, file, pair, args=(), **kw):
    """(mm of the longer line, the vias of both, what the step said, its word on the pair)"""
    src, dst = board(os.path.join(td, file + '.kicad_pcb'), **kw), os.path.join(td, file + '_out.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), src, dst, '--nets', *pair, '--track-width', '0.2',
                        '--diff-pair-gap', '0.2', '--clearance', '0.2', '--via-size', '0.5', '--via-drill', '0.3', '--no-gnd-vias', *args],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    if not os.path.exists(dst):
        return 0.0, -1, r.stdout + r.stderr, None
    pcb = read(dst)
    own = [i for i, n in pcb.nets.items() if n.name in pair]
    mm = max(sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in pcb.segments if s.net_id == i) for i in own)
    word = json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)[-1])['pair_reports'][0]
    return mm, sum(v.net_id in own for v in pcb.vias), r.stdout, word


with tempfile.TemporaryDirectory() as td:
    print('1. the pairs that others are timed to')
    path = board(os.path.join(td, 'one.kicad_pcb'))
    pcb = read(path)
    got = {pcb.nets[n].name: v for n, v in ML.timed_pairs(pcb, path).items()}
    ok('the strobe, with the nine others of its byte, 16 mm straight', got == {'DDR_DQS_P': (9, 16.0), 'DDR_DQS_N': (9, 16.0)}, got)
    other = board(os.path.join(td, 'two.kicad_pcb'), prefix='X_', name=lambda n: n.replace('DQS', 'LINK').replace('DQ', 'S'))
    ok('none on a board without a memory', ML.timed_pairs(read(other), other) == {})

    print('2. the strobe')
    mm, vias, said, word = laid(td, 'strobe', ['DDR_DQS_P', 'DDR_DQS_N'])
    ok('it goes under the wall', 15 < mm < 22 and vias == 4, (mm, vias, said[-300:]))
    ok('as a pair', word and word['outcome'] == 'coupled', word)
    ok('and the step says why', re.search(r'9 net\(s\) are timed to this pair, their longest straight way 16\.0 mm: [\d.]+ mm with 4 via\(s\) rather than [\d.]+ mm with 0', said) is not None)

    print('3. the same pair by another name')
    mm, vias, said, word = laid(td, 'link', ['X_LINK_P', 'X_LINK_N'], prefix='X_', name=lambda n: n.replace('DQS', 'LINK').replace('DQ', 'S'))
    ok('it goes round, without a via', mm > 34 and vias == 0 and word['outcome'] == 'coupled', (mm, vias))
    ok('and was asked for once', 'timed to this pair' not in said)

print('4. which of two ways is taken')
P, N, OTHERS, LONGEST = 1, 2, 9, 16.0
PAIR = SimpleNamespace(p_net_id=P, n_net_id=N)


def way(mm, vias=0, **kw):
    return {'new_segments': [Segment(0.0, 0.0, mm, 0.0, 0.2, 'F.Cu', n) for n in (P, N)],
            'new_vias': [Via(0.0, 0.0, 0.5, 0.3, ['F.Cu', 'B.Cu'], n) for n in (P, N) for _ in range(vias)], **kw}


def asked(first, second, timed=True):
    """(which way is taken, the settings each was asked for under)"""
    config, under, had = GridRouteConfig(timed_pairs={P: (OTHERS, LONGEST), N: (OTHERS, LONGEST)} if timed else {}), [], DR._route_diff_pair_via_sites

    def stand_in(_pcb, _pair, c, _obstacles, *_a, **_k):
        under.append(c)
        return [first, second][len(under) - 1]
    DR._route_diff_pair_via_sites = stand_in
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = DR.route_diff_pair_with_obstacles(None, PAIR, config, None)
    finally:
        DR._route_diff_pair_via_sites = had
    return 1 if got is first else 2 if got is second else None, under, config


got, under, config = asked(way(40), way(18, 2))
ok('the short one with two vias a line', got == 2 and len(under) == 2, got)
ok('asked for with vias as much cheaper as its length is dearer, and once', under[1].via_cost == round(config.via_cost * 2 / 11) and under[0].via_cost == config.via_cost
   and not under[0].timed_pairs and not under[1].timed_pairs, [c.via_cost for c in under])
ok('not one as long as the first with vias more', asked(way(20), way(19.9, 2))[0] == 1)
ok('nor a little shorter one that costs more vias than it saves the others', asked(way(18), way(16, 4))[0] == 1)
ok('nor one shorter than its group can be, for it would be drawn out to that again', asked(way(17), way(10, 1))[0] == 1)

print('5. when it is not asked for again')
got, under, _c = asked(way(15.9), way(10))
ok('its way is no longer than the longest straight one', got == 1 and len(under) == 1, (got, len(under)))
got, under, config = asked(way(60), way(18, 2), timed=False)
ok('no other net is timed to it: asked for once, under the settings of the run', got == 1 and len(under) == 1 and under[0] is config, (got, len(under)))
got, under, _c = asked({'failed': True}, way(18, 2))
ok('it found no way at all: that is for the step\'s next resort', got == 1 and len(under) == 1, (got, len(under)))

print('6. the second ask finds none')
ok('the first way stands', asked(way(40), {'failed': True})[0] == 1 and asked(way(40), None)[0] == 1)

print('7. a strobe shorter than its byte can be')
FAR = (('U1', 8.0, BYTE + REST), ('U2', 24.0, ['DM', *BYTE[1:-1], 'DQ0'] + REST))
STRAIGHT = 16 + (math.sqrt(2) - 1) * 8
with tempfile.TemporaryDirectory() as td:
    mm, vias, said, word = laid(td, 'short', ['DDR_DQS_P', 'DDR_DQS_N'], wall=False, parts=FAR, begun=['DM', 'DQ0'])
    ok(f'it is drawn out to {STRAIGHT:.1f} mm, on its layer', STRAIGHT - 0.2 < mm < STRAIGHT + 1 and vias == 0, (mm, vias))
    ok('as a pair', word['outcome'] == 'coupled' and word['copper']['coupled_share'] > 0.8, word)
    ok('and the step says so', re.search(r'the longest straight way of the 9 net\(s\) timed to them is 19\.3 mm, theirs was 15\.8: drawn out to (?:19|20)\.\d, while the ground', said) is not None, said[-900:])
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), os.path.join(td, 'short_out.kicad_pcb')], capture_output=True, text=True,
                       encoding='utf-8', errors='replace')
    ok('nothing is too near to anything', 'NO DRC VIOLATIONS FOUND' in r.stdout, r.stdout[-300:])

    print('8. when it is not')
    mm, _v, said, _w = laid(td, 'plain', ['X_LINK_P', 'X_LINK_N'], prefix='X_', name=lambda n: n.replace('DQS', 'LINK').replace('DQ', 'S'), wall=False, parts=FAR, begun=['DM', 'DQ0'])
    ok('nothing is timed to it', mm < 16.5 and 'timed to them' not in said, mm)
    mm, _v, said, _w = laid(td, 'told', ['DDR_DQS_P', 'DDR_DQS_N'], args=('--length-match-group', 'DDR_DQS*'), wall=False, parts=FAR, begun=['DM', 'DQ0'])
    ok('the run is told which nets to match', mm < 16.5 and 'timed to them' not in said, mm)
    mm, _v, said, _w = laid(td, 'as_far', ['DDR_DQS_P', 'DDR_DQS_N'], wall=False)
    ok('it is as long as its byte can be', mm < 16.5 and 'timed to them' not in said, mm)

print('PASS' if not FAIL else f'{len(FAIL)} FAILED: {FAIL}')
sys.exit(bool(FAIL))
