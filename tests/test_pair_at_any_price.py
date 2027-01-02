#!/usr/bin/env python3
"""A pair at any price is none (diff_pair_routing.route_diff_pair_with_obstacles, asks_too_much): a way between a pair's two terminals that asks for
much more track than two single lines would is refused, and who stands in the way of a nearer one is taken up.

  python3 tests/test_pair_at_any_price.py

1. WHAT IS TOO MUCH, ways made here between two terminals 10 mm apart: two lines side by side count once for both, two apart each for itself; no
   more than a quarter over two single lines, or 6 mm; and a pair of three terminals has other judges
2. WHO STANDS IN THE WAY: one layer; the pair LONG is laid across the board first, SHORT has to come from one side of it to the other. The only way
   round LONG is four times as long as SHORT's two pads are apart: refused, LONG taken up, SHORT laid straight and LONG a little round it
3. A WALL THAT NOBODY MAY TAKE UP (locked), one layer: a way round its end that asks for too much is not laid where two single lines find a gap
   each, too narrow for the pair; by the hybrid (a coupled middle with single legs) neither, and the two are laid as single lines, which the run
   says. Where they would have to go round the wall too the pair is laid, and round a shorter one at once
4. ENDS THAT NEED OPPOSITE HANDS, each in a passage closed behind it but for a way of 18 mm: led out by its back, either end gives the other hand, and
   a way of some 75 mm for 30. The pair crosses at a layer change on the way instead; with the passages open behind the ends it goes out by the back
"""
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
from synth import RoutingBoard  # noqa: E402

TRACK, GAP, CLEARANCE, PITCH = 0.2, 0.2, 0.2, 0.9
BAD = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f'  ({detail})' if detail and not cond else ''))
    if not cond:
        BAD.append(name)


def read(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def board(path, pairs, wall=(), width=40):
    """PAIRS {name: [(x, y, whether the two pads stand side by side across the board, and P after N where given), ..]}; WALL: locked tracks at y = 15, or
    where a third number says, each from here to there"""
    b = RoutingBoard(w=width, h=30)
    for name, ends in pairs.items():
        for k, (x, y, flat, *back) in enumerate(ends):
            for s, n in ((-PITCH / 2, '_P'), (PITCH / 2, '_N')) if not back else ((-PITCH / 2, '_N'), (PITCH / 2, '_P')):
                b.pad(f'{name}{k}{n[1]}', x + (s if flat else 0), y + (0 if flat else s), name + n, sx=0.5, sy=0.5)
    for k, (x0, x1, *at) in enumerate(wall):
        y = at[0] if at else 15
        b.pad(f'W{k}', x0, y, 'WALL', sx=0.3, sy=0.3)
        b.pad(f'W{k}e', x1, y, 'WALL', sx=0.3, sy=0.3)
        b.seg(x0, y, x1, y, 'WALL', locked=True)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


def laid(td, tag, names, pairs, wall=(), hybrid=False, width=40, layers=('F.Cu',)):
    """({pair: mm of its longer line, 0 without one}, what the step said, {pair: its outcome}); HYBRID: every route of a whole pair refused"""
    src, dst = board(os.path.join(td, tag + '.kicad_pcb'), pairs, wall, width), os.path.join(td, tag + '_o.kicad_pcb')
    run = [os.path.join(REPO, 'py_router', 'route_diff.py')]
    if hybrid:
        run = [os.path.join(td, 'hybrid.py')]
        with open(run[0], 'w', encoding='utf-8') as fh:
            fh.write(f"import os, runpy, sys\nsys.path.insert(0, {os.path.join(REPO, 'py_router')!r})\nimport diff_pair_loop as L\n"
                     "L.route_diff_pair_with_obstacles = lambda *a, **k: {'failed': True, 'iterations': 0, 'blocked_cells_forward': [], "
                     "'blocked_cells_backward': []}\n"
                     f"sys.argv[0] = {os.path.join(REPO, 'py_router', 'route_diff.py')!r}\nrunpy.run_path(sys.argv[0], run_name='__main__')\n")
    r = subprocess.run([sys.executable, '-X', 'utf8', *run, src, dst, '--nets', *(n + e for n in names for e in ('_P', '_N')), '--ordering', 'original',
                        '--layers', *layers, '--track-width', str(TRACK), '--diff-pair-gap', str(GAP), '--clearance', str(CLEARANCE), '--via-size', '0.5',
                        '--via-drill', '0.3', '--no-gnd-vias'], capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO)
    said = re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)
    if r.returncode or not said:
        raise SystemExit(f'route_diff failed ({r.returncode}):\n{(r.stdout + r.stderr)[-1500:]}')
    pcb = read(dst if os.path.exists(dst) else src)
    ids = {n.name: i for i, n in pcb.nets.items()}
    mm = {n: max(sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in pcb.segments if s.net_id == ids[n + e]) for e in ('_P', '_N'))
          for n in names}
    return mm, r.stdout, {q['pair']: q['outcome'] for q in json.loads(said[-1])['pair_reports']}


def main():
    from diff_pair_routing import asks_too_much
    from kicad_parser import Segment
    from net_queries import find_differential_pairs
    from routing_config import GridRouteConfig
    with tempfile.TemporaryDirectory() as td:
        print('1. what is too much')
        config = GridRouteConfig(track_width=TRACK, diff_pair_gap=GAP, clearance=CLEARANCE)
        two = read(board(os.path.join(td, 'two.kicad_pcb'), {'X': [(5, 10, False), (15, 10, False)]}))
        three = read(board(os.path.join(td, 'three.kicad_pcb'), {'X': [(5, 10, False), (15, 10, False), (25, 10, False)]}))

        def word(pcb, mm, apart):
            pair = next(iter(find_differential_pairs(pcb, ['X_*']).values()))
            way = {'new_segments': [Segment(0.0, y, mm, y, TRACK, 'F.Cu', n) for y, n in ((0.0, pair.p_net_id), (apart, pair.n_net_id))], 'new_vias': []}
            return asks_too_much(pcb, pair, way, config)
        beside = TRACK + GAP
        check('25 mm side by side, for two lines of 20', word(two, 25.9, beside) is None, word(two, 25.9, beside))
        # Mutation: no due at all -- None.
        check('...but not 27', 'asks for 27.0 mm' in (word(two, 27.0, beside) or ''), word(two, 27.0, beside))
        check('two lines apart count each for itself: 12.5 mm is the most', word(two, 12.9, 3.0) is None and word(two, 13.5, 3.0) is not None,
              (word(two, 12.9, 3.0), word(two, 13.5, 3.0)))
        check('a pair of three terminals has other judges', word(three, 90.0, beside) is None)

        print('2. who stands in the way')
        across = {'LONG': [(3, 15, False), (37, 15, False)], 'SHORT': [(20, 11, True), (20, 19, True)]}
        mm, said, got = laid(td, 'across', ['LONG', 'SHORT'], across)
        # Mutation: no judge (`over = None`) -- SHORT 40 mm round LONG's end.
        check('the short pair is laid straight', got['SHORT'] == 'coupled' and mm['SHORT'] < 10, mm)
        check('...and the long one round it', got['LONG'] == 'coupled' and 34 < mm['LONG'] < 46, mm)
        check('...the long way refused and said', 'not laid at that price' in said)

        print('3. a wall that nobody may take up')
        alone, both = {'SHORT': across['SHORT']}, {'SHORT': [(60, 11, True), (60, 19, True)]}
        for hybrid in (False, True):
            mm, said, got = laid(td, f'wide{hybrid:d}', ['SHORT'], both, [(2, 58), (59, 61), (62, 118)], hybrid, width=120)
            # Mutation: no due in the hybrid (due = math.inf) -- 'coupled', 120 mm.
            check(f"{'...by the hybrid neither' if hybrid else 'a way round that asks for too much is not laid'}",
                  got['SHORT'] == 'deferred' and mm['SHORT'] < 12 and 'as the ground is' in said, (got, mm))
            if not hybrid:
                check('...and the run says why, and that no coupled route failed', 'longer-than-two-lines' in said and 'COUPLED ROUTE FAILED' not in said)
        mm, said, got = laid(td, 'wall', ['SHORT'], alone, [(3, 37)])
        # Mutation: no `_dear` -- 'deferred'.
        check('on one layer two single lines would go round it too: the pair is laid', got['SHORT'] == 'coupled' and 34 < mm['SHORT'] < 50, (got, mm))
        mm, said, got = laid(td, 'short', ['SHORT'], alone, [(16, 24)])
        check('round a shorter wall it is laid at once', got['SHORT'] == 'coupled' and 9 < mm['SHORT'] < 18 and 'not laid at that price' not in said, (got, mm))

        print('4. ends that need opposite hands')
        turned = {'TURN': [(20, 15, False), (50, 15, False, True)]}
        for tag, walls, crosses in (('shut', [(2, 21, 13.2), (2, 21, 16.8), (49, 68, 13.2), (49, 68, 16.8)], True), ('free', (), False)):
            mm, said, got = laid(td, tag, ['TURN'], turned, walls, width=70, layers=('F.Cu', 'B.Cu'))
            # Mutation: the crossover only where nothing else has a way -- about 75 mm.
            check('each end in its passage: it crosses on the way' if crosses else '...in the open: out by the back of one of them',
                  got['TURN'] == 'coupled' and mm['TURN'] < 38 and ('Crossover: routed' in said) == crosses, (got, mm, 'Crossover: routed' in said))
    print('FAILED ' + '; '.join(BAD) if BAD else 'ALL PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
