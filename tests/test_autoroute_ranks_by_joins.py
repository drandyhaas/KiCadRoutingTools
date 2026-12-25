#!/usr/bin/env python3
"""Of two boards with as many nets open and as many violations the autorouter ships the one whose open nets lack fewer joins.

  python3 tests/test_autoroute_ranks_by_joins.py

One route pass left a supply in three pieces, ten pads of it on the second; the pass after it joined those and left one pad off. Both read
"1 open, 0 DRC", the second was called no better, and the board shipped with half its supply cut off. Checked:

1. THE ORDER (_improves): nets open first, whatever the joins; then violations; then the joins they lack; a grade that says nothing of joins
   ranks as before;
2. THE GRADE counts them on a board file: a net of four pads in three pieces lacks two joins, in two pieces one, a second net adds its own;
3. THE ROUTE PASSES keep the pass that joined more, and the next pass runs from it; one that joined as much ends the passes as before;
4. THE STARTS that go through the supplies' step after the best one (ship_by_supplies) are taken in the same order.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def g(open_, drc, joins=None):
    return dict(open=open_, drc=drc, open_nets=[f'N{i}' for i in range(open_)], **({} if joins is None else {'joins': joins}))


for what, a, b, want in (('fewer nets open, though more joins lacking', g(1, 0, 9), g(2, 0, 2), True), ('fewer violations at the same nets', g(1, 0, 9), g(1, 1, 1), True),
                         ('fewer joins lacking at the same nets and violations', g(1, 0, 1), g(1, 0, 2), True), ('as many', g(1, 0, 2), g(1, 0, 2), False),
                         ('more', g(1, 0, 3), g(1, 0, 2), False), ('nothing said of joins', g(1, 0), g(1, 0), False)):
    check(f'1. {what}: {"better" if want else "no better"}', AP._improves(a, b) is want)

PADS = [(5, 5), (10, 5), (15, 5), (20, 5)]


def board(path, tracks):
    """net A on four pads in a row, net B on two below; TRACKS: (net, from pad, to pad)"""
    at = {1: PADS, 2: [(5, 12), (15, 12)]}
    out = ['(kicad_pcb (version 20240108) (generator "test")', '(general (thickness 1.6))', '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))',
           '(net 0 "") (net 1 "A") (net 2 "B")', '(gr_rect (start 0 0) (end 25 17) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts"))']
    for n, L in at.items():
        for i, (x, y) in enumerate(L):
            out.append(f'(footprint "made:up" (layer "F.Cu") (at {x} {y}) (property "Reference" "P{n}{i}" (at 0 0) (layer "F.SilkS")) '
                       f'(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net {n} "{"AB"[n - 1]}")))')
    for n, a, b in tracks:
        (x1, y1), (x2, y2) = at[n][a], at[n][b]
        out.append(f'(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2) (layer "F.Cu") (net {n}))')
    with open(path, 'w') as fh:
        fh.write('\n'.join(out) + '\n)\n')
    return path


with tempfile.TemporaryDirectory() as tmp:
    ch = AP.Chain(board(os.path.join(tmp, 'b.kicad_pcb'), []), tmp, clearance=0.2)
    for what, tracks, want in (('three pieces', [(1, 0, 1), (2, 0, 1)], (['A'], 2)), ('two', [(1, 0, 1), (1, 1, 2), (2, 0, 1)], (['A'], 1)),
                               ('two, and a second net', [(1, 0, 1), (1, 1, 2)], (['A', 'B'], 2)), ('whole', [(1, 0, 1), (1, 1, 2), (1, 2, 3), (2, 0, 1)], ([], 0))):
        got = ch.grade(board(os.path.join(tmp, 'c.kicad_pcb'), tracks))
        check(f'2. a net of four pads: {what}', got and (got['open_nets'], got.get('joins')) == want and got['open'] == len(want[0]), got)


class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says: {tag: a grade}"""

    def __init__(self, leaves):
        self.cur, self.steps, self.leaves, self.last_iterations, self.froms = 'start', [], leaves, 10, []

    def grade(self, board):
        return self.leaves.get(board)

    def run(self, kind, args, tag, **kw):
        self.steps.append(dict(tag=tag, tool=kind))
        self.froms.append((tag, self.cur))
        return tag, {}, {}

    def accept(self, out):
        self.cur = out or self.cur

    def no_way(self, board, nets, sizes):
        return {}


def passes(leaves):
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={},
             size_rungs=[dict(name='standard', clearance=0.12, track=0.12)])
    ch = Scripted(leaves)
    with contextlib.redirect_stdout(io.StringIO()):
        _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1'])
    return ch, best


ch, best = passes({'route': g(1, 0, 2), 'route_p2': g(1, 0, 1), 'route_p3': g(1, 0, 1)})
check('3. the pass that joined more of the open net is kept', best == 'route_p2', (best, ch.froms))
ch, best = passes({'route': g(1, 0, 2), 'route_p2': g(1, 0, 2), 'route_p3': g(0, 0, 0)})
check('3. one that joined as much is not, and ends the passes', best == 'route' and [t for t, _ in ch.froms] == ['route', 'route_p2'], (best, ch.froms))

real, reach = AP.lay_supplies, AP.supplies_reach
asked = []


def lay(ch, a, board, grade, more=''):
    asked.append(board)
    return board, grade


AP.lay_supplies, AP.supplies_reach = lay, lambda *a: {'N0'}
try:
    ch = Scripted({})
    ch.starts = [(g(1, 0, 3), 'far'), (g(1, 0, 1), 'near')]
    with contextlib.redirect_stdout(io.StringIO()):
        out = AP.ship_by_supplies(ch, dict(track=0.1), 'best', g(1, 0, 2))
finally:
    AP.lay_supplies, AP.supplies_reach = real, reach
check('4. the other starts: the one that lacks fewer joins first, and it ships', asked == ['best', 'near', 'far'] and out[0] == 'near', (asked, out))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
