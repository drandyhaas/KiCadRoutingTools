#!/usr/bin/env python3
"""A net the route step could not join is asked once more TOGETHER with the routes in its way (pour_cut_exchange), and
route.py asks so at the end of a step for the nets it leaves open, on both fronts.

  python3 tests/test_open_nets_asked.py

The board: one routing layer (B.Cu), no pour. X has a pad below and one above; B's route, laid by this run, runs between
them from left to right. B's left pad stands at the end of an alley between two tracks the step was handed (W), whose
mouth is at the line from pad to pad of X: laid straight along that line, X shuts the mouth, and B has no way out of it.

What each check pins:
  1. X is joined and B is whole again, by KiCad's own check: the two are planned together, and X keeps off the mouth. (With
     X laid first, the shortest way it has, B is shut in.)
  2. what the step was handed is not moved: W's tracks stand as they were, and with B's route handed too nothing is changed.
  3. what may move is read off two boards (laid_since): the copper the step laid, and of a net the step was given open its
     handed stubs as well; never a net with a locked track.
  4. how often one piece, and all together, may ask is a bound, searches and plans. Every open net is asked, however many
     there are; where the questions do not reach for as many as one piece may have, each net gets the few first and those
     left the more after that, and the nets not asked on are named. The box routes are laid again in is measured in the
     run's tracks and in cells by the layer; a way too long for half the run's grid is planned at the run's own.
  5. nothing is kept that comes too near another net's copper: KiCad's list of links does not tell of a short. And each plan
     begins on the board as it was, whatever the one before it moved in place.
  6. a list of links that KiCad cut off is no answer.
  7. what is laid has its own net's track width and via size, whatever number the net has in the run.
  8. a net with no way at the run's own sizes is laid by the narrower one there is, the others round it, and it is disclosed.
  10. no net is moved that a plan cannot lay again as it has to be (plan_together.plannable_ids).
  9. route.py asks, at the end of a step, for the nets left open and no others, and the step's own grade is of the board as
     the question left it; the same from the GUI, whose changes come back in the results.

Needs KiCad for its check of the links; exits 77 (a skip, not a pass) without it.
"""
import contextlib
import copy
import io
import os
import shutil
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD, N = [], [0]
WIDTH = 0.25
#: (X's pad below stands nearer to B's line than the one above: the way round it is the shorter)
PADS = {'X1': (10, 10.4), 'X2': (10, 3), 'B1': (7, 7), 'B2': (19.65, 7), 'W1': (0.35, 6.3), 'W2': (0.35, 7.7)}
ROUTES = {'B': [[(7, 7), (19.65, 7)]], 'W': [[(9.5, 6.3), (0.35, 6.3), (0.35, 7.7), (9.5, 7.7)]]}


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def build(path, routes=ROUTES, locked='', times=1):
    """the board with `routes`; those of the nets in `locked` locked. `times`: so many of it one below the other, a wall
    between them, the nets of the k-th X.k, B.k and W.k"""
    u = lambda: str(uuid.uuid4())                                                                       # noqa: E731
    pad = lambda r, x, y: (                                                                             # noqa: E731
        f'\t(footprint "t:P" (layer "B.Cu") (uuid "{u()}") (at {x} {y})\n'
        f'\t\t(property "Reference" "{r}" (at 0 -1 0) (layer "B.SilkS") (hide yes) (uuid "{u()}")'
        f' (effects (font (size 1 1) (thickness 0.15)) (justify mirror)))\n'
        f'\t\t(pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "B.Cu" "B.Mask") (net "{r[0] + r[2:]}") (uuid "{u()}")))\n')
    seg = lambda n, a, b: (f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {WIDTH}){" (locked yes)" if n[0] in locked else ""}'  # noqa: E731
                           f' (layer "B.Cu") (net "{n}") (uuid "{u()}"))\n')
    layers = ('(0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) '
              '(3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user) (33 "B.Fab" user)')
    pads = PADS
    if times > 1:
        down = lambda p, k: (p[0], p[1] + 14 * k)                                                       # noqa: E731
        pads = {f'{r}.{k}': down(p, k) for k in range(times) for r, p in PADS.items()}
        routes = {f'{n}.{k}': [[down(p, k) for p in pts] for pts in lines] for k in range(times) for n, lines in routes.items()}
        routes.update({f'O.{k}': [[(0.35, 14 * k), (19.65, 14 * k)]] for k in range(1, times)})
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n'
                f'\t(general (thickness 1.6))\n\t(paper "A1")\n\t(layers {layers})\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start 0 0) (end 20 {14 * times}) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{u()}"))\n'
                + ''.join(pad(r, x, y) for r, (x, y) in pads.items())
                + ''.join(seg(n, a, b) for n, lines in routes.items() for pts in lines for a, b in zip(pts, pts[1:])) + ')\n')


def links(board):
    """{net: links KiCad's own check finds missing}"""
    from collections import Counter
    from kicad_oracle import find_kicad_cli, kicad_unconnected
    with contextlib.redirect_stdout(io.StringIO()):
        got = kicad_unconnected(board, find_kicad_cli())
    assert got is not None, 'KiCad gave no answer on the board'
    return dict(Counter(lk[0] for lk in got))


def parsed(board):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(board)


def copper(pcb, name):
    return sorted((s.layer, *sorted([(round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))]))
                  for s in pcb.segments if pcb.nets[s.net_id].name == name)


def ask(board, movable, nets=None, open_=('X',), **own):
    """the repair on `board` for the nets `open_` -> (its answer, what it said); `own`: more of the config, its net numbers
    those of `nets`"""
    from pour_cut_exchange import by_name, repair_cut_pieces
    from routing_config import GridRouteConfig
    log, how = [], dict(layers=['B.Cu'], grid_step=0.1, clearance=0.2, track_width=WIDTH, via_size=0.6, via_drill=0.3)
    cfg, maps = by_name(GridRouteConfig(**{**how, **own}), nets or {})
    return repair_cut_pieces(board, [(n,) for n in open_], movable, cfg, project_from=board, net_widths_by_name=maps, log=log.append), log


def main():
    from kicad_oracle import find_kicad_cli
    if find_kicad_cli(warn=False) is None:
        print('SKIP: no KiCad')
        return 77
    import pour_cut_exchange as X
    tmp = tempfile.mkdtemp(prefix='open_net_test_')
    try:
        board, given = os.path.join(tmp, 'alley.kicad_pcb'), os.path.join(tmp, 'given.kicad_pcb')
        build(given, {'W': ROUTES['W']})
        build(board)
        assert links(board) == {'X': 1}, f'X is not the open net: {links(board)}'
        was, movable = parsed(board), X.laid_since(parsed(board), parsed(given), {'X', 'B'})

        out, log = ask(board, movable)
        now, left = parsed(board), links(board)
        check('1. X is joined and B, whose alley its shortest way shuts, is whole again',
              out['whole'] == ['X'] and not left, f'open after: {left}; {log[-1:]}')
        check('2. what the step was handed stands as it was', copper(now, 'W') == copper(was, 'W')
              and copper(now, 'B') != copper(was, 'B'), f"W {copper(now, 'W')} was {copper(was, 'W')}")
        build(board)
        before = open(board, 'rb').read()
        out, log = ask(board, X.laid_since(parsed(board), parsed(board), set()))
        check('2b. ...and with B handed too nothing is changed', not out['repaired'] and out['asked'] and open(board, 'rb').read() == before, log[-1:])

        # 3. X has a stub it was handed; B's route is this run's, one end of W's is locked
        stub = {**ROUTES, 'X': [[PADS['X1'], (11, 10.4)]]}
        build(given, {'W': ROUTES['W'], 'X': stub['X']})
        build(board, stub)
        may = X.laid_since(parsed(board), parsed(given), {'X', 'B'})
        shut = X.laid_since(parsed(board), parsed(given), {'B'})
        check('3. what the step laid may move, and the handed stub of a net it was given open; nothing else handed',
              {n: len(sv[0]) for n, sv in may.items()} == {'B': 1, 'X': 1} and set(shut) == {'B'}, f'{may}; {shut}')
        build(given, {'B': ROUTES['B'], **stub}, locked='B')
        held = X.laid_since(parsed(board), parsed(given), {'X', 'B'})
        build(board, locked='B')
        before = open(board, 'rb').read()
        out, log = ask(board, movable)
        check('3b. ...never a net with a locked track, nor that track, whoever lists it', set(held) == {'X'} and out['asked']
              and not out['repaired'] and open(board, 'rb').read() == before, f'{set(held)}; {log[-1:]}')

        build(board)
        plans, again, ways = [], X._whole_again, X._way_over
        X._whole_again = lambda pcb, cfg, ncl, nets, *a: (plans.append('plan'), (sorted(nets), set()))[1]
        X._way_over = lambda *a, **k: (plans.append('way'), ways(*a, **k))[1]
        bounds, join = (X.ASKS, X.ASKS_ALL), X._Search.join
        try:
            before = open(board, 'rb').read()
            X.ASKS, X.ASKS_ALL = (5,), 60
            one, _log = ask(board, movable)
            X.ASKS, X.ASKS_ALL = (24,), 3
            whole, _log = ask(board, movable)
            told = list(plans)
            # (three such nets, two questions each and then four, eleven in all)
            many, was_given = os.path.join(tmp, 'many.kicad_pcb'), os.path.join(tmp, 'many_given.kicad_pcb')
            build(was_given, {'W': ROUTES['W']}, times=3)
            build(many, times=3)
            three, turn = [f'X.{k}' for k in range(3)], []
            X.ASKS, X.ASKS_ALL, join = (2, 4), 11, X._Search.join
            X._Search.join = lambda self, name, *a: (join(self, name, *a), turn.append((name, self.asked)))[0]
            few, log = ask(many, X.laid_since(parsed(many), parsed(was_given), {'X', 'B'}), open_=three)
        finally:
            X._whole_again, X._way_over, X._Search.join = again, ways, join
            X.ASKS, X.ASKS_ALL = bounds
        check('4b. ...few for each net first, more for those left after that, and the nets not asked on are named',
              turn == [('X.0', 2), ('X.1', 2), ('X.2', 2), ('X.0', 4), ('X.1', 1)] and few['asked'] == 11
              and 'still open: X.0, X.1, X.2' in log[-1], f'{turn}; {log}')
        check('4. what one piece may ask, and all together, is a bound: searches and plans', (one['asked'], whole['asked']) == (5, 3)
              and len(told) >= 8 and {'plan', 'way'} <= set(told[:5]) and open(board, 'rb').read() == before, str(told))
        build(was_given, {'W': ROUTES['W']}, times=9)
        build(many, times=9)
        nine = [f'X.{k}' for k in range(9)]
        out, log = ask(many, X.laid_since(parsed(many), parsed(was_given), {*nine, *(n.replace('X', 'B') for n in nine)}), open_=nine)
        check('4c. every open net is asked, however many there are: nine such, and all are joined',
              sorted(out['whole']) == nine and not links(many), f"{out['whole']}; {links(many)}; {log[-2:]}")

        from types import SimpleNamespace as NS
        from kicad_parser import Segment
        def box(long, layers=2, k=1.0):
            cfg = NS(grid_step=0.05 * k, layers=['L'] * layers, track_width=0.1 * k, clearance=0.1 * k)
            way = [Segment(0, 0, long * k, 0, 0.1 * k, 'L', 1)], []
            got = X._Search.boxes(NS(board=NS(cfg=cfg)), way)
            return got and (round(got[0] / k, 6), *(round(-b[0] / k, 2) for b in got[1]))
        check('4d. the boxes are so many tracks past the way, at every size of them, and hold as many cells a layer on any stack; a '
              "way too long for half the run's grid is planned at the run's own, and one too long for that is not asked",
              box(2) == box(2, 12) == box(2, k=5.0) == (0.025, 3.2, 4.8, 12.0) and box(50)[:3] == (0.025, 3.2, 4.8)
              and 4.8 <= box(50)[3] < 12 and box(250)[:2] == (0.05, 3.2) and box(400) is None,
              f'{box(2)} {box(2, 12)} {box(2, k=5.0)} {box(50)} {box(250)} {box(300)}')
        # (who is in the way is one question: two searches where the net has no way over the others' ground)

        seen = []

        def across(pcb, cfg, ncl, nets, *_a):
            """X laid straight over B's route, whose end is moved in place"""
            from kicad_parser import Segment
            b = next(s for s in pcb.segments if pcb.nets[s.net_id].name == 'B')
            seen.append(max(b.start_x, b.end_x))
            b.end_x -= 0.01
            pcb.segments.append(Segment(*PADS['X1'], *PADS['X2'], WIDTH, 'B.Cu', next(i for i, n in pcb.nets.items() if n.name == 'X')))
            return [], set()
        before = open(board, 'rb').read()
        X._whole_again = across
        try:
            out, log = ask(board, movable)
        finally:
            X._whole_again = again
        check("5. a track laid over another net's is not kept", not out['repaired'] and out['tried'] and open(board, 'rb').read() == before, log[-1:])
        check('5b. ...and every plan begins on the board as it was', len(seen) > 1 and set(seen) == {19.65}, str(seen))

        import kicad_oracle
        real = kicad_oracle.kicad_unconnected
        kicad_oracle.kicad_unconnected = lambda *a, **k: [('X', None, None)] * X.LISTED
        try:
            cut_off = X._links(board, board)
        finally:
            kicad_oracle.kicad_unconnected = real
        check('6. a list of links that KiCad cut off is no answer', cut_off is None and X._links(board, board) == {'X': 1})

        # (two layers, and B's route may not move: X goes under it. Then it may, and is laid again. The run numbers its nets
        # otherwise than the board, as a run from the GUI does)
        from types import SimpleNamespace
        ids, drawn = {n: i for i, n in ((901, 'X'), (902, 'B'))}, []
        for may_ in ({}, movable):
            build(board)
            out, log = ask(board, may_, nets={i: SimpleNamespace(name=n) for n, i in ids.items()}, layers=['F.Cu', 'B.Cu'],
                           net_track_widths={ids['X']: 0.3, ids['B']: 0.3}, net_via_sizes={ids['X']: (0.5, 0.25), ids['B']: (0.5, 0.25)})
            drawn.append((out['whole'], {(v.size, v.drill) for v in out['new_vias']}, {s.width for s in out['new_segments']}))
        check("7. what is laid has its own net's track width, where it fits, and its via size, by the net's name",
              drawn[0] == (['X'], {(0.5, 0.25)}, {0.3}) and drawn[1][0] == ['X'] and drawn[1][1] <= {(0.5, 0.25)}
              and max(drawn[1][2]) == 0.3 and min(drawn[1][2]) >= WIDTH, f'{drawn}; {log[-1:]}')

        # (above B a wall from edge to edge with a gate in it, too narrow for a track of the run between its clearances, and
        # one from the edge to B's pad. B can go round X's pad below)
        gate = {'W': [[(0.35, 3.75), (9.65, 3.75)], [(10.35, 3.75), (19.65, 3.75)], [(0.35, 7), (6.4, 7)]], 'B': ROUTES['B']}
        build(board, gate)
        import fab_tiers
        fab_tiers.reset_ledger()
        out, log = ask(board, movable)
        rows = [r for r in fab_tiers._LEDGER['narrowed'] if r['net_name'] == 'X']
        check('8. a net with no way at the sizes of the run takes a narrower one, the route in its way goes round it, and it is said',
              out['whole'] == ['X'] and copper(parsed(board), 'B') != copper(was, 'B') and rows, f"{rows[:2]}; {log[-1:]}")

        # (B at a width of its own, on the first board. As the run may narrow it, it is moved and drawn as wide as it fits;
        # where nothing may be narrower than asked, it keeps its width along its whole route, which no plan sees to)
        build(board)
        before = open(board, 'rb').read()
        wide = dict(nets={i: SimpleNamespace(name=n) for n, i in ids.items()}, net_track_widths={ids['B']: 0.3})
        policy = fab_tiers.get_escalation_policy()
        try:
            fab_tiers.set_escalation_policy('off')
            held, log = ask(board, movable, **wide)
            same = open(board, 'rb').read() == before
        finally:
            fab_tiers.set_escalation_policy(*policy)
        moved, _log = ask(board, movable, **wide)
        check('10. a net that keeps a width of its own along its whole route is not moved: none under --escalation off',
              not held['repaired'] and held['asked'] and same and moved['whole'] == ['X'], f"{held['repaired']}; {log[-1:]}; {moved['whole']}")

        # 9. the whole step. (With the run's own plan of all nets the two would be joined at once: it is left out)
        import env_knobs
        from route import batch_route
        build(given, {'W': ROUTES['W']}, locked='W')
        told, repair = [], X.repair_cut_pieces

        def noted(file, links_, movable, cfg, **how):
            told.append(([lk[0] for lk in links_], sorted(movable)))
            return repair(file, links_, movable, cfg, **how)

        def staged():
            fd, path = tempfile.mkstemp(suffix='.kicad_pcb', dir=tmp)
            os.close(fd)
            return shutil.copyfile(given, path)

        def step(out, **front):
            with contextlib.redirect_stdout(io.StringIO()):
                return batch_route(given, out, ['X', 'B'], layers=['B.Cu'], track_width=WIDTH, clearance=0.2, via_size=0.6,
                                   via_drill=0.3, grid_step=0.1, **front)
        X.repair_cut_pieces = lambda *a, **k: dict(repaired=[], whole=[], asked=0, time=0.0)
        os.environ['KICAD_PLAN_TOGETHER'] = '0'
        env_knobs.refresh()
        try:
            without = step(os.path.join(tmp, 'without.kicad_pcb'))
            X.repair_cut_pieces = noted
            done = step(board)
            wanted = [(['X'], ['B'])], (2, 0)
            check('9. route.py asks at its end for the net it leaves open, what it laid free to move, and grades the board it ships',
                  tuple(without[:2]) == (1, 1) and (told, tuple(done[:2])) == wanted and not links(board),
                  f'without {without[:2]}; {told}; {done[:2]}; {links(board)}')
            told.clear()
            done = step('', return_results=True, pcb_data=parsed(given), stage_board_fn=staged)
        finally:
            del os.environ['KICAD_PLAN_TOGETHER']
            env_knobs.refresh()
            X.repair_cut_pieces = repair
        one = copy.copy(parsed(given))
        off = {X._seg_key(s) for s in done[3].get('segments_to_remove') or ()}
        one.segments = [s for s in one.segments if X._seg_key(s) not in off] + [
            s for r in done[3]['results'] for s in r.get('new_segments') or ()] + list(done[3].get('all_swap_segments') or ())
        ship = parsed(board)
        check('9b. ...the same from the GUI: its changes on the board it was given are the board route.py writes',
              (told, tuple(done[:2])) == wanted and done[3]['open_nets_asked']['whole'] == ['X']
              and all(copper(one, n) == copper(ship, n) for n in 'XBW'),
              f"{told}; {done[:2]}; {[(n, len(copper(one, n)), len(copper(ship, n))) for n in 'XBW']}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
