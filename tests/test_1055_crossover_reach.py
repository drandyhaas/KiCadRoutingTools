#!/usr/bin/env python3
"""#1055: where the polarity crossover is tried, which one is taken, and its
second search.

The crossover (py_router/diff_pair_crossover.py, the polarity ladder's last
rung) crosses a pair's legs at a layer change when its two ends need opposite
hands. It is tried at sites along the whole path and taken where it costs
least. A run site's entry can stand on a corner of the path, where the span
routed to it loops round and lays its legs across each other: the second search
keeps each entry off a corner. It runs only for a pair the hybrid escape left
UNCOUPLED, at the end of the run, in place of its hybrid copper
(diff_pair_loop.couple_uncoupled_hybrids).

  A. try_crossover in process (a synthetic six-layer board, a centreline with
     a corner before its long run, a span router that records where it was
     sent and fails): every site along the path is tried, through every other
     layer the run may lay track on and no plane, a layer at a time; under the
     second search the same attempts and then others, every entry keeping the
     router setback plus a grid step of straight run before it. A caller with
     no single-track map gets the same attempts, checked against the pair's own
     map. The attempts end with the steps of one search of the pair.
  A2. the same path, a span router that lays straight tracks and, where the
     crossing stands near an end, a loop: the pair crosses where that costs
     least, not at the first site that routes; at the first of two that cost
     the same; and once one costs no more than the path itself the other sites
     are left.
  B. route_diff on a synthetic pair whose ends need opposite hands, its hand
     detector made blind to the mismatch (as it is at two pads stacked in line
     with the route), so the pair ships through the hybrid escape:
       1. the hybrid is coupled: the second search never runs and the hybrid
          ships as it was;
       2. the hybrid is judged uncoupled: the second search replaces it with a
          coupled crossover, DRC clean and connected;
       3. judged uncoupled, and neither the second search nor the legs in the
          other order find anything: the hybrid copper is put back exactly as
          it was.

    python3 -X utf8 tests/test_1055_crossover_reach.py
"""
import contextlib
import io
import json
import math
import os
import shutil
import sys
import tempfile
import types

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
import run_utils  # noqa: E402
from synth import RoutingBoard  # noqa: E402

PY = [sys.executable, '-X', 'utf8', '-B']
FAILS = []

LAYERS6 = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


class _Board6(RoutingBoard):
    _IDS = {'F.Cu': 0, 'In1.Cu': 1, 'In2.Cu': 2, 'In3.Cu': 3, 'In4.Cu': 4, 'B.Cu': 31}


def _a_pair(td):
    """(the arguments of try_crossover for a pair on an empty six-layer board
    with two planes, the corner of its path): a short run, a 45-degree corner,
    then the long run most sites stand on"""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    b = _Board6(w=40, h=30, layers=LAYERS6)
    # the pair's pads, well away from where the crossover is tried
    b.pad('J1', 35.0, 25.0, 'DX_P', sx=0.4, sy=0.4)
    b.pad('J2', 35.0, 26.0, 'DX_N', sx=0.4, sy=0.4)
    path = os.path.join(td, 'a.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=list(LAYERS6), grid_step=0.1, track_width=0.1, clearance=0.1,
                          via_size=0.3, via_drill=0.15, diff_pair_gap=0.1, hole_to_hole_clearance=0.2,
                          layer_costs=[1.0, -1.0, 1.0, 1.0, -1.0, 1.0])
    with contextlib.redirect_stdout(io.StringIO()):
        obs = build_base_obstacle_map(pcb, cfg, [ids['DX_P'], ids['DX_N']])
    corner = (6.7, 10.7)
    natural = {'centerline': [(5.0, 10.0, 0), (6.0, 10.0, 0), (corner[0], corner[1], 0), (30.0, 10.7, 0)],
               'p_sign': 1, 'src_ep': (50, 100, 50, 102, 0, 5.0, 10.0, 5.0, 10.2),
               'tgt_ep': (300, 106, 300, 108, 0, 30.0, 10.6, 30.0, 10.8),
               'src_forced': None, 'tgt_forced': None}
    pair = types.SimpleNamespace(p_net_id=ids['DX_P'], n_net_id=ids['DX_N'])
    return pcb, pair, cfg, obs, natural, corner


def _to_an_end(natural, corner, at):
    """mm along the path from AT, on its long run, to the nearer end"""
    pts = natural['centerline']
    total = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
    a = total - math.hypot(pts[-1][0] - corner[0], pts[-1][1] - corner[1]) + (at[0] - corner[0])
    return min(a, total - a)


def part_a(td):
    print("A. try_crossover: every site along the path, through every layer the run may use")
    import diff_pair_crossover as dpc
    pcb, pair, cfg, obs, natural, corner = _a_pair(td)
    entries = []

    def route_fn(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, endpoints=None, **kw):
        """the span to the crossover routes, the one from it on does not"""
        a, z = endpoints
        if z[:4] != natural['tgt_ep'][:4]:
            entries.append(((z[5] + z[7]) / 2, (z[6] + z[8]) / 2))
            return {'new_segments': [], 'new_vias': [], 'iterations': steps}
        entries[-1] += (LAYERS6[a[4]],)
        return {'failed': True, 'iterations': steps}

    def ask(single=obs):
        entries.clear()
        with contextlib.redirect_stdout(io.StringIO()):
            res = dpc.try_crossover(pcb, pair, cfg, obs, single, [], natural, route_fn)
        return res, list(entries)
    steps = 0
    res, ladder = ask()
    check('no attempt is shipped (the span router fails every one)', res is None)
    sites = {(round(x, 3), round(y, 3)) for x, y, _l in ladder}
    # Mutation: a budget of eight attempts, site after site (the old loop) --
    # all eight stand at the site nearest an end.
    check('sites along the whole path are tried', min(x for x, _y in sites) < 10 < 20 < max(x for x, _y in sites), sorted(sites))
    check('...the one nearest an end first', _to_an_end(natural, corner, ladder[0])
          <= min(_to_an_end(natural, corner, e) for e in ladder) + 1e-6, ladder[0])
    # Mutation: every other layer of the list as the far side -- In1 and In4.
    check('...through each layer the run may lay track on, and through no plane',
          {l for _x, _y, l in ladder} == {'In2.Cu', 'In3.Cu', 'B.Cu'}, {l for _x, _y, l in ladder})
    order = [LAYERS6.index(l) for _x, _y, l in ladder]
    check('...a layer at a time', order == sorted(order), order)
    # A caller of route_diff_pair_with_obstacles may have no single-track map:
    # the crossover checks its copper against the pair's own instead.
    # Mutation: the check against `base_obstacles` as given -- AttributeError,
    # 'NoneType' object has no attribute 'is_blocked'.
    try:
        res, tried = ask(None)
        why = f'{len(tried)} attempts'
    except AttributeError as ex:
        res, tried, why = 'raised', None, str(ex)
    check('with no single-track map it makes the same attempts, against the map of the pair',
          res is None and tried == ladder, why)
    with dpc.second_search():
        res, both = ask()
    check('the second search makes the same attempts first', res is None and both[:len(ladder)] == ladder)
    second = both[len(ladder):]
    others = {(round(x, 3), round(y, 3)) for x, y, _l in second}
    check('...and then others, at sites the first left out', len(others) >= 2 and not others & sites, sorted(others))
    setback = cfg.diff_pair_centerline_setback or (cfg.track_width + cfg.diff_pair_gap) / 2 * 4
    room = min(x - corner[0] for x, _y, _l in second)
    # Mutation: the entry on the run's first point (no approach room) -- 0.0.
    check("every entry of the second search keeps the router setback plus a grid step of run before it",
          room >= setback + cfg.grid_step - 1e-6, f'{room:.3f} < {setback + cfg.grid_step:.3f}')
    check('the second search starts at the site nearest an end of the path', _to_an_end(natural, corner, second[0])
          <= min(_to_an_end(natural, corner, e) for e in second) + 1e-6, second[0])
    steps = 4 * cfg.max_iterations              # (of each span: one search of a pair takes 16 at most)
    _res, few = ask()
    # Mutation: no bound on the steps -- as many attempts as before.
    check('the attempts end with the steps of one search of the pair', len(few) == 3 < len(ladder), len(few))


def part_a2(td):
    print('A2. the crossing at the site that costs least')
    from kicad_parser import Segment
    import diff_pair_crossover as dpc
    pcb, pair, cfg, obs, natural, corner = _a_pair(td)

    def ask(loop, over=2.0):
        """(how near an end of the path the pair crosses, how near one the
        first crossing tried stood, how many were routed) where the pair's
        lines without the crossing are OVER mm longer than its path, and by
        LOOP more where they cross nearer than 5 mm to an end"""
        at = []

        def route_fn(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, endpoints=None, **kw):
            a, z = endpoints
            if z[:4] == natural['tgt_ep'][:4]:
                return {'new_segments': [], 'new_vias': [], 'iterations': 10}
            at.append(((z[5] + z[7]) / 2, (z[6] + z[8]) / 2))
            mm = 25.3 + (over + (loop if _to_an_end(natural, corner, at[-1]) < 5 else 0.0)) / 2
            # (each line on a stretch of the board of its own: its length is all that counts)
            return {'new_segments': [Segment(2.0, y, 2.0 + mm, y, 0.1, 'F.Cu', i) for y, i in ((20.0, pair.p_net_id), (22.0, pair.n_net_id))],
                    'new_vias': [], 'iterations': 10}
        with contextlib.redirect_stdout(io.StringIO()):
            res = dpc.try_crossover(pcb, pair, cfg, obs, obs, [], natural, route_fn)
        return _to_an_end(natural, corner, res['crossover']['at']), _to_an_end(natural, corner, at[0]), len(at)
    taken, first, tries = ask(loop=20.0, over=8.0)
    # Mutation: the first site that routes -- within 5 mm of an end, with the loop.
    check('the first site that routes stands near an end, with its loop; the pair crosses elsewhere',
          first < 5 < taken and tries > 1, f'{first:.2f}, {taken:.2f} mm from an end, {tries} tried')
    taken, first, tries = ask(loop=0.0, over=8.0)
    check('of sites that cost the same the first is taken', tries > 1 and abs(taken - first) < 1.0,
          f'{taken:.2f}, {first:.2f} mm from an end, {tries} tried')
    taken, first, tries = ask(loop=0.0, over=-6.0)
    check('the others are left once one costs no more than the path itself', tries == 1, tries)


#: route_diff with the hand detector blind to a mismatch -- the reading it
#: makes at two pads stacked in line with the route, where the cross product
#: is noise -- so the pair is laid without the ladder and ships through the
#: hybrid escape. Modes after the repo path:
#:   --uncoupled   the hybrid's copper is judged uncoupled (route_diff's own
#:                 measure, told so for a hybrid result only)
#:   --no-second   and the crossover finds nothing under the second search,
#:                 nor are the legs offered in the other order
BLIND_DRIVER = r'''
import os, runpy, sys
repo = sys.argv[1]
sys.path.insert(0, os.path.join(repo, 'py_router'))
import diff_pair_routing as d
_orig = d._detect_polarity
def _blind(*a, **k):
    p_sign, _need, lc = _orig(*a, **k)
    return p_sign, False, lc
d._detect_polarity = _blind
args = sys.argv[2:]
if '--uncoupled' in args:
    args.remove('--uncoupled')
    import diff_pair_custody as c
    _measure = c.measure_pair_copper
    def _judged(pcb_data, pairs, routed_results, geometry_of):
        out = _measure(pcb_data, pairs, routed_results, geometry_of)
        for name, pair in pairs:
            r = routed_results.get(pair.p_net_id)
            if r is not None and r.get('hybrid_escape') and name in out:
                out[name] = dict(out[name], coupled=False)
        return out
    c.measure_pair_copper = _judged
if '--no-second' in args:
    args.remove('--no-second')
    import diff_pair_crossover as x
    _try = x.try_crossover
    def _none(*a, **k):
        return None if x.second_search_on() else _try(*a, **k)
    x.try_crossover = _none
    # ...nor the legs in the other order (test_1055_pair_other_hand's)
    import diff_pair_hand as h
    h.other_hand_legs = lambda *a, **k: []
if os.environ.get('XO_BOARD_DUMP'):
    # the board in memory as the second search leaves it: every segment and
    # via in list order (the end-of-run sync rebuilds it from the results,
    # so the written file cannot show what the passes in between read)
    import json
    import diff_pair_loop as dl
    _couple = dl.couple_uncoupled_hybrids
    def _dumped(state, pairs, *a, **k):
        n = _couple(state, pairs, *a, **k)
        pcb = state.pcb_data
        with open(os.environ['XO_BOARD_DUMP'], 'w') as fh:
            json.dump({'segs': [[round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4),
                                 round(s.end_y, 4), s.layer, s.net_id] for s in pcb.segments],
                       'vias': [[round(v.x, 4), round(v.y, 4), v.net_id] for v in pcb.vias]}, fh)
        return n
    dl.couple_uncoupled_hybrids = _dumped
sys.argv = [os.path.join(repo, 'py_router', 'route_diff.py')] + args
runpy.run_path(sys.argv[0], run_name='__main__')
'''


def _opposite_hands_board(path):
    """A pair whose two ends need opposite hands: at one end two pads stacked
    in line, each with a via in the pad and a short inner stub pointing away
    from where the pair arrives; at the other, two pads side by side whose
    surface stubs leave with the other hand."""
    b = RoutingBoard(w=40, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    P, N = 'DA_P', 'DA_N'
    bx, by = 12.0, 10.0
    b.pad('R1', bx, by, P, sx=0.58, sy=0.62)
    b.pad('R2', bx, by + 1.0, N, sx=0.58, sy=0.62)
    b.via(bx, by, P, size=0.3, drill=0.15)
    b.via(bx, by + 1.0, N, size=0.3, drill=0.15)
    b.seg(bx, by, bx + 0.31, by + 0.5, P, w=0.1, layer='In2.Cu')
    b.seg(bx, by + 1.0, bx + 0.31, by + 1.5, N, w=0.1, layer='In2.Cu')
    ax, ay = 30.0, 20.0
    b.pad('U1', ax, ay + 0.6, P, sx=0.4, sy=0.4)
    b.pad('U2', ax, ay, N, sx=0.4, sy=0.4)
    b.seg(ax, ay + 0.6, ax - 0.6, ay + 0.6, P, w=0.1, layer='F.Cu')
    b.seg(ax, ay, ax - 0.6, ay, N, w=0.1, layer='F.Cu')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())


def _route(td, drv, board, tag, *modes):
    out, js = os.path.join(td, tag + '.kicad_pcb'), os.path.join(td, tag + '.json')
    dump = os.path.join(td, tag + '_board.json')
    r = run_utils.check(PY + [drv, REPO, *modes, board, out, '--nets', 'DA_*', '--layers', 'F.Cu', 'In1.Cu',
                              'In2.Cu', 'B.Cu', '--track-width', '0.1', '--diff-pair-gap', '0.1',
                              '--clearance', '0.1', '--via-size', '0.3', '--via-drill', '0.15',
                              '--hole-to-hole-clearance', '0.2', '--no-gnd-vias', '--no-stub-layer-swap',
                              '--json-out', js], accept=True,
                        env=dict(os.environ, XO_BOARD_DUMP=dump))
    run_utils.evidence(js)
    run_utils.evidence(out)
    run_utils.evidence(dump)
    with open(js, encoding='utf-8') as fh:
        rep = next((p for p in json.load(fh).get('pair_reports', []) if p.get('pair') == 'DA'), {})
    with open(dump, encoding='utf-8') as fh:
        mem = json.load(fh)
    return r.stdout, rep, out, mem


def _copper(path):
    """the board's copper in file order: what a restore must give back"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return ([(round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer,
              round(s.width, 4), s.net_id) for s in pcb.segments],
            [(round(v.x, 4), round(v.y, 4), round(v.size, 4), v.net_id) for v in pcb.vias])


def part_b(td):
    print('B. the second search only where the hybrid escape leaves a pair uncoupled')
    board = os.path.join(td, 'b.kicad_pcb')
    _opposite_hands_board(board)
    drv = os.path.join(td, 'blind.py')
    with open(drv, 'w', encoding='utf-8') as fh:
        fh.write(BLIND_DRIVER)
    out1, rep1, brd1, mem1 = _route(td, drv, board, 'b1')
    if 'HYBRID ESCAPE' not in out1 or 'Polarity mismatch' in out1:
        raise AssertionError('BROKEN TEST: the blind detector did not send the pair through the hybrid '
                             'escape without the ladder, so this tests nothing\n' + out1[-2500:])
    # Mutation: no coupled gate in couple_uncoupled_hybrids -- the coupled
    # hybrid is lifted and replaced by the second search's crossover.
    check('1. a coupled hybrid: the second search never runs',
          'the hybrid escape left it uncoupled' not in out1 and 'Crossover: trying' not in out1)
    check('1. ...and it ships as the hybrid, coupled',
          rep1.get('outcome') == 'coupled' and rep1.get('coupled_terminals') is False,
          f"{rep1.get('outcome')}/{rep1.get('coupled_terminals')}")
    out2, rep2, brd2, _mem2 = _route(td, drv, board, 'b2', '--uncoupled')
    check('2. a hybrid judged uncoupled goes to the second search',
          'the hybrid escape left it uncoupled' in out2)
    check('2. ...whose crossover replaces it: coupled, no hybrid terminals',
          'Crossover: routed at' in out2 and 'COUPLED: DA in place of its uncoupled hybrid' in out2
          and rep2.get('outcome') == 'coupled' and rep2.get('coupled_terminals') is not False,
          f"{rep2.get('outcome')}/{rep2.get('coupled_terminals')}")
    d = run_utils.check(PY + [os.path.join(REPO, 'py_router', 'check_drc.py'), brd2, '--clearance', '0.1',
                              '--clearance-margin', '0.1'], accept=True)
    check('2. ...DRC clean', 'NO DRC VIOLATIONS FOUND' in d.stdout, d.stdout[-600:])
    c = run_utils.check(PY + [os.path.join(REPO, 'py_router', 'check_connected.py'), brd2, '--nets', 'DA_*'],
                        accept=True)
    check('2. ...both nets connected', 'ISSUES' not in c.stdout, c.stdout[-600:])
    out3, rep3, brd3, mem3 = _route(td, drv, board, 'b3', '--uncoupled', '--no-second')
    check('3. judged uncoupled, nothing found: it keeps its hybrid',
          'DA keeps its hybrid route' in out3 and rep3.get('coupled_terminals') is False,
          f"{rep3.get('coupled_terminals')}")
    check('3. ...its copper as it was, in the file', _copper(brd3) == _copper(brd1))
    # Mutation: leave the hybrid lifted -- the written file still carries its
    # result, but the board every later pass reads has lost its copper.
    check('3. ...and on the board in memory, the same copper in the same order', mem3 == mem1,
          f"segs {len(mem3['segs'])} vs {len(mem1['segs'])}, vias {len(mem3['vias'])} vs {len(mem1['vias'])}")


def main():
    td = tempfile.mkdtemp(prefix='t1055r_')
    try:
        part_a(td)
        part_a2(td)
        part_b(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'\nFAILED {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('\nALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
