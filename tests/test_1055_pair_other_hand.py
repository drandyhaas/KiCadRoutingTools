#!/usr/bin/env python3
"""#1055: a pair whose legs leave with the wrong hand couples with them in the
other order.

Two pads standing in line along the way their legs leave them (two balls one
behind the other in a BGA escape row) can leave in either leg order, and the
two orders are the pair's two hands. The fanout lays one by its own rule; when
the far end needs the other and the board has no room for a crossover, the
pair ships as an uncoupled hybrid. route_diff's end-of-run pass
(diff_pair_loop.couple_uncoupled_hybrids) then tries the legs in the other
order -- their mirror in the line through the two pads (diff_pair_hand) -- and
keeps it only where the pair comes out coupled, complete and clean.

  A. diff_pair_hand.other_hand_legs in process: the mirror of in-line legs
     (each leg on the other side, a via in the pad left where it is, the hand
     flipped); no option for pads side by side, for legs the run laid itself,
     for a locked leg, or for legs that reach another pad of their net.
  B. route_diff on a pair whose in-line end leaves with the hand its far end
     does not need, the hand detector blind to it (as it is at two pads
     stacked in line with the route), the hybrid judged uncoupled and no
     crossover found (the board with no room for one):
       1. the legs are mirrored and the pair ships coupled, with the hand its
          far end needs, DRC clean and connected, the legs as laid gone from
          the file;
       2. where the mirrored legs would graze another net's copper, the pair
          keeps its hybrid, the copper in the file and on the board in memory
          exactly as when the other order is never tried;
       3. where the far end's bare-pad target swap (laid by route_diff for the
          legs as they were) pins the pair, the legs in the other order couple
          it to the bare pads, the swap's copper gone from the file;
       4. where no coupled route starts from the legs' ends in the other order
          either (a setback the escape row walls in), the pair's last resort in
          its turn -- the hybrid escape -- is laid from them, and the pair
          ships coupled, DRC clean and connected (its far pads reached on
          another layer than its legs run on, as where that layer is shut there).

    python3 -X utf8 tests/test_1055_pair_other_hand.py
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
LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


# The in-line end: two balls in a row along x, P behind N, the escape leaving
# toward -x; each ball has a via in it, and its leg runs on an inner layer in
# the channel beside the row -- P's on the +y side, N's on the -y side.
BX, BY, PITCH = 30.0, 20.0, 0.8
ESC_X = 26.0
# The far end: two pads stacked in line, P above N.
FAR_X, FAR_PY, FAR_NY = 12.0, 10.0, 11.0


def _legs(b, p_net, n_net, flip=False, locked=False):
    s = -1.0 if flip else 1.0
    px, nx = BX, BX - PITCH
    b.via(px, BY, p_net, size=0.3, drill=0.15)
    b.via(nx, BY, n_net, size=0.3, drill=0.15)
    b.seg(px, BY, px - PITCH / 2, BY + s * PITCH / 2, p_net, w=0.1, layer='In2.Cu', locked=locked)
    b.seg(px - PITCH / 2, BY + s * PITCH / 2, ESC_X, BY + s * PITCH / 2, p_net, w=0.1, layer='In2.Cu')
    b.seg(nx, BY, nx - PITCH / 2, BY - s * PITCH / 2, n_net, w=0.1, layer='In2.Cu')
    b.seg(nx - PITCH / 2, BY - s * PITCH / 2, ESC_X, BY - s * PITCH / 2, n_net, w=0.1, layer='In2.Cu')


def _pair_board(path, blocker=False):
    """The pair: the in-line end above, and at the far end two bare pads
    stacked in line (P above N), arrived at from the in-line end, which need
    the other hand. `blocker`: another net's track on the inner layer where
    the mirrored legs would run."""
    b = RoutingBoard(w=40, h=30, layers=LAYERS)
    P, N = 'DH_P', 'DH_N'
    b.pad('U1', BX, BY, P, sx=0.4, sy=0.4)
    b.pad('U2', BX - PITCH, BY, N, sx=0.4, sy=0.4)
    _legs(b, P, N)
    b.pad('R1', FAR_X, FAR_PY, P, sx=0.58, sy=0.62)
    b.pad('R2', FAR_X, FAR_NY, N, sx=0.58, sy=0.62)
    if blocker:
        b.seg(ESC_X + 0.5, BY - PITCH / 2, ESC_X + 1.5, BY - PITCH / 2, 'BLK', w=0.1, layer='In2.Cu')
        b.pad('T1', ESC_X + 0.5, BY - 3.0, 'BLK', sx=0.4, sy=0.4)
        b.seg(ESC_X + 0.5, BY - 3.0, ESC_X + 0.5, BY - PITCH / 2, 'BLK', w=0.1, layer='F.Cu')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def _hand(dx, dy, vx, vy):
    c = dx * vy - dy * vx
    return 0 if abs(c) < 1e-9 else (1 if c > 0 else -1)


def _leg_ends(pcb, nid):
    """where a net's escape leg ends: the farthest point out (smallest x) of
    its copper in the escape's channels, up to the legs' length"""
    pts = [p for s in pcb.segments if s.net_id == nid and s.layer == 'In2.Cu'
           for p in ((s.start_x, s.start_y), (s.end_x, s.end_y))
           if p[0] >= ESC_X - 1e-3 and abs(p[1] - BY) <= 0.75 * PITCH]
    return min(pts) if pts else None


def part_a(td):
    print('A. other_hand_legs: the mirror of legs that leave two pads in line')
    try:
        from diff_pair_hand import other_hand_legs
    except ImportError as exc:
        check('A. diff_pair_hand.other_hand_legs exists', False, str(exc))
        return

    def build(name, fn):
        b = RoutingBoard(w=40, h=30, layers=LAYERS)
        fn(b)
        path = os.path.join(td, name + '.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(b.text())
        pcb = _parse(path)
        ids = {n.name: i for i, n in pcb.nets.items()}
        return pcb, types.SimpleNamespace(p_net_id=ids['DH_P'], n_net_id=ids['DH_N'])

    def inline(b, **kw):
        b.pad('U1', BX, BY, 'DH_P', sx=0.4, sy=0.4)
        b.pad('U2', BX - PITCH, BY, 'DH_N', sx=0.4, sy=0.4)
        _legs(b, 'DH_P', 'DH_N', **kw)
        b.pad('R1', FAR_X, FAR_PY, 'DH_P', sx=0.58, sy=0.62)
        b.pad('R2', FAR_X, FAR_NY, 'DH_N', sx=0.58, sy=0.62)
    pcb, pair = build('a1', inline)
    opts = other_hand_legs(pcb, pair, list(LAYERS), lambda x: True)
    check('1. in-line pads: one end offers the other order', len(opts) == 1, f'{len(opts)}')
    if opts:
        o = opts[0]
        check('1. ...every track of both legs moves, neither via in a pad does',
              len(o['strip_segs']) == 4 and not o['strip_vias'] and not o['add_vias'],
              f"{len(o['strip_segs'])} tracks, {len(o['strip_vias'])} vias")
        mirrored = all(math.isclose(a.start_x, m.start_x, abs_tol=1e-9)
                       and math.isclose(2 * BY - a.start_y, m.start_y, abs_tol=1e-9)
                       and math.isclose(a.end_x, m.end_x, abs_tol=1e-9)
                       and math.isclose(2 * BY - a.end_y, m.end_y, abs_tol=1e-9)
                       and (a.layer, a.width, a.net_id) == (m.layer, m.width, m.net_id)
                       for a, m in zip(o['strip_segs'], o['add_segs']))
        # Mutation: mirror in the perpendicular -- the legs turn back across
        # the part.
        check('1. ...each the mirror of its leg in the line through the two pads', mirrored)

        def hand(segs):
            pe = min((s.end_x, s.end_y) for s in segs if s.net_id == pair.p_net_id)
            ne = min((s.end_x, s.end_y) for s in segs if s.net_id == pair.n_net_id)
            return _hand(-1.0, 0.0, pe[0] - ne[0], pe[1] - ne[1])
        check('1. ...and the pair leaves with the other hand',
              hand(o['strip_segs']) == -hand(o['add_segs']) != 0)

    def side_by_side(b):
        # two pads one above the other, legs leaving across their line
        b.pad('U1', BX, BY, 'DH_P', sx=0.4, sy=0.4)
        b.pad('U2', BX, BY + PITCH, 'DH_N', sx=0.4, sy=0.4)
        b.seg(BX, BY, ESC_X, BY, 'DH_P', w=0.1)
        b.seg(BX, BY + PITCH, ESC_X, BY + PITCH, 'DH_N', w=0.1)
        b.pad('R1', FAR_X, FAR_PY, 'DH_P', sx=0.58, sy=0.62)
        b.pad('R2', FAR_X, FAR_NY, 'DH_N', sx=0.58, sy=0.62)
    pcb, pair = build('a2', side_by_side)
    # Mutation: no along-the-line test -- the mirror turns both legs back
    # through the part.
    check('2. pads side by side, legs leaving across their line: no option',
          not other_hand_legs(pcb, pair, list(LAYERS), lambda x: True))
    pcb, pair = build('a3', inline)
    check('3. legs the run laid itself (not input copper): no option',
          not other_hand_legs(pcb, pair, list(LAYERS), lambda x: False))
    pcb, pair = build('a4', lambda b: inline(b, locked=True))
    check('4. a locked leg: no option', not other_hand_legs(pcb, pair, list(LAYERS), lambda x: True))

    def reaching(b):
        inline(b)
        b.seg(ESC_X, BY + PITCH / 2, FAR_X, FAR_PY, 'DH_P', w=0.1, layer='In2.Cu')
        b.via(FAR_X, FAR_PY, 'DH_P', size=0.3, drill=0.15)
    pcb, pair = build('a5', reaching)
    check('5. a leg that reaches another pad of its net: no option for that end',
          not other_hand_legs(pcb, pair, list(LAYERS), lambda x: True))


#: route_diff with the hand detector blind to a mismatch (its reading at two
#: pads stacked in line with the route), every hybrid laid before the end-of-run
#: pass judged uncoupled, and the crossover finding nothing under the second
#: search -- a pair on a board with no room for one, as the hybrid escape leaves
#: it. --no-hand: the other order is never offered (what the run does with no
#: in-line legs). --swap-pins: no end-of-run route, coupled or hybrid, while the
#: far end's bare-pad swap vias stand. --no-plain: no coupled route at all under
#: the second search (the legs' ends walled in), so only a hybrid can couple.
DRIVER = r'''
import os, runpy, sys
FAR_X = @FAR_X@
repo = sys.argv[1]
sys.path.insert(0, os.path.join(repo, 'py_router'))
import diff_pair_routing as d
_orig = d._detect_polarity
def _blind(*a, **k):
    p_sign, _need, lc = _orig(*a, **k)
    return p_sign, False, lc
d._detect_polarity = _blind
import diff_pair_custody as c
_measure = c.measure_pair_copper
FORCED, END = set(), []
def _judged(pcb_data, pairs, routed_results, geometry_of):
    out = _measure(pcb_data, pairs, routed_results, geometry_of)
    for name, pair in pairs:
        r = routed_results.get(pair.p_net_id)
        if (r is not None and r.get('hybrid_escape') and name in out
                and (not END or id(r) in FORCED)):
            out[name] = dict(out[name], coupled=False)
    return out
c.measure_pair_copper = _judged
import diff_pair_crossover as x
_try = x.try_crossover
def _none(*a, **k):
    return None if x.second_search_on() else _try(*a, **k)
x.try_crossover = _none
args = sys.argv[2:]
if '--swap-pins' in args:
    # the far end's bare-pad target swap pins the pair: at the end of the run
    # no route is found while its pad vias (at the far pads, x = FAR_X) stand
    args.remove('--swap-pins')
    import diff_pair_loop as dl0
    def _pin(route):
        def _pinned(pcb_data, pair, *a, **k):
            if END and any(
                    v.net_id in (pair.p_net_id, pair.n_net_id) and abs(v.x - FAR_X) < 1e-6
                    for v in pcb_data.vias):
                return {'failed': True, 'iterations': 0}
            return route(pcb_data, pair, *a, **k)
        return _pinned
    dl0.route_diff_pair_with_obstacles = _pin(dl0.route_diff_pair_with_obstacles)
    dl0._route_direct_coupled_middle = _pin(dl0._route_direct_coupled_middle)
if '--no-plain' in args:
    # no coupled route from the legs' ends at the end of the run
    args.remove('--no-plain')
    import diff_pair_loop as dl1
    _plain = dl1.route_diff_pair_with_obstacles
    def _walled(pcb_data, pair, *a, **k):
        if x.second_search_on():
            return {'failed': True, 'iterations': 0}
        return _plain(pcb_data, pair, *a, **k)
    dl1.route_diff_pair_with_obstacles = _walled
    # and the far pads reached on another layer than the legs run on
    import layer_swap_fallback as f1
    _rank = f1.rank_fallback_layers
    f1.rank_fallback_layers = lambda *a, comes_on=None, **k: _rank(*a, **k)
if '--no-hand' in args:
    args.remove('--no-hand')
    try:
        import diff_pair_hand as h
        h.other_hand_legs = lambda *a, **k: []
    except ImportError:
        pass
import json
import diff_pair_loop as dl
_couple = dl.couple_uncoupled_hybrids
def _dumped(state, pairs, *a, **k):
    FORCED.update(id(r) for r in state.routed_results.values()
                  if r is not None and r.get('hybrid_escape'))
    END.append(True)
    n = _couple(state, pairs, *a, **k)
    pcb = state.pcb_data
    with open(os.environ['HAND_BOARD_DUMP'], 'w') as fh:
        json.dump({'segs': [[round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4),
                             round(s.end_y, 4), s.layer, s.net_id] for s in pcb.segments],
                   'vias': [[round(v.x, 4), round(v.y, 4), v.net_id] for v in pcb.vias]}, fh)
    return n
dl.couple_uncoupled_hybrids = _dumped
sys.argv = [os.path.join(repo, 'py_router', 'route_diff.py')] + args
runpy.run_path(sys.argv[0], run_name='__main__')
'''


def _route(td, drv, board, tag, *modes):
    out, js = os.path.join(td, tag + '.kicad_pcb'), os.path.join(td, tag + '.json')
    dump = os.path.join(td, tag + '_board.json')
    r = run_utils.check(PY + [drv, REPO, *modes, board, out, '--nets', 'DH_*', '--layers', *LAYERS,
                              '--track-width', '0.1', '--diff-pair-gap', '0.1', '--clearance', '0.1',
                              '--via-size', '0.3', '--via-drill', '0.15',
                              '--hole-to-hole-clearance', '0.2', '--no-gnd-vias', '--json-out', js],
                        accept=True, env=dict(os.environ, HAND_BOARD_DUMP=dump))
    run_utils.evidence(js)
    run_utils.evidence(out)
    run_utils.evidence(dump)
    with open(js, encoding='utf-8') as fh:
        rep = next((p for p in json.load(fh).get('pair_reports', []) if p.get('pair') == 'DH'), {})
    with open(dump, encoding='utf-8') as fh:
        mem = json.load(fh)
    return r.stdout, rep, out, mem


def _grade(script, board, *args):
    """A grader's output on `board`, whatever its verdict (a grader exits 1 on
    what it finds); a grader that DIED is a broken test, never a verdict."""
    import subprocess
    r = subprocess.run(PY + [os.path.join(REPO, 'py_router', script), board, *args],
                       capture_output=True, text=True, encoding='utf-8', errors='replace',
                       timeout=600)
    out = (r.stdout or '') + (r.stderr or '')
    acc = run_utils._accident(out)
    if acc or r.returncode not in (0, 1):
        raise AssertionError(f'BROKEN TEST: {script} died ({acc or r.returncode}), which grades '
                             f'nothing\n{out[-1200:]}')
    return out


def _copper(path):
    pcb = _parse(path)
    return (sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4),
                    s.layer, round(s.width, 4), pcb.nets[s.net_id].name) for s in pcb.segments),
            sorted((round(v.x, 4), round(v.y, 4), round(v.size, 4), pcb.nets[v.net_id].name)
                   for v in pcb.vias))


def _hands(path):
    """(the hand the pair leaves its in-line end with, the hand its far end
    needs): P's side of the escape at the legs' far ends; P's side of the
    straight line it arrives along at the far end."""
    pcb = _parse(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    pe, ne = _leg_ends(pcb, ids['DH_P']), _leg_ends(pcb, ids['DH_N'])
    leave = _hand(-1.0, 0.0, pe[0] - ne[0], pe[1] - ne[1]) if pe and ne else 0
    arrive = _hand(FAR_X - BX, (FAR_PY + FAR_NY) / 2 - BY, 0.0, FAR_PY - FAR_NY)
    return leave, arrive


def part_b(td):
    print('B. route_diff: a pair left uncoupled by its legs\' hand couples with them in the other order')
    drv = os.path.join(td, 'drv.py')
    with open(drv, 'w', encoding='utf-8') as fh:
        fh.write(DRIVER.replace('@FAR_X@', repr(FAR_X)))
    board = os.path.join(td, 'b.kicad_pcb')
    _pair_board(board)
    leave, arrive = _hands(board)
    if not (leave and arrive and leave != arrive):
        raise AssertionError(f'BROKEN TEST: the board\'s legs do not leave with the wrong hand '
                             f'({leave} vs {arrive}), so this tests nothing')
    out1, rep1, brd1, _mem1 = _route(td, drv, board, 'b1')
    if 'the hybrid escape left it uncoupled' not in out1 or 'DH keeps its hybrid route' not in out1:
        raise AssertionError('BROKEN TEST: the pair did not reach the end-of-run pass as an uncoupled '
                             'hybrid the second search keeps, so this tests nothing\n' + out1[-3000:])
    # Mutation: no other-order try -- the pair ships its uncoupled hybrid
    # with the legs as laid (main before this change).
    check('1. the legs are taken in the other order and the pair couples',
          'in the other order' in out1 and 'COUPLED: DH in place of its uncoupled hybrid' in out1
          and rep1.get('outcome') == 'coupled', f"{rep1.get('outcome')}\n{out1[-2500:]}")
    leave1, arrive1 = _hands(brd1)
    check('1. ...leaving its in-line end with the hand its far end needs', leave1 == arrive1,
          f'{leave1} vs {arrive1}')
    d = _grade('check_drc.py', brd1, '--clearance', '0.1', '--clearance-margin', '0.1')
    check('1. ...DRC clean', 'NO DRC VIOLATIONS FOUND' in d, d[-600:])
    c = _grade('check_connected.py', brd1, '--nets', 'DH_*')
    check('1. ...both nets connected', 'ALL NETS FULLY CONNECTED' in c, c[-600:])
    segs1, _vias1 = _copper(brd1)
    laid = _copper(board)[0]
    # Mutation: no strip of the legs as laid -- both orders ship, shorted.
    left = [s for s in laid if s in segs1 and s[4] == 'In2.Cu']
    check('1. ...the legs as laid are gone from the file', not left, f'{len(left)} left')

    blocked = os.path.join(td, 'c.kicad_pcb')
    _pair_board(blocked, blocker=True)
    out2, rep2, brd2, mem2 = _route(td, drv, blocked, 'b2')
    out3, rep3, brd3, mem3 = _route(td, drv, blocked, 'b3', '--no-hand')
    check('2. the mirrored legs graze another net: the pair keeps its hybrid',
          'not in the other order' in out2 and 'COUPLED: DH' not in out2
          and rep2.get('outcome') == rep3.get('outcome') == 'uncoupled',
          f"{rep2.get('outcome')}/{rep3.get('outcome')}")
    check('2. ...its copper in the file as when the other order is never tried',
          _copper(brd2) == _copper(brd3))
    # Mutation: leave the legs mirrored (or the hybrid lifted) after a refused
    # try -- the board every later pass reads is not the one the file says.
    check('2. ...and on the board in memory, the same copper in the same order', mem2 == mem3,
          f"segs {len(mem2['segs'])} vs {len(mem3['segs'])}, vias {len(mem2['vias'])} vs {len(mem3['vias'])}")

    out4, rep4, brd4, _mem4 = _route(td, drv, board, 'b4', '--swap-pins')
    if 'Bare-pad target swap: DH' not in out4:
        raise AssertionError('BROKEN TEST: route_diff laid no bare-pad target swap at the far end, '
                             'so case 3 tests nothing\n' + out4[-3000:])
    # Mutation: no try without the swap -- the pair keeps its hybrid.
    check('3. where its bare-pad target swap pins the pair, the legs in the other order couple it '
          'to the bare pads', 'without its bare-pad target swap' in out4
          and 'its bare-pad target swap lifted' in out4 and rep4.get('outcome') == 'coupled',
          f"{rep4.get('outcome')}\n{out4[-2500:]}")
    pcb4 = _parse(brd4)
    far = [v for v in pcb4.vias if abs(v.x - FAR_X) < 1e-6 and pcb4.nets[v.net_id].name.startswith('DH_')]
    # Mutation: the lifted swap's vias still written -- they ship unconnected
    # to the route in the far pads.
    check('3. ...the swap\'s pad vias gone from the file', not far, f'{len(far)} left')
    d = _grade('check_drc.py', brd4, '--clearance', '0.1', '--clearance-margin', '0.1')
    check('3. ...DRC clean', 'NO DRC VIOLATIONS FOUND' in d, d[-600:])
    c = _grade('check_connected.py', brd4, '--nets', 'DH_*')
    check('3. ...both nets connected', 'ALL NETS FULLY CONNECTED' in c, c[-600:])

    # (vias cheap, so that the coupled middle with its legs' vias stays: at their price two single lines with fewer come to less)
    out5, rep5, brd5, _mem5 = _route(td, drv, board, 'b5', '--no-plain', '--via-cost', '20')
    if 'DH keeps its hybrid route (no coupled route)' not in out5:
        raise AssertionError('BROKEN TEST: the second search found a coupled route, so case 4 '
                             'tests nothing\n' + out5[-3000:])
    # Mutation: no hybrid in the other order -- the pair keeps its uncoupled
    # hybrid, the legs as laid (main before this change).
    check('4. no coupled route from the legs\' ends in the other order: the hybrid escape from '
          'them couples the pair', 'COUPLED: DH in place of its uncoupled hybrid' in out5
          and rep5.get('outcome') == 'coupled', f"{rep5.get('outcome')}\n{out5[-2500:]}")
    leave5, arrive5 = _hands(brd5)
    check('4. ...leaving its in-line end with the hand its far end needs', leave5 == arrive5,
          f'{leave5} vs {arrive5}')
    d = _grade('check_drc.py', brd5, '--clearance', '0.1', '--clearance-margin', '0.1')
    check('4. ...DRC clean', 'NO DRC VIOLATIONS FOUND' in d, d[-600:])
    c = _grade('check_connected.py', brd5, '--nets', 'DH_*')
    check('4. ...both nets connected', 'ALL NETS FULLY CONNECTED' in c, c[-600:])
    segs5, _vias5 = _copper(brd5)
    left = [s for s in laid if s in segs5 and s[4] == 'In2.Cu']
    check('4. ...the legs as laid are gone from the file', not left, f'{len(left)} left')


def main():
    td = tempfile.mkdtemp(prefix='t1055h_')
    try:
        part_b(td)
        part_a(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'\nFAILED {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('\nALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
