#!/usr/bin/env python3
"""The router rounds end on want of progress, counted of the rounds that lay the group again, and a way route.py
reworked no longer ends them (awx/route_bus.py: router_rounds_end, take_up_found; _router_step).

  python3 tests/test_622_router_rounds_end.py

After a group's lanes are laid the step routes its leftovers and router buses with route.py, a round at a time, each
round reserving first the nets the round before left open, and laying the group again where the lanes took their ways.
The rounds ended only when a round taught nothing new, or when a run gave no verdict. Every round opened other nets,
and the rounds ran until nearly every router net had been reserved: eight rounds, the five after the one that stood each
worse than it and each laying the group again, over an hour of route.py and of the group's lays. Where they ended
sooner it was by accident: a way kept for a round that route.py had reworked could not be taken up whole, and that ended
the rounds. A round that only routes is a few minutes, and on another run the fourth of four such rounds was the best.

1. router_rounds_end: the rounds end once two rounds in a row THAT LAID THE GROUP AGAIN are no better than the best --
   the lanes' own limit (whole_route.PATIENCE) -- and the best stands; a round alike the best is no better; a better
   round, of either kind, starts the count again; a round that only routes neither counts nor starts it again, also
   between two that lay the group again; a single round ends nothing and stands;
2. ...on three recorded runs' keys (router_round_key's tuples) and lays: the one of eight rounds ends after its fifth,
   the third standing as it did; the one of three is not ended by the count, the first standing as it did; the one of
   four rounds that only route runs all four, the fourth standing as it did;
3. take_up_found: a way's piece route.py reworked is named, not found; every other piece is taken up and nothing stops
   (kept_ways.take_up alone stops -- the guard); where every piece is found, it takes them all up and names none;
4. _router_step: the round's take-up is take_up_found and draws no `mute` (which ends the rounds); the loop asks
   router_rounds_end after every round, with each round's lay recorded (`laid_again`).
"""
import ast
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')
if not os.path.isfile(BOARD):
    raise SystemExit(f'BROKEN TEST: no board {BOARD}')

import kept_ways as kw  # noqa: E402
import route_bus as rb  # noqa: E402
import whole_route as wr  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from kicad_writer import add_tracks_and_vias_to_pcb, remove_segments_from_content  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))
    if not ok:
        BAD.append(what)


def board(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def lays(spec):
    """the rounds' lays from a spec, one character a round: 'L' a round that laid the group again, '.' one that only
    routed"""
    return [c == 'L' for c in spec]


def end(keys, spec):
    return rb.router_rounds_end(keys, lays(spec))


def walk(keys, spec):
    """the round after which router_rounds_end first ends the rounds, and the round that stands then (None, the
    standing round, where it never does)"""
    for n in range(1, len(keys) + 1):
        e, stands = rb.router_rounds_end(keys[:n], lays(spec)[:n])
        if e:
            return n, stands
    return None, rb.router_rounds_end(keys, lays(spec))[1]


# ---- 1 the stop decision
check('1. its limit is the lanes\' own (whole_route.PATIENCE), and that is two', wr.PATIENCE == 2, wr.PATIENCE)
check('1. a single round ends nothing and stands', end([(5, 0, 0)], '.') == (False, 1), end([(5, 0, 0)], '.'))
check('1. one round no better than the best ends nothing', end([5, 6], '.L') == (False, 1), end([5, 6], '.L'))
check('1. two rounds in a row that laid the group again, no better than the best, end the rounds, the best standing',
      end([5, 6, 7], '.LL') == (True, 1), end([5, 6, 7], '.LL'))
check('1. a round alike the best is no better: two of them end the rounds, the earliest standing',
      end([5, 5, 5], '.LL') == (True, 1), end([5, 5, 5], '.LL'))
check('1. two rounds that only route, no better, end nothing', end([5, 6, 7], '...') == (False, 1),
      end([5, 6, 7], '...'))
check('1. ...nor one of each', end([5, 6, 7], '.L.') == (False, 1) and end([5, 6, 7], '..L') == (False, 1))
check('1. rounds that only route, between two that lay the group again, neither count nor start the count again',
      walk([5, 6, 7, 8, 9], '.L..L') == (5, 1), walk([5, 6, 7, 8, 9], '.L..L'))
check('1. a better round starts the count again', end([5, 6, 4, 7], '.LLL') == (False, 3), end([5, 6, 4, 7], '.LLL'))
check('1. ...a better round that only routes too: the round before it that laid the group again no longer counts',
      walk([5, 6, 7, 4, 8], '.L..L') == (None, 4) and walk([5, 6, 7, 4, 8, 9], '.L..LL') == (6, 4),
      (walk([5, 6, 7, 4, 8], '.L..L'), walk([5, 6, 7, 4, 8, 9], '.L..LL')))
check('1. ...and two that laid the group again, no better after it, end them, it standing',
      end([5, 6, 4, 7, 4], '.LLLL') == (True, 3), end([5, 6, 4, 7, 4], '.LLLL'))
check('1. two no better that are not in a row end nothing', walk([5, 6, 4, 7, 3, 8], '.LLLLL') == (None, 5),
      walk([5, 6, 4, 7, 3, 8], '.LLLLL'))
check('1. the keys are router_round_key\'s tuples, read in its order (open, then violations, then walls)',
      end([(9, 0, 7), (9, 1, 0), (10, 0, 0)], '.LL') == (True, 1)
      and end([(9, 0, 7), (9, 0, 6), (10, 0, 0)], '.LL') == (False, 2))

# ---- 2 three recorded runs' keys and lays
long_run = [(20, 0, 2), (20, 0, 2), (17, 0, 7), (25, 0, 6), (41, 0, 2), (40, 0, 1), (38, 0, 0), (36, 0, 1)]
check('2. a run of eight rounds, the last six laying the group again, ends after its fifth, its third standing as it '
      'stood after all eight', walk(long_run, '..LLLLLL') == (5, 3) and end(long_run, '..LLLLLL')[1] == 3,
      walk(long_run, '..LLLLLL'))
short_run = [(16, 0, 2), (28, 0, 3), (22, 8, 0)]
check('2. a run of three rounds, the second laying the group again, is not ended by the count, its first standing as '
      'it stood', walk(short_run, '.L.') == (None, 1), walk(short_run, '.L.'))
cheap_run = [(6, 0, 1), (13, 0, 1), (6, 0, 1), (5, 0, 0)]
check('2. a run of four rounds that only route runs all four, its fourth standing as it stood',
      walk(cheap_run, '....') == (None, 4), walk(cheap_run, '....'))

# ---- 3 the ways kept for a round taken up from its board
pcb0 = board(BOARD)
name = next(n.name for n in pcb0.nets.values() if n.name and n.pads)
nid = next(i for i, n in pcb0.nets.items() if n.name == name)
ids = {i: n.name for i, n in pcb0.nets.items()}


def T(x1, y1, x2, y2, w, layer='F.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': w, 'layer': layer, 'net_id': nid}


def V(x, y, size):
    return {'x': x, 'y': y, 'size': size, 'drill': 0.15, 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid}


way = {'ball': name, 'net': name, 'net_id': nid, 'length': 2.0,
       'tracks': [T(30.0, 30.5, 30.4, 30.9, 0.0762), T(30.4, 30.9, 32.0, 30.9, 0.0762, 'In2.Cu')],
       'vias': [V(30.4, 30.9, 0.25)]}
moved = T(30.4, 30.9, 32.0, 30.9, 0.0762, 'In2.Cu')
with tempfile.TemporaryDirectory() as td:
    wb = os.path.join(td, 'r2_ways_kept.kicad_pcb')     # (the lay with the way kept on it)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        kw.write(BOARD, wb, [way])
    # (route.py's board: the way's In2.Cu piece reworked -- taken up and laid again a little off where it was)
    laid = os.path.join(td, 'r2.kicad_pcb')
    with open(wb, encoding='utf-8') as f:
        txt, n_rm = remove_segments_from_content(
            f.read(), [type('S', (), dict(start_x=30.4, start_y=30.9, end_x=32.0, end_y=30.9, layer='In2.Cu',
                                          net_id=nid, width=0.0762))()], net_id_to_name=ids, match_width=True)
    with open(laid, 'w', encoding='utf-8') as f:
        f.write(txt)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        add_tracks_and_vias_to_pcb(laid, laid, [T(30.4, 30.9, 32.0, 31.0, 0.0762, 'In2.Cu')], [], [],
                                   net_id_to_name=ids)
    if n_rm != 1 or len(board(laid).segments) != len(pcb0.segments) + 2:
        raise SystemExit('BROKEN TEST: the reworked board is not the way with one piece moved')
    guard = os.path.join(td, 'guard.kicad_pcb')
    shutil.copyfile(laid, guard)
    try:
        kw.take_up(guard, kw.ways_file(wb))
        stopped = False
    except SystemExit:
        stopped = True
    check('3. guard: kept_ways.take_up alone stops on the reworked piece (what ended the rounds)', stopped)
    gone = rb.take_up_found(laid, kw.ways_file(wb))
    check('3. take_up_found names the reworked piece, not found, and nothing stops',
          gone == [dict(way=name, net=name, layer='In2.Cu', start=[30.4, 30.9], end=[32.0, 30.9])], gone)
    pl = board(laid)
    check('3. ...every other piece is taken up: the board holds its own copper and route.py\'s piece alone',
          len(pl.segments) == len(pcb0.segments) + 1 and len(pl.vias) == len(pcb0.vias)
          and any(s.layer == 'In2.Cu' and abs(s.end_y - 31.0) < 1e-6 for s in pl.segments),
          (len(pcb0.segments), len(pl.segments), len(pcb0.vias), len(pl.vias)))
    check('3. ...and the line names it', rb.piece_said(gone[0]) == f'{name} In2.Cu (30.400, 30.900)-(32.000, 30.900)'
          if gone else False, gone and rb.piece_said(gone[0]))
    whole = os.path.join(td, 'r3.kicad_pcb')
    shutil.copyfile(wb, whole)
    gone2 = rb.take_up_found(whole, kw.ways_file(wb))
    pw = board(whole)
    check('3. every piece found: all taken up, none named',
          gone2 == [] and len(pw.segments) == len(pcb0.segments) and len(pw.vias) == len(pcb0.vias),
          (gone2, len(pw.segments), len(pw.vias)))

# ---- 4 the loop
tree = ast.parse(open(os.path.join(ROOT, 'awx', 'route_bus.py'), encoding='utf-8').read())
step = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == '_router_step')
attempt = next(n for n in ast.walk(step) if isinstance(n, ast.FunctionDef) and n.name == 'attempt')
names_in = {n.id for n in ast.walk(attempt) if isinstance(n, ast.Name)}
calls_in = {n.func.id for n in ast.walk(attempt) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
check('4. the round\'s take-up is take_up_found and draws no mute (a mute ends the rounds)',
      'take_up_found' in calls_in and 'mute' not in names_in, (sorted(calls_in), 'mute' in names_in))
loop = next(n for n in ast.walk(step) if isinstance(n, ast.While))
asks = {n.func.id for n in ast.walk(loop) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
check('4. the loop asks router_rounds_end after its rounds', 'router_rounds_end' in asks, sorted(asks))
said_fn = next(n for n in ast.walk(step) if isinstance(n, ast.FunctionDef) and n.name == 'said')
rec_keys = {k.arg for n in ast.walk(said_fn) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'dict'
            for k in n.keywords}
check('4. each round\'s record says whether it laid the group again', 'laid_again' in rec_keys, sorted(rec_keys))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
