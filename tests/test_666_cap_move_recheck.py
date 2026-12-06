#!/usr/bin/env python3
"""#666: a queued cap move is checked again at the sequence point that
applies it (net_rescue.recheck_cap_moves), against the board as it now is.

A rescue verifies a cap move when it queues it, and the run goes on: a net
routed after that knows nothing of the cap's new place and may lay copper
there. Applied as queued, a decoupling cap landed on a supply track and on
another net's via laid since, and the board shipped shorted. Now:

  1. a queued place nothing has come to since is kept exactly;
  2. a queued place a via has taken since moves to the nearest legal one;
  3. a cap with no legal place left is not moved, and is marked refused;
  4. a TILTED neighbour pad (a part at 45 degrees) is tested edge to edge,
     as check_drc grades it: its board-space size is no box of it, and the
     box test passed a cap's pad into the neighbour's clearance -- and a
     cap pad whose outline is in board coordinates (chamfered, custom) is
     tested where it would go, not where it stands;
  5. a queued move leaves the cap where it stands in the model until a
     sequence point applies it (net_rescue.queue_cap_moves): mirrored at
     the queue, a move dropped, refused, or rolled back with a plane tap's
     transaction (repair_planes._BoardState) left the model's cap where the
     file's is not.

    python3 tests/test_666_cap_move_recheck.py
"""
import math
import os
import sys
from types import SimpleNamespace as NS

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from kicad_parser import BoardInfo, Net                   # noqa: E402
from routing_config import GridRouteConfig                # noqa: E402
from synth import make_pad, make_via, make_pcb            # noqa: E402

CAP_A, CAP_B, FOREIGN = 5, 6, 99
FAILED = []


def check(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}" + (f' -- {detail}' if detail and not cond else ''))
    if not cond:
        FAILED.append(label)


def cfg():
    return GridRouteConfig(clearance=0.2, track_width=0.2, via_size=0.6, via_drill=0.3,
                           layers=['F.Cu', 'B.Cu'], grid_step=0.05)


def cap():
    pads = [make_pad(CAP_A, -0.5, 0.0, ref='C1', num='1'), make_pad(CAP_B, 0.5, 0.0, ref='C1', num='2')]
    return NS(reference='C1', x=0.0, y=0.0, rotation=0.0, pads=pads, locked=False)


def board(c, vias=(), others=None, bounds=None):
    fps = {'C1': c}
    fps.update(others or {})
    return make_pcb(vias=list(vias), footprints=fps,
                    board_info=BoardInfo(layers={}, board_bounds=bounds, copper_layers=['F.Cu', 'B.Cu']),
                    nets={CAP_A: Net(CAP_A, '/A'), CAP_B: Net(CAP_B, '/B'), FOREIGN: Net(FOREIGN, '/F')})


def move(x, y):
    return {'reference': 'C1', 'new_x': x, 'new_y': y}


def recheck(pcb, mv):
    from net_rescue import recheck_cap_moves
    logs = []
    kept = recheck_cap_moves(pcb, [mv], cfg(), log=logs.append)
    return kept, logs


def main():
    print('1. a place nothing has come to since is kept:')
    kept, _ = recheck(board(cap()), move(0.0, 2.0))
    check('the move is kept', len(kept) == 1)
    check('...at the place queued', kept and (kept[0]['new_x'], kept[0]['new_y']) == (0.0, 2.0),
          f"{kept and (kept[0]['new_x'], kept[0]['new_y'])}")

    print('2. a place a via has taken since moves to the nearest legal one:')
    via = make_via(0.5, 2.0, net_id=FOREIGN, size=0.6)
    kept, logs = recheck(board(cap(), vias=[via]), move(0.0, 2.0))
    check('the move is kept', len(kept) == 1)
    if kept:
        nx, ny = kept[0]['new_x'], kept[0]['new_y']
        check('...somewhere else', (nx, ny) != (0.0, 2.0), f'({nx}, {ny})')
        # the moved pad 2 (at nx + 0.5) clears the via by the clearance: gap of a 0.5 box to a 0.3-radius disc
        gx = max(abs(nx + 0.5 - 0.5) - 0.25, 0.0)
        gy = max(abs(ny - 2.0) - 0.25, 0.0)
        check('...clear of the via by the clearance', math.hypot(gx, gy) - 0.3 >= 0.2 - 1e-9,
              f'gap {math.hypot(gx, gy) - 0.3:.3f}')
        check('...and said so', any('taken by copper laid since' in s for s in logs), f'{logs}')

    print('3. no legal place left: not moved, marked refused:')
    # a board whose edge allows the cap at the queued place alone (each pad 0.55 inside the bounds)
    bounds = (-1.05, 1.45 - 1e-9, 1.05, 2.55 + 1e-9)
    mv = move(0.0, 2.0)
    kept, logs = recheck(board(cap(), vias=[via], bounds=bounds), mv)
    check('the move is dropped', kept == [], f'{kept}')
    check("...marked '_666_done' refused", mv.get('_666_done') == 'refused', f"{mv.get('_666_done')}")
    check('...and said so', any('NOT moved' in s for s in logs), f'{logs}')

    print('4. a tilted neighbour pad is tested edge to edge:')
    # a 1.0 x 0.2 pad at 45 degrees, 0.6 mm above the queued place: its box (0.1 tall) clears the cap's pads by
    # 0.25, its copper comes within the clearance of pad 2
    tilted = make_pad(FOREIGN, 0.0, 2.6, ref='U7', size_x=1.0, size_y=0.2, rect_rotation=45.0)
    u7 = NS(reference='U7', x=0.0, y=2.6, rotation=45.0, pads=[tilted], locked=False)
    pcb = board(cap(), others={'U7': u7})
    from check_drc import check_pad_pad_overlap

    def violates(nx, ny):
        return [p.pad_number for p in cap().pads
                if check_pad_pad_overlap(make_pad(p.net_id, p.global_x + nx, p.global_y + ny, ref='C1'),
                                         tilted, 0.2, ['F.Cu', 'B.Cu'], clearance_margin=0.0)[0]]
    check('(the queued place is a real violation by check_drc)', violates(0.0, 2.0) == ['1'],
          f'{violates(0.0, 2.0)}')
    # ...and one the box test passes: pad 1's box and the neighbour's box are 0.25 apart in y
    gy = abs(2.0 - 2.6) - (0.5 / 2 + 0.2 / 2)
    check('(the box test passes it: 0.25 apart)', gy >= 0.2, f'{gy:.3f}')
    kept, _ = recheck(pcb, move(0.0, 2.0))
    if kept:
        nx, ny = kept[0]['new_x'], kept[0]['new_y']
        check('the cap does not stay at the queued place', (nx, ny) != (0.0, 2.0), f'({nx}, {ny})')
        bad = violates(nx, ny)
        check('...and where it goes, check_drc finds no clearance violation', not bad, f'pads {bad}')
    else:
        check('the cap is not moved into the violation', True)

    print("4b. ...and a cap whose pads carry an outline in board coordinates (a chamfered pad) is tested where it goes:")
    def square(cx, cy, h=0.25):
        return [[(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]]
    cp = NS(reference='C1', x=0.0, y=0.0, rotation=0.0, locked=False,
            pads=[make_pad(CAP_A, -0.5, 0.0, ref='C1', num='1', polygons=square(-0.5, 0.0)),
                  make_pad(CAP_B, 0.5, 0.0, ref='C1', num='2', polygons=square(0.5, 0.0))])
    kept, _ = recheck(board(cp, others={'U7': u7}), move(0.0, 2.0))
    if kept:
        nx, ny = kept[0]['new_x'], kept[0]['new_y']
        check('the cap does not stay at the queued place', (nx, ny) != (0.0, 2.0), f'({nx}, {ny})')
        bad = [p.pad_number for p in cp.pads
               if check_pad_pad_overlap(make_pad(p.net_id, p.global_x + nx, p.global_y + ny, ref='C1',
                                                 polygons=square(p.global_x + nx, p.global_y + ny)),
                                        tilted, 0.2, ['F.Cu', 'B.Cu'], clearance_margin=0.0)[0]]
        check('...and where it goes, check_drc finds no clearance violation', not bad, f'pads {bad}')
    else:
        check('the cap is not moved into the violation', True)

    print('5. a queued move leaves the cap where it stands until it is applied:')
    # (the rescue's queue, net_rescue.queue_cap_moves, inside a plane tap's transaction -- the reconnect sub-run
    # runs the rescue -- and the transaction undone, repair_planes._BoardState)
    from net_rescue import queue_cap_moves
    from repair_planes import _BoardState
    c = cap()
    pcb = board(c)
    escape = make_via(0.5, 0.0, net_id=FOREIGN, size=0.6)    # the escape via on pad 2 the move makes room for
    mv = move(0.0, 2.0)
    was = _BoardState(pcb)
    logs = []
    queue_cap_moves(pcb, [{'new_segments': [], 'new_vias': [escape], 'cap_moves': [mv]}], cfg(), log=logs.append)
    poses = lambda: (c.x, c.y, [(p.global_x, p.global_y) for p in c.pads])  # noqa: E731
    check('the move is queued', getattr(pcb, '_pending_cap_moves', None) == [mv], f'{logs}')
    check('...and the cap is where it stands in the model, as in the file', poses() == (0.0, 0.0, [(-0.5, 0.0),
                                                                                              (0.5, 0.0)]),
          f'{poses()}')
    was.restore()
    check('the transaction undone: the queue is as it was', not getattr(pcb, '_pending_cap_moves', None),
          f"{getattr(pcb, '_pending_cap_moves', None)}")
    check('...and so is the cap', poses() == (0.0, 0.0, [(-0.5, 0.0), (0.5, 0.0)]), f'{poses()}')

    if FAILED:
        print(f'{len(FAILED)} FAILED: ' + '; '.join(FAILED))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
