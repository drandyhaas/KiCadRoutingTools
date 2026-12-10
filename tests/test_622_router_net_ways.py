#!/usr/bin/env python3
"""A net the router buses' routes leave no way is a lesson for the next round, as a ball they wall in is
(awx/route_bus.py: router_lessons, way_record; _router_step's boxed_ways).

  python3 tests/test_622_router_net_ways.py

After a group's lanes are laid the step routes its leftovers and router buses with route.py, a round at a time. The
route step's own plan is asked of every round's board, and a net it has no way for there that it had one for on the
group's lay counted in the round's key -- but the rounds went on only for a router net left open or a ball walled in.
A round that connected every router net and left another signal no way ended them, and stood: a pair's last hops
stood a via on the site and the inner layer a ball's surface stub leaves by, and that net shipped open past the
protected routes. Now that net's way on the lay is kept for the next round, route.py routes round it, and it is taken
up after.

1. router_lessons: a round with every router net connected and no ball walled in that left a net no way teaches the
   next round that net -- the rounds go on (before, nothing was learnt and they ended);
2. ...once: a net a round sought a way for is not asked again, and with nothing else to learn the rounds end;
3. the open router nets and the walled balls are taught as before: not a net reserved first or kept on the field,
   not a ball a way out was sought for;
4. way_record: of a net's copper on a routed board, only what the board it was routed from does not have -- its
   tracks at their own widths, its vias at their own sizes; None for a net given nothing new, or no net of the board;
5. kept_ways lays the record on the board it was found on and takes exactly it up again: the copper what it was.
"""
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
from kicad_parser import parse_kicad_pcb  # noqa: E402
from kicad_writer import add_tracks_and_vias_to_pcb  # noqa: E402
from coherent_nets import net_keys  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))
    if not ok:
        BAD.append(what)


def board(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


# ---- 1..3 what a round teaches the next
done = {'open': [], 'made_walls': [], 'boxed': ['S1']}
new, walls, boxed = rb.router_lessons(done, [], [], set(), set())
check('1. a round that connected every router net, walled no ball in and left a net no way teaches that net',
      (new, walls, boxed) == ([], [], ['S1']), (new, walls, boxed))
check('1. ...so the rounds go on (the loop ends only where all three are empty)', bool(new or walls or boxed))
new, walls, boxed = rb.router_lessons(done, [], [], set(), {'S1'})
check('2. a net a way was sought for already is not asked again: nothing to learn, the rounds end',
      (new, walls, boxed) == ([], [], []), (new, walls, boxed))
new, walls, boxed = rb.router_lessons({'open': ['R1', 'R2', 'R3'], 'made_walls': ['U1.A1', 'U1.B2'],
                                       'boxed': ['S1', 'S2']}, ['R1'], ['R2'], {'U1.A1'}, {'S2'})
check('3. an open router net neither reserved first nor kept on the field, a walled ball no way was sought for, a '
      'net left no way none was sought for', (new, walls, boxed) == (['R3'], ['U1.B2'], ['S1']), (new, walls, boxed))
check('3. a round record with no boxed key (none asked) teaches what it did before',
      rb.router_lessons({'open': ['R1'], 'made_walls': []}, [], [], set(), set()) == (['R1'], [], []))

# ---- 4..5 a net's way recorded and laid, then taken up
pcb0 = board(BOARD)
name = next(n.name for n in pcb0.nets.values() if n.name and n.pads)
nid = next(i for i, n in pcb0.nets.items() if n.name == name)
other = next(n.name for n in pcb0.nets.values() if n.name and n.name != name)
ids = {i: n.name for i, n in pcb0.nets.items()}


def T(x1, y1, x2, y2, w, layer='F.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': w, 'layer': layer, 'net_id': nid}


def V(x, y, size):
    return {'x': x, 'y': y, 'size': size, 'drill': 0.15, 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid}


with tempfile.TemporaryDirectory() as td:
    base = os.path.join(td, 'lay.kicad_pcb')           # (the lay: the net with a stub of its own already)
    routed = os.path.join(td, 'routed.kicad_pcb')      # (route.py's board: the stub and the way from it)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        add_tracks_and_vias_to_pcb(BOARD, base, [T(30.0, 30.0, 30.0, 30.5, 0.0762)], [], [], net_id_to_name=ids)
        add_tracks_and_vias_to_pcb(base, routed, [T(30.0, 30.5, 30.4, 30.9, 0.0762), T(30.4, 30.9, 32.0, 30.9, 0.0762,
                                                                                         'In2.Cu')],
                                   [V(30.4, 30.9, 0.25)], [], net_id_to_name=ids)
    pb, pr = board(base), board(routed)
    w = rb.way_record(pb, pr, name)
    got_t = sorted((t['layer'], t['start'], t['end'], t['width']) for t in (w or {}).get('tracks') or ())
    check('4. the way: the tracks the routed board has and the lay does not, at their own widths',
          got_t == sorted([('F.Cu', (30.0, 30.5), (30.4, 30.9), 0.0762), ('In2.Cu', (30.4, 30.9), (32.0, 30.9), 0.0762)]),
          got_t)
    check('4. ...its via at its own size, the net named',
          w is not None and [(v['x'], v['y'], v['size']) for v in w['vias']] == [(30.4, 30.9, 0.25)]
          and w['net'] == name and w['net_id'] == nid, w and w['vias'])
    check('4. ...not the stub the lay had', all(t['start'] != (30.0, 30.0) for t in (w or {}).get('tracks') or ()))
    check('4. a net given nothing new has no way, nor a name no net of the board has',
          rb.way_record(pb, pr, other) is None and rb.way_record(pb, pr, '__no such net__') is None)
    # 5. laid as the next round lays it (with_ways: kept_ways.write on the lay), and taken up again from its board
    wb = os.path.join(td, 'r2_ways_kept.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        kw.write(base, wb, [w])
    pw = board(wb)
    check('5. the lay with the way on it: its copper and the way\'s',
          len(pw.segments) == len(pb.segments) + 2 and len(pw.vias) == len(pb.vias) + 1,
          (len(pb.segments), len(pw.segments), len(pb.vias), len(pw.vias)))
    laid = os.path.join(td, 'r2.kicad_pcb')
    shutil.copyfile(wb, laid)
    n_up = kw.take_up(laid, kw.ways_file(wb))
    keys = set(net_keys(pcb0).values())
    check('5. ...and exactly the way taken up again: the board\'s copper what the lay\'s was',
          n_up == 3 and not rb.changed_nets(base, laid, keys), (n_up, rb.changed_nets(base, laid, keys)))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
