#!/usr/bin/env python3
"""A piece-by-piece restore test scans the copper near the whole net, found
once, and refuses exactly the pieces a scan of the whole board refuses.

A failed plane tap puts each net it ripped back piece by piece
(`repair_planes._tap_pad_with_ripup`), one `_saved_route_collides` call per
segment and via, and each call scanned every segment and via of the board.
`restore_candidates` finds the foreign copper the test of ANY piece of the
net can reach (the box of the whole net, grown by its widest reach), and the
pieces are tested against that list (`near=`).

Checks, on random boards (mixed widths, via sizes and drills, per-pair
clearances, hole-to-hole floors, several own nets):
  1. every piece names the same colliders, in the same order, over `near`
     as over the board, with first_only on and off, with and without a
     config;
  2. the candidates do drop copper (the check is not the identity), and
     pieces do collide;
  3. a foreign via held off a restored via only by the hole-to-hole floor
     (past its copper reach) is a candidate and refuses the via;
  4. a foreign via just inside the copper reach of the net's outermost piece
     is a candidate and refuses it.

    python3 tests/test_restore_candidates_near.py
"""
import os
import random
import sys
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
import rip_up_reroute as rur  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
OWN = [7, 8]
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


class _Cfg:
    def __init__(self, rng):
        self.maxc = 0.4
        self.hole_to_hole_clearance = rng.choice([0.0, 0.25, 0.5])
        self.hole_rules = None
        self.vals = {}

    def pair_clearance_inert(self):
        return False

    def max_pair_clearance(self, base=None):
        return max(self.maxc, base or 0)

    def pair_clearance(self, a, b, layer, kind='layer', base=None):
        k = (a, b, layer, kind)
        if k not in self.vals:
            self.vals[k] = random.Random(repr(k)).uniform(base, self.maxc)
        return self.vals[k]


def _seg(rng, net, span, x0=0.0):
    x, y = x0 + rng.uniform(0, span), rng.uniform(0, span)
    L = rng.choice([0.0, 0.3, 2, 6])
    return NS(start_x=x, start_y=y, end_x=x + rng.uniform(-L, L), end_y=y + rng.uniform(-L, L),
              width=rng.choice([0.1, 0.2, 0.5, 2.0]), layer=rng.choice(LAYERS), net_id=net)


def _via(rng, net, span, x0=0.0):
    s = rng.choice([0.4, 0.6, 1.0])
    return NS(x=x0 + rng.uniform(0, span), y=rng.uniform(0, span), size=s,
              drill=s * rng.choice([0.5, 0.6]), net_id=net)


def _hits(piece, pcb, clr, first_only, cfg, near=None):
    return [(k, id(o)) for k, o in
            rur._saved_route_colliders(piece, pcb, OWN, clr, first_only, cfg, near=near)]


same, pieces, colliding, dropped = True, 0, 0, 0
for trial in range(300):
    rng = random.Random(trial)
    span = rng.choice([10, 30])
    # the board is wider than the net, so the net's box leaves copper out
    pcb = NS(segments=[_seg(rng, rng.randint(0, 20), 4 * span) for _ in range(rng.randint(50, 400))],
             vias=[_via(rng, rng.randint(0, 20), 4 * span) for _ in range(rng.randint(10, 100))])
    net = rng.choice(OWN)
    saved = {'new_segments': [_seg(rng, net, span, x0=span) for _ in range(rng.randint(1, 15))],
             'new_vias': [_via(rng, net, span, x0=span) for _ in range(rng.randint(0, 5))]}
    clr = rng.choice([0.1, 0.2, 0.3])
    for use_cfg in (False, True):
        cfg = _Cfg(random.Random(trial)) if use_cfg else None
        near = rur.restore_candidates(saved, pcb, OWN, clr, config=cfg)
        dropped += len(pcb.segments) + len(pcb.vias) - len(near[0]) - len(near[1])
        pieces_of = ([{'new_segments': [s], 'new_vias': []} for s in saved['new_segments']]
                     + [{'new_segments': [], 'new_vias': [v]} for v in saved['new_vias']])
        for piece in pieces_of:
            for first_only in (False, True):
                full = _hits(piece, pcb, clr, first_only, cfg)
                got = _hits(piece, pcb, clr, first_only, cfg, near=near)
                pieces += 1
                colliding += bool(full)
                if got != full:
                    same = False
                    print(f'  trial {trial} cfg={use_cfg} first_only={first_only}: '
                          f'{len(got)} colliders over near, {len(full)} over the board')
                    break
            if not same:
                break
        if not same:
            break
    if not same:
        break
ok('1: every piece names the same colliders over the candidates as over the board', same)
ok('2: the candidates drop copper, and pieces do collide',
   dropped > 50000 and colliding > pieces // 10,
   f'{dropped} rows dropped, {colliding}/{pieces} piece tests collide')


class _H2H:
    """No pair or layer rule; only a hole-to-hole floor."""
    hole_to_hole_clearance = 1.0
    hole_rules = None

    def pair_clearance_inert(self):
        return True


# 3: a restored via at x=0 and a foreign via at x=1.0: copper reach 0.2 + 0.2
# + 0.1 = 0.5 misses it, the drills (0.2 + 0.2 + 1.0 = 1.4) do not
v = NS(x=0.0, y=0.0, size=0.4, drill=0.4, net_id=7)
far = NS(x=1.0, y=0.0, size=0.4, drill=0.4, net_id=3)
board = NS(segments=[], vias=[far])
saved = {'new_segments': [NS(start_x=-3.0, start_y=0.0, end_x=-1.0, end_y=0.0, width=0.2,
                             layer='F.Cu', net_id=7)],
         'new_vias': [v]}
near = rur.restore_candidates(saved, board, OWN, 0.1, config=_H2H())
ok('3a: a foreign via in reach of the hole-to-hole floor alone is a candidate',
   near[1] == [far], f'{near}')
piece = {'new_segments': [], 'new_vias': [v]}
ok('3b: ...and refuses the via over the candidates as over the board',
   rur._saved_route_collides(piece, board, OWN, 0.1, config=_H2H(), near=near)
   and rur._saved_route_collides(piece, board, OWN, 0.1, config=_H2H()))

# 4: the net's outermost piece, a via, and a foreign via just inside the
# copper threshold of it (0.2 + 0.2 + 0.1 apart, less a hair): the box of the
# net reaches no further than that piece needs
edge = NS(x=0.2 + 0.2 + 0.1 - 1e-4, y=0.0, size=0.4, drill=0.2, net_id=3)
board = NS(segments=[], vias=[edge])
saved = {'new_segments': [NS(start_x=-3.0, start_y=0.0, end_x=-1.0, end_y=0.0, width=0.2,
                             layer='F.Cu', net_id=7)],
         'new_vias': [NS(x=0.0, y=0.0, size=0.4, drill=0.2, net_id=7)]}
near = rur.restore_candidates(saved, board, OWN, 0.1)
piece = {'new_segments': [], 'new_vias': saved['new_vias']}
ok('4: a foreign via just inside the outermost piece\'s reach is a candidate, '
   'and refuses it as over the board',
   near[1] == [edge]
   and rur._saved_route_collides(piece, board, OWN, 0.1, near=near)
   and rur._saved_route_collides(piece, board, OWN, 0.1), f'{near}')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
