#!/usr/bin/env python3
"""A net tie's contact is let pass where KiCad lets it pass, and nowhere else.

A track of a tied net may touch the partner's pad where the CONTACT lies on the
net's own pad (DRC_ENGINE::IsNetTieExclusion). Where the contact lies is KiCad's
to say, and it depends on the partner's shape: on the edge of a polygon (a
rectangle, however turned), on the track's centre line at a circle, an oval and a
rounded rectangle; an end of the track in the pad is the contact itself, and a
track right across it is a short. It may lie 0.5 um off the own pad. We took the
edge of the bounding rectangle for every shape, and 11 um: a track 3 um off its
own pad passed the gate of the routing step and our own check, and was a short to
KiCad.

  1. Each row below is a track laid at a tie and what kicad-cli 10.0.6 said of it.
     What KiCad reports is never let pass; what lands on the own pad is.
  2. The map a tied net is routed on: a cell whose contact with a rectangle lies 3
     um off the own pad is shut, the one straight at the pad open. And from the
     cell of the own pad's middle, where a search begins, there is a way out for a
     track as wide as the pad: every cell about it was shut where the track's
     copper, not the contact, came to lie off the own pad, and the net stayed open.
  3. So at every tie: eight shapes that boards carry, turned, and shifted against
     the grid: a search of each net, begun where the search begins, gets out.
  4. Beside, not touching: a track that passes a round partner 0.056 mm off it and
     never touches the tie is an ordinary clearance to KiCad (rows in 1). KiCad
     asks where the whole track comes nearest to such a pad, which no cell of the
     map can say, so past it a cell is open on the net's own pad only: the track
     touches there, or keeps its clearance.

    python3 tests/test_net_tie_contact.py
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import check_drc as D                                                                         # noqa: E402
from kicad_parser import parse_kicad_pcb                                                     # noqa: E402

FAILS = []
SHAPE = {'circle': 'circle (at 0 0) (size 1 1)', 'rect': 'rect (at 0 0) (size 1 1)', 'oval': 'oval (at 0 0) (size 1 0.6)',
         'roundrect': 'roundrect (at 0 0) (size 1 1) (roundrect_rratio 0.25)', 'turned': 'rect (at 0 0 45) (size 1 1)',
         'small': 'rect (at 0 0) (size 0.2 0.4)'}
EDGE = (0.5, 0.0, 0.2)          # an own pad, round: x, y, radius; on the right edge of the partner
TIP = (math.sqrt(0.5), 0.0, 0.2)                # ... on the right corner of the turned one
INNER = (0.1, 0.0, 0.15)                        # ... nested in it
TOP = (0.0, -0.2, 0.1)                          # ... at the top end of the small one


def beside(um):
    """the end of a level track 0.05 beside the small partner, whose contact lies `um` off its own pad"""
    return 0.15, -0.2 + math.sqrt((0.1 + um / 1000) ** 2 - 0.01)


# (the partner, the own pad, the track, its width, what KiCad says)
ROWS = [(s, TIP if s == 'turned' else EDGE, ((3, 0), (EDGE[0] if s != 'turned' else TIP[0], 0)), 'on the own pad\'s centre', 'passes') for s in SHAPE if s != 'small']
ROWS += [(s, EDGE, ((3, 0), (0.7 + um / 1000, 0)), f'its end {um} um from the own pad', said)
         for s in ('circle', 'oval', 'roundrect') for um, said in ((-2, 'passes'), (0.4, 'passes'), (0.6, 'reported'), (2, 'reported'), (30, 'reported'))]
ROWS += [('rect', EDGE, ((3, 0.15), (0.71, 0.15)), 'beside the own pad, in line with the edge under it', 'passes'),
         ('circle', EDGE, ((3, 0.15), (0.71, 0.15)), 'beside the own pad', 'reported'),
         ('oval', EDGE, ((3, 0.15), (0.71, 0.15)), 'beside the own pad', 'reported')]
ROWS += [('small', TOP, ((0.45, beside(um)[1]), beside(um)), f'its contact {um} um off the own pad', said)
         for um, said in ((0.0, 'passes'), (0.45, 'passes'), (0.55, 'reported'), (3.1, 'reported'), (10.8, 'reported'))]
ROWS += [('rect', EDGE, ((0.72, -3), (0.72, 3)), 'past the partner', 'reported'), ('circle', EDGE, ((0.72, -3), (0.72, 3)), 'past the partner', 'reported'),
         ('turned', EDGE, ((0.72, -3), (0.72, 3)), 'past the partner\'s corner', 'reported'),
         ('rect', INNER, ((3, 0), (-3, 0)), 'right across', 'reported'), ('rect', INNER, ((-0.2, 0.05), (0.1, 0)), 'begins in the partner, off the own pad', 'reported'),
         ('rect', EDGE, ((3, 0), (0, 0)), 'over the own pad and on into the partner', 'reported'),
         ('roundrect', EDGE, ((3, 0), (0, 0)), 'over the own pad and on into the partner', 'reported')]
# (beside the partner, 0.056 off its edge)
HALF = {'circle': 0.5, 'oval': 0.3, 'roundrect': 0.5, 'rect': 0.5}
ROWS += [(s, EDGE, ((-3, -h - 0.106), (3, -h - 0.106)), 'beside it, not touching', 'reported') for s, h in HALF.items()]
ROWS += [(s, EDGE, ((0.606, -3), (0.606, 3)), 'beside it, not touching, over the own pad', said)
         for s, said in (('circle', 'passes'), ('oval', 'passes'), ('roundrect', 'reported'), ('rect', 'reported'))]


def side(*pads):
    return [(sh, x, 0.0, w, h) for sh, x, w, h in pads]


# the ties of real boards: the pads of the one side, of the other (shape, x, width, height; all on one line)
TIES = {'two rectangles apart': (side(('rect', -0.65, 1, 1.5)), side(('rect', 0.65, 1, 1.5))),
        'two circles apart': (side(('circle', -0.5, 0.5, 0.5)), side(('circle', 0.5, 0.5, 0.5))),
        'two circles that touch': (side(('circle', -0.127, 0.254, 0.254)), side(('circle', 0.127, 0.254, 0.254))),
        'two small circles': (side(('circle', 0, 0.2, 0.2)), side(('circle', 0.4, 0.2, 0.2))),
        'a sense pad on the edge of a shunt\'s': (side(('roundrect', -0.325, 0.8, 0.95)), side(('rect', 0, 0.15, 0.5))),
        'three pads, 0.2': (side(('circle', -0.2, 0.2, 0.2), ('rect', 0, 0.4, 0.2)), side(('circle', 0.2, 0.2, 0.2))),
        'three pads, 0.3': (side(('circle', -0.3, 0.3, 0.3), ('rect', 0, 0.6, 0.3)), side(('circle', 0.3, 0.3, 0.3))),
        'three pads, 0.4': (side(('circle', -0.4, 0.4, 0.4), ('rect', 0, 0.8, 0.4)), side(('circle', 0.4, 0.4, 0.4)))}


def ties(path, one, two):
    """(the tie of ONE and TWO in twenty places, turned and shifted against the grid: the board; [(turn, dx, dy)])"""
    at = [(turn, dx, dy) for turn in (0, 90) for dx in (0, 0.013, 0.025, 0.04, 0.05) for dy in (0, 0.025)]
    nets, out = [''], []
    for i, (turn, dx, dy) in enumerate(at):
        nets += [f'A{i}', f'B{i}']
        pads = ''.join(f'  (pad "{1 + k}" smd {sh} (at {x} {y} {turn}) (size {w} {h}) (layers "F.Cu"){" (roundrect_rratio 0.25)" if sh == "roundrect" else ""} '
                       f'(net {2 * i + 1 + k} "{nets[2 * i + 1 + k]}") (uuid "{i}{k}{j}"))\n' for k, pads_ in enumerate((one, two)) for j, (sh, x, y, w, h) in enumerate(pads_))
        out.append(f' (footprint "t:tie" (layer "F.Cu") (uuid "f{i}") (at {8 + 8 * (i % 10) + dx} {8 + 8 * (i // 10) + dy} {turn}) (net_tie_pad_groups "1, 2")\n'
                   f'  (property "Reference" "NT{i}" (at 0 -2) (layer "F.Fab"))\n{pads} )')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A3")\n'
                 ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (35 "F.Fab" user))\n (setup (pad_to_mask_clearance 0))\n'
                 + ''.join(f' (net {i} "{n}")\n' for i, n in enumerate(nets)) + '\n'.join(out)
                 + '\n (gr_rect (start 0 0) (end 90 30) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e")))\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path), at


def beside(path, one, two):
    """the cells open to the first side's net within its clearance of the second's round pad and off its own pads, and how many it asked"""
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridCoord, GridRouteConfig
    pcb, at = ties(path, one, two)
    bad, asked = [], 0
    for grid, width in ((0.1, 0.1), (0.1, 0.2), (0.05, 0.2)):
        cfg, coord = GridRouteConfig(grid_step=grid, clearance=0.1, track_width=width, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu']), GridCoord(grid)
        for i, tie in enumerate(at):
            own, partner = pcb.pads_by_net[2 * i + 1], pcb.pads_by_net[2 * i + 2][0]
            with contextlib.redirect_stdout(io.StringIO()):
                m = build_base_obstacle_map(pcb, cfg, [2 * i + 1])
            gx, gy = coord.to_grid(partner.global_x, partner.global_y)
            for c in ((gx + a, gy + b) for a in range(-12, 13) for b in range(-12, 13)):
                q = coord.to_float(*c)
                if D.point_to_pad_distance(*q, partner) < width / 2 + 0.1 - 1e-3:
                    asked += 1
                    if not m.is_blocked(*c, 0) and min(D.point_to_pad_distance(*q, p) for p in own) > 1e-3:
                        bad.append((tie, grid, width, q))
    return bad, asked


def shut_in(path, one, two):
    """[(net side, the tie's turn and shift, grid, track)]: the tied pads a search does not get out of, and how many were asked"""
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridCoord, GridRouteConfig
    from single_ended_routing import _augment_blocked_pad_terminals
    pcb, at = ties(path, one, two)
    bad, asked = [], 0
    for grid, width in ((0.1, 0.1), (0.1, 0.2), (0.05, 0.2)):
        cfg, coord = GridRouteConfig(grid_step=grid, clearance=0.1, track_width=width, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu']), GridCoord(grid)
        for i, tie in enumerate(at):
            for k, its in enumerate((one, two)):
                if min(min(w, h) for _s, _x, _y, w, h in its) < width - 1e-9:
                    continue            # (a track wider than the pad: the step's to narrow)
                net = 2 * i + 1 + k
                with contextlib.redirect_stdout(io.StringIO()):
                    m = build_base_obstacle_map(pcb, cfg, [net])
                    ends = _augment_blocked_pad_terminals([(*coord.to_grid(p.global_x, p.global_y), 0, p.global_x, p.global_y) for p in pcb.pads_by_net[net]],
                                                          pcb, net, cfg, m)
                asked += 1
                (x0, y0), far = ends[0][:2], round(1.6 / grid)
                seen = {e[:2] for e in ends if not m.is_blocked(e[0], e[1], 0)}
                todo, gone = list(seen), False
                while todo and not gone:
                    gx, gy = todo.pop()
                    gone = max(abs(gx - x0), abs(gy - y0)) >= far
                    for c in ((gx + a, gy + b) for a in (-1, 0, 1) for b in (-1, 0, 1)):
                        if c not in seen and not m.is_blocked(*c, 0):
                            seen.add(c)
                            todo.append(c)
                if not gone:
                    bad.append(('AB'[k], tie, grid, width))
    return bad, asked


def check(name, ok, got=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {name}" + ('' if ok else f'  ({got})'))
    if not ok:
        FAILS.append(name)


def board(path, ties, extra=''):
    """a board of TIES: [(the partner's pad, the own pad, the place, the track or None)]; the tracks' uuids sort first (net_tie_order)"""
    nets, out = [''], []

    def uid(first, i):
        return f'{first}0000000-0000-4000-8000-{i:012d}'
    for i, (partner, (ox, oy, r), (x, y), track) in enumerate(ties):
        nets += [f'P{i}', f'O{i}']
        out.append(f' (footprint "t:tie" (layer "F.Cu") (uuid "{uid("f", i)}") (at {x} {y}) (net_tie_pad_groups "1, 2")\n'
                   f'  (property "Reference" "NT{i}" (at 0 -2) (layer "F.Fab"))\n'
                   f'  (pad "1" smd {partner} (layers "F.Cu") (net {2 * i + 1} "P{i}") (uuid "{uid(8, i)}"))\n'
                   f'  (pad "2" smd circle (at {ox} {oy}) (size {2 * r} {2 * r}) (layers "F.Cu") (net {2 * i + 2} "O{i}") (uuid "{uid(9, i)}")))')
        if track:
            (x1, y1), (x2, y2) = track
            out.append(f' (segment (start {x + x1:.6f} {y + y1:.6f}) (end {x + x2:.6f} {y + y2:.6f}) (width {0.2 if r == 0.1 else 0.1}) (layer "F.Cu") '
                       f'(net {2 * i + 2}) (uuid "{uid(1, i)}"))')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A3")\n'
                 ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (35 "F.Fab" user))\n (setup (pad_to_mask_clearance 0))\n'
                 + ''.join(f' (net {i} "{n}")\n' for i, n in enumerate(nets)) + '\n'.join(out) + '\n' + extra
                 + ' (gr_rect (start 0 0) (end 90 90) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-4000-8000-000000000000")))\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. what KiCad reports is not let pass')
        pcb = board(os.path.join(td, 'rows.kicad_pcb'), [(SHAPE[s], own, (8 + 8 * (i % 10), 8 + 8 * (i // 10)), track) for i, (s, own, track, _w, _k) in enumerate(ROWS)])
        for i, (shape, _own, _track, what, said) in enumerate(ROWS):
            net = next(n for n, x in pcb.nets.items() if x.name == f'O{i}')
            seg = next(s for s in pcb.segments if s.net_id == net)
            partner = next(p for p in pcb.footprints[f'NT{i}'].pads if p.pad_number == '1')
            passes = D._net_tie_span_waived(pcb, seg, net, partner, 0.2)
            # Mutation: the edge of the bounding rectangle for every shape, and 11 um -- a dozen of the reported pass.
            check(f'{shape}: {what}: {said}', passes == (said == 'passes'), 'let pass' if passes else 'refused')
        print('2. the map a tied net is routed on')
        from obstacle_map import build_base_obstacle_map
        from routing_config import GridCoord, GridRouteConfig
        pcb = board(os.path.join(td, 'map.kicad_pcb'), [(SHAPE['small'], TOP, (10, 10.025), None), (SHAPE['small'], TOP, (20, 10.026), None)])
        cfg, coord = GridRouteConfig(grid_step=0.05, clearance=0.1, track_width=0.2, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu']), GridCoord(0.05)
        with contextlib.redirect_stdout(io.StringIO()):
            maps = [build_base_obstacle_map(pcb, cfg, [next(n for n, x in pcb.nets.items() if x.name == net)]) for net in ('O0', 'O1')]

        def shut(x, y, which=0):
            return maps[which].is_blocked(*coord.to_grid(x, y), 0)
        # The own pad's middle is at y 9.825, the partner's edge at x 10.1. Mutation: 11 um -- open.
        check('0.05 beside the partner, the contact 3 um off the own pad: shut', shut(10.25, 9.85))
        check('...one row up, the contact on the own pad: open', not shut(10.25, 9.8))
        check('...and straight at the own pad: open', not any(shut(10.0, y) for y in (9.65, 9.7, 9.75)))
        # (the own pad's middle, at y 9.826, is in the grid's row 9.85, a hair inside the partner)
        seen = {coord.to_grid(20.0, 9.826)}
        todo = [] if maps[1].is_blocked(*next(iter(seen)), 0) else list(seen)
        while todo:
            gx, gy = todo.pop()
            for c in ((gx + i, gy + j) for i in (-1, 0, 1) for j in (-1, 0, 1)):
                if c not in seen and abs(c[0] - 400) < 12 and abs(c[1] - 197) < 12 and not maps[1].is_blocked(*c, 0):
                    seen.add(c)
                    todo.append(c)
        # Mutation: shut too wherever the track's copper reaches the partner off the own pad (before this) -- one cell.
        check('from the own pad\'s middle a track as wide as the pad gets out', min(y for _x, y in seen) <= 187, f'{len(seen)} cells')
        print('3. every tied pad has a way out')
        for name, (one, two) in TIES.items():
            # Mutation: as above -- the touching circles, the sense pad, and the three pads of 0.2 are shut in.
            bad, asked = shut_in(os.path.join(td, 'ties.kicad_pcb'), one, two)
            check(f'{name}: all {asked}', not bad, f'{len(bad)} shut in, {bad[:2]}')
        print('4. past a round partner a cell is open on the own pad only')
        for name in ('two circles apart', 'three pads, 0.2', 'three pads, 0.3', 'three pads, 0.4'):
            # Mutation: open by the partner's outline (before this) -- cells beside each of the three pads.
            bad, asked = beside(os.path.join(td, 'ties.kicad_pcb'), *TIES[name])
            check(f'{name}: none of {asked}', asked and not bad, f'{len(bad)} open, {bad[:2]}')
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
