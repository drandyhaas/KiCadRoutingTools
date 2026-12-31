#!/usr/bin/env python3
"""A pour piece ringed by routes of this run is joined by a NECK, and the routes it crosses are laid again round it
(pour_cut_exchange, box_plan).

  python3 tests/test_pour_cut_exchange.py

The board: one routing layer (B.Cu) with a pour of GND on it. Two nets A and B run side by side from left to right, too
near each other for the pour, and part in the middle round a small pad of GND, A below it and B above: the pad stands
in a pocket of ground of its own, and KiCad counts GND open. The way to GND's pad above lies across B's route, the one
to the pad below across A's.

What each check pins:
  1. the pocket is joined: GND, A and B each in one piece by KiCad's own check, nothing else open. (Held as a whole, as
     it was before, the ground joined with B's route off fills the pocket, and B has no way through it: undone.)
  2. the neck runs from copper to copper: the pad and another pad of GND are one piece by their tracks alone. (Ended
     in the pour, the route laid again goes round its end, and cuts it off again.)
  3. a route the step was handed (not listed as movable) is not moved: with neither movable nothing is changed, with A
     alone movable B's copper is as it was.
  4. every track laid is at 0, 45 or 90 degrees, and at its net's width; the neck at the run's.
  5. where a route has no way back round any neck (GND's pad fills its pocket, the next pad of GND and A's own stand at
     the board's edges, and A may not move), nothing is kept: the board file's bytes are unchanged.
  6. the neck and the routes laid again are held to the board's own hole_clearance and hole_to_hole rules: the config
     handed in was made with no board and carries neither.
  7. with a second layer that route goes over the neck there: its vias are among what is returned.
  8. a route left with no way takes the one in ITS way with it: B has to go below the pad, where A runs, and both are laid
     again together.
  9. where a route laid again cuts off another place, that is given a neck in turn, and the two are kept as one.
  10. a step that names pads has the pieces of those pads joined and no other's: none asked for a pad on the main body, the
     pocket joined for its own, though on one layer a route goes round a neck that ends in the pour; and where nothing may
     move, by the least copper, out of the pour and into it.

Needs KiCad for the refills; exits 77 (a skip, not a pass) without it.
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD, N = [], [0]
WIDTH = 0.25


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def _u():
    return str(uuid.uuid4())


#: the pads, each of the net its part's name begins with (G: GND)
PADS = {'G1': (10, 10), 'G2': (10, 4), 'G3': (10, 17), 'A1': (2, 10.3), 'A2': (18, 10.3), 'B1': (2, 9.7), 'B2': (18, 9.7)}
#: the routes: net -> its corners between its two pads
ROUTES = {'A': [(8, 10.3), (9.5, 11.8), (10.5, 11.8), (12, 10.3)], 'B': [(8, 9.7), (9.5, 8.2), (10.5, 8.2), (12, 9.7)]}


#: ...and where they stand at the board's edge, so that no track passes them
EDGE = {'G2': (10, 0.35), 'G3': (10, 19.65), 'A1': (0.35, 10.3), 'A2': (19.65, 10.3)}


def build(path, own=0.6, edge='', without=''):
    """`own`: the size of the pad in the pocket; `edge`: whose pads stand at the board's edge, 'G' and 'A'; `without`: a
    pad left out"""
    at = {**PADS, **{r: xy for r, xy in EDGE.items() if r[0] in edge}}
    at.pop(without, None)
    size = {'G1': own, 'G2': 0.6, 'G3': 0.6}
    routes = {n: [at[n + '1'], *corners, at[n + '2']] for n, corners in ROUTES.items()}
    pad = lambda r, x, y, s, n: (                                                                  # noqa: E731
        f'\t(footprint "t:P" (layer "B.Cu") (uuid "{_u()}") (at {x} {y})\n'
        f'\t\t(property "Reference" "{r}" (at 0 -1 0) (layer "B.SilkS") (hide yes) (uuid "{_u()}")'
        f' (effects (font (size 1 1) (thickness 0.15)) (justify mirror)))\n'
        f'\t\t(pad "1" smd circle (at 0 0) (size {s} {s}) (layers "B.Cu" "B.Mask") (net "{n}") (uuid "{_u()}")))\n')
    seg = lambda n, a, b: (f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {WIDTH}) (layer "B.Cu")'  # noqa: E731
                           f' (net "{n}") (uuid "{_u()}"))\n')
    layers = ('(0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) '
              '(3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user) (33 "B.Fab" user)')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n'
                f'\t(general (thickness 1.6))\n\t(paper "A4")\n\t(layers {layers})\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{_u()}"))\n'
                + ''.join(pad(r, x, y, size.get(r, 0.3), 'GND' if r[0] == 'G' else r[0]) for r, (x, y) in at.items())
                + ''.join(seg(n, a, b) for n, pts in routes.items() for a, b in zip(pts, pts[1:]))
                + f'\t(zone (net "GND") (layer "B.Cu") (uuid "{_u()}") (hatch edge 0.5) (connect_pads yes (clearance 0.2))\n'
                  '\t\t(min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))\n'
                  '\t\t(polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5))))\n)\n')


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
    return sorted((s.layer, *sorted([(round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))]), s.width)
                  for s in pcb.segments if pcb.nets[s.net_id].name == name)


def run(board, nets, layers=('B.Cu',), pads=None):
    """the repair on `board` with the routes of `nets` movable -> (its answer, what it said)"""
    from kicad_oracle import oracle_net_ids_by_name
    from pour_cut_exchange import _seg_key, repair_cut_pieces
    from routing_config import GridRouteConfig
    pcb, log = parsed(board), []
    movable = {n: ({_seg_key(s) for s in pcb.segments if pcb.nets[s.net_id].name == n}, set()) for n in nets}
    if pads is None:
        movable.setdefault('nobody', ({('B.Cu', (0, 0), (1, 1))}, set()))
    out = repair_cut_pieces(board, [('GND', (10.0, 10.0, 'B.Cu'), (10.0, 4.0, 'B.Cu'))], movable,
                            GridRouteConfig(layers=list(layers), grid_step=0.1, clearance=0.2, track_width=WIDTH, via_size=0.6, via_drill=0.3),
                            project_from=board, net_ids_by_name=oracle_net_ids_by_name(pcb.nets), log=log.append,
                            **({'pads': pads} if pads else {}))
    return out, log


def main():
    from kicad_oracle import find_kicad_cli
    if find_kicad_cli(warn=False) is None:
        print('SKIP: no KiCad')
        return 77
    from check_connected import check_net_connectivity
    tmp = tempfile.mkdtemp(prefix='neck_test_')
    try:
        board = os.path.join(tmp, 'pocket.kicad_pcb')
        build(board)
        assert links(board) == {'GND': 1}, f'the pocket is not cut off: {links(board)}'
        was = parsed(board)

        out, log = run(board, ())
        check('3a. with no route movable nothing is changed',
              out['repaired'] == [] and links(board) == {'GND': 1} and copper(parsed(board), 'B') == copper(was, 'B'), str(out['tried']))

        out, log = run(board, ('A', 'B'))
        now, left = parsed(board), links(board)
        check('1. the pocket is joined by a neck and both routes are whole again', out['repaired'] == ['GND'] and
              out['whole'] == ['GND'] and not left, f"open after: {left}; {log[-1:]}")
        gid = next(i for i, n in now.nets.items() if n.name == 'GND')
        own = [s for s in now.segments if s.net_id == gid]
        got = check_net_connectivity(gid, own, [], [p for p in now.nets[gid].pads], [], pcb_data=now)
        check('2. the neck runs from copper to copper: two pads of GND are one piece by their tracks alone',
              bool(own) and len(got['disconnected_pads']) <= 1, f"{len(own)} track(s), loose {got['disconnected_pads']}")
        turns = [s for s in now.segments
                 if min(math.degrees(math.atan2(s.end_y - s.start_y, s.end_x - s.start_x)) % 45,
                        45 - math.degrees(math.atan2(s.end_y - s.start_y, s.end_x - s.start_x)) % 45) > 0.01]
        check('4. every track at 0, 45 or 90 degrees and at the width of the run', not turns and
              {s.width for s in now.segments} == {WIDTH}, f"{len(turns)} odd; widths {sorted({s.width for s in now.segments})}")
        ids = {o.net_id for o in out['new_segments'] + out['removed_segments']}
        check("1b. the copper taken and laid is returned for the caller's board: applied to the board as it was, it is the board",
              ids <= set(was.nets) and all(
                  sorted(set(copper(was, n)) - {k for s in out['removed_segments'] if was.nets[s.net_id].name == n for k in copper(_only(was, s), n)}
                         | {k for s in out['new_segments'] if was.nets[s.net_id].name == n for k in copper(_only(was, s), n)})
                  == sorted(set(copper(now, n))) for n in ('GND', 'A', 'B')))

        build(board)
        was = parsed(board)
        out, log = run(board, ('A',))
        now, left = parsed(board), links(board)
        check('3b. with A alone movable, A makes room and B stands as it was', out['repaired'] == ['GND'] and not left
              and copper(now, 'B') == copper(was, 'B') and copper(now, 'A') != copper(was, 'A'), f"open after: {left}; {log[-1:]}")

        build(board, own=2.9, edge='GA')
        assert links(board) == {'GND': 2}, links(board)
        before = open(board, 'rb').read()
        out, log = run(board, ('B',))
        check('5. where a route has no way back round any neck, nothing is kept and the board is unchanged',
              out['repaired'] == [] and out['tried'] >= 1 and open(board, 'rb').read() == before
              and not out['new_segments'] and not out['removed_segments'], f"tried {out['tried']}; {log[-1:]}")

        build(board)
        with open(board[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n(rule "hole to copper"\n  (constraint hole_clearance (min 0.35mm))\n  (condition "A.NetName != B.NetName"))\n'
                    '(rule "hole to hole"\n  (constraint hole_to_hole (min 0.6mm)))\n')
        import pour_cut_exchange as X
        seen, ways, again = [], X._way_over, X._whole_again
        note = lambda what, cfg: seen.append((what, cfg.hole_rules is not None, cfg.hole_to_hole_clearance))   # noqa: E731
        X._way_over = lambda pcb, n, gap, cfg, *a, **k: (note('neck', cfg), ways(pcb, n, gap, cfg, *a, **k))[1]
        X._whole_again = lambda pcb, cfg, *a: (note('routes', cfg), again(pcb, cfg, *a))[1]
        try:
            run(board, ('A', 'B'))
        finally:
            X._way_over, X._whole_again = ways, again
        os.remove(board[:-3] + 'dru')
        check("6. the board's hole_clearance and hole_to_hole rules hold the neck and the routes laid again",
              {w for w, *_r in seen} == {'neck', 'routes'} and all(r and h >= 0.6 for _w, r, h in seen), str(seen[:4]))

        build(board, own=2.9, edge='GA')
        out, log = run(board, ('B',), ('F.Cu', 'B.Cu'))
        now, left = parsed(board), links(board)
        check('7. on two layers the route goes over the neck: joined, and its vias returned', out['repaired'][:1] == ['GND']
              and left.keys() <= {'GND'} and left.get('GND', 0) < 2 and len(out['new_vias']) == len(now.vias) >= 2
              and not out['removed_vias'], f"open after: {left}; {len(now.vias)} via(s); {log[-1:]}")

        # (the pad fills the pocket. GND's pad above is at the edge: B can only pass below the pocket, where A runs from edge
        # to edge)
        build(board, own=2.9, edge='GA', without='G3')
        was, necks, more = parsed(board), X.WAYS, X.MORE
        X.WAYS = 1             # (asked for further necks, it finds a long one round B's end)
        try:
            out, log = run(board, ('A', 'B'))
        finally:
            X.WAYS = necks
        now, left = parsed(board), links(board)
        moved = [n for n in 'AB' if copper(now, n) != copper(was, n)]
        check('8. the route in the way of the one laid again is laid again with it', out['whole'] == ['GND'] and not left
              and moved == ['A', 'B'], f"open after: {left}; moved {moved}; {log[:1]}")

        # (GND's pad above is not at the edge: B goes round it, and the two pads of GND are ringed together. One neck asked
        # of each place, and in the small box alone: B has no way far round)
        build(board, own=2.9)
        X.WAYS, X.MORE = 1, -1
        try:
            out, log = run(board, ('A', 'B'))
        finally:
            X.WAYS, X.MORE = necks, more
        left = links(board)
        check('9. a place cut off by a route laid again is joined in turn', out['repaired'] == ['GND'] and not left,
              f"open after: {left}; {log[-1:]}")

        build(board)
        main_body, _log = run(board, ('A', 'B'), pads={'G2.1'})
        pocket, log = run(board, ('A', 'B'), pads={'G1.1'})
        left = links(board)
        check('10. the pads named are asked for and no others: the pocket of one is joined', main_body['asked'] == 0
              and pocket['repaired'] == ['GND'] and not left, f"open after: {left}; asked {main_body['asked']}; {log[-1:]}")
        build(board)
        was = parsed(board)
        out, log = run(board, (), ('F.Cu', 'B.Cu'), pads={'G1.1'})
        now, mm = parsed(board), sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in out['new_segments'])
        check('10b. ...with nothing moved, by the least copper: over a route on the other layer, out of the pour and into it', out['repaired'] == ['GND']
              and len(out['new_vias']) == 2 and mm < 2.5 and all(copper(now, n) == copper(was, n) for n in 'AB'), f"{mm:.1f} mm, {len(out['new_vias'])} via(s); {log[-1:]}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


def _only(pcb, item):
    """the board with one track alone"""
    import copy
    one = copy.copy(pcb)
    one.segments = [item]
    return one


if __name__ == '__main__':
    sys.exit(main())
