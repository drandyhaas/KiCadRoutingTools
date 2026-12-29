#!/usr/bin/env python3
"""The bus step keeps the net class of a net that is NO LANE of it (board_rules.hold_classes, lattice_group.held_off).

  python3 tests/test_622_net_class_of_other_nets.py

The step lays all its copper at one clearance, its lanes'. A chip at the end of a bus has other pins beside them, and a supply's or a gate drive's may stand in a
class that asks more: their vias stood in the pads, half a pitch from the next pin's, each such place a violation; the step laid the whole group again at three
finer sizes, with the same places on each, and its board was refused. The board is the pairs' (test_622_served_pair_teeth), SX in a class that asks 0.25 mm:

1. WHO IS HELD: SX, and its pads ask 0.25 mm as their own clearance. Not a class a hair over the ordinary nets' clearance, not a net that is a lane, and nobody
   where the step itself runs at 0.25. Its tracks and vias stand wider by what they lack where that is asked for (the stages that lay lanes past them), else as drawn.
2. WHAT GOES OFF THE FIELD: SX's via in its pad with the track that leaves by it, 0.125 mm from the next pad; another net's track 0.15 mm past SX's pad; and of
   two vias 0.15 mm apart SX's, not the other's. A way of SX's out that keeps its distance stays.
3. WHAT NEVER GOES, in the same place: a lane's track, a poured net's.
4. The witness: with no such class in the project the same copper is in nobody's way, and nothing goes.
5. WHERE IT IS READ: on the bench of the lanes' stages (braid.setup) and on the board of the ends.
6. NO VERDICT, where the check of the field ends with nothing to read: nothing goes, and an earlier round's report beside it is not taken for this one's.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_622_served_pair_teeth as T  # noqa: E402  (its board)
import board_rules  # noqa: E402
import lattice_group as lg  # noqa: E402
import rules  # noqa: E402

BAD = []
ASKS = 0.25


def check(ok, what):
    print(('ok    ' if ok else 'FAIL  ') + what)
    if not ok:
        BAD.append(what)


def project(path, power=ASKS):
    row = lambda name, mm: dict(name=name, clearance=mm, track_width=0.1, via_diameter=0.45, via_drill=0.2, diff_pair_gap=0.1, diff_pair_width=0.1)       # noqa: E731
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0, 'min_track_width': 0.0, 'min_via_diameter': 0.0}}},
                   'net_settings': {'meta': {'version': 3}, 'classes': [row('Default', 0.1), row('Power', power), row('Hair', 0.105), row('Bus', 0.2)],
                                    'netclass_patterns': [{'netclass': c, 'pattern': n} for c, n in (('Power', 'SX'), ('Hair', 'SC_P'), ('Bus', 'LANE'))]}}, f)


def main():
    work = tempfile.mkdtemp(prefix='classes622_')
    try:
        return run(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)


def run(work):
    board = os.path.join(work, 'board.kicad_pcb')
    with open(board, 'w') as f:
        f.write(T.board_text(copper=True))
    project(board)
    ids = {n: i for i, n in T.NETS.items()}
    sx, lane, gnd = ids['SX'], ids['LANE'], ids['GND']

    # ---- 1
    pcb, was = T.parse(board), T.parse(board)
    size = lambda p, n: ({s.width for s in p.segments if s.net_id == n}, {v.size for v in p.vias if v.net_id == n})        # noqa: E731
    held = board_rules.hold_classes(pcb, {lane})
    asks = {T.NETS.get(p.net_id): p.local_clearance for f_ in pcb.footprints.values() for p in f_.pads if p.net_id}
    check(held == {sx: ASKS}, f'1: SX is held, not the lane\'s net and not the class a hair over the ordinary one (got { {T.NETS[i]: mm for i, mm in held.items()} })')
    check(asks['SX'] == ASKS and not any(asks[n] for n in asks if n != 'SX'), f'1: its pads ask {ASKS} mm themselves, no other pad does (got {asks})')
    check(size(pcb, sx) == size(was, sx), '1: its copper stands as drawn')
    pcb = T.parse(board)
    board_rules.hold_classes(pcb, {lane}, copper=True)
    more = 2 * (ASKS - rules.active().clearance)
    grown = [abs(max(a) - max(b) - more) < 1e-9 for a, b in zip(size(pcb, sx), size(was, sx))]
    check(all(grown) and size(pcb, gnd) == size(was, gnd), f'1: asked for the lanes, its tracks and vias stand {more:g} mm wider, nobody else\'s (got {size(pcb, sx)} for {size(was, sx)})')
    rules.install(rules.Rules(clearance=ASKS))
    pcb = T.parse(board)
    check(board_rules.hold_classes(pcb, set()) == {} and not any(p.local_clearance for f_ in pcb.footprints.values() for p in f_.pads),
          f'1: a step that runs at {ASKS} mm holds nobody')
    rules.install(rules.DEFAULT)

    # ---- 2, 3 (J5's pads, 0.3 x 0.6: SE_P at 68, SE_N at 68.5, SX at 69; y 76)
    from kicad_writer import add_tracks_and_vias_to_pcb
    bare = os.path.join(work, 'bare.kicad_pcb')
    with open(bare, 'w') as f:
        f.write(T.board_text(copper=False))
    track = lambda n, L, *pts: [dict(start=a, end=b, width=0.1, layer=L, net_id=ids[n]) for a, b in zip(pts, pts[1:])]       # noqa: E731
    via = lambda n, x, y: dict(x=x, y=y, size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=ids[n])                         # noqa: E731
    its = {'in its pad': (track('SX', 'B.Cu', (69.0, 76.0), (71.0, 76.0)), [via('SX', 69.0, 76.0)]),
           'its way out at the array': (track('SX', 'F.Cu', T.ball(7, 0), (67.5, 60.0)), []),
           'past its pad': (track('SE_N', 'F.Cu', (68.5, 76.0), (68.5, 76.5), (70.0, 76.5)), []),
           'a lane past it': (track('LANE', 'F.Cu', (68.0, 75.5), (70.0, 75.5)), []),
           'a pour\'s past it': (track('GND', 'F.Cu', (69.35, 75.0), (69.35, 77.0)), []),
           'beside a via': (track('SX', 'B.Cu', (75.0, 50.0), (75.0, 52.0)), [via('SX', 75.0, 50.0)]),
           'the via beside it': (track('SB_P', 'B.Cu', (75.6, 50.0), (75.6, 48.0)), [via('SB_P', 75.6, 50.0)])}
    tracks, vias = [t for ts, _v in its.values() for t in ts], [v for _t, vs in its.values() for v in vs]

    def left(name, power=ASKS, keep=(lane, gnd)):
        field = os.path.join(work, name + '.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(bare, field, tracks, vias, [], net_id_to_name=dict(T.NETS))
        project(field, power)
        t2, v2, gone = lg.held_off(field, T.parse(bare), tracks, vias, {sx: ASKS}, set(keep))
        on = {id(o) for o in (*t2, *v2)}
        whole = {k: {id(o) in on for o in (*ts, *vs)} for k, (ts, vs) in its.items()}
        check(all(len(w) == 1 for w in whole.values()), f'{name}: each piece goes or stays whole (got {whole})')
        return {k for k, w in whole.items() if w == {True}}, gone
    stays, gone = left('field')
    went = set(its) - stays
    check(went == {'in its pad', 'past its pad', 'beside a via'}, f'2: what stands nearer than the class asks goes, and that alone (went: {sorted(went)})')
    check(gone == {'SX': 2, 'SE_N': 1}, f'2: ...and is told by its net (got {gone})')
    check({'a lane past it', "a pour's past it"} <= stays, '3: a lane and a poured net stay where they are')
    stays, _gone = left('nobody_kept', keep=())
    check(not {'a lane past it', "a pour's past it"} & stays, '3: ...and stand as near as the others: not named as such, they went')
    # ---- 4
    stays, gone = left('no_class', power=0.1)
    check(stays == set(its) and not gone, f'4: with no class that asks more nothing goes (went: {sorted(set(its) - stays)})')
    # ---- 6 (the board of 2 once more, its file gone, the report of 2 still beside it)
    field = os.path.join(work, 'field.kicad_pcb')
    report = field[:-len('.kicad_pcb')] + '.classes.json'
    had = os.path.isfile(report) and len(json.load(open(report)).get('items') or ())
    os.remove(field)
    with contextlib.redirect_stdout(io.StringIO()) as said:
        t2, v2, gone = lg.held_off(field, T.parse(bare), tracks, vias, {sx: ASKS}, {lane, gnd})
    check(bool(had) and t2 == tracks and v2 == vias and not gone and 'gave nothing to read' in said.getvalue(),
          f'6: with no verdict of the check nothing goes, and it is said; an earlier round\'s report ({had} rows) is not read for it (gone: {gone})')

    # ---- 5
    import braid
    with contextlib.redirect_stdout(io.StringIO()):
        ctx = braid.setup(board, ['SB_P', 'SB_N'], 'J2', lambda *a, **k: None)[0]
    asks = {p.net_name: p.local_clearance for f_ in ctx.pcb.footprints.values() for p in f_.pads if p.local_clearance}
    check(asks == {'SX': ASKS}, f'5: the lanes\' stages read their bench so (pads that ask more there: {asks})')
    check(min(s.width for s in ctx.pcb.segments if s.net_id == sx) > 0.1 + more - 1e-9, '5: ...its copper wider with it')
    ends = open(os.path.join(ROOT, 'awx', 'lattice_group.py'), encoding='utf-8').read()
    check('held_ = board_rules.hold_classes(Bp, ' in ends and 'tracks, vias_, off_c = held_off(fld, ' in ends, '5: and so do the ends, whose field is asked')
    print()
    print(f'FAILED: {len(BAD)} check(s)' if BAD else 'PASSED')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
