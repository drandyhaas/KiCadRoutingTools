#!/usr/bin/env python3
"""The pairs no bus has GO FIRST: the bus step leads them out of its arrays before it lays a bus (awx/served_pairs.led_first), and leaves alone a pair
that leaves its array side by side with each leg on the side its far pad asks for (leaves_rightly, hands_agree).

  python3 tests/test_622_pairs_first.py

The board is the teeth's (test_622_served_pair_teeth): an 8 x 8 ball array U1, pairs A to E to parts of their own; here a bus is said to run to one of them.

1. THE HAND, with the turn: a pair laid side by side keeps P on the same side of N however it turns. For each of the four faces and far pads straight ahead,
   to the left, to the right and behind, one hand is right and the other wrong; asked across the way out alone, both were right after a turn.
2. LED OUT FIRST: of the bare board's pairs those no bus has leave side by side, by the right hand, in no violation, nothing else on the board changed (no
   supply ball served: the step plans those with its lanes); the pair of the bus, one a skew rule matches to another net and one with copper on a ball are
   not touched. In no violation either where the board's own least track is a hair wider than theirs: the project beside them has their width (graded at the
   board's, each of their tracks was a violation of the board the buses came to, and hid one of the buses').
3. AS ONE OR NOT AT ALL: with a wall round one pair's corner that pair has nothing laid, and the others leave all the same.
4. LEFT ALONE: the teeth stage lays nothing for such a pair and records it for the chain; with the far pads the other way round the same escapes are
   the wrong hand, and a tooth takes them up.
5. GIVEN BACK: at an array the buses laid nothing on the ways out go, what the board came with stays; where a bus laid copper on a ball they stay.
6. THE STEP: its first group is given the board with the ways out; a step whose group lays nothing hands the board on as it came.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_622_served_pair_teeth as T  # noqa: E402  (its board)

BAD = []
SIZES = dict(clearance=T.CLEAR, track_width=T.TRACK, via_size=T.VIA, via_drill=T.DRILL)
quiet = lambda *a, **k: None        # noqa: E731
PAIR = {k: (f'S{k}_P', f'S{k}_N') for k in 'ABCDE'}


def check(ok, what):
    print(('ok    ' if ok else 'FAIL  ') + what)
    if not ok:
        BAD.append(what)


def write(path, text, dru=False):
    with open(path, 'w') as f:
        f.write(text)
    if dru:
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as f:
            f.write(T.DRU)
    return path


def with_copper(text, segs):
    """TEXT with the tracks SEGS [(net id, layer, (x, y), (x, y), uuid)]"""
    new = ''.join('\t(segment\n\t\t(start %s %s)\n\t\t(end %s %s)\n\t\t(width %s)\n\t\t(layer "%s")\n\t\t(net %d)\n\t\t(uuid "%s")\n\t)\n'
                  % (*a, *b, T.TRACK, L, n, u) for n, L, a, b, u in segs)
    return text[:text.rstrip().rfind(')')] + new + ')\n'


def copper(path):
    """{net name: the tracks and vias of it, to the micrometre}"""
    pcb, out = T.parse(path), {}
    for s in pcb.segments:
        out.setdefault(pcb.nets[s.net_id].name, set()).add((s.layer, *(round(c, 3) for c in (s.start_x, s.start_y, s.end_x, s.end_y))))
    for v in pcb.vias:
        out.setdefault(pcb.nets[v.net_id].name, set()).add((round(v.x, 3), round(v.y, 3)))
    return out


def hand():
    import served_pairs as sp
    pad = lambda x, y: types.SimpleNamespace(global_x=x, global_y=y)        # noqa: E731
    for d, name in (((0, 1), 'bottom'), ((0, -1), 'top'), ((1, 0), 'right'), ((-1, 0), 'left')):
        face = sp.Face(d)
        for way in ((0, 30), (0, -30), (30, 0), (-30, 0), (30, 30)):
            if way[0] * d[0] + way[1] * d[1] < 0:
                continue                    # (behind the array: which way it goes round is not said by the two ends)
            # the pair seen along its way: P on its left (u = way turned by 90 degrees) at the far pads
            far = (pad(way[0] - way[1] / 60, way[1] + way[0] / 60), pad(way[0] + way[1] / 60, way[1] - way[0] / 60))
            # ...and on its left where it leaves, whatever the turn between
            left = (-d[1], d[0])
            across = face.ac(*left)[1] - face.ac(0, 0)[1]
            got = sp.hands_agree(face, across, way, far), sp.hands_agree(face, -across, way, far)
            check(got == (True, False), f'1: out at the {name}, far pads at {way}: P on the same side of N at both ends is right, the other hand wrong (got {got})')


def main():
    import served_pairs as sp
    from bga_fanout.grid import analyze_bga_grid
    work = tempfile.mkdtemp(prefix='first622_')
    at = lambda n: os.path.join(work, n + '.kicad_pcb')         # noqa: E731
    hand()

    def led(name, text, buses=(('U1', 'J1'),)):
        board, its = write(at(name), text, dru=True), os.path.join(work, name)
        os.makedirs(its)
        out, got = sp.led_first(board, its, list(buses), SIZES, log=quiet)
        return board, out, got

    def leaves(path, pr):
        """(leaves the array as a pair, by the right hand)"""
        pcb = T.parse(path)
        by, grid = {n.name: n for n in pcb.nets.values()}, analyze_bga_grid(pcb.footprints['U1'])
        balls = [next(q for q in by[n].pads if q.component_ref == 'U1') for n in pr]
        far = sp.far_pads(pcb, by[pr[0]], by[pr[1]], 'U1')
        return sp.leave_together(pcb, *balls, 2 * T.PITCH) is not None, sp.leaves_rightly(pcb, 'U1', *balls, grid, far) is not None

    # ---- 2
    bare = T.board_text(copper=False)
    board, first, got = led('bare', bare)
    check(got == {'U1': [PAIR['B'], PAIR['C'], PAIR['D']]}, f"2: the pairs no bus has are led out, not the bus's nor the skew rule's (got {got})")
    cu, was = copper(first), copper(board)
    check(set(cu) - set(was) == {n for k in 'BCD' for n in PAIR[k]} and all(cu[n] == was[n] for n in was), f'2: nothing else is laid or taken up (nets with new copper: {sorted(set(cu) - set(was))})')
    for k in 'BCD':
        check(leaves(first, PAIR[k]) == (True, True), f'2: {k} leaves the array side by side, each leg on the side of its far pad (got {leaves(first, PAIR[k])})')
    n0, n1 = T.drc_count(board), T.drc_count(first)
    check(n0 is not None and n1 == n0, f'2: in no violation ({n1} against {n0} before)')
    x, y = T.ball(4, 4)
    _b, first2, got2 = led('held', with_copper(bare, [(3, 'F.Cu', (x, y), (x + 0.4, y + 0.4), 'own')]))
    check(got2 == {'U1': [PAIR['C'], PAIR['D']]} and copper(first2)['SB_P'] == {('F.Cu', *(round(c, 3) for c in (x, y, x + 0.4, y + 0.4)))} and 'SB_N' not in copper(first2),
          f'2: a pair with copper on a ball is left as it came (got {got2})')

    # (...the board's own least track a hair wider than the pairs' are drawn, its least via as it was)
    rules_, thin = {'min_track_width': T.TRACK + 0.002, 'min_via_diameter': 0.4, 'min_clearance': 0.0}, at('thin')
    write(thin, bare, dru=True)
    with open(thin[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': rules_}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': T.CLEAR, 'track_width': T.TRACK}]}}, f)
    os.makedirs(os.path.join(work, 'thin_its'))
    first4, _led = sp.led_first(thin, os.path.join(work, 'thin_its'), [('U1', 'J1')], SIZES, log=quiet)
    now_ = json.load(open(first4[:-len('.kicad_pcb')] + '.kicad_pro'))['board']['design_settings']['rules']
    check(first4 != thin and T.drc_count(first4) == T.drc_count(thin), f'2: in no violation where the board asks a hair more of a track ({T.drc_count(first4)} against {T.drc_count(thin)} before)')
    check(now_ == dict(rules_, min_track_width=T.TRACK), f'2: ...the least track lowered to theirs and nothing else (got {now_})')

    # ---- 3 (a wall round the corner C stands in, on every layer)
    wall = [(8, L, a, b, f'wall-{i}-{j}') for i, L in enumerate(T.LAYERS)
            for j, (a, b) in enumerate((((59.4, 59.4), (59.4, 61.2)), ((59.4, 61.2), (60.4, 61.2)), ((60.4, 61.2), (60.4, 59.4)), ((60.4, 59.4), (59.4, 59.4))))]
    board3, first3, got3 = led('walled', with_copper(bare, wall))
    check(got3 == {'U1': [PAIR['B'], PAIR['D']]} and not set(PAIR['C']) & set(copper(first3)), f'3: the walled pair has nothing laid, the others are out (got {got3})')

    # ---- 4 (U1 served, as a bus serves it: the ball of a net of its own let out)
    xs, ys = T.ball(2, 7)
    served = [(7, 'F.Cu', (xs, ys), (xs, ys + 0.8), 'bus')]
    after = write(at('after'), with_copper(open(first).read(), served), dru=True)
    rec = sp.lay_teeth(after, at('teeth'), before=board, arrays=['U1'], sizes=SIZES, log=quiet)
    kinds = {tuple(t['legs']): t['kind'] for t in rec['teeth']}
    check(all(kinds.get(PAIR[k]) == 'field' for k in 'BCD'), f'4: the pairs that leave rightly are recorded as they are (got {kinds})')
    now = copper(rec['board'] or after)
    check(all(now[n] == cu[n] for k in 'BCD' for n in PAIR[k]), '4: ...and their copper stays')
    # (C's far pads the other way round: J3's pads change nets)
    turned = open(after).read()
    i = turned.index('"J3"')
    j = turned.index('(footprint', i)
    block = turned[i:j].replace('(net 5 "SC_P")', '(net @)').replace('(net 6 "SC_N")', '(net 5 "SC_P")').replace('(net @)', '(net 6 "SC_N")')
    crossed = write(at('crossed'), turned[:i] + block + turned[j:], dru=True)
    check(leaves(crossed, PAIR['C']) == (True, False), f"4: with its far pads the other way round C leaves by the wrong hand (got {leaves(crossed, PAIR['C'])})")
    rec = sp.lay_teeth(crossed, at('teeth2'), before=board, arrays=['U1'], sizes=SIZES, log=quiet)
    c_ = next((t for t in rec['teeth'] if tuple(t['legs']) == PAIR['C']), {})
    check(c_.get('kind') == 'pad' and c_.get('hand_match'), f'4: ...and a tooth of the right hand is laid in its place (got {c_})')

    # ---- 5
    back = sp.given_back(first, at('back'), board, first, got, ['U1'])
    check(back != first and copper(back) == was, '5: where the buses laid nothing the ways out are gone, and the board is as it came')
    check(sp.given_back(after, at('kept'), board, first, got, ['U1']) == after, '5: where a bus laid copper on a ball of the array they stay')

    # ---- 6
    import route_bus as rb
    seen, own = [], rb._lay_group

    def lay_nothing(work_, tag, s, grp, cur, *a, **k):
        seen.append(copper(cur))
        return os.path.join(work_, 'none.kicad_pcb'), os.path.join(work_, 'none.json'), 1, {}, [], []
    rb._lay_group = lay_nothing
    out = at('stepped')
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            rb.route_buses(board, out, buses=[('U1', 'J1')], inproc=True, log=quiet, **SIZES)
    finally:
        rb._lay_group = own
    check(bool(seen) and set(seen[0]) - set(was) == {n for k in 'BCD' for n in PAIR[k]}, f"6: the first group is laid on the board with the pairs' ways out (new there: {sorted(set(seen[0]) - set(was)) if seen else None})")
    check(copper(out) == was, '6: a step whose group lays nothing hands the board on as it came')
    print()
    print(f'FAILED: {len(BAD)} check(s)' if BAD else 'PASSED')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
