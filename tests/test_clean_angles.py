#!/usr/bin/env python3
"""Every track a run lays runs at 0, 45 or 90 degrees (clean_angles).

The passes after the router's search move an end by some microns, off a graze or onto the via that stays, and the whole leg
turned with it; a joint was closed by the line from a via to the middle of a pad. turn_odd_tracks gives each such track a way at
0, 45 and 90 degrees between its two ends, looked for among what stands there; close_soft_joints lays such a way at once.

  1. clean_ways: every way joins the two points, every piece of it runs at 0, 45 or 90 degrees, none is longer than another, none
     has more than two corners; the first is an elbow, and one that goes on as the track before it did where there is one.
  2. clean_way: an elbow blocked, the step aside is made elsewhere; a line no longer than the grid's step stays, and where it does not
     fit a way exactly along the directions is taken; None in a wall.
  3. clean_way_into: a long pad is entered at its near side at a right angle, half the width deep, not run along to its middle; a
     pad across a corner at 45 degrees, a turned pad too.
  4. turn_odd_tracks: a tilted leg between two others is turned, its ends and the end of a track that joins it halfway stay, the
     other nets keep their clearance; a locked track, one the board came with and one no longer than the step are left alone.
  5. ...beside a pad the line is short of its clearance to, the way stands no nearer; between two neighbours that leave no such
     way the track is left, and told; one that lies ON another net's pad, track or via is left whatever way there is, and what it
     lies on is named; past a hole the way stands as far off as a rule of the board asks.
  6. close_soft_joints: a via against the end of a finger is joined by one short piece at a right angle.
  7. route._late_clean_angles, in the written file and in the plugin's results: the run's track is given its way, one the input
     had at the same angle is not touched, and the summary says what the pass was given; a file with nothing of the run's to
     turn is not written again; a track over another net's pad stands in the summary's count and in a line of its own in the log.

    python3 tests/test_clean_angles.py
"""
import contextlib
import io
import math
import os
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from clean_angles import Room, clean_way, clean_way_into, clean_ways, contacts, is_clean, turn_odd_tracks   # noqa: E402
from geometry_utils import point_to_segment_distance                                             # noqa: E402
from improvement_gate import copper_signature                                                    # noqa: E402
from kicad_parser import BoardInfo, parse_kicad_pcb                                              # noqa: E402
from pcb_modification import close_soft_joints                                                   # noqa: E402
from routing_config import GridRouteConfig                                                       # noqa: E402
from routing_utils import _to_pad_frame                                                          # noqa: E402
from synth import RoutingBoard, make_net, make_pad, make_pcb, make_seg, make_via                 # noqa: E402

FAILS = []
CONFIG = dict(clearance=0.1, track_width=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.1)


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def clean(a, b):
    return is_clean(*a, *b, 0.0)


def board(segments, vias=(), pads=()):
    by_net = {}
    for p in pads:
        by_net.setdefault(p.net_id, []).append(p)
    nets = {n: make_net(n, f'N{n}') for n in {o.net_id for o in (*segments, *vias, *pads)}}
    return make_pcb(segments=list(segments), vias=list(vias), pads_by_net=by_net, nets=nets, board_info=BoardInfo(
        layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-20, -20, 20, 20)))


def joined(pieces, a, b):
    """the pieces run from a to b end to end"""
    return [p for p, _q in pieces] + [b] == [a] + [q for _p, q in pieces]


def late(tmp):
    print('7. the end of a run')
    from route import _late_clean_angles
    config = GridRouteConfig(**CONFIG)
    b = RoutingBoard(w=40, h=30)
    for ref, x, y, net in (('A', 5, 5, 'OLD'), ('B', 20, 6, 'OLD'), ('C', 5, 15, 'NEW'), ('D', 20, 15.3, 'NEW')):
        b.pad(ref, x, y, net)
    b.seg(5, 5, 20, 6, 'OLD', w=0.2)
    files = {}
    for name in ('input', 'output'):
        files[name] = os.path.join(tmp, name + '.kicad_pcb')
        if name == 'output':
            b.seg(5, 15, 20, 15.3, 'NEW', w=0.2)
        with open(files[name], 'w', encoding='utf-8') as fh:
            fh.write(b.text())
    given, run = (parse_kicad_pcb(files[n]) for n in ('input', 'output'))
    names = {i: n.name for i, n in given.nets.items()}
    was = copper_signature(given.segments, given.vias, names.get)

    def look(board):
        """(the input's track as it was, the run's: how many pieces and whether they are clean)"""
        rows = {n: [((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in board.segments if board.nets[s.net_id].name == n] for n in ('OLD', 'NEW')}
        return rows['OLD'] == [((5.0, 5.0), (20.0, 6.0))], len(rows['NEW']), all(clean(*r) for r in rows['NEW'])

    def turn(**kw):
        with contextlib.redirect_stdout(io.StringIO()):
            return _late_clean_angles(run, kw.get('file'), kw.get('gui', False), kw.get('rd'), kw.get('model'), was, {'OLD', 'NEW'}, config)
    told = {'given': 1, 'hairs': 0, 'lines': 1, 'longest_mm': 15.0, 'furthest_aside_mm': 0.3, 'corners': {1: 1}, 'left': [], 'shorts': 0}
    got = turn(file=files['output'])
    expect(got == told and look(parse_kicad_pcb(files['output'])) == (True, 2, True), f'the written file: {got}')
    stamp = os.stat(files['output']).st_mtime_ns
    expect(turn(file=files['output']) is None and turn(file=files['input']) is None and os.stat(files['output']).st_mtime_ns == stamp,
           'nothing of the run\'s left to turn: no summary, the file as it was')
    b.pad('E', 12, 15.2, 'OLD')
    b.seg(5, 15, 20, 15.31, 'NEW', w=0.2)
    short = os.path.join(tmp, 'short.kicad_pcb')
    with open(short, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        got = _late_clean_angles(parse_kicad_pcb(short), short, False, None, None, was, {'NEW'}, config)
    row = (got or {}).get('left', [{}])[0]
    expect(got['shorts'] == len(got['left']) == 2 and row.get('on') == ['pad E.1 of OLD'] and 'SHORT: ' in said.getvalue() and 'lies on pad E.1 of OLD' in said.getvalue(),
           f'over a pad of another net: counted, and said loudly ({got["shorts"]}, {row})')
    mine = [s for s in run.segments if run.nets[s.net_id].name == 'NEW']
    rd = {'results': [{'net_id': mine[0].net_id, 'new_segments': list(mine), 'new_vias': []}]}

    def model(rd):
        by = {}
        for s in [s for s in run.segments if run.nets[s.net_id].name == 'OLD'] + rd['results'][0]['new_segments']:
            by.setdefault(s.net_id, []).append(s)
        return by, {}
    got = turn(gui=True, rd=rd, model=model)
    expect(got == told and look(run) == (True, 2, True) and len(rd['results'][0]['new_segments']) == 2 and mine[0] not in rd['results'][0]['new_segments'],
           f'the plugin\'s results: {got}')


def main():
    print('1. the ways between two points')
    for a, b in (((0.0, 0.0), (3.7, -0.041)), ((1.0, 2.0), (0.2, 3.1)), ((5.123, 1.0), (5.2, 9.0)), ((0.0, 0.0), (-1.0, -0.4))):
        ways = clean_ways(a, b)
        long = [sum(math.dist(p, q) for p, q in zip(w, w[1:])) for w in ways]
        expect(len(ways) == 12 and all(w[0] == a and w[-1] == b and len(w) <= 4 for w in ways)
               and all(clean(p, q) for w in ways for p, q in zip(w, w[1:])) and max(long) - min(long) < 1e-4 and len(ways[0]) == 3,
               f'{a} to {b}: {len(ways)} ways, all clean, all {long[0]:.3f} mm, an elbow first')
    on = [clean_ways((0.0, 0.0), (2.0, 0.3), before=u, after=v)[0] for u, v in (((1.0, 0.0), (1.0, 1.0)), ((1.0, 1.0), (1.0, 0.0)))]
    expect(on == [[(0.0, 0.0), (1.7, 0.0), (2.0, 0.3)], [(0.0, 0.0), (0.3, 0.3), (2.0, 0.3)]], f'each on as the tracks before and after it run ({on})')
    expect(clean_ways((0.0, 0.0), (1.0, 1.0)) == [[(0.0, 0.0), (1.0, 1.0)]], 'one that is clean: itself')

    print('2. the first that fits')
    wall = lambda x1, y1, x2, y2: not (min(x1, x2) < 0.6 and max(y1, y2) > 0.05)                         # noqa: E731
    got = clean_way((0.0, 0.0), (2.0, 0.2), wall, 0.1)
    expect(got and joined(got, (0.0, 0.0), (2.0, 0.2)) and all(wall(*p, *q) and clean(p, q) for p, q in got) and got[0][1][0] >= 0.6,
           f'no step aside before x = 0.6: it is made after ({got})')
    expect(clean_way((0.0, 0.0), (0.09, 0.03), lambda *_q: True, 0.1) == [((0.0, 0.0), (0.09, 0.03))], 'a bit no longer than the step: as it is')
    # (two ends 54 um apart, one 2 um beside the other: the line between them is let be, and a wall beside it is a hair too near)
    exact = lambda x1, y1, x2, y2: min(abs(x2 - x1), abs(y2 - y1), abs(abs(x2 - x1) - abs(y2 - y1))) < 1e-6  # noqa: E731
    got = clean_way((0.0017, 0.0), (0.0, 0.054), exact, 0.05)
    expect(got is not None and len(got) == 2 and got[0][0] == (0.0017, 0.0) and got[-1][1] == (0.0, 0.054) and all(exact(*p, *q) for p, q in got),
           f'the short line does not fit, a way exactly along the directions does: that ({got})')
    # (nearer than eight_ways.HAIR to a direction there is one line and no other way: a run ended here, for a joint a few nanometres out)
    got = [clean_way((0.0, 0.0), (x, y + d), fits, 0.1) for d in (5e-7, 2e-6, 5e-5, 9.9e-5) for x, y in ((0.3, 0.0), (0.3, 0.3), (0.05, 0.0)) for fits in (lambda *_q: True, lambda *_q: False)]
    expect([g and len(g) for g in got] == [1, None] * 12, f'two ends a few nanometres out of line: that line, or none ({got[:4]})')
    # (an end 1 to 200 nanometres beside each of the eight directions, on either side, near and far: always an answer that joins the two
    # ends, the line itself or a way along the directions, and never one that does not fit)
    wrong, asked = [], 0
    for nm in (0, 1, 10, 50, 100, 200, 1000):
        for k in range(8):
            ux, uy = (round(math.sqrt(2.0) * math.cos(k * math.pi / 4)) or 0, round(math.sqrt(2.0) * math.sin(k * math.pi / 4)) or 0)
            for far in (0.03, 0.054, 0.7):
                for side in (-1, 1):
                    a, b = (10.0, 20.0), (10.0 + far * ux - side * nm * 1e-6 * bool(uy), 20.0 + far * uy + side * nm * 1e-6 * (not uy))
                    for name, fits in (('anything', lambda *_q: True), ('nothing', lambda *_q: False), ('along the directions', exact)):
                        asked += 1
                        try:
                            got = [clean_way(a, b, fits, 0.05), *([list(zip(w, w[1:]))] for w in clean_ways(a, b, beside=1e-6))]
                        except Exception as e:                                             # noqa: BLE001
                            wrong.append((nm, k, far, name, repr(e)))
                            continue
                        g = got[0]
                        whole = g is not None and g[0][0] == a and g[-1][1] == b and all(p[1] == q[0] for p, q in zip(g, g[1:]))
                        if g is not None and not (whole and all(fits(*p, *q) for p, q in g)) or name == 'anything' and g is None or name == 'nothing' and g \
                                or name == 'along the directions' and nm in (0, 200, 1000) and g is None:
                            wrong.append((nm, k, far, name, g))
    expect(not wrong, f'an end 0 to 1000 nm beside a direction, {asked} times asked: always an answer, and one that fits ({len(wrong)} wrong: {wrong[:2]})')
    expect(clean_way((0.0, 0.0), (2.0, 0.2), lambda *_q: False, 0.1) is None, 'nothing fits: no way')

    print('3. into a pad')
    finger = make_pad(1, 0.0, 0.0, size_x=0.7, size_y=4.3)
    free = lambda *_q: True                                                                              # noqa: E731
    got = clean_way_into(-0.2, 2.4, finger, 0.1, (0.0, 0.0), free, 0.1)
    expect(len(got) == 1 and abs(got[0][1][0] + 0.2) < 1e-6 and 2.08 <= got[0][1][1] <= 2.1, f'a finger from its end: {got}')
    got = clean_way_into(0.55, 2.35, finger, 0.1, (0.0, 0.0), free, 0.1)
    expect(len(got) == 1 and clean(*got[0]) and math.dist(*got[0]) < 0.4, f'...from beyond its corner: {got}')
    got = clean_way_into(0.55, 2.35, finger, 0.1, (0.0, 0.0), lambda x1, y1, x2, y2: abs(x2 - x1) < 1e-9 or abs(y2 - y1) < 1e-9, 0.1)
    expect(got is None, f'...with that way closed no other is drawn ({got})')
    turned = make_pad(1, 0.0, 0.0, size_x=2.0, size_y=0.6, rect_rotation=30.0)
    got = clean_way_into(0.2, 0.8, turned, 0.1, (0.0, 0.0), free, 0.1)
    lx, ly = _to_pad_frame(*got[0][1], turned)
    expect(len(got) == 1 and clean(*got[0]) and abs(lx) <= 0.95 + 1e-6 and 0.23 <= abs(ly) <= 0.25 + 1e-6, f'a pad turned by 30 degrees: {got}')

    print('4. a board\'s tracks')
    config = GridRouteConfig(**CONFIG)
    pads = [make_pad(1, 0.0, 0.0, ref='A'), make_pad(1, 6.0, 1.0, ref='B'), make_pad(1, 2.5, -2.0, ref='C')]
    legs = [make_seg(0.0, 0.0, 1.0, 0.0, width=0.1), make_seg(1.0, 0.0, 4.0, 0.06, width=0.1), make_seg(4.0, 0.06, 4.94, 1.0, width=0.1),
            make_seg(4.94, 1.0, 6.0, 1.0, width=0.1), make_seg(2.5, -2.0, 2.5, 0.03, width=0.1)]
    foreign = make_seg(1.5, 0.3, 3.5, 0.3, width=0.1, net_id=2)
    b = board([*legs, foreign], pads=pads)
    turned, left = turn_odd_tracks(b, config, {1}, 0.1)
    new = [((s.start_x, s.start_y), (s.end_x, s.end_y)) for _s, ps in turned for s in ps]
    room = Room(b, config)
    expect(len(turned) == 1 and turned[0][0] is legs[1] and not left and joined(new, (1.0, 0.0), (4.0, 0.06))
           and all(clean(p, q) or math.dist(p, q) <= 0.1 for p, q in new) and (2.5, 0.03) in [q for _p, q in new],
           f'the tilted leg alone, through the end of the track that joins it ({new})')
    expect(all(room(1, *p, *q, 'F.Cu', 0.1) >= -1e-4 for p, q in new) and legs[1] not in b.segments
           and sum(s.net_id == 1 for s in b.segments) == 4 + len(new), 'clear of the other net, and on the board in its place')
    tilted = lambda **kw: make_seg(0.0, 0.0, 3.0, 0.3, width=0.1, **kw)                                  # noqa: E731
    beside = lambda d: [make_seg(0.0, y, 3.0, 0.3 + y, width=0.1, net_id=2) for y in (d, -d)]            # noqa: E731
    ends = [make_pad(1, 0.0, 0.0, ref='A', size_x=0.1, size_y=0.1), make_pad(1, 3.0, 0.3, ref='B', size_x=0.1, size_y=0.1)]
    for why, s, kw in (('locked', tilted(locked=True), {}), ('the board came with it', tilted(), dict(skip=lambda _s: True)),
                       ('no longer than the step', make_seg(0.0, 0.0, 0.09, 0.04, width=0.1), {})):
        b = board([s], pads=ends)
        expect(turn_odd_tracks(b, config, {1}, 0.1, **kw) == ([], []) and b.segments == [s], f'{why}: left alone')

    print('5. beside a pad it is short of')
    near = make_pad(2, 1.5, 0.39, ref='X', size_x=0.2, size_y=0.2)
    s = tilted()
    b = board([s], pads=[*ends, near])
    was = Room(b, config)(1, 0.0, 0.0, 3.0, 0.3, 'F.Cu', 0.1)
    turned, left = turn_odd_tracks(b, config, {1}, 0.1)
    now = min((Room(b, config)(1, p.start_x, p.start_y, p.end_x, p.end_y, 'F.Cu', 0.1) for _s, ps in turned for p in ps), default=None)
    expect(was < -0.005 and turned and not left and now >= was - 2e-4, f'{1000 * was:.0f} microns short before, {1000 * (now or 0):.0f} after')

    over = tilted()
    for what, kw in (('pad X.1 of N2', dict(pads=[*ends, make_pad(2, 1.5, 0.2, ref='X', size_x=0.2, size_y=0.2)])),
                     ('a track of N2', dict(segments=[make_seg(1.5, -1.0, 1.5, 1.0, width=0.1, net_id=2)])),
                     ('a via of N2', dict(vias=[make_via(1.5, 0.3, size=0.45, drill=0.2, net_id=2)]))):
        b = board([over, *kw.get('segments', ())], pads=kw.get('pads', ends), vias=kw.get('vias', ()))
        got = turn_odd_tracks(b, config, {1}, 0.1)
        expect(got == ([], [over]) and over in b.segments and contacts(b, over) == [what], f'on {what}: left as it was drawn, and named ({contacts(b, over)})')
    b = board([over], pads=[*ends, make_pad(2, 1.5, 0.39, ref='X', size_x=0.2, size_y=0.2)])
    expect(contacts(b, over) == [], 'beside a pad it is short of, not on it: no contact')

    bit, ends_ = make_seg(0.0, 0.0, 0.3, 0.2, width=0.1), [make_pad(1, 0.0, 0.0, ref='A', size_x=0.1, size_y=0.1), make_pad(1, 0.3, 0.2, ref='B', size_x=0.1, size_y=0.1)]
    floor = Room(board([bit], pads=ends_), config).hole
    y = 0.2 + math.sqrt((floor + 0.202) ** 2 - 0.2 ** 2)            # (the hole's centre, 2 microns more than the floor off the elbow that turns at (0.2, 0.2))
    hole = make_pad(0, 0.0, y, ref='H', size_x=0.3, size_y=0.3, drill=0.3, pad_type='np_thru_hole')
    got = {}
    for more in (0.0, 0.03):
        ruled = GridRouteConfig(**CONFIG)
        ruled.hole_rules = SimpleNamespace(pad_value=lambda pad, layer, kind='track', far=floor + more: far) if more else None
        b = board([bit], pads=[*ends_, hole])
        b.footprints = {'H': SimpleNamespace(pads=[hole])}
        turned, left = turn_odd_tracks(b, ruled, {1}, 0.1)
        off = [point_to_segment_distance(0.0, y, p.start_x, p.start_y, p.end_x, p.end_y) - 0.2 for _s, ps in turned for p in ps]
        got[more] = off and min(off) - floor, left
    expect(got[0.0][1] == got[0.03][1] == [] and 0.0 <= got[0.0][0] < 0.03 <= got[0.03][0] + 1e-9,
           f'past a hole: by the near elbow as the floor lets it, by the far one where a rule of the board asks 30 microns more ({got})')

    line = tilted()
    b = board([line, *beside(0.215)], pads=ends)
    expect(turn_odd_tracks(b, config, {1}, 0.1) == ([], [line]) and line in b.segments, 'a neighbour on either side as slanted, 14 microns off: no way, the track left and told')

    print('6. a via against the end of a finger')
    b = board([make_seg(0.3, 2.35, 3.0, 2.35, layer='B.Cu', width=0.1)], vias=[make_via(0.3, 2.35, size=0.45, drill=0.2)], pads=[finger])
    out = []
    n = close_soft_joints(out, b, {1}, config)
    got = [s for r in out for s in r['new_segments']]
    expect(n == 1 and len(got) == 1 and clean((got[0].start_x, got[0].start_y), (got[0].end_x, got[0].end_y))
           and math.dist((got[0].start_x, got[0].start_y), (got[0].end_x, got[0].end_y)) < 0.4,
           f'one piece into its end ({[(s.start_x, s.start_y, s.end_x, s.end_y) for s in got]})')
    with tempfile.TemporaryDirectory(prefix='clean_angles_') as tmp:
        late(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
