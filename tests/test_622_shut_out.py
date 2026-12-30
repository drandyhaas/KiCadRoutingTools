#!/usr/bin/env python3
"""A net that a group's lanes left no way is joined inside the bus step, the lanes in its way laid again with it (awx/route_bus.py: let_out, _shut_out, _lanes_aside).

  python3 tests/test_622_shut_out.py

The lanes of a bus stand between a ball of no bus and the resistor it leads to; no later step may move them, so on four of 24 boards a net or two shipped open or at a price. While the lanes
are the step's own still, the route step's last question for an open net, asked together with the routes in its way, moves them.

A chip U1 with two lanes to J1, no via allowed about them; X, a pad between the lanes, whose other pad lies beyond the lower one:

1. X is joined, the lower lane goes round it on the other side and is whole, the upper one lies as it lay, and the record names what was asked, joined and moved;
2. where no net has lost its way the board and its summary are handed on as they came, and route.py is not asked;
3. the legs of a pair stay where they are: X stays open, and the record says so;
4. where the board grades worse the ways are not kept, and the record says why;
5. where KiCad's list of missing links is cut off, as on a board of which little is routed yet, our own check counts them;
6. the same right after a lay that left a net of the bus open, before the group is laid again: the lane in its way goes aside, the board is clean, in its own file, its summary with it;
7. a lay that broke a rule, or is clean, is left as it is, and nobody asked.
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
os.environ.pop('AWX_RULES', None)
import route_bus as RB  # noqa: E402
from test_622_other_pads import copper, joined  # noqa: E402
from test_circuit_record import board, pad, part  # noqa: E402

FAILS = []
SIZES = dict(track_width=0.2, fanout_track_width=0.2, via_size=0.45, via_drill=0.2, clearance=0.2)
track = lambda x0, y0, x1, y1, net: f'\t(segment (start {x0} {y0}) (end {x1} {y1}) (width 0.2) (layer "F.Cu") (net "{net}"))\n'        # noqa: E731
CLOSED = lambda x0, x1, n: (f'\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "0e000000-0000-4000-8000-0000000000b{n}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'      # noqa: E731
                            '\t\t(keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
                            f'\t\t(polygon (pts (xy {x0} 7) (xy {x1} 7) (xy {x1} 13) (xy {x0} 13))))\n')
NO_VIAS = ('\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "0e000000-0000-4000-8000-0000000000aa") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
           '\t\t(keepout (tracks allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
           '\t\t(polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))\n')


def ok(what, cond, detail=''):
    print(('ok   ' if cond else 'FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def stage(td, name, a='A', b='B', x=(12.5, 10.3), worse=False, asked=None):
    """_shut_out on the board with the lanes A and B laid: (the board it was given, the one it hands on, its summary, what it said). X: where the pad between them stands"""
    pins = [pad(1, 0, 0, a, (0.5, 0.75)), pad(2, 0, 1, 'N', (0.5, 0.75)), pad(3, 0, 2, b, (0.5, 0.75))]        # (no track between them, however fine)
    parts = [part('U1', 5, 9, pins), part('J1', 20, 9, pins), part('U2', *x, [pad(1, 0, 0, 'X', (0.5, 0.5))]), part('R2', 12.5, 14, [pad(1, 0, 0, 'X', (0.5, 0.5))]), NO_VIAS]
    given, laid = board(td, name + '_given', parts), board(td, name + '_laid', [*parts, track(5, 9, 20, 9, a), track(5, 11, 20, 11, b)])
    js, work = laid[:-len('.kicad_pcb')] + '.summary.json', os.path.join(td, name)
    with open(js, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=[a, b], refused={}), f)
    said, real, alone = [], RB.board_grade, RB.route_alone

    def grade(*args, **k):
        g = real(*args, **k)
        return dict(g, drc=dict(g['drc'], n=1)) if worse and k.get('tag') == 'let_out' else g

    def route(*args, **k):
        if asked is not None:
            asked.append(args[2])
        return alone(*args, **k)
    RB.board_grade, RB.route_alone = grade, route
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            sj = dict(buses=[dict(src='U1', dest='J1', exit=0, summary=js)], grade=real(given, laid, [('U1', ['J1'], [a, b])], work, log=lambda *_a: None))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                out, _js, sj_new = RB._shut_out(given, laid, js, sj, [('U1', 'J1')], said.append, SIZES)
    finally:
        RB.board_grade, RB.route_alone = real, alone
    return laid, out, sj_new, ' '.join(said)


def lay(td, name, spoil=None, block=(0.5, 1.4)):
    """_lanes_aside after a lay that left C open, a pad of another net between its two ends and a lane on either side: (the board before, the lay, the summary it came with and the one after, whether it
    is clean, what was said, how often route.py was asked). SPOIL: the violations its grade names"""
    pins = [pad(1, 0, 0, 'A', (0.5, 0.75)), pad(2, 0, 1, 'C', (0.5, 0.75)), pad(3, 0, 2, 'B', (0.5, 0.75))]
    parts = [part('U1', 5, 9, pins), part('J1', 20, 9, pins), part('U2', 12.5, 10, [pad(1, 0, 0, 'N', block)]), NO_VIAS, CLOSED(2, 4.7, 1), CLOSED(20.3, 23, 2)]
    given, laid = board(td, name + '_given', parts), board(td, name + '_laid', [*parts, track(5, 9, 20, 9, 'A'), track(5, 11, 20, 11, 'B')])
    was, js, own, asked, said, alone = laid.replace('_laid', '_was'), laid[:-len('.kicad_pcb')] + '.summary.json', os.path.join(td, name + '.own.json'), [], [], RB.route_alone
    shutil.copyfile(laid, was)
    with open(own, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=['A', 'B', 'C'], refused={}), f)
    RB.route_alone = lambda *a, **k: asked.append(a[2]) or alone(*a, **k)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            g = RB.board_grade(given, laid, [('U1', ['J1'], ['A', 'B', 'C'])], os.path.join(td, name), log=lambda *_a: None)
            sj = dict(buses=[dict(src='U1', dest='J1', exit=1, summary=own)], grade=g if spoil is None else dict(g, drc=dict(g['drc'], n=spoil)))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                new, clean = RB._lanes_aside(given, laid, js, sj, said.append, SIZES)
    finally:
        RB.route_alone = alone
    return was, laid, sj, new, clean, ' '.join(said), asked


def main():
    with tempfile.TemporaryDirectory(prefix='shut_out_') as td:
        laid, out, sj, said = stage(td, 'one')
        was, now, rec = copper(laid), copper(out), sj.get('shut_out')
        ok('1. the net shut in is joined, and the lane that moved is whole', not joined(laid, 'X') and all(joined(out, n) for n in 'XAB'), (rec, said))
        ok('1. ...the other lane as it lay, the board clean', now['A'] == was['A'] and now['B'] != was['B'] and sj['grade']['open'] == [] and sj['grade']['drc']['n'] == 0, (now, sj['grade']))
        ok('1. ...and said', rec and (rec['asked'], rec['joined'], rec['moved'], rec['left']) == (['X'], ['X'], ['B'], {}) and 'X joined, 1 net(s) laid again with them (B)' in said, (rec, said))
        asked = []
        laid, out, sj, said = stage(td, 'free', x=(12.5, 12.5), asked=asked)
        ok('2. no net shut in: handed on as it came, nobody asked', out == laid and not asked and 'shut_out' not in sj and not said, (out, asked, said))
        laid, out, sj, said = stage(td, 'pair', a='L_P', b='L_N')
        ok("3. a pair's legs stay, and the net open", out == laid and sj['shut_out']['joined'] == [] and list(sj['shut_out']['left']) == ['X'] and 'none joined; left: X' in said, (sj.get('shut_out'), said))
        laid, out, sj, said = stage(td, 'worse', worse=True)
        ok('4. a board that grades worse for it is not kept, and it says so', out == laid and sj['shut_out']['joined'] == [] and 'grades worse' in sj['shut_out']['left']['X'], (sj.get('shut_out'), said))
        import env_knobs
        import kicad_oracle
        import pour_cut_exchange as P
        real, since = (kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli), env_knobs.LAID_SINCE
        kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli = lambda *a, **k: [('X',)] * P.LISTED, lambda *a, **k: 'a kicad-cli'
        try:
            env_knobs.LAID_SINCE = ''
            cut = P._links(laid, laid)
            env_knobs.LAID_SINCE = laid
            own = P._links(laid, laid)
        finally:
            (kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli), env_knobs.LAID_SINCE = real, since
        ok('5. a list cut off is no answer, but for a step that asks between two of its own: there our own check counts', cut is None and own['X'] == 1 and not own['A'], (cut, own))
        was, laid, sj, new, clean, said, asked = lay(td, 'open')
        a, b = copper(was), copper(laid)
        moved = [n for n in 'AB' if b[n] != a[n]]           # (either lane may give way)
        ok('6. a net of the bus left open is joined, a lane in its way aside, the board clean, in its own file', sj['grade']['open'] == ['C'] and clean and all(joined(laid, n) for n in 'ABC')
           and len(moved) == 1 and new['grade']['open'] == [], (moved, new.get('let_out'), said))
        with open(laid[:-len('.kicad_pcb')] + '.summary.json', encoding='utf-8') as f:
            told = json.load(f)
        ok('6. ...its summary says what gave way', told['let_out']['joined'] == ['C'] and told['let_out']['moved'] == moved and told['grade']['open'] == [] and '1 net(s) open and 0 pad(s) walled in' in said, (told.get('let_out'), said))
        was, laid, sj, new, clean, said, asked = lay(td, 'rule', spoil=1)
        ok('7. a lay that broke a rule is none of its business', new is sj and not clean and not asked and copper(laid) == copper(was), (asked, said))
        shut, sj['grade'] = sj['grade'], dict(sj['grade'], open=[], drc=dict(sj['grade']['drc'], n=0))
        ok('7. ...nor a clean one', RB._lanes_aside(laid, laid, laid + '.json', sj, said, SIZES) == (sj, False), shut)
    print(f'\n{"PASS" if not FAILS else "FAIL"}: {len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
