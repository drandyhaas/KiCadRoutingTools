#!/usr/bin/env python3
"""A supply pad's via the route step's plan laid gives way to a net it walls in, and the pad gets another
(net_rescue.plan_gives_way with KICAD_PLAN_TOGETHER=1, KICAD_PLAN_TAPS=1).

  python3 tests/test_plan_gives_way_supply.py

The plan gives a poured net's pads their vias in one plan with the signals, and lays them before anything is routed.
A net asked for afterwards, whose only way such a via closed, was asked with the planned signals lifted and never the
vias: it shipped open for a via with room elsewhere.

The board, four copper layers, drawn here and parsed: a wall of net W on the front from edge to edge with one door in
it; net A has a pad either side of it; net G is poured on an inner layer, and its pad P stands beside the door with
the plan's via in front of the door, a track from P to it.

1. A is joined whole through the door, G's via taken up;
2. P has another via of its net, G stands in no more parts, and no copper laid stands nearer another net's than the
   clearance;
3. the copper is where a later pass and the writer look for it: the old via and track are out of the run's channel of
   stub copper (all_swap_vias, all_swap_segments), the new ones in G's result, the board holding exactly those;
4. a via moved once is not taken up again;
5. P with no other place for a via (copper of W under every one but the door's, and the rescue's smaller sizes finding
   none either): the board, the results and the channel are left as they were.

1 to 4 fail on a tree that lifts the planned signals alone; 5 holds there too (the control).
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ['KICAD_PLAN_TOGETHER'] = os.environ['KICAD_PLAN_TAPS'] = '1'

import env_knobs                                                          # noqa: E402
import net_rescue as NR                                                   # noqa: E402
import plan_together as PT                                                # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb                    # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402

env_knobs.refresh()
TRACK = CLEAR = 0.15
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
VIA_AT = (9.4, 10.0)
BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def writer():
    """the board writer of the plan's test of its supply pads"""
    path = os.path.join(ROOT, 'tests', 'test_plan_taps_cut.py')
    src = open(path, encoding='utf-8').read()
    lib = {'__name__': 'lib', '__file__': path}
    exec(compile(src[:src.index('\ndef plan(path')], path, 'exec'), lib)
    return lib['write_board'], lib['FULL']


def ask(td, closed=False):
    write_board, full = writer()
    pads = [('A1', 4.0, 10.0, 'A', 'F.Cu', 0.4, 0.4), ('A2', 16.0, 10.0, 'A', 'F.Cu', 0.4, 0.4),
            ('WU', 10.0, 4.9, 'W', 'F.Cu', 0.4, 9.6), ('WD', 10.0, 15.1, 'W', 'F.Cu', 0.4, 9.6),
            ('P1', 9.0, 11.0, 'G', 'F.Cu', 0.4, 0.4), ('G2', 17.0, 17.0, 'G', 'th', 1.0, 1.0)]
    if closed:                                              # (copper on the back under every place but the door's)
        pads += [('WB1', 7.0, 15.2, 'W', 'B.Cu', 13.4, 9.3), ('WB2', 4.55, 5.35, 'W', 'B.Cu', 8.7, 10.3),
                 ('WB3', 11.3, 4.9, 'W', 'B.Cu', 4.7, 9.3)]
    path = os.path.join(td, f'b{int(closed)}.kicad_pcb')
    write_board(path, pads, [('G', 'In1.Cu', full)])
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    c = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                        grid_step=0.1)
    track = Segment(start_x=9.0, start_y=11.0, end_x=VIA_AT[0], end_y=VIA_AT[1], width=TRACK, layer='F.Cu',
                    net_id=ids['G'])
    via = Via(x=VIA_AT[0], y=VIA_AT[1], size=0.5, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=ids['G'])
    pcb.segments.append(track)
    pcb.vias.append(via)
    c._planned_taps = [{'new_segments': [track], 'new_vias': [via], 'iterations': 0, 'planned': True, 'tap': 'G at P1.1',
                        'net_id': ids['G']}]
    g_result = {'net_name': 'G', 'net_id': ids['G'], 'new_segments': [], 'new_vias': []}
    st = types.SimpleNamespace(pcb_data=pcb, config=c, routed_results={ids['G']: g_result}, results=[g_result],
                               remaining_net_ids=[ids['A']], routed_net_ids=[ids['G']], restore_protected_net_ids=set(),
                               working_obstacles=None, net_obstacles_cache=None, net_history={}, route_index=0,
                               all_swap_segments=[track], all_swap_vias=[via])
    PT.KEPT.clear()
    PT.KEPT.add('X')                                        # (the run had a plan)
    kw = {'after_rescue': True} if 'after_rescue' in NR.plan_gives_way.__code__.co_varnames else {}

    def once():
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            out = NR.plan_gives_way(st, [(n, ids[n]) for n in ('A', 'G')], net_clearances={}, **kw)
        return out, ' | '.join(ln.strip() for ln in buf.getvalue().splitlines() if 'gives way' in ln)
    before = NR._net_component_info(pcb, ids['G'])[0]
    return pcb, ids, c, st, track, via, g_result, before, once


def main():
    from rip_restore import conflict_owner_ids
    with tempfile.TemporaryDirectory() as td:
        pcb, ids, c, st, track, via, g, before, once = ask(td)
        out, said = once()
        a = st.routed_results.get(ids['A']) or {'new_segments': [], 'new_vias': []}
        parts = {n: NR._net_component_info(pcb, ids[n])[0] for n in ('A', 'G')}
        check('1. the net is joined whole through the door, the supply pad\'s via taken up',
              parts['A'] == 1 and not any(v is via for v in pcb.vias) and (out or {}).get('moved') == {'A': ['G at P1.1']},
              said or 'nothing said')
        mine = [v for v in pcb.vias if v.net_id == ids['G']]
        foes = {n: sorted(conflict_owner_ids(pcb, c, {ids[n]}, r['new_segments'], r['new_vias']))
                for n, r in (('A', a), ('G', g))}
        check('2. the pad has another via, its net in no more parts, no conflict', len(mine) == 1 and mine[0] is not via
              and math.hypot(mine[0].x - 9.0, mine[0].y - 11.0) <= PT.TAP_REACH + 0.2 and parts['G'] <= before
              and not any(foes.values()), f'G\'s vias {[(round(v.x, 2), round(v.y, 2)) for v in mine]}, parts {parts}, '
              f'conflicts {foes}')
        held = {id(o) for r in (a, g) for o in r['new_segments'] + r['new_vias']}
        check('3. the old copper is out of the run\'s channel, the new in its net\'s result, the board just those',
              not st.all_swap_segments and not st.all_swap_vias and bool(g['new_vias'])
              and {id(o) for o in pcb.segments + pcb.vias} == held,
              f'channel {len(st.all_swap_segments)} + {len(st.all_swap_vias)}, G\'s result {len(g["new_segments"])} + '
              f'{len(g["new_vias"])}')
        vias = [id(v) for v in pcb.vias]
        st.routed_results.pop(ids['A'], None)               # (asked once more, A open again: the new via stays)
        pcb.segments[:] = [s for s in pcb.segments if s.net_id != ids['A']]
        pcb.vias[:] = [v for v in pcb.vias if v.net_id != ids['A']]
        once()
        now = [id(v) for v in pcb.vias if v.net_id == ids['G']]
        check('4. a via moved once is not taken up again', bool(g['new_vias']) and now == [i for i in vias if i in now]
              and len(now) == 1)

        pcb, ids, c, st, track, via, g, before, once = ask(td, closed=True)
        NR._rejoin_parts = lambda board, n, *_a, **_k: NR._net_component_info(board, n)[0]    # (nor one of a smaller size)
        was = ([id(s) for s in pcb.segments], [id(v) for v in pcb.vias])
        out, said = once()
        check('5. no other place for the pad\'s via: the board, the results and the channel as they were',
              was == ([id(s) for s in pcb.segments], [id(v) for v in pcb.vias]) and ids['A'] not in st.routed_results
              and st.all_swap_vias == [via] and st.all_swap_segments == [track] and not g['new_vias'], said)
    PT.KEPT.clear()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
