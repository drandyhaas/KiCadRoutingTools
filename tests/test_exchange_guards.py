#!/usr/bin/env python3
"""The guards of the route step's transactions, which move another net's route of the run out of a way
(net_rescue._exchange_gap, pour_cut_exchange.repair_cut_pieces):

  python3 tests/test_exchange_guards.py

1. A net this very step length- or time-matched is refused a move, as the project's record of it would refuse it: the
   step notes the match (protected_nets.note_protection_candidates) and writes it to the project only at its end, so
   the project's map alone let a transaction take a matched net's meanders and join it again unmatched. A net the
   step noted nothing for stays movable (control).
2. net_rescue._rejoin_parts, joining a moved net again, takes back at once a way that leaves the net in no fewer
   parts, whatever the commit's own clean-up does with it (here a commit that keeps what it is given): kept, it
   would ship with the transaction. It reports no rung for it.
3. ...and reports the rung of a way it keeps, which net_rescue._note_rungs then discloses as the rescue discloses its
   own joins: a clearance below the run's and a narrower track as design_rules rows (fab_tiers' ledger), and the
   board's running minimum clearance lowered -- else the copper ships below the floor the project is written with.
   A way asked at its net's own width may have a neck in it: that is named, by the width it was drawn at.

Checks 1, 2, 2b and 3 fail on a tree without these guards (2b and 3 for want of `used_out`).
"""
import contextlib
import io
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo                                        # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board():
    """net A: two pads 5 mm apart, nothing joining them (two parts); net M: one pad"""
    nets = {1: make_net(1, 'A'), 2: make_net(2, 'M'), 3: make_net(3, 'FREE')}
    a1 = make_pad(1, 0.0, 0.0, ref='U1', num='1', net_name='A')
    a2 = make_pad(1, 5.0, 0.0, ref='U2', num='1', net_name='A')
    m1 = make_pad(2, 0.0, 3.0, ref='U3', num='1', net_name='M')
    f1 = make_pad(3, 5.0, 3.0, ref='U4', num='1', net_name='FREE')
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-2, -2, 8, 6))
    pcb = make_pcb(nets=nets, pads_by_net={1: [a1, a2], 2: [m1], 3: [f1]}, board_info=bi)
    for p in (a1, a2):
        nets[1].pads.append(p)
    nets[2].pads.append(m1)
    nets[3].pads.append(f1)
    return pcb


def main():
    import net_rescue as NR
    import protected_nets as PN

    print('1. a net this step matched is refused a move')
    pcb = board()
    PN.consume_protection_candidates()
    PN.note_protection_candidates({'M': 'length-matched'})
    try:
        r_m, r_f = PN.exchange_refusal(pcb, 2), PN.exchange_refusal(pcb, 3)
    finally:
        PN.consume_protection_candidates()
    check("1. the step's own length-matched net is refused ('length-matched'), a net noted nothing for is not",
          r_m == 'length-matched' and r_f is None, f'M -> {r_m!r}, FREE -> {r_f!r}')

    cfg = GridRouteConfig(track_width=0.2, clearance=0.2, via_size=0.5, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
    rung = replace(cfg, clearance=0.1, track_width=0.12)
    real = NR._attempt_edge

    print('2. a way that joins nothing is taken back')
    import pcb_modification as PM
    pcb = board()
    NR._attempt_edge = lambda *a, **k: ({'new_segments': [make_seg(1.0, -1.5, 4.0, -1.5, net_id=1, width=0.12)],
                                         'new_vias': []}, rung)
    real_add = PM.add_route_to_pcb_data

    def plain_add(pcb_data, result, debug_lines=False, trace_event='route'):
        pcb_data.segments.extend(result['new_segments'])
        pcb_data.vias.extend(result.get('new_vias') or [])
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    PM.add_route_to_pcb_data = plain_add
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = NR._rejoin_parts(pcb, 1, cfg, {}, 1)
        left = len([s for s in pcb.segments if s.net_id == 1])
        pcb2, used, err = board(), [], None
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                NR._rejoin_parts(pcb2, 1, cfg, {}, 1, used_out=used)
        except TypeError as e:
            err = e
    finally:
        NR._attempt_edge = real
        PM.add_route_to_pcb_data = real_add
    check('2. the net stays in its two parts and the way joining nothing is off the board',
          got == 2 and left == 0, f'parts {got}, net A segments left {left}')
    check('2b. ...and no rung is reported for it', err is None and used == [],
          f'rungs {used}' + (f', {type(err).__name__}: {err}' if err else ''))

    print('3. a kept way\'s rung is reported and disclosed')
    import fab_tiers as F
    pcb = board()
    NR._attempt_edge = lambda *a, **k: ({'new_segments': [make_seg(0.0, 0.0, 5.0, 0.0, net_id=1, width=0.12)],
                                         'new_vias': []}, rung)
    used = []
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = NR._rejoin_parts(pcb, 1, cfg, {}, 1, used_out=used)
            F.reset_ledger()
            NR._note_rungs(pcb, cfg, used, 'test: a moved net joined again')
        rows = [r for r in F._LEDGER['narrowed'] if r.get('site') == 'test: a moved net joined again']
        err = None
    except Exception as e:                                      # noqa: BLE001
        got, rows, err = None, [], e
    finally:
        NR._attempt_edge = real
        F.reset_ledger()
    kinds = sorted(r['kind'] for r in rows)
    check('3. the net is joined, its rung reported, and the rung disclosed: a clearance and a track-width row, the '
          "board's minimum clearance at the rung's",
          err is None and got == 1 and [u[:2] for u in used] == [(1, rung)] and kinds == ['clearance', 'track_width']
          and abs((getattr(pcb.board_info, 'min_clearance_used', None) or 9) - 0.1) < 1e-9,
          f'parts {got}, rungs {len(used)}, rows {kinds}, min clearance {getattr(pcb.board_info, "min_clearance_used", None)}'
          + (f', {type(err).__name__}: {err}' if err else ''))

    # ...of a way at its net's own width the neck in it, layer by layer: what a layer asks for itself is no narrowing
    ohms = replace(cfg, net_layer_widths={1: {'F.Cu': 0.2, 'B.Cu': 0.15}})

    def named(*tracks):
        F.reset_ledger()
        way = {'new_segments': [make_seg(0.0, 0.0, 5.0, 0.0, net_id=1, width=w, layer=L) for w, L in tracks], 'new_vias': []}
        NR._note_rungs(pcb, ohms, [(1, ohms, way)], 'test')
        rows = [(r['requested'], r['delivered']) for r in F._LEDGER['narrowed'] if r['kind'] == 'track_width']
        F.reset_ledger()
        return rows
    got = named((0.2, 'F.Cu'), (0.12, 'F.Cu')), named((0.2, 'F.Cu'), (0.15, 'B.Cu')), named((0.2, 'F.Cu'), (0.1, 'B.Cu'))
    check('3b. a neck in a way at the own width is named by the width it was drawn at', got == ([(0.2, 0.12)], [], [(0.15, 0.1)]), got)

    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
