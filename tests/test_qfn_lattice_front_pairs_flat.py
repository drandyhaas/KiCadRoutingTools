#!/usr/bin/env python3
"""A PAIR WHOSE DESTINATION STANDS IN FRONT ON THE PADS' LAYER IS NOT DIVED (awx/lattice_qfn.py PAIR_FRONT_FLAT,
dest_in_front; awx/qfn_lattice.py kept_as_laid): its legs are held on the pads' layer, no via, and such a pair is
never kept as laid dived -- it is left to the route as flush stubs.

  python3 tests/test_qfn_lattice_front_pairs_flat.py

1. On a generated pair bench (tests/stress/qfn_synth) laid by lay_part alone: the pair whose two destinations -- the
   nearest pad of each net on another part, read here off the board -- are pads on the pads' layer alone, ahead of the
   pair's face past its pads, no farther to the side than ahead, with no pad of another net in the strip from the
   pair's pads to them, is recorded so (dest_in_front), laid on the pads' layer with no via, and left to the route.
2. The same bench with a pad of another net set in that strip: the pair is not held (the room in front is not open).
3. A pair laid together, dived by vias side by side, its legs not crossing, is kept as laid -- unless its record says
   its destination stands in front.
4. The part's QFN_FANOUT_PATH line names a pair kept as laid (dived) rather than counting it only among the pairs
   not laid as pairs.
"""
import contextlib
import copy
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'), os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'),
                os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

BENCH = 'q40p4dp/random/0'
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def in_front(pcb, ref, faces, pad_layer, a, b, track, clearance):
    """the pair on pads a, b: its two destinations pads on the pads' layer alone, ahead of its face past its pads,
    within 45 degrees of its way out, and no pad of another net in the strip to them -- read off the board (shapely)"""
    import lattice_array as RE
    from shapely.geometry import LineString, box
    f = next(f for f, ps in faces.items() if any(p.pad_number == a.pad_number for p in ps))
    d = RE._NRM[f]
    mx, my = (a.global_x + b.global_x) / 2, (a.global_y + b.global_y) / 2
    edge = max((abs(d[0]) * p.size_x + abs(d[1]) * p.size_y) / 2 for p in (a, b))
    cu = set(pcb.board_info.copper_layers)
    qs = []
    for p in (a, b):
        oth = RE.lane_dest_pads(pcb, ref, p.net_id)
        if not oth:
            return False
        q = min(oth, key=lambda q: (math.hypot(q.global_x - p.global_x, q.global_y - p.global_y), q.component_ref))
        if q.drill or [l_ for l_ in q.layers if l_ in cu] != [pad_layer]:
            return False
        ahead = (q.global_x - mx) * d[0] + (q.global_y - my) * d[1]
        side = abs((q.global_x - mx) * d[1] - (q.global_y - my) * d[0])
        if ahead <= edge or side > ahead:
            return False
        qs.append(q)
    strip = LineString([(mx + edge * d[0], my + edge * d[1]),
                        ((qs[0].global_x + qs[1].global_x) / 2, (qs[0].global_y + qs[1].global_y) / 2)])
    half = math.hypot(a.global_x - b.global_x, a.global_y - b.global_y) / 2 + track + clearance
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.net_id in (a.net_id, b.net_id) or p.pad_type == 'np_thru_hole' or not (p.drill or pad_layer in p.layers):
                continue
            if strip.distance(box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2,
                                  p.global_x + p.size_x / 2, p.global_y + p.size_y / 2)) < half - 1e-9:
                return False
    return True, strip


def main():
    import qfn_bench as QB
    import qfn_lattice as QL
    import lattice_array as RE
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory(prefix='front_pairs_') as td:
        with contextlib.redirect_stdout(io.StringIO()):
            raw, spec = QB.build(BENCH, td)
            pcb = parse_kicad_pcb(raw)
        run_utils.evidence(raw, 'the generated pair bench')
        ref = spec['ref']
        sizes = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
        rules = QL.lattice_rules(sizes, QL.grid_for(pcb, ref), {})
        fp = pcb.footprints[ref]
        faces = RE.qfn_geometry(fp)['faces']
        pad_layer = next(l_ for l_ in fp.pads[0].layers if l_ in pcb.board_info.copper_layers)
        by_net = {p.net_name: p for p in fp.pads if p.net_name}

        def lay(board):
            with contextlib.redirect_stdout(io.StringIO()):
                rep, cop = QL.lay_part(board, ref, rules, plan=True, log=lambda *a, **k: None)
            return rep, cop
        rep, cop = lay(pcb)
        front = []
        for nm, v in sorted((rep.get('pairs') or {}).items()):
            nets = v.get('nets') or []
            if len(nets) == 2 and not v.get('crossed'):
                got = in_front(pcb, ref, faces, pad_layer, by_net[nets[0]], by_net[nets[1]], rules['track'], rules['clearance'])
                if got:
                    front.append((nm, got[1]))
        ok('1. the bench carries a pair whose destination stands in front, the room open', bool(front), sorted(rep.get('pairs') or {}))
        _cop2, left = QL.leave_pairs_to_route(rep, {'tracks': list(cop['tracks']), 'vias': list(cop['vias'])})
        for nm, _strip in front:
            v = rep['pairs'][nm]
            ok(f'1. {nm}: recorded as a pair whose destination stands in front', bool(v.get('dest_in_front')), v)
            ok(f'1. {nm}: laid on the pads\' layer ({pad_layer})', v.get('layer') == pad_layer, v.get('layer'))
            ok(f'1. {nm}: takes no via', v.get('vias') == 'none', v.get('vias'))
            ok(f'1. {nm}: left to the route', nm in left and not QL.kept_as_laid(v), (left, v))
        # (2. a pad of another net set in the strip in front of the pair: the room is not open, the pair not held)
        if front:
            nm, strip = front[0]
            mid = strip.interpolate(0.5, normalized=True)
            board = copy.copy(pcb)
            board.footprints = dict(pcb.footprints)
            other = next(f_ for r_, f_ in pcb.footprints.items() if r_ != ref and f_.pads)
            plug = copy.copy(other)
            pad = copy.copy(other.pads[0])
            pn_, nn_ = rep['pairs'][nm]['nets']
            pad.net_id = next(i for i in pcb.nets if i and i not in (by_net[pn_].net_id, by_net[nn_].net_id))
            pad.global_x, pad.global_y = mid.x, mid.y
            pad.size_x = pad.size_y = 0.3
            pad.layers = [pad_layer]
            pad.drill = 0.0
            pad.pad_type = 'smd'
            plug.pads = [pad]
            board.footprints['PLUG1'] = plug
            rep2, _c = lay(board)
            ok(f'2. {nm}: with a pad of another net in its way there, not held',
               not (rep2.get('pairs') or {}).get(nm, {}).get('dest_in_front'), (rep2.get('pairs') or {}).get(nm))
    # (3. kept as laid)
    dived = {'together': True, 'vias': 'side by side', 'crossed': False, 'legs_cross': False}
    ok('3. a pair dived by vias side by side is kept as laid', QL.kept_as_laid(dict(dived)))
    ok('3. ...not where its destination stands in front', not QL.kept_as_laid(dict(dived, dest_in_front=True)))
    # (4. the disclosure)
    from qfn_fanout import lattice_method as LM
    LM.LAST_PARTS['U9'] = dict(path='lattice', why='the lattice laid the part', lanes=4, out=4, vias=2, pairs=1,
                               pairs_together=0, pairs_left_to_route=[], pairs_kept_as_laid=['A_P/A_N'])
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        LM._say('U9')
    LM.LAST_PARTS.pop('U9', None)
    ok('4. the path line names the pair kept as laid', '1 kept as laid' in buf.getvalue(), buf.getvalue())
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
