#!/usr/bin/env python3
"""A pour piece cut off by another net's route of this run is joined by MOVING that route (pour_cut_exchange).

  python3 tests/test_pour_cut_exchange.py

The board: a B.Cu pour of net P over a square board, with a pad of P on each half, and a two-pad net S whose route of
this run runs straight across the pour on B.Cu from one of its pads to the other, cutting the pour in two. KiCad's
refill gives P two pieces holding pads -- the net is open, and no strap of P can cross S's route.

What each check pins:
  1. the transaction joins P (one piece by an independent refill of the board it leaves), S still in one part,
     S's route off the pour's layer where it crossed, and the copper taken and laid returned in the oracle's keys
     on the caller's net ids;
  2. when every way S has left cuts the pour again (one layer only), nothing is kept: the board file's bytes are
     unchanged;
  3. a route the caller did not list as movable is never taken: the board file's bytes are unchanged;
  4. the route laid anew is held to the board's hole_clearance and hole_to_hole rules: the config handed in was made with no board
     and carries neither.

Needs KiCad's python for the refills; exits 77 (a skip, not a pass) without it. Fails on a tree with no
pour_cut_exchange.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FIX = os.path.join(ROOT, 'tests', 'fixtures', 'island_semantics', 'two_islands_smd_stub_via.kicad_pcb')
BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def _u():
    return str(uuid.uuid4())


def build(path):
    """the fixture's split pour, its splitting track made a route between two pads of its own net"""
    t = open(FIX, encoding='utf-8').read()
    old = '(start 10 0.5)\n\t\t(end 10 19.5)'
    assert old in t, 'fixture changed: the splitting track is not where this test expects it'
    t = t.replace(old, '(start 10 1.2)\n\t\t(end 10 18.8)')
    pads = ''.join(
        f'\n\t\t(pad "{n}" thru_hole circle\n\t\t\t(at 0 {y})\n\t\t\t(size 1 1)\n\t\t\t(drill 0.5)\n'
        f'\t\t\t(layers "*.Cu" "*.Mask")\n\t\t\t(net "SIG")\n\t\t\t(uuid "{_u()}")\n\t\t)'
        for n, y in (('1', -8.8), ('2', 8.8)))
    fp = (f'\n(footprint ""\n\t\t(layer "F.Cu")\n\t\t(uuid "{_u()}")\n\t\t(at 10 10)\n'
          f'\t\t(property "Reference" "J1"\n\t\t\t(at 0 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t\t(uuid "{_u()}")\n'
          f'\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t)\n\t\t)'
          f'{pads}\n\t\t(embedded_fonts no)\n\t)\n')
    i = t.rfind(')')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(t[:i] + fp + t[i:])


def pieces(board, name):
    from kicad_exact_fill import exact_clusters, refill_islands_ex
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        isl, st = refill_islands_ex(board)
        nid = next(i for i, n in pcb.nets.items() if n.name == name)
        islands = [(layer, p) for (n, layer), ps in (isl or {}).items() if n == name for p in ps]
        return len([c for c in exact_clusters(pcb, nid, islands) if c.get('has_pads')]), pcb, nid


def config(layers):
    from routing_config import GridRouteConfig
    return GridRouteConfig(layers=list(layers), grid_step=0.1, clearance=0.2, track_width=0.25,
                           via_size=0.6, via_drill=0.3)


def run(board, layers, movable):
    from kicad_oracle import oracle_net_ids_by_name
    from kicad_parser import parse_kicad_pcb
    from pour_cut_exchange import repair_cut_pieces
    with contextlib.redirect_stdout(io.StringIO()):
        caller = parse_kicad_pcb(board)
    ids = oracle_net_ids_by_name(caller.nets)
    log = []
    out = repair_cut_pieces(board, [('GND', (5.0, 10.0, 'B.Cu'), (15.0, 10.0, 'B.Cu'))], movable,
                            config(layers), project_from=board, net_ids_by_name=ids, log=log.append)
    return out, ids, log


def main():
    from kicad_exact_fill import find_kicad_python
    if find_kicad_python() is None:
        print('SKIP: pcbnew python unavailable')
        return 77
    try:
        import pour_cut_exchange                                    # noqa: F401
    except ImportError as e:
        check('pour_cut_exchange exists', False, str(e))
        return 1
    from pour_cut_exchange import _seg_key
    from net_rescue import _net_component_info
    tmp = tempfile.mkdtemp(prefix='cutpiece_test_')
    try:
        board = os.path.join(tmp, 'cut.kicad_pcb')
        build(board)
        n0, pcb0, _ = pieces(board, 'GND')
        sig = next(s for s in pcb0.segments if pcb0.nets[s.net_id].name == 'SIG')
        assert n0 == 2, f'the fixture does not split the pour ({n0} piece(s))'
        movable = {'SIG': ({_seg_key(sig)}, set())}

        # 2. one layer only: every way S has between its pads crosses the pour -- the transaction undoes itself
        before = open(board, 'rb').read()
        out, ids, log = run(board, ['B.Cu'], movable)
        check('2. when every way the route has left cuts the pour again, nothing is kept and the board is unchanged',
              out['repaired'] == [] and open(board, 'rb').read() == before and out['tried'] >= 1,
              f"repaired {out['repaired']}, tried {out['tried']}; {log[-1:] }")

        # 3. the route not listed as movable is never taken
        out, ids, log = run(board, ['F.Cu', 'B.Cu'], {'OTHER': ({('B.Cu', (0, 0), (1, 1))}, set())})
        check('3. a route not listed as movable is never taken: the board is unchanged',
              out['repaired'] == [] and out['tried'] == 0 and open(board, 'rb').read() == before,
              f"repaired {out['repaired']}, tried {out['tried']}")

        # 1. the transaction
        out, ids, log = run(board, ['F.Cu', 'B.Cu'], movable)
        n1, pcb1, sid = pieces(board, 'GND')
        with contextlib.redirect_stdout(io.StringIO()):
            sparts = _net_component_info(pcb1, sid)[0]
        crossing = [s for s in pcb1.segments if s.net_id == sid and s.layer == 'B.Cu'
                    and min(s.start_y, s.end_y) < 17.0 and max(s.start_y, s.end_y) > 3.0]
        keyed = (all(o.net_id == ids['SIG'] for o in out['new_segments'] + out['removed_segments'])
                 and len(out['removed_segments']) == 1 and out['removed_segments'][0].layer == 'B.Cu'
                 and bool(out['new_segments']))
        check("1. the pour is joined by moving the route (and listed whole, so its links leave the reconcile): P in one piece by KiCad's refill, S in one part, S off "
              "the pour's layer where it crossed, its copper returned in the oracle's keys",
              out['repaired'] == ['GND'] and out.get('whole') == ['GND'] and n1 == 1 and sparts == 1 and not crossing
              and keyed,
              f"repaired {out['repaired']}, whole {out.get('whole')}, GND {n0} -> {n1} piece(s), SIG {sparts} part(s), "
              f"{len(crossing)} crossing seg(s), -{len(out['removed_segments'])} +{len(out['new_segments'])} "
              f"seg(s); {[ln for ln in log if 'joined' in ln][:1]}")

        # 4. the moved route is laid under the board's own rules, read for the board the repair has parsed
        build(board)
        with open(board[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n(rule "hole to copper"\n  (constraint hole_clearance (min 0.35mm))\n  (condition "A.NetName != B.NetName"))\n'
                    '(rule "hole to hole"\n  (constraint hole_to_hole (min 0.6mm)))\n')
        import net_rescue
        seen, join = [], net_rescue._rejoin_parts

        def spied(pcb, net_id, cfg, *a, **k):
            seen.append((cfg.hole_rules is not None, cfg.hole_to_hole_clearance))
            return join(pcb, net_id, cfg, *a, **k)
        net_rescue._rejoin_parts = spied
        try:
            run(board, ['F.Cu', 'B.Cu'], movable)
        finally:
            net_rescue._rejoin_parts = join
        check("4. the board's hole_clearance and hole_to_hole rules hold the route laid anew", seen and all(r and h >= 0.6 for r, h in seen), str(seen))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
