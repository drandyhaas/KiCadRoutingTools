#!/usr/bin/env python3
"""Whoever asks whether a net is joined, and names its pours, hands over the board too.

A pour joins what its FILL reaches, and the fill is read off the whole board (plane_fill_model). Asked without the board,
check_net_connectivity can go by the pour's outline alone and takes every pad inside it for joined. Fourteen calls asked
that way: the pass that removes dangling vias, the grades of a routed pair's members, the layer swaps, the reports of the
pour step.

1. No call in the programs or the plugin hands over pours without the board (read off the syntax tree).
2. A ground pour cut in two by another net's track, a pad on either half: each of the readers says the two are apart.
3. The class clearances the run's pours are filled at reach the board the last sweep of dangling vias reads again.

    python3 tests/test_pours_are_read_off_the_board.py
"""
import ast
import contextlib
import glob
import io
import os
import sys
import tempfile
from types import SimpleNamespace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

import plane_fill_model as pfm                                  # noqa: E402
from check_weird import check_weird                             # noqa: E402
from diff_pair_custody import _member_connected, audit_pair_members     # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from layer_swap_optimization import _net_connected_pad_locs     # noqa: E402
from pcb_modification import sweep_dangling_via_branches        # noqa: E402
from route_planes import _geometric_plane_verification          # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []


def expect(ok, what, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + ('' if ok else f'  {detail}'))
    if not ok:
        FAILS.append(what)


def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a, **k)


def calls_without_a_board():
    """([where a call names pours and no board], how many calls were read)"""
    files = [f for d in ('py_router', 'py_placer', 'kicad_routing_plugin')
             for f in sorted(glob.glob(os.path.join(ROOT, d, '**', '*.py'), recursive=True))]
    bad, seen = [], 0
    for path in files:
        with open(path, encoding='utf-8') as fh:
            tree = ast.parse(fh.read())
        names = {'check_net_connectivity'} | {a.asname for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)
                                              for a in n.names if a.name == 'check_net_connectivity' and a.asname}
        for n in ast.walk(tree):
            if not isinstance(n, ast.Call) or getattr(n.func, 'id', getattr(n.func, 'attr', None)) not in names:
                continue
            seen += 1
            by = {k.arg: k.value for k in n.keywords}
            pours = n.args[4] if len(n.args) > 4 else by.get('zones')
            if pours is None or ast.unparse(pours) in ('[]', 'None', '()'):
                continue
            if not {'pcb_data', 'fill_model_for', None} & set(by):
                bad.append(f'{os.path.relpath(path, ROOT)}:{n.lineno}')
    return bad, seen


def cut_board(path, cut=True):
    """A ground pour on F.Cu with a pad on its left and one on its right half, another net's track from edge to edge between
    them; a ground via on the left half, on nothing but the pour; a bit of ground track shut in by a ring on the right."""
    b = RoutingBoard(w=60, h=40)
    b.pad('C1', 10, 20, 'GND')
    b.pad('C2', 50, 20, 'GND')
    b.seg(10, 20, 14, 20, 'GND', w=0.3)
    b.seg(50, 20, 46, 20, 'GND', w=0.3)
    b.via(18, 8, 'GND', uid='bare-via')
    b.seg(48, 32, 50, 32, 'GND', w=0.3)
    b.ring([(46, 30), (52, 30), (52, 34), (46, 34)], 'SIG')
    if cut:
        b.seg(30, 0.2, 30, 39.8, 'SIG', w=0.3)
    b.items.append('  (zone (net %d) (net_name "GND") (layer "F.Cu") (uuid "synth-pour") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) '
                   '(min_thickness 0.2) (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 1 1) (xy 59 1) (xy 59 39) (xy 1 39))))' % b.net('GND'))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.1}}}}')
    return parse_kicad_pcb(path)


def readers(tmp):
    for cut in (True, False):
        path = os.path.join(tmp, f'cut_{cut}.kicad_pcb')
        pcb = cut_board(path, cut)
        gnd, sig = (next(i for i, n in pcb.nets.items() if n.name == name) for name in ('GND', 'SIG'))
        how = 'cut in two' if cut else 'whole'
        expect(_member_connected(pcb, gnd) is not cut, f'the pour {how}: a pair member')
        pair = SimpleNamespace(p_net_id=gnd, n_net_id=sig)
        expect(audit_pair_members(pcb, [('GND', pair)])['GND']['p'] is not cut, f'the pour {how}: the audit of pairs')
        expect(bool(_net_connected_pad_locs(pcb, gnd, 0.05)) is not cut, f'the pour {how}: the pads a layer swap must not part')
        got = quiet(_geometric_plane_verification, path, [gnd], ['GND'], ['F.Cu'])[gnd]
        expect(got['failed'] == int(cut), f'the pour {how}: the pour step counts its pads', got)
        # (KiCad's via_dangling: a via on one layer. On a net not all joined it stays: the next step may weld to it)
        _segs, vias = quiet(sweep_dangling_via_branches, pcb, {gnd})
        expect(len(vias) == (0 if cut else 1), f'the pour {how}: the bare via {"stays" if cut else "goes"}', len(vias))
    pcb = cut_board(os.path.join(tmp, 'ring.kicad_pcb'), False)
    found, _skipped = check_weird(pcb)
    islands = [(round(f['x']), round(f['y'])) for f in found if f['category'] == 'orphan-island' and f['net'] == 'GND']
    expect(islands == [(49, 32)], 'a bit of track shut in by a ring is no part of the pour round it', islands)


def class_clearances():
    """route.py reads the board it has written once more for its last sweep; the plugin sweeps a copy of its own."""
    a, b = SimpleNamespace(), SimpleNamespace()
    pfm.set_board_net_clearances(a, {3: 0.4})
    pfm.set_board_net_clearances(b, pfm.board_net_clearances(a))
    expect(pfm.board_net_clearances(b) == {3: 0.4} and pfm.board_net_clearances(SimpleNamespace()) == {}, 'the map goes from board to board')
    with open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8') as fh:
        tree = ast.parse(fh.read())
    sweep = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_late_dangling_via_sweep1166')
    called = {getattr(n.func, 'id', '') for n in ast.walk(sweep) if isinstance(n, ast.Call)}
    expect('set_board_net_clearances' in called, 'the last sweep hands it on')


def main():
    print('1. the calls')
    bad, seen = calls_without_a_board()
    expect(seen > 60, f'{seen} calls read')
    expect(not bad, 'each that names pours names the board', ', '.join(bad))
    print('2. the readers')
    with tempfile.TemporaryDirectory(prefix='pours_') as tmp:
        readers(tmp)
    print('3. the class clearances')
    class_clearances()
    print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
