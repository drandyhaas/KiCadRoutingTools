#!/usr/bin/env python3
"""#2112: the end-of-run sweep cuts a dead tail that runs past a tee.

`sweep_dangling_via_branches`' dead-tail pass removes a chain rooted at a
vertex (`prune_dead_end_segments`), but a track that runs PAST a same-net tee
has one free end and one anchored end, so the whole-segment prune proposes the
track, the connectivity gate refuses it (the track still carries a pad), and
the tail ships. KiCad reports it as `track_dangling`; the in-run cleanup's
`trim_dangles_past_body_anchor` handles the shape, but it runs before the
plane finalize / reconciliation / strict collapse, so a tail those passes
expose reaches the shipped board.

The late sweep now trims such a tail back to its first body anchor (the tee
included as the anchor it stops at), under the same gate as the vertex tails:
a finished net, pads as connected as before, no new dangling end / via / soft
joint, and locked or keep-input copper untouched.

Board for every case: pad A at (10, 10), pad B at (30, 20); a track from A to
(25, 10) with a tee at (15, 10) feeding B. The 10 mm run past the tee is dead.

    python3 tests/test_2112_late_tee_tail_sweep.py
"""

import os
import subprocess
import sys
import tempfile
from pathlib import Path

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

from kicad_parser import Pad, Segment, Net, PCBData, BoardInfo  # noqa: E402
from pcb_modification import sweep_dangling_via_branches  # noqa: E402
from check_connected import check_net_connectivity  # noqa: E402
from check_weird import check_weird  # noqa: E402
from synth import RoutingBoard  # noqa: E402


def pad(ref, x, y, net=1):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0, local_y=0, size_x=1.0, size_y=1.0, shape='rect',
               layers=['F.Cu'], net_id=net, net_name=f'N{net}', rotation=0.0)


def seg(a, b, net=1, locked=False):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                   width=0.2, layer='F.Cu', net_id=net, locked=locked)


def board(segs, pads, zones=()):
    b = PCBData(footprints={}, nets={1: Net(1, 'N1')}, segments=list(segs),
                vias=[], board_info=BoardInfo(layers={},
                                              copper_layers=['F.Cu', 'B.Cu']),
                pads_by_net={1: list(pads)})
    b.zones = list(zones)
    return b


def tee_board(free_has_pad=False, locked=False, net=1):
    """A -> (25, 10) with a tee at (15, 10) feeding B."""
    host = seg((10, 10), (25, 10), net=net, locked=locked)
    branch = [seg((15, 10), (15, 20), net=net), seg((15, 20), (30, 20), net=net)]
    pads = [pad('A', 10, 10, net=net), pad('B', 30, 20, net=net)]
    if free_has_pad:
        pads.append(pad('C', 25, 10, net=net))
    return board([host] + branch, pads), host


def connected(b, net=1):
    r = check_net_connectivity(net, list(b.segments), list(b.vias),
                               b.pads_by_net.get(net, []), list(b.zones or ()))
    return r.get('connected') is True and not r.get('disconnected_pads')


def dangles(b):
    findings, _ = check_weird(b, thorough=True, tolerance=0.0)
    return [f for f in findings if f['category'] == 'dangling-end']


def test_the_late_sweep_trims_a_tee_tail_to_its_anchor():
    b, host = tee_board()
    assert connected(b)
    assert len(dangles(b)) == 1, dangles(b)
    stats = {}
    removed, vias = sweep_dangling_via_branches(b, {1}, stats=stats)
    assert removed == [host], [(s.start_x, s.start_y, s.end_x, s.end_y)
                              for s in removed]
    assert not vias
    trimmed = stats.get('trim_added') or []
    assert len(trimmed) == 1, stats
    t = trimmed[0]
    ends = {(round(t.start_x, 3), round(t.start_y, 3)),
            (round(t.end_x, 3), round(t.end_y, 3))}
    assert ends == {(10.0, 10.0), (15.0, 10.0)}, ends
    assert connected(b)
    assert not dangles(b), dangles(b)


def test_a_tail_that_carries_a_pad_is_kept():
    b, host = tee_board(free_has_pad=True)
    stats = {}
    removed, _ = sweep_dangling_via_branches(b, {1}, stats=stats)
    assert not removed
    assert host in b.segments
    assert connected(b)


def test_a_locked_tee_tail_is_kept():
    b, host = tee_board(locked=True)
    stats = {}
    removed, _ = sweep_dangling_via_branches(b, {1}, stats=stats)
    assert not removed
    assert host in b.segments


def test_a_zoned_net_keeps_its_tail():
    from types import SimpleNamespace
    b, host = tee_board()
    b.zones = [SimpleNamespace(net_id=1, layer='F.Cu',
                               polygon=[(0, 0), (40, 0), (40, 30), (0, 30)],
                               teardrop=False)]
    stats = {}
    removed, _ = sweep_dangling_via_branches(b, {1}, stats=stats)
    assert not removed
    assert host in b.segments


def test_an_unfinished_net_keeps_its_tail():
    b, host = tee_board()
    # B's pad is still on the board but its copper stops short: the net is
    # unfinished, so the tee tail is the landing site a later step welds to.
    b.segments = [s for s in b.segments
                  if (s.start_x, s.start_y, s.end_x, s.end_y) != (15.0, 20.0, 30.0, 20.0)]
    stats = {}
    removed, _ = sweep_dangling_via_branches(b, {1}, stats=stats)
    assert not removed
    assert host in b.segments


def test_route_py_ships_the_board_without_the_tee_tail(tmp_path=None):
    if tmp_path is None:
        tmp_path = Path(tempfile.mkdtemp(prefix='t2112_'))
    bd = RoutingBoard(w=40, h=30)
    bd.pad('A', 10, 10, 'N1')
    bd.pad('B', 30, 20, 'N1')
    bd.seg(10, 10, 25, 10, 'N1', w=0.2)
    bd.seg(15, 10, 15, 20, 'N1', w=0.2)
    bd.seg(15, 20, 30, 20, 'N1', w=0.2)
    pcb = tmp_path / 'in.kicad_pcb'
    out = tmp_path / 'out.kicad_pcb'
    pcb.write_text(bd.text())
    r = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(REPO, 'py_router', 'route.py'),
                        str(pcb), str(out), '--nets', 'N1',
                        '--layers', 'F.Cu', 'B.Cu'],
                       cwd=REPO, capture_output=True, text=True)
    log = r.stdout + r.stderr
    assert r.returncode == 0, log[-2000:]
    assert 'trimmed 1 tee tail(s)' in log, log[-2000:]
    w = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(REPO, 'py_router', 'check_weird.py'),
                        str(out)], cwd=REPO, capture_output=True, text=True)
    assert 'NO WEIRD THINGS FOUND' in w.stdout, w.stdout[-2000:]


def main():
    fails = []
    tests = [
        test_the_late_sweep_trims_a_tee_tail_to_its_anchor,
        test_a_tail_that_carries_a_pad_is_kept,
        test_a_locked_tee_tail_is_kept,
        test_a_zoned_net_keeps_its_tail,
        test_an_unfinished_net_keeps_its_tail,
        test_route_py_ships_the_board_without_the_tee_tail,
    ]
    for test in tests:
        try:
            test()
        except AssertionError as error:
            fails.append(test.__name__)
            print(f'FAIL {test.__name__}: {error}')
        else:
            print(f'PASS {test.__name__}')
    if fails:
        print(f'\nFAIL ({len(fails)}): ' + ', '.join(fails))
        return 1
    print('\nAll checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
