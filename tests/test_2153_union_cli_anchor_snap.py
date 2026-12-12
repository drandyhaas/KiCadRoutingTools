#!/usr/bin/env python3
"""#2153: links the #648 source union takes from kicad-cli are snapped too.

`oracle_reconnect` canonicalizes kicad-cli zone anchors (`_snap_zone_anchor`,
#365) because kicad-cli's threaded connectivity names a different anchor point
for the same open from run to run. The snap ran only when the round's link
source was not the exact one (`not _links_from_exact`). In an exact round the
source union still adds kicad-cli links (a net the exact source has no link
on, or a cli link no exact link covers), and those kept their raw, jittered
anchors: the weld started from wherever kicad-cli happened to point, so the
same board routed different copper from run to run.

Each case runs the oracle twice on one board, the two kicad-cli captures
differing only by anchor jitter on the same fill island, and requires
identical copper. The exact-source link of the second case must keep its raw
anchor (#648: exact anchors are true nearest-approach geometry, never
snapped). The link sources are stubbed, so no KiCad is needed; the welds are
routed for real.

    python3 tests/test_2153_union_cli_anchor_snap.py [case-substring ...]
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

# GND: a B.Cu zone over x 1..18 and two GND stubs east of it, both open.
STUB1 = (25.0, 20.0, 34.0, 20.0)
STUB2 = (25.0, 30.0, 34.0, 30.0)

# Two captures of kicad-cli's link for STUB1: the zone end is the same open on
# the same island, its point jittered (the 0.3 mm wobble measured on a real
# board's recheck).
CAPTURES = ((17.30, 17.40), (17.00, 17.10))

# Two captures of kicad-cli's link for the track end of STUB1: two points of
# the same stub, far apart along it.
TRACK_CAPTURES = ((30.0, 20.0), (33.0, 20.0))

# The exact source's link for STUB2, more than 2 mm from the cli link, so the
# union keeps the cli link as "unseen by the exact source".
EXACT_STUB2 = ('GND', (18.0, 30.0, 'B.Cu', 'zone'),
               (25.0, 30.0, 'B.Cu', 'track'))


def _board(path):
    segs = ''.join(
        f'\n  (segment (start {a} {b}) (end {c} {d}) (width 0.2) '
        f'(layer "B.Cu") (net 1))' for a, b, c, d in (STUB1, STUB2))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'''(kicad_pcb (version 20250114) (generator "pcbnew") (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "GND")
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")){segs}
  (zone (net 1) (net_name "GND") (layer "B.Cu") (hatch edge 0.5)
    (connect_pads (clearance 0.2)) (min_thickness 0.2)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts (xy 1 1) (xy 18 1) (xy 18 39) (xy 1 39))))
)
''')


def _run_oracle(exact_links, cli_links):
    """One oracle run over GND with stubbed link sources; returns
    (log, sorted copper)."""
    import kicad_oracle
    import kicad_exact_fill
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    saved = (kicad_exact_fill.exact_unconnected,
             kicad_oracle.kicad_unconnected,
             kicad_exact_fill.refill_islands)
    kicad_exact_fill.exact_unconnected = lambda *a, **k: list(exact_links)
    kicad_oracle.kicad_unconnected = lambda *a, **k: list(cli_links)
    kicad_exact_fill.refill_islands = lambda *a, **k: None
    out = io.StringIO()
    try:
        with tempfile.TemporaryDirectory() as td:
            board = os.path.join(td, 'b.kicad_pcb')
            _board(board)
            cfg = GridRouteConfig(clearance=0.2, track_width=0.2,
                                  via_size=0.6, via_drill=0.3,
                                  layers=['F.Cu', 'B.Cu'],
                                  board_edge_clearance=0.2)
            with contextlib.redirect_stdout(out):
                kicad_oracle.oracle_reconnect(
                    board, ['GND'], cfg, track_via_clearance=0.2,
                    hole_to_hole_clearance=0.2, max_rounds=1)
            pcb = parse_kicad_pcb(board)
    finally:
        (kicad_exact_fill.exact_unconnected, kicad_oracle.kicad_unconnected,
         kicad_exact_fill.refill_islands) = saved
    copper = sorted(
        [('seg', s.layer, round(s.start_x, 4), round(s.start_y, 4),
          round(s.end_x, 4), round(s.end_y, 4), round(s.width, 4))
         for s in pcb.segments]
        + [('via', round(v.x, 4), round(v.y, 4), round(v.size, 4))
           for v in pcb.vias])
    return out.getvalue(), copper


def _cli(capture):
    return [('GND', (capture[0], capture[1], 'B.Cu', 'zone'),
             (STUB1[0], STUB1[1], 'B.Cu', 'track'))]


def _assert_same_copper(exact_links, extra_cli=()):
    runs = [_run_oracle(exact_links, _cli(c) + list(extra_cli))
            for c in CAPTURES]
    for log, copper in runs:
        assert 'kicad-cli link(s) added' in log, \
            f"the source union added no kicad-cli link:\n{log}"
        assert len(copper) > 2, f"no weld landed:\n{log}"
    (log1, c1), (log2, c2) = runs
    assert c1 == c2, (
        "jittered kicad-cli anchors on one island shipped different "
        f"copper:\n  run 1 {c1}\n  run 2 {c2}\n--- log 1\n{log1}"
        f"--- log 2\n{log2}")
    return log1


def test_cli_links_of_a_net_without_exact_links():
    # exact round (an empty list, not None) with nothing on GND: the union
    # passes the net's cli links through
    _assert_same_copper([])
    print("  PASS: both captures weld identical copper (net without exact "
          "links)")


def test_cli_link_unseen_by_exact_source():
    exact = [EXACT_STUB2]
    cli2 = [('GND', (17.6, 29.6, 'B.Cu', 'zone'),
             (25.0, 30.0, 'B.Cu', 'track'))]   # covered by the exact link
    log = _assert_same_copper(exact, cli2)
    assert '1 kicad-cli link(s) added' in log, log
    assert 'GND: (18.00,30.00)<->(25.00,30.00)' in log, \
        f"the exact-source link's anchor was moved (#648):\n{log}"
    print("  PASS: both captures weld identical copper; the exact link "
          "keeps its raw anchor")


def test_cli_track_end_on_one_component():
    # kicad-cli names a different item of the same track component per run
    # (a via in one, a track on another layer in the next): the track end is
    # re-anchored at the nearest approach of its whole component
    links = [[('GND', (17.30, 17.40, 'B.Cu', 'zone'),
               (x, y, 'B.Cu', 'track'))] for x, y in TRACK_CAPTURES]
    runs = [_run_oracle([], l) for l in links]
    for log, copper in runs:
        assert 'kicad-cli link(s) added' in log, log
        assert len(copper) > 2, f"no weld landed:\n{log}"
    (log1, c1), (log2, c2) = runs
    assert c1 == c2, (
        "a kicad-cli track end jittered along one component shipped "
        f"different copper:\n  run 1 {c1}\n  run 2 {c2}\n--- log 1\n{log1}"
        f"--- log 2\n{log2}")
    import re
    anchors = [re.findall(r'GND: \(([-\d.]+,[-\d.]+)\)<->\(([-\d.]+,'
                          r'[-\d.]+)\)', log) for log, _ in runs]
    assert anchors[0] and anchors[0] == anchors[1], (
        "the link anchors (they seed the exact-fill tier and key the retry "
        f"bookkeeping) follow kicad-cli's jitter: {anchors}")
    print("  PASS: both captures weld identical copper from identical "
          "anchors (track end jittered along its component)")


def test_cli_track_ends_anchor_at_the_true_gap():
    # two GND track components, the gap between them mid-span of a
    # many-segment run: the re-anchored ends must be the true closest
    # points of the copper (not the nearest sampled segment endpoint, and
    # not thinned by any sample cap)
    import kicad_oracle
    from kicad_parser import parse_kicad_pcb
    run = [(x + 0.7, 20.0, x + 1.7, 20.0) for x in range(0, 50)]
    stub = [(25.0, 21.5, 25.0, 30.0)]
    segs = ''.join(
        f'\n  (segment (start {a} {b}) (end {c} {d}) (width 0.2) '
        f'(layer "B.Cu") (net 1))' for a, b, c, d in run + stub)
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'gap.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'''(kicad_pcb (version 20250114) (generator "pcbnew") (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "GND")
  (gr_rect (start 0 0) (end 60 40) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")){segs}
)
''')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        net_id = next(n for n, v in pcb.nets.items()
                      if getattr(v, 'name', v) == 'GND')
        comps = kicad_oracle._net_track_components(pcb, net_id)
        got = set()
        for ax, bx in ((3.0, 28.0), (41.0, 26.0)):
            A = (ax, 20.0, 'B.Cu', 'track')
            B = (25.0, bx, 'B.Cu', 'track')
            a, b = kicad_oracle._canon_cli_ends(pcb, net_id, A, B, comps)
            got.add((a, b))
    assert len(got) == 1, f"anchors follow the reported points: {got}"
    (a, b), = got
    assert abs(a[0] - 25.0) < 1e-6 and abs(a[1] - 20.0) < 1e-6, a
    assert abs(b[0] - 25.0) < 1e-6 and abs(b[1] - 21.5) < 1e-6, b
    print("  PASS: track ends anchor at the true 1.5 mm gap from any "
          "reported point")


if __name__ == '__main__':
    sel = sys.argv[1:]
    for _n, _f in list(globals().items()):
        if _n.startswith('test_') and callable(_f) \
                and (not sel or any(s in _n for s in sel)):
            print(_n)
            _f()
