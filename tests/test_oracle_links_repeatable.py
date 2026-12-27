#!/usr/bin/env python3
"""The oracle's copper does not follow kicad-cli's choice of link ends.

kicad-cli's connectivity is threaded and its ratsnest has no tie-break: asked
twice about one unchanged file it names the same gaps by other end points (two
touching tracks of one cluster) and lists them in another order. The source
union (#648) took those ends for copper: a link the exact source already held
came back a second time from KiCad's end, and that second strap was laid or not
by which end it was. What each case pins:

* two answers of kicad-cli for one board, the same gaps with other ends, in
  another order, give one list of links, and one board of copper, with one
  strap over the gap;
* a net KiCad reports complete gets no link, a link inside ONE of our clusters
  (a gap we do not see) keeps KiCad's ends and is counted -- when KiCad, asked
  again, still says so;
* an island of bare fill, which gets no link of ours, does not make a net KiCad
  calls open read as complete;
* a net whose exact link cannot be laid is offered a second way, from the
  copper of the two clusters, equal gaps resolved by coordinates; when the
  exact link was laid, none is;
* the copper that bridges a new barrel to an old one is laid layer by layer in
  one order, not in that of a set of names.

The islands and kicad-cli's answers are canned, so no KiCad is needed.

    python3 tests/test_oracle_links_repeatable.py [case-substring ...]
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))


def _rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# Net A's B.Cu fill in two islands, 1 mm apart, each with tracks far from the
# gap; the right one's two tracks meet at (35, 20).
ISLANDS = {('A', 'B.Cu'): [_rect(1.0, 1.0, 20.0, 39.0),
                           _rect(21.0, 1.0, 39.0, 39.0)]}
TRACKS = [(5, 20, 10, 20), (30, 20, 35, 20), (35, 20, 35, 25)]


def _end(x, y, kind='track'):
    return (float(x), float(y), 'B.Cu', kind)


# One gap, as two calls of kicad-cli name it: the left end on either end of
# its track, the right one on either of its two; and two links on another net.
OTHER = [('B', _end(3, 3), _end(3, 5)), ('B', _end(3, 5), _end(3, 7))]
ANSWER_1 = [('A', _end(10, 20), _end(30, 20))] + OTHER
ANSWER_2 = OTHER[::-1] + [('A', _end(35, 25), _end(5, 20))]


def _board(path):
    s = ''.join(f'\n  (segment (start {a} {b}) (end {c} {d}) (width 0.2) '
                f'(layer "B.Cu") (net "A"))' for a, b, c, d in TRACKS)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'''(kicad_pcb (version 20250114) (generator "pcbnew") (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")){s}
)
''')


def _run_oracle(answer, no_route=False, islands=ISLANDS):
    """One oracle run over net A, kicad-cli answering `answer` until copper is
    laid and nothing after (or a function in its place); (log, the new copper
    as sorted rows)."""
    import kicad_exact_fill
    import kicad_oracle
    import net_rescue
    import plane_region_connector
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    saved = (kicad_oracle.find_kicad_cli, kicad_oracle.kicad_unconnected,
             kicad_exact_fill.refill_islands,
             plane_region_connector.route_plane_connection_wide,
             net_rescue._attempt_edge, kicad_oracle._direct_sliver_weld)

    def cli(board_file, *a, **k):
        laid = len(parse_kicad_pcb(board_file).segments) > len(TRACKS)
        return [] if laid else list(answer)
    kicad_oracle.find_kicad_cli = lambda *a, **k: 'kicad-cli'
    kicad_oracle.kicad_unconnected = answer if callable(answer) else cli
    kicad_exact_fill.refill_islands = \
        lambda *a, **k: {k_: [list(p) for p in v] for k_, v in islands.items()}
    if no_route:
        plane_region_connector.route_plane_connection_wide = \
            lambda *a, **k: (None, 0)
        net_rescue._attempt_edge = lambda *a, **k: (None, None)
        kicad_oracle._direct_sliver_weld = lambda *a, **k: None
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
                r = kicad_oracle.oracle_reconnect(
                    board, ['A'], cfg, track_via_clearance=0.2,
                    hole_to_hole_clearance=0.2, max_rounds=2)
    finally:
        (kicad_oracle.find_kicad_cli, kicad_oracle.kicad_unconnected,
         kicad_exact_fill.refill_islands,
         plane_region_connector.route_plane_connection_wide,
         net_rescue._attempt_edge, kicad_oracle._direct_sliver_weld) = saved
    rows = sorted((s.layer, s.width, s.start_x, s.start_y, s.end_x, s.end_y)
                  for s in r['new_segments'])
    return out.getvalue(), rows + sorted((v.x, v.y) for v in r['new_vias'])


def test_two_answers_one_board():
    log1, one = _run_oracle(ANSWER_1)
    log2, two = _run_oracle(ANSWER_2)
    assert one, f"no strap was laid at all:\n{log1}"
    assert one == two, \
        (f"the same gap, named by other ends, gave other copper:\n{one}\n"
         f"{two}\n{log1}\n{log2}")
    straps = log1.count(' OK ')
    assert straps == 1, f"{straps} straps over one gap:\n{log1}"
    print(f"  PASS: both answers of kicad-cli give the same {len(one)} "
          f"piece(s) of copper, one strap over the one gap")


def test_the_union_of_two_answers():
    from kicad_oracle import union_links
    clusters = {'A': [_cluster(5, 20), _cluster(30, 20), _cluster(30, 30)],
                'C': [_cluster(1, 1)], 'D': [_cluster(2, 2), _cluster(9, 9)]}
    exact = [('A', _end(21, 20), _end(20, 20, 'zone')),
             ('A', _end(21, 30), _end(20, 30, 'zone')),
             ('D', _end(2, 2), _end(9, 9))]
    inside = ('C', _end(1, 1), _end(1, 2))
    want = None
    for cli in ([('A', _end(5, 20), _end(30, 20)),
                 ('A', _end(30, 20), _end(30, 30)), inside] + OTHER,
                OTHER[::-1] + [inside, ('A', _end(30, 30), _end(5, 20)),
                               ('A', _end(30, 20), _end(5, 20))]):
        got = union_links(exact, cli, {'A', 'C', 'D'}, clusters)
        assert want is None or got == want, f"{got}\n{want}"
        want = got
    links, dropped, unseen, left = want
    assert left == 0, want
    assert [l for l in links if l[0] == 'A'] == exact[:2], links
    assert dropped == 1 and not [l for l in links if l[0] == 'D'], \
        f"net D is complete to KiCad, its link must go: {want}"
    assert unseen == 1 and inside in links, \
        f"KiCad's link inside one cluster of ours must stay: {want}"
    print("  PASS: one list of links from both answers; the complete net's "
          "link dropped, the one inside a cluster kept")


def _cluster(x, y):
    p = (float(x), float(y), 'B.Cu')
    return {'islands': [], 'pads': [], 'points': [p], 'copper_points': [p],
            'has_pads': False}


def test_a_second_way_only_where_the_gap_is_open():
    laid, _ = _run_oracle(ANSWER_1)
    assert 'second way' not in laid, \
        f"the exact link was laid, and its gap was worked again:\n{laid}"
    logs = [_run_oracle(a, no_route=True)[0] for a in (ANSWER_1, ANSWER_2)]
    for log in logs:
        ways = [ln.strip() for ln in log.splitlines() if 'second way' in ln]
        assert len(ways) == 1 and '10.00,20.00' in ways[0] \
            and '30.00,20.00' in ways[0], \
            (f"want one second way, between the tracks' ends nearest one "
             f"another, (10,20) and (30,20):\n{log}")
    print(f"  PASS: {ways[0]}")


def test_a_gap_inside_one_cluster_is_asked_for_again():
    """The net is whole, and one call of kicad-cli says it is not."""
    odd = [('A', _end(5, 20), _end(10, 20)), ('A', _end(5, 20), _end(1, 1))]
    joined = {('A', 'B.Cu'): [_rect(1.0, 1.0, 39.0, 39.0)]}
    calls = []

    def once(*a, **k):
        calls.append(k.get('again', False))
        return odd if len(calls) == 1 else []

    def always(*a, **k):
        return odd
    log, rows = _run_oracle(once, islands=joined)
    assert not rows, f"copper laid on a whole net, on one odd answer:\n{log}"
    assert calls[:2] == [False, True], calls
    log, rows = _run_oracle(always, islands=joined)
    assert "reports 2 missing link(s)" in log, \
        f"KiCad says it twice: the links must stand:\n{log}"
    print("  PASS: an odd answer lays nothing, one KiCad repeats is worked")


# Net A's fill in one island under all its tracks and one with nothing on it.
BARE = {('A', 'B.Cu'): [_rect(1.0, 1.0, 39.0, 30.0),
                        _rect(1.0, 32.0, 39.0, 39.0)]}


def test_an_island_of_bare_fill_does_not_hide_an_open_net():
    """A pour that keeps its islands: KiCad asks for the bare one, twice."""
    from kicad_oracle import union_links
    ask = ('A', _end(10, 20), _end(1, 1, 'zone'))
    log, _ = _run_oracle(lambda *a, **k: [ask], no_route=True, islands=BARE)
    assert 'complete' not in log and 'reports 1 missing link(s)' in log, \
        f"KiCad calls the net open, the oracle calls it complete:\n{log}"
    # beside a gap we do hold a link for, the island's link is counted
    gap = ('A', _end(20, 20), _end(21, 20))
    bare = dict(_cluster(5, 35), copper_points=[])
    got = union_links([gap], [gap, ask], {'A'},
                      {'A': [_cluster(20, 20), _cluster(21, 20), bare]})
    assert got == ([gap], 0, 0, 1), got
    print("  PASS: the net stays open, and no link of KiCad's goes uncounted")


def test_equal_gaps_by_coordinates():
    from kicad_oracle import _copper_gap

    def cl(*pts):
        c = _cluster(*pts[0])
        c['copper_points'] = c['points'] = [(float(x), float(y), 'B.Cu')
                                            for x, y in pts]
        return c
    left, right = [(0, 0), (0, 4), (0, 2)], [(3, 2), (3, 0), (3, 4)]
    p, q = (0.0, 0.0, 'B.Cu'), (3.0, 0.0, 'B.Cu')
    got = {_copper_gap([cl(*left), cl(*right)], p, q),
           _copper_gap([cl(*left[::-1]), cl(*right[::-1])], p, q)}
    assert got == {(p, q)}, got
    assert _copper_gap([cl(*left, *right)], p, q) is None
    print("  PASS: three equal gaps, one answer; one cluster has no gap")


def test_layers_come_in_one_order():
    from kicad_oracle import _layers_at
    names = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']
    route = [(0.0, float(i), n) for i, n in enumerate(names)]
    # a stack of layer changes in one barrel, and a leg away from it
    route = [(1.0, 1.0, n) for n in names] + [(2.0, 1.0, 'B.Cu')] + route
    assert _layers_at(route, 1.0, 1.0) == sorted(names), \
        _layers_at(route, 1.0, 1.0)
    assert _layers_at(route, 2.0, 1.0) == ['B.Cu', 'F.Cu']
    print("  PASS: a barrel's layers are bridged in the order of their names")


TESTS = [test_two_answers_one_board, test_the_union_of_two_answers,
         test_a_second_way_only_where_the_gap_is_open,
         test_a_gap_inside_one_cluster_is_asked_for_again,
         test_an_island_of_bare_fill_does_not_hide_an_open_net,
         test_equal_gaps_by_coordinates, test_layers_come_in_one_order]


if __name__ == '__main__':
    only = sys.argv[1:]
    ran = 0
    for t in TESTS:
        if only and not any(o in t.__name__ for o in only):
            continue
        print(f"--- {t.__name__}")
        t()
        ran += 1
    if only and not ran:
        print(f"NO TEST matches {only}")
        sys.exit(2)
    print('ALL PASS')
