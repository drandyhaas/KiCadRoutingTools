#!/usr/bin/env python3
"""The end-of-run widening to a rule region's track_width MINIMUM keeps the
clearance, and a track it leaves narrow is disclosed (#1843).

Where a region's `track_width` rule sets a `min` above the width a run
draws, `area_clearance.raised_run_copper` draws the copper a pass laid
without the per-route width pass -- a coupled pair, a tap, a pad-entry jog,
rescue geometry -- at the minimum inside the region (the cleanup pipeline's
`split_results`, and route.py's end-of-run pass). That copper was laid with
no search on a map whose keep-outs reserve the wider track, and the widening
used to grade nothing: a piece standing the clearance off another net at the
run's width was drawn wider and shipped inside it. Every board here is
synthetic.

  1. a 0.2 mm piece 0.22 mm off another net's track, in a room whose rule
     asks 0.3 mm, under a 0.2 mm clearance: drawn at 0.3 mm it would stand
     0.17 mm off, so it is left at 0.2 mm and named in the pass's `kept`;
     a piece of another net with room in the same room is drawn at 0.3 mm;
     the board's copper is as it was but for the widened piece;
  2. two pieces of two nets side by side, each with room for its own
     widening but not for both: one is widened, the other left narrow, and
     the two keep the clearance;
  3. the census of the shipped copper (`width_shortfall_census`, JSON_SUMMARY
     `area_width_shortfalls`) names the rule, the net and the count of the
     piece left narrow, and leaves input copper, the widened piece and a
     track outside the room out;
  4. inert without a minimum: a room whose rule asks a width the run already
     draws widens and censuses nothing.

    python3 tests/test_dru_region_widen_clearance.py
"""
import inspect
import json
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import evidence  # noqa: E402

FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


NETS = {'N': 1, 'M': 2, 'P': 3, 'Q': 4}

ROOM = ('  (zone (layer "F.Cu") (uuid "c0000000-0000-0000-0000-000000000001") (name "ROOM")\n'
        '    (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
        '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) '
        '(footprints allowed))\n'
        '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
        '    (polygon (pts (xy 100 95) (xy 110 95) (xy 110 105) (xy 100 105))))\n')


def _board():
    return ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
            ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
            ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
            ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
            + ''.join(f' (net {i} "{n}")' for n, i in NETS.items()) + '\n'
            ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
            '(fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-0000-0000-000000000001"))\n'
            + ROOM + ')\n')


def _write(td, name, width_min):
    stem = os.path.join(td, name)
    with open(stem + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(_board())
    with open(stem + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {
                       'min_clearance': 0.05, 'min_track_width': 0.05,
                       'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'meta': {'version': 4}, 'classes': [{
                       'name': 'Default', 'clearance': 0.2, 'track_width': 0.2,
                       'via_diameter': 0.45, 'via_drill': 0.3}],
                       'netclass_patterns': []}}, fh)
    with open(stem + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n(rule "room" (constraint track_width (min %smm)) '
                 '(condition "A.insideArea(\'ROOM\')"))\n' % width_min)
    return evidence(stem + '.kicad_pcb', 'the board')


def _config(board):
    """(a routing config at 0.2 / 0.2 with the board's rules installed, the
    board)."""
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=0.2,
                              track_width=0.2)
        install_layer_clearances(cfg, None, board, pcb, net_keepouts=True)
    return cfg, pcb


def _gap(a, b):
    """Edge-to-edge distance of two tracks."""
    from shapely.geometry import LineString
    return (LineString([(a.start_x, a.start_y), (a.end_x, a.end_y)]).distance(
        LineString([(b.start_x, b.start_y), (b.end_x, b.end_y)])) - (a.width + b.width) / 2.0)


def _split(pcb, cfg, segs):
    """`split_results` over the run's tracks ``segs`` (laid on ``pcb``),
    with its console."""
    import contextlib
    import io
    from area_clearance import split_results
    pcb.segments = list(pcb.segments) + list(segs)
    results = [{'new_segments': list(segs)}]
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        split_results(results, pcb, cfg)
    return results, buf.getvalue()


def _inside(pcb, net):
    """The tracks of ``net`` whose copper meets the room."""
    from shapely.geometry import LineString, box
    room = box(100.0, 95.0, 110.0, 105.0)
    return [s for s in pcb.segments if s.net_id == NETS[net]
            and room.distance(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]))
            < s.width / 2.0 - 1e-9]


def one_neighbour():
    print("1. a piece with no room for the minimum stays narrow; one with room is widened")
    import area_clearance
    from synth import make_seg
    with tempfile.TemporaryDirectory() as td:
        cfg, pcb = _config(_write(td, 'one', 0.3))
        area = getattr(cfg, 'area_clearance', None)
        ok(area is not None and any(getattr(r, 'min_width', None) == 0.3 for r in area.regions),
           "the room's 0.3 mm minimum above the run's 0.2 mm is a region")
        if area is None:
            return
        # another net's track (input copper: locked), and N's piece 0.22 mm off it
        m = make_seg(102, 100, 108, 100, net_id=NETS['M'], width=0.2, locked=True)
        pcb.segments = list(pcb.segments) + [m]
        n = make_seg(102, 100.42, 108, 100.42, net_id=NETS['N'], width=0.2)
        p = make_seg(102, 103, 108, 103, net_id=NETS['P'], width=0.2)
        ok(abs(_gap(n, m) - 0.22) < 1e-9, f"N stands {_gap(n, m):.3f} mm off M at 0.2 mm")
        kept = []
        pairs = area_clearance.split_run_copper(area, [n, p])
        before = [(s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in pcb.segments]
        graded = 'board' in inspect.signature(area_clearance.raised_run_copper).parameters
        ok(graded, "the widening grades a piece against the board it stands on")
        out = (area_clearance.raised_run_copper(area, cfg, [n, p], pairs, board=pcb, kept=kept)
               if graded else area_clearance.raised_run_copper(area, cfg, [n, p], pairs))
        got = {s.net_id: ps for s, ps in out}
        ok([(s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in pcb.segments] == before,
           "the board's own copper is as it was after the grade")
        ok(NETS['N'] not in got and n.width == 0.2,
           f"N's piece is left as it was, 0.2 mm: {[x.width for x in got.get(NETS['N'], [n])]}")
        ok(len(kept) == 1 and kept[0].net_id == NETS['N'] and abs(kept[0].width - 0.2) < 1e-9,
           f"and named as kept below the minimum: {[(k.net_id, k.width) for k in kept]}")
        ok(NETS['P'] in got and [round(x.width, 4) for x in got[NETS['P']]] == [0.3],
           f"P's piece, with room, is drawn at 0.3 mm: "
           f"{[x.width for x in got.get(NETS['P'], [])]}")
        # the whole pass, as the cleanup pipeline runs it
        cfg, pcb = _config(_write(td, 'one_b', 0.3))
        m = make_seg(102, 100, 108, 100, net_id=NETS['M'], width=0.2, locked=True)
        pcb.segments = list(pcb.segments) + [m]
        n = make_seg(102, 100.42, 108, 100.42, net_id=NETS['N'], width=0.2)
        p = make_seg(102, 103, 108, 103, net_id=NETS['P'], width=0.2)
        results, log = _split(pcb, cfg, [n, p])
        ns, ps = _inside(pcb, 'N'), _inside(pcb, 'P')
        ok(ns and all(abs(s.width - 0.2) < 1e-9 for s in ns),
           f"split_results leaves N at 0.2 mm: {sorted({s.width for s in ns})}")
        gaps = [_gap(a, m) for a in ns]
        ok(gaps and min(gaps) >= 0.2 - 1e-6,
           f"and N keeps the 0.2 mm clearance from M: {round(min(gaps), 4) if gaps else None}")
        ok(ps and all(abs(s.width - 0.3) < 1e-9 for s in ps),
           f"draws P at 0.3 mm: {sorted({s.width for s in ps})}")
        new = [s for r in results for s in r['new_segments']]
        ok(sorted({round(s.width, 4) for s in new if s.net_id == NETS['P']}) == [0.3]
           and all(any(s is x for x in pcb.segments) for s in new),
           "and the results and the board hold the same pieces")
        ok("Rule-area track_width (#1843): 1 piece(s) left below a region's minimum" in log,
           f"and says one piece was left below the minimum: {log.strip()[-300:]}")


def side_by_side():
    print("2. two pieces with room for one widening, not for both")
    from synth import make_seg
    with tempfile.TemporaryDirectory() as td:
        cfg, pcb = _config(_write(td, 'two', 0.3))
        # 0.27 mm apart at 0.2 mm: one widened leaves 0.22, both 0.17
        a = make_seg(102, 100, 108, 100, net_id=NETS['N'], width=0.2)
        b = make_seg(102, 100.47, 108, 100.47, net_id=NETS['Q'], width=0.2)
        _split(pcb, cfg, [a, b])
        na, nb = _inside(pcb, 'N'), _inside(pcb, 'Q')
        widths = sorted(round(max(s.width for s in x), 4) for x in (na, nb) if x)
        ok(widths == [0.2, 0.3], f"one is drawn at 0.3 mm, the other left at 0.2: {widths}")
        gaps = [_gap(x, y) for x in na for y in nb]
        ok(gaps and min(gaps) >= 0.2 - 1e-6,
           f"and the two keep the clearance: {round(min(gaps), 4) if gaps else None}")


def census():
    print("3. the census of the shipped copper")
    import area_clearance
    from routing_common import segment_identity
    from synth import make_seg
    census_fn = getattr(area_clearance, 'width_shortfall_census', None)
    ok(census_fn is not None, "a census names the tracks shipped below a minimum")
    with tempfile.TemporaryDirectory() as td:
        cfg, pcb = _config(_write(td, 'census', 0.3))
        m = make_seg(102, 100, 108, 100, net_id=NETS['M'], width=0.2)
        pcb.segments = list(pcb.segments) + [m]
        n = make_seg(102, 100.42, 108, 100.42, net_id=NETS['N'], width=0.2)
        p = make_seg(102, 103, 108, 103, net_id=NETS['P'], width=0.2)
        far = make_seg(112, 100, 118, 100, net_id=NETS['Q'], width=0.2)
        _split(pcb, cfg, [n, p, far])
        if census_fn is None:
            return
        name = {nid: x.name for nid, x in pcb.nets.items()}
        rows = census_fn(pcb.segments, cfg.area_clearance, lambda i: name.get(i, f"Net {i}"),
                         {segment_identity(m, 'M')})
        ok([(r['rule'], r['net'], r['count'], r['min_mm'], r['width_mm']) for r in rows]
           == [('room', 'N', 1, 0.3, 0.2)],
           f"one row: rule 'room', net N, one track at 0.2 mm under 0.3 mm: {rows}")
        lines = area_clearance.width_shortfall_lines(rows)
        ok(len(lines) == 1 and "rule 'room' N: 1 track(s)" in lines[0]
           and 'JSON_SUMMARY area_width_shortfalls' in lines[0],
           f"and one console line names them: {lines}")


def inert():
    print("4. inert without a minimum above the run's width")
    import area_clearance
    from synth import make_seg
    with tempfile.TemporaryDirectory() as td:
        cfg, pcb = _config(_write(td, 'inert', 0.2))
        area = getattr(cfg, 'area_clearance', None)
        ok(area is None or not any(getattr(r, 'min_width', None) for r in area.regions),
           "a minimum the run already draws is no widening region")
        m = make_seg(102, 100, 108, 100, net_id=NETS['M'], width=0.2)
        n = make_seg(102, 100.42, 108, 100.42, net_id=NETS['N'], width=0.2)
        pcb.segments = list(pcb.segments) + [m]
        results, log = _split(pcb, cfg, [n])
        ok(results[0]['new_segments'] == [n] and n.width == 0.2 and 'track_width' not in log,
           "the run's copper is as it was, and nothing is said")
        census_fn = getattr(area_clearance, 'width_shortfall_census', None)
        if census_fn is not None:
            ok(census_fn(pcb.segments, area, str) == [], "and the census is empty")


def main():
    one_neighbour()
    side_by_side()
    census()
    inert()
    print()
    if FAILS:
        print(f"FAILED ({len(FAILS)}):")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
