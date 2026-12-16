#!/usr/bin/env python3
"""The end-of-run widening to a rule region's track_width MINIMUM grades the
clearance as KiCad does: it never ships a track below the minimum to avoid a
clearance shortfall KiCad's DRC does not report (#1843).

`area_clearance.raised_run_copper` draws a piece of the run's copper at a
region's track_width minimum only where, that wide, it keeps its clearance.
It used to read "keeps" at a private 0.1 um, five times tighter than KiCad's
own DRC epsilon (net_queries.KICAD_DRC_EPSILON_MM, in whole nm): a piece that
would stand 0.3 um inside its clearance was left narrow, and KiCad graded the
narrow piece as a track_width error while it would have graded the wide one
as nothing. Every board here is synthetic; the shortfalls are built from the
epsilon, not written as numbers.

  1. the reading itself: a shortfall at the epsilon is not reported, one a
     whole nm beyond it is;
  2. a piece whose widening lands INSIDE the epsilon is drawn at the minimum,
     nothing is said, and check_drc at KiCad's own epsilon grades the board
     with no clearance and no track_width violation;
  3. a piece whose widening lands OUTSIDE it is still left at its width and
     named, and check_drc reports no clearance violation (the narrow piece is
     the track_width shortfall the run discloses); forced to the minimum, the
     same piece is a clearance violation check_drc reports, so the grade of 2
     and 3 sees what it is asked about.

    python3 tests/test_dru_region_widen_epsilon.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import evidence, run_step, tool  # noqa: E402

FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


NETS = {'N': 1, 'M': 2}
CLEARANCE, RUN_WIDTH, ROOM_MIN = 0.2, 0.2, 0.3

ROOM = ('  (zone (layer "F.Cu") (uuid "c0000000-0000-0000-0000-000000000001") (name "ROOM")\n'
        '    (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
        '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) '
        '(footprints allowed))\n'
        '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
        '    (polygon (pts (xy 100 95) (xy 110 95) (xy 110 105) (xy 100 105))))\n')


def _board(segments=''):
    return ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
            ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
            ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
            ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
            + ''.join(f' (net {i} "{n}")' for n, i in NETS.items()) + '\n'
            ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
            '(fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-0000-0000-000000000001"))\n'
            + ROOM + segments + ')\n')


def _write(td, name, segments=''):
    """The board (with ``segments``, s-expressions) and its project and rules."""
    stem = os.path.join(td, name)
    with open(stem + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(_board(segments))
    with open(stem + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {
                       'min_clearance': 0.05, 'min_track_width': 0.05,
                       'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'meta': {'version': 4}, 'classes': [{
                       'name': 'Default', 'clearance': CLEARANCE, 'track_width': RUN_WIDTH,
                       'via_diameter': 0.45, 'via_drill': 0.3}],
                       'netclass_patterns': []}}, fh)
    with open(stem + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n(rule "room" (constraint track_width (min %gmm)) '
                 '(condition "A.insideArea(\'ROOM\')"))\n' % ROOM_MIN)
    return evidence(stem + '.kicad_pcb', 'the board')


def _config(board):
    """(a routing config at the board's class with its rules installed, the board)."""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=CLEARANCE,
                              track_width=RUN_WIDTH)
        install_layer_clearances(cfg, None, board, pcb, net_keepouts=True)
    return cfg, pcb


def _widen(td, name, shortfall):
    """N's piece laid beside M's track so that, drawn at the room's minimum,
    it stands ``shortfall`` mm inside the clearance; the whole pass run over
    it as the cleanup pipeline runs it -> (N's tracks after, the console, the
    board written with M and N's tracks as they ship)."""
    from area_clearance import split_results
    from kicad_writer import generate_segment_sexpr
    from synth import make_seg
    cfg, pcb = _config(_write(td, name))
    # (another net's track, input copper the room binds too: drawn at its minimum)
    m = make_seg(102, 100, 108, 100, net_id=NETS['M'], width=ROOM_MIN, locked=True)
    # (centre to centre: both half-widths at the minimum, plus the clearance, less the shortfall)
    y = round(100 + ROOM_MIN / 2 + ROOM_MIN / 2 + CLEARANCE - shortfall, 6)
    n = make_seg(102, y, 108, y, net_id=NETS['N'], width=RUN_WIDTH)
    pcb.segments = list(pcb.segments) + [m, n]
    results = [{'new_segments': [n]}]
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        split_results(results, pcb, cfg)
    ns = [s for s in pcb.segments if s.net_id == NETS['N']]
    text = ''.join(generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y),
                                          s.width, s.layer, s.net_id) + '\n'
                   for s in pcb.segments if s.net_id in NETS.values())
    return ns, buf.getvalue(), _write(td, name + '_out', text)


def _drc(board):
    """check_drc's verdict on ``board`` at KiCad's own epsilon -> its by_type."""
    from net_queries import KICAD_DRC_EPSILON_MM
    out = board[:-len('.kicad_pcb')] + '_drc.json'
    # (exit 1 is check_drc's "found something" verdict; a crash fails the step)
    run_step([tool('check_drc.py'), board, '--clearance-margin-mm', str(KICAD_DRC_EPSILON_MM),
              '--json', out], outputs=[out], findings_ok=True)
    with open(evidence(out, "check_drc's JSON"), encoding='utf-8') as fh:
        return json.load(fh).get('by_type') or {}


def _clearance(by):
    """The clearance violations of a check_drc by_type (two tracks here)."""
    return sum(v for k, v in by.items() if k == 'segment-segment' or 'clearance' in k)


def reading():
    print("1. KiCad's reading of a shortfall: whole nm, beyond its epsilon")
    import net_queries
    fn = getattr(net_queries, 'kicad_grades_shortfall', None)
    ok(fn is not None, "net_queries reads a shortfall as KiCad's DRC does")
    if fn is None:
        return
    eps = net_queries.KICAD_DRC_EPSILON_MM
    ok(not fn(eps) and not fn(eps + 4e-7) and not fn(0.0) and not fn(-1.0),
       "a shortfall at the epsilon, within half a nm of it, or none, is not reported")
    ok(fn(eps + 1e-6) and fn(2 * eps), "one a whole nm beyond it is")


def inside_epsilon():
    print("2. a widening that lands inside KiCad's epsilon is made")
    from net_queries import KICAD_DRC_EPSILON_MM
    with tempfile.TemporaryDirectory() as td:
        ns, log, board = _widen(td, 'inside', 0.6 * KICAD_DRC_EPSILON_MM)
        widths = sorted({round(s.width, 6) for s in ns})
        ok(widths == [ROOM_MIN], f"N's piece is drawn at the room's {ROOM_MIN} mm minimum: {widths}")
        ok('left below a region' not in log, f"and nothing is left narrow: {log.strip()[-200:]}")
        by = _drc(board)
        ok(not _clearance(by), f"check_drc at KiCad's epsilon: no clearance violation: {by}")
        ok('track-width' not in by, f"and no track_width violation: {by}")


def outside_epsilon():
    print("3. a widening that lands outside it is still refused")
    from net_queries import KICAD_DRC_EPSILON_MM
    with tempfile.TemporaryDirectory() as td:
        ns, log, board = _widen(td, 'outside', 2 * KICAD_DRC_EPSILON_MM)
        widths = sorted({round(s.width, 6) for s in ns})
        ok(widths == [RUN_WIDTH], f"N's piece stays at its {RUN_WIDTH} mm: {widths}")
        ok("Rule-area track_width (#1843): 1 piece(s) left below a region's minimum" in log,
           f"and is named left below the minimum: {log.strip()[-200:]}")
        by = _drc(board)
        ok(not _clearance(by), f"check_drc at KiCad's epsilon: no clearance violation: {by}")
        ok(by.get('track-width') == 1,
           f"the narrow piece is the one track_width shortfall the run discloses: {by}")
        # (the control: the grade above sees such a shortfall -- the same piece
        # forced to the minimum is the clearance violation the refusal avoided)
        from kicad_writer import generate_segment_sexpr
        y = ns[0].start_y
        forced = _write(td, 'forced', ''.join(
            generate_segment_sexpr((102, yy), (108, yy), ROOM_MIN, 'F.Cu', NETS[n]) + '\n'
            for n, yy in (('M', 100), ('N', y))))
        by = _drc(forced)
        ok(_clearance(by) == 1, f"forced to the minimum, check_drc reports it: {by}")


def main():
    reading()
    inside_epsilon()
    outside_epsilon()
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
