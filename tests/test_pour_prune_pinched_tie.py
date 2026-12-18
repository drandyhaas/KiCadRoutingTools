#!/usr/bin/env python3
"""The end-of-run pour prune keeps the track that ties a pad on a pinched fill island.

prune_pour_redundant_tracks (route.py's _late_pour_redundant_prune) drops a
run of track inside its net's pour when the pour joins its ends anyway. It
graded that on fill models of the board WITH the track. Where a higher-
priority pour of another net covers the track's path, that pour is carved
round the track, and the carved corridor is fill of the track's own (lower)
pour, running along the track: on that board the track's own corridor joins
its ends, so the track vouched for its own removal. Without the track the
higher pour fills the corridor and the pad is cut off again -- the island the
plane finalize had read as pinched ("reaches only a pinched fill island") and
tied by track. A corpus chain shipped 19 GND pads open that way, KiCad's
refill and the next step's finalize both finding them off.

The board: C1's GND pad sits inside a ring of VSYS pour (priority 1) laid
over the board-wide GND pour, so its GND fill is an island the ring cuts off;
the tie runs from it across the ring to C2 in the open GND flood. C2 -> C3 is
a track between two pads the open flood joins: redundant, the control.

What must hold:
  * without the tie, the finalize's pad check queues C1.1 as on a pinched
    fill island, and the net is open;
  * the prune keeps the tie (graded on the fill WITHOUT it) and still removes
    the C2 -> C3 track; the net stays connected;
  * when KiCad is installed: its refill of the board without the tie leaves
    C1.1 off, and with the tie joins it (the corridor is real fill while the
    track is there);
  * the end-of-run pass never takes copper the plane finalize laid, even
    where the pour joins its ends, and takes the same copper laid by another
    pass; the finalize's copper is what it laid itself, what the
    reconciliation laid on the nets it handed over in custody, and what the
    re-audits after it laid -- not the reconciliation's other copper.

On 4b1aeb931 the prune removes the tie.

    python3 -X utf8 tests/test_pour_prune_pinched_tie.py
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what
          + ('' if cond or not detail else '  -- ' + detail))
    if not cond:
        FAILURES.append(what)


TIE = ('  (segment (start 110 110) (end 118 110) (width 0.5) (layer "F.Cu") (net 1))\n'
       '  (segment (start 118 110) (end 126 110) (width 0.5) (layer "F.Cu") (net 1))\n')
FLOOD = '  (segment (start 126 110) (end 126 120) (width 0.3) (layer "F.Cu") (net 1))\n'


def board_text(tracks):
    def fp(ref, x, y, nid, nm):
        return (f'  (footprint "T:{ref}" (layer "F.Cu") (at {x} {y})\n'
                f'    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") '
                f'(hide yes) (effects (font (size 1 1) (thickness 0.15))))\n'
                f'    (attr smd)\n'
                f'    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") '
                f'(net {nid} "{nm}"))\n  )\n')
    b = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
         ' (general (thickness 1.6))\n (paper "A4")\n'
         ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
         ' (setup (pad_to_mask_clearance 0))\n (net 0 "")\n (net 1 "GND")\n (net 2 "VSYS")\n')
    b += (fp('C1', 110, 110, 1, 'GND') + fp('C2', 126, 110, 1, 'GND')
          + fp('C3', 126, 120, 1, 'GND') + fp('C4', 105.5, 105.5, 2, 'VSYS')
          + fp('C5', 114.5, 114.5, 2, 'VSYS'))
    b += tracks
    b += ('  (zone (net 1) (net_name "GND") (layer "F.Cu") (hatch edge 0.5) '
          '(connect_pads yes (clearance 0.2))\n'
          '    (min_thickness 0.2) (filled_areas_thickness no) '
          '(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
          '    (polygon (pts (xy 100.5 100.5) (xy 139.5 100.5) (xy 139.5 129.5) '
          '(xy 100.5 129.5))))\n')
    # the VSYS ring round C1: outer 104..116, inner 107..113
    b += ('  (zone (net 2) (net_name "VSYS") (layer "F.Cu") (hatch edge 0.5) (priority 1) '
          '(connect_pads yes (clearance 0.2))\n'
          '    (min_thickness 0.2) (filled_areas_thickness no) '
          '(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
          '    (polygon (pts (xy 104 104) (xy 116 104) (xy 116 116) (xy 104 116) '
          '(xy 104 104) (xy 107 107) (xy 107 113) (xy 113 113) (xy 113 107) '
          '(xy 107 107))))\n')
    for x1, y1, x2, y2 in ((100, 100, 140, 100), (140, 100, 140, 130),
                           (140, 130, 100, 130), (100, 130, 100, 100)):
        b += (f'  (gr_line (start {x1} {y1}) (end {x2} {y2}) (layer "Edge.Cuts") '
              f'(stroke (width 0.05) (type solid)))\n')
    return b + ')\n'


def write(d, name, tracks):
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board_text(tracks))
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({"board": {"design_settings": {"rules": {"min_clearance": 0.2}}},
                   "net_settings": {"classes": [
                       {"name": "Default", "clearance": 0.2, "track_width": 0.2,
                        "via_diameter": 0.6, "via_drill": 0.3}]}}, f)
    return path


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def gnd_grade(pcb, drop=()):
    """GND on the default fill model of the board without `drop`, with fill
    models built for that copper (as the next step's finalize reads it)."""
    from check_connected import check_net_connectivity
    from plane_fill_model import CopperView
    gone = {id(s) for s in drop}
    view = CopperView(pcb, [s for s in pcb.segments if id(s) not in gone], pcb.vias)
    return check_net_connectivity(
        1, [s for s in view.segments if s.net_id == 1],
        [v for v in view.vias if v.net_id == 1], pcb.pads_by_net.get(1, []),
        [z for z in pcb.zones if z.net_id == 1], pcb_data=view)


def exact_clusters(path):
    from kicad_exact_fill import refill_islands, exact_clusters as _ec
    isl = refill_islands(path)
    if isl is None:
        return None
    pcb = parse(path)
    il = [(layer, poly) for (n, layer), polys in isl.items() if n == 'GND'
          for poly in polys]
    return [c for c in _ec(pcb, 1, il) if c['pads']]


def main():
    from pcb_modification import prune_pour_redundant_tracks
    from plane_pad_tap import find_unconnected_plane_pads
    d = tempfile.mkdtemp(prefix='pour_prune_tie_')
    try:
        bare = write(d, 'bare', FLOOD)
        pcb = parse(bare)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            queued = find_unconnected_plane_pads(pcb, 1, {'F.Cu'})
        check([(p.component_ref, p.pad_number) for p, _l in queued] == [('C1', '1')]
              and 'C1.1 reaches only a pinched fill island' in out.getvalue(),
              "without the tie, the finalize's pad check queues C1.1 on a pinched "
              "fill island", str([(p.component_ref, p.pad_number) for p, _l in queued]))
        check(not gnd_grade(parse(bare))['connected'], '...and GND is open there')

        tied = write(d, 'tied', TIE + FLOOD)
        check(gnd_grade(parse(tied))['connected'], 'the tie joins C1.1')
        pcb = parse(tied)
        removed, _nets = prune_pour_redundant_tracks(pcb, scope_net_ids={1})
        gone = sorted((s.start_x, s.start_y, s.end_x, s.end_y) for s in removed)
        check(not any(s.start_y == s.end_y == 110 for s in removed),
              'the prune keeps the tie across the higher pour', str(gone))
        check(gone == [(126.0, 110.0, 126.0, 120.0)],
              '...and still removes the track the open flood joins', str(gone))
        check(gnd_grade(pcb, removed)['connected'],
              '...so GND stays connected on the fill of the board it ships')

        if exact_clusters(bare) is None:
            print('  skip  KiCad refill checks (no KiCad python)')
        else:
            check(len(exact_clusters(bare)) == 2,
                  "KiCad's refill without the tie leaves C1.1 off")
            check(len(exact_clusters(tied)) == 1,
                  "...and joins it with the tie (the corridor is real fill "
                  "while the track is there)")

        # The end-of-run pass: copper the plane finalize laid is never taken,
        # even where the pour joins its ends (here the open flood joins C2
        # and C3); the same copper laid by another pass is. (On the tied
        # board, so the run leaves no net open; the tie stays either way.)
        import route
        from collections import Counter
        from improvement_gate import copper_signature
        names = lambda b: {i: n.name for i, n in b.nets.items()}.get
        b = parse(write(d, 'flood_only', FLOOD))
        laid = copper_signature(b.segments, b.vias, names(b))
        for label, fl, want in (('the finalize laid it', laid, 0),
                                ('another pass laid it', {}, 1)):
            path = write(d, 'late_' + str(want), TIE + FLOOD)
            with contextlib.redirect_stdout(io.StringIO()):
                try:
                    n = route._late_pour_redundant_prune(
                        None, path, False, None, None, {}, {'GND'}, False,
                        finalize_laid=fl)
                except TypeError as e:
                    n = f'refused: {e}'
            left = [s for s in parse(path).segments if s.net_id == 1]
            check(n == want and len(left) == 3 - want,
                  f'end-of-run pass, {label}: {want} removed', f'{n} removed, '
                  f'{len(left)} left')

        # Which copper is the finalize's: what it laid, what the
        # reconciliation laid on its custody nets, what the re-audits laid.
        fin = getattr(route, '_finalize_laid_copper', None)
        if fin is None:
            check(False, '_finalize_laid_copper exists')
        else:
            T, R, X, W = ('s', 'tap'), ('s', 'retry'), ('s', 'signal'), ('s', 'weld')
            before = {'GND': Counter()}
            after = {'GND': Counter([T])}
            recon = {'GND': Counter([T, R]), 'P3V3': Counter([R]), '/S': Counter([X])}
            end = {'GND': Counter([T, R, W]), 'P3V3': Counter([R]), '/S': Counter([X])}
            got = fin(before, after, recon, end, ['GND'])
            check(got.get('GND') == Counter([T, R, W]) and not got.get('P3V3')
                  and not got.get('/S'),
                  "the finalize's copper: its own, its custody nets' "
                  "reconciliation, the re-audits'", str(got))
            got = fin(before, after, recon, end, [])
            check(got.get('GND') == Counter([T, W]),
                  "...and not the reconciliation's retries off custody", str(got))
            check(fin(None, after, recon, end, ['GND']) is None,
                  '...nothing recorded without the first snapshot')
            got = fin(before, None, recon, end, [])
            check(got.get('GND') == Counter([T, R, W]),
                  '...and everything from the last snapshot there is on when '
                  'one is missing', str(got))
    finally:
        shutil.rmtree(d, ignore_errors=True)
    if FAILURES:
        print(f'\n{len(FAILURES)} FAILED: {FAILURES}')
        sys.exit(1)
    print('\nall checks passed')


if __name__ == '__main__':
    main()
