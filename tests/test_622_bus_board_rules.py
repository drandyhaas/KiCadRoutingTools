#!/usr/bin/env python3
"""The bus step obeys the custom rules of a board's rules file that bind the nets it lays, wherever they stand
(awx/route_bus.py: region_sizes, net_rules, held_rules, escalation_ladder, rule_widths; awx/rules.py: via_floor,
drill_floor, ring_floor, rung_floors).

The route step reads a board's `.kicad_dru` through py_router's resolver (design_rules.DesignRules). The bus step lays
a group of buses at one lane track, one escape track, one clearance and one via, and read only the rules scoped by a
rule region: a board-wide track_width or clearance minimum above the chain's sizes failed on every lane, the group
was refused, and each rung of its escalation laid it again narrower and with smaller vias.

  1. the sizes: a board-wide track_width minimum and a clearance minimum that bind the bus's nets raise the group's
     lanes, escapes and clearance to them (the clearance over a --clearance-ceiling: a rule outranks it), and a via
     rule raises its via; every rung of its escalation holds the track and the via minimums -- which without the
     rules file the same ladder goes below;
  2. the driver: each group is routed at the sizes its own nets' rules ask, and told rungs that hold them; a bus's
     own process is given them as the flags it already takes, and holds the minimums in its run's rules;
  3. a rule that binds none of the bus's nets raises nothing: the very sizes;
  4. no rules file: the very sizes, the board not read at all;
  5. a rule the sizes cannot hold is named: a via count on the bus's nets (a clearance one pair of nets asks above
     the group's one clearance is held pair by pair instead, pair_rules: tests/test_622_bus_pair_clearance.py);
  6. each track a stage draws for a net -- a supply ball's stub, a strap -- at the width the rules bind ITS net to;
     a net no rule binds, and a board with no rules file, as drawn;
  7. the run's rules carry the via minimums to a stage in its own process, and the ladder a stage steps a via down
     is raised to them;
  8. a supply net whose rule asks a width above the lanes': a stage that searches its own way for its copper (a tie)
     plans it at that width, room and clearance and all, and draws it so -- or finds none and names the pad;
  9. a KiCad 10 tuning profile (#1936) asks a width for each layer, and the lanes have one track on all of them: the
     sizes stay as they are and the step names the profile and the nets, those of this group alone;
 10. a net a rule allows no via (#865) is no lane of a bus, which goes down at both its ends, but the route step's,
     and that is said; a rail so bound, whose balls the group takes down by vias, is named as before.

    python3 tests/test_622_bus_board_rules.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'awx'))
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import negotiated_buses as nb  # noqa: E402
import route_bus as rb  # noqa: E402
import rules as _rules  # noqa: E402

quiet = lambda *a_, **k_: None       # noqa: E731
FAILS = []
_U = [0]
_NETS = {}

# the sizes a chain gives the step on four copper layers, and the board's rules above them
SIZES = dict(clearance_ceiling=0.1, track_width=0.1, fanout_track_width=0.1, via_size=0.45, via_drill=0.3)
MIN_W, MIN_C, MIN_V, MIN_D = 0.12, 0.11, 0.4, 0.2


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _uid():
    _U[0] += 1
    return f"c0000000-0000-0000-0000-{_U[0]:012d}"


def _array(ref, x, prefix):
    """a 5 x 5 array of round SMD pads at 1 mm, each on a net of its own, in a courtyard"""
    s = (f'(footprint "lib:{ref}_fp" (layer "F.Cu") (uuid "{_uid()}")\n  (at {x} 100 0)\n'
         f'  (property "Reference" "{ref}" (at 0 -12 0) (layer "F.SilkS") '
         f'(uuid "{_uid()}") (effects (font (size 1 1) (thickness 0.15))))\n'
         f'  (fp_rect (start -3 -3) (end 3 3) (stroke (width 0.05) (type solid)) (fill no) (layer "F.CrtYd") '
         f'(uuid "{_uid()}"))\n')
    k = 0
    for i in range(5):
        for j in range(5):
            k += 1
            net = f'{prefix}{k}'
            s += (f'  (pad "{"ABCDE"[i]}{j + 1}" smd circle (at {j - 2.0} {i - 2.0}) (size 0.4 0.4) (layers "F.Cu")'
                  f' (net {_NETS.setdefault(net, len(_NETS) + 1)} "{net}") (uuid "{_uid()}"))\n')
    return s + ')\n'


def _board(td, name, dru):
    """four arrays in a row -- the first two share their nets (S1..S25), the last two theirs (T1..T25) -- with a
    project whose Default class is the sizes asked for, and the rules file `dru` (None: none)"""
    parts = [_array('U1', 97, 'S'), _array('U2', 107, 'S'), _array('U3', 117, 'T'), _array('U4', 126, 'T')]
    stem = os.path.join(td, name)
    with open(stem + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
                 ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
                 ' (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) '
                 '(25 "Edge.Cuts" user) (31 "F.CrtYd" user "F.Courtyard") (29 "B.CrtYd" user "B.Courtyard") '
                 '(5 "F.SilkS" user "F.Silkscreen") (7 "B.SilkS" user "B.Silkscreen"))\n'
                 ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
                 + ''.join(f' (net {i} "{n}")' for n, i in _NETS.items()) + '\n'
                 ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
                 f'(fill no) (layer "Edge.Cuts") (uuid "{_uid()}"))\n' + ''.join(parts) + ')\n')
    with open(stem + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {
                       'min_clearance': 0.05, 'min_track_width': 0.05, 'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'meta': {'version': 4}, 'classes': [{
                       'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.45,
                       'via_drill': 0.3}], 'netclass_patterns': []}}, fh)
    if dru is not None:
        with open(stem + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru)
    return stem + '.kicad_pcb'


# the rules: board-wide, as a fab's design rules are written
BOARD_WIDE = (f'(rule "track" (constraint track_width (min {MIN_W}mm)))\n'
              f'(rule "copper" (constraint clearance (min {MIN_C}mm)) (condition "A.Net != B.Net"))\n'
              f'(rule "via" (constraint via_diameter (min {MIN_V}mm)) (condition "A.Type == \'Via\'"))\n'
              f'(rule "drill" (constraint hole_size (min {MIN_D}mm)) (condition "A.Type == \'Via\'"))\n')


def _resolved(board, sizes):
    return rb.resolve_rules(board, log=quiet, **{n: v for n, v in sizes.items() if n in rb.SIZE_ARGS})


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def _drive(board, out, buses, sizes=SIZES):
    """route_buses with the group's routing stood in for: [(the group's buses, the sizes it was given, the rungs
    below them it was told)], and what the step said"""
    calls, said = [], []

    def grouped(board_, out_, grp, *a, rungs_below=None, **kw):
        calls.append((tuple(grp), {n: v for n, v in kw.items() if n not in ('start', 'capture_board', 't0')},
                      list(rungs_below or ())))
        return 1, []
    saved = nb.route_grouped
    try:
        nb.route_grouped = grouped
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            rb.route_buses(board, out, buses, log=lambda *a_: said.append(' '.join(str(x) for x in a_)), **sizes)
    finally:
        nb.route_grouped = saved
    return calls, said


def sizes():
    print('1. the sizes')
    with tempfile.TemporaryDirectory() as td:
        plain = _board(td, 'plain', None)
        run0, _p, rungs0 = rb._ladder(plain, SIZES)
        ok(rungs0 and min(r_.track for r_ in rungs0) < MIN_W and min(r_.via_size for r_ in rungs0) < MIN_V,
           f'LIVENESS: without a rules file the ladder goes below the rules\' minimums: '
           f'{[(r_.track, r_.via_size) for r_ in rungs0]}')
        board = _board(td, 'wide', BOARD_WIDE)
        g = rb.region_sizes(board, None, ['U1', 'U2'], SIZES, quiet)
        got = _resolved(board, g)
        ok((got.track, got.fan_track) == (MIN_W, MIN_W),
           f'the lanes and escapes are drawn at the track_width minimum {MIN_W}: {got.track} / {got.fan_track}')
        ok(got.clearance == MIN_C, f"the group is spaced at the rule's clearance {MIN_C}, over the ceiling "
                                   f"{SIZES['clearance_ceiling']}: {got.clearance}")
        ok(got.via_size >= MIN_V and got.via_drill >= MIN_D,
           f'its via meets the via rules: {got.via_size}/{got.via_drill}')
        run, _pol, rungs = rb._ladder(board, g)
        ok((run.track_floor, run.via_floor, run.drill_floor) == (MIN_W, MIN_V, MIN_D),
           f"the run's rules hold the minimums: {run.track_floor}, {run.via_floor}/{run.drill_floor}")
        ok(rungs and all(r_.track >= MIN_W - 1e-9 and r_.fan_track >= MIN_W - 1e-9 for r_ in rungs),
           f'no rung of its escalation draws a track below the minimum: {[(r_.track, r_.fan_track) for r_ in rungs]}')
        ok(rungs and all(r_.via_size >= MIN_V - 1e-9 and r_.via_drill >= MIN_D - 1e-9 for r_ in rungs),
           f'...nor steps its via below the via rules: {[(r_.via_size, r_.via_drill) for r_ in rungs]}')
        ok(all(r_.clearance == MIN_C for r_ in rungs), f'...and every rung keeps the rule\'s clearance: '
                                                       f'{[r_.clearance for r_ in rungs]}')
        # a run asked above the rules keeps its sizes; its rungs stop at the minimums
        wide = dict(track_width=0.2, fanout_track_width=0.15, clearance=0.15, via_size=0.45, via_drill=0.3)
        g2 = rb.region_sizes(board, None, ['U1', 'U2'], wide, quiet)
        got2 = _resolved(board, g2)
        ok((got2.track, got2.fan_track, got2.clearance) == (0.2, 0.15, 0.15),
           f'a run above the minimums keeps its sizes: {got2.track} / {got2.fan_track} / {got2.clearance}')
        rungs2 = rb._ladder(board, g2)[2]
        ok(rungs2 and min(min(r_.track, r_.fan_track) for r_ in rungs2) >= MIN_W - 1e-9
           and min(r_.via_size for r_ in rungs2) >= MIN_V - 1e-9,
           f'...and its rungs stop at them: {[(r_.track, r_.fan_track, r_.via_size) for r_ in rungs2]}')


def driver():
    print('2. the driver')
    with tempfile.TemporaryDirectory() as td:
        # the track rule binds the T nets alone: the group of the S nets is routed as asked
        dru = BOARD_WIDE.replace('(rule "track" (constraint track_width (min 0.12mm)))',
                                 '(rule "track" (constraint track_width (min 0.12mm)) (condition "A.NetName == \'T*\'"))')
        ok(dru != BOARD_WIDE, 'LIVENESS: the track rule is scoped to the T nets')
        board = _board(td, 'bus', dru)
        calls, said = _drive(board, os.path.join(td, 'out.kicad_pcb'), [('U1', 'U2'), ('U3', 'U4')])
        ok([c[0] for c in calls] == [(('U1', 'U2'),), (('U3', 'U4'),)], f'two groups were routed: {[c[0] for c in calls]}')
        if len(calls) != 2:
            return
        (_g, at_s, below_s), (_g2, at_t, below_t) = calls
        gs, gt = _resolved(board, at_s), _resolved(board, at_t)
        ok(gs.track == SIZES['track_width'] and gt.track == MIN_W,
           f'each group at the track its own nets\' rules ask: S {gs.track}, T {gt.track}')
        ok(gs.clearance == MIN_C and gt.clearance == MIN_C, f'...both at the board-wide clearance: {gs.clearance}, '
                                                            f'{gt.clearance}')
        ok(below_t and all(t >= MIN_W - 1e-9 and v >= MIN_V - 1e-9 for t, v in below_t),
           f"the T group's rungs hold the track and via minimums: {below_t}")
        ok(below_s and all(v >= MIN_V - 1e-9 for _t, v in below_s),
           f"the S group's rungs hold the via minimum: {below_s}")
        argv = nb._bus_argv(board, os.path.join(td, 'b.kicad_pcb'), ('U3', 'U4'), None, False, at_t)
        flags = {a_: argv[i + 1] for i, a_ in enumerate(argv) if a_.startswith('--')}
        known = {'--' + n.replace('_', '-') for n in rb.SIZE_ARGS} | {'--src', '--dest', '--json-out'}
        ok(set(flags) <= known, f"a bus's process is given the flags it already takes, and no other: "
                                f"{sorted(set(flags) - known)}")
        ok(float(flags.get('--track-width', 0)) == MIN_W and float(flags.get('--clearance', 0)) == MIN_C,
           f"...its track and clearance the rules': {flags.get('--track-width')} / {flags.get('--clearance')}")
        # ...and its own process, given those flags, holds the minimums in its run's rules
        own = rb.region_sizes(board, None, ['U3', 'U4'], rb.step_sizes(at_t), quiet)
        ok(rb.step_sizes(own) == rb.step_sizes(at_t), 'a bus\'s process raises nothing again')
        held = rb.held_rules(_resolved(board, own), own)
        ok((held.track_floor, held.via_floor, held.drill_floor) == (MIN_W, MIN_V, MIN_D),
           f"...and holds the minimums: {held.track_floor}, {held.via_floor}/{held.drill_floor}")
        ok(any("rule 'track'" in ln for ln in said) and any("rule 'copper'" in ln for ln in said),
           'the step says which rules raised the sizes')


def unbound():
    print('3. a rule that binds none of the bus\'s nets')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'other', '(rule "elsewhere" (constraint track_width (min 0.2mm)) '
                                    '(constraint clearance (min 0.3mm)) (condition "A.NetName == \'NOT_HERE\'"))\n')
        ok(rb.region_sizes(board, None, ['U1', 'U2'], SIZES, quiet) is SIZES, 'the very sizes')
        ok(rb._ladder(board, SIZES)[2] == rb._ladder(_board(td, 'plain', None), SIZES)[2],
           'and the rungs as they are without a rules file')
        relax = _board(td, 'relax', '(rule "relax" (constraint track_width (min 0.05mm)) '
                                    '(constraint clearance (min 0.05mm)))\n')
        ok(rb.region_sizes(relax, None, ['U1', 'U2'], SIZES, quiet) is SIZES,
           'a rule below the sizes and below every rung: the very sizes')


def no_file():
    print('4. no rules file')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'none', None)
        ok(rb.region_sizes(board, None, ['U1', 'U2'], SIZES, quiet) is SIZES, 'the very sizes')
        missing = os.path.join(td, 'no_such_board.kicad_pcb')
        try:
            got = rb.region_sizes(missing, None, ['U1', 'U2'], SIZES, quiet)
        except Exception as e:      # noqa: BLE001
            got = e
        ok(got is SIZES, f'...and the board is not read at all (a path with no board behind it): {got!r:.80}')


def named():
    print('5. what the sizes cannot hold, named')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'named', BOARD_WIDE
                       + '(rule "vias" (constraint via_count (max 1)) (condition "A.NetName == \'S*\'"))\n'
                       + '(rule "apart" (constraint clearance (min 0.5mm)) '
                         '(condition "A.NetName == \'S*\' && B.NetName == \'T*\'"))\n'
                       + '(rule "far" (constraint via_count (max 1)) (condition "A.NetName == \'NOT_HERE\'"))\n')
        said = []
        g = rb.region_sizes(board, None, ['U1', 'U2'], SIZES, lambda *a_: said.append(' '.join(map(str, a_))))
        got = {x['rule']: x for x in (g.get(rb.REGION) or {}).get('not_obeyed') or ()}
        ok('vias' in got and got['vias']['kind'] == 'via_count', f'a via count on the bus\'s nets: {sorted(got)}')
        ok('apart' not in got and bool((g.get(rb.REGION) or {}).get('pairs')),
           f'a clearance one pair of nets asks above the group\'s one: held pair by pair, the pair table\'s '
           f'(pair_rules), not named: {got.get("apart")}')
        ok('far' not in got, 'a rule that binds none of the group\'s copper is not named')
        ok(_resolved(board, g).clearance == MIN_C, f'the pair\'s clearance does not raise the group\'s: '
                                                   f'{_resolved(board, g).clearance}')
        ok(any("'vias'" in ln and 'NOT obeyed' in ln for ln in said), 'and the step\'s log names it')


def no_vias():
    print('10. a net that may have no via')
    import types
    import make_bench as mb
    with tempfile.TemporaryDirectory() as td:
        bound = ['S11', 'S12', 'S13']
        board = _board(td, 'flat', '(rule "flat" (constraint disallow via) (condition "A.NetName == \'S11\' || '
                                   'A.NetName == \'S12\' || A.NetName == \'S13\'"))\n')
        pcb, plain = _parse(board), _parse(_board(td, 'plain', None))
        every = mb.pair_nets(plain, 'U1', 'U2')
        ok(len(every) == 25 and mb.pair_nets(pcb, 'U1', 'U2') == [n for n in every if n not in bound],
           f'three of the bus\'s 25 nets are no lanes of it: {sorted(set(every) - set(mb.pair_nets(pcb, "U1", "U2")))}')

        def account(pcb_):
            said = []
            g = rb.region_sizes(board, pcb_, ['U1', 'U2'], SIZES, lambda *a_: said.append(' '.join(map(str, a_))))
            return (g.get(rb.REGION) or {}).get('not_obeyed') or [], [ln for ln in said if "'flat'" in ln]
        rows, said = account(pcb)
        ok(not rows and len(said) == 1 and '3 net(s)' in said[0] and "route step's to lay: S11, S12, S13" in said[0],
           f'the step says whose they are, and that it breaks nothing: {rows} {said}')
        rail = _parse(board)
        rail.zones = [types.SimpleNamespace(net_id=next(i for i, n in rail.nets.items() if n.name == 'S11'))]
        rows, _said = account(rail)
        ok([r['rule'] for r in rows] == ['flat'] and 'via' in rows[0]['why'],
           f'a rail among them is named NOT obeyed: {rows}')


def widths():
    print('6. the width each net is drawn at')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'rail', '(rule "rail" (constraint track_width (min 0.2mm)) (condition "A.NetName == \'S1\'"))\n')
        pcb = _parse(board)
        ids = {n.name: i for i, n in pcb.nets.items()}
        tracks = [{'start': (0, 0), 'end': (1, 0), 'width': 0.1, 'layer': 'F.Cu', 'net_id': ids[n]} for n in ('S1', 'S2')]
        got = rb.rule_widths(pcb, tracks)
        ok([t['width'] for t in got] == [0.2, 0.1], f'S1 at its rule\'s 0.2, S2 as drawn: {[t["width"] for t in got]}')
        plain = _parse(_board(td, 'plain', None))
        ok(rb.rule_widths(plain, tracks) is tracks, 'no rules file: the very tracks')
        wide = [dict(t, width=0.25) for t in tracks]
        ok(rb.rule_widths(pcb, wide) is wide, 'a track already wider than the rule: the very tracks')


def planned():
    print('8. a supply net\'s copper planned at its rule\'s width')
    import types
    import field_ties as ft
    sys.path.insert(0, TESTS)
    from kicad_parser import BoardInfo
    from shapely.geometry import LineString, Point
    from synth import make_net, make_pad, make_pcb, make_seg, make_via
    V_, X_ = 1, 2
    info = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'])

    def neck(td, gap_vias, dru):
        """a supply load on the back, a via of its net beside it, across every layer a wall of another net's tracks
        with one neck in it on the inner layer between two of that net's vias `gap_vias` apart, its fill beyond"""
        pad = make_pad(V_, 10.02, 10.012, ref='C1', num='2', net_name='V', size_x=0.5, size_y=0.5, layers=('B.Cu',))
        vias = [make_via(10.9, 10.1, net_id=V_, size=0.45, drill=0.2),
                make_via(10.9 - gap_vias / 2, 10.5, net_id=X_, size=0.45, drill=0.2),
                make_via(10.9 + gap_vias / 2, 10.5, net_id=X_, size=0.45, drill=0.2)]
        segs = [make_seg(8.0, 10.5, 14.0, 10.5, layer=L, net_id=X_, width=0.15) for L in ('F.Cu', 'B.Cu')]
        segs += [make_seg(8.0, 10.5, 10.9 - gap_vias / 2, 10.5, layer='In1.Cu', net_id=X_, width=0.15),
                 make_seg(10.9 + gap_vias / 2, 10.5, 14.0, 10.5, layer='In1.Cu', net_id=X_, width=0.15)]
        pcb = make_pcb(nets={V_: make_net(V_, 'V'), X_: make_net(X_, 'X')}, segments=segs, vias=vias, board_info=info,
                       footprints={'C1': types.SimpleNamespace(pads=[pad])})
        stem = os.path.join(td, f'neck{gap_vias}')
        if dru is not None:
            with open(stem + '.kicad_dru', 'w', encoding='utf-8') as fh:
                fh.write('(version 1)\n' + dru)
        pcb.source_path = stem + '.kicad_pcb'
        return pcb, pad, (9.0, 9.4, 13.0, 12.4), [('In1.Cu', [(9.5, 10.9), (12.5, 10.9), (12.5, 12.0), (9.5, 12.0)])]

    def way(pcb, pad, bx, fill):
        saved = _rules.active
        _rules.active = lambda: types.SimpleNamespace(grid=0.025, fan_track=0.15, clearance=0.1, via_size=0.45,
                                                      via_drill=0.2, hole_to_hole=0.25, edge_clearance=None)
        try:
            return ft.way(pcb, pad, bx, fill)
        finally:
            _rules.active = saved

    def shortfall(got, pcb):
        """the copper of `got` against the other net's, each gap measured apart from the search (<= 0: clear)"""
        worst = -1.0
        for L in pcb.board_info.copper_layers:
            walls = [(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]), s.width / 2) for s in pcb.segments
                     if s.net_id != V_ and s.layer == L] + [(Point(v.x, v.y), v.size / 2) for v in pcb.vias
                                                            if v.net_id != V_]
            for t in got['tracks']:
                if t['layer'] == L:
                    for b, r in walls:
                        worst = max(worst, t['width'] / 2 + r + 0.1 - LineString([t['start'], t['end']]).distance(b))
        return worst
    rail = '(rule "rail" (constraint track_width (min 0.17mm)) (condition "A.NetName == \'V\'"))\n'
    with tempfile.TemporaryDirectory() as td:
        pcb, pad, bx, fill = neck(td, 0.8, None)
        ok(rb.net_rule_width(pcb, V_, 0.15) == 0.15, 'no rules file: the width as given')
        got = way(pcb, pad, bx, fill)
        ok(not got.get('why') and all(t['width'] == 0.15 for t in got['tracks']),
           f"LIVENESS: a neck that is an exact fit for the lanes' width is taken at it -- {got.get('why')}")
        pcb, pad, bx, fill = neck(td, 0.8, rail)
        ok(rb.net_rule_width(pcb, V_, 0.15) == 0.17 and rb.net_rule_width(pcb, X_, 0.15) == 0.15,
           f'a rule asking more of a net: its copper planned at it, another net\'s as given -- '
           f'{rb.net_rule_width(pcb, V_, 0.15)}, {rb.net_rule_width(pcb, X_, 0.15)}')
        got = way(pcb, pad, bx, fill)
        ok(bool(got.get('why')) and got['tracks'] == [],
           f'the same neck, too narrow for the rule\'s width: no way -- the pad unserved, the reason named: '
           f'{got.get("why")}')
        pcb, pad, bx, fill = neck(td, 0.84, rail)
        got = way(pcb, pad, bx, fill)
        ok(not got.get('why') and got['tracks'] and all(abs(t['width'] - 0.17) < 1e-9 for t in got['tracks'])
           and shortfall(got, pcb) <= 1e-6,
           f'a neck with room for the rule\'s width: planned and drawn at it, the clearance held -- '
           f'{got.get("why") or sorted({t["width"] for t in got["tracks"]})}, shortfall {shortfall(got, pcb):.4f}')


def stages():
    print('7. a stage in its own process')
    import fab_tiers as ft
    import awx_settings
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'wide', BOARD_WIDE)
        run = rb._ladder(board, rb.region_sizes(board, None, ['U1', 'U2'], SIZES, quiet))[0]
        with awx_settings.given({**awx_settings.environ(), _rules.SETTING: _rules.as_setting(run)}):
            got = _rules.supplied()
        ok(got is not None and (got.via_floor, got.drill_floor) == (MIN_V, MIN_D),
           f'the run\'s rules carry the via minimums to it: {got and (got.via_floor, got.drill_floor)}')
        ok(_rules.rung_floors(_rules.DEFAULT) == {}, 'with none set, no floor: the ladder as it is')
        # a stage's own process reads no rules file, so the ladder there has no floors of the board's: what holds it
        # is what the run's rules carry
        board_floors = ft.get_rule_via_floors()
        ft.set_rule_via_floors({})
        try:
            free = ft.escalation_rungs(4)
            held = ft.escalation_rungs(4, extra_floors=_rules.rung_floors(run))
        finally:
            ft.set_rule_via_floors(board_floors)
        ok(free and min(f['via_diameter'] for f in free) < MIN_V,
           'LIVENESS: in a process that read no rules file the fab ladder steps a via below the rule')
        ok(held and all(f['via_diameter'] >= MIN_V - 1e-9 and f['via_drill'] >= MIN_D - 1e-9 for f in held),
           f'the ladder a stage steps its via down is raised to them: {[(f["via_diameter"], f["via_drill"]) for f in held]}')


def profiled():
    print('9. a tuning profile')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'prof', None)
        pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
        with open(pro, encoding='utf-8') as fh:
            proj = json.load(fh)
        entry = {'top_reference_layer': '', 'bottom_reference_layer': '', 'delay': 0, 'diff_pair_gap': 0}
        proj['net_settings']['classes'].append({'name': 'DQ', 'priority': 0, 'tuning_profile': 'P40'})
        proj['net_settings']['netclass_patterns'] = [{'netclass': 'DQ', 'pattern': 'S1*'},
                                                     {'netclass': 'DQ', 'pattern': 'T1'}]
        proj['tuning_profiles'] = {'meta': {'version': 0}, 'tuning_profiles_impedance_geometric': [{
            'profile_name': 'P40', 'type': 0, 'target_impedance': 40.0, 'enable_time_domain_tuning': False,
            'via_prop_delay': 0, 'via_overrides': [], 'layer_entries': [
                dict(entry, signal_layer='F.Cu', width=287000), dict(entry, signal_layer='In1.Cu', width=120000)]}]}
        with open(pro, 'w', encoding='utf-8') as fh:
            json.dump(proj, fh)
        said = []
        got = rb.region_sizes(board, None, ['U1', 'U2'], SIZES, lambda *a_: said.append(' '.join(map(str, a_))))
        ok(got is SIZES, 'the very sizes')
        ok(len(said) == 1 and "tuning profile 'P40' asks F.Cu 0.287, In1.Cu 0.12 mm of 11 net(s)" in said[0]
           and 'S10' in said[0] and 'T1' not in said[0], f'and the profile named, with this group\'s nets: {said}')


def main():
    sizes()
    driver()
    unbound()
    no_file()
    named()
    widths()
    planned()
    stages()
    profiled()
    no_vias()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
