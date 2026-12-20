#!/usr/bin/env python3
"""The bus step obeys a `.kicad_dru` rule region -- a clearance or track_width
rule scoped by a part's courtyard or by a rule area -- where a group's parts
stand in one (awx/route_bus.py: region_sizes, escalation_ladder;
awx/served_pairs.py: region_teeth).

The route step holds such a rule by position. The bus step lays a group of
buses at one lane track, one escape track and one clearance, and it walked
its fab escalation down from them: lanes drawn at the run's track inside a
courtyard whose rule asks for more failed the rule on every track there, the
group was refused, and each rung of the escalation laid it again narrower.

  1. the driver: a group whose array stands in the region is routed at the
     region's track_width minimum and clearance (the clearance over a
     --clearance-ceiling: a rule outranks it), and no rung of its escalation
     has a track below the minimum while its vias step down as before; a
     bus's own process is given those sizes as the flags it already takes,
     and no other; a group whose parts stand in no region is routed at the
     sizes asked for, its rungs as they were;
  2. the sizes themselves: no rules file and a relaxing rule change nothing
     (the very sizes come back); a run whose track is above the minimum
     keeps its track, and its rungs stop at the minimum; the router buses'
     route.py is given the group's sizes, the chain's own fanouts are asked
     at the sizes the step was given;
  3. what a stage narrows of its own accord: the run's rules carry the
     region's minimum to every stage, in its own process too; an array's
     whole escape tried a rung down keeps its track at the minimum, and a
     lane's end stretches are not necked below it;
  4. the teeth of a served array's pairs: drawn at the region's track_width
     minimum and stood at its clearance where the array stands in a region.

    python3 tests/test_dru_region_bus_sizes.py
"""
import contextlib
import io
import json
import os
import sys
try:
    import ortools  # noqa: F401  (the bus step plans with CP-SAT)
except ImportError as exc:
    # ipc-migration's requirements.txt leaves OR-Tools out (its protobuf
    # cannot share the plugin's venv with kicad-python's), as its siblings
    # say: a declared SKIP, not a failure
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'awx'))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)

import negotiated_buses as nb  # noqa: E402
import route_bus as rb  # noqa: E402

quiet = lambda *a_, **k_: None       # noqa: E731
FAILS = []
_U = [0]
_NETS = {}      # net name -> id, over every board of this test


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _uid():
    _U[0] += 1
    return f"b0000000-0000-0000-0000-{_U[0]:012d}"


def _fp(ref, x, y, pads, crt):
    """a part at (x, y): round SMD pads (number, x, y, size, net name) and a courtyard rectangle"""
    s = (f'(footprint "lib:{ref}_fp" (layer "F.Cu") (uuid "{_uid()}")\n  (at {x} {y} 0)\n'
         f'  (property "Reference" "{ref}" (at 0 -12 0) (layer "F.SilkS") '
         f'(uuid "{_uid()}") (effects (font (size 1 1) (thickness 0.15))))\n'
         f'  (fp_rect (start {crt[0]} {crt[1]}) (end {crt[2]} {crt[3]}) '
         f'(stroke (width 0.05) (type solid)) (fill no) (layer "F.CrtYd") (uuid "{_uid()}"))\n')
    for num, px, py, size, net in pads:
        s += (f'  (pad "{num}" smd circle (at {px} {py}) (size {size} {size}) (layers "F.Cu")'
              f' (net {_NETS.setdefault(net, len(_NETS) + 1)} "{net}") (uuid "{_uid()}"))\n')
    return s + ')\n'


def _board_text(parts):
    """four copper layers, an outline, the parts"""
    return ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
            ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
            ' (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) '
            '(25 "Edge.Cuts" user) (31 "F.CrtYd" user "F.Courtyard") (29 "B.CrtYd" user "B.Courtyard") '
            '(5 "F.SilkS" user "F.Silkscreen") (7 "B.SilkS" user "B.Silkscreen"))\n'
            ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
            + ''.join(f' (net {i} "{n}")' for n, i in _NETS.items()) + '\n'
            ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
            '(fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-0000-0000-000000000001"))\n'
            + ''.join(parts) + ')\n')


def _rule(name, cond, clearance=None, width=None, layer=None):
    return (f'(rule "{name}"' + (f' (layer {layer})' if layer else '')
            + (f' (constraint track_width (min {width}mm))' if width else '')
            + (f' (constraint clearance (min {clearance}mm))' if clearance else '')
            + f' (condition "{cond}"))\n')


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)
# the sizes a chain gives the step on four copper layers
SIZES = dict(clearance_ceiling=0.1, track_width=0.1, fanout_track_width=0.1, via_size=0.45, via_drill=0.3)
MIN_W, RULE_C = 0.12, 0.11          # the region's track_width minimum and clearance, both above the run's
TOOTH_W, TOOTH_C = 0.105, 0.105     # ...and a region's over a 0.8 mm array, where a pair's tooth still fits


def _array(ref, x, prefix):
    """a 5 x 5 array of pads at 1 mm, each on a net of its own, in a courtyard"""
    pads, k = [], 0
    for i in range(5):
        for j in range(5):
            k += 1
            pads.append((f"{'ABCDE'[i]}{j + 1}", j - 2.0, i - 2.0, 0.4, f'{prefix}{k}'))
    return _fp(ref, x, 100, pads, (-3.0, -3.0, 3.0, 3.0))


def _board(td, name, dru):
    """four arrays in a row -- the first two share their nets, and the last two theirs -- with a project whose
    Default class is the sizes asked for, and the rules file `dru` (None: none)"""
    parts = [_array('U1', 97, 'S'), _array('U2', 107, 'S'), _array('U3', 117, 'T'), _array('U4', 126, 'T')]
    stem = os.path.join(td, name)
    with open(stem + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(_board_text(parts))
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


def _resolved(board, sizes):
    return rb.resolve_rules(board, log=quiet, **{n: v for n, v in sizes.items() if n in rb.SIZE_ARGS})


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


def driver():
    print('1. the driver')
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'bus', _rule('array', "A.insideCourtyard('U1')", clearance=RULE_C, width=MIN_W,
                                             layer='outer'))
        run = _resolved(board, SIZES)
        ok((run.track, run.fan_track, run.clearance) == (0.1, 0.1, 0.1),
           f'LIVENESS: the sizes asked for are below the rule: {run.track} / {run.fan_track} / {run.clearance}')
        plain = rb._below(rb.escalation_ladder(run, board))
        ok(plain and min(t for t, _v in plain) < MIN_W,
           f'LIVENESS: the escalation as it was goes below the minimum: {plain}')
        calls, said = _drive(board, os.path.join(td, 'out.kicad_pcb'), [('U1', 'U2'), ('U3', 'U4')])
        ok([c[0] for c in calls] == [(('U1', 'U2'),), (('U3', 'U4'),)], f'two groups were routed: {[c[0] for c in calls]}')
        if len(calls) != 2:
            return
        (_g, at, below), (_g2, at2, below2) = calls
        got = _resolved(board, at)
        ok(abs(got.track - MIN_W) < 1e-9 and abs(got.fan_track - MIN_W) < 1e-9,
           f"the group whose array stands in the region is routed at its track_width minimum {MIN_W}: lanes "
           f"{got.track}, escapes {got.fan_track}")
        ok(abs(got.clearance - RULE_C) < 1e-9,
           f"and at its clearance {RULE_C}, over the ceiling {SIZES['clearance_ceiling']}: {got.clearance}")
        ok(below and all(t >= MIN_W - 1e-9 for t, _v in below),
           f'no rung of its escalation has a track below the minimum: {below}')
        vias = [v for _t, v in below]
        ok(vias == sorted(vias, reverse=True) and vias[0] < SIZES['via_size'] and vias[-1] == plain[-1][1],
           f"and its vias step down to the ladder's smallest as before: {vias} against {[v for _t, v in plain]}")
        argv = nb._bus_argv(board, os.path.join(td, 'b.kicad_pcb'), ('U1', 'U2'), None, 1, False, 0, at)
        flags = {a_: argv[i + 1] for i, a_ in enumerate(argv) if a_.startswith('--')}
        known = {'--' + n.replace('_', '-') for n in rb.SIZE_ARGS} | {'--src', '--dest', '--rounds', '--json-out'}
        ok(set(flags) <= known, f"a bus's process is given the flags it already takes, and no other: "
                                f"{sorted(set(flags) - known)}")
        ok(float(flags.get('--track-width', 0)) == MIN_W and float(flags.get('--fanout-track-width', 0)) == MIN_W,
           f"...its tracks the minimum: {flags.get('--track-width')} / {flags.get('--fanout-track-width')}")
        ok(any("rule 'array'" in ln and 'the courtyard of U1' in ln for ln in said),
           'and the step says which rule and courtyard raised them')
        ok({n: v for n, v in at2.items() if n in rb.SIZE_ARGS} == SIZES and set(at2) <= set(rb.SIZE_ARGS),
           f'the group whose parts stand in no region is routed at the sizes asked for: {at2}')
        ok(below2 == plain, f'and its rungs are as they were: {below2}')


def sizes():
    print('2. the sizes')
    region = getattr(rb, 'region_sizes', None)
    ok(region is not None, 'the bus step reads the rule regions its parts stand in')
    if region is None:
        return
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'none', None)
        ok(region(board, None, ['U1', 'U2'], SIZES, quiet) is SIZES, 'no rules file: the very sizes, the board not read')
        board = _board(td, 'relax', _rule('array', "A.insideCourtyard('U1')", clearance=0.05, width=0.05))
        ok(region(board, None, ['U1', 'U2'], SIZES, quiet) is SIZES,
           'a rule below the run\'s sizes and below every rung: the very sizes')
        # a minimum between the fab ladder's last rung and the sizes asked for
        board = _board(td, 'mid', _rule('array', "A.insideCourtyard('U1')", width=0.08))
        g = region(board, None, ['U1', 'U2'], SIZES, quiet)
        got = _resolved(board, g)
        tracks = [r_.track for r_ in rb._ladder(board, g)[2]]
        ok((got.track, got.fan_track) == (0.1, 0.1) and tracks and min(tracks) == 0.08,
           f"a minimum between the ladder's last rung and the sizes asked for raises nothing and stops the rungs "
           f"at it: {got.track} / {got.fan_track}, rungs {tracks}")
        board = _board(td, 'bus', _rule('array', "A.insideCourtyard('U1')", clearance=RULE_C, width=MIN_W))
        ok(region(board, None, ['U3', 'U4'], SIZES, quiet) is SIZES, 'parts outside the region: the very sizes')
        # a run above the minimum
        wide = dict(SIZES, track_width=0.2, fanout_track_width=0.15)
        g = region(board, None, ['U1', 'U2'], wide, quiet)
        got = _resolved(board, g)
        ok((got.track, got.fan_track) == (0.2, 0.15), f'a run above the minimum keeps its tracks: {got.track} / '
                                                      f'{got.fan_track}')
        _r, _pol, rungs = rb._ladder(board, g)
        tracks = [(r_.track, r_.fan_track) for r_ in rungs]
        ok(rungs and all(min(t) >= MIN_W - 1e-9 for t in tracks) and tracks[-1] == (MIN_W, MIN_W),
           f'and its rungs step down to the minimum and stop there: {tracks}')
        ok(tracks == sorted(tracks, reverse=True) and len(set(tracks)) == len(tracks),
           f'each rung narrower than the one before: {tracks}')
        # the group at the minimum: what its later stages are given
        g = region(board, None, ['U1', 'U2'], SIZES, quiet)
        _rr, standing = rb._standing_sizes(board, {}, g)
        args = rb.router_args(_parse(board), standing)
        flags = {a_: args[i + 1] for i, a_ in enumerate(args) if a_.startswith('--') and i + 1 < len(args)}
        ok(float(flags.get('--track-width', 0)) == MIN_W and float(flags.get('--clearance', 0)) == RULE_C
           and float(flags.get('--clearance-ceiling', 0)) == RULE_C,
           f"the router buses' route.py is given the group's sizes: {flags}")
        import rules as _rules
        prev = _rules.active()
        try:
            _rules.install(got)
            four = rb._fan_facts(g)[0]
        finally:
            _rules.install(prev)
        ok(four == [SIZES['clearance_ceiling'], SIZES['track_width'], SIZES['via_size'], SIZES['via_drill']],
           f"the chain's own fanouts are asked at the sizes the step was given: {four}")


def stages():
    print('3. what a stage narrows of its own accord')
    import dataclasses
    import types
    import rules as _rules
    ok('track_floor' in {f.name for f in dataclasses.fields(_rules.Rules)},
       "the run's rules carry a region's track-width minimum to every stage")
    if 'track_floor' not in {f.name for f in dataclasses.fields(_rules.Rules)}:
        return
    import braid
    import fab_tiers as ft
    import joint_escape as je
    with tempfile.TemporaryDirectory() as td:
        board = _board(td, 'bus', _rule('array', "A.insideCourtyard('U1')", clearance=RULE_C, width=MIN_W))
        g = rb.region_sizes(board, None, ['U1', 'U2'], SIZES, quiet)
        run, _pol, rungs = rb._ladder(board, g)
        ok(run.track_floor == MIN_W and all(r_.track_floor == MIN_W for r_ in rungs),
           f"a group's rules, and every rung's, carry it: {run.track_floor}, {[r_.track_floor for r_ in rungs]}")
        prev = _rules.active()
        # a stage in a process of its own reads the rules the driver supplied
        import awx_settings
        with awx_settings.given({**awx_settings.environ(), _rules.SETTING: _rules.as_setting(run)}):
            got = _rules.supplied()
        ok(got is not None and got.track_floor == MIN_W, f'and a stage in its own process reads it: '
                                                          f'{got and got.track_floor}')
        floors = ft.escalation_rungs(4)
        ok(floors and min(f['track_width'] for f in floors) < MIN_W, 'LIVENESS: the fab ladder goes below the minimum')
        # an array's whole escape a rung down
        esc = je.escape_ladder(run, floors)
        ok(len(esc) > 1 and all(r_.fan_track >= MIN_W - 1e-9 for r_ in esc)
           and esc[-1].via_size == min(f['via_diameter'] for f in floors),
           f"an array's escape a rung down keeps its track at the minimum, its via stepping down: "
           f"{[(r_.fan_track, r_.via_size) for r_ in esc]}")
        free = je.escape_ladder(dataclasses.replace(run, track_floor=0.0), floors)
        ok(min(r_.fan_track for r_ in free) < MIN_W, f'...which without a region goes below it: '
                                                     f'{[(r_.fan_track, r_.via_size) for r_ in free]}')
        # a lane's end stretches: no neck where the narrowest width allowed is the lanes' own

        class Lay:
            """the lay, as far as the necked search reads it before it lays anything"""
            ctx = types.SimpleNamespace(cfg=types.SimpleNamespace(layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'],
                                                                  track_width=MIN_W))
            _geo = {'lanes': {'N': {'pieces': []}}}

            @property
            def lane_xy(self):
                raise RuntimeError('went on to neck the lane')

        def necked(rules_):
            try:
                _rules.install(rules_)
                return braid.route_lane_necked(Lay(), 'N', 1, [], [], None, 0.0)
            except RuntimeError as e:
                return str(e)
            finally:
                _rules.install(prev)
        ok(necked(run) is None, f"a lane's end stretches are not necked below the minimum: {necked(run)}")
        ok(necked(dataclasses.replace(run, track_floor=0.0)) == 'went on to neck the lane',
           'LIVENESS: without a region the same lane is necked')


def teeth():
    print("4. a served array's teeth")
    import test_622_served_pair_teeth as synth          # (its board: an 8 x 8 array served as a bus step serves it)
    import served_pairs as sp
    import autoroute as ar
    # a rule area over the array, every layer: both a tooth from the balls and one from the field's vias stand in it
    x0, x1 = synth.X0 - 1.0, synth.X0 + (synth.N - 1) * synth.PITCH + 1.0
    room = ('\t(zone (layer "F.Cu") (uuid "c0000000-0000-0000-0000-0000000000aa") (name "ROOM")\n'
            '\t\t(hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
            '\t\t(keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
            '\t\t(fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            f'\t\t(polygon (pts (xy {x0} {x0}) (xy {x1} {x0}) (xy {x1} {x1}) (xy {x0} {x1}))))\n')
    dru = synth.DRU + (f'(rule ROOM (constraint track_width (min {TOOTH_W}mm)) '
                       f'(constraint clearance (min {TOOTH_C}mm))\n'
                       '  (condition "A.insideArea(\'ROOM\')"))\n')
    with tempfile.TemporaryDirectory() as td:
        paths = {}
        for name, copper in (('field', True), ('pre', False)):
            txt = synth.board_text(copper=copper)
            end = txt.rstrip().rfind(')')
            paths[name] = os.path.join(td, name + '.kicad_pcb')
            with open(paths[name], 'w', encoding='utf-8') as f:
                f.write(txt[:end] + room + txt[end:])
            with open(paths[name][:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as f:
                f.write(dru)
        width, gap = ar.pair_step_sizes(paths['field'])
        ok(width < TOOTH_W and max(gap, synth.CLEAR) < TOOTH_C,
           f"LIVENESS: the pair step's width and gap are below the rule: {width} / {gap}")
        out = os.path.join(td, 'teeth.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            rec = sp.lay_teeth(paths['field'], out, before=paths['pre'], arrays=['U1'],
                               sizes=dict(clearance=synth.CLEAR, track_width=synth.TRACK, via_size=synth.VIA,
                                          via_drill=synth.DRILL), log=quiet)
        ok(rec.get('board') and rec['teeth'], f"LIVENESS: a tooth was laid: {[t['legs'] for t in rec['teeth']]}")
        if not rec.get('board'):
            return
        before, after = synth.parse(paths['field']), synth.parse(out)
        old = {(s.net_id, s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for s in before.segments}
        new = [s for s in after.segments
               if (s.net_id, s.layer, s.start_x, s.start_y, s.end_x, s.end_y) not in old]
        widths = sorted({round(s.width, 4) for s in new})
        ok(new and widths == [TOOTH_W], f"every track of the teeth is drawn at the region's minimum {TOOTH_W}: "
                                        f"{widths} ({len(new)} tracks)")
        seps = []
        for t in rec['teeth']:
            (ax, ay), (bx, by) = t['tips']
            seps.append(round(((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5, 4))
        ok(seps and all(abs(s - (TOOTH_W + TOOTH_C)) < 1e-3 for s in seps),
           f"and a tooth's legs stand at the region's clearance at its tips, {TOOTH_W + TOOTH_C:.4f} mm centre to "
           f"centre: {seps}")


def main():
    driver()
    sizes()
    stages()
    teeth()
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
