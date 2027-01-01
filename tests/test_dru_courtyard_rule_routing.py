#!/usr/bin/env python3
"""A `.kicad_dru` clearance / track_width rule conditioned on a part's
courtyard is ROUTED to, by every step, as a rule area's is.

`(rule ... (condition "A.insideCourtyard('U1')") (constraint track_width
(min ...)) (constraint clearance (min ...)))` was graded by where each track
stands (check_drc, KiCad) and read by no routing step: the run said "NOT
honoured (predicate insideCourtyard() not modelled)", drew its own width and
kept its own clearance inside the courtyard, and shipped a track_width error
per track there.

The part's courtyard is now a region of the rule-area reader
(`area_clearance`): the rule's clearance replaces the class values inside
it, and a track of the run narrower than the rule's track_width minimum is
drawn at that minimum inside it and at its own width outside. Every board
here is synthetic.

  1. a rule ABOVE the run's sizes (clearance 0.3 / track 0.3 over 0.2 / 0.2):
     two nets pass a 1.0 mm slot OUTSIDE the courtyard side by side, 0.2 mm
     apart, and cannot both pass the same slot INSIDE it; their tracks are
     0.3 mm wide inside and 0.2 mm outside, 0.3 mm from each other and from
     the part's pads inside; check_drc is clean; the run names the rule as
     routed to;
  2. a rule BELOW the class (clearance 0.15 under 0.2): a net whose only way
     is a 0.55 mm gap in the part's courtyard routes through it, clean; the
     same with a rule that wants both items of a pair in there;
  3. the regions: `(layer outer)` on four copper layers is F.Cu and B.Cu; the
     Front / Back predicates read the part's own-side and other-side
     courtyard; an OR of two parts, or one rule per part with the same value
     and no rule between them, is one region of both outlines, another value
     or a rule between them two; `A.Type != 'Zone'` beside the place takes
     nothing from it, and the same place asked of B too adds nothing; a
     condition that wants A AND B in it, and asks less than the class, holds
     its cells so far inside that what is outside keeps the class distance,
     and binds a pair only where both are in the courtyard (one that asks
     more holds the whole courtyard, and a width is asked of no pair); a
     condition that is more than courtyard predicates on A is not routed to
     and still reported;
  4. a fan-out's scalars: the escape of the part in the courtyard is floored
     at the rule's clearance and track_width minimum, another part's is not,
     and bga_fanout.py draws every escape track at the minimum;
  5. the width pass, on a rule AREA's track_width minimum (the same reader):
     a track of the run is split at the area's split zone and drawn at the
     minimum inside; a track already necked below the run's width and locked
     copper stay; the pass is stable on its own output.

    python3 tests/test_dru_courtyard_rule_routing.py
"""
import json
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import check, evidence  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
FAILS = []
_U = [0]
_NETS = {}      # net name -> id, over every board of this test


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _uid():
    _U[0] += 1
    return f"a0000000-0000-0000-0000-{_U[0]:012d}"


def _fp(ref, x, y, pads, crt=None, side='F', other_crt=None, shape='rect'):
    """A part at (x, y): SMD pads (number, x, y, size x, size y, net name or
    None), a courtyard rectangle on its own side and, with ``other_crt``,
    one on the other side."""
    o = 'B' if side == 'F' else 'F'
    s = (f'(footprint "lib:{ref}_fp" (layer "{side}.Cu") (uuid "{_uid()}")\n  (at {x} {y} 0)\n'
         f'  (property "Reference" "{ref}" (at 0 -12 0) (layer "{side}.SilkS") '
         f'(uuid "{_uid()}") (effects (font (size 1 1) (thickness 0.15))))\n')
    for rect, lay in ((crt, side), (other_crt, o)):
        if rect:
            s += (f'  (fp_rect (start {rect[0]} {rect[1]}) (end {rect[2]} {rect[3]}) '
                  f'(stroke (width 0.05) (type solid)) (fill no) (layer "{lay}.CrtYd") '
                  f'(uuid "{_uid()}"))\n')
    for num, px, py, sx, sy, net in pads:
        s += (f'  (pad "{num}" smd {shape} (at {px} {py}) (size {sx} {sy}) '
              f'(layers "{side}.Cu")'
              + (f' (net {_NETS.setdefault(net, len(_NETS) + 1)} "{net}")' if net else '')
              + f' (uuid "{_uid()}"))\n')
    return s + ')\n'


def _board(parts, inner=False):
    layers = '(0 "F.Cu" signal) ' + ('(4 "In1.Cu" signal) (6 "In2.Cu" signal) ' if inner
                                     else '') + '(2 "B.Cu" signal)'
    return ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
            ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
            f' (layers {layers} (25 "Edge.Cuts" user) '
            '(31 "F.CrtYd" user "F.Courtyard") (29 "B.CrtYd" user "B.Courtyard") '
            '(5 "F.SilkS" user "F.Silkscreen") (7 "B.SilkS" user "B.Silkscreen"))\n'
            ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
            + ''.join(f' (net {i} "{n}")' for n, i in _NETS.items()) + '\n'
            ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
            '(fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-0000-0000-000000000001"))\n'
            + ''.join(parts) + ')\n')


def _project(clearance=0.2, track=0.2):
    return {'board': {'design_settings': {'rules': {
                'min_clearance': 0.05, 'min_track_width': 0.05,
                'min_copper_edge_clearance': 0.2}}},
            'net_settings': {'meta': {'version': 4}, 'classes': [{
                'name': 'Default', 'clearance': clearance, 'track_width': track,
                'via_diameter': 0.45, 'via_drill': 0.3}], 'netclass_patterns': []}}


def _write(td, name, board, dru, project=None):
    stem = os.path.join(td, name)
    with open(stem + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(board)
    with open(stem + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(project or _project(), fh)
    with open(stem + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n' + dru)
    return stem + '.kicad_pcb'


def _rule(name, cond, clearance=None, width=None, layer=None):
    return (f'(rule "{name}"' + (f' (layer {layer})' if layer else '')
            + (f' (constraint track_width (min {width}mm))' if width else '')
            + (f' (constraint clearance (min {clearance}mm))' if clearance else '')
            + f' (condition "{cond}"))\n')


def _route(board, nets, td, tag):
    out = os.path.join(td, tag + '_out.kicad_pcb')
    summary = os.path.join(td, tag + '.json')
    r = check(PY + [os.path.join(REPO, 'py_router', 'route.py'), board, out, '--nets', *nets,
                    '--layers', 'F.Cu', '--track-width', '0.2', '--clearance', '0.2',
                    '--escalation', 'off', '--json-out', summary], accept=True, timeout=900)
    with open(evidence(summary, 'the summary'), encoding='utf-8') as fh:
        return json.load(fh), (r.stdout or '') + (r.stderr or ''), out


def _drc(board):
    """check_drc's report of ``board`` at KiCad's own tolerance. It exits 1
    on a finding, so the exit code is not asserted; a report without its
    verdict line is a broken run."""
    import subprocess
    d = subprocess.run(PY + [os.path.join(REPO, 'py_router', 'check_drc.py'),
                             evidence(board, 'the routed board'),
                             '--clearance-margin-mm', '0.0005'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace',
                       cwd=REPO, timeout=900)
    text = d.stdout or ''
    assert 'DRC VIOLATIONS' in text, f"BROKEN TEST: check_drc gave no verdict\n{text[-800:]}" \
                                     f"\n{(d.stderr or '')[-800:]}"
    return text


def _drc_clean(board):
    text = _drc(board)
    return 'NO DRC VIOLATIONS FOUND' in text, text


def _parse(path):
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(evidence(path, 'a board'))


def _gap(a, b):
    """Edge-to-edge distance of two tracks."""
    from shapely.geometry import LineString
    return (LineString([(a.start_x, a.start_y), (a.end_x, a.end_y)]).distance(
        LineString([(b.start_x, b.start_y), (b.end_x, b.end_y)])) - (a.width + b.width) / 2.0)


# The slot between two net-less wall pads, 1.1 mm wide: two 0.2 mm tracks
# pass it 0.2 mm apart (0.25 mm from each wall); one 0.3 mm track passes it
# 0.3 mm or more from each wall, two (1.5 mm) do not.
SLOT = 0.55


def _walls(x, top, bottom):
    """Two wall pads at local x, from ``top`` up to the slot and from the
    slot down to ``bottom`` (local y)."""
    return [('w1', x, (top - SLOT) / 2.0, 0.5, -SLOT - top, None),
            ('w2', x, (bottom + SLOT) / 2.0, 0.5, bottom - SLOT, None)]


def tight_board(td):
    """The board of scenario 1 written into ``td`` (the GUI gate
    tests/gui_parity/test_dru_courtyard_rule_gui.py routes it too): nets N
    and M from J1, through the slot of W1, to U1's pads behind the slot in
    U1's courtyard (x 106-114, y 96-104), under a rule of clearance 0.3 /
    track_width 0.3 there and a class of 0.2 / 0.2."""
    return _write(td, 'tight', _board([
        _fp('J1', 93, 100, [('1', 0, -0.2, 0.2, 0.2, 'N'), ('2', 0, 0.2, 0.2, 0.2, 'M')]),
        # the slot outside the courtyard: walls to 0.4 mm of the board edge
        _fp('W1', 99, 100, _walls(0, -9.6, 9.6)),
        # the same slot inside it, its walls ending inside the courtyard
        _fp('U1', 110, 100, _walls(-2, -3.0, 3.0) + [
            ('1', 2, -1.0, 0.5, 0.5, 'N'), ('2', 2, 1.0, 0.5, 0.5, 'M')],
            crt=(-4, -4, 4, 4))]),
        _rule('part', "A.insideCourtyard('U1')", clearance=0.3, width=0.3, layer='outer'))


def tight():
    print("1. a rule above the run's sizes")
    from shapely.geometry import LineString, box
    court = box(106.0, 96.0, 114.0, 104.0)
    with tempfile.TemporaryDirectory() as td:
        board = tight_board(td)
        doc, log, out = _route(board, ['N', 'M'], td, 'tight')
        ok(sorted(doc.get('routed_single') or []) == ['M', 'N'] and not doc.get('failed_single'),
           f"both nets route: {doc.get('routed_single')} / {doc.get('failed_single')}")
        ok("in the courtyard of U1, clearance min 0.3 mm: tracks and vias are routed to it "
           "there; track_width min 0.3 mm: a narrower track of the run is drawn at it there"
           in log and 'NOT honoured' not in log,
           "the run names the rule as routed to, and no rule as not honoured")
        pcb = _parse(out)
        name = {nid: n.name for nid, n in pcb.nets.items()}
        inside, outside = [], []
        for s in pcb.segments:
            line = LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])
            # KiCad's reading: the track's copper overlaps the courtyard
            (inside if court.distance(line) < s.width / 2.0 - 1e-9 else outside).append(s)
        ok({name[s.net_id] for s in inside} == {'N', 'M'}
           and {name[s.net_id] for s in outside} == {'N', 'M'},
           f"both nets have track inside the courtyard and outside it "
           f"({len(inside)} / {len(outside)} pieces)")
        ok(inside and all(abs(s.width - 0.3) < 1e-9 for s in inside),
           f"every track KiCad binds by the courtyard is 0.3 mm wide: "
           f"{sorted({s.width for s in inside})}")
        ok(outside and all(abs(s.width - 0.2) < 1e-9 for s in outside),
           f"every other track is 0.2 mm wide: {sorted({s.width for s in outside})}")
        pairs_in = [_gap(a, b) for a in inside for b in pcb.segments
                    if name[a.net_id] != name[b.net_id]]
        ok(pairs_in and min(pairs_in) >= 0.3 - 1e-6,
           f"N and M keep 0.3 mm where one of them is in the courtyard: "
           f"{round(min(pairs_in), 4) if pairs_in else None}")
        pairs_out = [_gap(a, b) for a in outside for b in outside
                     if name[a.net_id] == 'N' and name[b.net_id] == 'M']
        ok(pairs_out and abs(min(pairs_out) - 0.2) < 1e-6,
           f"and run 0.2 mm apart through the slot outside it: "
           f"{round(min(pairs_out), 4) if pairs_out else None}")
        slot = [s for s in inside
                if min(s.start_x, s.end_x) <= 107.75 and max(s.start_x, s.end_x) >= 108.25
                and abs(s.start_y - 100.0) < SLOT and abs(s.end_y - 100.0) < SLOT]
        ok(len({name[s.net_id] for s in slot}) <= 1,
           f"at most one of them passes the slot inside the courtyard: "
           f"{sorted({name[s.net_id] for s in slot})}")
        clean, text = _drc_clean(out)
        ok(clean, "check_drc is clean" if clean else
           "check_drc is clean: " + ' | '.join(
               l.strip() for l in text.splitlines() if 'violations (' in l))
        ok(not doc.get('area_necks'),
           f"a widened track is not reported as a neck: {doc.get('area_necks')}")
        ok(not doc.get('area_width_shortfalls'),
           f"and no track ships below the minimum: {doc.get('area_width_shortfalls')}")


def relaxing():
    print("2. a rule below the class")
    both = "A.intersectsCourtyard('U2') && B.intersectsCourtyard('U2') && A.Type != 'Zone' && B.Type != 'Zone'"
    for cond, where in (("A.insideCourtyard('U2')", ''), (both, ' for two items inside')):
        _relaxing(cond, where)


def _relaxing(cond, where):
    print(f"   `{cond}`")
    with tempfile.TemporaryDirectory() as td:
        # the wall's gap is 0.55 mm: a 0.2 mm track passes it at 0.15 mm, not at 0.2
        gap = 0.275
        board = _write(td, 'relax', _board([
            _fp('J1', 95, 100, [('1', 0, 0, 0.5, 0.5, 'R')]),
            _fp('U2', 110, 100, [
                ('w1', 0, (-9.6 - gap) / 2.0, 0.5, 9.6 - gap, None),
                ('w2', 0, (9.6 + gap) / 2.0, 0.5, 9.6 - gap, None)],
                crt=(-1.5, -9.8, 1.5, 9.8)),
            _fp('J2', 125, 100, [('1', 0, 0, 0.5, 0.5, 'R')])]),
            _rule('part', cond, clearance=0.15))
        doc, log, out = _route(board, ['R'], td, 'relax')
        ok(doc.get('routed_single') == ['R'] and not doc.get('failed_single'),
           f"the net routes: {doc.get('routed_single')} / {doc.get('failed_single')}")
        ok(f"in the courtyard of U2{where}, clearance min 0.15 mm: tracks and vias are routed to it "
           "there" in log, "the run names the rule as routed to")
        pcb = _parse(out)
        through = [s for s in pcb.segments
                   if min(s.start_x, s.end_x) <= 109.75 and max(s.start_x, s.end_x) >= 110.25]
        ok(len(through) >= 1 and all(abs(s.start_y - 100.0) < gap and abs(s.end_y - 100.0) < gap
                                     and abs(s.width - 0.2) < 1e-9 for s in through),
           f"its 0.2 mm track passes the gap: "
           f"{[(s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in through]}")
        clean, text = _drc_clean(out)
        ok(clean, "check_drc is clean" if clean else
           "check_drc is clean: " + ' | '.join(
               l.strip() for l in text.splitlines() if 'violations (' in l))


def _config(board, clearance=0.2, track=0.2):
    """(a routing config with the board's rules installed, the console of
    the install, the board)."""
    import contextlib
    import io
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    pcb = _parse(board)
    cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=clearance,
                          track_width=track)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        install_layer_clearances(cfg, None, board, pcb, net_keepouts=True)
    return cfg, buf.getvalue(), pcb


def _regions(board, clearance=0.2, track=0.2):
    """(the regions a routing config reads off the board, its rules, the
    console of the install)."""
    cfg, text, pcb = _config(board, clearance, track)
    area = getattr(cfg, 'area_clearance', None)
    return (area.regions if area is not None else []), cfg.rules, text, pcb


def regions():
    print("3. the regions")
    u1 = _fp('U1', 100, 100, [('1', 0, 0, 0.5, 0.5, 'N')], crt=(-2, -2, 2, 2),
             other_crt=(-2, 3, 2, 7))
    u2 = _fp('U2', 120, 100, [('1', 0, 0, 0.5, 0.5, 'N')], crt=(-1, -1, 1, 1), side='B')
    own, other = (98.0, 98.0, 102.0, 102.0), (98.0, 103.0, 102.0, 107.0)
    every = ['B.Cu', 'F.Cu', 'In1.Cu', 'In2.Cu']
    with tempfile.TemporaryDirectory() as td:
        def got(tag, dru):
            """[(the courtyards a region is made of, its layers, the bounds
            of each outline, its clearance)], the rules, the console."""
            board = _write(td, tag, _board([u1, u2], inner=True), dru)
            regs, rules, text, _pcb = _regions(board)
            return ([(list(getattr(r, 'names', ())), sorted(r.layers),
                      sorted(tuple(round(v, 3) for v in g.bounds)
                             for g in getattr(r.polygon, 'geoms', [r.polygon])), r.value)
                     for r in regs], rules, text)

        def one(tag, cond, **kw):
            return got(tag, _rule('part', cond, clearance=0.3, **kw))
        rows, _rules, _t = one('outer', "A.insideCourtyard('U1')", layer='outer')
        ok(rows == [(['courtyard of U1', 'courtyard of U1 (the other side)'],
                     ['B.Cu', 'F.Cu'], [own, other], 0.3)],
           f"insideCourtyard() under (layer outer): both of the part's courtyards, on "
           f"F.Cu and B.Cu of four layers: {rows}")
        rows, _rules, _t = one('front', "A.insideFrontCourtyard('U1')")
        ok(rows == [(['courtyard of U1'], every, [own], 0.3)],
           f"insideFrontCourtyard(): the part's own-side courtyard, every layer: {rows}")
        rows, _rules, _t = one('back', "A.insideBackCourtyard('U1')")
        ok(rows == [(['courtyard of U1 (the other side)'], every, [other], 0.3)],
           f"insideBackCourtyard(): the other one: {rows}")
        rows, _rules, _t = one('two', "A.insideFrontCourtyard('U1') || "
                                      "A.intersectsCourtyard('U2')")
        ok([r[0] for r in rows] == [['courtyard of U1', 'courtyard of U2']],
           f"an OR of two parts is both parts' courtyards: {[r[0] for r in rows]}")
        for tag, cond in (('zone', "A.Type != 'Zone' && A.insideFrontCourtyard('U1')"),
                          ('zones', "A.insideFrontCourtyard('U1') && A.Type != 'Zone' && B.Type != 'Zone'"),
                          ('either', "A.insideFrontCourtyard('U1') || B.insideFrontCourtyard('U1')")):
            rows, _rules, _t = one(tag, cond)
            ok(rows == [(['courtyard of U1'], every, [own], 0.3)],
               f"`{cond}`: the same region: {rows}")
        # one rule per part: alike and next to each other they are composed
        # as one region; a rule between them, or another value, keeps them apart
        a = _rule('a', "A.insideFrontCourtyard('U1')", clearance=0.3)
        rows, _rules, _t = got('alike', a + _rule('b', "A.insideCourtyard('U2')",
                                                  clearance=0.3))
        ok([r[0] for r in rows] == [['courtyard of U1', 'courtyard of U2']],
           f"two rules of one value, one per part, are one region: {[r[0] for r in rows]}")
        rows, _rules, _t = got('value', a + _rule('b', "A.insideCourtyard('U2')",
                                                  clearance=0.4))
        ok([(r[0], r[3]) for r in rows] == [(['courtyard of U1'], 0.3),
                                            (['courtyard of U2'], 0.4)],
           f"two values are two regions: {[(r[0], r[3]) for r in rows]}")
        rows, _rules, _t = got('between', a
                               + '(rule "mid" (layer inner) (constraint clearance '
                                 '(min 0.25mm)))\n'
                               + _rule('b', "A.insideCourtyard('U2')", clearance=0.3))
        ok([r[0] for r in rows] == [['courtyard of U1'], ['courtyard of U2']],
           f"and so are two rules with a clearance rule between them in the file: "
           f"{[r[0] for r in rows]}")
        pair = "A.insideFrontCourtyard('U1') && B.insideFrontCourtyard('U1')"
        cfg, _t, _pcb = _config(_write(td, 'pair', _board([u1, u2], inner=True), _rule('part', pair, clearance=0.15)))
        (r,), back = cfg.area_clearance.regions, cfg.clearance + cfg.via_size / 2.0
        ok([round(v, 6) for v in r.polygon.bounds] == [round(v, 6) for v in (98 + back, 98 + back, 102 - back, 102 - back)] and r.whole.bounds == own,
           f"`{pair}` below the class: its cells stand {back:g} mm inside the courtyard: {r.polygon.bounds}")
        at = {n: cfg.area_clearance.own_index(x, 100, x + 0.5, 100, 'F.Cu') for n, x in (('in', 100.0), ('edge', 101.8), ('out', 103.0))}
        said = {(a, b): cfg.area_clearance.pair_value(at[a], at[b], 0.2, 'F.Cu') for a in at for b in at}
        ok(all(v == (0.2 if 'out' in k else 0.15) for k, v in said.items()), f"...and a pair is bound where both are in it: {said}")
        import numpy as np
        short = cfg.area_clearance.pair_excess(at['in'], np.array([at['edge'], at['out']]), 0.2, 'F.Cu')
        ok(round(float(short[0]), 6) == -0.05 and np.isnan(short[1]), f"...the same for many at once: {short}")
        rows, _rules, _t = one('pair_more', pair)
        ok([r[2:] for r in rows] == [([own], 0.3)], f"...above the class: the whole courtyard: {rows}")
        regs, rules, _t, _pcb = _regions(_write(td, 'pair_width', _board([u1, u2], inner=True), _rule('part', pair, width=0.3)))
        ok(not regs and [n for n, _w in rules.unsupported()] == ['part'], f"...of a track's width: not routed to: {regs}")
        for tag, cond in (('and', "A.insideCourtyard('U1') && A.NetName == 'N'"),
                          ('not', "!A.insideCourtyard('U1')"),
                          ('other', "A.insideCourtyard('U1') || B.insideCourtyard('U2')")):
            rows, rules, text = one(tag, cond)
            ok(not rows and [n for n, _w in rules.unsupported()] == ['part']
               and "NOT honoured" in text,
               f"`{cond}` is not routed to and is reported as not honoured: {rows}")
            ok("rule 'part': its courtyard clearance is NOT routed to (its condition is "
               "more than courtyard predicates on A)" in text,
               "and the run says why")


def fanout_floors():
    print("4. a fan-out's scalars")
    import area_clearance
    floors = getattr(area_clearance, 'part_region_floors', None)
    ok(floors is not None, "the fan-out engines have a rule-region floor to read")
    # two copper layers: the fab floor is 0.127 mm, the run's sizes here
    pitch, n = 1.0, 5
    balls, partners, k = [], [], 0
    for i in range(n):
        for j in range(n):
            k += 1
            balls.append((f"{'ABCDE'[i]}{j + 1}", round((j - 2) * pitch, 3),
                          round((i - 2) * pitch, 3), 0.4, 0.4, f"S{k}"))
            partners.append((str(k), 0, round((k - 13) * 0.7, 3), 0.4, 0.4, f"S{k}"))
    # X1: a second part under a rule of its own with the same values, so the
    # two courtyards are read as one region
    parts = [_fp('U1', 105, 100, balls, crt=(-3.0, -3.0, 3.0, 3.0), shape='circle'),
             _fp('J1', 124, 100, partners),
             _fp('X1', 115, 94, [('1', 0, 0, 0.5, 0.5, None)], crt=(-1, -1, 1, 1))]
    with tempfile.TemporaryDirectory() as td:
        board = _write(td, 'fan', _board(parts),
                       _rule('part', "A.insideCourtyard('U1')", clearance=0.15, width=0.15,
                             layer='outer')
                       + _rule('other', "A.insideCourtyard('X1')", clearance=0.15, width=0.15,
                               layer='outer'), project=_project(0.127, 0.127))
        pcb = _parse(board)
        regs, _rules, _text, _pcb = _regions(board, 0.127, 0.127)
        ok(len(regs) == 1 and regs[0].where == 'the courtyards of U1, X1',
           f"the two rules' courtyards are one region: {[r.where for r in regs]}")
        if floors is not None:
            c, w, lines = floors(pcb, pcb.footprints['U1'], ['F.Cu', 'B.Cu'], 0.127, 0.127)
            ok(abs(c - 0.15) < 1e-9 and abs(w - 0.15) < 1e-9 and len(lines) == 2,
               f"the part in the courtyard escapes at the rule's clearance and "
               f"track_width minimum: {c} / {w}")
            ok(all("rule 'part':" in l and 'in the courtyard of U1,' in l for l in lines),
               f"and its lines name the rule and courtyard its pads stand in, not the "
               f"region's other one: {lines}")
            c, w, lines = floors(pcb, pcb.footprints['J1'], ['F.Cu', 'B.Cu'], 0.127, 0.127)
            ok((c, w, lines) == (0.127, 0.127, []),
               f"a part outside it keeps the run's: {c} / {w}")
        out = os.path.join(td, 'fan_out.kicad_pcb')
        r = check(PY + [os.path.join(REPO, 'py_router', 'bga_fanout.py'), board,
                        '--output', out, '--component', 'U1', '--nets', '*',
                        '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.127',
                        '--clearance', '0.127', '--via-size', '0.45', '--via-drill', '0.3'],
                  accept=True, timeout=900)
        routed = _parse(out)
        widths = sorted({round(s.width, 4) for s in routed.segments})
        ok(routed.segments and widths == [0.15],
           f"bga_fanout.py draws every escape track at the minimum: {widths} "
           f"({len(routed.segments)} tracks)")
        clean, text = _drc_clean(out)
        ok(clean, "check_drc is clean on the fan-out" if clean else
           "check_drc is clean on the fan-out: " + ' | '.join(
               l.strip() for l in text.splitlines() if 'violations (' in l))
        ok("U1's escape is drawn at its track_width minimum in the courtyard of U1"
           in (r.stdout or ''), "and the fan-out says which rule set its width")


ROOM = ('  (zone (layer "F.Cu") (uuid "c0000000-0000-0000-0000-000000000001") (name "ROOM")\n'
        '    (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
        '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) '
        '(footprints allowed))\n'
        '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
        '    (polygon (pts (xy 100 95) (xy 110 95) (xy 110 105) (xy 100 105))))\n')


def width_pass():
    print("5. the width pass")
    import area_clearance
    from synth import make_seg
    widen = getattr(area_clearance, 'raise_tracks', None)
    ok(widen is not None, "the width pass widens a track below a region's minimum")
    with tempfile.TemporaryDirectory() as td:
        board = _write(td, 'room', _board([
            _fp('J1', 95, 100, [('1', 0, 0, 0.5, 0.5, 'N')]),
            _fp('J2', 125, 100, [('1', 0, 0, 0.5, 0.5, 'N')]), ROOM]),
            '(rule "room" (constraint track_width (min 0.3mm)) '
            '(condition "A.insideArea(\'ROOM\')"))\n')
        cfg, _text, pcb = _config(board)
        area = getattr(cfg, 'area_clearance', None)
        regs = area.regions if area is not None else []
        ok(len(regs) == 1 and getattr(regs[0], 'min_width', None) == 0.3
           and regs[0].value is None and regs[0].ring > 0 and not regs[0].tight,
           f"a rule area's track_width minimum above the run's 0.2 mm is a region that "
           f"reserves it, its clearance as it was: "
           f"{[(r.area, getattr(r, 'min_width', None), r.value) for r in regs]}")
        if widen is None or not regs:
            return
        net = next(nid for nid, n in pcb.nets.items() if n.name == 'N')
        reach = area.split_reach
        segs = [make_seg(96, 100, 124, 100, net_id=net, width=0.2)]
        widen(segs, cfg, net)
        got = [(round(s.start_x, 4), round(s.end_x, 4), s.width) for s in segs]
        ok(got == [(96, round(100 - reach, 4), 0.2),
                   (round(100 - reach, 4), round(110 + reach, 4), 0.3),
                   (round(110 + reach, 4), 124, 0.2)],
           f"a 0.2 mm track across the area is 0.3 mm inside its split zone "
           f"({reach:g} mm past the edge) and 0.2 mm outside: {got}")
        before = [(s.start_x, s.end_x, s.width) for s in segs]
        widen(segs, cfg, net)
        ok([(s.start_x, s.end_x, s.width) for s in segs] == before,
           "and the pass is stable on its own output")
        neck = [make_seg(102, 101, 108, 101, net_id=net, width=0.15)]
        widen(neck, cfg, net)
        ok([s.width for s in neck] == [0.15],
           f"a track necked below the run's width stays as it is: {[s.width for s in neck]}")
        held = [make_seg(102, 102, 108, 102, net_id=net, width=0.2, locked=True)]
        widen(held, cfg, net)
        ok([s.width for s in held] == [0.2],
           f"and so does locked copper: {[s.width for s in held]}")


def main():
    tight()
    relaxing()
    regions()
    fanout_floors()
    width_pass()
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
