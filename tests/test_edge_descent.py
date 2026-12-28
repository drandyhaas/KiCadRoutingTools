#!/usr/bin/env python3
"""A net stays open for no more of the board's own edge distance than a fab needs (edge_descent).

Two halves of a board joined by a bridge 1 mm wide, 0.5 mm asked from the edge (KiCad's stock value): a net across the
bridge has no way there at all, whatever the order of the routes.

1. by default route.py joins it, nearer to the edge than 0.5 and as far off as the bridge lets it; no other copper comes
   nearer than 0.5, and the project's rule stays 0.5: the board's rules file gets a rule for that one net's tracks and vias,
   which check_drc grades by (and KiCad, where it is installed), and the run says all of it in a line and in its summary;
2. the next step holds its own copper to the 0.5, may lay that net by its rule, and writes no second one; the rule goes again
   when the net's copper keeps the 0.5, and leaves the board's own rules as they were;
3. a net that is open for another reason -- pads round it -- is not asked at the edge, and the run looks for that once, not
   in every lap;
4. a connector's shell pad, a slot milled through it and copper of no net drawn round it: a track comes as near to the slot
   as the fab makes it and no nearer, in that pad too (the pass that leads an end deeper into its pad did not ask);
5. a second net on a board that has such a rule already is asked by its own distance, and so is one on a board with edge rules
   of its own for another net and for a part's pads, which stay;
6. under `--escalation board` and `off`, and with the project left alone, it stays open and no rule is written, and so it
   does by default where a `.kicad_dru` rule of the board's own holds the net at a distance from the edge.

    python3 tests/test_edge_descent.py
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from check_drc import _segment_to_rings_distance, board_edge_geometry      # noqa: E402
import edge_descent                                                         # noqa: E402
from edge_descent import RULE, rules_beside                                 # noqa: E402
from kicad_parser import parse_kicad_pcb                                    # noqa: E402
from synth import RoutingBoard                                              # noqa: E402

FAILS = []
OUTLINE = [(0, 0), (12, 0), (12, 5.5), (15, 5.5), (15, 0), (27, 0), (27, 12), (15, 12), (15, 6.5), (12, 6.5), (12, 12), (0, 12)]
RULES = {'min_copper_edge_clearance': 0.5, 'min_track_width': 0.15, 'min_via_diameter': 0.5, 'min_through_hole_diameter': 0.3,
         'min_clearance': 0.15}


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def board(folder, name, dru=None, walled=False, milled=False):
    b = RoutingBoard(27, 12, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu') if milled else ('F.Cu', 'B.Cu'))
    b.pad('A1', 4, 6, 'ACROSS')
    b.pad('A2', 23, 6, 'ACROSS')
    for ref, x, y, net in (('B1', 2, 2, 'LEFT'), ('B2', 9, 10, 'LEFT'), ('C1', 18, 2, 'RIGHT'), ('C2', 25, 10, 'RIGHT')):
        b.pad(ref, x, y, net)
    if walled:                        # (a plated hole in a ring of others: open, and no edge has to do with it)
        b.pad('W1', 5, 2.4, 'WALLED', sx=0.6, sy=0.6, tht=True)
        b.pad('W2', 9, 2.4, 'WALLED')
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                if i or j:
                    b.pad(f'R{i}{j}', 5 + 0.95 * i, 2.4 + 0.95 * j, 'RING', sx=0.85, sy=0.85, tht=True)
    rings = [OUTLINE]
    if milled:
        b.pad('M1', 4.019, 3.041, 'MILLED', sx=1.0, sy=1.0, tht=True)
        b.pad('M2', 4.0, 7.2, 'MILLED')
        b.pad('X1', 5.1, 3.4, 'RING', sx=0.6, sy=3.0)            # (a neighbour: the way in is on the slot's narrow side)
        rings.append([(3.72, 3.5), (4.08, 3.74), (4.32, 2.58), (3.96, 2.34)])
    text = b.text()
    if milled:
        land = [(0.5 * math.cos(math.radians(a)), 0.5 * math.sin(math.radians(a)) + (0.4 if a < 180 else -0.4)) for a in range(0, 360, 12)]
        at = text.index('(pad ', text.index('"M1"'))
        text = (text[:at].replace('(size 1.0 1.0) (drill 0.8)', '(size 1.0 1.0) (drill 0.6)') + '(fp_poly (pts ' + ' '.join(f'(xy {x:.4f} {y:.4f})' for x, y in land) + ') (stroke (width 0) (type solid)) '
                '(fill yes) (layer "F.Cu") (uuid "land-of-m1"))\n    ' + text[at:])
    a = text.index('  (gr_rect ')
    lines = ''.join(f'  (gr_line (start {p[0]} {p[1]}) (end {q[0]} {q[1]}) (layer "Edge.Cuts") (stroke (width 0.05) (type solid)) '
                    f'(uuid "edge-{n}-{k}"))\n' for n, r in enumerate(rings) for k, (p, q) in enumerate(zip(r, r[1:] + r[:1])))
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:a] + lines + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': RULES}}, 'net_settings': {'classes': [
            # (a class without these two is none to KiCad 10.0.0)
            {'name': 'Default', 'clearance': 0.15, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'priority': 2147483647, 'tuning_profile': ''}]}}, f)
    if dru:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n' + dru)
    return path


def route(path, out, *nets, more=()):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), path, out, '--nets', *nets,
                        '--track-width', '0.2', *more], capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=600)
    pcb = parse_kicad_pcb(out)
    rings, off = board_edge_geometry(pcb.board_info)[0], {}
    for s in pcb.segments:
        d = _segment_to_rings_distance(s.start_x, s.start_y, s.end_x, s.end_y, rings) - s.width / 2.0
        n = pcb.nets[s.net_id].name
        off[n] = min(off.get(n, 99.0), d)
    with open(out[:-3] + 'pro', encoding='utf-8') as f:
        pro = json.load(f)
    return off, pro['board']['design_settings']['rules']['min_copper_edge_clearance'], rules_beside(out), r.stdout


def text_of(path):
    """A board's rules file, '' for none"""
    if not os.path.isfile(path[:-3] + 'dru'):
        return ''
    with open(path[:-3] + 'dru', encoding='utf-8') as f:
        return f.read()


def by_kicad(path):
    """[(what KiCad finds, the net's track in it)] of too near to the edge, None where there is no KiCad to ask"""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    with tempfile.TemporaryDirectory() as d:
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '-o', os.path.join(d, 'r.json'), path], capture_output=True)
        with open(os.path.join(d, 'r.json'), encoding='utf-8') as f:
            return [v['description'] for v in json.load(f)['violations'] if v['type'] == 'copper_edge_clearance']


def firmed(path):
    """How near to the slot the pass that firms a joint (close_soft_joints) leaves a track that ends at the rim of the shell pad"""
    from kicad_parser import Segment
    from pcb_modification import close_soft_joints
    from routing_config import GridRouteConfig
    pcb = parse_kicad_pcb(path)
    net, rings = next(i for i, n in pcb.nets.items() if n.name == 'MILLED'), board_edge_geometry(pcb.board_info)[0]
    pcb.segments.append(Segment(3.4, 3.325, 3.525, 3.2, 0.0889, 'F.Cu', net))
    close_soft_joints([], pcb, {net}, GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=0.1, track_width=0.1,
                                                      grid_step=0.05, board_edge_clearance=0.5))
    return min(_segment_to_rings_distance(s.start_x, s.start_y, s.end_x, s.end_y, rings) - s.width / 2.0 for s in pcb.segments if s.net_id == net)


def looked(path, out, net):
    """[how many open nets a lap of a route step asks whether the edge walls them in], one a lap"""
    import contextlib
    import io
    import runpy
    from unittest.mock import patch
    n, ask, argv = [], edge_descent.walled_in, sys.argv
    sys.argv = [os.path.join(ROOT, 'py_router', 'route.py'), path, out, '--nets', net, '--track-width', '0.2']
    try:
        with patch.object(edge_descent, 'walled_in', lambda pcb, cfg, nets, near: n.append(len(nets)) or ask(pcb, cfg, nets, near)), \
                contextlib.redirect_stdout(io.StringIO()), contextlib.suppress(SystemExit):
            runpy.run_path(sys.argv[0], run_name='__main__')
    finally:
        sys.argv = argv
    return n


def main():
    with tempfile.TemporaryDirectory() as d:
        print('1. by default')
        given, first = board(d, 'a'), os.path.join(d, 'first.kicad_pcb')
        off, asks, mine, said = route(given, first, 'ACROSS', 'LEFT')
        mm = mine.get('ACROSS', 0)
        ok(0.35 < off.get('ACROSS', 0) < 0.45, f"the net across is joined, {off.get('ACROSS')} mm from the edge in the middle of its bridge")
        ok(off.get('LEFT', 0) >= 0.5 - 1e-6 and asks == 0.5, f"the other keeps its 0.5 ({off.get('LEFT')}), and so does the project: {asks}")
        ok(list(mine) == ['ACROSS'] and 0.35 < mm <= off['ACROSS'] + 1e-6, f'a rule for that net alone, at what it keeps: {mine}')
        ok("(A.Type == 'Track' || A.Type == 'Via')" in text_of(first), 'and for its tracks and vias, not its pours or pads')
        rows = [r for r in json.loads(re.findall(r'^JSON_SUMMARY: (.*)$', said, re.M)[-1])['design_rules']['narrowed'] if r['kind'] == 'board_edge']
        ok([(r['net_name'], r['requested'], r['rule']) for r in rows] == [('ACROSS', 0.5, RULE + 'ACROSS')] and re.search(r'at \(1[1-5]\.\d+, [56]\.\d+\), F.Cu', rows[0]['site']),
           f"the summary has the net, the distance, the place and the rule: {rows[0]['site'] if rows else rows}")
        line = [l for l in said.splitlines() if 'Edge rule: ' in l]
        ok(len(line) == 1 and all(w in line[0] for w in ('ACROSS', '0.5 mm it asks', f'{mm:g} mm from it at (', RULE, 'first.kicad_dru')), f'and one line: {line}')
        graded = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), first, '--quiet'], capture_output=True)
        ok(graded.returncode == 0, 'check_drc finds nothing by the project and the rules it ships with')
        kicad = by_kicad(first)
        ok(not kicad, f'nor does KiCad: {kicad}' if kicad is not None else 'KiCad is not here to ask')
        from closing_grade import finer_words, lowered
        ok(f'ACROSS to edge {mm:g} where 0.5' in finer_words(lowered(given, first)), f'the closing line names it: {finer_words(lowered(given, first))}')

        print('2. the steps after it')
        off, asks, again, said = route(first, os.path.join(d, 'second.kicad_pcb'), 'RIGHT')
        ok(off.get('RIGHT', 0) >= 0.5 - 1e-6 and '--board-edge-clearance not given; using 0.5mm' in said, f"another net keeps 0.5: {off.get('RIGHT')}")
        ok(again == mine and text_of(os.path.join(d, 'second.kicad_pcb')).count('(rule ') == 1 and 'Edge rule: ' not in said, 'the rule stays as it is, once')
        later = board(d, 'later', dru=text_of(first).replace('(version 1)', ''))
        off, asks, again, said = route(later, os.path.join(d, 'later1.kicad_pcb'), 'ACROSS')
        ok(mm - 1e-3 <= off.get('ACROSS', 0) < 0.5 and 'oo narrow a board' not in said and list(again) == ['ACROSS'], f"a step on a board with the rule lays the net by it: {off.get('ACROSS')}")
        own = '(rule mine (condition "A.NetName == \'LEFT\'") (constraint clearance (min 0.2mm)))'
        kept = board(d, 'kept', dru=own + text_of(first).replace('(version 1)', ''))
        off, asks, again, said = route(kept, os.path.join(d, 'kept1.kicad_pcb'), 'LEFT')
        ok(not again and own in text_of(os.path.join(d, 'kept1.kicad_pcb')) and 'its rule is taken out' in said, f'taken out where the net has nothing so near, the own rules left: {again}')

        names = {'LNA_IN{slash}RF': 0.3, 'Net-(U1-~{RST})': 0.25, 'a|b & (c)': 0.2, '+3V3': 0.427}      # (spelled as the file stores them, KiCad reads them so)
        src, dst = os.path.join(d, 'src.kicad_pcb'), os.path.join(d, 'dst.kicad_pcb')
        for n, v in names.items():
            edge_descent._put(src, n, v)
        ok(rules_beside(src) == names and [n for n, _v in edge_descent.carry_rules(src, dst)] == sorted(names) and rules_beside(dst) == names, 'any name, and a file taken over whole')
        for n in names:
            edge_descent._put(dst, n, None)
        ok(not os.path.exists(dst[:-3] + 'dru') and not any(map(edge_descent.nameable, ('say "x"', "it's", 'RESET*', 'a\\b', ''))), 'the file goes with its last rule; names no rule can bind alone')

        print('3. open for another reason')
        off, asks, mine, said = route(board(d, 'w', walled=True), os.path.join(d, 'w1.kicad_pcb'), 'WALLED')
        ok('WALLED' not in off and asks == 0.5 and not mine and 'oo narrow a board' not in said,
           'a net that pads wall in is not asked at the edge')
        looks = looked(os.path.join(d, 'w.kicad_pcb'), os.path.join(d, 'w2.kicad_pcb'), 'WALLED')
        ok(looks[0] == 1 and len(looks) > 1 and not any(looks[1:]), f'and it is looked at in the first of {len(looks)} laps alone: {looks}')
        import fab_tiers
        left = fab_tiers.not_the_edge() == {'WALLED'}
        fab_tiers.set_escalation_policy('fab')
        ok(left and not fab_tiers.not_the_edge(), 'the next run in the same process, of whatever kind, begins without it')

        print('4. a pad with a slot through it')
        off, asks, mine, said = route(board(d, 'm', milled=True), os.path.join(d, 'm1.kicad_pcb'), 'MILLED', more=('--clearance', '0.1'))
        ok(list(mine) == ['MILLED'] and off.get('MILLED', 0) >= 0.2 - 1e-6, f"the net is joined, its track {off.get('MILLED')} mm from the slot")
        near = firmed(os.path.join(d, 'm.kicad_pcb'))
        ok(near >= 0.2, f'an end that only touches the pad is led no nearer to the slot than it stands: {near:.3f}')

        print('5. a second net beside such a rule')
        two = board(d, 't', dru=text_of(first).replace('(version 1)', '').replace('ACROSS', 'LEFT').replace(f'{mm:g}mm', '0.3mm'))
        off, asks, mine, said = route(two, os.path.join(d, 't1.kicad_pcb'), 'ACROSS')
        ok(0.35 < off.get('ACROSS', 0) < 0.45 and list(mine) == ['ACROSS'], f"it is joined by its own: {off.get('ACROSS')}, {mine}")

        own = ('(rule mine (condition "A.NetName == \'LEFT\'") (constraint edge_clearance (min 0.3mm)))\n'
               '(rule pads (condition "A.memberOfFootprint(\'A1\')") (constraint edge_clearance (min 0.1mm)))')
        other = os.path.join(d, 'o1.kicad_pcb')
        off, asks, mine, said = route(board(d, 'o', dru=own), other, 'ACROSS')
        ok(0.35 < off.get('ACROSS', 0) < 0.45 and list(mine) == ['ACROSS'] and own in text_of(other), f"and beside rules of the board's own for others: {mine}")

        print('6. where the board keeps its distance')
        for what, more, dru in (('--escalation board', ('--escalation', 'board'), None), ('--escalation off', ('--escalation', 'off'), None),
                                ('--no-fix-drc-settings', ('--no-fix-drc-settings',), None),
                                ('an edge rule of its own', (), '(rule e (constraint edge_clearance (min 0.5mm)))'),
                                ('one for this net', (), '(rule e (condition "A.NetName == \'ACROSS\'") (constraint edge_clearance (min 0.5mm)))')):
            out = os.path.join(d, re.sub('[^a-z]', '', what) + '.kicad_pcb')
            off, asks, mine, said = route(board(d, 'k', dru=dru), out, 'ACROSS', more=more)
            ok('ACROSS' not in off or off['ACROSS'] >= 0.5 - 1e-6, f'{what}: no copper nearer ({off})')
            ok(asks == 0.5 and not mine and text_of(out).count('(rule ') == (dru is not None), f'{what}: the rules as they came')
    print(f"\nFAILED: {len(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
