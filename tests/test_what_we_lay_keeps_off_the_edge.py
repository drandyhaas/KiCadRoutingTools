#!/usr/bin/env python3
"""The project keeps its own copper-to-edge distance, and a rule of its own holds what we lay to the fab's 0.2 mm (fix_kicad_drc_settings.write_edge_rule).

  python3 tests/test_what_we_lay_keeps_off_the_edge.py          (KiCad grades and fills; exit 77 without one, after the parts that need none)

A board that declares 0.1 mm to its edge, or 0, does so for the pads its designer put there. The writeback raised that to 0.2 for our copper's sake (#441), and
KiCad named the board's own pads (#2319). Now the project stays as it is.

1. THREE STATES of the project: it asks less than 0.2 mm (0 included), or says nothing: it stays so, and the rule stands beside the board. It asks 0.2 or more: no
   rule, the value only ever lowered to what a run laid nearer. KiCad's own save writes its 0.5 into a silent project: silent all the same while the rule is there.
2. ONE RULE, once however often a step runs, before the board's own rules; taken out again with the line over it where the project asks enough by then, and the
   file with it where nothing else is in it.
3. EVERY WRITER: the step's writeback, and the sync inside a run, by which the pours are filled and audited (#1449).
4. OUR READERS take it for the board's distance to what they lay, as they took the 0.2 in the project; none lists it among the board's rules, nor does it lower a
   --board-edge-clearance that asks for more. check_drc names the track KiCad names.
5. KICAD, on a board with pads, tracks, an arc, a via and a pour 0.1 mm from its edge. Declared 0: it names our track, arc and via (that is #441), not one of the pads,
   and fills 0.2 mm off. Silent: the same of ours, and the pads by its own 0.5, as on the board that came. Declared 0.3: everything by that. A rule of the board's own wins.
   A track 0.1 mm from a drawing on the Margin layer, where nobody mills, is graded by the project's own number: not named on the board that declares 0."""
import contextlib
import io
import json
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import fix_kicad_drc_settings as F  # noqa: E402
from synth import RoutingBoard  # noqa: E402

BAD, N = [], [0]
KEY = 'min_copper_edge_clearance'
OWN = '(version 1)\n\n(rule "nearer for X"\n\t(condition "A.NetName == \'X\'")\n\t(constraint edge_clearance (min 0.05mm)))\n'


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {str(detail)[:600]}' if detail != '' and not ok else ''))


def board(folder, name, asks, own=''):
    """40 x 30 mm: pads of 0.8 mm 0.1 mm from the left edge, two tracks 0.1 mm from the lower one, a via from the right one, a pour over the whole front, a round track in a corner,
    and a track 0.1 mm from a line on the Margin layer"""
    b = RoutingBoard(40, 30)
    for ref, x, y, net in (('J1', 0.5, 14, 'A'), ('J2', 0.5, 20, 'B')):
        b.pad(ref, x, y, net)
    b.pad('G1', 20, 15, 'GND', 1.6, 1.6, tht=True)
    b.seg(5, 29.775, 15, 29.775, 'T1', w=0.25)
    b.seg(20, 29.775, 30, 29.775, 'X', w=0.25)
    b.via(39.65, 10, 'V1', size=0.5, drill=0.3)
    b.net('R1')
    b.seg(5, 25.25, 15, 25.25, 'M1', w=0.25)
    more = ('  (gr_line (start 4 25) (end 16 25) (stroke (width 0.05) (type solid)) (layer "Margin") (uuid "aaaaaaaa-0000-4000-8000-000000000002"))\n'
            f'  (arc (start 39.775 20) (mid 39.7 20.5) (end 39.4 21) (width 0.25) (layer "B.Cu") (net {b.net("R1")}) (uuid "synth-arc"))\n'
            f'  (zone (net {b.net("GND")}) (net_name "GND") (layer "F.Cu") (uuid "aaaaaaaa-0000-4000-8000-000000000001") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1)\n'
            '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 0 0) (xy 40 0) (xy 40 30) (xy 0 30))))\n')
    path, text = os.path.join(folder, name + '.kicad_pcb'), b.text()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:text.rstrip().rindex(')')] + more + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, **({} if asks is None else {KEY: asks})}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}, 'meta': {'filename': name + '.kicad_pro', 'version': 1}}, f)
    if own:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(own)
    return path


def project(path):
    with open(path[:-3] + 'pro', encoding='utf-8') as f:
        return json.load(f)['board']['design_settings']['rules'].get(KEY)


def rules(path):
    try:
        with open(path[:-3] + 'dru', encoding='utf-8') as f:
            return f.read()
    except OSError:
        return None


def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()) as said:
        out = f(*a, **k)
    return out, said.getvalue()


def files(td):
    fab = F.fab_edge_floor(None)
    check('0. a fab mills at 0.2 mm', fab == 0.2, fab)
    for asks, laid, then, rule in ((0.0, 0.2, 0.0, 0.2), (0.05, 0.2, 0.05, 0.2), (0.0, None, 0.0, 0.2), (None, 0.2, None, 0.2), (None, 0.5, None, 0.2),
                                   (0.2, 0.2, 0.2, None), (0.3, 0.5, 0.3, None), (0.5, 0.3, 0.3, None), (0.5, None, 0.5, None)):
        for what, write in (('a step', lambda p: F.fix_project_for_output(p, p, clearance=0.1, edge_clearance=laid)),                    # noqa: B023
                            ('the sync inside a run', lambda p: F.apply_routed_floors(p, clearance=0.1, edge_clearance=laid))):         # noqa: B023
            if laid is None and what != 'a step':
                continue                    # (no edge distance given: the sync leaves the edge alone)
            path = board(td, 'w', asks)
            if os.path.exists(path[:-3] + 'dru'):
                os.remove(path[:-3] + 'dru')
            for _again in range(3):
                quiet(write, path)
            check(f"1. {what}, laid at {laid}: a project that asks {asks} asks {then}, {'with' if rule else 'without'} the rule",
                  (project(path), F.edge_rule_beside(path)) == (then, rule) and (rules(path) or '').count(F.EDGE_RULE) == bool(rule), (project(path), rules(path)))
    path = board(td, 'own', 0.0, OWN)
    _out, said = quiet(F.fix_project_for_output, path, path, clearance=0.1, edge_clearance=0.2)
    text = rules(path)
    check('2. before the rules of the board, which stay as they were', text.index(F.EDGE_RULE) < text.index('nearer for X') and OWN.split('\n\n', 1)[1].strip() in text and 'keeps its 0 mm' in said, (text, said[-300:]))
    quiet(F.fix_project_for_output, path, path, clearance=0.1, edge_clearance=0.2)
    check('2. ...the file the same after the next step', rules(path) == text, rules(path))
    F.write_edge_rule(path, 0.3, verbose=False)
    check('2. ...and the board\'s own file again once the project asks for enough', rules(path) == OWN, rules(path))
    path = board(td, 'gone', None)
    F.write_edge_rule(path, None, verbose=False)
    there = F.edge_rule_beside(path)
    F.write_edge_rule(path, 0.5, verbose=False)
    after = F.edge_rule_beside(path)
    F.write_edge_rule(path, 0.4, verbose=False)
    check("1. KiCad's own 0.5, saved into a silent project, takes nothing out; what a designer writes does, and the empty file goes", (there, after, rules(path)) == (0.2, 0.2, None), (there, after, rules(path)))


def readers(td):
    from design_rules import DesignRules, EdgeFloors, parse_dru
    from kicad_parser import parse_kicad_pcb
    from list_nets import board_constraint, board_floor
    from plane_fill_model import zone_edge_gap
    for asks in (0.0, None):
        path = board(td, 'r', asks)
        if os.path.exists(path[:-3] + 'dru'):
            os.remove(path[:-3] + 'dru')
        before = zone_edge_gap(quiet(parse_kicad_pcb, path)[0], 1, 'F.Cu')
        F.write_edge_rule(path, asks, verbose=False)
        pcb = quiet(parse_kicad_pcb, path)[0]
        dr = DesignRules.from_project(pcb, path)
        check(f'4. declared {asks}: 0.2 for what a step lays and for the fill of a pour, {before} before',
              (board_constraint(path, KEY), board_floor(path, 'board_edge_clearance', fallback=0.5)[0], F.effective_board_edge_clearance(path, 0.0), zone_edge_gap(pcb, 1, 'F.Cu')) == (0.2,) * 4
              and before == (0.5 if asks is None else 0.0), (board_constraint(path, KEY), zone_edge_gap(pcb, 1, 'F.Cu'), before))
        check(f'4. declared {asks}: no rule of the board, and more asked for on the command line holds', not parse_dru(rules(path))[0] and not dr.rules
              and EdgeFloors.for_config(dr, pcb, None, 0.5) is None and F.effective_board_edge_clearance(path, 0.5) == 0.5, dr.rules)
    path = board(td, 'raised', 0.0)
    F.write_edge_rule(path, 0.0, verbose=False)
    asked = []
    for mm in (0.3, 0.5):                   # (a designer's, and KiCad's own at a save)
        with open(path[:-3] + 'pro', encoding='utf-8') as f:
            doc = json.load(f)
        doc['board']['design_settings']['rules'][KEY] = mm
        with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump(doc, f)
        asked.append((board_constraint(path, KEY), F.read_project_edge_clearance(path)))
    check('4. a distance raised in the project since holds for the next step, the rule still there', asked == [(0.3, 0.3), (0.2, 0.2)], asked)
    from check_drc import run_drc
    path = board(td, 'c', 0.0)
    F.write_edge_rule(path, 0.0, verbose=False)
    found = quiet(run_drc, path, 0.1, quiet=True)[0]
    items = {(i['type'], i['net1']) for i in found} if isinstance(found, list) else found
    check('4. check_drc names our tracks, the round one too, and the via there',
          {('segment-board-edge', 'T1'), ('segment-board-edge', 'X'), ('segment-board-edge', 'R1'), ('via-board-edge', 'V1')} <= set(items), items)


def said_by_kicad(cli, path):
    """({what KiCad names at the edge}, how far the pour's fill stands off the lower edge)"""
    from kicad_oracle import refilled_drc
    report = path[:-9] + 'json'
    refilled_drc(cli, path, report, 300, save=True, project_from=path)
    with open(report, encoding='utf-8') as f:
        rows = [i['description'] for v in json.load(f)['violations'] if v['type'] == 'copper_edge_clearance' for i in v['items'] if not re.search(r'on (Edge\.Cuts|Margin)', i['description'])]
    with open(path, encoding='utf-8') as f:
        fill = re.search(r'\(filled_polygon.*', f.read(), re.S)[0]
    ys = [float(y) for y in re.findall(r'\(xy [-\d.]+ ([-\d.]+)\)', fill)]
    word = lambda d: 'pad' if ' of J' in d else 'via' if d.startswith('Via') else 'pour' if d.startswith('Zone') else 'track ' + re.search(r'\[(\w+)\]', d)[1]      # noqa: E731
    return {word(d) for d in rows}, round(30 - max(ys), 2)


def by_kicad(td):
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli()
    if cli is None:
        return False
    # (R1's is the round one, M1's the one beside a drawing on Margin: named by KiCad only where the project itself asks for more there, or says nothing)
    ours, margin = {'track T1', 'track X', 'track R1', 'via'}, {'track M1'}
    for name, asks, own, want, off in (('zero', 0.0, '', ours, 0.2), ('silent', None, '', ours | margin | {'pad'}, 0.2), ('enough', 0.3, '', ours | margin | {'pad'}, 0.3),
                                       ('its own rule', 0.0, OWN, ours - {'track X'}, 0.2)):
        path = board(td, name.replace(' ', '_'), asks, own)
        came = said_by_kicad(cli, path)
        quiet(F.fix_project_for_output, path, path, clearance=0.1, edge_clearance=0.2 if asks is None or asks < 0.2 else asks)
        got = said_by_kicad(cli, path)
        check(f"5. {name}: KiCad names {', '.join(sorted(want))}, and fills {off} mm off", got == (want, off), (got, 'as it came', came))
        check(f'5. {name}: the pads as on the board that came', ('pad' in got[0]) == ('pad' in came[0]), (got, came))
    return True


def main():
    with tempfile.TemporaryDirectory(prefix='edge_') as td:
        files(td)
        readers(td)
        kicad = by_kicad(td)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    if not BAD and not kicad:
        print('SKIP: no KiCad to grade and fill the board')
        return 77
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
