#!/usr/bin/env python3
"""The last word on a routed board goes by the rules the board CAME with (py_router/closing_grade.py, #2244).

A route writes the project of the board it ships down to what it laid, and every
check of that board then reads the lowered rules: "0 DRC" on boards where KiCad
found 12, 80 and 40 errors under the project they came with. On one tracked board
under made-up projects, by our own check, which says what KiCad's says (board_check.py):

  1. the grade names every rule the shipped project holds lower, from what and to
     what, and what the copper comes to without that; it is said in two lines, what
     the route was held to and why before the count
  2. what is wrong between two things of the given board that stand as they
     came is the board's own: said, not counted as the route's, however many
     there are (KiCad stops counting at 499); what KiCad would not say has a
     line of its own
  3. no KiCad is asked


    python3 tests/test_closing_grade.py
"""
import json
import os
import re
import shutil
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS]

from run_utils import check as run_check, evidence             # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'lvds_converter_dualclk.kicad_pcb')
FAILS = []


def check(name, ok, detail=''):
    print(('  PASS ' if ok else '  FAIL ') + name + (f'  {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def project(clearance=0.15, via=0.5, drill=0.3, more=(), **rules):
    """A project that states every rule KiCad grades copper by."""
    r = {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_hole_clearance': 0.2, 'min_hole_to_hole': 0.25,
         'min_copper_edge_clearance': 0.2, 'min_via_diameter': 0.4, 'min_through_hole_diameter': 0.2,
         'min_via_annular_width': 0.075, **rules}
    c = {'name': 'Default', 'track_width': 0.15, 'clearance': clearance, 'via_diameter': via, 'via_drill': drill,
         'diff_pair_width': 0.15, 'diff_pair_gap': 0.2, 'priority': 2147483647}
    return {'board': {'design_settings': {'rules': {k: v for k, v in r.items() if v is not None}, 'rule_severities': dict(more)}},
            'meta': {'filename': 'x.kicad_pro', 'version': 3},
            'net_settings': {'classes': [c], 'meta': {'version': 4}, 'netclass_patterns': []}}


def stage(d, name, proj, dru=None):
    pcb = os.path.join(d, name + '.kicad_pcb')
    shutil.copy(evidence(BOARD, 'board'), pcb)
    with open(pcb[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=1)
    if dru:
        with open(pcb[:-9] + 'kicad_dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    return pcb


def route(inp, out, *more):
    r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), inp, out, '--nets', '*', *more], accept=True)
    return r.stdout + r.stderr


def relaxed(d):
    print('1. a board whose rules were relaxed')
    from closing_grade import closing_grade, finer_words, said
    inp = stage(d, 'came', project(min_clearance=0.16, min_hole_clearance=0.254))
    out = os.path.join(d, 'relaxed.kicad_pcb')
    route(inp, out, '--clearance-ceiling', '0.127')
    g = closing_grade(evidence(out, 'routed board'), inp)
    rows = {(r['rule'], r['net_class']): (r['from'], r['to']) for r in g['lowered']}
    check('it names every rule written down, from what and to what', rows.get(('clearance', 'Default')) == (0.15, 0.127)
          and rows.get(('least clearance', None)) == (0.16, 0.127) and rows.get(('copper to hole', None), (0, 0))[0] == 0.254, rows)
    check('and what the copper comes to by the rules the board came with', sum(g['errors'].values()) > 0, g['errors'])
    lines = said(g, 'routed so, for this reason')
    check('two lines: what the route was held to and why, then the count by kind and whose word it is', len(lines) == 2
          and lines[0].startswith('routed so, for this reason: clearance 0.127 mm where they ask 0.15 to 0.16, ') and 'copper to hole ' in lines[0] and g['by'] in lines[1]
          and f"counts {sum(g['errors'].values())} error" in lines[1] and '(at the worst' not in lines[1], lines)
    one = dict(g, errors={'clearance': 199, 'hole_clearance': 2}, worst={'clearance': [0.2, 0.09]}, lowered=[])
    check('with nothing relaxed one line, how far off with it', len(said(one)) == 1 and
          "finds 201 errors of the route's making: clearance 199 (at the worst 0.09 of 0.2 mm), hole clearance 2" in said(one)[0], said(one))
    check('the classes together, and Board Setup with them', finer_words(
        [{'rule': r, 'net_class': n, 'from': x, 'to': y} for r, n, x, y in (('clearance', 'A', 0.2, 0.1), ('clearance', 'B', 0.7, 0.1), ('least hole', None, 0.3, 0.2))])
        == 'clearance 0.1 mm where they ask 0.2 to 0.7, hole 0.2 where 0.3')
    # (the finest via and hole are read off the board, not off its project, whose floors are only ever lowered: the vias may have been drawn larger since)
    from closing_grade import allows_words, lowered
    from kicad_parser import parse_kicad_pcb
    with open(out, encoding='utf-8') as f:
        text = f.read()
    with open(out, 'w', encoding='utf-8') as f:
        f.write(re.sub(r'\(size 0\.[23]\d*\)(\s*)\(drill 0\.1\d*\)', r'(size 0.45)\1(drill 0.25)', text))
    pcb = parse_kicad_pcb(out)
    size, hole = min(v.size for v in pcb.vias), min([v.drill for v in pcb.vias] + [p.drill for f in pcb.footprints.values() for p in f.pads if p.drill])
    with open(out[:-3] + 'pro', encoding='utf-8') as f:
        proj = json.load(f)
    proj['board']['design_settings']['rules'].update(min_via_diameter=0.25, min_through_hole_diameter=0.15, min_via_annular_width=0.05)
    with open(out[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(proj, f)
    asked = stage(d, 'asks_more', project(min_via_diameter=size + 0.1, min_through_hole_diameter=hole + 0.05, min_via_annular_width=0.075))
    rows = lowered(asked, out)
    mine = [r for r in rows if r['rule'] in ('least via', 'least hole', 'least ring')]
    check('the least via and hole there are stand beside what the project allows', [(r['rule'], r['to'], r.get('laid') and r['laid'] > r['to']) for r in mine]
          == [('least via', 0.25, True), ('least hole', 0.15, True), ('least ring', 0.05, True)] and mine[0]['laid'] == round(size, 6) and mine[1]['laid'] == round(hole, 6), mine)
    check('the closing line names those, and beside them that the project allows less', f'via {size:g} mm where they ask {size + 0.1:g}, hole {hole:g} where {hole + 0.05:g}' == finer_words(mine)
          and said(dict(g, lowered=mine))[0].endswith(' (its project still allows less: via 0.25, hole 0.15, ring 0.05)') and allows_words(mine) == 'via 0.25, hole 0.15, ring 0.05',
          said(dict(g, lowered=mine)))
    mine = [r for r in lowered(inp, out) if r['rule'] in ('least via', 'least hole')]
    check('...and says nothing of a via and a hole as large as asked for', not finer_words(mine) and len(said(dict(g, lowered=mine))) == 1 and size >= 0.4 and hole >= 0.2, mine)
    check('no check at all is said as that', 'not known' in said({'by': None, 'errors': {}, 'worst': {}, 'lowered': []})[0])


def of_its_own(d):
    print('2. what the board came with')
    from closing_grade import closing_grade, said
    for clearance, least in ((0.4, 1), (6.0, 500)):
        inp, routed = (stage(d, n, project(clearance=clearance)) for n in ('pads', 'pads_routed'))
        g = closing_grade(routed, inp)
        check(f"errors between two pads of the board as it was given are said, not counted as the route's ({g.get('came_with')} of them)",
              not g['errors'] and g['came_with'] >= least and f"(and {g['came_with']} the board came with)" in said(g)[0], g)
    # (a track of another net laid right through a pad, on a board that asks for no clearance: KiCad names no short there)
    inp, out = stage(d, 'asks_none', project(clearance=0, min_clearance=0)), os.path.join(d, 'asks_none_routed.kicad_pcb')
    from kicad_parser import parse_kicad_pcb
    a, b = [p for f in parse_kicad_pcb(inp).footprints.values() for p in f.pads if p.net_name and 'F.Cu' in p.layers and not p.drill][:2]
    with open(inp, encoding='utf-8') as f:
        text = f.read().rstrip()
    assert a.net_name != b.net_name and text.endswith(')')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(f'{text[:-1]}(segment (start {a.global_x} {a.global_y}) (end {b.global_x} {b.global_y}) (width 0.15) (layer "F.Cu") (net "{a.net_name}"))\n)\n')
    g = closing_grade(out, inp)
    check('a short that KiCad would not name, where no clearance is asked for, has a line of its own', 'shorting_items' not in g['errors'] and g['unsaid'].get('shorting_items')
          and any(line.startswith('wrong beside that') and 'shorting items' in line for line in said(g)), (g['errors'], g['unsaid'], said(g)))
    # (an opening of the mask over two pads of the board as it came, and a track of a third net in it: whose fault KiCad finds there goes by its own order)
    c = next(n.name for n in parse_kicad_pcb(inp).nets.values() if n.name and n.name not in (a.net_name, b.net_name))
    (x0, x1), (y0, y1) = sorted((a.global_x, b.global_x)), sorted((a.global_y, b.global_y))
    bared = (f'(gr_rect (start {x0 - 1} {y0 - 1}) (end {x1 + 1} {y1 + 1}) (stroke (width 0) (type solid)) (fill yes) (layer "F.Mask") (uuid "00000000-0000-4000-8000-000000000001"))\n',
             f'(segment (start {x0 - 0.9} {y0 - 0.5}) (end {x0 - 0.9} {y0 - 0.2}) (width 0.1) (layer "F.Cu") (net "{c}") (uuid "00000000-0000-4000-8000-000000000002"))\n')
    for path, more in ((inp, bared[0]), (out, ''.join(bared))):
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'{text[:-1]}{more})\n')
    for path, many in ((inp, 0), (out, 1)):
        g = closing_grade(path, inp)
        check(f'{many} opening(s) with a fault of the board and one of the route: ' + ('KiCad may count otherwise, and the line says so' if many else 'nothing said of it'),
              g['shared'] == many and any('KiCad may count other bridges' in line for line in said(g)) == bool(many), (g['shared'], said(g)))


def no_kicad(d):
    print("3. KiCad's check is not asked")
    # (one constraint KiCad does not know, and it enforces none of the file's rules: the clearance of 6 mm is not asked for)
    import kicad_oracle
    from closing_grade import closing_grade, said
    was, asked = kicad_oracle.run_child, []
    kicad_oracle.run_child = lambda *a, **k: asked.append(a)
    try:
        g = closing_grade(inp := stage(d, 'named', project()), inp)
    finally:
        kicad_oracle.run_child = was
    check('and our own check says whose answer it is', g['by'] == 'our own check' and not asked, (g['by'], asked))
    rule = '(rule "%s" (constraint %s (min 6mm)))\n'
    for more, holds in (('', True), (rule % ('b', 'via_hole'), False)):
        g = closing_grade(inp := stage(d, f'rules_{holds}', project(), '(version 1)\n' + rule % ('a', 'clearance') + more), inp)
        check('a rules file is obeyed' if holds else 'one that KiCad does not load binds nothing, and the line says why',
              (g['came_with'] > 100) == holds and bool(g['refused']) != holds and any('enforces no rule of this file' in line for line in said(g)) != holds, (g, said(g)))


def main():
    with tempfile.TemporaryDirectory(prefix='closing_') as d:
        relaxed(d)
        of_its_own(d)
        no_kicad(d)
    print(f"\n{len(FAILS)} FAILED: {'; '.join(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
