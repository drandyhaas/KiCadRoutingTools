#!/usr/bin/env python3
"""The last word on a routed board is KiCad's, by the rules the board CAME with (py_router/closing_grade.py, #2244).

A route writes the project of the board it ships down to what it laid, and every
check of that board then reads the lowered rules: "0 DRC" on boards where KiCad
found 12, 80 and 40 errors under the project they came with. On one tracked board
under made-up projects:

  1. the grade names every rule the shipped project holds lower, from what and to
     what, and what the copper comes to without that; it is said in two lines, what
     the route was held to and why before the count
  2. what KiCad finds between two things of the given board that stand as they
     came is the board's own: said, not counted as the route's -- also where the
     board has more of them than KiCad counts of a kind
  3. which KiCad it is, is read from its report, and no process asks it for that

Needs no KiCad: without one our own check answers, and the line says so.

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
    one = dict(g, errors={'clearance': 199, 'hole_clearance': 2}, or_more=['clearance'], worst={'clearance': [0.2, 0.09]}, lowered=[])
    check('with nothing relaxed one line, how far off with it, a count KiCad stopped at said as one', len(said(one)) == 1 and
          "finds 201 errors or more of the route's making: clearance 199 or more (at the worst 0.09 of 0.2 mm), hole clearance 2" in said(one)[0], said(one))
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
    from closing_grade import _UUID, _moved, closing_grade, said
    g = closing_grade(inp := stage(d, 'pads', project(clearance=0.4)), inp)
    check('an error between two pads of the board as it was given is said, not counted as the route\'s',
          not g['errors'] and (g['came_with'] > 0 and f"(and {g['came_with']} the board came with)" in said(g)[0] or not g['by'].startswith('KiCad')), g)
    # (more of them than KiCad counts: it reports 499 and no more, and not the same ones each time)
    crowd, routed = (stage(d, n, project(clearance=6.0)) for n in ('crowd', 'crowd_routed'))
    g = closing_grade(routed, crowd)
    check('...nor where KiCad stops counting, which the line says', not g['errors'] and (
        g['or_more'] == ['clearance'] and 'it stopped counting clearance at those the board came with' in said(g)[0] or not g['by'].startswith('KiCad')), g)
    from kicad_parser import footprint_at_match, iter_footprint_blocks
    with open(routed, encoding='utf-8') as f:
        text = f.read()
    a, b, part, _ref, _name = next(iter_footprint_blocks(text))
    at = footprint_at_match(part)
    with open(routed, 'w', encoding='utf-8') as f:
        f.write(text[:a] + part[:at.start()] + f'(at {float(at.group(1)) + 0.5:g} {at.group(2)})' + part[at.end():] + text[b:])
    check('...a part the run has moved told from those that stand as they came', _moved(crowd, routed) == set(_UUID.findall(part)))


def by_name(d):
    print('3. which KiCad it is')
    import subprocess
    import kicad_oracle
    from closing_grade import closing_grade
    inp = stage(d, 'named', project())
    was = kicad_oracle.find_kicad_cli, kicad_oracle.run_child, kicad_oracle.subprocess.run

    def check_of(version):
        def child(argv, **_k):
            with open(argv[argv.index('-o') + 1], 'w') as f:
                json.dump({'violations': [], 'unconnected_items': [], **version}, f)
            return subprocess.CompletedProcess(argv, 0, '', '')
        return child
    try:
        kicad_oracle.find_kicad_cli = lambda warn=True: 'A-CLI'
        kicad_oracle.subprocess.run = lambda argv, **_k: asked.append(argv) or subprocess.CompletedProcess(argv, 0, '9.8.7\n', '')
        for version, want in (({'kicad_version': '12.3.4'}, 'KiCad 12.3.4'), ({}, 'KiCad 9.8.7')):
            asked = []
            kicad_oracle._CLI_VERSION_CACHE.pop('A-CLI', None)
            kicad_oracle.run_child = check_of(version)
            g = closing_grade(inp, inp)
            check(f'{want}: ' + ('its report says so' if version else 'a report that does not, and it is asked'),
                  g['by'] == want and len(asked) == (not version), (g['by'], asked))
    finally:
        kicad_oracle.find_kicad_cli, kicad_oracle.run_child, kicad_oracle.subprocess.run = was
        kicad_oracle._CLI_VERSION_CACHE.pop('A-CLI', None)


def main():
    with tempfile.TemporaryDirectory(prefix='closing_') as d:
        relaxed(d)
        of_its_own(d)
        by_name(d)
    print(f"\n{len(FAILS)} FAILED: {'; '.join(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
