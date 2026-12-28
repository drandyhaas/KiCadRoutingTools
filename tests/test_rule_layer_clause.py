#!/usr/bin/env python3
"""What KiCad makes of the (layer ...) clause of a `.kicad_dru` rule, kind by
kind, and that check_drc reads it the same way.

KiCad tests the clause against the layer it asks the rule about. It asks a pair
of holes, a hole's size and the distance to the edge at NO layer and then reads
no clause at all: `(layer outer)`, which fab rule files give their hole_to_hole
rules, binds every pair of holes. check_drc read such a rule as binding none
and said NO DRC VIOLATIONS FOUND where KiCad found five.

One board: tracks of two nets and a pair on F.Cu, three through vias. Every kind
has a rule that its copper breaks, and the whole file is given twice: each rule
with the clause F.Cu, where the tracks are, and with In1.Cu, where only the vias
are. `TABLE` says what comes of the second:

  'layer'   the rule binds on the layers it names: nothing on In1.Cu
  'any'     the clause is not read: the findings of F.Cu
  'span'    it is read, and a through via stands on In1.Cu too
  'F.Cu'    it is read against F.Cu, whatever layers the via has, by the
            releases from the one named on; the ones before do not read it

  1. check_drc finds what the table says, or names the rule as not graded;
  2. with KiCad at hand, KiCad does.

The table is measured on 9.0.9, 10.0.0, 10.0.6 and 10.0.9.

    python3 tests/test_rule_layer_clause.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402
from net_queries import _release_key, length_measure_release  # noqa: E402

FAILS = []
#: kind: (constraint, what the clause In1.Cu leaves, KiCad's finding, check_drc's findings, None where it grades none)
TABLE = {
    'clearance': ('clearance (min 0.45mm)', 'layer', 'clearance', ('segment-segment',)),
    'track_width': ('track_width (min 0.3mm)', 'layer', 'track_width', ('track-width',)),
    'via_diameter': ('via_diameter (min 0.7mm)', ('F.Cu', '10.0.7'), 'via_diameter', ('via-size',)),
    'annular_width': ('annular_width (min 0.2mm)', ('F.Cu', '10.0.0'), 'annular_width', ('via-annular',)),
    'hole_size': ('hole_size (min 0.4mm)', 'any', 'drill_out_of_range', ('via-drill-size',)),
    'hole_to_hole': ('hole_to_hole (min 0.5mm)', 'any', 'hole_to_hole', ('via-drill-hole',)),
    'edge_clearance': ('edge_clearance (min 0.6mm)', 'any', 'copper_edge_clearance', ('segment-board-edge',)),
    'hole_clearance': ('hole_clearance (min 0.55mm)', 'layer', 'hole_clearance', ('track-hole',)),
    'disallow track': ('disallow track', 'layer', 'items_not_allowed', ('items-not-allowed',)),
    'disallow via': ('disallow via', 'span', 'items_not_allowed', ('items-not-allowed',)),
    'diff_pair_gap': ('diff_pair_gap (min 0.35mm)', 'layer', 'diff_pair_gap_out_of_range', None),
    'diff_pair_uncoupled': ('diff_pair_uncoupled (max 2mm)', 'layer', 'diff_pair_uncoupled_length_too_long', None),
    'length': ('length (max 10mm)', 'layer', 'length_out_of_range', None),
    'skew': ('skew (max 0.1mm)', 'layer', 'skew_out_of_range', None),
    'via_count': ('via_count (max 0)', 'layer', 'too_many_vias', None),
    'physical_clearance': ('physical_clearance (min 0.45mm)', 'layer', 'clearance', None),
    'physical_hole_clearance': ('physical_hole_clearance (min 0.55mm)', 'layer', 'hole_clearance', ('physical-hole',)),
    'track_angle': ('track_angle (min 170)', 'layer', 'track_angle', None),
}


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(path):
    n = [0]

    def uid():
        n[0] += 1
        return f'(uuid "00000000-0000-4000-8000-{n[0]:012d}")'

    def seg(x, y, x2, y2, net):
        return (f'  (segment (start {x} {y}) (end {x2} {y2}) (width 0.2) (layer "F.Cu") (net {net}) {uid()})\n')

    def via(x, y, net):
        return f'  (via (at {x} {y}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {net}) {uid()})\n'

    def part(ref, x, y, *pads):
        return (f'  (footprint "made:up" (layer "F.Cu") {uid()} (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -3) '
                f'(layer "F.SilkS") {uid()} (effects (font (size 1 1) (thickness 0.15))))\n' + ''.join(
                    f'    (pad "{i}" smd rect (at 0 {dy}) (size 0.4 0.3) (layers "F.Cu") (net {k} "{NETS[k]}") {uid()})\n'
                    for i, (dy, k) in enumerate(pads, 1)) + '  )\n')
    text = ('(kicad_pcb (version 20241229) (generator "made_up")\n  (general (thickness 1.6))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) '
            '(25 "Edge.Cuts" user))\n  (net 0 "")\n' + ''.join(f'  (net {i} "{s}")\n' for i, s in NETS.items()))
    text += part('A1', 4, 5, (-0.25, 2), (0.25, 3)) + part('A2', 26, 5, (-0.25, 2), (0.25, 3))
    text += part('A3', 4, 12, (0, 1)) + part('A4', 26, 12, (0, 1))
    # a pair 0.3 apart, one side of it out round for 12 mm; a track with another net's 0.4 beside it
    text += seg(4, 4.75, 26, 4.75, 2)
    for a, b in zip(((4, 5.25), (8, 5.25), (9, 6.25), (20, 6.25), (21, 5.25)), ((8, 5.25), (9, 6.25), (20, 6.25), (21, 5.25), (26, 5.25))):
        text += seg(*a, *b, 3)
    text += seg(4, 12, 26, 12, 1) + seg(4, 12.6, 26, 12.6, 6)
    # two vias 0.45 hole to hole; one with another net's track 0.5 from its hole; a track 0.5 from the edge
    text += via(10, 20, 4) + via(10.75, 20, 5) + via(20, 20, 5) + seg(16, 20.75, 24, 20.75, 6)
    text += seg(0.6, 18, 0.6, 24, 6)
    text += ('  (gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts") '
             + uid() + ')\n)\n')
    with open(path + '.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(text)
    zero = ('min_hole_to_hole', 'min_clearance', 'min_hole_clearance', 'min_through_hole_diameter', 'min_via_diameter',
            'min_via_annular_width', 'min_copper_edge_clearance', 'min_track_width')
    with open(path + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'meta': {'version': 3}, 'board': {'design_settings': {
            'rules': {k: 0.0 for k in zero}, 'rule_severities': {t[2]: 'error' for t in TABLE.values()}}},
            'net_settings': {'meta': {'version': 3}, 'classes': [{
                'name': 'Default', 'clearance': 0.05, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3,
                'diff_pair_gap': 0.2, 'diff_pair_width': 0.2}]}}, fh)


NETS = {1: 'T', 2: 'D+', 3: 'D-', 4: 'V', 5: 'W', 6: 'X'}


def rules(path, layer, kinds=tuple(TABLE)):
    with open(path + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n' + ''.join(f'(rule "of {kind}" (layer "{layer}") (constraint {TABLE[kind][0]}))\n'
                                           for kind in kinds))


def left(reads, release):
    """Does the clause In1.Cu leave the rule its findings of F.Cu?"""
    if isinstance(reads, tuple):
        return _release_key(release) < _release_key(reads[1])
    return reads != 'layer'


def graded(path):
    """({kind: rows of its rule}, the kinds named NOT GRADED) of check_drc."""
    out = path + '.graded.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), path + '.kicad_pcb', '--json', out],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=300)
    with open(run_utils.evidence(out, "check_drc's report"), encoding='utf-8') as fh:
        doc = json.load(fh)
    # (of a hole's distances those to a track: the vias stand on In1.Cu too)
    rows = {k: sum(1 for i in doc.get('items') or () if i['type'] in t[3] and f'of {k}' in str(i.get('rule', f'of {k}'))
                   and (i['type'] != 'physical-hole' or i['item'] == 'track')) for k, t in TABLE.items() if t[3]}
    named = {k for k in TABLE if any(f"rule 'of {k}'" in ln and 'NOT GRADED' in ln for ln in r.stdout.splitlines())}
    return rows, named, doc


def by_check_drc(path):
    print('1. check_drc')
    release = length_measure_release()
    rules(path, 'F.Cu')
    here, named, doc = graded(path)
    rules(path, 'In1.Cu')
    there, named2, _doc = graded(path)
    for kind, (_con, reads, _t, ours) in TABLE.items():
        if ours is None:
            ok(f'{kind}: named as not graded', kind in named and kind in named2, (kind in named, kind in named2))
            continue
        if reads == ('F.Cu', '10.0.0'):
            reads = 'layer'             # (what 9 does with a ring's clause is not modelled)
        want = here[kind] if left(reads, release) else 0
        ok(f"{kind}: found on F.Cu, and with the clause In1.Cu {'as well' if want else 'not'}",
           here[kind] > 0 and there[kind] == want, (here[kind], there[kind], {i['type'] for i in doc['items']}))


def by_kicad(path):
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('2. SKIP: no kicad-cli')
        return
    release = subprocess.run([cli, 'version'], capture_output=True, text=True).stdout.strip()
    print(f'2. KiCad {release}')
    got = {}
    # (of two items KiCad reports one distance: the rules that would stand in for each other are asked apart)
    apart = (('hole_clearance',), ('physical_clearance', 'physical_hole_clearance'))
    for kinds in (tuple(k for k in TABLE if k not in apart[0] + apart[1]), *apart):
        for layer in ('F.Cu', 'In1.Cu'):
            rules(path, layer, kinds)
            rep = path + '.json'
            subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, path + '.kicad_pcb'],
                           capture_output=True)
            with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
                found = json.load(fh)['violations']
            os.remove(rep)
            for kind in kinds:
                # (the vias stand on In1.Cu too: asked of a distance is what a track has. Board Setup asks
                # nothing here, and an older release gives a rule's finding its name)
                got[kind, layer] = sum(
                    1 for v in found if v['type'] == TABLE[kind][2]
                    and (not kind.startswith('disallow') or f'of {kind}' in v['description'])
                    and (not kind.endswith('clearance') or any(i['description'].startswith('Track') for i in v['items'])))
    for kind, (_con, reads, _typ, _ours) in TABLE.items():
        a, b = got[kind, 'F.Cu'], got[kind, 'In1.Cu']
        want = left(reads, release)
        ok(f"{kind}: found on F.Cu, and with the clause In1.Cu {'as well' if want else 'not'}", a > 0 and (b == a if want else not b),
           (a, b))


def main():
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'clause')
        board(path)
        by_check_drc(path)
        by_kicad(path)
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
