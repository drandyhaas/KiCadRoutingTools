#!/usr/bin/env python3
"""A `.kicad_dru` rule that asks for a larger via in one part's courtyard, or in an area, holds every via a step lays, and a rule about a pad's slot none.

  python3 tests/test_via_rule_of_an_area.py

`(condition "A.insideCourtyard('U5')") (constraint via_diameter (min 0.45mm))`: such a condition is not read where a via is sized, for nobody knows yet where it
will stand, and so the rule asked for nothing. On a backplane the fan-out of that part laid 101 vias of 0.4 mm there, and KiCad named each.

1. via_floors and least_via, by which every step sizes a via and goes down to smaller ones: the rule's diameter and hole, whichever the net; not of a rule that asks for no more
   than the board's own minimum does, that is about pads alone (`A.Type == 'Pad' && ...`) or another net, or that the project ignores. The run says so of the rule. Its clearance
   and its width, where it asks for those too, are held in the courtyard (area_clearance): they were not, for the via's sake.
2. `A.Hole_Size_X != A.Hole_Size_Y`, a slot's rule: a via has no such property, as KiCad has it, so it asks nothing of one (it had: a hole of 0.8 mm at least, under
   --escalation board); of a pad it is read off its drill.
3. KiCad's own answer on the board of 2, where it is installed."""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from design_rules import DesignRules  # noqa: E402
from kicad_oracle import find_kicad_cli  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {got}' if not ok and got != '' else ''))


BOARD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))
	(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user))
	(net 0 "") (net 1 "A") (net 2 "B")
	(gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))
	(footprint "t:p" (layer "F.Cu") (at 5 5) (property "Reference" "U5" (at 0 0 0) (layer "F.SilkS"))
		(fp_rect (start -2 -2) (end 17 2) (stroke (width 0.05) (type default)) (fill none) (layer "F.CrtYd"))
		(pad "1" thru_hole circle (at 0 0) (size 1.2 1.2) (drill 0.6) (layers "*.Cu") (net 1 "A"))
		(pad "2" thru_hole oval (at 5 0) (size 1.6 1.2) (drill oval 1.0 0.6) (layers "*.Cu") (net 2 "B"))
		(pad "" np_thru_hole circle (at 10 0) (size 0.6 0.6) (drill 0.6) (layers "*.Cu"))
		(pad "3" smd rect (at 15 0) (size 1 1) (layers "F.Cu") (net 1 "A")))
	(via (at 5 15) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
)
'''
IN, SLOT = "A.insideCourtyard('U5')", 'A.Hole_Size_X != A.Hole_Size_Y'


def write(tmp, rules, severities=None):
    f = os.path.join(tmp, 't.kicad_pcb')
    with open(f, 'w', encoding='utf-8') as out:
        out.write(BOARD)
    with open(f[:-3] + 'dru', 'w', encoding='utf-8') as out:
        out.write('(version 1)\n' + ''.join(f'(rule "{n}" (condition "{c}") {k})\n' for n, c, k in rules))
    with open(f[:-3] + 'pro', 'w', encoding='utf-8') as out:
        json.dump({'board': {'design_settings': {'rules': {'min_via_diameter': 0.25, 'min_through_hole_diameter': 0.15, 'min_via_annular_width': 0.05}, 'rule_severities': severities or {}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]}}, out)
    return f


def of(tmp, rules, severities=None):
    f = write(tmp, rules, severities)
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(f)
        return DesignRules.from_project(p, f), p


with tempfile.TemporaryDirectory() as tmp:
    want = {'via_diameter': 0.45, 'via_drill': 0.2}
    both = '(constraint via_diameter (min 0.45mm)) (constraint hole_size (min 0.2mm))'
    r, _p = of(tmp, [('fine', IN, '(constraint clearance (min 0.1mm)) ' + both)])
    check('1. what a rule for a courtyard asks of a via, a step holds for the vias of every net', r.via_floors(0) == r.via_floors(1) == want == r.least_via(2), (r.via_floors(0), r.least_via(2)))
    said = [l for l in r.report_lines() if "'fine'" in l]
    check('1. ...and says so', len(said) == 1 and 'every via of the run has a diameter of 0.45 mm and a hole of 0.2 mm at least' in said[0], said)
    import area_clearance
    from routing_config import GridRouteConfig
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.1, track_width=0.12, via_size=0.6, via_drill=0.3)
    r, p = of(tmp, [('fine', IN, '(constraint clearance (min 0.15mm)) (constraint track_width (min 0.15mm)) ' + both)])
    made = area_clearance.derive(r, p, cfg)
    area_clearance.mark_honoured(r, p, cfg)
    said = [l for l in r.report_lines() if "'fine'" in l]
    check('1. such a rule asks for a clearance and a width as well, the usual one for a fine-pitch part: they hold in its courtyard, and the run says all of it',
          made is not None and [(g.value, g.width) for g in made.regions] == [(0.15, 0.15)] and len(said) == 1 and 'NOT honoured' not in said[0]
          and all(w in said[0] for w in ('courtyard of U5', 'clearance min 0.15 mm', 'track_width', 'every via of the run has a diameter of 0.45 mm')), (made and [(g.value, g.width) for g in made.regions], said))
    r, _p = of(tmp, [('area', "A.insideArea('RF')", both)])
    check('1. ...likewise for an area', r.via_floors(0) == want, r.via_floors(0))
    for why, rules, sev in (("no more than the board's own minimum", [('x', IN, '(constraint via_diameter (min 0.25mm)) (constraint hole_size (min 0.1mm))')], None),
                            ('a rule of pads alone', [('x', "A.Type == 'Pad' && " + IN, both)], None), ("another net's", [('x', "A.NetName == 'B' && " + IN, both)], None),
                            ('kinds the project ignores', [('x', IN, both)], {'via_diameter': 'ignore', 'drill_out_of_range': 'ignore'})):
        r, _p = of(tmp, rules, sev)
        check(f'1. {why}: nothing', not r.via_floors(1), r.via_floors(1))
    r, _p = of(tmp, [('x', "A.NetName == 'B' && " + IN, both)])
    check('1. ...but the vias of that net', r.via_floors(2) == want, r.via_floors(2))

    # ---- 2
    r, p = of(tmp, [('slot', SLOT, '(constraint hole_size (min 0.8mm))')])
    pads = p.footprints['U5'].pads
    check('2. a slot\'s rule asks nothing of a via', not r.via_floors(1) and r.least_via(1).get('via_drill', 0.0) < 0.3 and not r.unsupported(), (r.via_floors(1), r.least_via(1), r.unsupported()))
    got = [r.resolve('hole_size', r.item_for_pad(q), None, None).min_rule for q in pads]
    check('2. ...and of the pad with the slot alone', [str(getattr(g, 'name', g)) if g else None for g in got] == [None, 'slot', None, None], got)

    # ---- 3
    cli, out = find_kicad_cli(warn=False), os.path.join(tmp, 'o.json')
    for cond, pins in ((SLOT, ['2']), (SLOT.replace('!=', '=='), ['1', ''])) if cli else ():
        f = write(tmp, [('slot', cond, '(constraint hole_size (min 2mm))')])
        subprocess.run([cli, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', out, f], capture_output=True)
        its = [i['description'] for v in json.load(open(out, encoding='utf-8'))['violations'] if v['type'] == 'drill_out_of_range' and "'slot'" in v['description'] for i in v['items']]
        r, p = of(tmp, [('slot', cond, '(constraint hole_size (min 2mm))')])
        ours = [q.pad_number for q in p.footprints['U5'].pads if r.resolve('hole_size', r.item_for_pad(q), None, None).min_rule]
        check(f'3. KiCad on {cond}: {len(pins)} pad(s) and no via, as here', len(its) == len(pins) and not any(d.startswith('Via') for d in its) and ours == pins and not r.via_floors(1), (its, ours, r.via_floors(1)))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
