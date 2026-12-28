#!/usr/bin/env python3
"""#865: what the routing steps say of `.kicad_dru` rules on other spacings than
the clearance, and of rules KiCad ignores.

A `hole_to_hole` rule that names a net or a class, a `physical_clearance` or
`physical_hole_clearance` one was read by no routing step, and none said so. Of
a rule of severity ignore they said "KiCad will still enforce it", and refused
it under KICAD_RULES_STRICT=1.

  1. a hole_to_hole rule of some nets is named with the distance the step
     keeps, where it asks more of a via: not where it asks no more, not one
     between pads, not where the project ignores the check, not one of any two
     nets, which is held (test_865_hole_spacing_held.py); a physical one where it
     can bind a track or a via of this board, but for the hole of a via and a pad,
     which is held (#2303). Strict, the step is refused by them;
  2. a rule of severity ignore: KiCad reports nothing by it, and strict lets it
     stand. KiCad does read one of severity exclusion;
  3. a fan-out says the same of the vias it laid, and nothing where it laid none.

    python3 tests/test_865_spacing_rules.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from test_865_no_vias_on_a_net import NETS, board, parse  # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def says(td, dru, keeps=0.25, strict=False, project=None):
    """What a route step says of the rules `dru` as it reads them, and its refusal."""
    from kicad_dru import install_layer_clearances
    from routing_config import GridRouteConfig
    path = board(td, 'says', dru, NETS)
    if project:
        pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
        with open(pro, encoding='utf-8') as fh:
            doc = json.load(fh)
        doc['board']['design_settings']['rule_severities'] = project
        with open(pro, 'w', encoding='utf-8') as fh:
            json.dump(doc, fh)
    pcb = parse(path)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], hole_to_hole_clearance=keeps)
    said, refused = io.StringIO(), ''
    was = os.environ.pop('KICAD_RULES_STRICT', None)
    if strict:
        os.environ['KICAD_RULES_STRICT'] = '1'
    try:
        import design_rules
        design_rules._ANNOUNCED.clear()
        with contextlib.redirect_stdout(said):
            install_layer_clearances(cfg, None, path, pcb, net_keepouts=True)
    except SystemExit as e:
        refused = str(e)
    finally:
        os.environ.pop('KICAD_RULES_STRICT', None)
        if was is not None:
            os.environ['KICAD_RULES_STRICT'] = was
    return [ln.strip() for ln in said.getvalue().splitlines() if ln.strip().startswith('.kicad_dru rule')
            and 'NOT honoured' in ln], refused


HOLES = '(rule "holes" (constraint hole_to_hole (min %smm)) (condition "%s"))\n'


def other_spacings(td):
    print('1. rules on other spacings')
    two = "A.NetName == 'FREE' && A.Net != B.Net"
    said, _r = says(td, HOLES % ('0.5', two))
    ok('hole_to_hole above what the step keeps: named, with the distance it keeps',
       len(said) == 1 and 'hole_to_hole min 0.5 mm: this step keeps the holes of its vias 0.25 mm' in said[0], said)
    ok('... strict, the step is refused', "'holes'" in says(td, HOLES % ('0.5', two), strict=True)[1])
    for what, args in (('of any two nets', (HOLES % ('0.5', 'A.Net != B.Net'),)),
                       ('no more than it keeps', (HOLES % ('0.25', two),)),
                       ('between pads', (HOLES % ('0.5', "A.Type == 'pad' && B.Type == A.Type"),)),
                       ('about a net that is not there', (HOLES % ('0.5', "A.NetName == 'NOT_HERE'"),)),
                       ('that the project ignores', (HOLES % ('0.5', two), 0.25, False, {'hole_to_hole': 'ignore'}))):
        said, _r = says(td, *args)
        ok(f'one {what}: not named', not said, said)
    same = "A.Type == 'via' && B.Type == A.Type && A.Net == B.Net && A.NetName == 'FREE'"
    ok('one between two vias of a net: named', len(says(td, HOLES % ('0.5', same))[0]) == 1)
    near = ('(rule "near" (constraint physical_hole_clearance (min 0.25mm)) '
            '(condition "A.Type == \'Via\' && B.Pad_Type == \'SMD\' && B.memberOfFootprint(\'%s\')"))\n')
    ok('the hole of a via and the pads of a part: held, not named', not says(td, near % 'P1')[0], says(td, near % 'P1')[0])
    said, _r = says(td, '(rule "near" (constraint physical_hole_clearance (min 0.25mm)) (condition "A.Type == \'Via\' && B.Type == \'Track\'"))\n')
    ok('...the hole of a via and tracks: named', len(said) == 1 and 'physical_hole_clearance min 0.25 mm: the holes of the vias laid are kept off pads alone' in said[0], said)
    far = '(rule "far" (constraint physical_clearance (min 0.25mm)) (condition "A.Type == \'Via\' && B.memberOfFootprint(\'%s\')"))\n'
    said, _r = says(td, far % 'P1')
    ok('a physical clearance between a via and the pads of a part: named', len(said) == 1
       and 'physical_clearance min 0.25 mm: no routing step keeps copper off by it' in said[0], said)
    ok('... of a part that is not there: not', not says(td, far % '*0402*')[0])


def ignored(td):
    print('2. a rule KiCad ignores')
    rule = '(rule "waived" (severity %s) (constraint disallow via) (condition "A.NetName == \'FREE\'"))\n'
    said, refused = says(td, rule % 'ignore', strict=True)
    ok('said to be one KiCad reports nothing by, and strict lets it stand',
       len(said) == 1 and 'KiCad reports nothing by it' in said[0] and 'still enforce' not in said[0] and not refused,
       (said, refused))
    near = ('(rule "waived" (severity %s) (constraint physical_clearance (min 0.3mm)) '
            '(condition "A.NetName == \'FREE\'"))\n')
    said, refused = says(td, near % 'exclusion', strict=True)
    ok('one of severity exclusion is enforced, and said to be', len(said) == 1 and 'KiCad will still enforce it' in said[0]
       and refused, (said, refused))
    said, refused = says(td, rule % 'exclusion', strict=True)
    ok('... and held where the steps can hold it, as any other', not said and not refused, (said, refused))


def a_fan_out(td):
    print('3. a fan-out')
    from test_2291_fanout_rule_report import about, bga, fan, named
    near = '(rule "near" (constraint physical_clearance (min 0.3mm)) (condition "A.Type == \'Via\'"))\n'
    run, = fan(bga(td, 'near', near), escape_method='underpad', plane_drop='off')
    ok('names it where it laid vias', run.vias and len(named(run, 'near')) == 1, about(run, 'near'))
    gone = '(rule "gone" (constraint physical_clearance (min 0.3mm)) (condition "A.NetName == \'NOT_HERE\'"))\n'
    run, = fan(bga(td, 'gone', gone), escape_method='underpad', plane_drop='off')
    ok('and not where it binds nothing it laid', run.vias and not about(run, 'gone'), about(run, 'gone'))


def main():
    with tempfile.TemporaryDirectory() as td:
        other_spacings(td)
        ignored(td)
        a_fan_out(td)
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
