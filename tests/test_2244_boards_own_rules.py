#!/usr/bin/env python3
"""--escalation board keeps the rules a board came with (#2244).

Under it, and under autoroute.py --board-rules, which asks for it in every step,
a board shipped that broke its own rules, with a project written down to what was
routed, so that our check and KiCad's passed on it: on three made-up projects of
one board KiCad found 12, 80 and 40 errors under the project it came with. Three
causes: a Board Setup minimum above the request was dropped as stale, a clearance
went below the net class, and copper kept only the clearance from the holes of
other nets' vias and plated pads.

Now, unless a --clearance-ceiling says that the net classes do not count, of two
values the stricter one holds and the project ships as it came:

  1. the one reading of it (fab_tiers): what KiCad grades the input at is the
     floor, no request lowers it, every size is raised to it, the via's ring with
     them; under a ceiling the older reading stands
  2. both fronts install the same floors and draw the same sizes, the ring a hole asks for among them
  3. Board Setup's copper-to-hole distance is the lowest of the board's hole
     rules: the declared value, KiCad's 0.25 mm where the project declares none,
     none for a declared 0 or a check the project ignores; a rule of the
     .kicad_dru outranks it, a run that promised nothing has none; the joins
     KiCad's own fill asks for at the end hold it as the route does
  4. END TO END, one board under three projects, each with a rule the route
     used to break: KiCad (our own check where there is none) finds no error of
     the route's making, the project ships as it came, no net is closed nearer than
     its rules ask, and one that does not fit is left open and named with the rule
  5. the bus step ships the project as it came, and every board between has it so,
     its sizes raised as a routing step's are, and holds the board's minimums as
     floors under every rung

    python3 tests/test_2244_boards_own_rules.py
"""
import contextlib
import copy
import io
import json
import os
import re
import sys
import tempfile
from types import SimpleNamespace as NS

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS, os.path.join(ROOT, 'awx')]

import fab_tiers as ft                                         # noqa: E402
from run_utils import evidence                                 # noqa: E402
from test_closing_grade import project, route, stage            # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(('  PASS ' if ok else '  FAIL ') + name + (f'  {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def quiet(fn, *a, **kw):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        return fn(*a, **kw), buf.getvalue()


def shipped(pcb):
    with open(pcb[:-3] + 'pro', encoding='utf-8') as f:
        got = json.load(f)
    got.pop('kicad_routing_tools', None)
    return got


# ------------------------------------------------------------ 1. the reading
ASKED = dict(clearance=0.15, track_width=0.08, via_size=0.45, via_drill=0.25, hole_to_hole_clearance=0.2,
             board_edge_clearance=0.1, diff_pair_gap=0.1)


def the_reading(d):
    print('1. the floors are what KiCad grades the input at, and every size is raised to them')
    pcb = stage(d, 'read', project(min_clearance=0.16, min_via_annular_width=0.13, min_track_width=0.12))
    args = NS(escalation='board', **ASKED)
    floors, said = quiet(ft.set_policy_from_args, args, pcb)
    check('the larger of class and minimum is the clearance floor, whatever was asked for',
          (floors['clearance'], floors['track_width'], floors['via_diameter'], floors['annular']) == (0.16, 0.12, 0.4, 0.13), floors)
    check('the run says what it keeps', "the board's own rules are kept (clearance 0.16" in said, said)
    check('it keeps them, promises them and writes nothing down', ft.keeps_board_rules() and ft.rules_are_promised()
          and not ft.project_writeback() and args.no_fix_drc_settings is True)
    got, said = quiet(ft.enforce_fab_floors, 4, via_explicit=True, **ASKED)
    check('each size below one is raised to it', got == {
        'clearance': 0.16, 'track_width': 0.12, 'hole_to_hole_clearance': 0.25, 'board_edge_clearance': 0.2,
        'diff_pair_gap': 0.16, 'via_size': 0.51}, got)
    check('...and each is said, but for the edge, which the fab asks no less of', said.count('--escalation board: --') == 5, said)
    got, said = quiet(ft.enforce_fab_floors, 4, clearance=0.3, track_width=0.2, via_size=0.6, via_drill=0.3)
    check('a size above its rule stays as asked', not got and not said, (got, said))
    check('no rung of a descent goes below them', all(
        r['clearance'] >= 0.16 and r['track_width'] >= 0.12 and r['via_diameter'] >= r['via_drill'] + 0.26 - 1e-9
        for r in ft.escalation_rungs(4)))
    prev = ft.get_escalation_policy()
    ft.set_escalation_policy('fab')
    check('another policy keeps none', not ft.keeps_board_rules() and ft.project_writeback())
    ft.set_escalation_policy(*prev)
    check('restored, it keeps them again', ft.keeps_board_rules() and not ft.project_writeback())
    args = NS(escalation='board', clearance_ceiling=0.15, **ASKED)
    floors, said = quiet(ft.set_policy_from_args, args, pcb)
    check('under a clearance ceiling the classes do not count: a minimum above the request is stale, the writeback runs',
          'clearance' not in floors and 'stale' in said and not ft.keeps_board_rules() and ft.project_writeback(), (floors, said))


# ------------------------------------------------------------ 2. both fronts
def both_fronts(d):
    print('2. both fronts')
    pcb = stage(d, 'fronts', project(clearance=0.2, min_clearance=0.16))
    cli, _ = quiet(ft.set_policy_from_args, NS(escalation='board', **ASKED), pcb)
    drawn, _ = quiet(ft.enforce_fab_floors, 4, **ASKED)
    live = {'clearance': 0.16, 'track_width': 0.1, 'via_diameter': 0.4, 'via_drill': 0.2, 'annular': 0.075,
            'hole_to_hole': 0.25, 'board_edge': 0.2}
    config = dict(ASKED, escalation='board', board_floors=live, default_class_clearance=0.2, default_class_pair_gap=0.2,
                  fix_drc_settings=True, clearance_ceiling=None)
    quiet(ft.set_fab_tier_from_config, config)
    gui = ft.get_escalation_policy()[1]
    check('the plugin installs the floors the command does', gui == cli, f'{gui} vs {cli}')
    check('...and writes nothing down with the box ticked', ft.keeps_board_rules() and not ft.project_writeback())
    check('...and draws the same sizes', quiet(ft.enforce_fab_floors, 4, **ASKED)[0] == drawn, drawn)
    quiet(ft.set_fab_tier_from_config, dict(config, clearance_ceiling=0.15))
    check('a class ceiling in the plugin is the older reading there too', not ft.keeps_board_rules() and ft.project_writeback())
    # (a hole stands 0.254 mm off other copper by a ring of 0.254 less the clearance the run keeps, which is the board's 0.16 and not
    # the 0.15 it was asked for: the command took a small via of 0.408 mm where the plugin took 0.4)
    pcb = stage(d, 'fronts_hole', project(min_clearance=0.16, min_hole_clearance=0.254))
    quiet(ft.set_policy_from_args, NS(escalation='board', **ASKED), pcb)
    was = ft.get_via_hole_clearance()
    quiet(ft.enforce_fab_floors, 4, announce=False, **ASKED)
    check('a prediction of the sizes changes nothing', ft.get_via_hole_clearance() == was, (was, ft.get_via_hole_clearance()))
    quiet(ft.enforce_fab_floors, 4, **ASKED)
    check("a hole's ring goes by the clearance as raised", ft.get_via_hole_clearance() == (0.254, 0.16), ft.get_via_hole_clearance())
    quiet(ft.keep_board_rules, pcb, 0.15)
    check('...and in a step on the finished board', ft.get_via_hole_clearance() == (0.254, 0.16), ft.get_via_hole_clearance())


# ------------------------------------------------------------ 3. the holes
def the_holes(d):
    print("3. Board Setup's copper-to-hole distance is the lowest of the hole rules")
    from design_rules import BOARD_HOLE_RULE, DesignRules
    from hole_rule_routing import RoutedHoleRules
    from kicad_parser import parse_kicad_pcb
    dru = '(version 1)\n(rule "near" (condition "A.NetName == \'/CLK_N\' || B.NetName == \'/CLK_N\'") (constraint hole_clearance (min 0.1mm)))\n'

    def asks(name, proj, policy='board', rules=None):
        pcb = stage(d, name, proj, rules)
        quiet(ft.set_policy_from_args, NS(escalation=policy, clearance=0.15), pcb)
        board, _ = quiet(parse_kicad_pcb, pcb)
        dr = DesignRules.from_project(board, pcb)
        return dr, RoutedHoleRules(dr, board)
    dr, hr = asks('h1', project(min_hole_clearance=0.254))
    check('declared: 0.254 mm, for a track and for a via, on every layer', dr.kept_board_holes == 0.254
          and hr.new_via_value('track') == hr.new_via_value('via') == 0.254, (dr.kept_board_holes, hr.new_via_value('track')))
    check('named as what it is', [r.name for r in dr.rules] == [BOARD_HOLE_RULE]
          and not any('.kicad_dru' in line for line in dr.report_lines()), dr.report_lines())
    check('--escalation off promises it too', asks('h2', project(min_hole_clearance=0.254), 'off')[0].kept_board_holes == 0.254)
    check('a run that promised nothing has no such rule', not asks('h3', project(min_hole_clearance=0.254), 'fab')[0].rules)
    check("a project that leaves it out: KiCad's 0.25 mm", asks('h4', project(min_hole_clearance=None))[0].kept_board_holes == 0.25)
    check('a declared 0 is no check', not asks('h5', project(min_hole_clearance=0.0))[0].rules)
    check('a check the project ignores binds nothing', not asks('h6', project(
        min_hole_clearance=0.254, more={'hole_clearance': 'ignore'}))[0].rules)
    dr, hr = asks('h7', project(min_hole_clearance=0.254), rules=dru)
    nets = {name: nid for nid, name in dr.net_names.items()}
    near, other = nets['/CLK_N'], next(i for n, i in nets.items() if n != '/CLK_N')
    got = [hr.value(dr.item_for_net(i, 'via'), i, 'F.Cu') for i in (near, other)]
    check('a rule of the .kicad_dru outranks it where it binds, and only there', got == [0.1, 0.254], got)
    # (the joins KiCad's own fill asks for at the end of a step are routed with a config of their own)
    from kicad_oracle import oracle_custom_rules
    from routing_config import GridRouteConfig
    for policy, want in (('board', 0.254), ('off', 0.254), ('fab', None)):
        pcb = stage(d, 'h8', project(min_hole_clearance=0.254))
        quiet(ft.set_policy_from_args, NS(escalation=policy, clearance=0.15), pcb)
        board, _ = quiet(parse_kicad_pcb, pcb)
        cfg = GridRouteConfig(layers=list(board.board_info.copper_layers))
        installed, held = oracle_custom_rules(cfg, board, pcb), getattr(cfg, 'hole_rules', None)
        check(f'the last joins of a run under {policy} hold it with no rules file beside the board: {want}', installed == bool(want)
              and (held.new_via_value('via') if held else None) == want, (installed, held and held.new_via_value('via')))


# ------------------------------------------------------------ 4. end to end
def end_to_end(d):
    print('4. one board, three projects, route.py --escalation board')
    from closing_grade import closing_grade
    for what, proj, held in (
            ('holes 0.254 mm from copper, vias of 0.45/0.3', project(via=0.45, min_hole_clearance=0.254), None),
            ('nothing nearer than 0.16 mm, the net class says 0.15', project(min_clearance=0.16), None),
            ('net class 0.33 mm, nothing nearer than 0.1', project(clearance=0.33), 'clearance 0.33 mm of net class Default')):
        inp = stage(d, 'in', proj)
        out = os.path.join(d, 'out.kicad_pcb')
        for f in (out, out[:-3] + 'pro'):
            if os.path.exists(f):
                os.remove(f)
        log = route(inp, out, '--escalation', 'board')
        g = closing_grade(evidence(out, 'routed board'), inp)
        check(f'{what}: no error of the route\'s making ({g["by"]})', g['by'] and not g['errors'], g)
        check('...its project as it came', shipped(out) == proj and not g['lowered'], g['lowered'])
        nearer = [r for m in re.findall(r'^JSON_SUMMARY: (\{.*\})', log, re.M) for r in (json.loads(m).get('design_rules') or {}).get('narrowed') or ()
                  if r['kind'] == 'clearance']
        check('...no net closed nearer than they ask, which its last look at the tracks would go by', not nearer and 'Last look' in log, nearer)
        said = [line for line in log.splitlines() if "The board's own rules held" in line]
        check('...the nets that do not fit are left open and named with the rule' if held else '...and every net joined',
              (bool(said) and all(held in line and re.search(r'\b[1-9]\d* open net\(s\): /', line) for line in said)) if held else not said, said)


# ------------------------------------------------------------ 5. the bus step
def the_bus_step(d):
    print('5. the bus step')
    import awx_settings
    import route_bus as rb
    import tool_records
    came = project(min_clearance=0.16, min_track_width=0.12)
    board = stage(d, 'bus_in', came)
    low = copy.deepcopy(came)
    low['net_settings']['classes'][0]['clearance'] = 0.1
    low['board']['design_settings']['rules']['min_clearance'] = 0.1
    low[tool_records.NAMESPACE] = {'protected_nets': {'A': 'bus'}}
    out = stage(d, 'bus_out', low)
    rb.own_project(out, board)
    check('its output has the project as it came, and the records of its own tools', shipped(out) == came
          and tool_records.effective_namespace(out).get('protected_nets') == {'A': 'bus'})
    # (...and every board between has it: the step's own grades read it there, and the route steps it runs)
    import fanout_from_plan
    import field_ties
    for given in ({rb.ESCALATION_SETTING: 'board'}, {}):
        between = stage(d, 'bus_between', came)
        with awx_settings.given(given):
            quiet(fanout_from_plan.copy_pro, board, between)
            quiet(field_ties.floors_to_drawn, between, [{'width': 0.05}], [{'size': 0.2, 'drill': 0.1}])
        check(f'{given or "by default"}: a board between, a finer via laid on it, {"has the project as it came" if given else "is graded by what it holds"}', (shipped(between) == came) == bool(given))
    sizes = dict(clearance=0.15, track_width=0.11, via_size=0.3, via_drill=0.15)
    for given, want in (({rb.ESCALATION_SETTING: 'board'}, (0.16, 0.12, 0.4, 0.2)),
                        ({rb.ESCALATION_SETTING: 'board', rb.CEILING_SETTING: '0.15'}, (0.15, 0.11, 0.3, 0.15)),
                        ({}, (0.15, 0.11, 0.3, 0.15))):
        with awx_settings.given(given):
            r, _ = quiet(rb.resolve_rules, board, **sizes)
            check(f'{given or "by default"}: its sizes', (r.clearance, r.track, r.via_size, r.via_drill) == want,
                  (r.clearance, r.track, r.via_size, r.via_drill))
    # (its minimums as those of a rules file, which no rung, no via in a pad and no neck goes below; and it spaces all copper by one
    # clearance off a via's ring, where KiCad measures from the hole)
    far = dict(min_hole_clearance=0.254)
    for name, proj, given, want in (('Board Setup asks 0.254 mm between copper and a hole', project(**far), 'board', (0.508, 0.1, 0.4, 0.2, 0.104)),
                                    ('...a check the project ignores', project(more={'hole_clearance': 'ignore'}, **far), 'board', (0.45, 0.1, 0.4, 0.2, 0.075)),
                                    ('...a run that promised nothing', project(**far), 'fab', (0.45, 0, 0, 0, 0))):
        with awx_settings.given({rb.ESCALATION_SETTING: given}):
            r, _ = quiet(rb.resolve_rules, stage(d, 'bus_far', proj), clearance=0.15, track_width=0.15, via_size=0.45, via_drill=0.3)
            got = tuple(round(x, 4) for x in (r.via_size, r.track_floor, r.via_floor, r.drill_floor, r.ring_floor))
            check(f'{name}: the via, and the floors under every rung', got == want, got)
            held = rb.held_rules(r, {rb.REGION: {'track_width': 0.09, 'via': {'annular': 0.08}}})
            check('...a rule of a region that asks less lowers none', (held.track_floor, held.ring_floor) == (max(0.09, r.track_floor), max(0.08, r.ring_floor)))


def main():
    prev, writeback = ft.get_escalation_policy(), ft.project_writeback()
    with tempfile.TemporaryDirectory(prefix='t2244_') as d:
        for part in (the_reading, both_fronts, the_holes, end_to_end, the_bus_step):
            try:
                part(d)
            except (AttributeError, ImportError, TypeError, KeyError) as e:     # (a tree without the mode: a FAIL of the part)
                check(f'{part.__name__} runs', False, repr(e))
            finally:
                ft.set_escalation_policy(*prev, writeback=writeback)
    print(f"\n{len(FAILS)} FAILED: {'; '.join(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
