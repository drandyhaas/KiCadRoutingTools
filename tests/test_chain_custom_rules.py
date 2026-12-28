#!/usr/bin/env python3
"""The chain starts every step at sizes that meet the board's own .kicad_dru,
and check_drc grades the clearance rule a condition of `A.Net != B.Net` only.

1. A clearance rule whose condition reads nothing but `A.Net != B.Net` is the
   unconditioned rule to KiCad (clearance is tested only between items of
   different nets): the layer channel every routing step installs
   (kicad_dru.read_board_layer_clearances) holds it on every copper layer, or
   on its `(layer ...)` clause's, and it is no longer an unmodelled rule. A
   condition with any other term stays where it was.
2. check_drc grades it: on a routed board, the rule graded exactly as the same
   rule with no condition, every added row at its value, and nothing NOT
   GRADED; without the rules file the grade is the board's own.
3. autoroute.analyze: a track_width minimum every net is held to and such a
   clearance rule raise every size rung (the first named 'rules'; a lower one
   lifted onto it goes), the pair width and gap; the floors are disclosed
   (custom_floors) and pair_step_sizes agrees. A rule that binds only some
   nets, or one below the chain's sizes, changes nothing; neither does a board
   with no rules file. --floor-first's one rung is raised in place, and
   --board-rules' via meets a via rule above the class via.
4. A custom rule is a floor no descent goes below, under the default
   --escalation fab too: `rule_width_bounds`, `rule_floors` and the via
   ladder (`escalation_rungs`) hold it, while a Board Setup minimum stays soft
   there; with no rules file nothing changes.
5. Routed: a net that can cross a wall of holes only below its width. Held
   at a custom rule's minimum, it is left open and the step names the rule
   (design_rules.held_open); held at a Board Setup minimum or at nothing, it
   necks through as before. A fanout leaves to the route step a net whose
   custom minimum is above the width it draws, and says so. The cleanup's
   via-to-pad connector is drawn at the custom minimum, or not at all, and
   the KiCad-oracle recheck's copper is graded by the board's hole rules.

    python3 tests/test_chain_custom_rules.py
"""
import collections
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from run_utils import evidence                                  # noqa: E402

ROUTED = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
FOUR = os.path.join(ROOT, 'kicad_files', 'tigard.kicad_pcb')
FAILS = []


def check(name, cond, detail=''):
    print(('  PASS  ' if cond else '  FAIL  ') + name + (f'  [{detail}]' if detail else ''))
    if not cond:
        FAILS.append(name)


def _board(td, src, label, dru=None):
    """SRC copied into TD/LABEL with its siblings, and DRU (text) beside it."""
    from copy_board import copy_board
    d = os.path.join(td, label)
    os.makedirs(d)
    dst = os.path.join(d, 'b.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(src, dst)
    if dru is not None:
        with open(os.path.join(d, 'b.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru)
    return evidence(dst)


def test_reader():
    print('1. the layer channel reads a condition of A.Net != B.Net only')
    from kicad_dru import parse_dru_layer_clearances, read_board_unmodelled_clearance_rules
    L4 = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    m, n = parse_dru_layer_clearances(
        '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))', L4)
    check('every copper layer', m == {l: 0.2 for l in L4}, str(m))
    check('no skip note', not n, str(n))
    m, _ = parse_dru_layer_clearances(
        '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net && B.Net != A.Net"))', L4)
    check('the term twice: every copper layer', m == {l: 0.2 for l in L4}, str(m))
    m, _ = parse_dru_layer_clearances(
        '(rule g (layer outer) (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))', L4)
    check('with a layer clause: its layers', m == {'F.Cu': 0.2, 'B.Cu': 0.2}, str(m))
    for cond in ("A.Net != B.Net && A.NetClass == 'HV'", "A.Net != B.Net || A.Type == 'Via'",
                 "A.Net == B.Net"):
        m, n = parse_dru_layer_clearances(
            f'(rule g (constraint clearance (min 0.2mm)) (condition "{cond}"))', L4)
        check(f'"{cond}": not a layer rule', m == {} and len(n) == 1, f'{m} {n}')
    with tempfile.TemporaryDirectory() as td:
        b = _board(td, FOUR, 'u', '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))\n')
        check('not an unmodelled rule', read_board_unmodelled_clearance_rules(b, L4) == [])


def _grade(board):
    from check_drc import run_drc
    ng = []
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=0.1, quiet=True, print_summary=False,
                       check_sizes=False, clearance_margin=0.0, not_graded=ng)
    return [r for r in rows if not r.get('accepted')], ng


def test_grader():
    print('2. check_drc grades the rule')
    with tempfile.TemporaryDirectory() as td:
        plain = _board(td, ROUTED, 'plain')
        distinct = _board(td, ROUTED, 'distinct',
                          '(rule g (constraint clearance (min 0.3mm)) (condition "A.Net != B.Net"))\n')
        uncond = _board(td, ROUTED, 'uncond', '(rule g (constraint clearance (min 0.3mm)))\n')
        r0, _ = _grade(plain)
        rd, ngd = _grade(distinct)
        ru, _ = _grade(uncond)
        by = lambda rows: collections.Counter(r['type'] for r in rows)
        check('the rule adds clearance rows', len(rd) > len(r0), f'{len(r0)} -> {len(rd)}')
        check('graded as the unconditioned rule', by(rd) == by(ru), f'{by(rd)} vs {by(ru)}')
        req = {round(r['required_mm'], 4) for r in rd if 'required_mm' in r}
        check('every clearance row at the rule', req == {0.3}, str(req))
        check('nothing NOT GRADED for it',
              not any(row.get('rule') == 'g' for row in ngd), str(ngd))


def _analyze(board, **kw):
    import autoroute as AP
    with contextlib.redirect_stdout(io.StringIO()):
        return AP.analyze(board, **kw)


SIZES = ('clearance', 'track', 'via', 'drill', 'fine_via', 'fine_drill', 'pair_gap', 'pair_width',
         'size_rungs')


def test_analyze():
    print('3. autoroute starts every step at the custom floors')
    import autoroute as AP
    with tempfile.TemporaryDirectory() as td:
        plain = _board(td, FOUR, 'plain')
        a0 = _analyze(plain)
        check('no rules file: no floors', a0['custom_floors'] == {} and
              AP.custom_rule_floors(plain, None, a0['layers']) == {})
        base = {k: a0[k] for k in SIZES}
        rungs0 = a0['size_rungs']
        check('the plain chain starts below 0.15', a0['track'] < 0.15 and a0['clearance'] < 0.15,
              str(base))

        ruled = _board(td, FOUR, 'ruled',
                       '(rule w (constraint track_width (min 0.15mm)))\n'
                       '(rule c (constraint clearance (min 0.15mm)) (condition "A.Net != B.Net"))\n')
        a = _analyze(ruled)
        check('track and pair width at the track_width rule',
              a['track'] == 0.15 and a['pair_width'] == 0.15, f"{a['track']} {a['pair_width']}")
        check('clearance and pair gap at the clearance rule',
              a['clearance'] == 0.15 and a['pair_gap'] == 0.15, f"{a['clearance']} {a['pair_gap']}")
        r = a['size_rungs']
        check("one rung, 'rules' at both: the floor rung, lifted onto it, goes",
              r == [{'name': 'rules', 'clearance': 0.15, 'track': 0.15}], f'{r} vs {rungs0}')
        check('the floors are disclosed', a['custom_floors'] == {
            'track': [0.15, 'w'], 'fanout_track': [0.15, 'w'], 'clearance': [0.15, None]},
              str(a['custom_floors']))
        check('the vias are as before', (a['via'], a['drill'], a['fine_via'], a['fine_drill']) ==
              (a0['via'], a0['drill'], a0['fine_via'], a0['fine_drill']))
        tw_only = _board(td, FOUR, 'tw_only', '(rule w (constraint track_width (min 0.15mm)))\n')
        a3 = _analyze(tw_only)
        check('a track rule alone: the floor rung keeps its lower clearance, at the held track',
              [(x['clearance'], x['track']) for x in a3['size_rungs']] ==
              [(rungs0[0]['clearance'], 0.15), (rungs0[-1]['clearance'], 0.15)], str(a3['size_rungs']))
        fine = _board(td, FOUR, 'fine', '(rule v (constraint via_diameter (min 0.4mm)) '
                                        '(condition "A.Type == \'Via\'"))\n')
        a4 = _analyze(fine)
        check('the fine via meets a via rule', a4['fine_via'] >= 0.4 and a0['fine_via'] < 0.4,
              f"{a0['fine_via']} -> {a4['fine_via']}")
        with contextlib.redirect_stdout(io.StringIO()):
            ps = AP.pair_step_sizes(ruled)
        check('pair_step_sizes agrees', ps == (0.15, 0.15), str(ps))
        why = AP.plan_steps(a)['rules_why']
        check('the plan names the floors', "track 0.15 mm by 'w'" in why and 'clearance 0.15' in why,
              why[-160:])
        check('the plain plan does not', '.kicad_dru' not in AP.plan_steps(a0)['rules_why'])

        outer = _board(td, FOUR, 'outer', '(rule o (layer outer) (constraint track_width (min 0.15mm)))\n'
                                          '(rule i (layer inner) (constraint track_width (min 0.09mm)))\n')
        a5 = _analyze(outer)
        open_ = [l for l, c in zip(a5['layers'], a5['layer_costs']) if float(c) >= 0]
        check('a lower minimum on the inner planes, which no signal takes: the track of the outer layers',
              open_ == ['F.Cu', 'B.Cu'] and a5['track'] == a5['pair_width'] == 0.15, f"{open_} {a5['track']} {a5['pair_width']}")
        with contextlib.redirect_stdout(io.StringIO()):
            ps = AP.pair_step_sizes(outer)
        check('... and pair_step_sizes agrees', ps[0] == 0.15, str(ps))
        a6 = _analyze(outer, plane_cost=2.0)
        check('with the planes open to signals: the least minimum of all, as every layer may be used', a6['track'] == a0['track'],
              str(a6['track']))
        some = _board(td, FOUR, 'some',
                      "(rule w (constraint track_width (min 0.15mm)) (condition \"A.NetName == 'GND'\"))\n")
        a1 = _analyze(some)
        check('a rule that binds some nets only: no change', {k: a1[k] for k in SIZES} == base,
              str({k: a1[k] for k in SIZES}))
        low = _board(td, FOUR, 'low',
                     '(rule w (constraint track_width (min 0.05mm)))\n'
                     '(rule c (constraint clearance (min 0.05mm)) (condition "A.Net != B.Net"))\n')
        a2 = _analyze(low)
        check('a rule below the chain\'s sizes: no change', {k: a2[k] for k in SIZES} == base,
              str({k: a2[k] for k in SIZES}))

        f = _analyze(ruled, floor_first=True)
        check('--floor-first: its one rung raised in place',
              f['size_rungs'] == [{'name': 'rules', 'clearance': 0.15, 'track': 0.15}],
              str(f['size_rungs']))
        via = _board(td, FOUR, 'via', '(rule v (constraint via_diameter (min 0.9mm)) '
                                      '(condition "A.Type == \'Via\'"))\n')
        br = _analyze(via, board_rules=True)
        check('--board-rules: the via meets a via rule above the class via',
              br['via'] >= 0.9 and br['fine_via'] == br['via'], f"{br['via']} {br['fine_via']}")


def test_hard_floor():
    print('4. a custom rule holds every descent; a Board Setup minimum stays soft')
    import json
    import fab_tiers
    from design_rules import DesignRules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    prev = fab_tiers.get_escalation_policy()
    with tempfile.TemporaryDirectory() as td:
        try:
            def cfg_for(board):
                with contextlib.redirect_stdout(io.StringIO()):
                    pcb = parse_kicad_pcb(board)
                    L = list(pcb.board_info.copper_layers)
                    dr = DesignRules.from_project(pcb, board, copper_layers=L)
                c = GridRouteConfig(layers=L, track_width=0.1)
                c.rules = dr
                return c, dr, pcb
            fab_tiers.set_escalation_policy('fab', {})
            ruled = _board(td, FOUR, 'ruled', '(rule w (constraint track_width (min 0.15mm)))\n'
                           '(rule v (constraint via_diameter (min 0.5mm)) '
                           '(condition "A.Type == \'Via\'"))\n')
            c, dr, pcb = cfg_for(ruled)
            top = c.layers[0]
            nid = next(i for i, n in pcb.nets.items() if i and len(n.pads) >= 2)
            check('fab: the custom track minimum bounds a narrower width',
                  abs(c.rule_width_bounds(nid, top, 0.09) - 0.15) < 1e-9)
            check('fab: rule_floors carries it', c.rule_floors(nid).get('track_width') == 0.15,
                  str(c.rule_floors(nid)))
            fab_tiers.set_rule_via_floors(dr.via_floors(0))
            rungs = fab_tiers.escalation_rungs(4, extra_floors=c.rule_floors(nid))
            check('fab: no via rung below the via rule, no track rung below the track rule',
                  rungs and all(r['via_diameter'] >= 0.5 - 1e-9 and r['track_width'] >= 0.15 - 1e-9
                                for r in rungs), str(rungs))
            fab_tiers.set_rule_via_floors({})

            setup = _board(td, FOUR, 'setup')
            pro = os.path.join(os.path.dirname(setup), 'b.kicad_pro')
            proj = json.load(open(pro)) if os.path.isfile(pro) else {}
            proj.setdefault('board', {}).setdefault('design_settings', {}).setdefault(
                'rules', {})['min_track_width'] = 0.15
            json.dump(proj, open(pro, 'w'))
            c2, _dr2, _ = cfg_for(setup)
            check('fab: a Board Setup minimum does not bound it',
                  abs(c2.rule_width_bounds(nid, top, 0.09) - 0.09) < 1e-9)
            check('fab: nor is it a floor', 'track_width' not in c2.rule_floors(nid),
                  str(c2.rule_floors(nid)))
            fab_tiers.set_escalation_policy('board', fab_tiers.board_floors_from_rules(
                proj['board']['design_settings']['rules']))
            check('board: the Board Setup minimum bounds it, as before',
                  abs(c2.rule_width_bounds(nid, top, 0.09) - 0.15) < 1e-9)
            fab_tiers.set_escalation_policy('fab', {})
            plain = GridRouteConfig(layers=list(c.layers), track_width=0.1)
            check('no rules: unchanged', plain.rule_width_bounds(1, top, 0.09) == 0.09
                  and plain.rule_floors(1) == {})
        finally:
            fab_tiers.set_rule_via_floors({})
            fab_tiers.set_escalation_policy(*prev)


WALL_RULE = ('(version 1)\n(rule "held" (condition "A.NetName == \'SIG\'")\n'
             '    (constraint track_width (min 0.18mm)))\n')


def _wall(td, label, dru=None, setup_min=None):
    """A wall of plated holes (another net) the net SIG must cross: its gaps
    pass a 0.1016 mm track but not a 0.18 mm one."""
    import json
    from synth import RoutingBoard
    d = os.path.join(td, label)
    os.makedirs(d)
    b = RoutingBoard(w=20, h=10)
    for k in range(6):
        b.pad(f'H{k}', 10, round(0.15 + 1.94 * k, 4), 'GND', sx=1.6, sy=1.6, tht=True)
    b.pad('A1', 2, 5.0, 'SIG', sx=0.6, sy=0.6)
    b.pad('A2', 18, 5.0, 'SIG', sx=0.6, sy=0.6)
    path = os.path.join(d, 'w.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    if dru:
        with open(os.path.join(d, 'w.kicad_dru'), 'w', encoding='utf-8') as f:
            f.write(dru)
    if setup_min:
        with open(os.path.join(d, 'w.kicad_pro'), 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_track_width': setup_min}}}}, f)
    return path


def _route_wall(board):
    """SIG as a 0.18 mm power net over --track-width 0.1016, default escalation."""
    import json
    import subprocess
    out = board[:-len('.kicad_pcb')] + '.out.kicad_pcb'
    js = board[:-len('.kicad_pcb')] + '.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'),
                        board, out, '--nets', 'SIG', '--track-width', '0.1016', '--clearance', '0.1',
                        '--power-nets', 'SIG', '--power-nets-widths', '0.18',
                        '--grid-step', '0.02', '--json-out', js],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
    widths = []
    if os.path.isfile(out):
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
        widths = sorted({round(sg.width, 4) for sg in pcb.segments if sg.net_id == sig})
    doc = json.load(open(js)) if os.path.isfile(js) else {}
    return widths, r.stdout, doc


def _joint_width(td, label, dru):
    """The width close_soft_joints draws from a SIG via whose barrel stops
    0.05 mm short of a 0.6 mm SIG pad (None: no connector)."""
    from design_rules import DesignRules
    from kicad_parser import parse_kicad_pcb
    from pcb_modification import close_soft_joints
    from routing_config import GridRouteConfig
    from synth import RoutingBoard
    d = os.path.join(td, label)
    os.makedirs(d)
    b = RoutingBoard(w=20, h=10)
    b.pad('A1', 10, 5.0, 'SIG', sx=0.6, sy=0.6)
    b.pad('A2', 16, 5.0, 'SIG', sx=0.6, sy=0.6)
    b.via(10.6, 5.0, 'SIG', size=0.5, drill=0.3)
    path = os.path.join(d, 'j.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    if dru:
        with open(os.path.join(d, 'j.kicad_dru'), 'w', encoding='utf-8') as f:
            f.write(dru)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
        L = list(pcb.board_info.copper_layers)
        cfg = GridRouteConfig(layers=L, track_width=0.1016, clearance=0.1)
        cfg.rules = DesignRules.from_project(pcb, path, copper_layers=L)
        sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
        results = []
        close_soft_joints(results, pcb, {sig}, cfg)
    new = [sg for r in results for sg in r.get('new_segments', [])]
    return round(new[0].width, 4) if new else None


def test_routed():
    print('5. routed: the held rule leaves the net open and is named; soft floors neck as before')
    with tempfile.TemporaryDirectory() as td:
        w, log, doc = _route_wall(_wall(td, 'custom', dru=WALL_RULE))
        check('custom rule: no SIG copper below 0.18', all(x >= 0.18 - 1e-6 for x in w), str(w))
        check('custom rule: the step names the rule it held',
              "rule 'held' (track_width min 0.18 mm) held: 1 open net(s)" in log,
              next((l.strip() for l in log.splitlines() if 'held' in l and 'rule' in l), log[-400:]))
        ho = (doc.get('design_rules') or {}).get('held_open') or []
        check('custom rule: --json-out design_rules.held_open carries it',
              any(r.get('rule') == 'held' and 'SIG' in r.get('nets', ()) for r in ho), str(ho))
        w2, _log2, _ = _route_wall(_wall(td, 'setup', setup_min=0.18))
        check('Board Setup minimum: SIG necks below it through the wall, as before',
              w2 and min(w2) < 0.18 - 1e-6, str(w2))
        w3, _log3, _ = _route_wall(_wall(td, 'plain'))
        check('no rules: SIG necks through the wall', w3 and min(w3) < 0.18 - 1e-6, str(w3))

        print('   a fanout leaves a net whose rule is above its width to the route step')
        from design_rules import hold_fanout_nets
        from kicad_parser import parse_kicad_pcb
        board = _wall(td, 'fan', dru=WALL_RULE)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(board)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            nf, held = hold_fanout_nets(pcb, pcb.footprints['A1'], ['*'], 0.1, tool='fanout')
        check('the net is left out of the filter and named', held and 'SIG' in held
              and nf[-1] == '!SIG' and "rule 'held'" in buf.getvalue(), f'{nf} {held}')
        nf2, held2 = hold_fanout_nets(pcb, pcb.footprints['A1'], ['*'], 0.2, tool='fanout')
        check('a width the rule allows leaves the filter as it was', nf2 == ['*'] and not held2)
        plain = _wall(td, 'fan_plain')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb3 = parse_kicad_pcb(plain)
        check('no rules file: the filter as it was',
              hold_fanout_nets(pcb3, pcb3.footprints['A1'], ['*'], 0.1) == (['*'], {}))

        print("   the oracle's copper is held at the board's custom rules")
        from kicad_oracle import oracle_custom_rules, rescue_copper_clear
        from kicad_parser import Via
        from routing_config import GridRouteConfig
        holes = '(version 1)\n(rule "holes"\n  (constraint hole_clearance (min 0.35mm)))\n'
        for label, dru, want in (('oracle', holes, False), ('oracle_plain', None, True)):
            board = _wall(td, label, dru=dru)
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(board)
            sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
            # 0.15 mm of copper clearance to a wall pad, 0.225 mm from its hole edge
            cu = list(pcb.board_info.copper_layers)
            via = Via(x=11.1, y=4.03, size=0.3, drill=0.15, layers=[cu[0], cu[-1]], net_id=sig)
            cfg = GridRouteConfig(layers=cu, track_width=0.1, clearance=0.1)
            fresh = rescue_copper_clear([], pcb, sig, cfg, vias=[via])
            installed = oracle_custom_rules(cfg, pcb, board)
            check(f'{label}: rules installed {dru is not None}, via clear {want} '
                  f'(fresh config: clear)',
                  installed == (dru is not None) and fresh
                  and rescue_copper_clear([], pcb, sig, cfg, vias=[via]) == want
                  and (cfg.rules is not None) == (dru is not None),
                  f'{installed} {fresh} {cfg.rules is not None}')

        print("   the cleanup's via-to-pad connector is drawn at the custom minimum")
        for label, dru, want in (('joint', WALL_RULE, 0.18),
                                 ('joint_wide', WALL_RULE.replace('0.18mm', '0.6mm'), None),
                                 ('joint_plain', None, 0.1016)):
            got = _joint_width(td, label, dru)
            check(f'{label}: connector width {want}',
                  got == want if want is None else (got is not None and abs(got - want) < 1e-6),
                  str(got))


def main():
    test_reader()
    test_grader()
    test_analyze()
    test_hard_floor()
    test_routed()
    if FAILS:
        print(f'\nFAIL: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('\nALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
