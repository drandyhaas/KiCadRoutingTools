#!/usr/bin/env python3
"""#865: a `.kicad_dru` hole_to_hole rule is held by every step that lays a via.

    (rule "two nets" (constraint hole_to_hole (min 0.5mm)) (condition "A.Net != B.Net"))
    (rule "one net" (constraint hole_to_hole (min 0.254mm))
      (condition "A.Type == 'Via' && B.Type == A.Type && A.Net == B.Net"))

is in the rule file most boards for a common fab carry. No step but the bus
step read it: vias stood at Board Setup's distance, 0.2 or 0.25 mm. The steps
hold it by ONE number for the board, the most the rules ask of any via, raised
where each reads the rules; two vias of one net keep their own.

  1. what the rules ask of any via: the last that binds a pair decides; the
     holes of pads count where the board has them; a rule that names a net, a
     class or a part is passed over;
  2. the config every routing engine reads: raised once, the same when read
     again, or by a step of a step; what is reported as held, and what is not;
  3. route.py on nets side by side, each with two vias: 0.5 mm between the holes
     of two nets with the rules, less without them, all joined both times; what
     the project declares is not raised;
  4. a fan-out and the plane step the same; the KiCad oracle and the clearance
     step read the same number;
  5. two vias of one net, 0.3 mm apart, are not merged into one where the rules
     let them stand;
  6. with KiCad at hand, it finds no two holes too near on any board of the above.

    python3 tests/test_865_hole_spacing_held.py
"""
import contextlib
import io
import itertools
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import run_utils  # noqa: E402
import test_865_no_vias_on_a_net as base  # noqa: E402
from test_865_no_vias_on_a_net import FAILS, ok, parse, step  # noqa: E402

RULE = '(rule "%s" (constraint hole_to_hole (min %smm)) (condition "%s"))\n'
ONE_NET = "A.Type == 'Via' && B.Type == A.Type && A.Net == B.Net"
TWO = RULE % ('two nets', '0.5', 'A.Net != B.Net')
FAB = TWO + RULE % ('one net', '0.254', ONE_NET)
#: a drill 0.3 mm wide with little copper round it: 0.6 mm between two vias' centres is all the copper asks
SIZES = ['--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.45', '--via-drill', '0.3']
ROWS = 8
SIDE_BY_SIDE = [(f'N{k}', x, 6 + 0.6 * k, 0.8, 0.3) for k in range(ROWS) for x in (17, 23)]


def board(td, name, dru, pads=SIDE_BY_SIDE, **kw):
    return base.board(td, name, dru, pads, **kw)


def spacings(pcb, vias=None):
    """(the least distance between the holes of two vias of two nets, of one net)"""
    least = {False: 9.0, True: 9.0}
    for a, b in itertools.combinations(pcb.vias if vias is None else vias, 2):
        gap = math.hypot(a.x - b.x, a.y - b.y) - (a.drill + b.drill) / 2
        if gap > -0.05:             # (one place, two records: the same hole)
            least[a.net_id == b.net_id] = min(least[a.net_id == b.net_id], gap)
    return least[False], least[True]


def installed(path, keeps=0.25, **kw):
    from kicad_dru import install_layer_clearances
    from routing_config import GridRouteConfig
    import design_rules
    design_rules._ANNOUNCED.clear()
    cfg, said = GridRouteConfig(layers=['F.Cu', 'B.Cu'], hole_to_hole_clearance=keeps, **kw), io.StringIO()
    with contextlib.redirect_stdout(said):
        install_layer_clearances(cfg, None, path, parse(path), net_keepouts=True)
    return cfg, [ln.strip() for ln in said.getvalue().splitlines() if '.kicad_dru rule' in ln]


# ------------------------------------------------------------------ the checks
def what_they_ask(td):
    print('1. what the rules ask of any via')
    from design_rules import DesignRules
    drilled = [('N1', 5, 5, 1.6, 0), ('N2', 9, 5, 1.6, 0)]
    pad = "A.Type == 'Via' && B.Type == 'Pad'"
    for tag, dru, pads, want in (
            ('two nets 0.5, one net 0.254', FAB, SIDE_BY_SIDE, (0.5, 0.254)),
            ('the same, of the outer layers: KiCad reads no layer of them',
             FAB.replace('(constraint', '(layer outer) (constraint'), SIDE_BY_SIDE, (0.5, 0.254)),
            ('two nets alone', TWO, SIDE_BY_SIDE, (0.5, None)),
            ('any two holes', '(rule "all" (constraint hole_to_hole (min 0.4mm)))', SIDE_BY_SIDE, (0.4, 0.4)),
            ('any two at 0.5, then two vias at 0.3', '(rule "all" (constraint hole_to_hole (min 0.5mm)))\n'
             + RULE % ('vias', '0.3', "A.Type == 'Via' && B.Type == 'Via'"), SIDE_BY_SIDE, (0.3, 0.3)),
            ('... on a board with drilled pads', '(rule "all" (constraint hole_to_hole (min 0.5mm)))\n'
             + RULE % ('vias', '0.3', "A.Type == 'Via' && B.Type == 'Via'"), drilled, (0.5, 0.3)),
            ('a via and a pad, no pad drilled', RULE % ('pads', '0.45', pad), SIDE_BY_SIDE, (0.0, None)),
            ('... with drilled pads', RULE % ('pads', '0.45', pad), drilled, (0.45, None)),
            ('one net at less than a fab drills', RULE % ('one', '0.05', ONE_NET), SIDE_BY_SIDE, (0.05, 0.2)),
            ('a micro via, which no step lays unasked', RULE % ('micro', '0.5', "A.Via_Type == 'Micro'"),
             SIDE_BY_SIDE, (0.0, None)),
            ('the vias of a net', RULE % ('named', '0.5', "A.NetName == 'N1'"), SIDE_BY_SIDE, (0.0, None)),
            ('the vias of a class', RULE % ('named', '0.5', "A.NetClass == 'WIDE'"), SIDE_BY_SIDE, (0.0, None)),
            ('the holes of a part', RULE % ('named', '0.5', "A.memberOfFootprint('P1')"), drilled, (0.0, None)),
            ('severity ignore', FAB.replace('(constraint', '(severity ignore) (constraint'), SIDE_BY_SIDE, (0.0, None))):
        path = board(td, 'asks', dru, pads)
        rules = DesignRules.from_project(parse(path), path)
        got = rules.hole_spacings(parse(path))[:2] if hasattr(rules, 'hole_spacings') else None
        ok(f'{tag}: {want}', got == want, got)


def the_config(td):
    print('2. the number every engine reads')
    path = board(td, 'config', FAB)
    try:
        from routing_config import own_net_hole_spacing
    except ImportError:
        own_net_hole_spacing = lambda cfg: cfg.hole_to_hole_clearance       # noqa: E731
    cfg, said = installed(path)
    ok('raised to the most they ask, two vias of one net at theirs',
       (cfg.hole_to_hole_clearance, own_net_hole_spacing(cfg)) == (0.5, 0.254),
       (cfg.hole_to_hole_clearance, own_net_hole_spacing(cfg)))
    ok('... and both said to be held', len(said) == 2 and all(
        'keeps 0.5 mm from every other, 0.254 mm from a via\'s of its own net' in ln for ln in said), said)
    from design_rules import held_open_rows
    pcb = parse(path)
    ok('a net left open is named with the rule that kept its vias off, not with the one that let two of its own stand',
       [(r['rule'], r['kind'], r['min'], r['nets']) for r in held_open_rows(cfg, pcb, [1], echo=False)]
       == [('two nets', 'hole_to_hole', 0.5, [pcb.nets[1].name])], held_open_rows(cfg, pcb, [1], echo=False))
    of_it, _s = installed(path, keeps=cfg.hole_to_hole_clearance)
    ok('a step of that step, given its number: the same two',
       (of_it.hole_to_hole_clearance, own_net_hole_spacing(of_it)) == (0.5, 0.254),
       (of_it.hole_to_hole_clearance, own_net_hole_spacing(of_it)))
    more, _s = installed(path, keeps=0.6)
    ok('a run that keeps more is not lowered', more.hole_to_hole_clearance == 0.6, more.hole_to_hole_clearance)
    plain, said = installed(board(td, 'plain', None))
    ok('a board without such a rule: as given', (plain.hole_to_hole_clearance, own_net_hole_spacing(plain), said)
       == (0.25, 0.25, []) and getattr(plain, 'hole_to_hole_own_net', None) is None, (plain.hole_to_hole_clearance, said))
    cfg, said = installed(board(td, 'named', FAB + RULE % ('named', '0.7', "A.NetClass == 'WIDE'"),
                                SIDE_BY_SIDE + [('WIDE_A', 5, 20, 1, 1), ('WIDE_A', 9, 20, 1, 1)]))
    ok('a rule that names a class is not held, and named', cfg.hole_to_hole_clearance == 0.5 and any(
        "'named': NOT honoured (hole_to_hole min 0.7 mm: this step keeps the holes of its vias 0.5 mm" in ln
        for ln in said), said)


def the_steps(td):
    print('3. route.py')
    near = {}
    for name, dru in (('without', None), ('with', FAB)):
        out, _log, doc = step(td, 'route', board(td, 'route_' + name, dru), '--nets', '*', *SIZES)
        pcb = parse(out)
        near[name] = spacings(pcb)[0]
        n = sum(1 for v in pcb.vias)
        ok(f'{name} the rules: every net joined, by two vias', n >= 2 * ROWS and not doc.get('failed'), (n, doc.get('failed')))
        with open(out[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as fh:
            least = json.load(fh)['board']['design_settings']['rules'].get('min_hole_to_hole')
        ok('... and the project keeps its own minimum', least <= 0.25, least)
    ok('the holes of two nets stand nearer than 0.5 mm without them', near['without'] < 0.49, near)
    ok('... and nowhere with them', near['with'] >= 0.5 - 1e-6, near)


def the_others(td):
    print('4. the steps that carry the number beside a config')
    import fixture_rule_area_bga as fx
    from test_2291_fanout_rule_report import bga, fan
    pitch, fx.PITCH = fx.PITCH, 0.65
    try:
        for name, dru, held in (('without', '', False), ('with', FAB, True)):
            path = bga(td, 'fan_' + name, dru)
            with open(path[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as fh:
                least = json.load(fh)['board']['design_settings']['rules'].get('min_hole_to_hole')
            import bga_fanout
            run, = fan(path, escape_method='underpad', plane_drop='off', via_size=0.45, via_drill=0.2)
            gap = min((math.hypot(a['x'] - b['x'], a['y'] - b['y']) - (a['drill'] + b['drill']) / 2
                       for a, b in itertools.combinations(run.vias, 2)), default=9.0)
            ok(f"a fan-out at a pitch of 0.65 mm, {name} the rules: {'0.5 mm or more' if held else 'nearer'}",
               len(run.vias) > 4 and (gap >= 0.5 - 1e-6) == held, (len(run.vias), round(gap, 3)))
            from list_nets import hole_floor_used
            used = hole_floor_used(bga_fanout.LAST_HOLE_TO_HOLE)
            ok('... and it records what the board declares', used is not None and used <= max(0.25, least or 0.0), used)
    finally:
        fx.PITCH = pitch
    # (a ground beside the cut, where the others' vias stand, tapped to a pour under it; and the return vias of two
    # nets whose neighbours are away)
    grounds = [('GND', 19.3, 7.8, 0.4, 0.3)] + [('GND', x, 12, 1.6, 0) for x in (10, 30)]
    for what, others, steps in (
            ('a tap', [p for p in SIDE_BY_SIDE if p[0] != 'N3'], (
                ('route_planes', '--nets', 'GND', '--plane-layers', 'B.Cu'), ('route', '--nets', 'GND'))),
            ('a return via', [p for p in SIDE_BY_SIDE if p[0] in ('N0', 'N7')], (
                ('route_planes', '--nets', 'GND', 'GND', '--plane-layers', 'F.Cu', 'B.Cu', '--add-gnd-vias'),))):
        near = {}
        for name, dru in (('without', None), ('with', FAB)):
            at = step(td, 'route', board(td, f'{what.split()[-1]}_{name}', dru, others + grounds), '--nets', 'N*',
                      *SIZES)[0]
            for tool, *args in steps:
                at = step(td, tool, at, *args, *SIZES)[0]
            pcb = parse(at)
            laid = [v for v in pcb.vias if pcb.nets[v.net_id].name == 'GND']
            near[name] = min((math.hypot(a.x - b.x, a.y - b.y) - (a.drill + b.drill) / 2
                              for a in laid for b in pcb.vias if b.net_id != a.net_id), default=None)
        ok(f"{what} of the ground: nearer than 0.5 mm to another net's hole without the rules, not with them",
           None not in near.values() and near['without'] < 0.49 and near['with'] >= 0.5 - 1e-6, near)

    import kicad_oracle
    import plane_region_connector
    from routing_config import GridRouteConfig
    path, seen = board(td, 'oracle', FAB), []

    def stop(*_a, **k):
        seen.append(k['config'].hole_to_hole_clearance)
        raise RuntimeError('seen')
    was = kicad_oracle.kicad_unconnected, plane_region_connector.build_base_obstacles
    import kicad_exact_fill
    was_x = kicad_exact_fill.exact_unconnected
    link = [('N0', (17.0, 6.0, 'F.Cu', 'pad'), (23.0, 6.0, 'F.Cu', 'pad'))]
    kicad_exact_fill.exact_unconnected = lambda *a, **k: link
    kicad_oracle.kicad_unconnected = lambda *a, **k: link
    plane_region_connector.build_base_obstacles = stop
    try:
        for rules in (False, True):
            cfg = GridRouteConfig(clearance=0.15, via_size=0.45, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
            with contextlib.redirect_stdout(io.StringIO()), contextlib.suppress(RuntimeError):
                if rules:
                    from kicad_dru import install_layer_clearances
                    install_layer_clearances(cfg, None, path, None)
                kicad_oracle.oracle_reconnect(path, ['N0'], cfg, track_via_clearance=0.15, hole_to_hole_clearance=0.25,
                                              max_rounds=1, project_from=path)
    finally:
        kicad_oracle.kicad_unconnected, plane_region_connector.build_base_obstacles = was
        kicad_exact_fill.exact_unconnected = was_x
    ok("the KiCad oracle, its caller's config with the rules or without", seen == [0.5, 0.5], seen)

    from placement.fanout_clearance import resolve_drill_floors
    ok("the clearance step's move of a via", resolve_drill_floors(parse(path))[0] == 0.5,
       resolve_drill_floors(parse(path)))


def one_net(td):
    print('5. two vias of one net')
    from kicad_parser import Via
    from pcb_modification import merge_close_same_net_vias
    from design_rules import board_hole_spacings
    for k, (name, dru, stays) in enumerate((('a rule lets them stand 0.254 mm apart', FAB, True),
                                            ('no rule, 0.5 mm asked', None, False))):
        pcb = parse(board(td, f'one_{k}', dru))
        nid = next(i for i, n in pcb.nets.items() if n.name == 'N0')
        pcb.vias.append(Via(x=10.0, y=16.0, size=0.45, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=nid))
        new = [dict(x=10.6, y=16.0, size=0.45, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=nid)]
        segs = [dict(start=(10.6, 16.0), end=(12.0, 16.0), width=0.15, layer='F.Cu', net_id=nid)]
        with contextlib.redirect_stdout(io.StringIO()):
            merged = merge_close_same_net_vias(new, segs, pcb, 0.5, own_net=board_hole_spacings(pcb, 0.5)[1])
        ok(f'0.3 mm apart, {name}: {"both stay" if stays else "one via"}', (merged == 0) == stays, merged)


def beside_kicad():
    print('6. KiCad on every board above that has the rules')
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('  (no kicad-cli: not asked)')
        return
    for path in base.SHIPPED:
        if not os.path.isfile(path[:-len('.kicad_pcb')] + '.kicad_dru'):
            continue
        rep = path + '.drc.json'
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, path], capture_output=True)
        with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
            n = sum(1 for v in json.load(fh)['violations'] if v['type'] in ('hole_to_hole', 'hole_near_hole'))
        ok(f'{os.path.basename(path)}: no two holes too near', n == 0, n)


def main():
    with tempfile.TemporaryDirectory() as td:
        for part in (what_they_ask, the_config, the_steps, the_others, one_net):
            part(td)
        beside_kicad()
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
