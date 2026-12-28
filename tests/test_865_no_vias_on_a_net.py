#!/usr/bin/env python3
"""#865: a net a `.kicad_dru` rule allows no via is routed without one.

    (rule "flat" (constraint disallow via) (condition "A.NetName == 'FLAT*'"))

was read by check_drc alone: every step that lays a via laid it on such a net
as on any other, and said "NOT honoured".

On a two-layer board cut in two by a locked track on F.Cu, from edge to edge,
so that a net with a pad on either side needs two vias:

  1. which nets a rule binds: `via`, `through_via`, a limit of 0 vias, a
     `(layer ...)` clause (a through via stands on every layer), none by a ban
     on micro vias, by one of severity ignore, or by a limit of three;
  2. while a bound net routes, the whole map is shut to its vias, at every
     size of via, and is as it was after it;
  3. route.py: the bound net across the cut stays open and the rule is named
     for it, the one on one side of the cut is joined, the free net across it
     keeps its vias; the same for two nets of a class with a larger clearance,
     which are planned on tables of their own;
  4. route_diff.py: a pair across the cut has vias, a bound one none; nor does
     a bound ground get a return via beside the free pair's;
  5. route_planes.py: no stitching, thermal or return via of a bound ground,
     and no tap of route.py's to its pour;
  6. what lays or moves a via beside a search asks as well: the pads' vias of a
     layer switch, the taps, the gate of new copper;
  7. with KiCad at hand, it finds no item it does not allow on any of them.

    python3 tests/test_865_no_vias_on_a_net.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS, SHIPPED = [], []
FLAT = '(rule "flat" (constraint disallow via) (condition "%s"))\n'
SIZES = ['--track-width', '0.2', '--clearance', '0.2', '--via-size', '0.6', '--via-drill', '0.3']


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def _u(n):
    return f'00000000-0000-4000-8000-{n:012x}'


def board(td, name, dru, pads):
    """A 40 x 24 mm board on two layers, `pads` [(net, x, y, w, h)] each a part
    of its own on F.Cu, with a locked track of the net CUT down the middle. A
    pad 4 mm wide is a part's exposed one, eight pins round it; one of no
    height is drilled. Nets named WIDE are in a class of a larger clearance."""
    nets = ['CUT'] + sorted({p[0] for p in pads} - {'CUT'})
    ids = {n: i + 1 for i, n in enumerate(nets)}
    pads = list(pads) + [('CUT', 20, 0.6, 0.4, 0.4), ('CUT', 20, 23.4, 0.4, 0.4)]

    def pad(i, n, w, h):
        u = 100 + 20 * i
        if h == 0:
            return (f'\t\t(pad "1" thru_hole circle (at 0 0) (size {w} {w}) (drill {w / 2}) (layers "*.Cu" "*.Mask") '
                    f'(net {ids[n]} "{n}") (uuid "{_u(u + 2)}"))\n')
        pins = [(sx * 3, k - 1.5) for sx in (-1, 1) for k in range(4)] if w == 4 else []
        return (f'\t\t(pad "{len(pins) + 1}" smd rect (at 0 0) (size {w} {h}) (layers "F.Cu" "F.Mask") '
                f'(net {ids[n]} "{n}") (uuid "{_u(u + 2)}"))\n'
                + ''.join(f'\t\t(pad "{k + 1}" smd rect (at {x} {y}) (size 0.8 0.4) (layers "F.Cu" "F.Mask") '
                          f'(uuid "{_u(u + 3 + k)}"))\n' for k, (x, y) in enumerate(pins)))
    parts = ''.join(
        f'\t(footprint "t:P" (layer "F.Cu") (uuid "{_u(100 + 20 * i)}") (at {x} {y})\n'
        f'\t\t(property "Reference" "{"U" if w == 4 else "P"}{i}" (at 0 0 0) (layer "F.SilkS") (uuid "{_u(101 + 20 * i)}") '
        f'(effects (font (size 1 1))))\n\t\t(attr {"smd" if h else "through_hole"})\n{pad(i, n, w, h)}\t)\n'
        for i, (n, x, y, w, h) in enumerate(pads))
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(
            '(kicad_pcb\n\t(version 20241229)\n\t(generator "pcbnew")\n\t(generator_version "9.0")\n'
            '\t(general (thickness 1.6) (legacy_teardrops no))\n\t(paper "A4")\n\t(layers (0 "F.Cu" signal) '
            '(2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
            '(25 "Edge.Cuts" user))\n\t(setup (pad_to_mask_clearance 0))\n\t(net 0 "")\n'
            + ''.join(f'\t(net {i} "{n}")\n' for n, i in ids.items()) + parts
            + '\t(gr_rect (start 0 0) (end 40 24) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") '
              f'(uuid "{_u(1)}"))\n'
            + f'\t(segment (start 20 0.6) (end 20 23.4) (width 0.2) (locked yes) (layer "F.Cu") (net 1) '
              f'(uuid "{_u(2)}"))\n)\n')
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.1, 'min_track_width': 0.1, 'min_via_diameter': 0.4, 'min_through_hole_diameter': 0.2,
            'min_copper_edge_clearance': 0.2, 'min_hole_to_hole': 0.2}}}, 'net_settings': {
                'meta': {'version': 4}, 'classes': [{
                    'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3,
                    'diff_pair_width': 0.2, 'diff_pair_gap': 0.2, 'priority': 2147483647}, {
                    'name': 'WIDE', 'clearance': 0.35, 'priority': 0}],
                'netclass_patterns': [{'netclass': 'WIDE', 'pattern': 'WIDE*'}]}}, fh)
    if dru:
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru)
    return run_utils.evidence(path, 'the board')


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def vias(path):
    """{net name: how many vias} on a board."""
    pcb, out = parse(run_utils.evidence(path, "the step's board")), {}
    for v in pcb.vias:
        name = pcb.nets[v.net_id].name
        out[name] = out.get(name, 0) + 1
    return out


def step(td, tool, src, *args):
    """(the board a tool made of `src`, its log, its --json-out where it has one)"""
    out = src[:-len('.kicad_pcb')] + '_out.kicad_pcb'
    more = [] if tool == 'route_planes' else ['--json-out', out + '.json']
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool(tool + '.py'), src, out, *args, *more],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=600, cwd=td)
    log = r.stdout + r.stderr
    if r.returncode or not os.path.isfile(out):
        raise AssertionError(f'BROKEN TEST: {tool} exit {r.returncode}\n{log[-1500:]}')
    SHIPPED.append(out)
    doc = {}
    if os.path.isfile(out + '.json'):
        with open(out + '.json', encoding='utf-8') as fh:
            doc = json.load(fh)
    return out, log, doc


NETS = [('FLAT_A', 5, 4, 1, 1), ('FLAT_A', 35, 4, 1, 1), ('FLAT_B', 5, 8, 1, 1), ('FLAT_B', 15, 8, 1, 1),
        ('FREE', 5, 12, 1, 1), ('FREE', 35, 12, 1, 1)]


# ------------------------------------------------------------------ the checks
def whom_it_binds(td):
    print('1. which nets a rule binds')
    from types import SimpleNamespace
    from design_rules import DesignRules
    try:
        from net_keepouts import derive_via_bans
    except ImportError as e:
        ok('the bans are derived', False, e)
        return
    cond = "(condition \"A.NetName == 'FLAT*'\")"
    both = {'FLAT_A', 'FLAT_B'}
    for tag, dru, want in (
            ('disallow via', f'(rule "r" (constraint disallow via) {cond})', both),
            ('disallow through_via', f'(rule "r" (constraint disallow through_via) {cond})', both),
            ('with tracks, on one layer', f'(rule "r" (layer "B.Cu") (constraint disallow track via) {cond})', both),
            ('a limit of 0 vias', f'(rule "r" (constraint via_count (max 0)) {cond})', both),
            ('a limit of 3 vias', f'(rule "r" (constraint via_count (max 3)) {cond})', set()),
            ('disallow micro_via', f'(rule "r" (constraint disallow micro_via) {cond})', set()),
            ('severity ignore', f'(rule "r" (severity ignore) (constraint disallow via) {cond})', set())):
        path = board(td, 'binds', dru, NETS)
        pcb = parse(path)
        rules = DesignRules.from_project(pcb, path)
        got = set().union(*(k['nets'] for k in derive_via_bans(rules, pcb)), set())
        ok(f'{tag}: {len(want)} net(s)', got == want, got)
        if want:
            ok('... and the report says it is held', rules.rules[0].honoured and not rules.rules[0].router_unhonoured,
               rules.report_lines())
    span = SimpleNamespace(via_span=['F.Cu', 'B.Cu'], via_span_type='micro')
    path = board(td, 'binds', f'(rule "r" (constraint disallow micro_via) {cond})', NETS)
    pcb = parse(path)
    got = derive_via_bans(DesignRules.from_project(pcb, path), pcb, span)
    ok('disallow micro_via where the run lays micro vias: 2 net(s)', got and got[0]['nets'] == both, got)


def the_map(td):
    print('2. the map while a bound net routes')
    import numpy as np
    from design_rules import install_design_rules
    from net_keepouts import attach, stamp
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridRouteConfig
    path = board(td, 'map', FLAT % "A.NetName == 'FLAT*'", NETS)
    pcb = parse(path)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.6, via_drill=0.3)
    with contextlib.redirect_stdout(io.StringIO()):
        attach(pcb, install_design_rules(cfg, path, pcb, net_keepouts=True).net_keepouts)
        ids = {n.name: i for i, n in pcb.nets.items()}
        obs = build_base_obstacle_map(pcb, cfg, [ids['FLAT_A'], ids['FREE']])
    at = [(int(x), int(y)) for x in np.arange(5, 396, 7) for y in np.arange(5, 236, 7)]

    def open_sites():
        rungs = range(obs.rung_count()) if hasattr(obs, 'rung_count') else ()
        return ([sum(not obs.is_via_blocked(x, y) for x, y in at)]
                + [sum(not obs.is_via_blocked_rung(x, y, r) for x, y in at) for r in rungs])
    before = open_sites()
    with stamp(obs, pcb, (ids['FLAT_A'],), cfg):
        during = open_sites()
    ok('sites for a via are open before, at every size', min(before) > 200, before)
    ok('none is open while the net routes', not any(during), during)
    ok('and all are again after it', open_sites() == before, open_sites())
    with stamp(obs, pcb, (ids['FREE'],), cfg):
        ok('a net no rule binds has them all', open_sites() == before, open_sites())


def the_route(td):
    print('3. route.py')
    wide = [('WIDE_FREE', 5, 16, 1, 1), ('WIDE_FREE', 35, 16, 1, 1), ('WIDE_FLAT', 5, 20, 1, 1),
            ('WIDE_FLAT', 15, 20, 1, 1)]
    src = board(td, 'route', FLAT % "A.NetName == 'FLAT*' || A.NetName == 'WIDE_FLAT'", NETS + wide)
    out, log, doc = step(td, 'route', src, '--nets', '*', *SIZES)
    got, pcb = vias(out), parse(out)
    ok('no via on a bound net, two on each free one across the cut', got == {'FREE': 2, 'WIDE_FREE': 2}, got)
    from check_connected import check_net_connectivity

    def whole(name):
        i = next(k for k, n in pcb.nets.items() if n.name == name)
        return check_net_connectivity(i, [s for s in pcb.segments if s.net_id == i], [v for v in pcb.vias if v.net_id == i],
                                      pcb.pads_by_net.get(i, []), [])['connected']
    is_whole = {n: whole(n) for n in ('FREE', 'WIDE_FREE', 'FLAT_B', 'WIDE_FLAT', 'FLAT_A')}
    ok('the free nets and the bound ones on one side are joined, the one across is open',
       list(is_whole.values()) == [True, True, True, True, False], is_whole)
    ok('the run says the rule is held, and names it for the open net',
       "rule 'flat': honoured: 3 of 6 net(s) get no via" in log
       and "rule 'flat' held: 1 open net(s) may have no via: FLAT_A" in log,
       [ln.strip() for ln in log.splitlines() if "'flat'" in ln][:4])
    rows = [r for r in (doc.get('design_rules') or {}).get('held_open') or () if r.get('rule') == 'flat']
    ok('... and in its summary', rows == [{'rule': 'flat', 'kind': 'disallow via', 'nets': ['FLAT_A']}], rows)
    ok('nothing in it says otherwise', 'NOT honoured' not in log and 'RULE GUARD' not in log,
       [ln for ln in log.splitlines() if 'NOT honoured' in ln][:2])


PAIR = [(f'{leg}', x, y, 0.4, 0.3) for leg, y in (('D+', 11.75), ('D-', 12.25)) for x in (5, 35)]
GROUND = [('GND', x, y, 1, 1) for x in (3, 37) for y in (4, 20)]


def the_pairs(td):
    print('4. route_diff.py')
    args = ['--nets', 'D+', 'D-', '--diff-pair-gap', '0.2', *SIZES]
    free, _log, _doc = step(td, 'route_diff', board(td, 'pair0', None, PAIR + GROUND), *args)
    plain = vias(free)
    ok('(a pair across the cut takes vias, ground vias beside them)',
       plain.get('D+', 0) >= 2 and plain.get('D-', 0) >= 2 and plain.get('GND', 0) >= 1, plain)
    out, log, _doc = step(td, 'route_diff', board(td, 'pair1', FLAT % "A.NetName == 'D*'", PAIR + GROUND), *args)
    ok('a bound pair takes none', not {'D+', 'D-'} & set(vias(out)), vias(out))
    ok('... and the rule is named for it', "rule 'flat' held:" in log and 'may have no via: D+, D-' in log,
       [ln.strip() for ln in log.splitlines() if "'flat'" in ln][:4])
    out, _log, _doc = step(td, 'route_diff', board(td, 'pair2', FLAT % "A.NetName == 'GND'", PAIR + GROUND), *args)
    got = vias(out)
    ok('a bound ground gets no return via, the pair its own as before',
       got.get('GND', 0) == 0 and got.get('D+') == plain.get('D+'), got)


def the_planes(td):
    print('5. route_planes.py')
    pads = GROUND + [('GND', 10, 12, 4, 4), ('GND', 30, 12, 1.6, 0), ('FREE', 8, 18, 1, 1), ('FREE', 32, 18, 1, 1)]
    src = board(td, 'plane', None, pads)
    dru = src[:-len('.kicad_pcb')] + '.kicad_dru'
    routed, _log, _doc = step(td, 'route', src, '--nets', 'FREE', *SIZES)
    pour = ['--nets', 'GND', 'GND', '--plane-layers', 'F.Cu', 'B.Cu', *SIZES]
    for what, more, said in (
            ('stitching', ['--stitch-vias', '--stitch-pitch', '4'], "rule 'flat' allows 'GND' no via -- skipped"),
            ('thermal', [], "thermal array did not fit (rule 'flat' allows the net no via)"),
            ('return', ['--add-gnd-vias', '--gnd-via-distance', '3'], None)):
        got = []
        for rule in ('', FLAT % "A.NetName == 'GND'"):
            shaped = os.path.join(td, f'{what}_{"ruled" if rule else "free"}.kicad_pcb')
            run_utils.check([sys.executable, run_utils.tool('copy_board.py'), routed, shaped], accept=True)
            if rule:
                with open(shaped[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
                    fh.write('(version 1)\n' + rule)
            args = pour if what != 'thermal' else ['--nets', 'GND', '--plane-layers', 'B.Cu', *SIZES]
            out, log, _doc = step(td, 'route_planes', shaped, *args, *more)
            got.append((vias(out).get('GND', 0), log))
        ok(f'{what} vias: some, and none of a bound ground', got[0][0] > 0 == got[1][0], [g[0] for g in got])
        ok('... and the step says why', said is None or said in got[1][1],
           [ln.strip() for ln in got[1][1].splitlines() if "'flat'" in ln][:4])
    # ...and the taps to a pour under the pads, the plane finalize and the welds, all of them route.py's
    got = []
    for name in ('thermal_free', 'thermal_ruled'):
        poured = os.path.join(td, name + '_out.kicad_pcb')
        out, _log, _doc = step(td, 'route', poured, '--nets', 'GND', *SIZES)
        got.append(vias(out).get('GND', 0) - vias(poured).get('GND', 0))
    ok('taps to a pour: some, and none of a bound ground', got[0] > 0 == got[1], got)


def the_others(td):
    print('6. what lays a via beside a search')
    from check_drc import copper_keepout_gate
    from design_rules import install_design_rules
    from kicad_parser import Via
    from layer_swap_optimization import _bare_pad_pair_vias_fit
    from net_keepouts import attach, via_site_filter
    from routing_config import GridRouteConfig
    path = board(td, 'other', FLAT % "A.NetName == 'FLAT*'", NETS)
    pcb = parse(path)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.6, via_drill=0.3)
    with contextlib.redirect_stdout(io.StringIO()):
        attach(pcb, install_design_rules(cfg, path, pcb, net_keepouts=True).net_keepouts)
    ids = {n.name: i for i, n in pcb.nets.items()}

    def via(net):
        return Via(x=10.0, y=16.0, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=ids[net])
    for net, may in (('FLAT_A', False), ('FREE', True)):
        fits, why = _bare_pad_pair_vias_fit(pcb, [via(net)], cfg)
        ok(f'{net}: a layer switch {"may" if may else "may not"} give its pad a via',
           fits == may and (may or "rule 'flat' allows FLAT_A no via" in why), (fits, why))
        site = via_site_filter(pcb, ids[net], 0.6)
        ok(f'{net}: a tap has {"sites" if may else "no site"}', (site is None or site(10.0, 16.0)) == may)
        gate = copper_keepout_gate(pcb)
        why = gate(vias=[via(net)]) if gate else ''
        ok(f'{net}: the gate of new copper {"lets it stand" if may else "names the rule"}',
           not why if may else "rule 'flat' allows FLAT_A no via" in why, why)
    # a fan-out in the plugin works on the board object earlier runs worked on: it holds the rules of the file as it
    # is now, not what a run before it left there, and leaves that as it was
    from net_keepouts import no_vias_held, via_ban_rule
    with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n' + FLAT % "A.NetName == 'FREE'")
    with no_vias_held(pcb):
        during = [via_ban_rule(pcb, ids[n]) for n in ('FREE', 'FLAT_A')]
    ok('a fan-out holds the ban of the rules file as it is now', during == ['flat', None], during)
    after = [via_ban_rule(pcb, ids[n]) for n in ('FREE', 'FLAT_A')]
    ok('... and leaves the board as it found it', after == [None, 'flat'], after)


def beside_kicad():
    print('7. KiCad on every board above')
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('  (no kicad-cli: not asked)')
        return
    for path in SHIPPED:
        if not os.path.isfile(path[:-len('.kicad_pcb')] + '.kicad_dru'):
            continue
        rep = path + '.drc.json'
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, path], capture_output=True)
        with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
            n = sum(1 for v in json.load(fh)['violations'] if v['type'] in ('items_not_allowed', 'too_many_vias'))
        ok(f'{os.path.basename(path)}: no item it does not allow', n == 0, n)


def main():
    with tempfile.TemporaryDirectory() as td:
        whom_it_binds(td)
        the_map(td)
        the_route(td)
        the_pairs(td)
        the_planes(td)
        the_others(td)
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
