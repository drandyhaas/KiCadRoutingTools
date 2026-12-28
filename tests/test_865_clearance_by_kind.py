#!/usr/bin/env python3
"""#865: a clearance rule between two KINDS of items is held and graded, as fab rule files spell it.

    (rule "Pad to Track clearance" (constraint clearance (min 0.2mm)) (condition "A.isPlated() && B.Type == 'track'"))
    (rule "Track spacing, outer" (layer outer) (constraint clearance (min 0.127mm))
      (condition "A.Type == 'track' && B.Type == A.Type"))

stand in the rule files most used for a common fab. The channel that holds a
clearance rule pair by pair (#1491) read a type only against a word, and no
isPlated() at all: the steps routed past such a rule and check_drc named it NOT
GRADED, where KiCad found twenty violations on a small board.

  1. a board with every two kinds of items 0.15 mm apart: what each spelling
     binds, by KiCad where it is at hand, and check_drc the same;
  2. route.py between two rows of plated pads: 0.2 mm from them with the rule,
     nearer without it, all joined both times; KiCad finds nothing;
  3. the joint plan of a run's nets holds such a rule: it plans them all, a via
     and a pad stand off the tracks by the rule and two tracks by the class, where
     it used to leave every net out; so with a track_width minimum above the run's
     track; a net of a rule of its own it leaves out still;
  4. the run's maps hold two tracks at what two tracks are asked, not at what a
     via and a track are;
  5. where a hole_clearance rule holds a via's hole farther from a track than its
     ring stands, the plan finds its ways so for a via of the fab floor's size too:
     it found them by the ring, and its own check of them as drawn left them out;
  6. a supply's pads, given their vias by the plan, are tapped at the width a
     track_width rule asks, as the nets' routes are drawn: not at the run's track;
  7. pull_straight.py draws no track nearer to a pad than such a rule asks.

    python3 tests/test_865_clearance_by_kind.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
RULE = '(rule "far" %s(constraint clearance (min 0.2mm)) (condition "%s"))'
GAP = 0.15                      # (the class's clearance is 0.1)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


#: the kinds of items: how far each reaches to its side, as they are drawn below
HALF = {'track': 0.1, 'via': 0.3, 'plated': 0.6, 'smd': 0.4}
KINDS = list(HALF)
PAIRS = [(a, b) for i, a in enumerate(KINDS) for b in KINDS[i:]]
#: a condition -> the pairs of kinds it binds
TABLE = {
    "A.isPlated() && B.Type == 'track'": {'track-via', 'plated-track'},
    "A.isPlated() && B.Type == 'track' && A.Net != B.Net": {'track-via', 'plated-track'},
    "A.Type == 'track' && B.Type == A.Type": {'track-track'},
    "A.Type == 'pad' && B.Type == A.Type && A.Net != B.Net": {'plated-plated', 'plated-smd', 'smd-smd'},
    "A.isPlated() && B.isPlated() && A.Type == B.Type && A.Type == 'Pad' && A.Pad_Type == 'Through-hole'": {'plated-plated'},
    "A.Type == 'pad' && !A.isPlated() && B.Type == 'track'": {'smd-track'},
    "A.Type == 'pad' && B.Type == 'track'": {'plated-track', 'smd-track'},
}


def write(path, dru, segments=(), vias=(), pads=(), pour=''):
    """A board of 40 x 40 mm, 0.1 mm between two nets by its class. `pads`: (x, y, plated or smd or -- on the back -- under, its
    size, net), each a part. `pour`: the net C poured on that layer."""
    def pad(k, x, y, kind, size, net):
        side = 'B' if kind == 'under' else 'F'
        copper = (f'thru_hole circle (at 0 0) (size {size} {size}) (drill 0.7) (layers "*.Cu" "*.Mask")' if kind == 'plated' else
                  f'smd rect (at 0 0) (size {size} {size}) (layers "{side}.Cu" "{side}.Mask")')
        return (f'  (footprint "t:P" (layer "F.Cu") (at {x} {y}) (property "Reference" "P{k}" (at 0 0 0) (layer "F.Fab") (hide yes)\n'
                f'    (effects (font (size 1 1) (thickness 0.15)))) (attr {"through_hole" if kind == "plated" else "smd"})\n'
                f'    (pad "1" {copper} (net {net} "{"ABC"[net - 1] if net else ""}")))\n')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")\n  (general (thickness 1.6))\n  (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))\n'
                 '  (net 0 "") (net 1 "A") (net 2 "B") (net 3 "C")\n'
                 '  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))\n'
                 + ''.join(f'  (segment (start {x0} {y0}) (end {x1} {y1}) (width {w}) (layer "F.Cu") (net {n}))\n'
                           for x0, y0, x1, y1, w, n in segments)
                 + ''.join(f'  (via (at {x} {y}) (size {d}) (drill {h}) (layers "F.Cu" "B.Cu") (net {n}))\n' for x, y, d, h, n in vias)
                 + ''.join(pad(k, *p) for k, p in enumerate(pads))
                 + (f'  (zone (net 3) (net_name "C") (layer "{pour}") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2)\n'
                    '    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 39) (xy 1 39))))\n'
                    if pour else '') + ')\n')
    least = dict.fromkeys(('min_clearance', 'min_track_width', 'min_via_diameter', 'min_via_annular_width', 'min_through_hole_diameter',
                           'min_hole_to_hole', 'min_hole_clearance', 'min_copper_edge_clearance'), 0.0)
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': least, 'rule_severities': {'solder_mask_bridge': 'ignore'}}}, 'net_settings': {
            'meta': {'version': 3}, 'classes': [dict(name='Default', clearance=0.1, track_width=0.2, via_diameter=0.6, via_drill=0.3)]}}, fh)
    if dru:
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru + '\n')
    return run_utils.evidence(path, 'the board')


def the_board(path, dru):
    """Every two kinds side by side, GAP apart, 3 mm from the next two."""
    segs, vias, pads = [], [], []

    def put(kind, x, y, net):
        if kind == 'track':
            segs.append((x, y - 1.0, x, y + 1.0, 0.2, net))
        elif kind == 'via':
            vias.append((x, y, 0.6, 0.3, net))
        else:
            pads.append((x, y, kind, 2 * HALF[kind], net))
    for k, (a, b) in enumerate(PAIRS):
        x, y = 4 + 6 * (k % 5), 5 + 6 * (k // 5)
        put(a, x, y, 1)
        put(b, x + HALF[a] + GAP + HALF[b], y, 2)
    return write(path, dru, segs, vias, pads)


def by_kicad(cli, path):
    """The pairs of kinds KiCad reports by the rule. (A track's or a via's first finding of a layer is its only one, so
    no item stands near two others.)"""
    rep = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, path], capture_output=True)
    with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
        rows = [v for v in json.load(fh)['violations'] if v['type'] == 'clearance' and "'far'" in v['description']]

    def kind(words):
        return ('track' if words.startswith('Track') else 'via' if words.startswith('Via') else
                'plated' if words.startswith('PTH') else 'smd')
    return {'-'.join(sorted(kind(i['description']) for i in v['items'][:2])) for v in rows}


def by_check_drc(path):
    """The same by check_drc.py, from where the pair stands."""
    out = path + '.ours.json'
    subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), path, '--clearance-margin-mm', '0.0005',
                    '--json', out], capture_output=True)
    with open(run_utils.evidence(out, "check_drc's report"), encoding='utf-8') as fh:
        rows = json.load(fh)['items']
    got = set()
    for v in rows:
        if v.get('required_mm') != 0.2 and '0.2' not in str(v.get('required_mm')):
            continue
        where = next((v[k] for k in ('pad_loc', 'loc1', 'seg_loc', 'closest_pt', 'via_loc', 'pad1_loc', 'loc') if v.get(k)), None)
        k = min(range(len(PAIRS)), key=lambda q: abs(4 + 6 * (q % 5) + 0.7 - where[0]) + abs(5 + 6 * (q // 5) - where[1]))
        got.add('-'.join(sorted(PAIRS[k])))
    return got


def the_grade(td):
    print('1. what a condition binds')
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('  (no kicad-cli: the table alone)')
    for k, (cond, binds) in enumerate(TABLE.items()):
        for clause in ('', '(layer outer) '):
            path = the_board(os.path.join(td, f'b{k}{"l" if clause else ""}.kicad_pcb'), RULE % (clause, cond))
            if cli:
                got = by_kicad(cli, path)
                ok(f'KiCad: {clause}{cond}', got == binds, (got, binds))
            got = by_check_drc(path)
            ok('... check_drc the same', got == binds, (got, binds))


def the_route(td):
    print('2. route.py')
    from kicad_parser import parse_kicad_pcb
    from geometry_utils import point_to_segment_distance
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    near = {}
    for name, dru in (('without', None), ('with', RULE % ('', "A.isPlated() && B.Type == 'track'"))):
        path = os.path.join(td, f'r_{name}.kicad_pcb')
        # (a net's way between two rows of plated pads with 0.7 mm of room, from and to a pad nearer to one row)
        rows = [(x, y, 'plated', 1.2, 3) for y in (19.05, 20.95) for x in range(12, 30, 2)]
        ends = [(x, y, 'smd', 0.4, n) for n, y in ((1, 19.75), (2, 20.25)) for x in (8, 32)]
        write(path, dru, pads=rows + ends)
        out = os.path.join(td, f'r_{name}_out.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), run_utils.evidence(path, 'the board'), out,
                            '--nets', 'A', 'B', '--layers', 'F.Cu', '--track-width', '0.2', '--clearance', '0.1', '--grid-step', '0.05',
                            '--json-out', out + '.json'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        with open(run_utils.evidence(out + '.json', "the run's record"), encoding='utf-8') as fh:
            ok(f'{name} the rule: both nets joined', not json.load(fh).get('failed'), r.stdout[-300:])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        near[name] = min(point_to_segment_distance(p.global_x, p.global_y, s.start_x, s.start_y, s.end_x, s.end_y)
                         - 0.6 - s.width / 2 for f in pcb.footprints.values() for p in f.pads if p.drill for s in pcb.segments)
        if cli and dru:
            ok('... and KiCad finds nothing', not by_kicad(cli, out), by_kicad(cli, out))
    ok('0.2 mm from the plated pads with it, nearer without', near['without'] < 0.19 < 0.2 - 1e-4 <= near['with'], near)


def the_plan(td):
    print('3. the joint plan')
    from kicad_parser import parse_kicad_pcb
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance
    from kicad_oracle import find_kicad_cli
    import test_865_no_vias_on_a_net as cut
    cli = find_kicad_cli(warn=False)
    # (eight nets across a track that cuts the board in two on their layer, 0.5 mm apart: two vias each)
    nets, near = [(f'N{k}', x, 6 + 0.5 * k, 0.8, 0.25) for k in range(8) for x in (17, 23)], {}
    sizes = ['--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.45', '--via-drill', '0.3']
    far = '(rule "far" (constraint clearance (min 0.25mm)) (condition "%s"))'
    for k, (name, dru, planned) in enumerate((
            ('no rule', None, 8), ('a plated pad or a via and a track', far % "A.isPlated() && B.Type == 'track'", 8),
            ('a pad and a track', far % "A.Type == 'pad' && B.Type == 'track'", 8),
            ('one net and all others', far % "A.NetName == 'N3'", 7),
            ('two tracks', far % "A.Type == 'track' && B.Type == A.Type", 8),
            ('a wider track', '(rule "far" (constraint track_width (min 0.2mm)))', 8),
            ('a wider track in front', '(rule "far" (layer "F.Cu") (constraint track_width (min 0.2mm)))', 8),
            ('a wider track of one net', '(rule "far" (constraint track_width (min 0.2mm)) (condition "A.NetName == \'N3\'"))', 7))):
        out, log, doc = cut.step(td, 'route', cut.board(td, f'plan_{k}', dru, nets), '--nets', 'N*', *sizes)
        got = re.search(r'Plan: (\d+) of (\d+) net', log)
        ok(f'{name}: {planned} nets planned, all eight joined', got and int(got.group(2)) == planned and not doc.get('failed'),
           (got and got.group(0), doc.get('failed')))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        mine = [s for s in pcb.segments if pcb.nets[s.net_id].name != 'CUT']
        of_two = min(segment_to_segment_distance(a.start_x, a.start_y, a.end_x, a.end_y, b.start_x, b.start_y, b.end_x, b.end_y)
                     - (a.width + b.width) / 2 for i, a in enumerate(mine) for b in mine[:i] if a.net_id != b.net_id and a.layer == b.layer)
        of_a_via = min(point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) - v.size / 2 - s.width / 2
                       for v in pcb.vias for s in pcb.segments if s.net_id != v.net_id)
        near[name] = round(of_a_via, 4), round(of_two, 4)
        if cli and dru:
            rep = out + '.drc.json'
            subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error', '-o', rep, out], capture_output=True)
            with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
                n = sum(v['type'] in ('clearance', 'track_width') for v in json.load(fh)['violations'])
            ok('... and KiCad finds nothing', n == 0, n)
    a_via, no_rule = near['a plated pad or a via and a track'], near['no rule']
    ok('a via stands 0.25 mm from the tracks by the rule, nearer without', no_rule[0] < 0.24 and a_via[0] >= 0.25 - 1e-6, near)


def the_maps(td):
    print("4. the run's maps")
    import copy
    from kicad_dru import install_layer_clearances, install_track_clearances
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    plated = RULE % ('', "A.isPlated() && B.Type == 'track'")
    tracks = '(rule "%s" %s(constraint clearance (min %smm)) (condition "A.Type == \'track\' && B.Type == A.Type"))'
    for tag, dru, want in (
            ('a via and a track 0.2 mm', plated, {'F.Cu': (0.2, 0.1), 'B.Cu': (0.2, 0.1)}),
            ('... and two tracks of the front 0.15', plated + tracks % ('front', '(layer "F.Cu") ', '0.15'),
             {'F.Cu': (0.2, 0.15), 'B.Cu': (0.2, 0.1)}),
            ('two tracks alone 0.15', tracks % ('all', '', '0.15'), {'F.Cu': (0.15, 0.15), 'B.Cu': (0.15, 0.15)})):
        path = the_board(os.path.join(td, 'maps.kicad_pcb'), dru)
        cfg = GridRouteConfig(clearance=0.1, layers=['F.Cu', 'B.Cu'])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            install_layer_clearances(cfg, None, path, pcb)
            install_track_clearances(cfg, None, path, pcb, routed_net_ids=[1, 2])
        got = {}
        for layer in cfg.layers:
            its = copy.deepcopy(cfg).layer_clearance(layer, cfg.obstacle_clearance(2), 2)
            got[layer] = round(float(its), 4), round(cfg.track_obstacle_clearance(2, its), 4)
        ok(f"{tag}: (another net's track from a via, from a track) {want}", got == want, got)


def the_hole(td):
    print("5. a small via's own hole")
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    # (a room 1 mm wide between pads, for no via but the fab floor's: a net goes along it, and one of a pad in it to the back)
    walls = [(x + 0.5, y, 'smd', 1.0, 3) for y in (19.5, 21.5) for x in range(12, 28)] + [(x, 20.5, 'smd', 1.0, 3) for x in (11.5, 28.5)]
    ends = [(13, 20.7, 'smd', 0.2, 2), (27, 20.7, 'smd', 0.2, 2), (20, 20.3, 'smd', 0.2, 1), (24, 20.3, 'under', 0.2, 1)]
    rule = '(rule "far" (constraint hole_clearance (min 0.33mm)) (condition "A.isPlated() && B.Type == \'track\' && A.Net != B.Net"))'
    path = write(os.path.join(td, 'hole.kicad_pcb'), rule, pads=walls + ends)
    out = os.path.join(td, 'hole_out.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), path, out, '--nets', 'A', 'B', '--layers', 'F.Cu', 'B.Cu',
                        '--track-width', '0.127', '--clearance', '0.1', '--via-size', '1.0', '--via-drill', '0.5', '--grid-step', '0.1',
                        '--json-out', out + '.json'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    with open(run_utils.evidence(out + '.json', "the run's record"), encoding='utf-8') as fh:
        ok('both nets joined', not json.load(fh).get('failed'), r.stdout[-300:])
    got = re.search(r'Plan: (\d+) of (\d+) net.*', r.stdout)
    ok('... both by the plan', got and got.group(1, 2) == ('2', '2'), got and got.group(0))
    if cli:
        rep = out + '.drc.json'
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error', '-o', rep, out], capture_output=True)
        with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
            rows = [v['description'] for v in json.load(fh)['violations'] if v['type'] in ('hole_clearance', 'clearance')]
        ok('... and KiCad finds nothing', not rows, rows)


def the_tap(td):
    print("6. a supply's pads")
    from kicad_parser import parse_kicad_pcb
    for name, dru, least in (('no rule', None, 0.15), ('a rule', '(rule "far" (constraint track_width (min 0.2mm)))', 0.2)):
        # (each of the supply's pads at the end of a lane between pads that leaves no via room)
        path = write(os.path.join(td, f'tap_{len(name)}.kicad_pcb'), dru, pour='B.Cu', pads=[
            (x, y, 'smd', 0.6, n) for n, y in ((1, 10), (2, 14)) for x in (10, 30)] + [(x, 20, 'smd', 0.3, 3) for x in (10, 20, 30)] + [
            (x + dx, y, 'smd', 0.3, 0) for x in (10, 20, 30) for dx in (-0.4, 0.4) for y in (19.6, 20, 20.4, 20.8, 21.2)] + [
            (x, 19.6, 'smd', 0.3, 0) for x in (10, 20, 30)])
        out = path[:-len('.kicad_pcb')] + '_out.kicad_pcb'
        r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), path, out, '--nets', 'A', 'B', 'C', '--layers',
                            'F.Cu', 'B.Cu', '--power-nets', 'C', '--power-nets-widths', '0.15', '--track-width', '0.15', '--clearance', '0.1'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        got = re.search(r'Plan: (\d+) of (\d+) supply pad', r.stdout)
        ok(f'{name}: three pads tapped by the plan', got and got.group(1, 2) == ('3', '3'), got and got.group(0) or r.stdout[-300:])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(run_utils.evidence(out, 'the routed board'))
        by = {n: sorted({round(s.width, 4) for s in pcb.segments if pcb.nets[s.net_id].name == n}) for n in 'ABC'}
        ok(f'... every track {least} mm', by == dict.fromkeys('ABC', [least]), by)


def the_pull(td):
    print('7. pull_straight.py')
    from kicad_parser import parse_kicad_pcb
    for name, dru, straight in (('without the rule', None, True), ('with it', RULE % ('', "A.isPlated() && B.Type == 'track'"), False)):
        # (a track that goes round a plated pad: 0.25 mm from it, and pulled straight 0.15 mm)
        way = [(8, 20), (17.9, 20), (18, 19.9), (22, 19.9), (22.1, 20), (32, 20)]
        path = write(os.path.join(td, f'pull_{len(name)}.kicad_pcb'), dru, [(*a, *b, 0.2, 1) for a, b in zip(way, way[1:])],
                     pads=[(8, 20, 'smd', 0.6, 1), (32, 20, 'smd', 0.6, 1), (20, 20.85, 'plated', 1.2, 2), (20, 30, 'plated', 1.2, 2)])
        out = path[:-len('.kicad_pcb')] + '_out.kicad_pcb'
        r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('pull_straight.py'), path, out],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(run_utils.evidence(out, 'the board pulled straight'))
        its = [s for s in pcb.segments if s.net_id == 1]
        near = min(20.25 - max(s.start_y, s.end_y) - s.width / 2 for s in its if min(s.start_x, s.end_x) < 20 < max(s.start_x, s.end_x))
        ok(f"{name}: {'one straight track' if straight else 'the way round kept, 0.2 mm off the pad'}",
           near < 0.16 if straight else near >= 0.2 - 1e-4, (near, len(its), r.stderr[-300:]))


def main():
    with tempfile.TemporaryDirectory() as td:
        the_grade(td)
        the_route(td)
        the_plan(td)
        the_maps(td)
        the_hole(td)
        the_tap(td)
        the_pull(td)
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
