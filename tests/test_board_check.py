#!/usr/bin/env python3
"""board_check.py says of a board file what KiCad's design rule check says of it.

One board of many small scenes, each with its own nets and apart from the others, as a router leaves them or ought not
to: copper at the limit of a clearance and just under it, holes, rings, edges, forbidden areas, openings of the mask,
pours and the pads they join, pairs, lengths, rules of the board's own. What KiCad 10.0.6 finds in each was measured and
stands beside it.

  1. each scene has exactly those findings, with their kind, and the links still open; where KiCad 10 is installed it is
     asked too, and finding for finding the uuids, the severity and the words are the same
  2. the pours as the file has them, as somebody hands them over, and filled anew
  3. a short where the board asks for no clearance, which KiCad does not name, stands apart, marked and with the reason
  4. a rules file is obeyed; one that KiCad does not load binds nothing, and the report says why
  5. a net class that names a tuning profile: its width and its pair's gap are rules KiCad makes by itself, as grave as the
     project says; a pad stands for a rule's `A.Layer` on the side its part is on

    python3 tests/test_board_check.py
"""
import collections
import json
import os
import re
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

FAILS = []
LEAST = {'min_clearance': 0.0, 'min_track_width': 0.15, 'min_via_diameter': 0.5, 'min_through_hole_diameter': 0.2, 'min_via_annular_width': 0.1,
         'min_hole_to_hole': 0.25, 'min_hole_clearance': 0.25, 'min_copper_edge_clearance': 0.3, 'min_connection': 0.0,
         'solder_mask_to_copper_clearance': 0.0, 'min_resolved_spokes': 2}
CLASS = {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'diff_pair_gap': 0.2, 'diff_pair_width': 0.2,
         'priority': 2147483647}
RULES = '''(version 1)
(rule "wide" (condition "A.NetName == '*.WIDE'") (constraint clearance (min 0.5mm)))
(rule "said" (condition "A.NetName == '*.SAID'") (constraint clearance (min 0.5mm)) (severity warning))
(rule "front" (layer "F.Cu") (condition "A.NetName == '*.FRONT'") (constraint clearance (min 0.5mm)))
(rule "none" (condition "A.NetName == '*.NONE'") (constraint disallow via))
(rule "pair" (condition "A.inDiffPair('*.D')") (constraint diff_pair_gap (min 0.15mm) (opt 0.2mm) (max 0.25mm)))
(rule "long" (condition "A.NetName == '*.LONG'") (constraint length (max 5mm)))
'''


def check(name, ok, detail=''):
    print(('  PASS ' if ok else '  FAIL ') + name + (f'  {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


class Board:
    """the text of a board, scene by scene, 14 mm apart"""
    layers = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')

    def __init__(self):
        self.items, self.scene, self.of, self.want, self.n = [], None, {}, {}, 0

    def at(self, what, **finds):
        """from here on the scene WHAT, in which KiCad FINDS so many of each kind"""
        k = len(self.want)
        self.scene, self.want[what], self.x, self.y = what, collections.Counter(finds), 20 + 14 * (k % 10), 20 + 14 * (k // 10)

    def _id(self):
        self.n += 1
        u = str(uuid.uuid5(uuid.NAMESPACE_DNS, str(self.n)))
        self.of[u] = self.scene
        return f'(uuid "{u}")'

    def _net(self, net):
        return f'(net "{self.x:g}/{self.y:g}.{net}")' if net else ''

    def track(self, x1, y1, x2, y2, net='A', w=0.2, layer='F.Cu'):
        self.items.append(f'(segment (start {self.x + x1:.6f} {self.y + y1:.6f}) (end {self.x + x2:.6f} {self.y + y2:.6f}) (width {w}) (layer "{layer}") {self._net(net)} {self._id()})')

    def via(self, x, y, net='A', size=0.6, drill=0.3, more=''):
        self.items.append(f'(via (at {self.x + x:.6f} {self.y + y:.6f}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu") {more} {self._net(net)} {self._id()})')

    def part(self, pads, more=''):
        """PADS: [(x, y, net, its words)]"""
        its = [f'(pad "{k}" {words} (at {x:.6f} {y:.6f}) {self._net(net)} {self._id()})' for k, (x, y, net, words) in enumerate(pads, 1)]
        self.items.append(f'(footprint "T:P" (layer "F.Cu") {self._id()} (at {self.x} {self.y}) (property "Reference" "U{self.n}" (at 0 0 0) (layer "F.Fab") (hide yes) {self._id()} '
                          f'(effects (font (size 1 1) (thickness 0.15)))) (attr smd) {more} {" ".join(its)})')

    def ends(self, *places, layer='F.Cu'):
        """a small pad at each of PLACES [(x, y, net)], each of a part of its own"""
        for x, y, net in places:
            self.part([(x, y, net, f'smd rect (size 0.2 0.2) (layers "{layer}")')])

    def wire(self, x1, y1, x2, y2, net='A', w=0.2, layer='F.Cu'):
        """a track from pad to pad"""
        self.track(x1, y1, x2, y2, net, w, layer)
        self.ends((x1, y1, net), (x2, y2, net), layer=layer)

    def area(self, x1, y1, x2, y2, net=None, layer='F.Cu', more='', filled=None):
        ring = lambda q: '(pts ' + ' '.join(f'(xy {self.x + x:.6f} {self.y + y:.6f})' for x, y in q) + ')'                                       # noqa: E731
        box = ((x1, y1), (x2, y1), (x2, y2), (x1, y2))
        what = (f'{self._net(net)} (layer "{layer}") {self._id()} (hatch edge 0.5) (connect_pads {more} (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no) '
                f'(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))' if net else
                f'(layer "{layer}") {self._id()} (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.2) (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) '
                '(copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))')
        self.items.append(f'(zone {what} (polygon {ring(box)})' + ''.join(f'(filled_polygon (layer "{layer}") {ring(q)})' for q in (filled or ())) + ')')

    def drawn(self, x1, y1, x2, y2, layer, fill='yes'):
        self.items.append(f'(gr_rect (start {self.x + x1:.6f} {self.y + y1:.6f}) (end {self.x + x2:.6f} {self.y + y2:.6f}) (stroke (width 0) (type solid)) (fill {fill}) (layer "{layer}") {self._id()})')

    def write(self, path, rules='', clearance=0.2, fills=True):
        on = ''.join(f'({n} "{l}" signal)' for n, l in ((0, 'F.Cu'), (4, 'In1.Cu'), (6, 'In2.Cu'), (2, 'B.Cu')))
        on += ''.join(f'({n} "{l}" user)' for n, l in ((1, 'F.Mask'), (3, 'B.Mask'), (25, 'Edge.Cuts'), (31, 'F.CrtYd'), (35, 'F.Fab')))
        rows = 20 + 14 * (len(self.want) // 10 + 1)
        edge = f'(gr_rect (start 5 5) (end 165 {rows}) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "{uuid.uuid5(uuid.NAMESPACE_DNS, "edge")}"))'
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0") (general (thickness 1.6)) (paper "A2") (layers {on}) (setup (pad_to_mask_clearance 0.05))\n{edge}\n'
                    + '\n'.join(i if fills else re.sub(r'\(filled_polygon \(layer "[^"]*"\) \(pts (\(xy [^)]*\) ?)+\)\)', '', i) for i in self.items) + '\n)\n')
        with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': LEAST, 'rule_severities': {'lib_footprint_issues': 'ignore', 'missing_courtyard': 'ignore'}}},
                       'meta': {'filename': os.path.basename(path)[:-3] + 'pro', 'version': 3}, 'net_settings': {'classes': [dict(CLASS, clearance=clearance)], 'meta': {'version': 4}}}, f)
        dru = path[:-9] + 'kicad_dru'
        if os.path.exists(dru):
            os.remove(dru)
        if rules:
            with open(dru, 'w', encoding='utf-8') as f:
                f.write(rules)
        return path


SMD, PTH = 'smd rect (size 0.6 0.6) (layers "F.Cu")', 'thru_hole circle (size 1.6 1.6) (drill 0.8) (layers "*.Cu")'


def scenes():
    b = Board()
    b.at('two tracks 0.1995 mm apart where 0.2 is asked for')
    b.wire(0, 0, 5, 0, 'A'), b.wire(-1, 0.3995, 6, 0.3995, 'B')
    b.at('two tracks 0.199 mm apart, and the pads at the ends of one', clearance=3)
    b.wire(0, 0, 5, 0, 'A'), b.wire(-1, 0.399, 6, 0.399, 'B')
    b.at('two tracks that cross', tracks_crossing=1)
    b.wire(0, 0, 4, 0, 'A'), b.wire(2, -2, 2, 2, 'B')
    b.at('a track through another net\'s pad', shorting_items=1)
    b.wire(0, 0, 4, 0, 'A'), b.part([(2, 0.1, 'B', SMD)])
    b.at('a track by another net\'s via: its ring', clearance=1)
    b.wire(0, 0, 4, 0, 'A'), b.via(2, 0.55, 'B'), b.track(2, 0.55, 2, 3, 'B'), b.track(2, 0.55, 2, 3, 'B', layer='B.Cu'), b.part([(2, 3, 'B', PTH)])
    b.at('a track by a hole: the hole\'s own clearance', hole_clearance=1)
    b.wire(0, 0, 4, 0, 'A'), b.part([(2, 0.6, '', 'np_thru_hole circle (size 0.6 0.6) (drill 0.6) (layers "*.Cu" "*.Mask")')])
    b.at('two holes near one another, each named with the other', hole_to_hole=2)
    b.part([(0, 0, 'A', PTH)]), b.via(0.75, 0, 'A'), b.track(0, 0, 0.75, 0, 'A', layer='B.Cu'), b.track(0, 0, 0.75, 0, 'A')
    b.at('two holes on one place', holes_co_located=2, via_dangling=1)
    b.part([(0, 0, 'A', PTH)]), b.via(0, 0, 'A')
    b.at('a track by two sides of a cut-out', copper_edge_clearance=2)
    b.wire(0, 0, 4, 0, 'A'), b.drawn(1, 0.35, 3, 1, 'Edge.Cuts', 'no')
    b.at('a track too narrow, a via too small, a hole too small, a ring too thin', track_width=1, via_diameter=1, drill_out_of_range=1, annular_width=1)
    b.wire(0, 0, 4, 0, 'A', 0.1), b.via(0, 2, 'A', 0.45, 0.15), b.via(0, 4, 'A', 0.6, 0.45)
    b.track(0, 0, 0, 4, 'A'), b.track(0, 2, 0, 4, 'A', layer='B.Cu')
    b.at('a track that ends nowhere, a via on one layer alone', track_dangling=1, via_dangling=1)
    b.part([(0, 0, 'A', SMD)]), b.track(0, 0, 3, 0, 'A'), b.track(0, 0, 0, 2, 'A'), b.via(0, 2, 'A')
    b.at('a pad open to the next', unconnected_items=1)
    b.ends((0, 0, 'A'), (4, 0, 'A'))
    b.at('three pads in two pieces', unconnected_items=1)
    b.wire(0, 0, 3, 0, 'A'), b.ends((6, 0, 'A'))
    b.at('tracks, vias and pads in an area where none may be', items_not_allowed=3)
    b.area(-1, -1, 5, 1), b.part([(0, 0, 'A', SMD)]), b.track(0, 0, 4, 0, 'A'), b.via(4, 0, 'A'), b.track(4, 0, 4, 3, 'A', layer='B.Cu'), b.via(4, 3, 'A'), b.track(4, 3, 2, 3, 'A'), b.ends((2, 3, 'A'))
    b.at('a track in the opening of another net\'s pad', solder_mask_bridge=1)
    b.wire(0, 0, 4, 0, 'A'), b.part([(2, 0.6, 'B', 'smd rect (size 0.6 0.6) (layers "F.Cu" "F.Mask") (solder_mask_margin 0.25)')])
    b.at('an opening drawn over copper of two nets', solder_mask_bridge=1)
    b.part([(0, 0, 'A', SMD)]), b.part([(2, 0, 'B', SMD)]), b.drawn(-0.2, -0.2, 2.2, 0.2, 'F.Mask')
    b.at('a pad\'s own clearance, wider than the class\'s', clearance=1)
    b.wire(0, 0, 4, 0, 'A'), b.part([(2, 0.8, 'B', SMD + ' (clearance 0.5)')])
    b.at('two pads that their part ties, and a track of each across both')
    b.part([(0, 0, 'A', SMD), (0.6, 0, 'B', SMD)], '(net_tie_pad_groups "1, 2")'), b.wire(0, 0, 0, 3, 'A'), b.wire(0.6, 0, 0.6, 3, 'B')
    b.at('a track under a via without its unused rings')
    b.via(2, 0, 'B', 0.6, 0.3, '(remove_unused_layers yes) (keep_end_layers yes)'), b.track(2, 0, 2, 2, 'B'), b.ends((2, 2, 'B')), b.track(2, 0, 4, 0, 'B', layer='B.Cu')
    b.part([(4, 0, 'B', PTH)]), b.part([(0, -0.52, 'A', PTH)]), b.part([(5, -2, 'A', PTH)]), b.track(0, -0.52, 2.5, -0.52, 'A', layer='In1.Cu'), b.track(2.5, -0.52, 5, -2, 'A', layer='In1.Cu')
    b.at('a pour over a track of another net and its pads, as the file has it filled', clearance=3)
    b.area(-1, -1, 6, 3, 'G', more='yes', filled=[((-1, -1), (6, -1), (6, 3), (-1, 3))]), b.part([(0, 2, 'G', SMD)]), b.track(4, 1, 5, 1, 'A', layer='F.Cu'), b.ends((4, 1, 'A'), (5, 1, 'A'))
    b.at('a piece of a pour with nothing on it', isolated_copper=1)
    b.area(-1, -1, 6, 3, 'G', more='yes', filled=[((-1, -1), (2, -1), (2, 3), (-1, 3)), ((3, -1), (6, -1), (6, 3), (3, 3))]), b.part([(0, 1, 'G', SMD)])
    b.at('a hole that one spoke alone joins', starved_thermal=1)
    b.part([(1.5, 1.5, 'G', PTH)]), b.part([(-0.5, 1.5, 'G', SMD)])
    b.area(-1, -1, 4, 4, 'G', filled=[((-1, -1), (4, -1), (4, 4), (-1, 4), (-1, 1.5), (-0.2, 1.5), (-0.2, 1.65), (0.9, 1.65), (0.9, 1.35), (0.4, 1.35), (0.4, 0.4), (2.6, 0.4), (2.6, 2.6), (0.4, 2.6),
                                       (0.4, 1.9), (-0.2, 1.9), (-1, 1.9), (-1, 1.5))])
    b.at('two pads joined by a pour')
    b.area(-1, -1, 6, 3, 'G', more='yes', filled=[((-1, -1), (6, -1), (6, 3), (-1, 3))]), b.part([(0, 1, 'G', SMD)]), b.part([(4, 1, 'G', SMD)])
    b.at('two pads on two pieces of a pour', unconnected_items=1)
    b.area(-1, -1, 6, 3, 'G', more='yes', filled=[((-1, -1), (2, -1), (2, 3), (-1, 3)), ((3, -1), (6, -1), (6, 3), (3, 3))]), b.part([(0, 1, 'G', SMD)]), b.part([(4, 1, 'G', SMD)])
    b.at('a net with a rule of its own: 0.5 mm', clearance=3)
    b.wire(0, 0, 4, 0, 'WIDE'), b.wire(-1, 0.6, 5, 0.6, 'B')
    b.at('one whose rule only warns', clearance=3)
    b.wire(0, 0, 4, 0, 'SAID'), b.wire(-1, 0.6, 5, 0.6, 'B')
    b.at('one whose rule is of the front, there', clearance=3)
    b.wire(0, 0, 4, 0, 'FRONT'), b.wire(-1, 0.6, 5, 0.6, 'B')
    b.at('...and on the back')
    b.wire(0, 0, 4, 0, 'FRONT', layer='B.Cu'), b.wire(-1, 0.6, 5, 0.6, 'B', layer='B.Cu')
    b.at('a via where a rule allows none', items_not_allowed=1)
    b.part([(0, 0, 'NONE', PTH)]), b.via(2, 0, 'NONE'), b.track(0, 0, 2, 0, 'NONE'), b.track(0, 0, 2, 0, 'NONE', layer='B.Cu')
    b.at('a pair whose lines draw apart', diff_pair_gap_out_of_range=1)
    b.wire(0, 0, 8, 0, 'D_P'), b.wire(0, 0.5, 8, 0.5, 'D_N')
    b.at('a net longer than a rule allows', length_out_of_range=1)
    b.wire(0, 0, 7, 0, 'LONG')
    return b


def profiled(path, severity, gap=0.18):
    """the project of the board at PATH with the nets *.D_* in a class of 0.2 mm, GAP between a pair's two, and a tuning profile: 0.15 mm wide and apart on the
    front; off it is as grave as SEVERITY says"""
    pro = path[:-3] + 'pro'
    with open(pro, encoding='utf-8') as f:
        project = json.load(f)
    setup = project['board']['design_settings']
    setup['rules']['min_track_width'] = 0.0
    setup['rule_severities']['tuning_profile_track_geometries'] = severity
    project['net_settings'].update(classes=[dict(CLASS, tuning_profile=''), dict(CLASS, name='DP', priority=0, diff_pair_gap=gap, tuning_profile='P')], meta={'version': 5},
                                   netclass_patterns=[{'netclass': 'DP', 'pattern': '*.D_*'}])
    layer = {'signal_layer': 'F.Cu', 'top_reference_layer': '', 'bottom_reference_layer': '', 'width': 150000, 'diff_pair_gap': 150000, 'delay': 0}
    project['tuning_profiles'] = {'meta': {'version': 0}, 'tuning_profiles_impedance_geometric': [
        {'profile_name': 'P', 'type': 1, 'target_impedance': 50.0, 'enable_time_domain_tuning': False, 'via_prop_delay': 0, 'via_overrides': [], 'layer_entries': [layer]}]}
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump(project, f)
    return path


def by_scene(report, b):
    out = collections.defaultdict(list)
    for v in report['violations'] + report['unconnected_items']:
        out[next((b.of[i['uuid']] for i in v['items'] if i['uuid'] in b.of), None)].append(v)
    return out


def rows(vs):
    """what two reports have to agree in, of each finding: its kind, severity, words and uuids. But which of a short's two nets KiCad names first, and which of several things in an opening
    of the mask, on a net too long or at the end of a missing link, goes by its own order"""
    any_of = ('solder_mask_bridge', 'length_out_of_range', 'unconnected_items')
    return sorted((v['type'], v['severity'], ' '.join(sorted(v['description'].replace(')', ' ').split())), () if v['type'] in any_of else tuple(sorted(i['uuid'] for i in v['items']))) for v in vs)


def main():
    import numpy as np
    from board_check import board_check, links
    from kicad_exact_fill import parse_filled_islands
    from kicad_oracle import check_env, find_kicad_cli, kicad_cli_version
    with tempfile.TemporaryDirectory(prefix='board_check_') as d:
        b = scenes()
        path = b.write(os.path.join(d, 'b.kicad_pcb'), RULES)
        print('1. each scene')
        ours = by_scene(got := board_check(path, refill=False), b)
        for what, want in b.want.items():
            has = collections.Counter(v['type'] for v in ours[what])
            check(what + (': ' + ', '.join(f'{k} {n}' for k, n in sorted(want.items())) if want else ': nothing'), has == want, dict(has))
        check('nothing beside them', None not in ours and not got['ours'] and not got['unread_rules'] and not got['refused_rules'], (ours.get(None), got['ours'], got['unread_rules']))
        cli = find_kicad_cli(warn=False)
        cli = cli if cli and (kicad_cli_version(cli) or '').startswith('10.') else None
        if cli:
            subprocess.run([cli, 'pcb', 'drc', path, '--format', 'json', '--severity-all', '--all-track-errors', '-o', path + '.json'], capture_output=True, env=check_env(), timeout=300)
            with open(path + '.json', encoding='utf-8') as f:
                theirs = by_scene(json.load(f), b)
            other = {what: (rows(theirs[what]), rows(ours[what])) for what in b.want if rows(theirs[what]) != rows(ours[what])}
            check(f"KiCad's own check finds the same, and says it in the same words ({sum(map(len, theirs.values()))} findings)", not other and None not in theirs, other or theirs.get(None))
        else:
            print('  (no KiCad 10 here: its findings were recorded with 10.0.6)')

        print('2. the pours')
        poured = {w: b.want[w] for w in b.want if 'pour' in w or 'spoke' in w}
        kinds = lambda report: {w: collections.Counter(v['type'] for v in by_scene(report, b)[w]) for w in poured}                              # noqa: E731
        with open(path, encoding='utf-8') as f:
            text = f.read()
        bare = b.write(os.path.join(d, 'bare.kicad_pcb'), RULES, fills=False)
        pieces = [(net, layer, np.array(ring)) for (net, layer), rings in parse_filled_islands(text).items() for ring in rings]
        handed = kinds(board_check(bare, fills=pieces))
        check("handed over by their nets' names they are judged as those in the file", handed == poured, {w: (dict(handed[w]), dict(poured[w])) for w in poured if handed[w] != poured[w]})
        none = kinds(board_check(bare, refill=False))
        check('a board without fills: the pads on a pour are apart', none['two pads joined by a pour'] == {'unconnected_items': 1}, none['two pads joined by a pour'])
        anew = kinds(board_check(bare))
        check('filled anew they join, go round what is in the way, and give up the piece with nothing on it',
              not anew['two pads joined by a pour'] and not anew['a pour over a track of another net and its pads, as the file has it filled'] and not anew['a piece of a pour with nothing on it'], anew)
        ways = Board()
        ways.at('a pour round a track')
        ways.area(-1, -1, 6, 3, 'G', more='yes'), ways.part([(0, 2, 'G', SMD)]), ways.wire(2, 1, 5, 1, 'A')
        near, far = (ways.write(os.path.join(d, n, 'b.kicad_pcb'), clearance=mm) for n, mm in (('near', 0.1), ('far', 0.4)) if os.mkdir(os.path.join(d, n)) is None)
        check('filled by the project they are judged by: a board whose own asks for less, by that of another', [len(board_check(near, by)['violations']) for by in (near, far)] == [0, 0],
              [v['description'] for v in board_check(near, far)['violations']])
        with open(near, encoding='utf-8') as f:
            text = f.read()
        x, y = ways.x + 3.5, ways.y + 1
        with open(near, 'w', encoding='utf-8') as f:                # (one more track, from the other to nowhere, without a uuid)
            f.write(f'{text[:text.rstrip().rindex(")")]}(segment (start {x} {y}) (end {x} {y + 1}) (width 0.2) (layer "F.Cu") {ways._net("A")})\n)\n')
        named = [(v['type'], [i['uuid'] for i in v['items']]) for v in board_check(near)['violations']]
        check('...and a thing without a uuid in the file has none in the report', named == [('track_dangling', [''])], named)
        its = links(path, refill=False)
        check('the links alone: as many as in the report, each by its net and with two ends', len(its) == len(got['unconnected_items'])
              and all(len(ends) == 2 and {e[3] for e in ends} <= {'pad', 'via', 'track', 'zone'} for _net, *ends in its), its[:2])

        print('3. no clearance asked for')
        b2 = Board()
        b2.at('a track through another net\'s pad')
        b2.wire(0, 0, 4, 0, 'A'), b2.part([(2, 0.1, 'B', SMD)])
        got = board_check(b2.write(os.path.join(d, 'none.kicad_pcb'), clearance=0), refill=False)
        check('KiCad names no short there; it stands apart, marked, with the reason', not [v for v in got['violations'] if 'short' in v['type']]
              and [(v['type'], v['ours']) for v in got['ours']] == [('shorting_items', True)] and 'KiCad' in got['ours'][0]['description'], (got['violations'], got['ours']))

        print('4. the rules file')
        near = Board()
        near.at('two tracks 0.4 mm apart')
        near.wire(0, 0, 4, 0, 'WIDE'), near.wire(-1, 0.6, 5, 0.6, 'B')
        rule = '(version 1)\n(rule "wide" (condition "A.NetName == \'*.WIDE\'") (constraint clearance (min 0.5mm)))\n'
        for what, rules, many, refused in (('none: nothing', '', 0, 0), ('a clearance for a net is held', rule, 3, 0),
                                           ('with a constraint that KiCad does not know none of its rules holds, and the report says why', rule + '(rule "x" (constraint via_hole (min 1mm)))\n', 0, 1)):
            got = board_check(near.write(os.path.join(d, 'near.kicad_pcb'), rules), refill=False)
            check(what, (len(got['violations']), len(got['refused_rules']), got['unread_rules']) == (many, refused, []), (got['violations'], got['refused_rules'], got['unread_rules']))
        for what, word, unread in (('a rule that asks for what is not read here is named', "A.Pin_Type == 'passive'", True), ('...one that no thing on the board fits is not', "A.Pad_Shape == 'Oval'", False)):
            got = board_check(near.write(os.path.join(d, 'near.kicad_pcb'), rule.replace("A.NetName == '*.WIDE'", f"A.NetName == '*.B' && {word}")), refill=False)
            check(what, (got['violations'], [r[0] for r in got['unread_rules']]) == ([], ['wide'] if unread else []), (got['violations'], got['unread_rules']))

        # (KiCad counts the nets of a file without a table of them as their names come)
        net = Board()
        net.at('a track that says net 1, 0.05 mm from a pad of the second net')
        net.part([(0, 0, 'A', SMD), (3, 0, 'B', SMD)])
        net.track(2.55, -1, 2.55, 1)
        where = net.write(os.path.join(d, 'net.kicad_pcb'))
        with open(where, encoding='utf-8') as f:
            text = f.read()
        with open(where, 'w', encoding='utf-8') as f:
            f.write(re.sub(r'(\(segment .*)\(net "[^"]*"\)', r'\1(net 1)', text))
        got = [v for v in board_check(where, refill=False)['violations'] if v['type'] == 'clearance']
        check("a net by its number where no table says whose it is", [sorted(i['net'] for i in v['items']) for v in got] == [['20/20.A', '20/20.B']], got)

        print('5. a tuning profile, and the layer of a pad')
        def pair(w, gap):
            b = Board()
            b.at('a pair')
            b.wire(0, 0, 6, 0, 'D_P', w), b.wire(0, w + gap, 6, w + gap, 'D_N', w)
            return b
        back = Board()
        back.at('pads on the back of a part on the front')
        back.part([(0, 0, 'A', SMD.replace('F.Cu', 'B.Cu')), (1.2, 0, 'B', SMD.replace('F.Cu', 'B.Cu'))])
        yard = Board()
        yard.at('a track over the courtyard of a part on the back')
        yard.part([(0, 3, 'A', SMD.replace('F.Cu', 'B.Cu'))], '(fp_rect (start -2 -2) (end 2 2) (stroke (width 0.05) (type solid)) (fill no) (layer "B.CrtYd"))'), yard.wire(-1, 0, 1, 0, 'A')
        yard.items[0] = yard.items[0].replace('(footprint "T:P" (layer "F.Cu")', '(footprint "T:P" (layer "B.Cu")')
        within = '(version 1)\n(rule "yard" (condition "A.inside%sCourtyard(\'' + re.search(r'"Reference" "(U\d+)"', yard.items[0]).group(1) + '\')") (constraint track_width (min 0.3mm)))\n'
        deep = Board()
        deep.at('a track on an inner layer and one on the front through an area on all the inner ones')
        deep.area(-1, -1, 5, 3, layer='*In.Cu'), deep.items.append(deep.items.pop().replace('(layer "*In.Cu")', '(layers "*In.Cu")')), deep.track(0, 0, 4, 0, 'A', layer='In1.Cu'), deep.track(0, 2, 4, 2, 'A')
        def vias(*kinds):
            """a via each of KINDS, 0.5 mm apart"""
            b = Board()
            b.at('two vias')
            for k, kind in enumerate(kinds):
                b.items.append(f'(via {kind} (at {b.x + k / 2:g} {b.y:g}) (size 0.3) (drill 0.1) (layers "F.Cu" "{"In1" if kind else "B"}.Cu") {b._net("A")} {b._id()})')
            return b
        from design_rules import _via_clause_tested
        rule = lambda words: f'(version 1)\n(rule "r" {words})\n'                                                                          # noqa: E731
        size = '(constraint via_diameter (min 0.1mm)) (constraint hole_size (min 0.05mm)) (constraint annular_width (min 0.05mm))'
        on = '(version 1)\n(rule "side" (condition "A.Type == \'Pad\' && A.Layer == \'%s\'") (constraint clearance (min 1mm)))\n'
        for what, make, want in (
                ('the pair at the gap of its profile, under that of its class: nothing, whatever the pads at its ends keep', lambda p: profiled(pair(0.15, 0.1).write(p), 'ignore'), {}),
                ('...the same where copper off its profile is an error: the pads and the lines are too near', lambda p: profiled(pair(0.15, 0.1).write(p), 'error'),
                 {'clearance': 7, 'diff_pair_gap_out_of_range': 1}),
                ('lines wider than the profile, and where the project says to ignore that', lambda p: profiled(pair(0.2, 0.15).write(p), 'warning'), {'track_width': 2}),
                ('', lambda p: profiled(pair(0.2, 0.15).write(p), 'ignore'), {}),
                ('lines farther apart than the profile', lambda p: profiled(pair(0.15, 0.25).write(p), 'error'), {'diff_pair_gap_out_of_range': 1}),
                ('where no clearance goes by rules the class holds, not the profile', lambda p: profiled(pair(0.15, 0.15).write(p), 'error', gap=0.25), {'clearance': 7}),
                ('a pad on the back of a part on the front is on the front to a rule', lambda p: back.write(p, on % 'F.Cu'), {'clearance': 1}),
                ('...and not on the back', lambda p: back.write(p, on % 'B.Cu'), {}),
                ('the courtyard of a part on the back is its front one', lambda p: yard.write(p, within % 'Front'), {'track_width': 1}),
                ('...and not its back one', lambda p: yard.write(p, within % 'Back'), {}),
                ('an area on all the inner layers forbids there alone', lambda p: deep.write(p), {'items_not_allowed': 1, 'track_dangling': 2}),
                ('two micro vias beside one another, and one beside a via through the board', lambda p: vias('micro', 'micro').write(p, rule(size) + '(rule "h" (constraint hole_to_hole (min 1mm)))'), {'via_dangling': 2}),
                ('', lambda p: vias('micro', '').write(p, rule(size) + '(rule "h" (constraint hole_to_hole (min 1mm)))'), {'hole_to_hole': 1, 'via_dangling': 2}),
                ('a rule that forbids vias on an inner layer: one through the board stands there', lambda p: vias('').write(p, rule(f'(layer "In1.Cu") (constraint disallow via)) (rule "s" {size}')),
                 {'items_not_allowed': 1, 'via_dangling': 1}),
                ('...and it is asked at no layer', lambda p: vias('').write(p, rule(f'(condition "L == \'In1.Cu\'") (constraint disallow via)) (rule "s" {size}')), {'via_dangling': 1}),
                ('a rule about the size of a via on an inner layer, as the KiCad that is here reads it', lambda p: vias('').write(p, rule(f'{size}) (rule "l" (layer "In1.Cu") (constraint via_diameter (min 0.4mm))')),
                 {'via_dangling': 1, **({} if _via_clause_tested('via_diameter') else {'via_diameter': 1})})):
            path = make(os.path.join(d, 'five.kicad_pcb'))
            got = board_check(path, refill=False)
            kinds = collections.Counter(v['type'] for v in got['violations'])
            theirs = None
            if cli:
                subprocess.run([cli, 'pcb', 'drc', path, '--format', 'json', '--severity-all', '--all-track-errors', '-o', path + '.json'], capture_output=True, env=check_env(), timeout=300)
                with open(path + '.json', encoding='utf-8') as f:
                    theirs = rows(json.load(f)['violations'])
            check(what or '...the other', kinds == want and theirs in (None, rows(got['violations'])), (dict(kinds), theirs))
    print(f"\n{len(FAILS)} FAILED: {'; '.join(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
