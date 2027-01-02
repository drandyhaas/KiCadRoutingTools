#!/usr/bin/env python3
"""check_drc.py's rows out of what the compiled check finds (py_router/drc_rows.py).

The board is the one of many small scenes that tests/test_board_check.py holds against KiCad's own answers.

  1. each scene has the rows check_drc.py has names for, each with the keys its report has always had
  2. ...and the numbers: what was asked, what there is, how far short it falls
  3. the whole grade hands the same rows on, those of a rule that only warns as warnings that name it, and nothing of
     what only the grade needed
  4. what check_drc.py asks beyond the board's rules: the fab's sizes, and room round a hole with no copper of its own
  5. its filters: the nets it is asked about, and its tolerance, which counts what it lets pass
  6. a board whose things have no uuids, and one whose tracks and vias are handed over, have the same rows

    python3 tests/test_drc_rows.py
"""
import collections
import json
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

import test_board_check as scenes                                                                   # noqa: E402
from test_board_check import FAILS, check                                                           # noqa: E402

#: the scenes check_drc.py has something to say of, and what
SAID = {
    'two tracks 0.199 mm apart, and the pads at the ends of one': {'segment-segment': 1, 'pad-segment': 2},
    'two tracks that cross': {'segment-crossing': 1},
    'a track through another net\'s pad': {'pad-segment': 1},
    'a track by another net\'s via: its ring': {'via-segment': 1},
    'a track by a hole: the hole\'s own clearance': {'track-hole': 1},
    'two holes near one another, each named with the other': {'pad-drill-via-drill-same-net': 1},
    'two holes on one place': {'pad-drill-via-drill-same-net': 1},
    'a track by two sides of a cut-out': {'segment-board-edge': 1},
    'a track too narrow, a via too small, a hole too small, a ring too thin': {'track-width': 1, 'via-size': 1, 'via-drill-size': 1, 'via-annular': 1},
    'tracks, vias and pads in an area where none may be': {'keepout': 2},
    'a pad\'s own clearance, wider than the class\'s': {'pad-segment': 1},
    'a net with a rule of its own: 0.5 mm': {'segment-segment': 1, 'pad-segment': 2},
    'one whose rule only warns': {'segment-segment': 1, 'pad-segment': 2},
    'one whose rule is of the front, there': {'segment-segment': 1, 'pad-segment': 2},
    'a via where a rule allows none': {'items-not-allowed': 1}}
#: the keys of a row, by its name (`required_mm` where more is asked than the grade's own clearance)
KEYS = {
    'segment-segment': 'closest_pt1 closest_pt2 item1 item2 layer loc1 loc2 net1 net2 no_net overlap_mm',
    'segment-crossing': 'cross_point item1 item2 layer loc1 loc2 net1 net2 no_net',
    'via-segment': 'item2 layer net1 net2 overlap_mm seg_loc via_loc',
    'pad-segment': 'closest_pt item2 layer net1 net2 no_net overlap_mm pad_loc pad_ref seg_loc',
    'track-hole': 'hole_kind hole_loc hole_ref layer net1 net2 overlap_mm required_mm required_source seg_loc',
    'pad-drill-via-drill-same-net': 'net1 net2 overlap_mm pad_loc pad_ref via_loc',
    'segment-board-edge': 'edge item1 layer net1 overlap_mm seg_loc',
    'track-width': 'layer min_width net1 seg_loc shortfall_mm width',
    'via-size': 'min_size net1 shortfall_mm size via_loc',
    'via-drill-size': 'drill min_drill net1 shortfall_mm via_loc',
    'via-annular': 'drill min_ring net1 ring shortfall_mm size via_loc',
    'items-not-allowed': 'item layer net1 rule severity via_loc'}


def judged(path, margin=0.0005, whole=False, given=False, sizes=(None, None, None), nets=None):
    """(the rows that count, the accepted ones, what the tolerance lets pass) of the board at PATH, by its own project; WHOLE: as check_drc.py's grade hands them on"""
    import check_drc
    import drc_rows
    from kicad_parser import parse_kicad_pcb
    pcb = parse_kicad_pcb(path)
    with open(path[:-3] + 'pro', encoding='utf-8') as f:
        least = json.load(f)['board']['design_settings']['rules']
    floors = least['min_hole_to_hole'], least['min_copper_edge_clearance'], least['min_hole_clearance']
    wanted = None if nets is None else {i for i, n in pcb.nets.items() if n.name in nets}
    token, counting = check_drc._ABS_MARGIN_MM.set(margin), check_drc._WITHIN_MARGIN.set({})
    try:
        if not whole:
            return drc_rows.rows(path, pcb, 0.2, *floors, given=given, sizes=sizes, nets=wanted)[:3]
        got = check_drc.run_drc(path, 0.2, None, False, True, *floors, pcb_data=pcb, print_summary=False, clearance_margin_mm=margin)
        return [r for r in got if not r.get('accepted')], [r for r in got if r.get('accepted')], []
    finally:
        check_drc._ABS_MARGIN_MM.reset(token)
        check_drc._WITHIN_MARGIN.reset(counting)


def places(r):
    """what a row is about, by its name and its places"""
    at = lambda v: tuple(round(x, 4) for x in v)                                                    # noqa: E731
    return (r['type'], r.get('accepted'), r.get('pad_ref'), *sorted(at(r[k]) for k in ('loc1', 'loc2', 'seg_loc', 'via_loc', 'pad_loc', 'pad_loc2', 'hole_loc') if k in r))


def main():
    b = scenes.scenes()
    with tempfile.TemporaryDirectory(prefix='drc_rows_') as d:
        path = b.write(os.path.join(d, 'b.kicad_pcb'), scenes.RULES)
        where = {(20 + 14 * (k % 10), 20 + 14 * (k // 10)): what for k, what in enumerate(b.want)}

        def scene(r):
            """the scene a row is of, by its nets' names (x/y.NET) or its place"""
            x, y = next((re.match(r'([\d.]+)/([\d.]+)\.', r[k]).groups() for k in ('net1', 'net2') if re.match(r'[\d.]+/', r.get(k) or '')), (None, None))
            return where.get((float(x), float(y))) if x else None

        print('1. the names and the keys')
        bad, accepted, within = judged(path)
        per = collections.defaultdict(list)
        for r in bad:
            per[scene(r)].append(r)
        for what in b.want:
            has = collections.Counter(r['type'] for r in per[what])
            check(what + (': ' + ', '.join(f'{k} {n}' for k, n in SAID[what].items()) if what in SAID else ': nothing'), has == SAID.get(what, {}), dict(has))
        check('nothing beside them, nothing accepted, nothing let pass', None not in per and not accepted and not within, (per.get(None), accepted, within))
        odd = {r['type']: sorted(set(r) - {'type', 'required_mm', '_by'}) for r in bad if r['type'] in KEYS and set(r) - {'type', 'required_mm', '_by'} != set(KEYS[r['type']].split()) - {'required_mm'}}
        check('each row has its keys', not odd, odd)
        check('...and who asked', all(r.get('_by', [''])[0] in ('board', 'class', 'rule', 'pair', 'pad', 'floor') for r in bad if r['type'] not in ('keepout', 'items-not-allowed')), [r for r in bad if '_by' not in r])

        print('2. the numbers')
        one = lambda what, kind: next(r for r in per[what] if r['type'] == kind)                    # noqa: E731
        near = one('two tracks 0.199 mm apart, and the pads at the ends of one', 'segment-segment')
        check('a micron short of 0.2 mm', abs(near['overlap_mm'] - 0.001) < 1e-9 and 'required_mm' not in near, near)
        wide = one('a net with a rule of its own: 0.5 mm', 'segment-segment')
        check("a rule's 0.5 mm where there are 0.4", wide['required_mm'] == 0.5 and abs(wide['overlap_mm'] - 0.1) < 1e-9, wide)
        hole = one('a track by a hole: the hole\'s own clearance', 'track-hole')
        check('a hole: 0.25 mm asked, 0.2 there, by whom', hole['required_mm'] == 0.25 and abs(hole['overlap_mm'] - 0.05) < 1e-6 and hole['hole_kind'] == 'pad'
              and hole['required_source'] == 'declared hole clearance', hole)
        edge = one('a track by two sides of a cut-out', 'segment-board-edge')
        check('the nearest side of a cut-out, once', edge['edge'] == 'edge' and abs(edge['overlap_mm'] - 0.05) < 1e-6, edge)
        size = {r['type']: r for r in per['a track too narrow, a via too small, a hole too small, a ring too thin']}
        check('sizes: what there is, what is asked, what is missing', (size['track-width']['width'], size['track-width']['min_width'], size['via-size']['size'], size['via-size']['min_size'],
              size['via-annular']['ring'], size['via-annular']['min_ring']) == (0.1, 0.15, 0.45, 0.5, size['via-annular']['ring'], 0.1)
              and abs(size['track-width']['shortfall_mm'] - 0.05) < 1e-9 and abs(size['via-annular']['ring'] - 0.075) < 1e-9, size)

        print('3. the whole grade')
        counted, known, _ = judged(path, whole=True)
        warned = [r for r in bad if scene(r) == 'one whose rule only warns']
        ours, theirs = (collections.Counter(map(places, rows)) for rows in ([r for r in bad if r not in warned], [r for r in counted if r['type'] != 'length-out-of-range']))
        check('the same rows, but those of the rule that only warns', len(warned) == 3 and ours == theirs, (ours - theirs, theirs - ours))
        said = [r for r in known if r['accepted'] == 'severity-warning']
        check('...which are warnings, by its name', {places(r)[2:] for r in said} == {places(r)[2:] for r in warned} and {(r['kicad_severity'], r['severity_source']) for r in said} == {('warning', "rule 'said'")}, said)
        check('nothing in them that only the grade needed', not [k for r in counted + known for k in r if k.startswith('_')])

        print('4. what the grade asks beyond the board')
        own = scenes.Board()
        own.at('a via the fab cannot make, a track by a hole with no copper round it')
        own.via(0, 3, 'A', 0.2, 0.1)
        own.wire(0, 0, 4, 0, 'A')
        own.part([(2, 0.58, '', 'np_thru_hole circle (size 0.6 0.6) (drill 0.6) (layers "*.Cu" "*.Mask")')])
        free = own.write(os.path.join(d, 'free.kicad_pcb'))
        with open(free[:-3] + 'pro', encoding='utf-8') as f:
            project = json.load(f)
        project['board']['design_settings']['rules'].update(min_via_diameter=0.0, min_through_hole_diameter=0.0, min_via_annular_width=0.0, min_hole_clearance=0.0)
        with open(free[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump(project, f)
        got = {r['type']: r for r in judged(free)[0]}
        check('the fab makes no such via, whatever the board says', {'via-size', 'via-drill-size'} <= set(got), got)
        check('0.18 mm from such a hole where the board asks for none: 0.2 is kept all the same', got.get('track-hole', {}).get('required_mm') == 0.2, got.get('track-hole'))
        got = {r['type'] for r in judged(free, sizes=(0.1, 0.15, 0.05))[0]}
        check('sizes given by the caller stand in place of the fab\'s', not {'via-size', 'via-drill-size', 'track-width'} & got, got)

        two = scenes.Board()
        two.at('a pad by the hole of another that is on no layer of copper')
        two.part([(0, 0, 'A', scenes.SMD), (0.6, 0, '', 'np_thru_hole circle (size 0.4 0.4) (drill 0.4) (layers "*.Mask")')])
        from board_check import board_check
        where_ = two.write(os.path.join(d, 'two.kicad_pcb'))
        check('a hole beside a pad that KiCad names or not by what else is on the board: a row here, in the report none', [(r['type'], round(r['overlap_mm'], 6)) for r in judged(where_)[0]] == [('pad-hole', 0.15)]
              and not board_check(where_, refill=False)['violations'], (judged(where_)[0], board_check(where_, refill=False)['violations']))

        lost = scenes.Board()
        lost.at('two tracks 0.4 mm apart, 0.5 by a rule of a file that says no version: KiCad loads none of it')
        lost.wire(0, 0, 4, 0, 'WIDE'), lost.wire(-1, 0.6, 5, 0.6, 'B')
        where_ = lost.write(os.path.join(d, 'lost.kicad_pcb'), '(rule "wide" (condition "A.NetName == \'*.WIDE\'") (constraint clearance (min 0.5mm)))\n')
        check('the rules of a file that KiCad refuses hold here, as they do for the steps, and in the report they do not', {r['_by'][1] for r in judged(where_)[0]} == {'wide'}
              and not board_check(where_, refill=False)['violations'], (judged(where_)[0], board_check(where_, refill=False)['violations']))

        print('5. the filters')
        net = next(r['net1'] for r in per['a track through another net\'s pad'])
        few = judged(path, nets={net})[0]
        check('one net: its rows alone', few and all(net in (r['net1'], r.get('net2')) for r in few) and len(few) == sum(net in (r['net1'], r.get('net2')) for r in bad), few)
        tolerant, _, within = judged(path, margin=None)
        left = collections.Counter(map(places, bad)) - collections.Counter(map(places, tolerant))
        check('a twentieth of the clearance is let pass, and counted', {scene(r) for r in bad if places(r) in left} == {'two tracks 0.199 mm apart, and the pads at the ends of one'}
              and len(within) == 3 and all(abs(w[2] - 0.001) < 1e-6 for w in within), (left, within))

        print('6. the same rows')
        with open(path, encoding='utf-8') as f:
            text = f.read()
        bare = os.path.join(d, 'bare.kicad_pcb')
        with open(bare, 'w', encoding='utf-8') as f:
            f.write(re.sub(r'\(uuid "[^"]*"\)', '', text))
        for end in ('pro', 'dru'):
            with open(path[:-3] + end, encoding='utf-8') as f, open(bare[:-3] + end, 'w', encoding='utf-8') as g:
                g.write(f.read())
        form = lambda rows: sorted(json.dumps(r, sort_keys=True, default=str) for r in rows)        # noqa: E731
        check('of a board whose things have no uuids', form(judged(bare)[0]) == form(bad), form(judged(bare)[0])[:2])
        check('of one whose tracks and vias are handed over', form(judged(path, given=True)[0]) == form(r for r in bad), set(form(judged(path, given=True)[0])) ^ set(form(bad)))
    print(f"\n{len(FAILS)} FAILED: {'; '.join(FAILS)}" if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
