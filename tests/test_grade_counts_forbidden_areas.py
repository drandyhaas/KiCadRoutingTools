#!/usr/bin/env python3
"""What the grade of a finished board counts, and what it names instead (tests/stress/kicad_drc_compare.py, the
`drc_real` of an arm's row in ab_replay_grade.py).

  python3 tests/test_grade_counts_forbidden_areas.py

A track laid through an area where the board allows none is a violation of the run, as a clearance is. check_drc reports it
(`keepout`) and so does KiCad (`items_not_allowed`), but the comparison kept both on a channel of its own that no arm's row
carried: a track 2 mm through a part's no-tracks area shipped in every arm at 0 violations.

KiCad's reports are written out here in its own form, so no KiCad is needed.

1. a track in such an area counts, on both sides, as one agreed row; one through two such areas is still one track;
2. what the given board already had there does not, and a new one beside it still does;
3. a KiCad too old to list such tracks: counted all the same, and no disagreement; KiCad's row for something check_drc does
   not grade (a part moved into the area): KICAD-ONLY;
4. the given board's rows are taken off kind by kind: a pad's edge row is not used up by the row of the track laid to it;
5. every kind that is not counted is named, less the given board's: KiCad's other errors, sizes, a kind cut off at its limit
   (and there the rows that may be the given board's or the run's);
6. an arm's row carries all of it, and its real count is the same with and without KiCad.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'py_tools', 'tests', os.path.join('tests', 'stress')):
    sys.path.insert(0, os.path.join(ROOT, _p))

import kicad_drc_compare as kdc  # noqa: E402
import ab_replay_grade as arg  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from kicad_writer import generate_rule_area_sexpr  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def board(work, name, segs=(), areas=1, width=0.3):
    b = RoutingBoard(w=40, h=30)
    for x1, y1, x2, y2, net in segs:
        b.seg(x1, y1, x2, y2, net, w=width, layer='F.Cu')
    for i in range(areas):
        b.items.append(generate_rule_area_sexpr(['F.Cu'], [(10, 10 + i), (20, 10 + i), (20, 20), (10, 20)], f'KO{i}',
                                                not_allowed=('tracks', 'vias', 'copperpour')))
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(p[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0, 'min_track_width': 0.2}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.3}]}}, f)
    return p


def row(kind, what, at, severity='error'):
    """a violation as kicad-cli writes one"""
    return {'type': kind, 'severity': severity, 'description': kind,
            'items': [{'description': d, 'pos': {'x': at[0], 'y': at[1]}} for d in what]}


def track(net, at):
    return row('items_not_allowed', [f'Track [{net}] on F.Cu, length 20.0000 mm'], at)


def grade(final, given, reports, version='10.0.6'):
    """compare_board_data with KiCad's reports given ({board file name: its violations})"""
    real = kdc.run_kicad_drc
    kdc.run_kicad_drc = lambda b: (kdc.take_kicad_report(
        {'kicad_version': version, 'violations': reports.get(os.path.basename(b), [])}), None)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return kdc.compare_board_data(final, clearance=0.2, baseline=given)
    finally:
        kdc.run_kicad_drc = real


def said(d, *keys):
    return str({k: d.get(k) for k in keys or ('kicad', 'check_drc', 'matched', 'kicad_only', 'checkdrc_only', 'keepout',
                                              'verdict')})


def main():
    work = tempfile.mkdtemp(prefix='krt_grade_ko_')
    try:
        given = board(work, 'given')
        sig = (5, 15, 25, 15, '/SIG')

        # 1
        one = board(work, 'one', [sig])
        d = grade(one, given, {'one.kicad_pcb': [track('/SIG', (5, 15))]})
        check('1. a track the run laid in a no-tracks area counts on both sides, and they agree',
              (d['check_drc'], d['kicad'], d['matched'], d['kicad_only'], d['checkdrc_only'], d['verdict'])
              == (1, 1, 1, 0, 0, 'CONSISTENT'), said(d))
        two = board(work, 'two', [sig], areas=2)
        d = grade(two, given, {'two.kicad_pcb': [track('/SIG', (5, 15))]})
        check('1. ...one track through two such areas is one row, as KiCad lists it',
              (d['check_drc'], d['matched'], d['checkdrc_only']) == (1, 1, 0), said(d))

        # 2
        d = grade(one, one, {'one.kicad_pcb': [track('/SIG', (5, 15))]})
        check('2. the given board had it there: not the run\'s', (d['check_drc'], d['kicad'], d['keepout']['inherited'])
              == (0, 0, 1), said(d))
        more = board(work, 'more', [sig, (5, 17, 25, 17, '/SIG2')])
        d = grade(more, one, {'one.kicad_pcb': [track('/SIG', (5, 15))],
                              'more.kicad_pcb': [track('/SIG', (5, 15)), track('/SIG2', (5, 17))]})
        check('2. ...a new one beside it still counts', (d['check_drc'], d['kicad'], d['matched']) == (1, 1, 1), said(d))

        # 3
        d = grade(one, given, {}, version='10.0.0')
        check('3. a KiCad that lists no such track: counted, and no disagreement',
              (d['check_drc'], d['kicad'], d['checkdrc_only'], d['verdict']) == (1, 0, 0, 'CONSISTENT'), said(d))
        d = grade(one, given, {}, version='10.0.6')
        check('3. ...one that would list it and does not disagrees', (d['checkdrc_only'], d['verdict']) == (1, 'DIVERGED'), said(d))
        d = grade(given, given, {'given.kicad_pcb': []})
        moved = [row('items_not_allowed', ['Footprint C7'], (15, 15))]
        clean = board(work, 'clean')
        d = grade(clean, given, {'clean.kicad_pcb': moved})
        check('3. ...a row check_drc has no eye for is KICAD-ONLY', (d['kicad'], d['kicad_only'], d['check_drc']) == (1, 1, 0), said(d))

        # 4
        edge = row('copper_edge_clearance', ['Segment on Edge.Cuts', 'Pad 2 [GND] of J5 on F.Cu'], (30, 28))
        laid = row('clearance', ['Track [GND] on F.Cu, length 2.0000 mm', 'Pad 1 [/A] of J5 on F.Cu'], (30, 28))
        d = grade(clean, given, {'given.kicad_pcb': [edge], 'clean.kicad_pcb': [laid, edge]})
        check('4. the pad\'s edge row of the given board takes its own twin, not the track\'s clearance row',
              [v['type'] for v in d['kicad_only_items']] == ['clearance'] and d['kicad_preexisting'] == 1,
              str(d['kicad_only_items']))
        new, old = (dict(type='clearance', nets=frozenset(n), pos=(1.0, 1.0)) for n in (('A', 'C'), ('A', 'B')))
        rest, n = kdc._subtract_baseline([new, old], [dict(old)])
        check('4. ...and within a kind the row of the same nets, not the first one there', (rest, n) == ([new], 1), str(rest))

        # 5
        mask = [row('solder_mask_bridge', [f'Pad {i} [/A] of U1 on F.Cu', 'Track [/B] on F.Cu'], (i, 3)) for i in range(3)]
        d = grade(clean, given, {'given.kicad_pcb': mask[:1], 'clean.kicad_pcb': mask})
        check('5. an error kind of KiCad\'s that is not counted is named, less the given board\'s',
              d['kicad_unclassified_new'] == {'solder_mask_bridge': 2} and d['kicad'] == 0
              and 'solder_mask_bridge=2' in kdc.left_out_line(d), said(d, 'kicad_unclassified_new', 'kicad'))
        thin = board(work, 'thin', [(5, 5, 25, 5, '/SIG')], width=0.15)
        d = grade(thin, given, {})
        check('5. ...a track under the board\'s minimum width too', d['checkdrc_left_out'] == {'track-width': 1}
              and d['check_drc'] == 0, said(d, 'checkdrc_left_out', 'check_drc'))
        d = grade(clean, given, {'clean.kicad_pcb': [row('hole_to_hole', [f'Via [N{i}] on F.Cu - B.Cu'], (i, 1)) for i in range(199)]})
        check('5. ...and a kind KiCad cuts off at its limit', d['kicad_capped'] == ['hole_to_hole'], said(d, 'kicad_capped'))
        d = grade(clean, given, {})
        full = [row('shorting_items', [f'Segment [<no net>] of J{i} on F.Cu', f'PTH pad 1 [N{i}] of J{i}'], (i, 2)) for i in range(400)]
        d = grade(clean, given, {'given.kicad_pcb': full[:199] + mask[:1], 'clean.kicad_pcb': full[150:349] + [edge]})
        check('5. ...where the given board is at the limit already, a row left over is named and not counted; other kinds are',
              d['kicad_uncompared'] == {'shorting_items': 150} and [v['type'] for v in d['kicad_only_items']] == ['copper_edge_clearance']
              and d['kicad'] == 1, said(d, 'kicad_uncompared', 'kicad', 'kicad_only'))
        near = [dict(v, type='clearance') for v in full[199:]]
        d = grade(clean, given, {'given.kicad_pcb': full[:199] + near, 'clean.kicad_pcb': near[:50] + full[:199] + near[50:]})
        d2 = grade(clean, given, {'given.kicad_pcb': [full[0]], 'clean.kicad_pcb': [near[0], dict(full[0], type='clearance')]})
        check('5. ...a short KiCad lists as a clearance on the other board is the same row',
              (d['kicad'], d['kicad_uncompared'], d2['kicad']) == (0, {}, 1), str((d['kicad'], d['kicad_uncompared'], d2['kicad'])))
        lap = [row('courtyards_overlap', [f'Footprint C{i}', 'Footprint U1'], (i, 1), 'warning') for i in (1, 2, 3)]
        d = grade(clean, given, {'given.kicad_pcb': lap[:1], 'clean.kicad_pcb': lap})
        check('5. ...and parts moved onto each other', d['courtyards_new'] == 2 and 'courtyards_overlap=2' in kdc.left_out_line(d),
              said(d, 'courtyards_new'))
        d = grade(clean, given, {})
        check('5. ...nothing left out: no line', kdc.left_out_line(d) == '', kdc.left_out_line(d))

        # 6
        real, run = kdc.KICAD_CLI, kdc.run_kicad_drc
        try:
            kdc.KICAD_CLI = sys.executable          # (any file that is there: the call itself is the stub below)
            kdc.run_kicad_drc = lambda b: (kdc.take_kicad_report({'kicad_version': '10.0.6', 'violations': [
                track('/SIG', (5, 15))] if os.path.basename(b) == 'one.kicad_pcb' else []}), None)
            with contextlib.redirect_stdout(io.StringIO()):
                r = arg.grade(one, '0.2', baseline=given)
            kdc.KICAD_CLI = os.path.join(work, 'not-there')
            with contextlib.redirect_stdout(io.StringIO()):
                r0, r1 = arg.grade(one, '0.2', baseline=given), arg.grade(thin, '0.2', baseline=given)
        finally:
            kdc.KICAD_CLI, kdc.run_kicad_drc = real, run
        check('6. an arm\'s row: the track is in its real count and named', (r['drc_real'], r['drc_keepout']) == (1, 1),
              str({k: r.get(k) for k in ('drc', 'drc_real', 'drc_keepout')}))
        check('6. ...beside what is left out', set(r['left_out']) == {
            'kicad', 'check_drc', 'fingers', 'courtyards_overlap', 'starved_thermal', 'track_dangling', 'kicad_capped',
            'kicad_uncompared'},
              str(r.get('left_out')))
        check('6. ...the same real count without KiCad', (r0['drc_real'], r1['drc_real']) == (1, 0),
              str((r0.get('drc_real'), r1.get('drc_real'))))
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f'{len(FAILS)} FAILED' if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
