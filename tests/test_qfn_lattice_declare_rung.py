#!/usr/bin/env python3
"""qfn_lattice.declare_rung: the net class an escalated lattice declares, on a board with a project and without one.

`qfn_lattice.py --escalation board|fab` declares the rung it laid a part at as a net class `lattice_rung` on the part's
lanes' nets, in the output's .kicad_pro. A board with no project used to crash there (FileNotFoundError: the sibling
copy carried nothing), after the whole lattice had run. It now gets the minimal project fix_project_for_output seeds,
and the class is declared all the same. With a project, the class takes the Default class's other fields, found by
name, and Board Setup minimums are lowered to it, never raised.
"""
import json
import os
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(REPO, 'awx'), os.path.join(REPO, 'py_router')]

import qfn_lattice  # noqa: E402

SZ = dict(clearance=0.127, track_width=0.127, via_diameter=0.45, via_drill=0.2)
RUN = dict(clearance=0.3, track_width=0.3, via_diameter=0.6, via_drill=0.3)
REPORTS = {'U1': {'exits': {'/A': 1, '/B': 2}, 'no_way': ['/C']}}

fails = 0


def check(what, ok, detail=''):
    global fails
    print(('PASS: ' if ok else 'FAIL: ') + what + (f' ({detail})' if detail and not ok else ''))
    fails += not ok


with tempfile.TemporaryDirectory() as d:
    # No project beside the output: seeded, the class declared on every lane's net.
    pro = os.path.join(d, 'none.kicad_pro')
    decl = qfn_lattice.declare_rung(pro, {'U1': SZ}, REPORTS, RUN)
    check('no project: the output gets one', os.path.isfile(pro))
    p = json.load(open(pro))
    cls = [c for c in p['net_settings']['classes'] if c['name'] == 'lattice_rung']
    check('no project: lattice_rung declared at the rung', len(cls) == 1 and all(abs(cls[0][k] - v) < 1e-9 for k, v in SZ.items()), cls)
    pats = sorted(x['pattern'] for x in p['net_settings']['netclass_patterns'] if x['netclass'] == 'lattice_rung')
    check('no project: on the lanes\' nets, the laid and the unlaid', pats == ['/A', '/B', '/C'], pats)
    check('no project: the declaration says so', decl.get('class', {}).get('nets') == 3, decl)

    # A project with a Default class not first: the template is the Default class, by name; minimums lowered only.
    pro2 = os.path.join(d, 'with.kicad_pro')
    json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.2, 'min_track_width': 0.1}}},
               'net_settings': {'classes': [{'name': 'Power', 'clearance': 0.5, 'track_width': 1.0, 'via_diameter': 1.0,
                                             'via_drill': 0.5, 'wire_width': 6},
                                            {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6,
                                             'via_drill': 0.3, 'wire_width': 7}],
                                'netclass_patterns': [{'netclass': 'Power', 'pattern': '/VCC'}]}}, open(pro2, 'w'))
    qfn_lattice.declare_rung(pro2, {'U1': SZ}, REPORTS, RUN)
    p = json.load(open(pro2))
    cls = [c for c in p['net_settings']['classes'] if c['name'] == 'lattice_rung'][0]
    check('with project: the class takes the Default class\'s other fields', cls.get('wire_width') == 7, cls)
    check('with project: the other classes and patterns kept',
          [c['name'] for c in p['net_settings']['classes']] == ['Power', 'Default', 'lattice_rung']
          and {'netclass': 'Power', 'pattern': '/VCC'} in p['net_settings']['netclass_patterns'])
    rr = p['board']['design_settings']['rules']
    check('with project: a minimum above the rung lowered, one below it kept',
          abs(rr['min_clearance'] - 0.127) < 1e-9 and abs(rr['min_track_width'] - 0.1) < 1e-9, rr)

print('ALL OK' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
