#!/usr/bin/env python3
"""The Fanout tab's QFN lattice option, its wx-free half (kicad_routing_plugin/qfn_lattice_run.py), and the plan's
conversion of a recorded awx/qfn_lattice.py line (tests/stress/manifest_to_plan.py).

    python3 tests/test_qfn_lattice_gui_argv.py

1. the lattice's own --escalation default and choices, read from qfn_lattice.py's source, are its PARSER's (captured
   by running its main up to parse_args) -- 'off' -- and the choice's item 0 is that default (the plan reset
   selects item 0);
2. build_argv is the CLI's command: the bare `qfn_lattice.py BOARD OUT --component PART`; a --component a partner,
   in order, the part and repeats dropped; the sizes in their flag order, shortest exact spelling; --escalation only
   where it is not 'off'; --cap-room; --json-out; a bad escalation and a missing part refused;
3. parse_partners: spaces, commas or semicolons between references, each once, in order;
4. the round trip: a GUI command, recorded as record_invocation writes it, converts to ONE fanout step -- kind qfn, the
   part as its component, the lattice on, its partners, escalation, cap room and the shared sizes as plan params --
   and that step's params build the same command again; the bare command converts to the lattice on and nothing
   else; --rounds and --grid, which the tab has no control for, refuse the command by name;
5. summary_lines says each part's lanes, the ones with no way, and the net class an escalation declared;
6. result_apply.result_classes reads the classes a result's project puts nets in through its own patterns (the
   lattice's `lattice_rung`), not Default and not a class with no pattern of its own.
"""
import argparse
import json
import os
import shlex
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'awx'),
                os.path.join(ROOT, 'tests', 'stress')]
from kicad_routing_plugin import qfn_lattice_run as ql  # noqa: E402

failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + str(detail)) if detail and not cond else ''}")
    if not cond:
        failures.append(label)


def cli_parser():
    """qfn_lattice.py's own parser, captured at its main's parse_args (nothing runs past it)."""
    import qfn_lattice

    class Got(BaseException):
        pass
    got = {}
    real = argparse.ArgumentParser.parse_args

    def capture(self, args=None, namespace=None):
        got['p'] = self
        raise Got()
    argparse.ArgumentParser.parse_args = capture
    try:
        qfn_lattice.main(['a.kicad_pcb', 'b.kicad_pcb', '--component', 'U1'])
    except Got:
        pass
    finally:
        argparse.ArgumentParser.parse_args = real
    return got.get('p')


def main():
    print('1. the lattice\'s own escalation, from its parser')
    p = cli_parser()
    if p is None:
        print('BROKEN TEST: qfn_lattice.main built no parser')
        return 1
    esc = next(a for a in p._actions if '--escalation' in a.option_strings)
    ok("the default is the parser's ('off')", ql.DEFAULT_ESCALATION == esc.default == 'off',
       (ql.DEFAULT_ESCALATION, esc.default))
    ok("the choices are the parser's", ql.ESCALATIONS == tuple(esc.choices), (ql.ESCALATIONS, esc.choices))
    ok("item 0 is the default (the plan reset selects item 0)", ql.ESCALATIONS[0] == ql.DEFAULT_ESCALATION)
    flags = {o for a in p._actions for o in a.option_strings if o.startswith('--')}
    ok('every size flag build_argv passes is one the CLI takes', {f for _n, f in ql.SIZE_FLAGS} <= flags,
       sorted(flags))

    print('2. build_argv: the CLI\'s own command')
    base = ['py', '-u', '-X', 'utf8', ql.QFN_LATTICE_SCRIPT, 'in.kicad_pcb', 'out.kicad_pcb', '--component', 'U1']
    ok('defaults: the bare command', ql.build_argv('py', 'in.kicad_pcb', 'out.kicad_pcb', 'U1') == base)
    ok("'off' is the default, so not passed",
       ql.build_argv('py', 'in.kicad_pcb', 'out.kicad_pcb', 'U1', escalation='off') == base)
    argv = ql.build_argv('py', 'in.kicad_pcb', 'out.kicad_pcb', 'U1', partners=['J1', 'U1', 'J2', 'J1'],
                         escalation='board', cap_room=True,
                         sizes={'via_drill': 0.2, 'clearance': 0.1, 'track_width': 0.0889, 'via_size': None},
                         json_out='/w/l.json')
    want = base + ['--component', 'J1', '--component', 'J2', '--clearance', '0.1', '--track-width', '0.0889',
                   '--via-drill', '0.2', '--escalation', 'board', '--cap-room', '--json-out', '/w/l.json']
    ok('every option: partners in order (the part and repeats dropped), sizes in flag order', argv == want, argv)
    ok('a whole-mm size spelled as the bus step spells it',
       ql.build_argv('py', 'a', 'b', 'U1', sizes={'clearance': 1}) == ['py', '-u', '-X', 'utf8',
                                                                        ql.QFN_LATTICE_SCRIPT, 'a', 'b',
                                                                        '--component', 'U1', '--clearance', '1.0'])
    for bad, kw in (('an unknown escalation', dict(part='U1', escalation='max')),
                    ('no part', dict(part=''))):
        try:
            ql.build_argv('py', 'a', 'b', **kw)
            ok(f'{bad} refused', False)
        except ValueError:
            ok(f'{bad} refused', True)

    print('3. parse_partners')
    ok('spaces, commas, semicolons; each once, in order',
       ql.parse_partners(' J1, J2  J1 ;U3 ') == ['J1', 'J2', 'U3'], ql.parse_partners(' J1, J2  J1 ;U3 '))
    ok('empty and None: none', ql.parse_partners('') == [] and ql.parse_partners(None) == [])

    print('4. the recorded line -> the plan step -> the same command')
    import manifest_to_plan as m2p
    gui = ql.build_argv('/kicad/python3', '/w/input.kicad_pcb', '/w/lattice.kicad_pcb', 'U1', partners=['J1', 'J2'],
                        escalation='fab', cap_room=True,
                        sizes={'clearance': 0.12, 'track_width': 0.1, 'via_size': 0.45, 'via_drill': 0.2},
                        json_out='/w/lattice.json')
    recorded = ['python3', '-u', '-X', 'utf8'] + gui[4:]          # record_invocation's spelling of the child
    step = m2p.parse_command(shlex.split(' '.join(shlex.quote(a) for a in recorded)), cwd='/w')
    ok('one fanout step, kind qfn, the part its component',
       step and step.get('action') == 'fanout' and step.get('kind') == 'qfn' and step.get('component') == 'U1',
       step)
    params = (step or {}).get('params') or {}
    want = {'qfn_lattice': True, 'lattice_partners': ['J1', 'J2'], 'lattice_escalation': 'fab',
            'lattice_cap_room': True, 'clearance': 0.12, 'track_width': 0.1, 'via_size': 0.45, 'via_drill': 0.2}
    ok('the lattice on, its options and the shared sizes as plan params',
       {k: params.get(k) for k in want} == want, params)
    ok('no stray step key (the partners are params, not a selection)',
       set(step) - {'action', 'params', '_files', 'kind', 'nets', 'component'} == set(), sorted(step))
    again = ql.build_argv('/kicad/python3', '/w/input.kicad_pcb', '/w/lattice.kicad_pcb', step['component'],
                          partners=ql.parse_partners(' '.join(params['lattice_partners'])),
                          escalation=params['lattice_escalation'], cap_room=params['lattice_cap_room'],
                          sizes={n: params.get(n) for n, _f in ql.SIZE_FLAGS}, json_out='/w/lattice.json')
    ok("the step's params build the same command", again == gui, again)
    bare = m2p.parse_command(['python3', 'awx/qfn_lattice.py', 'a.kicad_pcb', 'b.kicad_pcb', '--component', 'U7'])
    ok('the bare command: the lattice on and nothing else',
       bare and bare['component'] == 'U7' and bare['params'] == {'qfn_lattice': True}, bare)
    for flag, val in (('--rounds', '2'), ('--grid', '0.05')):
        r = m2p.parse_command(['python3', 'awx/qfn_lattice.py', 'a.kicad_pcb', 'b.kicad_pcb', '--component', 'U7',
                               flag, val])
        ok(f'{flag} refuses the command by name', r and flag in (r.get('_refused') or ''), r)
    ok('qfn_lattice.py is no longer a refused tool', 'qfn_lattice.py' not in m2p.REFUSED_TOOLS)

    print('5. summary_lines')
    lines = ql.summary_lines({'parts': {'U1': {'lanes': 45, 'no_way': ['S07', 'S13'], 'vias': 37},
                                        'J1': {'lanes': 23, 'no_way': [], 'vias': 15}},
                              'escalation': {'U1': {'sizes': {'clearance': 0.1, 'track_width': 0.0889,
                                                              'via_diameter': 0.45, 'via_drill': 0.2}},
                                             'class': {'sizes': {'clearance': 0.1, 'track_width': 0.0889,
                                                                 'via_diameter': 0.45, 'via_drill': 0.2},
                                                       'nets': 47}}})
    ok("each part's lanes and the ones with no way",
       lines[:2] == ['U1: 45 lane(s), 43 out, 2 with no way, 37 via(s) -- no way: S07, S13',
                     'J1: 23 lane(s), 23 out, 0 with no way, 15 via(s)'], lines)
    ok('the rung a part was laid at, and the class declared',
       any(ln.startswith('U1 laid at a lower rung: clearance 0.1') for ln in lines)
       and any(ln.startswith('net class lattice_rung declared on 47 net(s)') for ln in lines), lines)
    ok('no summary: no lines', ql.summary_lines(None) == [])

    print('6. result_apply.result_classes')
    from kicad_routing_plugin import result_apply as ra
    td = tempfile.TemporaryDirectory()
    d = td.name
    with open(os.path.join(d, 'r.kicad_pro'), 'w') as fh:
        json.dump({'net_settings': {
            'classes': [{'name': 'Default', 'clearance': 0.2},
                        {'name': 'Wide', 'clearance': 0.3},
                        {'name': 'lattice_rung', 'clearance': 0.1, 'track_width': 0.0889, 'via_diameter': 0.45,
                         'via_drill': 0.2, 'diff_pair_gap': 0.25}],
            'netclass_patterns': [{'netclass': 'lattice_rung', 'pattern': '/A'},
                                  {'netclass': 'lattice_rung', 'pattern': '/B'},
                                  {'netclass': 'Default', 'pattern': '/C'}]}}, fh)
    rows = ra.result_classes(os.path.join(d, 'r.kicad_pcb'))
    ok("lattice_rung with its patterns and sizes; not Default, not a class with no pattern",
       rows == [{'name': 'lattice_rung', 'patterns': ['/A', '/B'],
                 'sizes': {'clearance': 0.1, 'track_width': 0.0889, 'via_diameter': 0.45, 'via_drill': 0.2,
                           'diff_pair_gap': 0.25}}], rows)
    ok('no project: none', ra.result_classes(os.path.join(d, 'none.kicad_pcb')) == [])
    td.cleanup()

    print('\nFAILED: ' + ', '.join(failures) if failures else '\nALL OK')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
