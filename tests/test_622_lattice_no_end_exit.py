#!/usr/bin/env python3
"""A lane the ball lattice gives no end at the group's sizes sends the group a rung down its escalation, and where no
rung gives it one the group is laid with the lanes that have ends and the rest handed on, named, to the step's router
(awx/lattice_group.py: solve, handed_on; awx/group_ends.py: the lattice's --rungs-below; awx/route_bus.py:
_escalated, bus_leftovers).

The lattice path ended 1 where one bus net was left with no end at one of its arrays, and the step routed nothing of
the whole group: no rung tried, no lane laid, the bus handed on as it came. The menus path has had an exit for "no
room at these sizes, room on a rung below" (group_ends.NO_ROOM) that the group's escalation answers.

  1. the lattice's exit (handed_on): every net with its ends -- 0; a net with none and a rung below these sizes --
     NO_ROOM, the lanes named; a net with none and no rung below -- 0, the field standing with the lanes that have
     ends and the rest named HANDED ON;
  2. the step: a group whose first run has a lane with no end is routed again a rung down, the rung told the rungs
     below it; where that rung gives every lane its ends, it stands, clean;
  3. ...where no rung does, the last rung lays the group without the lane and stands, the lane open in its grade and
     the step's router's to route (bus_leftovers names it), the bus's own summary refusing it as a net with no ends in
     group.json; no run of the group ends with nothing routed;
  4. an array in which no track passes between two vias of the first sizes, a designer's own 0.8 mm vias at 1 mm pitch (negotiated_buses.no_line): the same, a rung down, before anything is
     read or searched. (The search of the ends raised an error there, and every bus of the group was handed on as it came, though the board's rules allowed a via with room beside it.)
  5. where the last sizes leave more lanes without an end than the step's remedies mend (route_bus.HOPELESS), the group is given up there, and none of its lanes is laid.

    python3 tests/test_622_lattice_no_end_exit.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import awx_settings  # noqa: E402
import group_ends as ge  # noqa: E402
import lattice_group as LG  # noqa: E402
import route_bus as rb  # noqa: E402

BAD, N = [], [0]
SIZES = dict(clearance_ceiling=0.1, track_width=0.12, fanout_track_width=0.12, via_size=0.45, via_drill=0.3)
LANE = 'S13'            # the lane the lattice gives no end at the first sizes
quiet = lambda *a_, **k_: None       # noqa: E731
_U, _NETS = [0], {}


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def _uid():
    _U[0] += 1
    return f"d0000000-0000-0000-0000-{_U[0]:012d}"


def _array(ref, x, prefix):
    """a 7 x 7 array of round pads at 1 mm, each on a net of its own"""
    s = (f'(footprint "lib:{ref}_fp" (layer "F.Cu") (uuid "{_uid()}")\n  (at {x} 100 0)\n'
         f'  (property "Reference" "{ref}" (at 0 -12 0) (layer "F.SilkS") (uuid "{_uid()}") '
         f'(effects (font (size 1 1) (thickness 0.15))))\n')
    k = 0
    for i in range(7):
        for j in range(7):
            k += 1
            net = f'{prefix}{k}'
            s += (f'  (pad "{"ABCDEFG"[i]}{j + 1}" smd circle (at {j - 3.0} {i - 3.0}) (size 0.4 0.4) (layers "F.Cu")'
                  f' (net {_NETS.setdefault(net, len(_NETS) + 1)} "{net}") (uuid "{_uid()}"))\n')
    return s + ')\n'


def _board(td):
    """two arrays sharing their nets, four copper layers"""
    parts = [_array('U1', 100, 'S'), _array('U2', 115, 'S')]
    path = os.path.join(td, 'bus.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
                 ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
                 ' (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) '
                 '(25 "Edge.Cuts" user) (5 "F.SilkS" user "F.Silkscreen"))\n'
                 ' (setup (pad_to_mask_clearance 0))\n (net 0 "")'
                 + ''.join(f' (net {i} "{n}")' for n, i in _NETS.items()) + '\n'
                 f' (gr_rect (start 90 90) (end 125 110) (stroke (width 0.05) (type default)) (fill no) '
                 f'(layer "Edge.Cuts") (uuid "{_uid()}"))\n' + ''.join(parts) + ')\n')
    return path


# 1. the lattice's exit
with tempfile.TemporaryDirectory() as td:
    def said(rc, below, without):
        with open(os.path.join(td, 'group.json'), 'w') as f:
            json.dump({'buses': {'U2': dict({'plan': {}}, **({'without': without} if without else {}))}}, f)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            got = LG.handed_on(td, rc, below)
        return got, buf.getvalue()
    got, text = said(0, True, None)
    check('1. every net with its ends: 0, nothing said', got == 0 and not text, (got, text))
    got, text = said(1, True, [LANE])
    check('1. a lane with no end and a rung below: NO_ROOM, the rung\'s to answer', got == ge.NO_ROOM, got)
    check('1. ...the lane named', LANE in text and 'a rung below' in text, text)
    got, text = said(1, False, [LANE])
    check('1. a lane with no end and no rung below: 0, the field standing', got == 0, got)
    check('1. ...the lane named as handed on', LANE in text and 'HANDED ON' in text, text)


class Runs:
    """negotiated_buses' stand-in, as the lattice path now answers: a run with a rung below it whose lattice gives
    LANE no end ends NO_ROOM; the last rung -- none below -- lays the group without LANE where `at_last` says it has
    none there either, else with every lane"""

    def __init__(self, at_last):
        self.at_last, self.below, self.sizes = at_last, [], []

    def route_grouped(self, board, out, buses, k=None, inproc=False, log=print, json_out=None,
                      t0=None, start=None, rungs_below=None, **sizes):
        self.below.append(list(rungs_below or ()))
        self.sizes.append(sizes)
        if rungs_below:
            json.dump({'out': out, 'ends': {'exit': 7}}, open(json_out, 'w'))
            return 1, []
        open(out, 'w').close()
        lanes = [f'S{i}' for i in range(1, 50)]
        laid = [n for n in lanes if not (self.at_last and n == LANE)]
        bus_sj = os.path.join(os.path.dirname(out), os.path.basename(out)[:-10] + '.U2.summary.json')
        json.dump({'src': 'U1', 'dest': 'U2', 'routed': laid,
                   'refused': {LANE: 'no ends in the group\'s model'} if self.at_last else {}}, open(bus_sj, 'w'))
        json.dump({'board': board, 'buses': [{'src': 'U1', 'dest': 'U2', 'exit': 0, 'summary': bus_sj}],
                   'grade': {'open': [LANE] if self.at_last else [], 'drc': {'n': 0}, 'walled': {'walled': []}}},
                  open(json_out, 'w'))
        return (1 if self.at_last else 0), []


def escalated(td, board, at_last):
    out, js = os.path.join(td, 'g.kicad_pcb'), os.path.join(td, 'g.summary.json')
    nb = Runs(at_last)
    with awx_settings.given({**awx_settings.environ(), rb.ESCALATION_SETTING: 'fab'}):
        rungs = rb._ladder(board, SIZES)[2]
        code, _g = nb.route_grouped(board, out, [('U1', 'U2')], json_out=js, rungs_below=rb._below(rungs), **SIZES)
        sj = json.load(open(js))
        got = rb._escalated(board, out, js, code, sj, [('U1', 'U2')], None, False, quiet, nb, SIZES)
    return got, nb, rungs


with tempfile.TemporaryDirectory() as td:
    board = _board(td)
    pcb = rb.parse_kicad_pcb_quiet(board)
    check('LIVENESS: both parts are ball arrays', rb.is_array(pcb.footprints['U1']) and rb.is_array(pcb.footprints['U2']))
    # 2. a rung gives the lane its end
    got, nb, rungs = escalated(td, board, at_last=False)
    check('LIVENESS: the ladder has rungs below the sizes', len(rungs) >= 2, len(rungs))
    check('2. the first run ends with no room, nothing laid at its sizes', nb.below[0] == rb._below(rungs), nb.below[0])
    check('2. ...the group is routed again a rung down, each rung told the rungs below it',
          nb.below[1:] == [rb._below(rungs[i:]) for i in range(1, len(nb.below))], nb.below)
    check('2. ...the finer via first: no rung\'s via larger than the one before',
          all(a['via_size'] >= b['via_size'] for a, b in zip(nb.sizes[1:], nb.sizes[2:])), [s_['via_size'] for s_ in nb.sizes])
    check('2. ...the rung that gives every lane its ends stands, clean', rb._group_key(got[3]) == (0, 0, 0)
          and got[0].endswith(f'.rung{len(rungs)}.kicad_pcb'), (got[0], rb._group_key(got[3])))
with tempfile.TemporaryDirectory() as td:
    board = _board(td)
    pcb = rb.parse_kicad_pcb_quiet(board)
    # 3. no rung gives it one
    got, nb, rungs = escalated(td, board, at_last=True)
    check('3. no rung gives the lane an end: the last rung lays the group without it, and stands',
          os.path.isfile(got[0]) and got[0].endswith(f'.rung{len(rungs)}.kicad_pcb') and rb._group_key(got[3]) == (1, 0, 0),
          (got[0], rb._group_key(got[3])))
    check('3. ...no run of the group ends with nothing routed but the ones a rung below answers',
          all(b_ for b_ in nb.below[:-1]) and nb.below[-1] == [], nb.below)
    lo = rb.bus_leftovers(pcb, got[3], 'U1')
    check('3. ...the lane handed on, named, to the step\'s router', [n for r_ in lo for n in r_['names']] == [LANE], lo)
    bus_sj = json.load(open(got[3]['buses'][0]['summary']))
    check('3. ...and the bus\'s own summary refuses it as a net with no ends in the group\'s model',
          bus_sj['refused'].get(LANE) == 'no ends in the group\'s model', bus_sj['refused'])

with tempfile.TemporaryDirectory() as td:
    # 4. no line for a track at the first sizes
    import negotiated_buses as nbs
    board, wide, pair = _board(td), dict(clearance_ceiling=0.1, track_width=0.5, fanout_track_width=0.5, via_size=0.8, via_drill=0.4), [('U1', 'U2')]
    with awx_settings.given({**awx_settings.environ(), rb.ESCALATION_SETTING: 'fab'}):
        run, _policy, rungs = rb._ladder(board, wide)
        with rb._installed(run):
            shut = nbs.no_line(board, pair)
        with rb._installed(rungs[-1]):
            free = nbs.no_line(board, pair)
    check('4. both arrays shut at the first sizes, with how far apart their balls stand; neither at the last', [(r_, round(mm, 3)) for r_, mm in shut] == [('U1', 1.0), ('U2', 1.0)] and free == [], (shut, free))
    out, js, told, real = os.path.join(td, 'g.kicad_pcb'), os.path.join(td, 'g.summary.json'), [], nbs._capture_all

    def asked(*_a, **_k):
        told.append('CAPTURED')
        return {'U2': False}
    nbs._capture_all = asked
    try:
        with awx_settings.given({**awx_settings.environ(), rb.ESCALATION_SETTING: 'fab'}), rb._installed(run):
            got = nbs.route_grouped(board, out, pair, None, True, told.append, js, rungs_below=rb._below(rungs), **wide)
            sj = json.load(open(js))
            nbs.route_grouped(board, out, pair, None, True, told.append, None, rungs_below=None, **wide)
    finally:
        nbs._capture_all = real
    check('4. the group ends there with no room, a rung below to answer, and no bus of it is read', got == (1, []) and rb._no_room(sj) and sj['ends']['no_line'] == ['U1', 'U2'] and 'no track passes between two vias of U1' in told[0]
          and told.index('CAPTURED') > 1, (got, sj, told))

with tempfile.TemporaryDirectory() as td:
    # 5. too many without an end
    import types
    board, out, js, laid, said, real = _board(td), os.path.join(td, 'g.kicad_pcb'), os.path.join(td, 'g.summary.json'), [], [], (nbs._capture_all, nbs.subprocess, nbs.route_on_field)

    def ended(n):
        """the ends' process, which leaves `n` lanes of the bus without one"""
        def popen(argv, **_k):
            os.makedirs(argv[argv.index(next(a_ for a_ in argv if a_.endswith('group_ends.py'))) + 2], exist_ok=True)
            with open(os.path.join(td, 'g.bus', 'group', 'group.json'), 'w') as f:
                json.dump({'buses': {'U2': {'without': [f'S{i}' for i in range(n)]} if n else {}}}, f)
            return types.SimpleNamespace(poll=lambda: 0, returncode=0, pid=0)
        return types.SimpleNamespace(Popen=popen, STDOUT=-2)
    nbs._capture_all, nbs.route_on_field = lambda *_a, **_k: {'U2': True}, lambda *_a, **_k: (laid.append(1), (0, ['laid']))[1]
    stop, nbs.step_processes.stop = nbs.step_processes.stop, lambda _p: None
    got = []
    try:
        for n in (rb.HOPELESS, rb.HOPELESS + 1):
            nbs.subprocess = ended(n)
            got.append(nbs.route_grouped(board, out, pair, None, True, said.append, js, rungs_below=None, **SIZES))
    finally:
        (nbs._capture_all, nbs.subprocess, nbs.route_on_field), nbs.step_processes.stop = real, stop
    sj = json.load(open(js))
    check('5. as many lanes without an end as the remedies mend: the others are laid; one more: the group is given up, nothing laid, and says so', got == [(0, ['laid']), (1, [])] and laid == [1]
          and sj['given_up'] == [rb.HOPELESS + 1, 0, 0] and 'GIVEN UP before any is laid' in said[-1] and not rb._no_room(sj) and rb._group_key(sj)[0] == float('inf'), (got, laid, sj, said[-1:]))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
if BAD:
    print('FAILED:\n  ' + '\n  '.join(BAD))
    sys.exit(1)
