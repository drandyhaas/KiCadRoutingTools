#!/usr/bin/env python3
"""The autorouter asks KiCad before it says that nothing is open.

Its grade reads a pour off a model of the pour's fill, and on a designer's own
pour a net can be whole there and open in KiCad (a thermal pad's ring cuts the
pour in two). So the finished board goes to KiCad's own check, and the nets it
finds unconnected are routed once more, alone (autoroute.join_by_kicad): those
the route passes left open as well, where one has a way as the board lies now and was
not asked for with one a moment before, for the steps after them move tracks, and a
ground pin that two pairs had shut in had room for its via on the finished board.

  1. on a scripted chain: no such net, or only such as no track can join as the
     board is drawn: no step, and the row says why; one, and
     route.py is run for it with nothing ripped; the board ships where KiCad
     then finds fewer and the grade is no worse, and else the one before it
  1b. before the supplies are drawn wide, right after the last step that moves a
     track, what is still open is asked for by itself (autoroute.ask_again): only
     where one has a way as the tracks lie now, at the finest sizes of the route
     step, and what stands in its way may be laid again; kept with fewer open and
     no violation more. Not where no route pass finished
  2. kicad_oracle.links_on_the_board counts the links by net and leaves out
     those that end off the board, those between two boards of a panel and pins
     the design leaves unconnected (two parts may name theirs alike); for
     one pour under both boards, which KiCad reports as two ends at one point
     on neither, its own fill says whether each board's copper is one piece
  3. with KiCad: a board whose pour is cut that way, called whole by our grade,
     finished by the autorouter: KiCad finds nothing unconnected on it

    python3 tests/test_kicad_has_the_last_word.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]
RUN_ALL_TIMEOUT = 600

import autoroute                                                 # noqa: E402
import kicad_exact_fill                                          # noqa: E402
import kicad_oracle                                              # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


class Scripted(autoroute.ChainEvents):
    """a chain whose steps, grades and KiCad are given"""

    def __init__(self, links, after=None, graded=None):
        self.links, self.after, self.graded, self.ran, self.steps, self.cur = links, after, graded, [], [], None
        self.held = None

    def kicad_links(self, board):
        return self.links if board == 'b' else self.after

    def run(self, kind, args, tag, parent=None, hold=False):
        self.ran.append((kind, tag, args))
        self.started.add(tag)
        return ('o' if self.graded != 'failed' else None), None, None

    def grade(self, board, before=None):
        return self.graded

    way = 'GND',

    def ways_from(self, board, nets, pairs, sizes, *_more):
        self.asked = board, nets, sizes
        return {'way': [n for n in nets if n in self.way], 'without': [], 'ground': {}}


def asked_again():
    a = dict(clearance=.1, track=.15, via=.45, drill=.2, grid=.1, later_grid=.05, layers=['F.Cu', 'In1.Cu'], layer_costs=['1.0', '-1'], power_nets=['GND', 'VCC'], globs={},
             power_widths={'GND': .3, 'VCC': .5}, size_rungs=[dict(name='standard', clearance=.1, track=.15), dict(name='floor', clearance=.09, track=.09, via=.3, drill=.15)])
    two = dict(open=2, open_nets=['GND', 'SIG'], drc=2, joins=2)
    one, none, worse = dict(two, open=1, open_nets=['GND']), dict(two, open=0, open_nets=[]), dict(two, open=0, open_nets=[], drc=3)
    drawn = dict(one, as_drawn={'nets': {'GND': {'why': 'overlap', 'at': ['NT1.1 x NT2']}}, 'said': []})
    for what, chain, way, grade, ships, ran, says in (
            ('nothing open: no pass', Scripted(None, None, none), (), none, 'b', 0, 'no open net left'),
            ('open, and no way as the tracks lie: no pass', Scripted(None, None, none), (), two, 'b', 0, 'no net left open has a way'),
            ('open, for good as the board is drawn: no pass', Scripted(None, None, none), ('GND',), drawn, 'b', 0, 'no open net left'),
            ('one of two has a way: both asked for, and one fewer open', Scripted(None, None, one), ('GND',), two, 'o', 1, None),
            ('as many open after it: the board before it', Scripted(None, None, two), ('GND',), two, 'b', 1, None),
            ('a violation more: the board before it', Scripted(None, None, worse), ('GND',), two, 'b', 1, None),
            ('the pass failed: the board before it', Scripted(None, None, 'failed'), ('GND',), two, 'b', 1, None)):
        chain.way, said = way, io.StringIO()
        with contextlib.redirect_stdout(said):
            board, _g = autoroute.ask_again(chain, a, 'b', grade)
        check('1b. ' + what, (board, len(chain.ran)) == (ships, ran) and (says is None or says in said.getvalue()), (board, chain.ran, said.getvalue()))
        check('   ...who had a way and is open still is kept in mind', chain.in_vain == ({'GND'} if ran else frozenset()), chain.in_vain)
        if ran:
            kind, tag, args = chain.ran[0]
            at = {k: args[args.index(k) + 1] for k in ('--track-width', '--via-size', '--grid-step', '--rip-existing-nets', '--power-nets-widths', '--layer-costs')}
            check('   by themselves, at the finest sizes, on the later grid, what is in the way laid again, no supply narrower for it', (kind, tag) == ('route', 'route_again')
                  and args[args.index('--nets') + 1:args.index('--nets') + 3] == [autoroute._glob('GND'), autoroute._glob('SIG')] and at == {
                      '--track-width': '0.09', '--via-size': '0.3', '--grid-step': '0.05', '--rip-existing-nets': '*', '--power-nets-widths': '0.3', '--layer-costs': '1.0'}, (kind, tag, args))


def scripted():
    a = dict(clearance=.1, track=.15, via=.45, drill=.2, grid=.05, layers=['F.Cu', 'B.Cu'], layer_costs=['1.0', '-1'],
             power_nets=['GND'], globs={}, fine_via=.25, fine_drill=.15)
    whole = dict(open=0, open_nets=[], drc=2, joins=0)
    worse = dict(whole, drc=3)
    left = dict(open=1, open_nets=['GND'], drc=2, joins=1)
    drawn = dict(whole, as_drawn={'nets': {'TIE': {'why': 'overlap', 'at': ['NT1.1 x NT2']}}, 'said': []})
    shut = Scripted({'GND': 1, 'SIG': 1}), Scripted({'GND': 1, 'SIG': 1}, {'SIG': 1}, dict(left, open_nets=['SIG']))
    for s in shut:
        s.way = ()
    before = Scripted({'GND': 1})
    before.in_vain = {'GND'}
    for what, chain, grade, want, ran, says in (
            ('left open by the route passes, and no way as the board lies: no step', shut[0], dict(left, open=2, open_nets=['GND', 'SIG']), ('b', {'GND': 1, 'SIG': 1}), 0, 'has a way on the board as it lies'),
            ('...beside one that our grade calls whole: a step for that one', shut[1], dict(left, open_nets=['SIG']), ('o', {'SIG': 1}), 1, None),
            ('...with a way, and asked for with it before: no step', before, left, ('b', {'GND': 1}), 0, 'but those asked for before'),
            ('no KiCad: no step', Scripted(None), whole, ('b', None), 0, 'KiCad gave no answer'),
            ('nothing unconnected: no step', Scripted({}), whole, ('b', {}), 0, 'KiCad finds nothing unconnected'),
            ('what the route passes left open: asked once more, and joined', Scripted({'GND': 1}, {}, whole), left, ('o', {}), 1, None),
            ('...and not joined: the board before it', Scripted({'GND': 1}, {'GND': 1}, left), left, ('b', {'GND': 1}), 1, None),
            ('...with no KiCad: by our own grade', Scripted(None, None, whole), left, ('o', None), 1, None),
            ('...and not joined by that', Scripted(None, None, left), left, ('b', None), 1, None),
            ('only what no track can join as the board is drawn: no step', Scripted({'TIE': 1}), drawn, ('b', {'TIE': 1}), 0, 'as the board is drawn'),
            ('and one more beside it: a step for that one', Scripted({'TIE': 1, 'GND': 2}, {'TIE': 1}, drawn), drawn, ('o', {'TIE': 1}), 1, None),
            ('one more, and joined: it ships', Scripted({'GND': 2}, {}, whole), whole, ('o', {}), 1, None),
            ('no fewer after the step: the board before it', Scripted({'GND': 2}, {'GND': 2}, whole), whole, ('b', {'GND': 2}), 1, None),
            ('a violation more: the board before it', Scripted({'GND': 2}, {}, worse), whole, ('b', {'GND': 2}), 1, None),
            ('the step failed: the board before it', Scripted({'GND': 2}, None, 'failed'), whole, ('b', {'GND': 2}), 1, None)):
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            board, _g, links = autoroute.join_by_kicad(chain, a, 'b', grade)
        check(what, (board, links) == want and len(chain.ran) == ran and (says is None or says in said.getvalue()),
              (board, links, chain.ran, said.getvalue()))
        if ran:
            kind, tag, args = chain.ran[0]
            at = {k: args[args.index(k) + 1] for k in ('--nets', '--max-ripup', '--power-nets-widths')}
            check('   route.py for that net alone, nothing ripped, at its power width', (kind, tag, at) == (
                'route', 'kicad_links', {'--nets': autoroute._glob('GND'), '--max-ripup': '0', '--power-nets-widths': '0.3'}), (kind, tag, args))


def counted(tmp):
    path = os.path.join(tmp, 'panel.kicad_pcb')
    write_board(path, [('A', 4, 4, 'G', 'F.Cu', 1, 1), ('B', 16, 16, 'G', 'F.Cu', 1, 1), ('C', 30, 4, 'G', 'F.Cu', 1, 1),
                       ('E', 24.5, 25, 'S', 'F.Cu', 1, 1), ('F', 4, 10, 'S', 'F.Cu', 1, 1)], [], [])
    text = open(path).read()
    more = ''.join(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))\n'
                   for x1, y1, x2, y2 in ((25, 0, 45, 0), (45, 0, 45, 20), (45, 20, 25, 20), (25, 20, 25, 0)))
    open(path, 'w').write(text.rstrip()[:-1] + more + ')\n')
    P, Q = (lambda x, y, k='pad': (x, y, 'F.Cu', k)), (0.5, 0.5, 'F.Cu', 'zone')
    links = [('G', P(4, 4), P(16, 16)), ('G', P(16, 16), Q), ('G', P(16, 16), P(30, 4)), ('S', P(4, 10), P(24.5, 25)),
             ('unconnected-(J1-Pad4)', P(4, 4), P(16, 16))]
    was = kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli
    fill_was = kicad_exact_fill.refill_islands
    try:
        kicad_oracle.find_kicad_cli = lambda: 'kicad-cli'
        for given, want in ((links, {'G': 2}), ([], {}), (None, None)):
            kicad_oracle.kicad_unconnected = lambda *a, **k: given
            with contextlib.redirect_stdout(io.StringIO()):
                got = kicad_oracle.links_on_the_board(path)
            check(f'2. {len(given) if given is not None else "no"} link(s) named by KiCad: {want}', got == want, got)
        ring = lambda x1, y1, x2, y2: [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
        O = (-3.0, -3.0, 'F.Cu', 'zone')
        kicad_oracle.kicad_unconnected = lambda *a, **k: [('G', O, O)]
        for fill, want, what in (([ring(1, 1, 19, 19), ring(26, 1, 44, 19)], {}, 'one piece on each board'),
                                 ([ring(1, 1, 8, 19), ring(10, 1, 19, 19), ring(26, 1, 44, 19)], {'G': 1}, 'two on one of them'),
                                 (None, {'G': 1}, 'and its fill cannot be had')):
            kicad_exact_fill.refill_islands = lambda f: fill and {('G', 'F.Cu'): fill}
            with contextlib.redirect_stdout(io.StringIO()):
                got = kicad_oracle.links_on_the_board(path)
            check(f'   a pour under both boards, {what}: {want}', got == want, got)
        kicad_oracle.find_kicad_cli = lambda: None
        check('   and no KiCad: None', kicad_oracle.links_on_the_board(path) is None)
    finally:
        kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli = was
        kicad_exact_fill.refill_islands = fill_was


def finished(tmp):
    from kicad_exact_fill import find_kicad_python
    if kicad_oracle.find_kicad_cli() is None or find_kicad_python() is None:
        print('3. not run: no KiCad here')
        return
    path, out = os.path.join(tmp, 'cut.kicad_pcb'), os.path.join(tmp, 'done.kicad_pcb')
    # the pour of G on the back, cut between the via over the pad P and the rest by that pad's thermal ring
    # (test_thermal_pad_keeps_its_track); the front pad V stands on the via
    write_board(path, [('P', 10, 10, 'G', 'B.Cu', 1.2, 1.2), ('Q', 4, 16, 'G', 'B.Cu', 1.0, 1.0), ('Y', 16, 4, 'G', 'th', 1.0, 1.0),
                       ('V', 9.2, 8.4, 'G', 'F.Cu', .5, .5), ('S1', 8.6, 5, 'S', 'B.Cu', .3, .3), ('S2', 11.4, 5, 'S', 'B.Cu', .3, .3)],
                [('G', 'B.Cu', FULL)], [(8.6, 5, 8.6, 15, 'S', 'B.Cu'), (11.4, 5, 11.4, 15, 'S', 'B.Cu'), (8.6, 5, 11.4, 5, 'S', 'B.Cu'),
                                        (9.7, 8.6, 11.4, 8.6, 'S', 'B.Cu')])
    text = open(path).read().replace('(connect_pads yes', '(connect_pads').replace('(thermal_gap 0.3)', '(thermal_gap 0.5)')
    open(path, 'w').write(text.rstrip()[:-1] + '\t(via (at 9.2 8.4) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1) '
                          '(uuid "00000000-0000-0000-0000-000000000001"))\n)\n')
    with contextlib.redirect_stdout(io.StringIO()):
        before = kicad_oracle.links_on_the_board(path)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), path, out, '--finish'],
                       capture_output=True, text=True, cwd=ROOT)
    m = re.search(r'^AUTOROUTE_SUMMARY: (.*)$', r.stdout, re.M)
    s = json.loads(m.group(1)) if m else {}
    first = next((json.loads(l.split(': ', 1)[1]) for l in r.stdout.splitlines()
                  if l.startswith('AUTOROUTE_STEP') and '"input"' in l and '"done"' in l), {})
    check('3. KiCad finds the pour cut, and our grade calls the board whole', before == {'G': 1} and (first.get('grade') or {}).get('open') == 0,
          (before, first))
    check('   finished: KiCad finds nothing unconnected', r.returncode == 0 and s.get('kicad_links') == {} and s.get('final_tag') == 'kicad_links',
          (r.returncode, s, r.stderr[-300:]))
    if os.path.isfile(out):
        with contextlib.redirect_stdout(io.StringIO()):
            after = kicad_oracle.links_on_the_board(out)
        check('   on the board that ships too', after == {}, after)


def main():
    print('1. what the last step does')
    scripted()
    asked_again()
    with tempfile.TemporaryDirectory() as tmp:
        counted(tmp)
        finished(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
