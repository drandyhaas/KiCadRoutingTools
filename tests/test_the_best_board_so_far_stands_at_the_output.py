#!/usr/bin/env python3
"""THE BEST BOARD SO FAR STANDS AT THE AUTOROUTER'S OUTPUT from the first route pass that is kept on (autoroute.Output): a run that is stopped, by hand or by a
time limit, leaves that and not nothing.

  python3 tests/test_the_best_board_so_far_stands_at_the_output.py

1. a worse board never takes the place of a better one; one as good does where it is a finished one, through the last steps; one that could not be graded never.
2. it stands there as a finished one will: with its project and its rules, a sibling of an earlier board gone, in the board's own frame though the chain routes
   in another, and without the locks the bus step set on its lanes (the user's own stay).
3. never half written: where the copy fails the board before stands whole, and the run goes on; a process that is killed while it writes one board after another
   leaves one of them whole, with the project of the same one.
4. every route pass that is the best so far is given to it, one that is not kept is not, nor the best at finer sizes that is no better than the best of all; and
   so is the board after each of the last steps.
5. a whole run on a real board, killed after its first pass: the board is there, with its project, and grades as the run said; interrupted (Ctrl-C) it ends with
   exit code 130 and says what stands where; interrupted before that, that nothing does.
"""
import contextlib
import io
import json
import os
import random
import re
import signal
import subprocess
import sys
import tempfile
import time
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402
import board_frame  # noqa: E402
from pull_straight import LANES  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]
SMALL = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
NETS = ['', 'A', 'B', 'C']


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {detail}' if detail != '' and not ok else ''))


def write(path, joined, rules=False, locked='', lanes='', more=0):
    """three nets of two pads each; those of JOINED have a track, LOCKED ones a locked one; its project says who it is, and which nets are LANES of the bus step; RULES: with a .kicad_dru; MORE lines
    of text, to make it large"""
    parts = ''.join(f'''\t(footprint "t:p{n}{k}" (layer "F.Cu") (uuid "00000000-0000-0000-000{k}-{NETS.index(n):012d}") (at {x} {5 * NETS.index(n)})
\t\t(property "Reference" "P{n}{k}" (at 0 0 0) (layer "F.SilkS")) (attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for n in NETS[1:] for k, x in enumerate((3, 17)))
    tracks = ''.join(f'\t(segment (start 3 {5 * NETS.index(n)}) (end 17 {5 * NETS.index(n)}) (width 0.2){" (locked yes)" * (n in locked)} (layer "F.Cu") (net {NETS.index(n)}) '
                     f'(uuid "00000000-0000-0000-0009-{NETS.index(n):012d}"))\n' for n in joined)
    text = ''.join(f'\t(gr_text "{i:040d}" (at 1 1) (layer "Cmts.User") (uuid "00000000-0000-0000-0008-{i:012d}") (effects (font (size 1 1) (thickness 0.1))))\n' for i in range(more))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (17 "Cmts.User" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "00000000-0000-0000-0007-000000000001"))\n'
                + parts + text + tracks + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}, 'text_variables': {'IS': joined},
                   'kicad_routing_tools': {'protected_nets': dict.fromkeys(lanes, LANES[0])}}, f)
    if rules:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(f'(version 1)\n(rule {joined} (constraint clearance (min 0.1mm)))\n')
    return path


def stands(out):
    """(the nets that have a track on the board at OUT, those that have a locked one, whose project stands beside it, whose rules)"""
    with open(out, encoding='utf-8') as f:
        text = f.read()
    its = [(NETS[int(m[1])], 'locked yes' in m[0]) for m in re.finditer(r'\(segment [^\n]*?\(net (\d)\)', text)] if text.endswith(')\n') else ['HALF']
    with open(out[:-3] + 'pro', encoding='utf-8') as f:
        whose = json.load(f)['text_variables']['IS']
    rules = None
    if os.path.exists(out[:-3] + 'dru'):
        with open(out[:-3] + 'dru', encoding='utf-8') as f:
            rules = re.search(r'\(rule (\w*) ', f.read())[1]
    return ''.join(n for n, _l in its), ''.join(n for n, lk in its if lk), whose, rules


def grade(n, drc=0, joins=None):
    return {'open': n, 'open_nets': [f'N{i}' for i in range(n)], 'drc': drc, 'joins': n if joins is None else joins}


REAL, SAID = AP.emit, []
AP.emit = lambda what, ev: SAID.append((what, dict(ev)))
with tempfile.TemporaryDirectory() as TMP:
    at = lambda n: os.path.join(TMP, n + '.kicad_pcb')                                          # noqa: E731
    given = write(at('given'), '')
    chain = lambda **k: types.SimpleNamespace(**{**dict(given=given, frame=None, work=TMP, under=None, steps=[{'tag': 'route'}]), **k})   # noqa: E731

    # ---- 1
    out, seen = at('out'), []
    top = AP.Output(out)
    for board, g, done in (('A', grade(2), False), ('', grade(3), False), ('B', grade(2), False), ('B', grade(2, drc=1), True), ('C', grade(2), True), ('', None, True), ('AB', grade(2, joins=1), False),
                           ('ABC', grade(0), False)):
        with contextlib.redirect_stdout(io.StringIO()):
            top.takes(chain(), g, write(at('step'), board), finished=done)
        seen.append(stands(out)[0])
    check('1. the best board so far stands there: a worse one never, one as good only where it is a finished one, one without a grade never', seen == ['A', 'A', 'A', 'A', 'C', 'C', 'AB', 'ABC'], seen)
    told = [(ev['tag'], ev['open'], ev['finished'], ev['output'] == out) for what, ev in SAID if what == 'AUTOROUTE_OUTPUT']
    check('1. ...and each change is told', told == [('route', 2, False, True), ('route', 2, True, True), ('route', 2, False, True), ('route', 0, False, True)], told)

    # ---- 2
    out = at('two')
    write(out, 'B', rules=True)
    with open(out[:-len('.kicad_pcb')] + '.design-brief.json', 'w') as f:
        f.write('{}')
    top = AP.Output(out)
    with contextlib.redirect_stdout(io.StringIO()):
        top.takes(chain(), grade(1), write(at('with_rules'), 'A', rules=True))
    first = stands(out), os.path.exists(out[:-len('.kicad_pcb')] + '.design-brief.json')
    with contextlib.redirect_stdout(io.StringIO()):
        top.takes(chain(), grade(0), write(at('no_rules'), 'AC'))
    check('2. it carries its project and its rules, and a sibling of the board before it is gone', (first, stands(out)) == ((('A', '', 'A', 'A'), False), ('AC', '', 'AC', None)), (first, stands(out)))
    with contextlib.redirect_stdout(io.StringIO()):
        moved = board_frame.shift_board(at('no_rules'), at('moved'), '0.05', '-0.025')
        AP.Output(out).takes(chain(frame={'dx': 0.05, 'dy': -0.025}), grade(1), moved)
        pads = [sorted((p.global_x, p.global_y) for f in parse_kicad_pcb(b).footprints.values() for p in f.pads) for b in (out, at('no_rules'), moved)]
    check("2. ...it is in the board's own frame, though the chain routes in another", pads[0] == pads[1] != pads[2], pads)
    write(given, 'C', locked='C')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        AP.Output(out).takes(chain(under='with_bus'), grade(1), write(at('lanes'), 'ABC', locked='ABC', lanes='AC'))
    check("2. ...the bus step's locks are off its lanes, no other's, nor the user's own", stands(out)[1] == 'BC' and SAID[-1][1]['tag'] == 'with_bus:route', (stands(out), SAID[-1]))
    left = [n for n in os.listdir(TMP) if n.startswith('.')]
    check('2. ...and nothing else is left beside it', left == [], left)

    # ---- 3
    import copy_board  # noqa: E402
    real, said = copy_board.copy_board, io.StringIO()

    def fails(src, dst):
        """the disk is full in the middle of the board"""
        with open(dst, 'w') as f_:
            f_.write('(kicad_pcb (vers')
        raise OSError(28, 'No space left on device')
    before = stands(out)
    top = AP.Output(out)
    copy_board.copy_board = fails
    try:
        with contextlib.redirect_stdout(said):
            top.takes(chain(), grade(0), at('no_rules'))
    finally:
        copy_board.copy_board = real
    check('3. where the copy fails the board before stands whole, the run goes on and says so', stands(out) == before and top.grade is None and 'does not stand at the output: ' in said.getvalue() and 'No space left' in said.getvalue(),
          (stands(out), said.getvalue()))
    if os.name != 'nt':
        for n in ('A', 'ABC'):
            write(at('big_' + n), n, rules=True, more=30000 if n == 'A' else 12000)
        out = at('killed')
        write(out, 'A', rules=True)
        code = ("import sys, types; sys.path[:0] = [sys.argv[1]]\nimport autoroute as AP\nAP.emit = lambda *_a: None\nch = types.SimpleNamespace(given=None, frame=None, work=None, under=None, steps=[])\n"
                "n = 0\nwhile True:\n    for b in sys.argv[3:]:\n        AP.Output(sys.argv[2]).takes(ch, {'open': 1, 'drc': 0}, b)\n        n += 1\n        if n == 3:\n            print('ready', flush=True)\n")
        seen, rnd = [], random.Random(1)
        for _ in range(16):
            p = subprocess.Popen([sys.executable, '-c', code, os.path.join(ROOT, 'py_router'), out, at('big_A'), at('big_ABC')], stdout=subprocess.PIPE, text=True)
            p.stdout.readline()
            time.sleep(rnd.random() * 0.1)
            p.kill()
            p.wait()
            seen.append(stands(out))
        whole = {('A', '', 'A', 'A'), ('ABC', '', 'ABC', 'ABC')}
        check('3. killed while it writes, a run leaves a whole board, project and rules', {s[0] for s in seen} <= {'A', 'ABC'}, seen)
        check('3. ...as a rule all of one board (the three are moved to their places within a fraction of a millisecond, of a machine with other work a few)', sum(s in whole for s in seen) >= 9 and len({*seen}) > 1, seen)

    # ---- 4
    class Passes(AP.ChainEvents):
        """a chain whose route passes come to so many nets open, one after the other"""
        ended = False

        def __init__(self, opens):
            self.steps, self.cur, self.last_iterations, self.opens, self.given, self.stands = [], 'start', 10, list(opens), [], self

        def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
            self.started.add(tag)
            self.steps.append({'tag': tag})
            return tag, {}, {}

        def accept(self, out):
            self.cur = out

        def grade(self, board, before=None):
            return grade(self.opens.pop(0))

        def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
            return {'way': [], 'without': [], 'ground': {}}

        def takes(self, ch, g, board, finished=False):
            self.given.append((g['open'], board, finished))
    a = dict(layers=['F.Cu', 'B.Cu'], layer_costs=[1.0, 1.5], clearance=0.127, track=0.127, via=0.45, drill=0.2, fine_via=0.25, fine_drill=0.15, grid=0.1, power_nets=[], globs={}, congested=False, pair_nets=[],
             size_rungs=[dict(name='standard', clearance=0.127, track=0.127), dict(name='floor', clearance=0.09, track=0.1)])
    for what, opens, want in (('each pass that is the best so far, the finer ones too', [5, 4, 3, 1], [(5, 'route', False), (4, 'route_p2', False), (3, 'route_floor', False), (1, 'route_floor_p2', False)]),
                              ('not one that is not kept, nor the best at finer sizes that is no better than the best of all', [5, 6, 7, 5], [(5, 'route', False)])):
        ch = Passes(opens)
        with contextlib.redirect_stdout(io.StringIO()):
            AP.route_passes(ch, a, a['layers'], ['1', '1.5'], effort_factor=100.0)
        check(f'4. {what}', ch.given == want, ch.given)
    ch = Passes([])
    ch.end_step = lambda *_a, **_k: None
    names = ('run_plan', 'route_deaths', 'ship_by_supplies', 'grow_small_vias', 'pull_straight', 'match_lengths', 'finish_with_patches', 'grow_rings', 'pour_ground', 'finish_ground', 'join_by_kicad')
    was, last = {n: getattr(AP, n) for n in names}, names[2:-2]

    def ended(links, joins, before=1):
        """(the boards that stood at the output, the board that ships, what KiCad misses on it, the boards join_by_kicad was asked about) of a chain on whose finished ground KiCad misses LINKS, on
        the board before that BEFORE, and where join_by_kicad JOINS a net or finds nothing to route"""
        ch.kicad_links = lambda _board: {'GND': before} if before else {}
        ch.given, asked_ = [], []
        AP.run_plan, AP.route_deaths = lambda *_a, stands=None, **_k: (ch, 'routed', grade(1)), lambda _ch: {}
        for n in last:
            setattr(AP, n, lambda _ch, _a, board, g, n=n: (f'{board}+{n}', g))
        AP.finish_ground = lambda _ch, _a, board, g, nth='': (f'{board}+finish_ground{nth}', g, links)
        AP.join_by_kicad = lambda _ch, _a, board, g: (asked_.append(board), (board + '+routed', g, {}) if joins else (board, g, {'GND': 1}))[1]
        with contextlib.redirect_stdout(io.StringIO()):
            r = AP.whole_chain(types.SimpleNamespace(finish=False, effort_factor=2.0, keep_placement=False, given=None), dict(layers=['F.Cu', 'In1.Cu', 'B.Cu'], lengths=[1], power_nets=['V'], switch_nodes=[], grounds=['GND']),
                               {'steps': []}, given, None, TMP, stands=ch)
        return ch.given, r.final, r.links, asked_
    try:
        seen, ships, links, asked = ended(0, False)
        more = [ended(1, False)[1:], ended(None, False)[1:], ended(1, True)[1:], ended(1, True, before=0)[1:]]
    finally:
        for n, f in was.items():
            setattr(AP, n, f)
    poured, want = 'routed+' + '+'.join(last), 'routed'
    check('4. ...and the board after each of the last steps, as a finished one', [b for _n, b, _f in seen] == [*(want := f'{want}+{n}' for n in last), poured + '+finish_ground'] and all(f for *_x, f in seen), seen)
    check('4. where KiCad misses no link as the ground is finished it is not asked for them again', (ships, links, asked) == (poured + '+finish_ground', {}, []), (ships, links, asked))
    check('4. ...where it misses one, or was not asked, it is, of the board before that; nothing to route: the finished ground ships', more[:2] == [(poured + '+finish_ground', {'GND': 1}, [poured])] * 2, more)
    check('4. ...a net routed for it lies in the ground\'s way, which is finished once more', more[2] == (poured + '+routed+finish_ground_2', {}, [poured]), more[2])
    check('4. ...where it missed none before the ground was finished, the link came with that step: asked of the finished board', more[3] == (poured + '+finish_ground+routed', {}, [poured + '+finish_ground']), more[3])
AP.emit = REAL

# ---- 5
if os.name != 'nt':
    from check_drc import run_drc  # noqa: E402,F401  (the checkers the run grades by are there)

    def cut(sig, after):
        """(exit code, what it said, the AUTOROUTE_OUTPUT lines, the files left at the output, the grade of the board there) of a run on a real board that gets the signal once it has said AFTER"""
        with tempfile.TemporaryDirectory() as tmp:
            out_ = os.path.join(tmp, 'o.kicad_pcb')
            # (a test that runs in the background of a shell has inherited that Ctrl-C is ignored: a run started by hand has not)
            p_ = subprocess.Popen([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), SMALL, out_, '--no-bus-step'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                  start_new_session=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            lines = []
            for line in p_.stdout:
                lines.append(line)
                if line.startswith(after):
                    os.killpg(p_.pid, sig)
                    break
            lines += p_.stdout.readlines()
            p_.wait()
            files = sorted(n_ for n_ in os.listdir(tmp) if n_ != 'o.kicad_pcb.autoroute')
            got = AP.Chain(SMALL, tmp, clearance=0.1, baseline=SMALL).grade(out_) if os.path.exists(out_) else None
            return p_.returncode, ''.join(lines), [json.loads(ln.split(': ', 1)[1]) for ln in lines if ln.startswith('AUTOROUTE_OUTPUT: ')], files, got
    rc, said, told, files, got = cut(signal.SIGKILL, 'AUTOROUTE_OUTPUT: ')
    check('5. killed after its first pass, a run leaves that board with its project, and it grades as the run said', rc == -signal.SIGKILL and 'AUTOROUTE_SUMMARY' not in said and len(told) == 1 and told[0]['finished'] is False
          and {'o.kicad_pcb', 'o.kicad_pro'} <= set(files) and got and (got['open'], got['drc']) == (told[0]['open'], told[0]['drc']), (rc, told, files, got))
    rc, said, told, files, got = cut(signal.SIGINT, 'AUTOROUTE_OUTPUT: ')
    last = [ln for ln in said.splitlines() if ln.startswith('AUTOROUTE: ')][-1:]
    check('5. interrupted, it ends with 130 and says what stands where', rc == 130 and last and last[0].startswith('AUTOROUTE: stopped; the best board so far stands at ') and last[0].endswith(f"o.kicad_pcb: {told[-1]['open']} open, {told[-1]['drc']} DRC ({told[-1]['tag']})")
          and 'o.kicad_pcb' in files, (rc, last, files))
    rc, said, told, files, got = cut(signal.SIGINT, 'AUTOROUTE_STEP: ')
    last = [ln for ln in said.splitlines() if ln.startswith('AUTOROUTE: ')][-1:]
    check('5. interrupted before a pass had ended, that nothing does', (rc, told, files) == (130, [], []) and last == ['AUTOROUTE: stopped; no route pass had ended, and nothing stands at the output'], (rc, last, files))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
