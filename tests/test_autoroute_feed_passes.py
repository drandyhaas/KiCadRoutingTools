#!/usr/bin/env python3
"""The chain's route passes under its three knobs (py_router/autoroute.py: route_passes, feed_back, _later_args).

  python3 tests/test_autoroute_feed_passes.py

KICAD_PLAN_FEED_PASSES=N: a size rung's first route pass is run again, from the board it started on, with the supply
pads it left on an island of their pour or not joined named to its plan (KICAD_PLAN_TAPS_PADS in that run's
environment alone); the pads add up from run to run, and the run kept is the best by open nets, then violations,
then the joins the open nets still need. KICAD_AUTOROUTE_LATER_RIP=1 and KICAD_AUTOROUTE_LATER_ITERATIONS=N are the
later passes' leave to rip what the earlier ones laid and their search budget.

The passes are scripted (a chain whose run and grade are a list, as tests/test_autoroute.py has it), but for the
step's environment and the grade, which run for real on a stand-in tool and a board of four pads.

1. knobs off: a pass a time, no run is given an environment, no pass's log is read for pads -- the chain as it was;
2. KICAD_PLAN_FEED_PASSES=2: the first pass is run again from its own input with the pads it named, then with those
   and the pads the second run named; the run with no open net is the pass, and no later pass starts;
3. ...a run that only lessens the joins to make inside a net that stays open is kept, and the later pass starts from
   it; one that lessens nothing is not;
4. ...no run again when the first pass leaves nothing open, or names no pad; no more than N; none once a run names
   no pad that was not named before;
5. KICAD_AUTOROUTE_LATER_RIP / _ITERATIONS: the passes after the first carry --rip-existing-nets '*' (with the nets
   the chain already lets them rip) and --max-iterations N; the first pass does not;
6. pads_to_name reads the line the plane step prints for a pad on an island of its pour, and the pads the pass's last
   grade leaves not joined; a log with neither names none;
7. Chain.run's `env` is in that step's environment and its event, and in no other step's nor this process's;
8. Chain.grade carries `joins` -- one for each piece of an open net beyond its first -- with the knob, and not
   without it.

The lines that say "knobs off" are the controls: they hold on a tree without the knobs too. Every other line names a
knob, or the function a knob calls, and fails there.
"""
import contextlib
import inspect
import io
import json
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
import env_knobs                                              # noqa: E402

FAILS = []
KNOBS = ('KICAD_PLAN_FEED_PASSES', 'KICAD_AUTOROUTE_LATER_RIP', 'KICAD_AUTOROUTE_LATER_ITERATIONS',
         'KICAD_PLAN_TAPS_PADS')


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


@contextlib.contextmanager
def knobs(**kw):
    """the chain's knobs in the environment, read again (env_knobs reads once), and put back"""
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({k: str(v) for k, v in kw.items()})
    env_knobs.refresh()
    try:
        yield
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()


class Scripted(AP.ChainEvents):
    """Chain.run, Chain.grade and Chain.named_pads replaced by a script: per run (grade, iterations, the pads its
    log names). Each run is kept as {tag, args, input, env, parent}."""

    def __init__(self, script):
        self.script = list(script)
        self.runs = []
        self.asked = 0
        self.last_iterations = None
        self.cur = 'in'
        self.steps = []

    def grade(self, board):
        return self.script[int(board[3:]) - 1][0]

    def named_pads(self, out):
        self.asked += 1
        return set(self.script[int(out[3:]) - 1][2])

    def run(self, kind, args, tag, **kw):
        n = len(self.runs) + 1
        self.runs.append({'tag': tag, 'args': list(args), 'input': self.cur, 'env': kw.get('env'),
                          'parent': kw.get('parent')})
        self.last_iterations = self.script[n - 1][1]
        self.steps.append({'tag': tag, 'ok': True})
        return f'out{n}', {}, {}

    def accept(self, out):
        self.cur = out


def G(n_open, drc=0, joins=None):
    g = {'open': n_open, 'drc': drc, 'open_nets': []}
    if joins is not None:
        g['joins'] = joins
    return g


def passes(script, rip=(), **kw):
    """route_passes over the script under the knobs `kw` -> (the chain, the board shipped)"""
    a = dict(clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={})
    ch = Scripted(script)
    with knobs(**kw), contextlib.redirect_stdout(io.StringIO()):
        _, best, _g = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'], 2.0, rip=rip)
    return ch, best


def tags(ch):
    return [r['tag'] for r in ch.runs]


def test_off():
    print("knobs off")
    ch, best = passes([(G(1), 100, {'A.1'}), (G(0), 50, set())])
    expect(tags(ch) == ['route', 'route_p2'] and best == 'out2' and [r['input'] for r in ch.runs] == ['in', 'out1'],
           f"knobs off: a pass a time, each from the one before ({tags(ch)}, from {[r['input'] for r in ch.runs]})")
    expect(all(r['env'] is None for r in ch.runs) and ch.asked == 0,
           f"knobs off: no run is given an environment and no log is read for pads ({ch.asked} read)")
    expect(not any(a in r['args'] for r in ch.runs for a in ('--rip-existing-nets', '--max-iterations')),
           "knobs off: no pass is told to rip nor given a search budget")


def test_feed():
    print("KICAD_PLAN_FEED_PASSES")
    ch, best = passes([(G(1, joins=1), 100, {'A.1'}), (G(1, joins=1), 100, {'B.2'}), (G(0, joins=0), 100, set()),
                       (G(0), 50, set())], KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route', 'route_fb1', 'route_fb2'] and best == 'out3',
           f"=2: the first pass, then twice again; the run with no open net is the pass, and no later pass starts "
           f"({tags(ch)}, shipped {best})")
    expect([r['input'] for r in ch.runs] == ['in'] * len(ch.runs) and len(ch.runs) == 3,
           f"...each from the board the first pass started on ({[r['input'] for r in ch.runs]})")
    got = [r['env'] for r in ch.runs]
    expect(got == [None, {'KICAD_PLAN_TAPS_PADS': 'A.1'}, {'KICAD_PLAN_TAPS_PADS': 'A.1,B.2'}],
           f"...the pads the pass named, then those and the second run's, in that run's environment ({got})")
    expect([r['parent'] for r in ch.runs] == [None, 'route', 'route'],
           f"...the runs again are the first pass's own ({[r['parent'] for r in ch.runs]})")

    print("the run kept")
    ch, best = passes([(G(2, joins=3), 100, {'A.1'}), (G(2, joins=2), 100, set()), (G(2, joins=2), 50, set())],
                      KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route', 'route_fb1', 'route_p2'] and ch.runs[-1]['input'] == 'out2' and best == 'out2',
           f"a run with as many open nets and violations and fewer joins to make is kept, and the later pass starts "
           f"from it ({tags(ch)}, the later pass from {ch.runs[-1]['input']}, shipped {best})")
    ch, best = passes([(G(2, joins=3), 100, {'A.1'}), (G(2, joins=3), 100, set()), (G(2, joins=3), 50, set())],
                      KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route', 'route_fb1', 'route_p2'] and ch.runs[-1]['input'] == 'out1' and best == 'out1',
           f"...one that lessens nothing is not: the later pass starts from the first ({tags(ch)}, from "
           f"{ch.runs[-1]['input']}, shipped {best})")
    ch, best = passes([(G(2, 0, joins=3), 100, {'A.1'}), (G(2, 1, joins=2), 100, set()), (G(2, joins=3), 50, set())],
                      KICAD_PLAN_FEED_PASSES=2)
    expect(len(ch.runs) >= 2 and ch.runs[1]['tag'] == 'route_fb1' and ch.runs[-1]['input'] == 'out1',
           f"...nor one that buys its joins with a violation ({tags(ch)}, from {ch.runs[-1]['input']})")
    fed = getattr(AP, '_improves_fed', None)
    expect(fed is not None and fed(G(1, 0, 4), G(2, 0, 1)) and fed(G(2, 0, 1), G(2, 1, 0))
           and fed(G(2, 1, 1), G(2, 1, 2)) and not fed(G(2, 1, 2), G(2, 1, 2)),
           "the order: open nets, then violations, then joins to make; an equal run is not above")

    print("when the pass is not run again")
    ch, best = passes([(G(0, joins=0), 100, {'A.1'})], KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route'] and ch.asked >= 1, f"nothing open: the one run ({tags(ch)}), its log read for pads")
    ch, best = passes([(G(1, joins=1), 100, set()), (G(1, joins=1), 50, set())], KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route', 'route_p2'] and ch.asked >= 1,
           f"no pad named: on to the later pass ({tags(ch)}), the first pass's log read for pads")
    ch, best = passes([(G(1, joins=1), 100, {'A.1'}), (G(1, joins=1), 100, {'B.2'}), (G(1, joins=1), 50, set())],
                      KICAD_PLAN_FEED_PASSES=1)
    expect(tags(ch) == ['route', 'route_fb1', 'route_p2'], f"=1: once again and no more ({tags(ch)})")
    ch, best = passes([(G(1, joins=1), 100, {'A.1'}), (G(1, joins=1), 100, {'A.1'}), (G(1, joins=1), 50, set())],
                      KICAD_PLAN_FEED_PASSES=2)
    expect(tags(ch) == ['route', 'route_fb1', 'route_p2'],
           f"a run that names no pad not named before ends them ({tags(ch)})")


def test_later():
    print("KICAD_AUTOROUTE_LATER_RIP / KICAD_AUTOROUTE_LATER_ITERATIONS")
    script = [(G(2), 100, set()), (G(1), 50, set()), (G(0), 20, set())]
    ch, _b = passes(script, KICAD_AUTOROUTE_LATER_RIP=1, KICAD_AUTOROUTE_LATER_ITERATIONS=3000000)
    first, later = ch.runs[0]['args'], [r['args'] for r in ch.runs[1:]]
    expect(len(later) == 2 and all(a[a.index('--rip-existing-nets') + 1] == '*' if '--rip-existing-nets' in a
                                   else False for a in later)
           and all(a[-2:] == ['--max-iterations', '3000000'] for a in later)
           and '--rip-existing-nets' not in first and '--max-iterations' not in first,
           f"both set: the passes after the first carry --rip-existing-nets '*' and --max-iterations 3000000, the "
           f"first pass neither ({[a[-4:] for a in later]})")
    ch, _b = passes(script, rip=('NET_A', 'NET_B'), KICAD_AUTOROUTE_LATER_RIP=1)
    a1 = ch.runs[1]['args']
    i = a1.index('--rip-existing-nets')
    expect(a1[i + 1:i + 4] == ['*', 'NET_A', 'NET_B'] and '--max-iterations' not in a1
           and ch.runs[0]['args'][ch.runs[0]['args'].index('--rip-existing-nets') + 1] == 'NET_A',
           f"the leave alone, with nets the chain already lets a pass rip: '*' beside them on the later passes, the "
           f"first pass's as they were, no search budget ({a1[i:i + 4]})")
    ch, _b = passes(script, KICAD_AUTOROUTE_LATER_ITERATIONS=500)
    a1 = ch.runs[1]['args']
    expect('--rip-existing-nets' not in a1 and a1[-2:] == ['--max-iterations', '500'],
           f"the budget alone: --max-iterations 500 and no leave to rip ({a1[-2:]})")


def test_pads_to_name():
    print("pads_to_name")
    read = getattr(AP, 'pads_to_name', None)
    try:
        from plane_pad_tap import PINCHED_PAD_LINE as line
    except ImportError:
        line = None
    expect(read is not None and line is not None,
           "the chain has pads_to_name, and the plane step's line for a pad on an island is said once "
           "(plane_pad_tap.PINCHED_PAD_LINE)")
    if read is None or line is None:
        return
    regrade = {'failed_multipoint': [{'net_name': 'N', 'failed_pads': [
        {'component_ref': 'C2', 'pad_number': '2'}, {'component_ref': 'J1', 'pad_number': 'MP'}]}]}
    text = '\n'.join(['Routing 3 net(s)', line.format(pad='U1.7'), line.format(pad='R5.2'),
                      line.format(pad='U1.7'), 'JSON_REGRADE: ' + json.dumps(regrade), 'done'])
    got = read(text)
    expect(got == {'U1.7', 'R5.2', 'C2.2', 'J1.MP'},
           f"the pads the plane step found on an island and those the last grade leaves not joined ({sorted(got)})")
    expect(read('Routing 3 net(s)\nJSON_REGRADE: {"failed_multipoint": []}\npad U1.7 is fine\n') == set(),
           "a log with neither names none")


TOOL = ("import os, sys\n"
        "open(sys.argv[2], 'w').write('x')\n"
        "print('NAMED=' + os.environ.get('KICAD_PLAN_TAPS_PADS', '-'))\n")


def test_env():
    print("Chain.run's env")
    takes = 'env' in inspect.signature(AP.Chain.run).parameters
    expect(takes, "Chain.run takes an environment for the step")
    if not takes:
        return
    with tempfile.TemporaryDirectory() as tmp, knobs():
        tool = os.path.join(tmp, 'tool.py')
        with open(tool, 'w') as fh:
            fh.write(TOOL)
        src = os.path.join(tmp, 'in.kicad_pcb')
        with open(src, 'w') as fh:
            fh.write('x')
        saved = dict(AP.TOOLS)
        AP.TOOLS['route'] = tool
        buf = io.StringIO()
        try:
            ch = AP.Chain(src, tmp)
            with contextlib.redirect_stdout(buf):
                o1, _, _ = ch.run('route', ['{IN}', '{OUT}'], 'route_fb1', parent='route',
                                  env={'KICAD_PLAN_TAPS_PADS': 'A.1,B.2'})
                o2, _, _ = ch.run('route', ['{IN}', '{OUT}'], 'route_p2')
        finally:
            AP.TOOLS.clear()
            AP.TOOLS.update(saved)
        logs = [open(o[:-len('.kicad_pcb')] + '.log').read().strip() if o else None for o in (o1, o2)]
        expect(logs == ['NAMED=A.1,B.2', 'NAMED=-'] and 'KICAD_PLAN_TAPS_PADS' not in os.environ,
               f"the step given it runs with it; the next step and this process do not ({logs})")
        ev = [json.loads(ln[len('AUTOROUTE_STEP: '):]) for ln in buf.getvalue().splitlines()
              if ln.startswith('AUTOROUTE_STEP: ')]
        run1 = [e for e in ev if e['tag'] == 'route_fb1']
        run2 = [e for e in ev if e['tag'] == 'route_p2']
        expect(bool(run1) and all(e.get('env') == {'KICAD_PLAN_TAPS_PADS': 'A.1,B.2'} for e in run1)
               and bool(run2) and not any('env' in e for e in run2),
               "its events carry it, the other step's none")


def board(path):
    """four plated pads in a row: nets A (two pads) and B (two pads), nothing routed"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "A")', '\t(net 2 "B")']
    for k, (x, net) in enumerate(((4, 1), (8, 1), (12, 2), (16, 2), (10, 2))):
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {10 if k < 4 else 15})',
              f'\t\t(property "Reference" "P{k}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" thru_hole circle (at 0 0) (size 0.8 0.8) (drill 0.4) (layers "*.Cu" "*.Mask") (net {net} "{"AB"[net - 1]}") (uuid "{U()}"))',
              '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def test_grade():
    print("Chain.grade's joins")
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, 'in.kicad_pcb')
        board(src)
        with knobs(), contextlib.redirect_stdout(io.StringIO()):
            off = AP.Chain(src, tmp, clearance=0.15).grade(src)
        with knobs(KICAD_PLAN_FEED_PASSES=2), contextlib.redirect_stdout(io.StringIO()):
            on = AP.Chain(src, tmp, clearance=0.15).grade(src)
    expect(off is not None and off.get('open') == 2 and 'joins' not in off,
           f"knobs off: two nets open, and no joins in the grade ({off and sorted(off)})")
    expect(on is not None and on.get('open') == 2 and on.get('joins') == 3,
           f"with the knob: a net of two pads needs one join and a net of three two -- three ({on and on.get('joins')})")


def main():
    test_off()
    test_feed()
    test_later()
    test_pads_to_name()
    test_env()
    test_grade()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: the chain's route passes under its knobs")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
