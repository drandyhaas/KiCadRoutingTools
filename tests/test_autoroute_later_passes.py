#!/usr/bin/env python3
"""The chain's later route passes under their two knobs (py_router/autoroute.py: route_passes, _later_args).

  python3 tests/test_autoroute_later_passes.py

KICAD_AUTOROUTE_LATER_RIP=1 lets the route passes after a size rung's first rip any copper the earlier passes laid
(--rip-existing-nets '*', beside the nets the chain already lets them rip); KICAD_AUTOROUTE_LATER_ITERATIONS=N gives
them a search budget of N iterations (--max-iterations N). Both are off unless set.

The passes are scripted (a chain whose run and grade are a list, as tests/test_autoroute.py has it), and each run's
arguments are kept.

1. knobs off: no pass is told to rip with '*' nor given a search budget -- the chain as it is without them;
2. both set: the passes after the first carry --rip-existing-nets '*' and --max-iterations N, the first neither;
3. the leave to rip alone, with nets the chain already lets a pass rip: '*' beside them on the later passes, the
   first pass's as they were, no budget;
4. the budget alone: --max-iterations N and no leave to rip;
5. both are replay knobs: a recorded step carries them, since they change the copper.

The "knobs off" lines are the controls: they hold on a tree without the knobs too. Every other line fails there.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
import env_knobs                                              # noqa: E402

FAILS = []
KNOBS = ('KICAD_AUTOROUTE_LATER_RIP', 'KICAD_AUTOROUTE_LATER_ITERATIONS')


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


@contextlib.contextmanager
def knobs(**kw):
    """the knobs in the environment, read again (env_knobs reads once), and put back"""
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
    """Chain.run and Chain.grade replaced by a script: per pass (grade, iterations); each run's args kept."""

    def __init__(self, script):
        self.script = list(script)
        self.args = []
        self.last_iterations = None
        self.cur = 'in'
        self.steps = []

    def grade(self, board):
        return None if board == 'in' else self.script[int(board[3:]) - 1][0]

    def run(self, kind, args, tag, **kw):
        self.args.append(list(args))
        self.last_iterations = self.script[len(self.args) - 1][1]
        self.steps.append({'tag': tag, 'ok': True})
        return f'out{len(self.args)}', {}, {}

    def accept(self, out):
        self.cur = out


def G(n_open):
    return {'open': n_open, 'drc': 0, 'open_nets': []}


SCRIPT = [(G(2), 100), (G(1), 50), (G(0), 20)]


def passes(rip=(), **kw):
    """route_passes over SCRIPT under the knobs `kw` -> each run's args"""
    a = dict(clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={})
    ch = Scripted(SCRIPT)
    with knobs(**kw), contextlib.redirect_stdout(io.StringIO()):
        AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'], 2.0, rip=rip)
    return ch.args


def rip_of(args):
    """the nets after --rip-existing-nets, up to the next flag"""
    if '--rip-existing-nets' not in args:
        return None
    out = []
    for x in args[args.index('--rip-existing-nets') + 1:]:
        if x.startswith('--'):
            break
        out.append(x)
    return out


def main():
    print("knobs off")
    runs = passes()
    expect(len(runs) == 3, f"knobs off: the script's three passes run ({len(runs)})")
    expect(not any('--max-iterations' in a or '*' in (rip_of(a) or []) for a in runs),
           "knobs off: no pass is told to rip with '*' nor given a search budget")

    print("both set")
    runs = passes(KICAD_AUTOROUTE_LATER_RIP=1, KICAD_AUTOROUTE_LATER_ITERATIONS=3000000)
    first, later = runs[0], runs[1:]
    expect(len(later) == 2 and all(rip_of(a) == ['*'] and a[-2:] == ['--max-iterations', '3000000'] for a in later),
           f"the passes after the first carry --rip-existing-nets '*' and --max-iterations 3000000 "
           f"({[(rip_of(a), a[-2:]) for a in later]})")
    expect(rip_of(first) is None and '--max-iterations' not in first, "the first pass carries neither")

    print("the leave to rip alone, beside the chain's own rip nets")
    runs = passes(rip=('NET_A', 'NET_B'), KICAD_AUTOROUTE_LATER_RIP=1)
    expect(rip_of(runs[1]) == ['*', 'NET_A', 'NET_B'] and '--max-iterations' not in runs[1],
           f"a later pass: '*' beside the chain's nets, no budget ({rip_of(runs[1])})")
    expect(rip_of(runs[0]) == ['NET_A', 'NET_B'], f"the first pass's as they were ({rip_of(runs[0])})")

    print("the budget alone")
    runs = passes(KICAD_AUTOROUTE_LATER_ITERATIONS=500)
    expect(rip_of(runs[1]) is None and runs[1][-2:] == ['--max-iterations', '500'],
           f"a later pass: --max-iterations 500 and no leave to rip ({runs[1][-2:]})")

    print("replay")
    expect(all(env_knobs.is_replay_knob(k) for k in KNOBS),
           "both are replay knobs: a recorded step carries them")

    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: the later route passes under their knobs")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
