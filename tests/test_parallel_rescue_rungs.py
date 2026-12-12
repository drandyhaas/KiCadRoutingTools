#!/usr/bin/env python3
"""The parallel rescue rung ladder (net_rescue._parallel_rungs, KRT_RESCUE_WORKERS) answers as the serial one does,
and keeps nothing of the searches the serial ladder would never have read.

  python3 tests/test_parallel_rescue_rungs.py

The ladder is driven with stand-in prep / search / accept steps (no board): rung 0's search is the one accepted, and
the later rungs' preps run ahead of its answer, as they do whenever a search is slower than a prep.

1. A later rung's prep raises before rung 0's answer is read: the parallel ladder returns rung 0, as the serial one
   does (it never preps that rung); the exception is not raised from a rung the serial ladder would not reach.
2. The same prep raising when the serial ladder does reach it (rung 0 refused): the parallel ladder raises it too.
3. The searches dropped after rung 0 is accepted are not kept (no growing list of finished futures), unless the
   check mode (KRT_RESCUE_PAR_CHECK) asks for them.
"""
import os
import sys
import threading
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import net_rescue as nr                                                      # noqa: E402

N, BAD = [0], []


def check(name, ok, detail=''):
    N[0] += 1
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  ({detail})'))
    if not ok:
        BAD.append(name)


class Boom(Exception):
    pass


def ladder(accept_first, raise_at, workers=4, rungs=5):
    """Run the parallel ladder; rung 0's search waits until rung `raise_at`'s prep has run (so that prep runs
    ahead of rung 0's answer), and that prep raises."""
    window = types.SimpleNamespace(tag='w')
    pcb = types.SimpleNamespace()
    ahead = threading.Event()

    def prep(cfg):
        if cfg == raise_at:
            ahead.set()
            raise Boom(cfg)
        return (cfg, None, None, None, None)

    def search(cfg, p, win):
        if cfg == 0:
            ahead.wait(5)
        return {'cfg': cfg}

    def accepts(cfg, result):
        return accept_first and cfg == 0

    return nr._parallel_rungs(list(range(rungs)), workers, window, pcb, 1, None,
                              prep, search, accepts)


os.environ.pop('KRT_RESCUE_PAR_CHECK', None)
nr._PAR_ABANDONED.clear()

# 1. the prep that raises is past the accepted rung
try:
    got = ladder(accept_first=True, raise_at=1)
    check('1. a raising prep past the accepted rung does not raise', got == ({'cfg': 0}, 0), repr(got))
except Boom as e:
    check('1. a raising prep past the accepted rung does not raise', False, f'raised Boom({e})')

# 2. the serial ladder reaches it: it raises
try:
    got = ladder(accept_first=False, raise_at=1)
    check('2. a raising prep the serial ladder reaches raises', False, f'returned {got!r}')
except Boom:
    check('2. a raising prep the serial ladder reaches raises', True)

# 3. dropped searches are not kept
nr._PAR_ABANDONED.clear()


def slow_ladder():
    window = types.SimpleNamespace(tag='w')
    gate = threading.Event()

    def prep(cfg):
        if cfg == 3:
            gate.set()
        return (cfg, None, None, None, None)

    def search(cfg, p, win):
        if cfg == 0:
            gate.wait(5)
        return {'cfg': cfg}

    return nr._parallel_rungs(list(range(6)), 4, window, types.SimpleNamespace(), 1, None,
                              prep, search, lambda cfg, r: cfg == 0)


got = slow_ladder()
check('3a. the accepted rung is rung 0', got == ({'cfg': 0}, 0), repr(got))
check('3b. no dropped search is kept outside the check mode', not nr._PAR_ABANDONED,
      f'{len(nr._PAR_ABANDONED)} kept')
os.environ['KRT_RESCUE_PAR_CHECK'] = os.devnull
try:
    nr._PAR_ABANDONED.clear()
    slow_ladder()
    kept = len(nr._PAR_ABANDONED)
    for f in nr._PAR_ABANDONED:
        f.result()
    nr._PAR_ABANDONED.clear()
finally:
    os.environ.pop('KRT_RESCUE_PAR_CHECK', None)
check('3c. the check mode keeps the dropped searches it waits for', kept > 0, f'{kept} kept')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
