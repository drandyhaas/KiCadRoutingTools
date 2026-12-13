#!/usr/bin/env python3
"""The parallel rescue rung ladder (net_rescue._parallel_rungs, KRT_RESCUE_WORKERS) answers as the serial one does,
and keeps nothing of the searches the serial ladder would never have read.

  python3 tests/test_parallel_rescue_rungs.py

The ladder is driven with stand-in prep / search / accept steps (no board). Nothing runs ahead until the first
_SERIAL_RUNGS rungs are refused; rung F = _SERIAL_RUNGS is the one accepted, and the later rungs' preps run ahead of
its answer, as they do whenever a search is slower than a prep.

1. A later rung's prep raises before rung F's answer is read: the parallel ladder returns rung F, as the serial one
   does (it never preps that rung); the exception is not raised from a rung the serial ladder would not reach.
2. The same prep raising when the serial ladder does reach it (rung F refused): the parallel ladder raises it too.
3. The searches dropped after rung F is accepted are not kept (no growing list of finished futures), unless the
   check mode (KRT_RESCUE_PAR_CHECK) asks for them.
4. A call whose first rung is accepted preps no other rung (no speculation before the first refusal).
"""
import os
import sys
import threading
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import net_rescue as nr                                                      # noqa: E402

N, BAD = [0], []
F = nr._SERIAL_RUNGS            # the first rung searched with others running ahead


def check(name, ok, detail=''):
    N[0] += 1
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  ({detail})'))
    if not ok:
        BAD.append(name)


class Boom(Exception):
    pass


def ladder(accept_first, raise_at, workers=4, rungs=5):
    """Run the parallel ladder; rung F's search waits until rung `raise_at`'s prep has run (so that prep runs
    ahead of rung F's answer), and that prep raises."""
    window = types.SimpleNamespace(tag='w')
    pcb = types.SimpleNamespace()
    ahead = threading.Event()

    def prep(cfg):
        if cfg == raise_at:
            ahead.set()
            raise Boom(cfg)
        return (cfg, None, None, None, None)

    def search(cfg, p, win):
        if cfg == F:
            ahead.wait(5)
        return {'cfg': cfg}

    def accepts(cfg, result):
        return accept_first and cfg == F

    return nr._parallel_rungs(list(range(rungs)), workers, window, pcb, 1, None,
                              prep, search, accepts)


class FakeToken:
    made = []

    def __init__(self):
        self.stop = threading.Event()
        FakeToken.made.append(self)

    def cancel(self):
        self.stop.set()


TOKEN = threading.local()
nr._cancel_api = lambda: (FakeToken, lambda t: setattr(TOKEN, 't', t))

os.environ.pop('KRT_RESCUE_PAR_CHECK', None)
nr._PAR_ABANDONED.clear()

# 1. the prep that raises is past the accepted rung
try:
    got = ladder(accept_first=True, raise_at=F + 1)
    check('1. a raising prep past the accepted rung does not raise', got == ({'cfg': F}, F), repr(got))
except Boom as e:
    check('1. a raising prep past the accepted rung does not raise', False, f'raised Boom({e})')

# 2. the serial ladder reaches it: it raises
try:
    got = ladder(accept_first=False, raise_at=F + 1)
    check('2. a raising prep the serial ladder reaches raises', False, f'returned {got!r}')
except Boom:
    check('2. a raising prep the serial ladder reaches raises', True)

# 3. dropped searches are not kept
nr._PAR_ABANDONED.clear()


def slow_ladder():
    window = types.SimpleNamespace(tag='w')
    gate = threading.Event()

    def prep(cfg):
        if cfg == F + 3:
            gate.set()
        return (cfg, None, None, None, None)

    def search(cfg, p, win):
        if cfg == F:
            gate.wait(5)
        return {'cfg': cfg}

    return nr._parallel_rungs(list(range(F + 6)), 4, window, types.SimpleNamespace(), 1, None,
                              prep, search, lambda cfg, r: cfg == F)


got = slow_ladder()
check('3a. the accepted rung is rung F', got == ({'cfg': F}, F), repr(got))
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

# 4. the first rung accepted: no other rung is prepped
prepped = []
got = nr._parallel_rungs(list(range(6)), 4, types.SimpleNamespace(tag='w'), types.SimpleNamespace(), 1, None,
                         lambda cfg: prepped.append(cfg) or (cfg, None, None, None, None),
                         lambda cfg, p, win: {'cfg': cfg}, lambda cfg, r: True)
check('4. the first rung accepted preps no other rung', got == ({'cfg': 0}, 0) and prepped == [0],
      f'{got!r}, prepped {prepped}')

# 5. a search still running when its rung is dropped is told to stop; the read ones are not
FakeToken.made.clear()
started, finished, seen = threading.Event(), threading.Event(), {}


def prep5(cfg):
    return (cfg, None, None, None, None)


def search5(cfg, p, win):
    tok = TOKEN.t
    if cfg == F:
        started.wait(5)                 # read only once rung F + 1 is running
        return {'cfg': cfg}
    if cfg == F + 1:
        started.set()
        seen['stopped'] = tok.stop.wait(5)
        finished.set()
    return {'cfg': cfg}


got = nr._parallel_rungs(list(range(F + 2)), 4, types.SimpleNamespace(tag='w'), types.SimpleNamespace(), 1, None,
                         prep5, search5, lambda cfg, r: cfg == F)
finished.wait(10)
check('5a. the accepted rung is rung F', got == ({'cfg': F}, F), repr(got))
check('5b. the running dropped search is told to stop', seen.get('stopped') is True, repr(seen))
check('5c. no read search is told to stop',
      [t.stop.is_set() for t in FakeToken.made] == [False] * F + [False, True], [t.stop.is_set() for t in FakeToken.made])

# 6. the real search stops at its next poll once its thread's token is cancelled
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import grid_router                                                           # noqa: E402

obs = grid_router.GridObstacleMap(1)
rt = grid_router.GridRouter(via_cost=0, h_weight=1.0)
far = [(10 ** 6, 10 ** 6, 0)]           # unreachable within the cap: the search runs to it
_, free_its, _ = rt.route_multi(obs, [(0, 0, 0)], far, 20000)
tok = grid_router.CancelToken()
tok.cancel()
grid_router.set_search_cancel(tok)
try:
    _, cut_its, _ = rt.route_multi(obs, [(0, 0, 0)], far, 20000)
finally:
    grid_router.set_search_cancel(None)
_, after_its, _ = rt.route_multi(obs, [(0, 0, 0)], far, 20000)
check('6a. a cancelled token stops the search at its first poll', cut_its == 1024, f'{cut_its} iterations')
check('6b. no token: the search runs to its cap, also after a token is removed',
      free_its == after_its == 20000, f'{free_its}, {after_its}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
