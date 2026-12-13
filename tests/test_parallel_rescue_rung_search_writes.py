#!/usr/bin/env python3
"""A rescue rung's search writes the board it is given IN PLACE: the via-in-pad unblock (#189) commits its vias and
stub segments to the board's lists (#803) and registers their sizes. The serial ladder preps the next rung after
those writes; the parallel ladder (net_rescue._parallel_rungs, KRT_RESCUE_WORKERS) must answer the same, and a search
it drops unread must leave nothing behind.

  python3 tests/test_parallel_rescue_rung_search_writes.py

Stand-in prep / search / accept steps (no board). Rung W's search commits a via and registers its size, after the
later rungs' preps have run ahead of it; rung W + 1 is accepted, its answer depending on the vias its prep saw. Later
rungs' searches register sizes too (searches the serial ladder never runs).

1. The parallel ladder returns the serial ladder's answer (rung W + 1 prepped with rung W's via in place).
2. After the call the window's vias and epoch, and the parent's size registry, are the serial ones: rung W's writes
   are there, no dropped search's are.
"""
import os
import sys
import threading
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import net_rescue as nr                                                      # noqa: E402

N, BAD = [0], []
W = nr._SERIAL_RUNGS            # the rung whose search writes; later rungs are prepped ahead of it
RUNGS = W + 5


def check(name, ok, detail=''):
    N[0] += 1
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  ({detail})'))
    if not ok:
        BAD.append(name)


class FakeToken:
    def cancel(self):
        pass


nr._cancel_api = lambda: (FakeToken, lambda t: None)
os.environ.pop('KRT_RESCUE_PAR_CHECK', None)

VIA = object()


def board():
    sizes = {}
    pcb = types.SimpleNamespace(_unblock_via_sizes=sizes)
    window = types.SimpleNamespace(vias=[], segments=[], _unblock_via_sizes=sizes, _copper_epoch=0)
    return window, pcb


def steps(window, ahead):
    def prep(cfg):
        if cfg == W + 3:
            ahead.set()
        return (cfg, len(window.vias), None, None, None)

    def search(cfg, p, win):
        if cfg == W:
            ahead.wait(5)           # the parallel ladder has prepped later rungs by now
            win.vias.append(VIA)
            win._copper_epoch = getattr(win, '_copper_epoch', 0) + 1
            win._unblock_via_sizes[(1, cfg, 0)] = (0.3, 0.15)
        elif cfg > W + 1:
            win._unblock_via_sizes[(1, cfg, 0)] = (0.3, 0.15)
        return {'cfg': cfg, 'vias_seen': p[1]}

    return prep, search, (lambda cfg, r: cfg == W + 1)


def serial():
    window, pcb = board()
    ahead = threading.Event()
    ahead.set()
    prep, search, accepts = steps(window, ahead)
    for cfg in range(RUNGS):
        p = prep(cfg)
        r = search(cfg, p, window)
        if accepts(cfg, r):
            return (r, cfg), window, pcb
    return (None, None), window, pcb


def parallel():
    window, pcb = board()
    prep, search, accepts = steps(window, threading.Event())
    got = nr._parallel_rungs(list(range(RUNGS)), 4, window, pcb, 1, None, prep, search, accepts)
    nr._RUNG_POOL.shutdown(wait=True)        # every dropped search has finished its writes
    nr._RUNG_POOL = None
    return got, window, pcb


s_got, s_win, s_pcb = serial()
p_got, p_win, p_pcb = parallel()
check('1. the parallel answer is the serial one', p_got == s_got, f'{p_got!r} != {s_got!r}')
check('2a. the window holds the serial vias', p_win.vias == s_win.vias, f'{len(p_win.vias)} vs {len(s_win.vias)}')
check('2b. the window epoch is the serial one', p_win._copper_epoch == s_win._copper_epoch,
      f'{p_win._copper_epoch} vs {s_win._copper_epoch}')
check('2c. the parent registry is the serial one', p_pcb._unblock_via_sizes == s_pcb._unblock_via_sizes,
      f'{sorted(p_pcb._unblock_via_sizes)} vs {sorted(s_pcb._unblock_via_sizes)}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
