"""held.py -- ANSWERS KEPT AS LONG AS THERE IS ROOM FOR THEM: a table of what a search asks again and again, bounded in bytes. Without a bound
such a table grows as long as the search runs, and its size is the search's length, not the board's. The one asked longest ago goes first; asked
again it is found again and says the same. Beside them, tables that stand once for several processes (fixed), and what a process holds and frees (freed_memory)."""
import collections
import hashlib
import os
import sys
import weakref

import numpy as np

# (last on the path: nothing that was found before is found elsewhere now)
sys.path.append(os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router')))
from freed_memory import give_back, holds, left, own, side_by_side, stay_low  # noqa: E402, F401


def bytes_of(got):
    """the bytes of the arrays in `got`, lists and dictionaries of them, each once"""
    seen, todo, n = set(), [got], 0
    while todo:
        o = todo.pop()
        if isinstance(o, np.ndarray):
            while isinstance(o.base, np.ndarray):
                o = o.base
            if id(o) not in seen:
                seen.add(id(o))
                n += o.nbytes
        elif isinstance(o, (list, tuple)):
            todo += o
        elif isinstance(o, dict):
            todo += o.values()
    return n


class Held:
    """{question: its answer} as far as `room` bytes go, `each` what one takes beside its arrays; `gone(question, answer)` is told of each that goes"""

    def __init__(self, room, each=0, gone=None):
        self.room, self.each, self.its, self.bytes, self.gone = room, each, collections.OrderedDict(), 0, gone

    def __call__(self, key, ask):
        got = self.its.get(key)
        if got is not None:
            self.its.move_to_end(key)
            return got[0]
        got = ask()
        n = bytes_of(got) + self.each
        self.its[key] = got, n
        self.bytes += n
        while self.bytes > self.room and len(self.its) > 1:
            old, (it, m) = self.its.popitem(last=False)
            self.bytes -= m
            if self.gone is not None:
                self.gone(old, it)
        return got


_SAID = weakref.WeakValueDictionary()           # ({a table's shape, kind and digest: the one that stands})
LITTLE = 1 << 14                                # (bytes: a smaller one is not worth its digest)


class SomeRows(dict):
    """A TABLE [row, c] OF WHICH A FEW ROWS ARE READ: {row: [c]}, the others not there. A question for a way that keeps to one row reads that one and the pads' (0): with all of them made and
    filled for each, a pair on a board of twenty layers wrote ten times what it read"""

    def __getitem__(self, at):
        return dict.__getitem__(self, at[0])[at[1]] if isinstance(at, tuple) else dict.__getitem__(self, at)


def fixed(*tables):
    """the arrays `tables` as they stand from here on, for whoever asks, in this process and in its copies: nobody writes to them -- one who does has an error, and nobody other numbers.
    ONE THAT SAYS WHAT ANOTHER SAYS IS THAT OTHER: the ways on two layers on which the same things stand, the windows of two nets. Of what the search for the ends reads off a board of 328
    lanes, two fifths stood there twice, in every one of its copies"""
    def one(t):
        if t.nbytes >= LITTLE and t.base is None and t.flags.c_contiguous:
            t = _SAID.setdefault((t.shape, t.dtype.str, hashlib.md5(t).digest()), t)
        t.flags.writeable = False
        return t
    return tuple(map(one, tables))
