"""held.py -- ANSWERS KEPT AS LONG AS THERE IS ROOM FOR THEM: a table of what a search asks again and again, bounded in bytes. Without a bound
such a table grows as long as the search runs, and its size is the search's length, not the board's. The one asked longest ago goes first; asked
again it is found again and says the same."""
import collections

import numpy as np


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
