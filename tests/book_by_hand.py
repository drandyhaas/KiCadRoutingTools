"""book_by_hand.py -- a party of the one search said to stand where a test wants it: on no lattice, in the book that Search asks who goes across whom (one_buses.Buses.book), and in the
passages its way leads through (Search.stands_in). Both hear of it from the search alone when a party is laid."""
import types

import numpy as np

import one_search as OS


def stand(Q, k, nets, lines=(), vias=(), ways=(), lane=False):
    """party k of `nets` stands there by its `lines` [(layer, [(from, to)])], its `vias` [(where, how near another may come)] and, a lane, its `ways` between the parts [(layer, [n, 2] the points)]"""
    book = Q.book()
    if k not in Q._number:
        Q._number[k] = len(Q.said)
        Q.said.append(k)
    ways = [(Q.at_layer(L), np.concatenate([p[:-1], p[1:]], 1)) for L, p in ((L, np.asarray(p, float)) for L, p in ways)]
    book.put(Q._number[k], list(nets), lane, not lane, [(L, s, s) for L, s in ways], [(Q.at_layer(L), [(tuple(map(float, u)), tuple(map(float, v))) for u, v in ls]) for L, ls in lines],
             [(tuple(map(float, v)), float(r)) for v, r in vias])


def passages(Q):
    """the lanes of Q, a search of a few fields made by hand, counted in the passages their ways (`way`) lead through; nobody goes under a part"""
    Q._through, Q._load, Q._mids, Q._under, Q._rank, Q.gap_of = {}, {}, {}, {}, {}, dict.fromkeys(Q.lanes, types.SimpleNamespace(place=lambda *_a: []))
    Q.stands_in, Q.too_many = lambda k: OS.Search.stands_in(Q, k), lambda *its: OS.Search.too_many(Q, *its)
    for k in Q.lanes:
        Q.stands_in(k)
    return Q


def gone(Q, *ks):
    for k in ks:
        Q.book().off(Q._number[k])
