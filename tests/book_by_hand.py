"""book_by_hand.py -- a party of the one search said to stand where a test wants it, on no lattice: in the book that Search asks who goes across whom (one_buses.Buses.book), which hears of
it from the search alone when a party is laid."""
import numpy as np


def stand(Q, k, nets, lines=(), vias=(), ways=(), lane=False):
    """party k of `nets` stands there by its `lines` [(layer, [(from, to)])], its `vias` [(where, how near another may come)] and, a lane, its `ways` between the parts [(layer, [n, 2] the points)]"""
    book = Q.book()
    if k not in Q._number:
        Q._number[k] = len(Q.said)
        Q.said.append(k)
    ways = [(Q.at_layer(L), np.concatenate([p[:-1], p[1:]], 1)) for L, p in ((L, np.asarray(p, float)) for L, p in ways)]
    book.put(Q._number[k], list(nets), lane, not lane, [(L, s, s) for L, s in ways], [(Q.at_layer(L), [(tuple(map(float, u)), tuple(map(float, v))) for u, v in ls]) for L, ls in lines],
             [(tuple(map(float, v)), float(r)) for v, r in vias])


def gone(Q, *ks):
    for k in ks:
        Q.book().off(Q._number[k])
