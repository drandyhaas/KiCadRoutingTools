#!/usr/bin/env python3
"""Layer proximity costs held in a tiled dense grid behave exactly like the
hash maps they replace.

A random sequence of single and batch proximity stamps (negative
coordinates, tile borders, far-off cells that do not fit the dense window,
zero/negative costs and out-of-range layers that must be ignored) is applied
to a GridObstacleMap and to a plain Python dict model (cost = max of stamps,
absent = 0). After every phase:
  1. get_layer_proximity_cost agrees with the model on every stamped cell and
     a ring around it, on every layer;
  2. get_stats' layer proximity count matches the model's cell count;
  3. clone and clone_fresh carry the same costs, and stamping the copy leaves
     the original alone;
  4. clear_layer_proximity empties the map, and stamping again works;
  5. content_digest equals the digest the hash-map store gave for the same
     stamps (PINNED_DIGEST, recorded on the hash-map build).
"""
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rust_router'))
sys.path.insert(0, os.path.join(HERE, '..'))

import grid_router  # noqa: E402

LAYERS = 3
PROX_STAT = 3  # get_stats index of the layer proximity count


def _coord(rng):
    r = rng.random()
    if r < 0.02:  # far outside any dense window
        return rng.choice([-1, 1]) * rng.randrange(1 << 20, 1 << 30)
    if r < 0.2:  # around tile borders
        return rng.randrange(-8, 8) * 16 + rng.choice([-1, 0, 15, 16])
    return rng.randrange(-150, 150)


def stamp(m, model, rng, n, touched):
    for _ in range(n):
        if rng.random() < 0.3:
            layer = rng.randrange(-1, LAYERS + 1)
            gx, gy = _coord(rng), _coord(rng)
            cost = rng.randrange(-5, 400)
            m.set_layer_proximity(gx, gy, max(layer, 0), cost)
            rows = [(max(layer, 0), gx, gy, cost)]
        else:
            rows = []
            for _ in range(rng.randrange(1, 60)):
                rows.append((rng.randrange(-1, LAYERS + 1), _coord(rng),
                             _coord(rng), rng.randrange(-5, 400)))
            m.set_layer_proximity_batch(np.array(rows, dtype=np.int32))
        for layer, gx, gy, cost in rows:
            touched.add((gx, gy))
            if 0 <= layer < LAYERS and cost > 0:
                d = model[layer]
                d[(gx, gy)] = max(d.get((gx, gy), 0), cost)


def check(m, model, touched, what):
    for gx, gy in touched:
        for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (16, 16)):
            for layer in range(LAYERS):
                want = model[layer].get((gx + dx, gy + dy), 0)
                got = m.get_layer_proximity_cost(gx + dx, gy + dy, layer)
                assert got == want, (what, gx + dx, gy + dy, layer, got, want)
    assert m.get_stats()[PROX_STAT] == sum(len(d) for d in model), what


def test_layer_proximity_grid():
    rng = random.Random(1)
    m = grid_router.GridObstacleMap(LAYERS)
    model = [dict() for _ in range(LAYERS)]
    touched = set()
    for phase in range(4):
        stamp(m, model, rng, 300, touched)
        check(m, model, touched, 'phase %d' % phase)
        for c in (m.clone(), m.clone_fresh()):
            check(c, model, touched, 'copy')
            c.set_layer_proximity(7, 7, 0, 10 ** 6)
            c.clear_layer_proximity()
            check(c, [dict() for _ in range(LAYERS)], touched, 'copy cleared')
        check(m, model, touched, 'after copy')
        if phase % 2 == 1:
            m.clear_layer_proximity()
            model = [dict() for _ in range(LAYERS)]
            check(m, model, touched, 'cleared')


# content_digest of the seed-2 map below, recorded on the hash-map store
# (upstream main 9514d0e9) before the dense grid replaced it.
PINNED_DIGEST = 0xea9321c8b1e6b982


def seed2_digest():
    rng = random.Random(2)
    m = grid_router.GridObstacleMap(LAYERS)
    model = [dict() for _ in range(LAYERS)]
    stamp(m, model, rng, 400, set())
    d = m.content_digest()
    if PINNED_DIGEST is not None:
        assert d == PINNED_DIGEST, hex(d)
    # the digest sees every cell: a cleared map with the same stamps re-applied
    # in another order digests the same
    m2 = grid_router.GridObstacleMap(LAYERS)
    m2.set_layer_proximity(500, 500, 0, 1)
    m2.clear_layer_proximity()
    rows = [(layer, gx, gy, c) for layer in range(LAYERS)
            for (gx, gy), c in model[layer].items()]
    rng.shuffle(rows)
    m2.set_layer_proximity_batch(np.array(rows, dtype=np.int32))
    assert m2.content_digest() == d
    return d


def test_digest_matches_hash_map_store():
    seed2_digest()


if __name__ == '__main__':
    test_layer_proximity_grid()
    print(hex(seed2_digest()))
    print('ok')
