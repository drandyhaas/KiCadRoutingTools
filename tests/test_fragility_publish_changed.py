"""A plane-fragility refresh republishes only the pour nets it re-eroded, and
hands on its islands' cost rows as they stand.

Every commit, rip and restore refreshes the field. Republishing EVERY pour
net's rows through `_dedup_max` after each one re-sorted ~10^6 rows of a
board-sized pour thousands of times, the largest cost of a route step on
boards with planes; joined into one table a net, the rows were in memory
twice. What a net's entry puts on the map must still be exactly what the
full publish gave: the largest cost where a net's zones overlap.

Rows:
  - after each of a series of refreshes, every net's entry prices the map as
    the full sort-and-dedup of its islands' rows does, and `once_each`, for
    who adds the sources up, is one row per cell with that cost;
  - the entry holds the islands' own tables, no copy of them;
  - a refresh that touches one pour only leaves the other's entry as it was,
    and gives a changed net a new one.

    python3 tests/test_fragility_publish_changed.py
"""

import contextlib
import io
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plane_fragility as pf  # noqa: E402
from kicad_parser import BoardInfo, Net, PCBData, Segment, Via, Zone  # noqa: E402
from obstacle_costs import merge_track_proximity_costs  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
import rust_alloc  # noqa: E402,F401
from grid_router import GridObstacleMap  # noqa: E402

GND, VCC, SIG = 1, 2, 3


def _board():
    """GND and VCC pours side by side on F.Cu, and two overlapping GND zones
    on B.Cu. No source file, so the field is rasterized from the outlines."""
    nets = {GND: Net(GND, 'GND'), VCC: Net(VCC, 'VCC'), SIG: Net(SIG, 'SIG')}
    zones = [Zone(GND, 'GND', 'F.Cu', [(0, 0), (10, 0), (10, 10), (0, 10)]),
             Zone(VCC, 'VCC', 'F.Cu', [(20, 0), (30, 0), (30, 10), (20, 10)]),
             Zone(GND, 'GND', 'B.Cu', [(0, 0), (12, 0), (12, 10), (0, 10)]),
             Zone(GND, 'GND', 'B.Cu', [(8, 0), (20, 0), (20, 10), (8, 10)])]
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'])
    return PCBData(board_info=bi, nets=nets, footprints={}, vias=[], segments=[],
                   pads_by_net={}, zones=zones)


def _rowset(a):
    return {tuple(int(v) for v in r) for r in a}


def _full(field, net_id):
    """What the full publish wrote for one net: every island's rows, one per
    cell, the largest cost kept."""
    return pf._dedup_max(np.vstack([t for st in field.states if st.net_id == net_id for t in st.strips]))


def _priced(costs):
    """the cells of the two layers as a map has them with `costs` on it alone"""
    obs = GridObstacleMap(2)
    merge_track_proximity_costs(obs, {'x': costs})
    return [obs.get_layer_proximity_cost(gx, gy, li) for li in (0, 1) for gx in range(-3, 304, 3) for gy in range(-3, 104)]


def main():
    fails = []

    def ok(label, cond, detail=''):
        print(f"  [{'ok' if cond else 'FAIL'}] {label}"
              f"{'' if cond else ': ' + str(detail)}")
        if not cond:
            fails.append(label)

    pcb, cache = _board(), {}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2)
    with contextlib.redirect_stdout(io.StringIO()):
        pf.register_plane_fragility(pcb, cfg, cache)
    field = cfg._fragility_field
    gk, vk = pf.fragility_cache_key(GND), pf.fragility_cache_key(VCC)

    ok('the overlapping GND zones share cells', len(cache[gk]) > len(_full(field, GND)))
    ok('an entry holds the islands\' own tables', all(any(t is s for st in field.states for s in st.strips) for k in (gk, vk) for t in cache[k].tables()))

    # foreign copper landing across the GND pours only, one change at a time
    changes = [([Segment(5.0, 0.5, 5.0, 9.5, 0.2, 'F.Cu', SIG)], []),
               ([Segment(9.0, 1.0, 11.0, 9.0, 0.2, 'B.Cu', SIG)], []),
               ([], [Via(3.0, 3.0, 0.45, 0.2, ['F.Cu', 'B.Cu'], SIG)])]
    for n, (segs, vias) in enumerate(changes, 1):
        gnd_before, vcc_before = cache[gk], cache[vk]
        pcb.segments.extend(segs)
        pcb.vias.extend(vias)
        pf.fragility_on_copper_change(cfg, pcb, segs, vias)
        for name, k, net in (('GND', gk, GND), ('VCC', vk, VCC)):
            full, (once,) = _full(field, net), cache[k].once_each()
            ok(f'change {n}: {name} prices the map as the full publish', _priced(cache[k]) == _priced(full) and any(_priced(full)))
            ok(f'change {n}: {name} adds up as the full publish, one row per cell', len(once) == len(full) and _rowset(once) == _rowset(full))
        ok(f'change {n}: GND has a new entry', cache[gk] is not gnd_before)
        if not vias:
            ok(f'change {n}: VCC, untouched, is not republished',
               cache[vk] is vcc_before)

    field.publish()
    ok('a full publish keeps every key',
       {k for k in cache if isinstance(k, tuple)} == {gk, vk})

    print('ALL PASS' if not fails else f'{len(fails)} FAILED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
