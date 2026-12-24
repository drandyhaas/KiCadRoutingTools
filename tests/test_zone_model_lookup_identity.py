#!/usr/bin/env python3
"""A fill model found by its zone alone (plane_fill_model.lookup_zone_model) is that zone's.

The call sites that carry no board ask for the model built earlier for a zone OBJECT, which was looked up by the object's
address. A pass that reads the written board again makes new zones, and one can be made where a freed one of an earlier
reading was: it got that board's model, whatever pour it was of, and what a gate then allowed turned on where Python put
its objects.

1. The model built for a zone is found by it, the updated one after a change of copper too.
2. Another zone at that address finds none, and neither does one read again.
3. A zone whose board is gone holds its place while its entry stands: none made later is handed its model.

    python3 tests/test_zone_model_lookup_identity.py
"""
import gc
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
sys.path.insert(0, TESTS_DIR)

from synth import make_net, make_pcb, make_seg                      # noqa: E402
from kicad_parser import BoardInfo, Zone                            # noqa: E402
import plane_fill_model as PFM                                      # noqa: E402

FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    if not ok:
        FAILS.append(what)


def board(x1=20.0):
    z = Zone(net_id=1, net_name='GND', layer='F.Cu', polygon=[(1, 1), (x1, 1), (x1, 9), (1, 9)], clearance=0.2, min_thickness=0.2)
    return make_pcb(nets={1: make_net(1, 'GND'), 2: make_net(2, 'S')}, zones=[z], pads_by_net={},
                    board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0, 0, 30, 10)))


pcb = board()
z = pcb.zones[0]
m = PFM.get_zone_model(pcb, z)
expect(m is not None and PFM.lookup_zone_model(z) is m, 'the model of the zone it was built for')
pcb.segments = [make_seg(5, 5, 9, 5, layer='F.Cu', net_id=2)]
m2 = PFM.get_zone_model(pcb, z)
expect(m2 is not m and PFM.lookup_zone_model(z) is m2, '...and the one of the copper as it is now')

again = board(12.0)
other = again.zones[0]
expect(PFM.lookup_zone_model(other) is None, 'a zone read again: none')
PFM._MODELS_BY_ZONE_ID[id(other)] = PFM._MODELS_BY_ZONE_ID[id(z)]      # (made where the other was)
expect(PFM.lookup_zone_model(other) is None and PFM.lookup_zone_model(z) is m2, 'another zone at the address: none')

k = id(z)
del pcb, z, m, m2
gc.collect()
made = [board(6.0 + 0.001 * i).zones[0] for i in range(400)]
expect(k in PFM._MODELS_BY_ZONE_ID and all(id(q) != k for q in made)
       and not any(PFM.lookup_zone_model(q) for q in made),
       'a zone that is gone: its place is held while its entry stands, and no zone made later finds a model')

print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
sys.exit(1 if FAILS else 0)
