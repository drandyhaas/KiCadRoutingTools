"""THE SHORT LEGS THAT STAND FIRST: pieces of a net whose way the board depends on, known before any net is routed.

A capacitor works for a chip's pin over the few millimetres between the two. To the plan of all nets (plan_together) that
piece was a leg of a supply's tree like any other, and a tree gives way first: it is found when the last signal is laid. So a
signal ran between the capacitor and its pin, and the capacitor joined its supply far off, or through two vias. Of 733
capacitors within 3 mm of their pin, on supplies without a pour, a foreign track parted 16 %; on the same boards as their
designers drew them 4 %.

`legs` gathers what the GIVERS name, each a function (pcb, config, net_ids) -> [HeldLeg]; whoever knows of such a piece adds
one. The plan finds each before any other route, in the order given, as if the board held only the ones before it, round what
stands in its way: on the layer of its pads with no via, or with one where the two lie on different sides. From then on its ground costs every other net HOLD times what a
signal's does. IT IS GROUND THAT IS KEPT, NOT COPPER: a net with no other way crosses it, so no net stays open for one. Its own net
pays nothing for it, and takes it when its turn comes, there being no shorter way.
"""
import math
from dataclasses import dataclass
from typing import List, Tuple

#: (mm) from edge to edge: a capacitor no farther from its pin than this is there for that pin. On 364 boards their designers let a track
#: part 2 of a hundred capacitors within 2 mm of their pin, 9 between 2 and 3, 18 between 3 and 4, 37 between 4 and 5
CAPACITOR_MM = 3.0

#: (mm) ...and its way to the pin so much longer than the gap at most: a capacitor whose pin is walled in joins its supply where it can. Of
#: the designers' ways 98 of a hundred are no longer on one side of the board, 91 through it
CAPACITOR_ROUND = 3.0


@dataclass(frozen=True)
class HeldLeg:
    """one leg: from any of the pads `ones` to any of `others`, of the net `net_id`; `others` empty: the whole net, every leg of
    it, with vias where it needs them. `why`: who asks, for the report. `width` (mm): the others keep off as from a track so wide,
    0 the run's. `longest` (mm): not held where its way is longer, 0 no limit"""
    net_id: int
    ones: Tuple = ()
    others: Tuple = ()
    why: str = ''
    width: float = 0.0
    longest: float = 0.0


def capacitor_legs(pcb, config, net_ids) -> List[HeldLeg]:
    """From each decoupling capacitor to the nearest supply pin, on its rail, of the chips it serves (placement.groups.decap_population, the one
    rule the placer and its grade read: no capacitor of a connector, a reset or a crystal), within CAPACITOR_MM, on either side of the
    board. The nearest first: of two for one pin the one that stands closer has the straight way. A rail that is poured has its pour"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from placement.grouping import decap_view
    from placement.groups import decap_population
    asked, out = set(net_ids), []
    pins = {nid: set(its) for nid, its in decap_view(pcb).supply_pins().items() if nid in asked}
    for ref, (rails, owners) in decap_population(pcb).items():
        for p in pcb.footprints[ref].pads:
            if p.net_id not in rails or p.net_id not in asked:
                continue
            near = min(((gap(p, q), q.component_ref, q.pad_number, q) for q in pcb.nets[p.net_id].pads
                        if q.component_ref in owners and (q.component_ref, str(q.pad_number)) in pins.get(p.net_id, ())), key=lambda t: t[:3], default=None)
            if near is not None and near[0] <= CAPACITOR_MM:
                q = near[3]
                out.append((near[0], ref, HeldLeg(p.net_id, (q,), (p,), f'{ref} at {q.component_ref}.{q.pad_number}',
                                                  longest=near[0] + CAPACITOR_ROUND)))
    return [leg for _d, _r, leg in sorted(out, key=lambda t: t[:2])]


def converter_legs(pcb, config, net_ids) -> List[HeldLeg]:
    """The short ways of a switching converter's current, from its switch to the coil and on to what the coil feeds"""
    from converters import held_legs
    return held_legs(pcb, config, net_ids)


#: Who names such legs, in the order in which the plan finds them: a converter's have no other way, and a capacitor's may go round them
GIVERS = (converter_legs, capacitor_legs)


def legs(pcb, config, net_ids) -> List[HeldLeg]:
    """every giver's legs of the nets NET_IDS, in the order the plan finds them"""
    return [leg for giver in GIVERS for leg in giver(pcb, config, net_ids)]


def one_side(p, q) -> bool:
    """whether the pads lie on one copper layer"""
    return '*.Cu' in p.layers or '*.Cu' in q.layers or any(l.endswith('.Cu') and l in q.layers for l in p.layers)


def gap(p, q) -> float:
    """(mm) from edge to edge of two pads, by the circles in them"""
    return max(math.dist((p.global_x, p.global_y), (q.global_x, q.global_y)) - (min(p.size_x, p.size_y) + min(q.size_x, q.size_y)) / 2, 0.0)
