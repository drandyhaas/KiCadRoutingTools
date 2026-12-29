"""Ground return-via coverage: which signal vias have a ground via or a
drilled ground pad of their OWN ground domain within a distance (#1816).

One read-only test with two callers, so the step and the check cannot drift:
`add_gnd_vias.add_gnd_vias_to_existing_board` (route_planes --add-gnd-vias and
the Planes tab) skips a covered via with it, and `py_tools/check_return_vias.py`
and board_score's `advisory.return_vias` report the vias it leaves uncovered.

A SIGNAL via is a via on a net that is neither ground nor power:
- ground is every ground of the board (`net_queries.ground_net_ids`);
- power is `list_nets.power_net_evidence`: a supply, by its name, its pins or
  its parts (`list_nets.net_roles`), or a net the board draws a pour for. A
  supply's via is not a signal and needs no return via of its own.
Return copper is the ground net's vias and its drilled pads (`pad.drill > 0`).

A signal on one side of an isolator returns on that side alone. On a side
without a ground (the mains side of a supply, a relay's contacts) there is no
return via for it, and neither the step nor the check misses one
(`ReturnViaModel.without_ground`).
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional


class ReturnViaModel:
    """The board's ground resolution, its signal vias and its return copper.

    gnd_net_name: an explicit return net (--gnd-via-net) pins every via to
    it; empty resolves each via's return net from its own ground domain.
    zones: the zones the board will hold, when `pcb_data.zones` does not hold
    this call's pours yet (they decide which nets read as power)."""

    def __init__(self, pcb_data, gnd_net_name: Optional[str] = None,
                 zones=None):
        from net_queries import (ground_net_ids, resolve_gnd_net_id, resolve_ground_domains)
        from list_nets import power_net_evidence
        self.pcb_data = pcb_data
        self.explicit_name = (gnd_net_name or "").strip() or None
        # An exact name match first (so an explicit --gnd-via-net is
        # honoured verbatim), then the GND-family resolver.
        self.gnd_net_id = None
        self.inexact_name = None    # resolved name when the explicit one missed
        if self.explicit_name:
            for net_id, net in pcb_data.nets.items():
                if net.name == self.explicit_name:
                    self.gnd_net_id = net_id
                    break
        if self.gnd_net_id is None:
            self.gnd_net_id, resolved = resolve_gnd_net_id(pcb_data,
                                                           self.explicit_name)
            if self.gnd_net_id is not None and self.explicit_name:
                self.inexact_name = resolved
        self.domains = {nid: refs for nid, refs
                        in resolve_ground_domains(pcb_data).items() if refs}
        # Every ground's vias are excluded, not just the resolved one's: an
        # AGND via is not a signal via needing a return path.
        self.ground_ids = {self.gnd_net_id, *(nid for nid, _name in ground_net_ids(pcb_data))}
        self._returns: Dict[int, Optional[int]] = {}
        # {net_id: why it reads as power}, the ground nets left out.
        self.power_why = {nid: why for nid, why
                          in power_net_evidence(pcb_data, zones).items()
                          if nid not in self.ground_ids}
        self.power_ids = set(self.power_why)
        # Existing return copper, per ground net: a via only counts as having
        # a return if the ground copper is in the SAME domain (#489 §5).
        self.existing_by_net: Dict[int, List] = {}
        for nid in self.ground_ids:
            pts = [(v.x, v.y) for v in pcb_data.vias if v.net_id == nid]
            # Drilled pads of that net act as return vias too.
            for pad in pcb_data.pads_by_net.get(nid, []):
                if pad.drill and pad.drill > 0:
                    pts.append((pad.global_x, pad.global_y))
            self.existing_by_net[nid] = pts

    @property
    def found(self) -> bool:
        return self.gnd_net_id is not None

    def return_net_for(self, via) -> Optional[int]:
        """The ground net a signal via returns on: the pinned net, else its
        own domain's (single-domain boards resolve to the one ground); None
        where its side of the board's barriers has no ground."""
        if self.explicit_name:
            return self.gnd_net_id
        if via.net_id not in self._returns:
            from net_queries import resolve_return_net_id
            self._returns[via.net_id] = resolve_return_net_id(self.pcb_data, via.net_id)[0]
        return self._returns[via.net_id]

    def is_signal(self, net_id) -> bool:
        return bool(net_id) and net_id not in self.ground_ids \
            and net_id not in self.power_ids

    def signal_vias(self, net_ids: Optional[Iterable[int]] = None) -> list:
        """The signal vias (on NET_IDS when given) that have a ground to return to."""
        return [v for v in self._signals(net_ids) if self.return_net_for(v) is not None]

    def without_ground(self, net_ids: Optional[Iterable[int]] = None) -> list:
        """...and those on a side of the board that has none."""
        return [v for v in self._signals(net_ids) if self.return_net_for(v) is None]

    def _signals(self, net_ids):
        want = None if net_ids is None else set(net_ids)
        return [v for v in self.pcb_data.vias if self.is_signal(v.net_id)
                and (want is None or v.net_id in want)]

    def nearest_return(self, via, extra: Iterable = ()) -> float:
        """Distance from VIA to the nearest return point of its own return
        net (EXTRA: further points of that net, e.g. vias being placed);
        inf when there is none."""
        pts = self.existing_by_net.get(self.return_net_for(via), [])
        return min((math.hypot(via.x - x, via.y - y)
                    for x, y in (*pts, *extra)), default=math.inf)


def return_via_coverage(pcb_data, distance: float, net_ids=None,
                        gnd_net_name: Optional[str] = None) -> dict:
    """The coverage report: every signal via (on NET_IDS when given) with no
    return point of its own ground domain within DISTANCE mm.

    {'distance_mm', 'gnd_net', 'signal_vias', 'without_ground', 'uncovered', 'power_vias',
     'power_nets': {name: {'vias', 'why'}},
     'by_net': {name: {'signal_vias', 'uncovered'}},
     'uncovered_vias': [{'net', 'x', 'y', 'return_net', 'nearest_mm'}]}
    `uncovered` is None, with a `reason`, when the board has no ground net.
    `without_ground` counts the signal vias on a side of the board's barriers
    that has no ground: they are none of `signal_vias`.
    `power_vias` counts the vias left out as power (on NET_IDS when given),
    and `power_nets` names their nets, each with its via count and why it
    reads as power (`list_nets.power_net_evidence`)."""
    model = ReturnViaModel(pcb_data, gnd_net_name)
    nets = pcb_data.nets
    want = None if net_ids is None else set(net_ids)

    def name(nid):
        n = nets.get(nid)
        return n.name if n and n.name else str(nid)
    power_nets: Dict[str, dict] = {}
    for v in pcb_data.vias:
        if v.net_id in model.power_ids and (want is None or v.net_id in want):
            power_nets.setdefault(name(v.net_id), {
                'vias': 0, 'why': model.power_why[v.net_id]})['vias'] += 1
    sig = model.signal_vias(want)
    out = {'distance_mm': distance,
           'gnd_net': name(model.gnd_net_id) if model.found else None,
           'signal_vias': len(sig),
           'without_ground': len(model.without_ground(want)),
           'power_vias': sum(r['vias'] for r in power_nets.values()),
           'power_nets': dict(sorted(power_nets.items()))}
    if not model.found:
        target = model.explicit_name or 'GND family'
        return {**out, 'uncovered': None, 'by_net': {}, 'uncovered_vias': [],
                'reason': f"no ground net found ({target})"}
    by_net: Dict[str, Dict[str, int]] = {}
    bare = []
    for v in sig:
        row = by_net.setdefault(name(v.net_id),
                                {'signal_vias': 0, 'uncovered': 0})
        row['signal_vias'] += 1
        d = model.nearest_return(v)
        if d > distance:
            row['uncovered'] += 1
            bare.append({'net': name(v.net_id), 'x': round(v.x, 4),
                         'y': round(v.y, 4),
                         'return_net': name(model.return_net_for(v)),
                         'nearest_mm': None if math.isinf(d) else round(d, 3)})
    return {**out, 'uncovered': len(bare), 'by_net': by_net,
            'uncovered_vias': bare}
