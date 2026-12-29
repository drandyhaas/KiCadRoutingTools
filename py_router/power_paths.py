"""The power analysis core: which parts source, sink, pass and shunt current,
where the current each load draws flows, and which pads of a power net carry it.

ONE source for two readers. The analyze-power-nets skill
(py_tools/analyze_power_paths.py, which re-exports everything here) classifies
the parts -- automatically where a part is obvious, from datasheets where it is
not -- traces the current and recommends widths. The route step reads the same
classification to judge which pads of a power net carry current
(``pads_without_current``): the trunk between the pads that do is routed at
the net's width first, and a branch to a pad that carries none (a sense input,
a divider, a pull-up, an enable) takes the default width and is not counted
under width. The skill's classification reaches the route step through the
board's records (``save_power_analysis`` / ``load_power_analysis``,
the ``power_roles`` and ``net_current_ma`` keys); without them the route step
reads the automatic classification alone, and when unsure a pad carries
current.
"""

from __future__ import annotations

import re
import warnings
from dataclasses import dataclass
from typing import Dict, List, Set, Optional, Tuple
from enum import Enum

from kicad_parser import PCBData, Footprint, non_aperture_pads
from net_queries import (  # noqa: F401  (POWER_PIN_KEYWORDS is a public re-export)
    POWER_PIN_KEYWORDS, is_power_pin, is_ground_net_name, is_power_net_name)

class ComponentRole(Enum):
    """Role of a component in power distribution."""
    POWER_SOURCE = "power_source"      # Outputs current (regulators, power inputs)
    CURRENT_SINK = "current_sink"      # Consumes current (ICs, LEDs, motors)
    PASS_THROUGH = "pass_through"      # Current flows through (inductors, fuses, switches)
    SHUNT = "shunt"                    # Branches off main path (decoupling caps, pull-ups)
    UNKNOWN = "unknown"                # Needs AI classification


@dataclass
class ComponentInfo:
    """Information about a component for analysis."""
    ref: str                           # Reference designator (U102, R101, etc.)
    value: str                         # Component value/part number
    footprint_name: str                # Footprint type
    pad_count: int                     # Number of pads
    net_connections: Dict[str, str]    # pad_number -> net_name
    pin_functions: Dict[str, str]      # pad_number -> pinfunction
    pin_types: Dict[str, str]          # pad_number -> pintype
    role: ComponentRole = ComponentRole.UNKNOWN
    current_rating_ma: Optional[float] = None  # Estimated current in mA
    notes: str = ""                    # Additional notes from AI analysis
    supply_nets: Optional[List[str]] = None  # Nets the agent names as this part's rails
    input_nets: Optional[List[str]] = None   # A source's input rails, named by the agent (#1496)
    classified: bool = False           # classify_component() was called on it


@dataclass
class PowerPath:
    """A path through which current flows."""
    source_component: str              # Component ref that sources current
    sink_component: str                # Component ref that sinks current
    nets_in_path: List[str]            # Net names along the path
    components_in_path: List[str]      # Component refs along the path
    estimated_current_ma: float        # Estimated current in mA


def extract_components_for_analysis(pcb_data: PCBData) -> Dict[str, ComponentInfo]:
    """
    Extract component information from PCB for AI analysis.

    Returns a dict of ref -> ComponentInfo for all components.
    Components are pre-classified where obvious, marked UNKNOWN otherwise.
    """
    components = {}

    for ref, fp in pcb_data.footprints.items():
        # Build net connections and pin info
        net_connections = {}
        pin_functions = {}
        pin_types = {}

        for pad in fp.pads:
            net_name = pcb_data.nets[pad.net_id].name if pad.net_id in pcb_data.nets else "(unconnected)"
            net_connections[pad.pad_number] = net_name
            pin_functions[pad.pad_number] = pad.pinfunction or ""
            pin_types[pad.pad_number] = pad.pintype or ""

        info = ComponentInfo(
            ref=ref,
            value=fp.value,
            footprint_name=fp.footprint_name,
            pad_count=len(non_aperture_pads(fp)),   # pins, not apertures
            net_connections=net_connections,
            pin_functions=pin_functions,
            pin_types=pin_types
        )

        # Pre-classify obvious cases
        info.role = _auto_classify_component(ref, fp, pcb_data)

        components[ref] = info

    return components


def _auto_classify_component(ref: str, fp: Footprint, pcb_data: PCBData) -> ComponentRole:
    """
    Automatically classify obvious component types.
    Returns UNKNOWN for components that need AI analysis.
    """
    ref_upper = ref.upper()

    # Check for power_out pins (voltage regulators)
    has_power_out = any(p.pintype == 'power_out' for p in fp.pads)
    if has_power_out:
        return ComponentRole.POWER_SOURCE

    # Capacitors - check if decoupling (to GND) or series
    if ref_upper.startswith('C') and len(ref) > 1 and ref[1].isdigit():
        # Two-terminal by its pins: a 0201's split paste windows are not
        # terminals (#1143; orangecrab's 0201 caps read as 4-pad parts).
        from kicad_parser import non_aperture_pads
        if len(non_aperture_pads(fp)) == 2:
            net_names = [pcb_data.nets.get(p.net_id, type('', (), {'name': ''})()).name
                        for p in fp.pads if p.net_id]
            # If one side is GND, it's a decoupling cap (shunt)
            if any('GND' in n.upper() for n in net_names):
                return ComponentRole.SHUNT
        return ComponentRole.UNKNOWN  # Could be series cap, needs analysis

    # Resistors - usually shunts (pull-ups), unless it is a fuse or one a
    # current is measured by
    if ref_upper.startswith('R') and len(ref) > 1 and ref[1].isdigit():
        from small_supplies import passes_on
        return ComponentRole.PASS_THROUGH if passes_on(fp) else ComponentRole.SHUNT  # AI can override

    # Inductors - pass-through in power path
    if ref_upper.startswith('L') and len(ref) > 1 and ref[1].isdigit():
        return ComponentRole.PASS_THROUGH

    # Ferrite beads - pass-through
    if ref_upper.startswith('FB') and len(ref) > 2 and ref[2].isdigit():
        return ComponentRole.PASS_THROUGH

    # Fuses - pass-through
    if ref_upper.startswith('F') and len(ref) > 1 and ref[1].isdigit():
        return ComponentRole.PASS_THROUGH

    # LEDs - current sinks
    if ref_upper.startswith('LED'):
        return ComponentRole.CURRENT_SINK
    if ref_upper.startswith('D') and len(ref) > 1 and ref[1].isdigit():
        # Could be LED or protection diode - needs analysis
        return ComponentRole.UNKNOWN

    # Switches - pass-through
    if ref_upper.startswith('SW') or (ref_upper.startswith('S') and len(ref) > 1 and ref[1].isdigit()):
        return ComponentRole.PASS_THROUGH

    # Connectors/Terminal blocks - potential power sources
    if ref_upper.startswith(('J', 'P', 'TB', 'CN')):
        return ComponentRole.UNKNOWN  # Could be power input or signal

    # ICs - usually current sinks
    if ref_upper.startswith('U') and len(ref) > 1 and ref[1].isdigit():
        return ComponentRole.CURRENT_SINK

    # Voltage regulators by ref
    if ref_upper.startswith('VR') and len(ref) > 2 and ref[2].isdigit():
        return ComponentRole.POWER_SOURCE

    # Transistors - could be switch or sink
    if ref_upper.startswith('Q') and len(ref) > 1 and ref[1].isdigit():
        return ComponentRole.UNKNOWN

    return ComponentRole.UNKNOWN


def get_components_needing_analysis(components: Dict[str, ComponentInfo]) -> List[ComponentInfo]:
    """
    Get list of components that need AI analysis to determine their role.
    """
    unknown = [c for c in components.values() if c.role == ComponentRole.UNKNOWN]

    # Sort by likely importance (ICs first, then connectors, then others)
    def sort_key(c):
        if c.ref.startswith('U'):
            return (0, c.ref)
        if c.ref.startswith(('J', 'P', 'TB')):
            return (1, c.ref)
        if c.ref.startswith('VR'):
            return (2, c.ref)
        return (3, c.ref)

    return sorted(unknown, key=sort_key)


def classify_component(components: Dict[str, ComponentInfo],
                       ref: str,
                       role: ComponentRole,
                       current_rating_ma: Optional[float] = None,
                       notes: str = "",
                       supply_nets: Optional[List[str]] = None,
                       input_nets: Optional[List[str]] = None) -> None:
    """
    Set the classification for a component based on AI analysis.

    Args:
        components: The components dict to modify
        ref: Component reference designator
        role: The determined role
        current_rating_ma: Estimated current in milliamps
        notes: Any notes from the analysis
        supply_nets: The nets this part draws on (a sink) or feeds (a source),
            for a part whose pads carry no pintype or pin function and whose
            nets are not named like rails. Optional: without it the pads are
            read by pintype, pin function, then net name. For a POWER_SOURCE
            they are its OUTPUTS (a buck's switch node: its output rail is
            reached through the inductor, a PASS_THROUGH).
        input_nets: a POWER_SOURCE's input rails (#1496) -- a regulator whose
            pins say nothing, so the load behind it reaches its input. Never
            taken as one of its outputs. Authoritative (#1774): when given,
            the part's IN-named and power_in pins are not read as inputs, so
            a bias or sense pin on another rail can be left out.
    """
    if ref in components:
        known = set(components[ref].net_connections.values())
        for what, nets in (('supply_nets', supply_nets), ('input_nets', input_nets)):
            missing = [n for n in (nets or ()) if n not in known]
            if missing:
                raise ValueError(f"{ref} has no pad on net(s) {missing} ({what})")
        components[ref].role = role
        components[ref].current_rating_ma = current_rating_ma
        components[ref].notes = notes
        components[ref].supply_nets = list(supply_nets) if supply_nets else None
        components[ref].input_nets = list(input_nets) if input_nets else None
        components[ref].classified = True


_GROUND_PIN_PREFIXES = ('GND', 'VSS', 'AGND', 'DGND', 'PGND')
#: Supply pin FUNCTIONS beyond ``net_queries.POWER_PIN_KEYWORDS`` (which stays
#: as it is, since the placement side reads it too): the names a connector, a
#: bank-supply pin or a battery pin carries (``VBUS``, ``IOVDD_1``, ``VBAT``).
_SUPPLY_FUNCTION_TOKENS = ('VDD', 'VCC', 'VBUS', 'VBAT', 'VSYS')


def _is_supply_pad(pinfunction: str, pintype: str) -> bool:
    fn = (pinfunction or '').upper()
    return (is_power_pin(pinfunction, pintype)
            or any(t in fn for t in _SUPPLY_FUNCTION_TOKENS)
            or fn.startswith(('VIN', 'VOUT')))


def _is_connected(net_name: str) -> bool:
    return bool(net_name) and 'unconnected' not in net_name.lower()


def _supply_nets(comp: ComponentInfo) -> Tuple[List[str], List[str]]:
    """The (rail nets, ground nets) a classified part draws on or feeds.

    A pad is a ground pad when its net is in the GND family or its pin
    function says GND/VSS; it is a supply pad when the pin-level predicate
    says so (``is_power_pin``: a power_in/power_out pintype or a VCC/VDD-style
    pin function). A part whose pads carry neither (no pintype and no pin
    function in the footprint) falls back to its pads on nets NAMED like a rail,
    so a classification is never silently dropped for want of pin metadata
    (#1378). ``comp.supply_nets`` -- the agent saying so -- outranks both.
    """
    rails: List[str] = []
    grounds: List[str] = []
    for pad, net in comp.net_connections.items():
        if not _is_connected(net):
            continue
        fn = comp.pin_functions.get(pad, '')
        pt = comp.pin_types.get(pad, '')
        if is_ground_net_name(net) or fn.upper().startswith(_GROUND_PIN_PREFIXES):
            if net not in grounds:
                grounds.append(net)
        elif _is_supply_pad(fn, pt) and net not in rails:
            rails.append(net)
    if comp.supply_nets:
        rails = [n for n in comp.supply_nets if n not in grounds]
    elif not rails:
        for net in comp.net_connections.values():
            if (_is_connected(net) and net not in grounds and net not in rails
                    and is_power_net_name(net)):
                rails.append(net)
    return rails, grounds


def _regulator_terminals(comp: ComponentInfo) -> Tuple[List[str], List[str]]:
    """(output nets, input nets) of a POWER_SOURCE part.

    Outputs are the `supply_nets` the agent named, else power_out pins or
    OUT-named pins. Inputs are the `input_nets` the agent named, else IN-named
    pins or power_in pins on a non-ground net, read only when the part has
    outputs -- naming its outputs no longer drops a typed regulator's input
    (#1496). Named inputs REPLACE the pins' reading, as `supply_nets` replaces
    the outputs (#1774): an eFuse's bias pin on the raw rail is a power_in pin
    but carries none of the load, and read beside the IN behind its series FET
    it gave the trace a shortcut past the FET. A net named as an input is
    never an output. A part with no output
    and no named input (a connector, a battery holder, a regulator whose
    footprint carries no pintypes) offers its supply rails as outputs and has
    no input, so it is a root source (`root_regulator_warnings` names the ones
    that look like regulators).
    """
    outs: List[str] = []
    named_in = [n for n in (comp.input_nets or ())
                if _is_connected(n) and not is_ground_net_name(n)]
    ins: List[str] = list(named_in)
    if comp.supply_nets:
        outs = [n for n in comp.supply_nets
                if _is_connected(n) and not is_ground_net_name(n) and n not in named_in]
    else:
        for pad, pt in comp.pin_types.items():
            net = comp.net_connections.get(pad, '')
            if not _is_connected(net) or is_ground_net_name(net):
                continue
            fn = comp.pin_functions.get(pad, '').upper()
            if (('power_out' in (pt or '').split('+')
                    or fn in ('OUT', 'VOUT', 'OUTPUT'))
                    and net not in outs and net not in named_in):
                outs.append(net)
    for pad, net in comp.net_connections.items():
        if (not outs or named_in or not _is_connected(net) or is_ground_net_name(net)
                or net in outs or net in ins):
            continue
        fn = comp.pin_functions.get(pad, '').upper()
        pt = (comp.pin_types.get(pad, '') or '').split('+')
        if fn in ('IN', 'VIN', 'INPUT') or ('power_in' in pt and 'no_connect' not in pt):
            ins.append(net)
    if not outs:
        rails, _ = _supply_nets(comp)
        if not rails:
            # Nothing on the part looks like a rail: the classification is the
            # agent's word that it brings power on, so every non-ground net is
            # a terminal. A net no sink draws on and no pass-through joins is
            # never reached by the search, so a data pin here costs nothing.
            rails = [n for n in dict.fromkeys(comp.net_connections.values())
                     if _is_connected(n) and not is_ground_net_name(n)]
        # #1496: a named input is never one of its own outputs
        return [n for n in rails if n not in named_in], named_in
    return outs, ins


def root_regulator_warnings(components: Dict[str, ComponentInfo]) -> List[str]:
    """#1496: one line per classified POWER_SOURCE that is a ROOT (no input)
    while it has pads on two or more rail-named nets -- a regulator whose pins
    say nothing reads as one, and the load behind it then never reaches its
    input rail. A connector on one rail is not named."""
    out = []
    for ref, comp in sorted(components.items()):
        if comp.role != ComponentRole.POWER_SOURCE or not comp.classified:
            continue
        _outs, ins = _regulator_terminals(comp)
        if ins:
            continue
        rails = sorted({n for n in comp.net_connections.values()
                        if _is_connected(n) and not is_ground_net_name(n)
                        and is_power_net_name(n)})
        if len(rails) >= 2:
            out.append(f"{ref} is a root source with pads on rails {', '.join(rails)}: if it "
                       f"is a regulator, name its input with classify_component(..., "
                       f"input_nets=[...]) (and its output with supply_nets=[...]), or "
                       f"its input rail carries none of its load's current")
    return out


def _pass_through_links(components: Dict[str, ComponentInfo]
                        ) -> Dict[str, List[Tuple[str, str]]]:
    """net -> [(PASS_THROUGH ref, other net)]: the conduction a pass-through
    part gives between its non-ground nets, both directions (a clique, #1378)."""
    links: Dict[str, List[Tuple[str, str]]] = {}
    for ref, comp in components.items():
        if comp.role != ComponentRole.PASS_THROUGH:
            continue
        nets = []
        for net in comp.net_connections.values():
            if _is_connected(net) and not is_ground_net_name(net) and net not in nets:
                nets.append(net)
        for a in nets:
            for b in nets:
                if a != b:
                    links.setdefault(a, []).append((ref, b))
    return links


def joined_input_warnings(components: Dict[str, ComponentInfo],
                          paths: List[PowerPath]) -> List[str]:
    """#1774: one line per input net a classified POWER_SOURCE loses to a
    shortcut. When two of a source's inputs, read off its pins (no
    ``input_nets``), are joined through PASS_THROUGH parts -- an eFuse's bias
    pin on the raw rail and its IN behind a series FET -- the trace enters the
    raw rail straight from the source's output, so the net between the
    pass-through and the other input carries none of the load behind the
    source. Named only when a traced path crosses the source and leaves that
    input out; the fix is to name the input that carries the current."""
    links = _pass_through_links(components)

    def joining(a: str, b: str) -> Optional[List[str]]:
        prev = {a: None}
        queue = [a]
        while queue:
            net = queue.pop(0)
            if net == b:
                parts = []
                while prev[net] is not None:
                    net, via = prev[net]
                    parts.append(via)
                return parts[::-1]
            for via, other in links.get(net, ()):
                if other not in prev:
                    prev[other] = (net, via)
                    queue.append(other)
        return None

    out = []
    for ref, comp in sorted(components.items()):
        if (comp.role != ComponentRole.POWER_SOURCE or not comp.classified
                or comp.input_nets):
            continue
        outs, ins = _regulator_terminals(comp)
        if len(ins) < 2:
            continue
        on_path = set()
        for path in paths:
            if ref in path.components_in_path:
                on_path.update(path.nets_in_path)
        reached = [n for n in ins if n in on_path]
        if not reached:
            continue
        for net in ins:
            if net in on_path:
                continue
            for other in reached:
                parts = joining(net, other)
                if parts is None:
                    continue
                out.append(
                    f"{ref}'s inputs {net} and {other} are joined through "
                    f"{', '.join(dict.fromkeys(parts))}: the trace reaches {other} "
                    f"straight from {ref}, so {net} carries none of the load behind "
                    f"{ref} and gets no width from it. If {net} carries {ref}'s "
                    f"current (its IN behind a series FET, with a bias pin on "
                    f"{other}), name it with classify_component(..., "
                    f"input_nets=['{net}'])")
                break
    return out


def untraced_nets(pcb_data: PCBData, components: Dict[str, ComponentInfo],
                  paths: List[PowerPath]) -> Dict[str, str]:
    """{net name: why} of the nets that carry a supply's or a load's current by what stands on them (list_nets.net_roles and
    the outputs it finds) and that no traced load charges: what takes their current is not classified yet. A heater, a motor
    or a fan is no part of the board, so nothing but its plug can stand for it."""
    from list_nets import NetSigns, net_roles
    charged, signs = net_currents_ma(components, paths), NetSigns(pcb_data)
    roles = net_roles(pcb_data, signs)
    lines = {**{n: why for n, (role, why) in roles.items() if role == 'supply'}, **signs.outputs}
    return {n: why for n, why in sorted(lines.items()) if not charged.get(n) and _is_connected(n)}


def trace_power_paths(pcb_data: PCBData,
                      components: Dict[str, ComponentInfo]) -> List[PowerPath]:
    """
    Trace the current each load draws back to the source that feeds it.

    Paths run per (sink part, supply net the sink draws on), so a rail shared
    by several loads is traced for every one of them (#1380). The search runs
    UPSTREAM over a directed graph: a PASS_THROUGH part conducts between its
    non-ground nets in both directions (a 3-terminal FET or load switch
    included, #1378), and a regulator is entered only from its output to its
    input, never the other way (#1381), because a regulator's input rail does
    not draw from its output. Every branch stops at the first source that has
    nothing further upstream (a battery and a USB input feeding one rail are
    two paths, each rail on each branch carrying the load); a source on the
    sink's own net is a one-net path. When no branch reaches such a root, the
    path ends at the nearest regulator crossed, so its input rail still
    carries the load. The recommendation charges a sink once per net however
    many paths name it.

    ``nets_in_path`` runs source side first.
    """
    paths: List[PowerPath] = []

    # Pass-through conduction. A FET or load switch has three nets (the gate
    # being a control net); a clique over the non-ground nets is safe because
    # a dead-end net never lies on the route to a source.
    upstream = _pass_through_links(components)   # net -> [(via_ref, net)]

    def link(ref: str, a: str, b: str) -> None:
        upstream.setdefault(a, []).append((ref, b))

    # Source terminals; a regulator with an input continues the search.
    sources_at: Dict[str, List[str]] = {}
    continues: Set[Tuple[str, str]] = set()       # (source ref, output net)
    for ref, comp in components.items():
        if comp.role != ComponentRole.POWER_SOURCE:
            continue
        outs, ins = _regulator_terminals(comp)
        for out in outs:
            sources_at.setdefault(out, []).append(ref)
            if ins:
                continues.add((ref, out))
                for inn in ins:
                    if inn != out:
                        link(ref, out, inn)

    for ref, comp in components.items():
        if comp.role != ComponentRole.CURRENT_SINK:
            continue
        current_ma = comp.current_rating_ma or 100.0
        rails, _ = _supply_nets(comp)
        for start in rails:
            visited = {start: (None, None)}
            queue = [start]
            roots = []               # (net, source ref): one path each
            fallback = None          # first net entered through a regulator
            while queue:
                net = queue.pop(0)
                here = [r for r in sources_at.get(net, ()) if (r, net) not in continues]
                if here:
                    roots.extend((net, r) for r in sorted(here))
                    continue         # nothing upstream of a root is this load's
                for via, other in upstream.get(net, ()):
                    if other in visited:
                        continue
                    visited[other] = (net, via)
                    queue.append(other)
                    if (fallback is None and
                            components[via].role == ComponentRole.POWER_SOURCE):
                        fallback = (other, via)
            if not roots and fallback is not None:
                roots = [fallback]
            for end, source_ref in roots:
                nets_in, via_in = [], []
                cur = end
                while cur is not None:
                    nets_in.append(cur)
                    prev, via = visited[cur]
                    if via:
                        via_in.append(via)
                    cur = prev
                paths.append(PowerPath(
                    source_component=source_ref,
                    sink_component=ref,
                    nets_in_path=nets_in,
                    components_in_path=via_in,
                    estimated_current_ma=current_ma))
    return paths


def classified_parts_without_nets(components: Dict[str, ComponentInfo]
                                  ) -> List[str]:
    """Refs the agent classified (``classify_component``) that reach no net (#1378).

    A sink or source with no supply or ground net, or a pass-through joining
    fewer than two non-ground nets, contributes nothing to a width; the cure
    is to name its nets (``classify_component(..., supply_nets=[...])``).
    """
    lost = []
    for ref, comp in components.items():
        if not comp.classified:
            continue
        if comp.role == ComponentRole.CURRENT_SINK:
            rails, grounds = _supply_nets(comp)
            if not rails and not grounds:
                lost.append(ref)
        elif comp.role == ComponentRole.POWER_SOURCE:
            if not _regulator_terminals(comp)[0]:
                lost.append(ref)
        elif comp.role == ComponentRole.PASS_THROUGH:
            nets = {n for n in comp.net_connections.values()
                    if _is_connected(n) and not is_ground_net_name(n)}
            if len(nets) < 2:
                lost.append(ref)
    return lost


def net_currents_ma(components: Dict[str, ComponentInfo],
                    paths: List[PowerPath]) -> Dict[str, float]:
    """{net name: mA} the traced loads put on each net.

    A sink's ``current_rating_ma`` is its total supply current and is charged
    ONCE to every supply net it draws on, whether through a traced path or
    straight from its pins (#1377). A source's rating is a limit, not a load,
    and is never added. Each ground net carries the sinks that have a pad on
    it, once each. ``get_power_net_recommendations`` turns these into widths;
    ``save_power_analysis`` records them beside the classification.
    """
    net_currents: Dict[str, float] = {}
    charged: Set[Tuple[str, str]] = set()          # (sink ref, net)

    def charge(ref: str, net: str, ma: float) -> None:
        if (ref, net) not in charged:
            charged.add((ref, net))
            net_currents[net] = net_currents.get(net, 0.0) + ma

    for path in paths:
        for net_name in path.nets_in_path:
            charge(path.sink_component, net_name, path.estimated_current_ma)

    for ref, comp in components.items():
        if comp.role != ComponentRole.CURRENT_SINK:
            continue
        current = comp.current_rating_ma or 100.0
        rails, grounds = _supply_nets(comp)
        for net_name in rails + grounds:
            charge(ref, net_name, current)
    return net_currents


def current_to_width_mm(current_ma: float) -> float:
    """Recommended track width (mm) for a current in mA: the IPC-2221 width
    table (see docs/power-nets.md) with a 2x safety factor -- manufacturing
    tolerance margin, thermal headroom, trace resistance reduction. That table
    is IPC-2221's, not IPC-2152's as this claimed before #489 Sec. 6, and it is
    for 1 oz copper: on half of that the factor is used up. The one
    table: the skill's recommendations and the width autoroute asks of a
    traced power net (autoroute.rail_width_sources) both read it."""
    if current_ma < 50:
        return 0.30   # IPC: 0.15 -> 2x = 0.30
    elif current_ma < 100:
        return 0.50   # IPC: 0.25 -> 2x = 0.50
    elif current_ma < 500:
        return 0.70   # IPC: 0.35 -> 2x = 0.70
    elif current_ma < 1000:
        return 1.00   # IPC: 0.50 -> 2x = 1.00
    elif current_ma < 2000:
        return 1.20   # IPC: 0.60 -> 2x = 1.20
    elif current_ma < 5000:
        return 2.00   # IPC: 1.00 -> 2x = 2.00
    else:
        return WIDEST_BY_CURRENT   # IPC: 1.50 -> 2x = 3.00; consider using planes


#: The current (mA) from which a net is a power net: below it a track of any width carries it.
MIN_CURRENT_MA = 50.0
#: The width at the open end of current_to_width_mm's table: what a net of 5 A and more needs AT LEAST, and from where on a
#: pour is the copper for it: no step draws a track wider unasked (rail_widths.useful_widths).
WIDEST_BY_CURRENT = 3.0


def recorded_widths(pcb_data, input_file: Optional[str] = None) -> Dict[str, float]:
    """{net name: mm}: the width each net asks for by the current that the recorded analysis traced through it
    (``net_current_ma``, the analyze-power-nets skill's), by the one table. Nets of less than MIN_CURRENT_MA are left out,
    as in the recommendations, and a ground that has a pour: its current runs there. {} on a board without such a record.
    Every step that draws a net reads it here."""
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    _roles, currents = load_power_analysis(pcb_data, input_file)
    if not currents:
        return {}
    poured = {pcb_data.nets[z.net_id].name for z in pour_zones(getattr(pcb_data, 'zones', None)) if z.net_id in pcb_data.nets and not z.in_footprint}
    carried = poured & board_grounds(pcb_data).keys()
    return {net: current_to_width_mm(ma) for net, ma in currents.items() if ma >= MIN_CURRENT_MA and net not in carried}


def asked_widths(pcb_data, power_nets, power_nets_widths, input_file: Optional[str] = None) -> Dict[int, float]:
    """{net id: mm}: the width a step that draws tracks is asked for each power net: what the call says of those it names
    (--power-nets / --power-nets-widths), and of any other net the width of its current on record (recorded_widths)."""
    from net_queries import identify_power_nets
    named = identify_power_nets(pcb_data, list(power_nets), list(power_nets_widths)) if power_nets and power_nets_widths else {}
    by_current = recorded_widths(pcb_data, input_file)
    return {**{i: by_current[n.name] for i, n in pcb_data.nets.items() if n.name in by_current}, **named}


def get_power_net_recommendations(pcb_data: PCBData,
                                  components: Dict[str, ComponentInfo],
                                  paths: List[PowerPath],
                                  min_current_ma: float = MIN_CURRENT_MA) -> Dict[str, float]:
    """
    Get recommended track widths for power nets based on traced paths.

    A sink's ``current_rating_ma`` is its total supply current and is charged
    ONCE to every supply net it draws on, whether through a traced path or
    straight from its pins (#1377). A source's rating is a limit, not a load,
    and is never added. Each ground net carries the sinks that have a pad on
    it, once each.

    Args:
        pcb_data: Parsed PCB data
        components: Classified components
        paths: Traced power paths
        min_current_ma: Minimum current to consider for power routing

    Returns:
        Dict of net_name -> recommended_width_mm
    """
    lost = classified_parts_without_nets(components)
    if lost:
        warnings.warn(
            f"classified part(s) {', '.join(sorted(lost))} reach no power net, so "
            f"they contribute no width; name their nets with "
            f"classify_component(..., supply_nets=[...])", stacklevel=2)
    for line in root_regulator_warnings(components) + joined_input_warnings(components, paths):
        warnings.warn(line, stacklevel=2)
    left = untraced_nets(pcb_data, components, paths) if getattr(pcb_data, 'footprints', None) else {}
    if left:
        warnings.warn(
            f"no load is traced through {len(left)} net(s) that carry one by what stands on them: "
            + '; '.join(f'{n} ({why})' for n, why in left.items())
            + ". Classify what takes their current. A heater, a motor, a fan is its plug: classify_component(<plug>, "
              "CURRENT_SINK, current_rating_ma=.., supply_nets=[all its nets on the plug]); a driver is a POWER_SOURCE from "
              "input_nets to supply_nets, its outputs; a switch, a jumper or a diode in the way a PASS_THROUGH", stacklevel=2)

    from plane_resistance import assumed_inner_copper_note
    note = assumed_inner_copper_note(
        pcb_data, getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None) or ())
    if note:
        warnings.warn(note, stacklevel=2)

    net_currents = net_currents_ma(components, paths)

    return {net_name: current_to_width_mm(current_ma)
            for net_name, current_ma in net_currents.items()
            if current_ma >= min_current_ma}


# ---------------------------------------------------------------------------
# Which pads of a power net carry current: the route step reads the same
# classification and the same tracing as the skill (one source).
# ---------------------------------------------------------------------------

#: KiCad pin types that declare a SIGNAL pin. A pad of a sink or a source
#: typed so, whose pin function names no supply, ground or regulator
#: terminal, carries none of the part's supply current: an enable, a sense
#: input, a feedback pin tied to a rail.
SIGNAL_PINTYPES = frozenset({'input', 'output', 'bidirectional', 'tri_state',
                             'open_collector', 'open_emitter'})
_TERMINAL_FUNCTIONS = ('IN', 'VIN', 'INPUT', 'OUT', 'VOUT', 'OUTPUT')
_FED_BY = re.compile(r'(?:[PAS]?VIN|VI|VS|VM|VPP|V?BAT)\d?|V[+-]')


def fed_by(pinfunction: str) -> bool:
    """Is it the pin a chip, a driver or an amplifier is fed by (PVIN, VS, V+,
    BAT), whatever type its symbol gives it? KiCad's number behind the name is
    not read (VIN_3)."""
    return bool(_FED_BY.fullmatch(re.sub(r'_\d+$', '', (pinfunction or '').strip().upper())))


def pad_is_signal_pin(pinfunction: str, pintype: str) -> bool:
    """The pad's OWN metadata says it is a signal pin: a signal pintype
    (SIGNAL_PINTYPES), and a pin function that names no supply (the supply
    reading of ``_supply_nets``), ground or regulator terminal. A pad with no
    metadata is never one: the board then does not say, and a pad nobody can
    read carries current."""
    types = set((pintype or '').split('+'))
    if not types & SIGNAL_PINTYPES:
        return False
    fn = (pinfunction or '').strip().upper()
    return not (_is_supply_pad(pinfunction, pintype)
                or fn.startswith(_GROUND_PIN_PREFIXES)
                or fn in _TERMINAL_FUNCTIONS
                or fed_by(fn))


def nets_that_may_carry_current(components: Dict[str, ComponentInfo],
                                paths: List[PowerPath],
                                asked=()) -> Set[str]:
    """The nets the analysis cannot rule out as carrying current: every net a
    traced load charges (``net_currents_ma``), every terminal of a source,
    every ground net, the nets in ``asked`` (the run's width-asked power nets:
    the user said they carry current), every net a pass-through or an UNKNOWN
    part touches, and every net a sink's or a source's pad sits on unless
    that pad carries none (``pad_current_reason``: a pad nobody can read, with
    no metadata and no agent classification, may draw). A shunt part whose
    other nets are all outside this set -- a pull-up to an enable pin the
    board types as an input, a divider's top to a feedback pin, a filter cap
    on an ADC input -- carries none."""
    nets: Set[str] = set(net_currents_ma(components, paths))
    nets.update(asked or ())
    for comp in components.values():
        conn = [(p, n) for p, n in comp.net_connections.items() if _is_connected(n)]
        nets.update(n for _p, n in conn if is_ground_net_name(n))
        if comp.role in (ComponentRole.PASS_THROUGH, ComponentRole.UNKNOWN):
            nets.update(n for _p, n in conn)
        elif comp.role in (ComponentRole.CURRENT_SINK, ComponentRole.POWER_SOURCE):
            if comp.role == ComponentRole.POWER_SOURCE:
                outs, ins = _regulator_terminals(comp)
                nets.update(outs)
                nets.update(ins)
            nets.update(n for p, n in conn
                        if pad_current_reason(comp, p, n, nets) is None)
    return nets


def pad_current_reason(comp: ComponentInfo, pad_number: str, net: str,
                       may_carry: Set[str]) -> Optional[str]:
    """None when this pad of ``comp`` on ``net`` carries current, else why it
    carries none. Conservative: a pad carries current unless its part's role
    and the board (or the agent's classification) say otherwise.

      * PASS_THROUGH and UNKNOWN parts: every pad carries current.
      * a SHUNT part (a decoupling cap, a pull-up, a divider): carries
        current when any of its other nets may (``may_carry``: a cap's ground
        side does), else none -- a resistor from a rail to an enable, a
        feedback node or an ADC input.
      * a CURRENT_SINK: its ground pads carry; with the agent's
        ``supply_nets`` a pad on another net carries none; else a pad its own
        metadata types as a signal pin (``pad_is_signal_pin``) carries none.
      * a POWER_SOURCE: its terminals (``_regulator_terminals``) carry; with
        the agent's nets named a pad on another net carries none; else a
        signal pin carries none.
    """
    if not _is_connected(net):
        return None
    role = comp.role
    if role in (ComponentRole.PASS_THROUGH, ComponentRole.UNKNOWN):
        return None
    fn = comp.pin_functions.get(pad_number, '') or ''
    pt = comp.pin_types.get(pad_number, '') or ''
    if role == ComponentRole.SHUNT:
        others = sorted({n for p, n in comp.net_connections.items()
                         if p != pad_number and n != net and _is_connected(n)})
        if any(n in may_carry for n in others):
            return None
        return (f"a shunt part to {', '.join(others)}, which carries no current"
                if others else "a shunt part with no other net")
    if is_ground_net_name(net) or fn.upper().startswith(_GROUND_PIN_PREFIXES):
        return None
    if role == ComponentRole.CURRENT_SINK:
        if comp.supply_nets:
            return (None if net in comp.supply_nets
                    else f"{comp.ref} draws on {', '.join(comp.supply_nets)}")
    elif role == ComponentRole.POWER_SOURCE:
        if comp.supply_nets or comp.input_nets:
            outs, ins = _regulator_terminals(comp)
            return (None if net in outs or net in ins
                    else f"not one of {comp.ref}'s terminals "
                         f"({', '.join(outs + ins)})")
    else:
        return None
    if pad_is_signal_pin(fn, pt):
        return f"pin {fn or pad_number} is a {pt} pin"
    return None


def apply_power_roles(components: Dict[str, ComponentInfo],
                      roles: Dict[str, dict]) -> List[str]:
    """Apply a recorded classification (``load_power_analysis``'s roles) over
    the automatic one, as ``classify_component`` would. Returns the refs it
    could not apply (no such part, an unknown role, a net the part has no pad
    on): a board changed since the analysis."""
    skipped = []
    for ref, rec in (roles or {}).items():
        try:
            role = ComponentRole(rec.get('role'))
            classify_component(components, ref, role,
                               current_rating_ma=rec.get('current_ma'),
                               notes=rec.get('notes') or '',
                               supply_nets=rec.get('supply_nets'),
                               input_nets=rec.get('input_nets'))
            if ref not in components:
                skipped.append(ref)
        except (ValueError, TypeError, AttributeError):
            skipped.append(ref)
    return skipped


def power_role_records(components: Dict[str, ComponentInfo]) -> Dict[str, dict]:
    """{ref: record} of every part ``classify_component`` classified: the
    agent's word, which the automatic classification cannot reproduce."""
    out = {}
    for ref, c in sorted(components.items()):
        if not c.classified:
            continue
        rec = {'role': c.role.value}
        if c.current_rating_ma is not None:
            rec['current_ma'] = float(c.current_rating_ma)
        if c.supply_nets:
            rec['supply_nets'] = list(c.supply_nets)
        if c.input_nets:
            rec['input_nets'] = list(c.input_nets)
        if c.notes:
            rec['notes'] = c.notes
        out[ref] = rec
    return out


def save_power_analysis(board_path: str, components: Dict[str, ComponentInfo],
                        paths: List[PowerPath], verbose: bool = True,
                        board=None) -> bool:
    """Record the analysis in the board's records (the sibling .kicad_pro's
    ``kicad_routing_tools``, carried down a chain by the project copy): the
    parts the agent classified (``power_roles``) and the current each net
    carries (``net_current_ma``). Every route step then judges which pads
    carry current from this classification (``pads_without_current``).
    ``board`` (the GUI): into the
    live board's records instead."""
    from protected_nets import persist_power_analysis, pro_path_for_board
    currents = {n: round(float(ma), 1)
                for n, ma in net_currents_ma(components, paths).items()}
    return persist_power_analysis(
        pro_path_for_board(board_path) if board_path else None,
        power_role_records(components), currents, verbose=verbose, board=board)


def load_power_analysis(pcb_data, input_file: Optional[str] = None
                        ) -> Tuple[Dict[str, dict], Dict[str, float]]:
    """(power_roles, net_current_ma) recorded for this board, ({}, {}) when
    none: the live board's records for a PCBData built from pcbnew, else the
    file's (``input_file``, else PCBData.source_path)."""
    from protected_nets import read_power_analysis_for_pcb_data
    return read_power_analysis_for_pcb_data(pcb_data, input_file)


def classified_components(pcb_data, input_file: Optional[str] = None
                          ) -> Dict[str, ComponentInfo]:
    """The automatic classification with the recorded one applied over it."""
    components = extract_components_for_analysis(pcb_data)
    roles, _ = load_power_analysis(pcb_data, input_file)
    if roles:
        apply_power_roles(components, roles)
    return components


_CACHE_ATTR = '_power_current_pads'


def pads_without_current(pcb_data, net_names, asked=(),
                         input_file: Optional[str] = None
                         ) -> Dict[str, Dict[Tuple[str, str], str]]:
    """{net name: {(ref, pad number): why}} for the pads of ``net_names``
    that carry no current, judged by ``pad_current_reason`` over the
    classification ``classified_components`` gives (the recorded one over the
    automatic one) and the nets ``nets_that_may_carry_current`` cannot rule
    out (``asked``: the run's width-asked power nets). A net absent from the
    result has no such pad; nor has one of a net class wider than the Default
    class (list_nets.wide_class_nets): the board asks that width of the whole
    net, a memory's lines too, whatever its pins take. On the output of a power
    stage (list_nets.net_roles) the pin that drives it, typed an output like any
    signal's, carries the load's current. Cached on ``pcb_data`` per (nets,
    asked): the parts do not change during a route step."""
    key = (frozenset(net_names), frozenset(asked or ()))
    cache = getattr(pcb_data, _CACHE_ATTR, None)
    if isinstance(cache, dict) and key in cache:
        return cache[key]
    components = classified_components(pcb_data, input_file)
    paths = trace_power_paths(pcb_data, components)
    may = nets_that_may_carry_current(components, paths, asked)
    from list_nets import NetSigns, net_roles, wide_class_nets
    board = input_file or getattr(pcb_data, 'source_path', None)
    wanted = set(net_names) - (wide_class_nets(pcb_data, board).keys() if board else set())
    signs = NetSigns(pcb_data)
    net_roles(pcb_data, signs)
    out: Dict[str, Dict[Tuple[str, str], str]] = {}
    for net in pcb_data.nets.values():
        if net.name not in wanted:
            continue
        for pad in net.pads:
            comp = components.get(pad.component_ref)
            if comp is None:
                continue
            why = pad_current_reason(comp, pad.pad_number, net.name, may)
            if why is not None and not (net.name in signs.outputs and comp.role in (ComponentRole.CURRENT_SINK, ComponentRole.POWER_SOURCE)):
                out.setdefault(net.name, {})[(pad.component_ref, pad.pad_number)] = why
    if not isinstance(cache, dict):
        cache = {}
        try:
            setattr(pcb_data, _CACHE_ATTR, cache)
        except AttributeError:
            pass
    cache[key] = out
    return out
