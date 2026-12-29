"""WHAT A BOARD'S SWITCHING CONVERTERS ARE, AND ITS HOT PADS: the one place every step asks.

    nodes(pcb)      the nets between a converter's switch and its coil, which carry its whole current in pulses
    inputs(pcb)     where its current comes in pulses beside that: its supply pins and the capacitor that feeds them; of a
                    converter that steps up, the pad that gives the pulses on and the capacitor there
    held_legs(..)   the short ways of its current, for the plan of all nets to hold before any other route (held_first)
    hot_pads(pcb)   the pads that lead the heat out of their parts

THE RECORD COMES FIRST (circuit_record): an agent that read the datasheets put it there, and where a kind is on record no name, pin or shape is asked -- also where the
record says that the board has none. Only where nothing is recorded, as when autoroute.py runs by itself, or where the record says "not known", is it read off the board file: the
nodes by placement.emc_roles.power_switch_nodes, the inputs by switch_patches.input_pads and pulse_pads, the hot pads by route_planes.is_thermal_pad. Each answer is a
circuit_record.Found, which tells which of the two it was (`recorded`, `by`).
"""


def nodes(pcb):
    """Found: the switch nodes of the board, each a dictionary of `net`, `part` (the converter, or the transistor), `inductor` (its coil) and `parts` (the references on the
    net that carry the coil's current, these two among them)"""
    from circuit_record import Found, on_record
    said = on_record(pcb, 'switch_node')
    if said is None:
        import _placer_path  # noqa: F401  (placement lives in py_placer/)
        from placement.emc_roles import power_switch_nodes
        return Found(power_switch_nodes(pcb))
    on = {n.name: {p.component_ref for p in n.pads} for n in pcb.nets.values() if n.name}
    return Found([{'net': r['net'], 'kind': 'switch node', 'part': r['chip'], 'inductor': r['coil'], 'read': 'on record', 'evidence': r['why'],
                   'parts': [ref for ref in dict.fromkeys([r['chip'], r['coil'], *(r.get('parts') or ())]) if ref in on[r['net']]]}
                  for r in said if {r['chip'], r['coil']} <= on[r['net']]], recorded=True, by=said.by, none=said.none)


def inputs(pcb, at=None):
    """Found: [(net id, face, chip, [its supply pins], the pad of the capacitor that feeds them)] of the converters whose nodes are AT (nodes(pcb)), and the same of
    the pad by which a converter that steps up gives its pulses on (the chip's, its diode's) with the capacitor that takes them"""
    from circuit_record import Found, on_record
    from geometry_utils import pad_copper_shape, shape_geom
    from paste_apertures import pad_on_copper_side
    from switch_patches import input_pads, pulse_pads
    said = on_record(pcb, 'input_loop')
    if said is None:
        at, shape = nodes(pcb) if at is None else at, lambda p: shape_geom(*pad_copper_shape(p))
        rows = input_pads(pcb, at, shape)
        return Found(rows + [r for r in pulse_pads(pcb, at, shape) if r[:3] not in {q[:3] for q in rows}])
    out = []
    for r in said:
        pins = [p for p in pcb.footprints[r['chip']].pads if str(p.pad_number) in r['pins'] and p.net_id and p.pad_type != 'np_thru_hole']
        for net_id in dict.fromkeys(p.net_id for p in pins):
            cap = next((p for p in pcb.footprints[r['cap']].pads if p.net_id == net_id), None)
            face = next((l for l in (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1]) if cap and pad_on_copper_side(cap, l)
                         and any(p.net_id == net_id and pad_on_copper_side(p, l) for p in pins)), None)
            if face:
                out.append((net_id, face, r['chip'], [p for p in pins if p.net_id == net_id and pad_on_copper_side(p, face)], cap))
    return Found(out, recorded=True, by=said.by, none=said.none)


def held_legs(pcb, config, net_ids):
    """What the plan of all nets holds of a converter before any other route (held_first.GIVERS): from its switch, and from a diode or a second transistor beside it, to
    the coil; and from the coil to the nearest pad of what it feeds. Pad to pad along the least tree, on the layer the pads stand on, the nodes before the outputs and the
    shorter first: a node has no plane to go by, and nothing takes its current but this. A strip as wide as the narrower of the two ends is kept for its patch
    (switch_patches). The way from the capacitor at the input to its pin is the capacitors' giver's"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from geometry_utils import pad_copper_shape, shape_geom
    from held_first import HeldLeg
    from list_nets import board_grounds
    from paste_apertures import pad_on_copper_side
    from switch_patches import across, output_pads
    shape = lambda p: shape_geom(*pad_copper_shape(p))                                       # noqa: E731
    ids, grounds, asked = {n.name: i for i, n in pcb.nets.items() if n.name}, board_grounds(pcb), set(net_ids)
    at, out = nodes(pcb), []

    def leg(kind, net_id, ones, others, why):
        far = min(shape(p).distance(shape(q)) for p in ones for q in others)
        if net_id in asked and far > 0:
            width = max(min(across([shape(p) for p in ones]), across([shape(p) for p in others])), config.track_width)
            out.append((kind, far, HeldLeg(net_id, tuple(ones), tuple(others), why, width)))
    for n in at:
        net_id, coil = ids[n['net']], n['inductor']
        for face in (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1]):
            on = lambda ref, net: [p for p in pcb.footprints[ref].pads if p.net_id == net and p.pad_type != 'np_thru_hole' and pad_on_copper_side(p, face)]     # noqa: E731, B023
            has = {ref: on(ref, net_id) for ref in dict.fromkeys([coil, n['part'], *n['parts']])}
            have, rest = has.pop(coil), {ref: pads for ref, pads in has.items() if pads}
            while have and rest:
                _d, ref = min((shape(p).distance(shape(q)), ref) for ref, pads in rest.items() for p in pads for q in have)
                near = min(have, key=lambda q: min(shape(p).distance(shape(q)) for p in rest[ref]))
                leg(0, net_id, rest[ref], [q for q in have if q.component_ref == near.component_ref], f'{ref} to {near.component_ref}')
                have = have + rest.pop(ref)
            for net in sorted({p.net_id for p in pcb.footprints[coil].pads if p.net_id and pcb.nets[p.net_id].name not in grounds} - {ids[m['net']] for m in at}):
                fed = [p for p in output_pads(pcb, coil, net, face, shape) if p.component_ref != coil]
                if on(coil, net) and fed:
                    q = min(fed, key=lambda p: min(shape(p).distance(shape(c)) for c in on(coil, net)))
                    leg(1, net, on(coil, net), [q], f'{coil} to {q.component_ref}')
    return [t[2] for t in sorted(out, key=lambda t: (t[0], t[1], t[2].why))]


def hot_pads(pcb, least_mm=None):
    """Found: [pad] of the board that leads its part's heat out, those narrower than LEAST_MM (routing_defaults.THERMAL_PAD_MIN_MM) left out where the board file tells them:
    every pad of the number on record, or the exposed pad and the power tab of a chip, a transistor, a diode"""
    from circuit_record import Found, on_record
    from route_planes import is_thermal_pad
    said = on_record(pcb, 'hot_pad')
    if said is None:
        return Found([p for fp in pcb.footprints.values() for p in fp.pads if p.net_id and is_thermal_pad(p, pcb, least_mm)])
    return Found([p for r in said for p in pcb.footprints[r['part']].pads if str(p.pad_number) == str(r['pad']) and p.net_id], recorded=True, by=said.by, none=said.none)
