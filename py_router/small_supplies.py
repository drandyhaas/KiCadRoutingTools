"""THE SMALL SUPPLIES, by what stands on them (list_nets.net_roles, which every step asks what a net is).

A supply is told by its name, by the power pins of two parts, or, from six pads on, by its capacitors and what stands
beside them. The small ones without a name -- a battery behind its fuse, a supply behind a bead or a switch, a
regulator's own core supply -- none of these tells, and they were laid as signals are. Of the nets left, one is a supply
when a supply's current runs through it: when something brings it and something takes it.

  * WHAT BRINGS IT: a part between it and another net that passes such a current (a coil, a bead, a fuse, a diode, a
    jumper, a switch, a transistor's channel, a resistor of LINK_OHMS and less), a chip's output, a connector. Where none
    of them is to be seen a capacitor to ground on the net answers for it, unless a larger RESISTOR stands between the net
    and a ground, or a net a capacitor holds. Such a resistor loses more than any track does, so that a wide one gains
    nothing, and what is behind it is a signal or takes next to nothing; so is one whose value cannot be read. (Of 26 nets
    of a chip's supply pin behind 2 to 2200 ohms designers had laid 2 wide, of 705 where something else leads there 416.)
  * WHAT TAKES IT: a chip's supply pin on a net of three pads and more, by the pin's type, or, on a chip of which no pin is
    typed so, by its function, or by the net's name where a capacitor holds it. No pin with the function of a ground, a gate,
    an enable, a reference or another signal takes it, whatever its type. Without such a pin, on a net of four pads and more
    that two capacitors to ground hold: a second part to pass it on to, a pin named as a supply's, or, where the pins say
    nothing, the net's name.
  * It is no REFERENCE, one that half of the pins and more take as such, and not the node between a converter and its coil
    (placement.emc_roles.power_switch_nodes): that one has to be short before it is wide."""
import re

#: A resistor of this many ohms and less passes a supply's current; one of more than the second leads out of a net (a
#: pull-up, a sense line's divider), unless a supply is at its other end.
LINK_OHMS, PULL_OHMS = 1.0, 10000.0

#: What names a ground or a signal, beside the placer's own words for one.
_NO_SUPPLY = re.compile(r'GND|SHDN|GATE|EN\d?$|PWR_?(?:ON|OK|G|B|SW|LED)')
_VOLTS = re.compile(r'\d+V')
_JUMPER, _ANTENNA = re.compile(r'(?:JP|SJ|NT)\d'), re.compile(r'(?:ANT|AE)\d')


def ohms(value):
    """The resistance a part's value names, in ohms (`4k7`, `0R1`, `R010`, `R_200k_0402`, `680 Ohm`), or None"""
    v = re.sub(r'(?<=\d)\s+(?=[kKmMR]?R)', '', re.sub(r'Ω|Ω|[oO]h?ms?\b', 'R', str(value or '').replace(',', '.')))
    plain = None
    for t in re.split(r'[^A-Za-z0-9.]+', v):
        m = re.fullmatch(r'(\d+(?:\.\d+)?)([kKMmRr])(\d*)R?', t) or re.fullmatch(r'()(R)(\d+)', t)
        if m:
            x = float((m[1] or '0') + ('.' + m[3] if m[3] and '.' not in m[1] else ''))
            return x * {'k': 1e3, 'K': 1e3, 'M': 1e6, 'm': 1e-3}.get(m[2], 1.0)
        # (a bare number, but no size of a land)
        if plain is None and re.fullmatch(r'\d+(?:\.\d+)?', t) and not re.fullmatch(r'0\d{3}|1206|1210|2010|2512', t):
            plain = float(t)
    return plain


def small_supplies(pcb, signs, roles):
    """{net name: why} of the supplies of PCB that ROLES, {net name: (role, why)}, leaves out. SIGNS: its list_nets.NetSigns"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from list_nets import copper_pads, names_a_signal
    from net_queries import is_power_net_name, is_supply_pinfunction, is_supply_pintype
    from placement.emc_roles import power_switch_nodes
    from placement.grouping import CONNECTOR_ROLES, _NOT_RAIL, _RAIL_WORDS, owns_decaps, reads_as_rail
    from placement.groups import chip_refs, is_decoupling_cap, regulator_owners
    from placement.roles import _TRANSISTOR_PINS, infer_role, pin_function_name
    from power_paths import _is_supply_pad

    def fn(p):
        return re.sub(r'[~{}]', '', pin_function_name(p))

    def signal(name):
        return any(words.search(x) for words in (_NO_SUPPLY, _NOT_RAIL) for x in (name, name.replace('_', '')))

    def says(p):
        """what the file says of a pin: True a supply's, by its type or its function, False a signal's, None neither"""
        if signal(fn(p)):
            return False
        # (behind a dot the placer's words for a rail miss the one of them every name with a V in front has: V1, VCTRL)
        bare = fn(p).replace('_', '')
        return _is_supply_pad(bare, p.pintype) or bool(_RAIL_WORDS.search('.' + bare)) or None

    def named(n):
        """what the net's own name says, as `says`; None for one KiCad gave it"""
        name = n.name.split('/')[-1].upper()
        if name.startswith('NET-('):
            return None
        return not signal(name) and (name[0] in '+-' or reads_as_rail(name) or None)

    def gives(p):
        return 'power_out' in (p.pintype or '').split('+') or bool(says(p)) and 'OUT' in fn(p)
    out, taken, leave = {}, {}, {*roles, *(n['net'] for n in power_switch_nodes(pcb))}
    ground = {i for i, n in pcb.nets.items() if n.name in signs.grounds}
    role = {ref: infer_role(fp, ref, None)['role'] for ref, fp in pcb.footprints.items()}
    # (the pins placement.floorplan.supply_pins names, one sign for all of a chip: that module alone would add 5 MB to a process
    # that then waits for its steps)
    regulators, on_caps = regulator_owners(pcb), {p.net_id for ref, fp in pcb.footprints.items() if is_decoupling_cap(fp, ref) for p in fp.pads}
    for ref in sorted(chip_refs(pcb)):
        pins = [p for p in copper_pads(pcb.footprints[ref].pads) if p.net_id > 0 and p.net_name not in signs.grounds] if owns_decaps(pcb, ref) else []
        by_name = [p for p in pins if is_power_net_name(p.net_name) and p.net_id in on_caps]
        pins = pins if ref in regulators else [p for p in pins if is_supply_pintype(p.pintype)] or [
            p for p in pins if is_supply_pinfunction(p.pinfunction)] or by_name
        for p in pins:
            if says(p) or says(p) is None and (named(pcb.nets[p.net_id]) if pins is by_name else not (fn(p) or p.pintype)):
                taken.setdefault(p.net_id, ref)
    for i, n in pcb.nets.items():
        pads = copper_pads(pcb.pads_by_net.get(i, ()))
        if not i or not n.name or n.name in leave or len(pads) < 3 or not n.name.startswith('Net-(') and names_a_signal(n.name):
            continue
        caps, brings, behind, passes, ends, pins = 0, [], False, False, 0, []
        for ref in sorted({p.component_ref for p in pads} & pcb.footprints.keys()):      # (a pad put on the board by itself has no part)
            fp, here = pcb.footprints[ref], [p for p in pads if p.component_ref == ref]
            far = {p.net_id for p in copper_pads(fp.pads) if p.net_id > 0} - {i}
            if is_decoupling_cap(fp, ref):
                caps += bool(far & ground)
                continue
            r = ohms(fp.value) if role[ref] == 'resistor' else 0.0
            if r is None or r > LINK_OHMS:
                behind |= bool(far & ground) or any(
                    pcb.nets[k].name in signs.caps and (r is None or r <= PULL_OHMS or k in taken or named(pcb.nets[k]) or roles.get(pcb.nets[k].name)) for k in far)
                continue
            fns = {pin_function_name(p).rstrip('0123456789') for p in fp.pads} - {''}
            jumper = _JUMPER.match(ref) or 'jumper' in f'{fp.value} {fp.footprint_name}'.lower()
            if _ANTENNA.match(ref) or role[ref] in ('led', 'crystal'):
                continue
            if not jumper and (role[ref] in CONNECTOR_ROLES or role[ref] == 'unknown' and len(far) == 1 and far <= ground):
                brings, ends, pins = brings + [ref], ends + 1, pins + here   # (a battery, a jack: between the net and ground)
            elif role[ref] in ('transistor', 'npn/pnp transistor') or fns and fns <= _TRANSISTOR_PINS:
                if any((pin_function_name(p) or p.pad_number)[:1] not in 'BG1' for p in here):
                    brings, ends, passes = brings + [ref], ends + 1, True
            elif len(far) == 1 or role[ref] in ('resistor', 'diode', 'switch') or jumper:
                if far - ground:                                       # (a diode may as well be a clamp: it passes nothing on)
                    brings, ends = brings + [ref], ends + 1
                    passes |= role[ref] != 'diode' and (len(far) == 1 or role[ref] == 'resistor')
            elif far:
                brings, ends, pins = brings + [ref] * any(map(gives, here)), ends + 1, pins + here
        said, takers = [says(p) for p in pins], [p for p in pins if not gives(p)]
        if set(said) <= {None}:
            said.append(named(n))
        reference = takers and 2 * sum('REF' in fn(p) for p in takers) >= len(takers) and not any(_VOLTS.search(fn(p)) for p in pins)
        if (brings or caps and not behind) and not reference and (i in taken or len(pads) >= 4 and caps >= 2 and (
                True in said or passes and ends > 1 and False not in said)):
            out[n.name] = (f"through {', '.join(brings)}" if brings else 'held by a capacitor') + (
                f' to a supply pin of {taken[i]}' if i in taken else f', {caps} capacitors to ground')
    return out
