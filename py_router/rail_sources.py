"""WHERE A RAIL COMES FROM: the pads its current enters a supply net by, read off the board.

A pour in pieces serves its loads by what joins them to the piece the current enters, so whoever judges a pour asks for
that pad (rail_layers). Read in this order, each rail once:

  * a COIL behind a switching node: the inductor's pad on the rail, the net beyond it no supply (no capacitor to ground)
    and driven by a chip. A step-up converter has its inductor on the INPUT: there the chip takes the rail by an input
    pin, or a diode leads from the node to another supply, and the source is the output's, the diode's pad or the chip's;
  * a REGULATOR's output pin: a pin of a part of more than two pads typed as a power output, or named an output, on the
    rail -- a linear regulator, a module with its coil inside, a load switch. Where the file gives a part no pin
    functions, a part of a few pads between a rail whose source is known, a ground and one rail with none feeds the last;
  * a part IN SERIES with a rail whose source is known -- a bead, a fuse, a diode, a small resistor, a transistor: its pad
    on the rail. An inductor, a bead or a fuse behind a connector's pin is the entry itself;
  * a CONNECTOR: a supply that enters the board from outside. Of rails joined by parts in series the one with the fewest
    pads is the entry, and the others are behind it.

A rail none of these names has no source here, and whoever asks is told so. A pin's function and type are the file's:
a board whose chips carry neither shows its coils, its series parts and its connectors alone."""
import re

#: A regulator with no pin functions in the file is a part of this many pads or fewer.
SMALL_PART = 8
#: A resistor of this value or less (ohm) between two supplies is a link or a shunt the rail's current passes.
SERIES_OHM = 1.0

_OUT_FN = re.compile(r'^(?:V?OUT[A-D]?|VO|OUTPUT|V?LDO|SW_?OUT)[\d_]*(?:[/_ ].*)?$|^V\w*OUT[\d_]*$|^(?:LDO|BUCK|DCDC|REG)\w*OUT\w*$')
_IN_FN = re.compile(r'^(?:P|A|D|S)?V?(?:IN|INPUT|CC|SYS|BAT|DD)[\d_]*(?:[/_ ].*)?$')
_SERIES = re.compile(r'^(?:F?L|FB|F|D|Q|R[A-Z]?)\d')
_CONNECTOR = re.compile(r'^(?:J|P|CN|CON|TB|BT|BAT|USB|X)\d')


def _ohm(value):
    """a resistor's value in ohm, None where the text says none"""
    m = re.match(r'^\s*(\d*)([.RrΩ]|m|k|K|M)?(\d*)', value or '')
    if not m or not (m.group(1) or m.group(3)):
        return None
    unit = m.group(2) or ''
    n = float(f"{m.group(1) or 0}.{m.group(3) or 0}")
    return n * {'m': 1e-3, 'k': 1e3, 'K': 1e3, 'M': 1e6}.get(unit, 1.0)


class Source:
    """a rail's source: KIND ('coil', 'regulator', 'series', 'connector'), its PADS on the rail, its PARTS"""

    def __init__(self, kind, pads):
        self.kind, self.pads = kind, list(pads)
        self.parts = sorted({p.component_ref for p in self.pads})

    def __repr__(self):
        return f"{self.kind} {', '.join(self.parts)}"


def rail_sources(pcb, names):
    """{name: Source} for the rails NAMES of PCB; a rail with no source to be read is left out"""
    from kicad_parser import non_aperture_pads
    from poured_supplies import Supplies
    signs = Supplies(pcb)
    grounds = signs.grounds
    supply = lambda n: bool(n) and n not in grounds and (signs.is_supply(n) or n in names)
    parts = {ref: [p for p in non_aperture_pads(fp) if p.pad_type != 'np_thru_hole' and p.net_name]
             for ref, fp in pcb.footprints.items()}
    on = {}
    for ref, pads in parts.items():
        for p in pads:
            on.setdefault(p.net_name, {}).setdefault(ref, []).append(p)
    fn = lambda p: re.sub(r'[{}]', '', (p.pinfunction or '').upper()).strip()
    chip = lambda ref: ref in signs.chips and not _SERIES.match(ref) and not _CONNECTOR.match(ref)
    output = lambda p: 'power_out' in (p.pintype or '').split('+') or bool(_OUT_FN.match(fn(p)))
    found = {}

    def add(name, kind, pads):
        if supply(name) and pads:
            if name in found and found[name].kind == kind:
                pads = found[name].pads + [p for p in pads if p not in found[name].pads]
            elif name in found:
                return
            found[name] = Source(kind, pads)

    # the coils behind a switching node
    for ref, pads in sorted(parts.items()):
        nets = list(dict.fromkeys(p.net_name for p in pads))
        if not re.match(r'^L\d', ref) or len(nets) != 2 or len(pads) > 4:
            continue
        for a, node in (nets, nets[::-1]):
            if not supply(a) or signs.is_supply(node) or node in grounds:
                continue
            drivers = [r for r in on[node] if chip(r)]
            if not drivers:
                continue
            up = [q for r in on[node] if re.match(r'^D\d', r) for q in parts[r]
                  if q.net_name not in (node, a) and supply(q.net_name)]
            outs = [q for r in drivers for q in parts[r] if output(q) and q.net_name not in (node, a) and supply(q.net_name)]
            into = [q for r in drivers for q in parts[r] if q.net_name == a and _IN_FN.match(fn(q)) and not output(q)]
            if up or (into and outs):
                for q in up or outs:
                    add(q.net_name, 'coil', [q])
            else:
                add(a, 'coil', [p for p in pads if p.net_name == a])
    # the regulators' output pins: those named so before those only typed so
    pins = [p for ref, pads in sorted(parts.items()) if chip(ref) for p in pads if output(p)]
    for some in ([p for p in pins if _OUT_FN.match(fn(p))], pins):
        for name in list(dict.fromkeys(p.net_name for p in some)):
            if name not in found:
                add(name, 'regulator', [p for p in some if p.net_name == name])
    # the parts in series, and what they join
    links = []
    for ref, pads in sorted(parts.items()):
        nets = list(dict.fromkeys(p.net_name for p in pads))
        if not _SERIES.match(ref) or len(pads) > 8:
            continue
        rails = [n for n in nets if supply(n)]
        if re.match(r'^(?:F?L|FB|F)\d', ref) and len(nets) == 2 and len(rails) == 1:
            far = next(n for n in nets if n != rails[0])
            if far not in grounds and any(_CONNECTOR.match(r) for r in on[far]):
                add(rails[0], 'series', [p for p in pads if p.net_name == rails[0]])
            continue
        if ref[0] == 'R':
            ohm = _ohm(pcb.footprints[ref].value)
            if ohm is None or ohm > SERIES_OHM or len(nets) != 2:
                continue
        if len(rails) == 2 and not any(n in grounds for n in nets):
            links.append((ref, rails[0], rails[1]))

    def behind():
        """every rail a part in series joins to a rail whose source is known"""
        while True:
            new = {}
            for ref, a, b in links:
                for x, y in ((a, b), (b, a)):
                    if x in found and y not in found:
                        new.setdefault(y, []).extend(on[y][ref])
            if not new:
                return
            for n, pads in new.items():
                add(n, 'series', pads)
    behind()
    # the small regulators of a file with no pin functions, by what is left over
    while True:
        new = {}
        for ref, pads in sorted(parts.items()):
            nets = {p.net_name for p in pads}
            rails = [n for n in nets if supply(n)]
            if chip(ref) and len(pads) <= SMALL_PART and not any(p.pinfunction for p in pads) and nets & grounds \
                    and len(rails) == 2 and sum(n in found for n in rails) == 1:
                left = next(n for n in rails if n not in found)
                new.setdefault(left, []).append([p for p in pads if p.net_name == left])
        new = {n: its[0] for n, its in new.items() if len(its) == 1}
        if not new:
            break
        for n, pads in new.items():
            add(n, 'regulator', pads)
        behind()
    # the connectors, the rail with the fewest pads first, and what lies behind each
    for name in sorted((n for n in on if supply(n) and n not in found),
                       key=lambda n: (sum(len(v) for v in on[n].values()), n)):
        if name not in found:
            pads = [p for ref in on[name] if _CONNECTOR.match(ref) for p in on[name][ref]]
            if pads:
                add(name, 'connector', pads)
                behind()
    return {n: found[n] for n in names if n in found}
