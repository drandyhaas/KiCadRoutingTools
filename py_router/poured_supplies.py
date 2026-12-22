"""WHICH SUPPLIES THE PLANES STEP POURS (autoroute.analyze), read off the board as designers do it.

What separates the nets designers pour from those they lay as tracks is how many pads the net has and how many copper
layers the board has; the pads' density, the net's extent and the width of its tracks do not. So a net is poured when

  * it is a SUPPLY: a capacitor stands between it and a ground, and it is no ground itself;
  * it is no REFERENCE. A reference carries no current and is laid as tracks whatever its pads: a net fed by a DIVIDER
    (a resistor to a ground and one to a supply, no inductor or ferrite bead on it), or one at least half of whose
    chip pins are reference pins by their pin FUNCTION. The net's own name is never asked. A file whose chips carry no
    pin functions leaves the divider alone to tell, and the plan says so;
  * it has as many pads as the board's stack asks (POUR_PADS): the more layers, the fewer pads make a pour worth its
    place;
  * its pads form more than FLAT_GROUPS groups that straight tracks on the pads' own layer join. Designers pour a
    supply of one or two such groups on that outer layer, where the planes step lays no supply's pour: it is left to
    the route step's tracks, which join a group with no via."""
import re

import routing_defaults

#: A supply is poured from this many pads, by the copper layers of the board (a stack between two entries takes the
#: shallower one's, a deeper one the last): the counts from which designers pour more of their supplies than not.
POUR_PADS = {4: 17, 6: 10, 8: 6}

#: A supply whose pads form this many flat groups or fewer is one designers pour on the pads' own outer layer.
FLAT_GROUPS = 2

#: A reference pin's function: VREF, VREFDQ, REFOUT, DRAM_VREF, AREF.
_REF_FN = re.compile(r'(?:^|[^A-Z])[AV]*REF')


def pour_bar(n_layers):
    """how many pads a supply is poured from on a board of N_LAYERS copper layers; None on a board with no inner one"""
    bars = [bar for n, bar in sorted(POUR_PADS.items()) if n <= n_layers]
    return bars[-1] if bars else None


def _copper(pads):
    return [p for p in pads if p.pad_type != 'np_thru_hole']


class Supplies:
    """PCB's two-pad parts as the supply signs read them: the capacitors to a ground, the resistors' far nets and the
    inductors and ferrite beads on each net"""

    def __init__(self, pcb):
        from kicad_parser import non_aperture_pads
        from list_nets import power_name_kind
        self.pcb = pcb
        self.grounds = {n.name for n in pcb.nets.values() if n.name and power_name_kind(n.name) == 'gnd'}
        self.caps, self.resistors, self.coils, self.chips = {}, {}, set(), set()
        for ref, fp in pcb.footprints.items():
            pads = _copper(non_aperture_pads(fp))
            if len(pads) > 2:
                self.chips.add(ref)
            if re.match(r'(L|FB)\d', ref):
                self.coils |= {p.net_name for p in pads if p.net_name}
            nets = {p.net_name for p in pads if p.net_name}
            if len(pads) != 2 or len(nets) != 2:
                continue
            for a, b in (sorted(nets), sorted(nets, reverse=True)):
                if re.match(r'C\d', ref) and b in self.grounds and a not in self.grounds:
                    self.caps[a] = self.caps.get(a, 0) + 1
                elif re.match(r'R\d', ref):
                    self.resistors.setdefault(a, set()).add(b)

    def is_supply(self, name):
        return bool(self.caps.get(name))

    def reference(self, net):
        """why NET is a reference, or None"""
        far = self.resistors.get(net.name, ())
        if net.name not in self.coils and any(n in self.grounds for n in far) and any(self.is_supply(n) for n in far):
            return 'fed by a divider'
        fns = self.pin_functions(net)
        if fns and 2 * sum(bool(_REF_FN.search(f)) for f in fns) >= len(fns):
            return 'its chip pins are reference pins'
        return None

    def pin_functions(self, net):
        """the pin functions of NET's pads on parts of more than two pads, upper case, '' where the file has none; []
        where it has none at all"""
        fns = [(p.pinfunction or '').upper() for p in net.pads if p.component_ref in self.chips]
        return fns if any(fns) else []


def _on(pad, layer):
    return bool(pad.drill) or layer in pad.layers or '*.Cu' in pad.layers


class FlatGroups:
    """groups of a net's pads that straight tracks on the pads' own outer layer join: no pad of another net within a
    track's half width and the clearance of the line, and the line no longer than a track is worth against a via"""

    def __init__(self, pcb, track, clearance):
        from shapely.strtree import STRtree
        from route_planes import _pad_copper_shape, _shape_geom
        self.layers = [l for l in (pcb.board_info.copper_layers or ())]
        self.outer = [self.layers[0], self.layers[-1]] if self.layers else []
        self.band = track / 2.0 + clearance - 1e-3
        self.reach = routing_defaults.VIA_COST * routing_defaults.GRID_STEP
        self.at = {}
        for layer in self.outer:
            pads = [p for fp in pcb.footprints.values() for p in _copper(fp.pads) if _on(p, layer)]
            shapes = [_shape_geom(*_pad_copper_shape(p)) for p in pads]
            self.at[layer] = (pads, shapes, STRtree(shapes))

    def _clear(self, a, b, layer):
        from shapely.geometry import LineString
        pads, shapes, tree = self.at[layer]
        band = LineString([(a.global_x, a.global_y), (b.global_x, b.global_y)]).buffer(self.band)
        return not any(pads[i].net_id != a.net_id and shapes[i].intersects(band) for i in tree.query(band))

    def count(self, net):
        import math
        pads = _copper(net.pads)
        parent = list(range(len(pads)))

        def root(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        near = sorted((math.hypot(p.global_x - q.global_x, p.global_y - q.global_y), i, j)
                      for i, p in enumerate(pads) for j, q in enumerate(pads[:i]))
        for d, i, j in near:
            if d >= self.reach:
                break
            if root(i) != root(j) and any(_on(pads[i], l) and _on(pads[j], l)
                                          and (d < 1e-6 or self._clear(pads[i], pads[j], l)) for l in self.outer):
                parent[root(i)] = root(j)
        return len({root(i) for i in range(len(pads))})


def poured_supplies(pcb, n_layers, track, clearance, skip=()):
    """(the supplies the planes step pours, the largest first, what the plan says of the rest): SKIP names the nets
    poured already. The second is {'bar': pads, 'references': {net: why}, 'flat': {net: groups}, 'unread': [nets
    poured whose chips carry no pin function in the file: only the divider was asked]} -- of the nets at the bar"""
    from list_nets import power_net_order
    bar = pour_bar(n_layers)
    said = dict(bar=bar, references={}, flat={}, unread=[])
    if bar is None:
        return [], said
    signs = Supplies(pcb)
    flat = None
    out = []
    for net in pcb.nets.values():
        name = net.name
        n = len(_copper(net.pads))
        if not name or name in skip or name in signs.grounds or n < bar or not signs.is_supply(name):
            continue
        why = signs.reference(net)
        if why:
            said['references'][name] = why
            continue
        flat = flat or FlatGroups(pcb, track, clearance)
        k = flat.count(net)
        if k <= FLAT_GROUPS:
            said['flat'][name] = k
            continue
        if not signs.pin_functions(net):
            said['unread'].append(name)
        out.append((name, n))
    return [n for n, _ in sorted(out, key=power_net_order)], said


def supplies_lines(supplies, said):
    """what the plan says of the rule: the supplies poured, and those at the bar it leaves to tracks, with why"""
    out = []
    if said.get('bar') is None:
        return out
    if supplies:
        out.append(f"supplies of {said['bar']} pads or more poured beside the plan's own rails: {', '.join(supplies)}")
    if said['references']:
        out.append('references, left to tracks: ' + ', '.join(f'{n} ({why})' for n, why in said['references'].items()))
    if said['flat']:
        out.append('supplies whose pads tracks on their own layer join in one or two groups, left to tracks: '
                   + ', '.join(f'{n} ({k})' for n, k in said['flat'].items()))
    if said['unread']:
        out.append(f"no pin function in the file on the chips of {', '.join(said['unread'])}: whether one is a reference "
                   f"was read off its resistors alone")
    return out
