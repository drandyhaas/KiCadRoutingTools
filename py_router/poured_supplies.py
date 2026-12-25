"""WHICH SUPPLIES THE PLANES STEP POURS (autoroute.analyze), read off the board as designers do it.

What separates the nets designers pour from those they lay as tracks is how many pads the net has and how many copper
layers the board has; the pads' density, the net's extent and the width of its tracks do not. So a net is poured when

  * it is a SUPPLY, as every step reads one (list_nets.net_roles), and a capacitor stands between it and a ground: a
    supply without one is hardly ever poured. No REFERENCE is one: it carries no current and is laid as tracks whatever
    its pads. A file whose chips carry no pin functions leaves the divider alone to tell a reference, and the plan says so;
  * it has as many pads as the board's stack asks (POUR_PADS): the more layers, the fewer pads make a pour worth its
    place;
  * its pads form more than FLAT_GROUPS groups that straight tracks on the pads' own layer join. Designers pour a
    supply of one or two such groups on that outer layer, where the planes step lays no supply's pour: it is left to
    the route step's tracks, which join a group with no via."""
import routing_defaults
from list_nets import NetSigns, copper_pads, net_roles, power_net_order

#: A supply is poured from this many pads, by the copper layers of the board (a stack between two entries takes the
#: shallower one's, a deeper one the last): the counts from which designers pour more of their supplies than not.
POUR_PADS = {4: 17, 6: 10, 8: 6}

#: A supply whose pads form this many flat groups or fewer is one designers pour on the pads' own outer layer.
FLAT_GROUPS = 2


def pour_bar(n_layers):
    """how many pads a supply is poured from on a board of N_LAYERS copper layers; None on a board with no inner one"""
    bars = [bar for n, bar in sorted(POUR_PADS.items()) if n <= n_layers]
    return bars[-1] if bars else None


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
            pads = [p for fp in pcb.footprints.values() for p in copper_pads(fp.pads) if _on(p, layer)]
            shapes = [_shape_geom(*_pad_copper_shape(p)) for p in pads]
            self.at[layer] = (pads, shapes, STRtree(shapes))

    def _clear(self, a, b, layer):
        from shapely.geometry import LineString
        pads, shapes, tree = self.at[layer]
        band = LineString([(a.global_x, a.global_y), (b.global_x, b.global_y)]).buffer(self.band)
        return not any(pads[i].net_id != a.net_id and shapes[i].intersects(band) for i in tree.query(band))

    def count(self, net):
        import math
        pads = copper_pads(net.pads)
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
    bar = pour_bar(n_layers)
    said = dict(bar=bar, references={}, flat={}, unread=[])
    if bar is None:
        return [], said
    signs = NetSigns(pcb)
    roles = net_roles(pcb, signs)
    flat = None
    out = []
    for net in pcb.nets.values():
        name = net.name
        n = len(copper_pads(net.pads))
        if name in skip or n < bar or name not in signs.caps:
            continue
        role, why = roles.get(name, (None, None))
        if role == 'reference':
            said['references'][name] = why
        if role != 'supply':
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
    """what the step says of the rule: the supplies it asks a place for, and those at the bar it leaves to tracks, with why"""
    out = []
    if said.get('bar') is None:
        return out
    if supplies:
        out.append(f"supplies designers pour from {said['bar']} pads on, which have no pour: {', '.join(supplies)}")
    if said['references']:
        out.append('references, left to tracks: ' + ', '.join(f'{n} ({why})' for n, why in said['references'].items()))
    if said['flat']:
        out.append('supplies whose pads tracks on their own layer join in one or two groups, left to tracks: '
                   + ', '.join(f'{n} ({k})' for n, k in said['flat'].items()))
    if said['unread']:
        out.append(f"no pin function in the file on the chips of {', '.join(said['unread'])}: whether one is a reference "
                   f"was read off its resistors alone")
    return out
