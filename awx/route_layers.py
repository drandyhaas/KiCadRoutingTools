"""route_layers.py -- the copper layers the whole route lays its lanes on: ROUTE_LAYERS, F.Cu,B.Cu by default -- F.Cu and
B.Cu first, then the inner layers it may use, in the order given (F.Cu,B.Cu,In2.Cu). A lane's run between two of its
changes is on one of them; every via is a through via. Index 0 is F.Cu and 1 B.Cu on every count, as the two-layer
code reads a layer. A routing layer that carries a plane is priced (plane_kinds): where an inner layer carries none
(inner_signal), a run on a ground plane's layer by the run (gnd_run_vias), on a power plane's by its length
(pwr_vias_per_mm); where every inner layer is a plane's, a run on any of them a via (no inner layer to take instead).

Read when asked, never at import: a stage run in another stage's process reads its own setting (awx_settings)."""
import collections

import awx_settings

DEFAULT = ('F.Cu', 'B.Cu')
GND_RUN = 10.0              # a run on a ground plane's layer, in vias (gnd_run_vias)
PWR_RUN = 10.0              # a run on a power plane's layer, in vias (pwr_run_vias)
PWR_X = 2.0                 # a run's length on a power plane's layer, priced this many times a signal layer's


def layers():
    """the routing layers, F.Cu and B.Cu first"""
    v = awx_settings.get('ROUTE_LAYERS') or ''
    got = tuple(x.strip() for x in v.split(',') if x.strip()) or DEFAULT
    if got[:2] != DEFAULT or len(set(got)) != len(got):
        raise SystemExit(f'ROUTE_LAYERS={v!r}: F.Cu,B.Cu first, then the inner layers the whole route may use, each once')
    return got


def stacked(copper):
    """the routing layers in the board's stack order, `copper` its copper layers top to bottom: F.Cu, the inner ones,
    B.Cu -- the order the fanout engine reads, its via from its first layer to its last a through via"""
    rl = layers()
    return [L for L in (copper or DEFAULT) if L in rl]


def escape_layers(copper=None):
    """the layers a bus's ESCAPES are planned and laid on: F.Cu and B.Cu (stack order) -- a surface escape on F.Cu, a
    via's run on B.Cu. A via stands through every layer, so a run on an inner routing layer is the same via; with more
    routing layers than two the lane's layer at a via end is the solve's (whole_solve's via ends), and the relayer
    moves the run onto it. Offered on every routing layer, the four-layer zynq LVDS bus's escape plans grew past 1.5 GB
    (U1's comb 23,639 moves, against 14,577); on two layers these are the routing layers themselves"""
    return [L for L in stacked(copper) if L in DEFAULT]


def index(name):
    """a routing layer's index (F.Cu 0, B.Cu 1, the inner ones after)"""
    return layers().index(name)


def plane_kinds(pcb, names=None):
    """{layer: 'gnd' | 'pwr' | '-'} for the layers `names` (the routing layers by default): an INNER layer is a PLANE's
    when its pours together cover a quarter of what the most-poured inner layer's do -- a GROUND plane's when the ground
    family's pours (net_queries) cover the most of it, else a POWER plane's, one supply's or the several the planes step
    split it among -- and every other layer, F.Cu and B.Cu always, a SIGNAL layer. Every step of the bus prices a run on
    a plane's layer by its kind (gnd_run_vias, pwr_vias_per_mm): the solve and the group's ends"""
    from net_queries import is_ground_net_name
    names = list(layers() if names is None else names)

    def _area(p_):
        return abs(sum(p_[i][0] * p_[(i + 1) % len(p_)][1] - p_[(i + 1) % len(p_)][0] * p_[i][1]
                       for i in range(len(p_)))) / 2
    tot, gnd = {}, {}
    for z_ in getattr(pcb, 'zones', None) or []:
        if z_.layer in DEFAULT or not z_.net_name or len(z_.polygon or ()) < 3:
            continue
        a_ = _area(z_.polygon)
        tot[z_.layer] = tot.get(z_.layer, 0.0) + a_
        if is_ground_net_name(z_.net_name):
            gnd[z_.layer] = gnd.get(z_.layer, 0.0) + a_
    big = max(tot.values(), default=0.0)
    out = {}
    for L_ in names:
        if L_ in DEFAULT or big <= 0 or tot.get(L_, 0.0) < 0.25 * big:
            out[L_] = '-'
        else:
            out[L_] = 'gnd' if 2 * gnd.get(L_, 0.0) >= tot[L_] else 'pwr'
    return out


def poured_nets(pcb):
    """{net id} of the nets a via joins to their pour: one of its pours lies on a plane's layer. A pour on the signal layers alone is a fill round the
    routing there: the lanes run through it, and what is left of it beside a via is joined to nothing"""
    kinds = plane_kinds(pcb, pcb.board_info.copper_layers)
    return {z.net_id for z in getattr(pcb, 'zones', None) or [] if kinds.get(z.layer, '-') != '-'}


def inner_signal(kinds):
    """`kinds` (plane_kinds) has an INNER routing layer that carries no plane: a lane kept off a plane has an inner
    layer to run on. Where it has none -- every inner layer a plane's -- the planes are the board's only inner routing,
    and a run on one is priced a via, flat (gnd_run_vias, run_price): priced as planes there, a DDR bus's ends left one
    lane's crossings no room in every round's solve, relaxed or not, and a board's two ground planes left its solve no
    plan it could prove"""
    return any(k_ == '-' for L_, k_ in kinds.items() if L_ not in DEFAULT)


def gnd_run_vias(inner=True):
    """GND_RUN: a lane's run on a GROUND plane's layer, in vias over the same run on a signal layer (10),
    whatever its length: the run cuts the reference plane under its neighbours, so it is taken only where it saves
    that many vias. With no inner signal layer (`inner` False: inner_signal), a via"""
    return GND_RUN if inner else 1.0


def pwr_run_vias(inner=True):
    """PWR_RUN: a lane's run on a POWER plane's layer, in vias over the same run on a signal layer (10,
    a ground plane's), whatever its length -- with its length's price beside it (pwr_vias_per_mm): a supply's pour is
    cut round the run and its pieces must be joined again, so the layer is a FALLBACK, taken only where it saves that
    many vias. At its length's price alone a bus laid half its exits on a supply's layer, 738 mm of it, where a hand
    had 13 mm. With no inner signal layer (`inner` False: inner_signal), a via"""
    return PWR_RUN if inner else 1.0


def pwr_vias_per_mm():
    """PWR_X: a POWER plane's layer prices a run's length this many times a signal layer's (2) -- the
    excess, in vias per mm at the one exchange rate (rules.VIA_MM): a supply's pour is cut round the run, and its
    pieces must be joined again. The solve prices each run by its length; the ends, which lay
    no run between the parts, a run flat at VIA_MM's length (run_price)"""
    import rules
    return max(0.0, PWR_X - 1.0) / rules.VIA_MM


def zone_regions(pcb):
    """{layer: [(net id, priority, outline)]}: the board's pours, by layer -- and each KEEP-OUT rule area that forbids
    a pour on the layer, as a pour of no net (-1) that fills before every other: no plane is there. A plane ball's drop
    planned inside one on a board's only layer of its net's pour -- inside the pour's outline, under the array -- was
    joined to no pour once the board was filled"""
    out = collections.defaultdict(list)
    for z in pcb.zones or ():
        if z.net_id and len(z.polygon) >= 3:
            out[z.layer].append((z.net_id, z.priority or 0, z.polygon))
    for k in (getattr(pcb.board_info, 'keepouts', None) or ()):
        poly = [tuple(q[:2]) for q in (k.get('polygon') or ())]
        if k.get('copper_pour_allowed', True) or len(poly) < 3:
            continue
        Ls = set(k.get('layers') or ())
        for L in list(out):
            if L in Ls or '*.Cu' in Ls or ('F&B.Cu' in Ls and L in ('F.Cu', 'B.Cu')):
                out[L].append((-1, float('inf'), poly))
    return out


def on_own_plane(regions, nid, q):
    """a through via at q lands in its net's plane: inside the outline of a pour of its net on some layer, and inside
    no pour of another net there that fills before it (a higher priority) -- on a layer split among several supplies
    (the zynq's In2: VCC_1V0's core island under U1 among VCC_1V8's balls) the region is its net's only where no other
    net's island takes it. A ball is never dropped to a plane that is not there"""
    from obstacle_map import point_in_polygon
    for L, zs in regions.items():
        for n, pr, poly in zs:
            if n == nid and point_in_polygon(q[0], q[1], poly) and not any(
                    n2 != nid and pr2 > pr and point_in_polygon(q[0], q[1], p2) for n2, pr2, p2 in zs):
                return True
    return False
