"""pours.py -- THE POURS OF A BOARD, NAMED ONCE, and what a step's copper did to them.

`pours_of` names every pour: each net's, on every copper layer, a layer's background no less than the islands in it;
`kind_of` says which it is. Whoever asks a question of the pours -- the ends' search, the supply islands
(route_bus.supply_islands), the count below -- reads this one list. The list the step had left each layer's background
out: it was written for a rule that kept other nets' runs out of a pour's OUTLINE, where a background's is the whole
layer, and was then read by questions about its fill.

`cut_pours` is the COST of a cut pour, said and no verdict's. Copper of other nets across a pour leaves its fill in
pieces. The later steps join them -- on thirteen boards read, every one -- by tracks: no net is open, and a piece of
plane with its loads hangs on one run of the finest track there is. The board's designers cut pours as well, and
join the pieces by the net's pours on other layers, through vias; what they leave on a track is a patch with a pad or
two, by 0.3 mm as a rule."""
import collections
import contextlib
import copy
import io
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.join(HERE, '..', 'py_router') not in sys.path:
    sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

LOADS = 3           # so many loads on a piece of pour and it is a piece of plane; fewer, a tap's
TOUCH = 0.002       # mm: two fills of one net on one layer nearer than this are one (KiCad joins them)


def pours_of(pcb):
    """{net id: [zone]}: every pour of a net on a copper layer -- a layer's background pour (its lowest priority) no less
    than the islands in it"""
    got = collections.defaultdict(list)
    for z in pcb.zones or ():
        if z.net_id and z.layer.endswith('.Cu') and len(z.polygon or ()) >= 3 and not getattr(z, 'teardrop', False):
            got[z.net_id].append(z)
    return dict(got)


def kind_of(pcb, zone):
    """what the pour `zone` is on its layer: 'background' (the lowest priority there, other nets poured in it), 'alone'
    (the lowest, no other net poured there) or 'island' (any higher)"""
    there = [z for zs in pours_of(pcb).values() for z in zs if z.layer == zone.layer]
    rank = lambda z: getattr(z, 'priority', 0) or 0         # noqa: E731
    if rank(zone) > min(rank(z) for z in there):
        return 'island'
    return 'background' if len({z.net_id for z in there}) > 1 else 'alone'


def _inside(p, ring):
    hit = False
    for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < x0 + (p[1] - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


def _area(ring):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))) / 2.0


def _clusters(pcb, nid, islands, least=None):
    """the net's pieces of copper (kicad_exact_fill.exact_clusters) over the fills `islands` [(layer, ring)], with its own
    tracks at least `least` wide (None: with none of them)"""
    import kicad_exact_fill as kf
    c = copy.copy(pcb)
    c.segments = [s for s in pcb.segments
                  if s.net_id != nid or (least is not None and s.width >= least - 1e-6)]
    with contextlib.redirect_stdout(io.StringIO()):
        return kf.exact_clusters(c, nid, islands)


def _points(cluster):
    return {(round(t[0], 3), round(t[1], 3)) for t in cluster.get('copper_points') or ()}


def _touching(islands):
    """root(i): the islands [(layer, ring)] whose fills touch on one layer, as one (a designer lays two pours of a net edge
    to edge)"""
    from shapely.geometry import LineString
    from shapely.strtree import STRtree
    up = list(range(len(islands)))

    def root(a):
        while up[a] != a:
            a = up[a]
        return a
    for L in {l_ for l_, _r in islands}:
        ks = [k for k, (l_, _r) in enumerate(islands) if l_ == L]
        rings = [LineString(islands[k][1] + islands[k][1][:1]) for k in ks]
        tree = STRtree(rings)
        for a, g in enumerate(rings):
            for b in tree.query(g.buffer(TOUCH)):
                if b < a and g.distance(rings[b]) < TOUCH:
                    up[root(ks[a])] = root(ks[int(b)])
    return root


def pieces_of(pcb, nid, islands):
    """THE PIECES OF A NET'S POUR, the largest first: its fills `islands` [(layer, ring)] joined by its vias, its plated
    pads and its pours on other layers -- by no track -- those a pad or a via of the net stands in.
    [{isl: {index}, vias: {(x, y)}, pads: {(part, number)}, area}]"""
    stand = {(round(v.x, 3), round(v.y, 3)) for v in pcb.vias if v.net_id == nid}
    root = _touching(islands)
    out = []
    for c in _clusters(pcb, nid, islands):
        if not c.get('islands'):
            continue
        g = dict(isl=set(c['islands']), vias=_points(c) & stand,
                 pads={(q.component_ref, str(q.pad_number)) for q in c['pads']})
        if not (g['vias'] or g['pads']):
            continue
        at = {root(k) for k in g['isl']}
        for h in [h for h in out if at & {root(k) for k in h['isl']}]:
            g = {k: g[k] | h[k] for k in g}
            out.remove(h)
        out.append(g)
    for g in out:
        g['area'] = round(sum(_area(islands[k][1]) for k in g['isl']), 2)
    return sorted(out, key=lambda g: -g['area'])


def cost_of(pcb, nid, islands, before=1):
    """what the pour of net `nid` in more pieces than `before` costs, None where it is in no more:
    [{area, vias, loads, hangs_by}] its pieces, the largest first -- `loads`: the pads joined to that piece alone, by its
    own copper or standing in it (one whose copper runs on to another piece is a tap of that one's as well);
    `hangs_by`: the widest track by which it is joined to a larger piece, None for the largest and for one joined to none"""
    G = pieces_of(pcb, nid, islands)
    if len(G) <= max(1, before):
        return None
    on = [set(g['pads']) for g in G]
    for c in _clusters(pcb, nid, [], 0.0):      # (its copper with no fill: the pieces each run of it stands on)
        pts, pads = _points(c), {(q.component_ref, str(q.pad_number)) for q in c['pads']}
        its = [i for i, g in enumerate(G) if pts & g['vias'] or pads & g['pads'] or any(
            len(t) > 2 and any(islands[k][0] == t[2] and _inside(t[:2], islands[k][1]) for k in g['isl'])
            for t in c.get('copper_points') or ())]
        if len(its) == 1:
            on[its[0]] |= pads
    hangs, left = [None] * len(G), set(range(1, len(G)))
    for w in sorted({round(s.width, 4) for s in pcb.segments if s.net_id == nid}, reverse=True):
        C = _clusters(pcb, nid, islands, w) if left else ()
        for i in sorted(left):
            c = next((c for c in C if G[i]['isl'] & set(c.get('islands') or ())), None)
            if c is not None and any(G[j]['isl'] & set(c['islands']) for j in range(i)):
                hangs[i] = w
                left.discard(i)
    return [dict(area=g['area'], vias=len(g['vias']), loads=len(on[i]), hangs_by=hangs[i]) for i, g in enumerate(G)]


def cut_pours(path, board):
    """THE POURS THE STEP LEFT IN PIECES on the board at `path`, against `board`, the step's INPUT -- not the board
    without the step's signals: another supply's via, laid by the step, cuts a pour as a signal's does. Each poured as
    KiCad fills it. ([{net, kinds: {layer: kind_of}, before, pieces: cost_of's}], None), or (None, why) with no KiCad to
    pour with. A cost: no grade reads it, a later step joins the pieces"""
    import kicad_exact_fill as kf
    from kicad_parser import parse_kicad_pcb

    def read(p):
        fill, st = kf.refill_islands_ex(p)
        if fill is None:
            return None, getattr(st, 'reason', str(st))
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return parse_kicad_pcb(p), fill
    pcb, fill = read(path)
    if pcb is None:
        return None, fill
    was, fill0 = read(board)
    if was is None:
        return None, fill0
    of = lambda f, n: [(L, [tuple(q[:2]) for q in r]) for (m, L), rs in f.items() if m == n for r in rs]    # noqa: E731
    id0 = {n.name: i for i, n in was.nets.items() if n.name}
    out = []
    for nid, zones in sorted(pours_of(pcb).items()):
        name = pcb.nets[nid].name if nid in pcb.nets else None
        isl = of(fill, name) if name else []
        if len(isl) < 2:
            continue
        got = cost_of(pcb, nid, isl)
        if not got:
            continue
        before = len(pieces_of(was, id0[name], of(fill0, name))) if name in id0 else 0
        if len(got) > max(1, before):
            out.append(dict(net=name, kinds={z.layer: kind_of(pcb, z) for z in zones}, before=before, pieces=got))
    return out, None


def said(cut):
    """a line of the log for one of cut_pours'"""
    small = cut['pieces'][1:]
    plane = [p for p in small if p['loads'] >= LOADS]
    thin = min((p['hangs_by'] for p in plane if p['hangs_by']), default=None)
    apart = sum(p['hangs_by'] is None for p in small)
    return (f'{cut["net"].split("/")[-1]} ({", ".join(f"{k} on {L}" for L, k in sorted(cut["kinds"].items()))}) in '
            f'{len(cut["pieces"])} pieces: {sum(p["area"] for p in small):g} mm2 with {sum(p["vias"] for p in small)} via(s) '
            f'off its largest'
            + (f', {len(plane)} of them with {LOADS} loads or more' + (f', by a track of {thin:g} mm' if thin else '')
               if plane else '') + (f'; {apart} joined by no track yet' if apart else ''))
