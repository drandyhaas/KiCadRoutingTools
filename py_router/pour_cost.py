"""pour_cost.py -- a poured net's pour, by its PIECES: how many, what stands on each, and by how wide a track a smaller
one hangs on a larger.

Tracks of other nets across a pour leave its fill in pieces. The net is whole again once a track joins them, and every
check says so; what it does not say is that a piece of plane with its loads hangs on that one track. `cost_of` says it,
from the fill KiCad makes (kicad_exact_fill)."""
import contextlib
import copy
import io

LOADS = 3           # so many loads on a piece of pour and it is a piece of plane; fewer, a tap's
TOUCH = 0.002       # mm: two fills of one net on one layer nearer than this are one (KiCad joins them)


def _inside(p, ring):
    hit = False
    for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < x0 + (p[1] - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


def _area(ring):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))) / 2.0


def _clusters(pcb, nid, islands, least=None, held=None):
    """the net's pieces of copper (kicad_exact_fill.exact_clusters) over the fills `islands` [(layer, ring)], with its own
    tracks at least `least` wide (None: with none of them). `held`: what the tracks do not change, kept for the next ask
    over the same fills"""
    import kicad_exact_fill as kf
    c = copy.copy(pcb)
    c.segments = [s for s in pcb.segments
                  if s.net_id != nid or (least is not None and s.width >= least - 1e-6)]
    with contextlib.redirect_stdout(io.StringIO()):
        return kf.exact_clusters(c, nid, islands, held=held)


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


def pieces_of(pcb, nid, islands, held=None):
    """THE PIECES OF A NET'S POUR, the largest first: its fills `islands` [(layer, ring)] joined by its vias, its plated
    pads and its pours on other layers -- by no track -- those a pad or a via of the net stands in.
    [{isl: {index}, vias: {(x, y)}, pads: {(part, number)}, area}]"""
    stand = {(round(v.x, 3), round(v.y, 3)) for v in pcb.vias if v.net_id == nid}
    root = _touching(islands)
    out = []
    for c in _clusters(pcb, nid, islands, held=held):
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
    held = {}
    G = pieces_of(pcb, nid, islands, held)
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
        C = _clusters(pcb, nid, islands, w, held) if left else ()
        for i in sorted(left):
            c = next((c for c in C if G[i]['isl'] & set(c.get('islands') or ())), None)
            if c is not None and any(G[j]['isl'] & set(c['islands']) for j in range(i)):
                hangs[i] = w
                left.discard(i)
    return [dict(area=g['area'], vias=len(g['vias']), loads=len(on[i]), hangs_by=hangs[i]) for i, g in enumerate(G)]


def narrowest_strap(board, fill, names, loads=LOADS):
    """the smaller piece with `loads` loads or more that hangs by the narrowest track, over the nets `names`:
    {net, width_mm, loads, area_mm2, pieces: how many such pieces there are, unjoined: how many of them no track joins}
    -- `width_mm` None where none of them hangs by a track --, None with no such piece. `fill`: {(net name, layer):
    [ring]}, kicad_exact_fill.refill_islands_ex's"""
    ids = {n.name: i for i, n in board.nets.items() if n.name}
    got = []
    for name in sorted(names):
        islands = [(L, [tuple(q[:2]) for q in r]) for (n, L), rs in fill.items() if n == name for r in rs]
        for p in (cost_of(board, ids[name], islands) or ())[1:] if name in ids and len(islands) > 1 else ():
            if p['loads'] >= loads:
                got.append((p['hangs_by'] or float('inf'), name, p))
    if not got:
        return None
    w, name, p = min(got, key=lambda g: g[:2])
    return dict(net=name, width_mm=p['hangs_by'], loads=p['loads'], area_mm2=p['area'], pieces=len(got),
                unjoined=sum(g[2]['hangs_by'] is None for g in got))
