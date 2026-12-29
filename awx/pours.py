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
import io
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.join(HERE, '..', 'py_router') not in sys.path:
    sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

from pour_cost import LOADS, cost_of, pieces_of  # noqa: E402  (what a piece is, what stands on it and what it hangs by: the finishing step asks the same)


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
