"""THE FIELD'S TIES -- the power pads beneath a group's parts, and beside them, joined to their nets while the field is
still open.

The chain makes a plane's ties last (#562): the pour step lays bare zones, and the route step after the buses drops a
via at each pad. Beneath a bus's parts that is too late -- the lanes have taken the layers under the pad, and no later
step may move a bus net: a decap at an array's edge whose pad stands in the channel a lane took on an inner layer, a
pull-up's supply pad beneath a destination part with lanes under it on two layers. On the fanned-out field the same
pads tie at once, most by a stub on their own layer to a via the fanout laid for a ball of their net. So they are tied
THERE, before a lane is planned, and the lanes go round them:

  * the pass is the chain's own (route.py on the poured nets), on a copy of the field in which every other net's
    copper is recorded protected, so it rips nothing, and each lane's WAY OUT of its exit is laid as copper of the
    lane's net (as group_ends.write_field lays them for the nudge), so no tie stands in one;
  * a tie is a stub on an outer layer and a via: the pass has the two outer layers alone, the inner ones the lanes';
  * of what it lays, only the pieces that reach a pad beneath one of the group's parts are kept, and of those only
    the ones that stay within their part's fan (its pads' box, out to its own exits). Every other pad ties as well
    after the buses, with more room to choose from; tied early, it would only stand in a lane's way.
"""
import collections
import contextlib
import io
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PYR = os.path.join(HERE, '..', 'py_router')


def _load(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def beneath(pcb, parts, nets, ring=False):
    """the pads to tie: [(pad)] of the parts that are none of `parts`, surface pads on one of `nets` (ids), standing
    within the box of the pads of one of `parts` -- `ring`: a ball array's box grown by half its pitch, out to the
    gap sites past its edge rows (the lattice its vias stand on reaches that far, and a pad between two of those
    sites is walled in as one under the array is)"""
    boxes = []
    for r in parts:
        f = pcb.footprints.get(r)
        if f is None or not f.pads:
            continue
        xs, ys = [p.global_x for p in f.pads], [p.global_y for p in f.pads]
        g = 0.0
        if ring:
            ux, uy = sorted({round(x, 3) for x in xs}), sorted({round(y, 3) for y in ys})
            if len(ux) > 2 and len(uy) > 2:         # (a grid of pads: a ball array)
                g = min(min(b - a for a, b in zip(ux, ux[1:])), min(b - a for a, b in zip(uy, uy[1:]))) / 2.0
        boxes.append((min(xs) - g, min(ys) - g, max(xs) + g, max(ys) + g))
    got = []
    for ref, f in pcb.footprints.items():
        if ref in parts:
            continue
        for p in f.pads:
            if p.net_id in nets and not p.drill and p.pad_type != 'np_thru_hole' and \
                    any(x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1 for x0, y0, x1, y1 in boxes):
                got.append(p)
    return got


TIE_BESIDE = 2.0      # (mm) a supply pad this far outside a group part's pad box is tied before the lanes too
TIE_NEAR = 1.0        # (mm) ...by copper that stays this near the pad


def beside(pcb, parts, nets, reach):
    """the pads BESIDE the parts: as beneath's, but those outside every part's pad box and within `reach` of one"""
    boxes = []
    for r in parts:
        f = pcb.footprints.get(r)
        if f is None or not f.pads:
            continue
        xs, ys = [p.global_x for p in f.pads], [p.global_y for p in f.pads]
        boxes.append((min(xs), min(ys), max(xs), max(ys)))
    gap = lambda b, p: math.hypot(max(b[0] - p.global_x, 0, p.global_x - b[2]),     # noqa: E731
                                  max(b[1] - p.global_y, 0, p.global_y - b[3]))
    got = []
    for ref, f in pcb.footprints.items():
        if ref in parts:
            continue
        for p in f.pads:
            if p.net_id in nets and not p.drill and p.pad_type != 'np_thru_hole' and boxes and \
                    0 < min(gap(b, p) for b in boxes) <= reach:
                got.append(p)
    return got


def _on(p, s, tol):
    ax, ay, dx, dy = s.start_x, s.start_y, s.end_x - s.start_x, s.end_y - s.start_y
    l2 = dx * dx + dy * dy
    t = 0 if l2 == 0 else max(0, min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy) <= tol


def pieces(segs, vias):
    """the new copper in PIECES: [(kind 's' | 'v', item, its piece)] -- items of one net whose copper TOUCHES (an end on
    a run of its layer, a via on a run or on another via) are one piece, as the graders and KiCad read a joint. (Asked
    whether the end's CENTRE stood on the other's copper, a run that ended on a via's rim, its own half width inside the
    barrel, was a piece of its own: it reached no pad and was left out, the via and its stub on the pad kept and counted
    a tie, and the net shipped open at a pad the pass had joined)"""
    eps = 1e-6
    items = [('s', s) for s in segs] + [('v', v) for v in vias]
    par = list(range(len(items)))

    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    by_net = collections.defaultdict(list)
    for i, (_k, o) in enumerate(items):
        by_net[o.net_id].append(i)
    for idx in by_net.values():
        for n, i in enumerate(idx):
            ki, oi = items[i]
            for j in idx[n + 1:]:
                kj, oj = items[j]
                if ki == 's' and kj == 's':
                    tol = (oi.width + oj.width) / 2 - eps
                    hit = oi.layer == oj.layer and (
                        any(_on(e, oj, tol) for e in ((oi.start_x, oi.start_y), (oi.end_x, oi.end_y)))
                        or any(_on(e, oi, tol) for e in ((oj.start_x, oj.start_y), (oj.end_x, oj.end_y))))
                elif ki == 's':
                    hit = _on((oj.x, oj.y), oi, (oj.size + oi.width) / 2 - eps)
                elif kj == 's':
                    hit = _on((oi.x, oi.y), oj, (oi.size + oj.width) / 2 - eps)
                else:
                    hit = math.hypot(oi.x - oj.x, oi.y - oj.y) < (oi.size + oj.size) / 2
                if hit:
                    par[find(i)] = find(j)
    return [(k, o, find(i)) for i, (k, o) in enumerate(items)]


def _at(k, o, p):
    """a new item ON pad `p`: a run of one of its layers ending within it, or a via standing in it"""
    def inside(q):
        return abs(q[0] - p.global_x) <= p.size_x / 2 + 0.01 and abs(q[1] - p.global_y) <= p.size_y / 2 + 0.01
    if k == 's':
        return (o.layer in p.layers or '*.Cu' in p.layers) and \
            (inside((o.start_x, o.start_y)) or inside((o.end_x, o.end_y)))
    return inside((o.x, o.y))


def _seg_gap(a, b, c, d):
    """the distance between the segments a-b and c-d (0 where they cross)"""
    def pt(p, u, v):
        dx, dy = v[0] - u[0], v[1] - u[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - u[0]) * dx + (p[1] - u[1]) * dy) / L2))
        return math.hypot(p[0] - u[0] - t * dx, p[1] - u[1] - t * dy)

    def side(p, u, v):
        return (v[0] - u[0]) * (p[1] - u[1]) - (v[1] - u[1]) * (p[0] - u[0])
    if side(a, c, d) * side(b, c, d) < 0 and side(c, a, b) * side(d, a, b) < 0:
        return 0.0
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def fans(pcb, parts, wayouts):
    """each part's FAN: [(x0, y0, x1, y1)], the box of its pads' copper grown as far as its own exits stand out of
    it (a way out starts at an exit; each is its nearest part's)"""
    boxes = {}
    for r in parts:
        f = pcb.footprints.get(r)
        if f is not None and f.pads:
            # (the pads' copper, not their centres: a tie ending on a via 0.02 mm past a row part's last row of pad
            # centres, under the pads themselves, was read as having left the part)
            boxes[r] = (min(p.global_x - p.size_x / 2 for p in f.pads), min(p.global_y - p.size_y / 2 for p in f.pads),
                        max(p.global_x + p.size_x / 2 for p in f.pads), max(p.global_y + p.size_y / 2 for p in f.pads))
    gap = lambda b, x, y: math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3]))     # noqa: E731
    deep = dict.fromkeys(boxes, 0.0)
    for w in wayouts:
        if boxes:
            r = min(boxes, key=lambda r_: gap(boxes[r_], *w['start']))
            deep[r] = max(deep[r], gap(boxes[r], *w['start']))
    return [(b[0] - deep[r], b[1] - deep[r], b[2] + deep[r], b[3] + deep[r]) for r, b in boxes.items()]


def _zone_blocks(text):
    """[(start, end, its net's name, its copper layers)] of the pours the board text draws itself, each read as the parser
    reads it (kicad_parser.extract_zones): at any indentation, its layers spelled out -- `F&B.Cu`, as KiCad 6 has it, is
    both faces, `*.Cu` every layer. A footprint's own pour, and a rule area, is none"""
    import re
    import kicad_parser as kp
    out, every = [], None
    for at, body, in_footprint in kp._iter_zone_spans(text):
        if in_footprint or '(keepout' in body:
            continue
        head = body[:min([k for k in (body.find('(polygon'), body.find('(filled_polygon')) if k >= 0] or [len(body)])]
        net = re.search(r'\(net_name\s+"([^"]*)"\)', head) or re.search(r'\(net\s+"([^"]*)"\)', head) \
            or re.search(r'\(net_name\s+([^\s()"]+)\)', head)
        ls = set()
        for tok in kp.layer_list_tokens((re.search(r'\(layers?\s+([^)]*)\)', head) or ('', ''))[1]):
            if tok == '*.Cu' and every is None:
                every = kp._layer_table(text)[1]
            ls |= {'F.Cu', 'B.Cu'} if tok == 'F&B.Cu' else set(every) if tok == '*.Cu' else {tok} if tok.endswith('.Cu') else set()
        out.append((text.rfind('\n', 0, at) + 1, kp.find_matching_paren(text, at), net.group(1) if net else '', ls))
    return out


def _poured_on(blk, keep):
    """the zone's text `blk` with its pour on the copper layers `keep` alone: its list of layers, and the fills it
    stores"""
    import re
    import kicad_parser as kp
    m = re.search(r'\(layers?\s+[^)]*\)', blk)
    ls = ' '.join(f'"{la}"' for la in sorted(keep))
    blk = blk[:m.start()] + (f'(layer {ls})' if len(keep) == 1 else f'(layers {ls})') + blk[m.end():]
    for m in reversed(list(re.finditer(r'\s*\(filled_polygon\s*\(layer\s+"?([^")\s]+)"?\)', blk))):
        if m.group(1) not in keep:
            blk = blk[:m.start()] + blk[kp.find_matching_paren(blk, blk.index('(', m.start())):]
    return blk


def without_outer_pours(path, outer, also=()):
    """the board file `path` rewritten without what its zones pour on the layers `outer`, of a net poured on another layer
    too or named in `also`: a zone on those layers alone taken out, ONE THAT POURS OVER THEM AND THE INNER LAYERS TOGETHER
    left the inner ones; how many zones that was. (Left whole, such a ground kept its faces in the view a tie pass reads:
    every ground pad beneath a part was joined by it, none was given its via, and nothing was said)"""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    blocks, outer = _zone_blocks(text), set(outer)
    on = collections.defaultdict(set)
    for _a, _b, n, ls in blocks:
        on[n] |= ls
    hit = [(a, b, ls - outer) for a, b, n, ls in blocks if n and ls & outer and (on[n] - outer or n in also)]
    for a, b, rest in sorted(hit, key=lambda h: h[0], reverse=True):
        text = text[:a] + (_poured_on(text[a:b], rest) + text[b:] if rest else text[b:].lstrip('\n'))
    if hit:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
    return len(hit)


def joined(pcb, p, own=None):
    """whether copper of its own net joins the pad `p`: a via standing in it, or a track ending on it on a layer of
    its. `own`: copper_by_net's, by a caller that asks about many pads of a board"""
    hx, hy = p.size_x / 2 + 1e-6, p.size_y / 2 + 1e-6
    segments, vias = (pcb.segments, pcb.vias) if own is None else own.get(p.net_id, ((), ()))
    if any(v.net_id == p.net_id and abs(v.x - p.global_x) <= hx and abs(v.y - p.global_y) <= hy for v in vias):
        return True
    return any(s.net_id == p.net_id and (s.layer in p.layers or '*.Cu' in p.layers)
               and abs(x - p.global_x) <= hx and abs(y - p.global_y) <= hy
               for s in segments if not getattr(s, 'graphic', False)
               for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))


def copper_by_net(pcb):
    """{net id: (its segments, its vias)} of `pcb`, as long as none is laid or taken up: `joined`'s `own`"""
    out = {}
    for k, its in enumerate((pcb.segments, pcb.vias)):
        for o in its:
            out.setdefault(o.net_id, ([], []))[k].append(o)
    return out


def _tie_view(board, bare_nets=()):
    """the board file `board` as a tie pass reads it, parsed: lay_after's (`bare_nets` a list, maybe empty) without the
    outer layers' pours of a net poured on an inner layer too, or of `bare_nets` (without_outer_pours); as it stands,
    every pour read, with `bare_nets` None (_cut_ties' pass: a load is tied to its own island, on whatever layer).
    Returns (the board, {net id: its tracks}, {net id: its vias}, {net id: its zones})"""
    from copy_board import copy_board
    tmp = tempfile.mkdtemp(prefix='field_ties.', dir=os.path.dirname(os.path.abspath(board)))
    try:
        view = os.path.join(tmp, 'view.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(board, view)
        cu = list(_load(view).board_info.copper_layers)
        if cu and bare_nets is not None:        # (a board that declares no copper layer has no outer pour to leave out)
            without_outer_pours(view, [cu[0], cu[-1]], bare_nets)
        pcb = _load(view)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    segs, vias, zones = (collections.defaultdict(list) for _ in range(3))
    for s in pcb.segments:
        if not getattr(s, 'graphic', False):
            segs[s.net_id].append(s)
    for v in pcb.vias:
        vias[v.net_id].append(v)
    for z in pcb.zones or ():
        zones[z.net_id].append(z)
    return pcb, segs, vias, zones


def _joins(pcb, nid, segs, vias, zones):
    """{(ref, x, y) of a pad of net `nid`: the ids of its pieces} -- check_connected's test, zones credited, as the
    grade's open_on reads a net"""
    import check_connected as _cc
    ps = [q for q in pcb.nets[nid].pads if q.pad_type != 'np_thru_hole']
    with contextlib.redirect_stdout(io.StringIO()):
        r = _cc.check_net_connectivity(nid, segs, vias, ps, zones, pcb_data=pcb)
    comp = collections.defaultdict(set)
    for (x, y, _layer, ref), c in (r.get('pad_components') or {}).items():
        comp[(ref, round(x, 4), round(y, 4))].add(c)
    return comp


def _pad_key(q):
    return q.component_ref, round(q.global_x, 4), round(q.global_y, 4)


def one_piece(pcb, nid, pads, segs, vias, zones):
    """WHETHER THE PADS `pads` OF THE NET `nid` ARE ONE PIECE OF COPPER on `pcb` (its tracks `segs`, vias and zones):
    EVERY PAD OF THE NET IS COPPER, whoever's part it is on, and only `pads` are judged -- the net's other pads need be
    joined to nothing. Asked with the judged pads alone, a way that runs through a pad of a third part read as two
    pieces: a via stood in a connector's pad and in the pull-up's beneath it, the track to the array left from the
    pull-up's, and a router round that had joined every net was thrown away for that one. (A mounting hole's pad has
    no copper: _joins)"""
    comp = _joins(pcb, nid, segs, vias, zones)
    return len({c for q in pads if q.pad_type != 'np_thru_hole' for c in comp.get(_pad_key(q), {id(q)})}) <= 1


def tied_by_copper(board, pads, bare_nets=()):
    """THE PADS OF `pads` [Pad] THAT COPPER TIES TO THEIR NET on the board file `board`: {(ref, pad number)} -- those
    one piece (check_connected's test, zones credited, as the grade's open_on reads a net) with a pad of their net that
    is none of `pads`, on the board as lay_after's pass reads it (_tie_view). A pad some copper of its net merely
    touches is not tied by it (joined): a take-out of a tie's middle left its end on a test point, and the pad was
    counted tied; and a pad a via's barrel overlaps off its centre is (route.py laid nothing for it)"""
    want = {(p.component_ref, p.pad_number) for p in pads}
    pcb, segs, vias, zones = _tie_view(board, list(bare_nets))
    out = set()
    for nid in sorted({p.net_id for p in pads if p.net_id in pcb.nets}):
        ps = [q for q in pcb.nets[nid].pads if q.pad_type != 'np_thru_hole']
        comp = _joins(pcb, nid, segs[nid], vias[nid], zones[nid])
        anchor = {c for q in ps if (q.component_ref, q.pad_number) not in want for c in comp.get(_pad_key(q), ())}
        out |= {(q.component_ref, q.pad_number) for q in ps
                if (q.component_ref, q.pad_number) in want and comp.get(_pad_key(q), set()) & anchor}
    return out


def left_joining_nothing(board, tracks, vs, gone, bare_nets=None):
    """THE COPPER A TAKE-OUT LEFT JOINED TO NOTHING: of the ties `tracks`, `vs` (as _pass returns them) of which the
    items `gone` (ids) were taken out and the rest stand on the board file `board`, each REMNANT -- what stands of a
    piece of one net whose copper meets (pieces(): a run's end on another run, a run or a via in a via) and lost some
    of it to the take-out -- whose copper taken away changes no join among its net's pads, read as the pass that laid
    the ties reads the board (_tie_view: `bare_nets` as it takes them; check_connected's test). A take-out goes by the span between pads (pieces_of), and of a stub to
    a test point it took the run from the lane and left the rest standing on the pad, a via and two runs joined to
    nothing else; a remnant that still joins a pad to its net -- a tie whose run beyond its via was taken out -- stands.
    Returns the remnants' tracks and vias (the objects given), [] where none"""
    items = [('s', types.SimpleNamespace(start_x=t['start'][0], start_y=t['start'][1], end_x=t['end'][0],
                                         end_y=t['end'][1], width=t['width'], layer=t['layer'], net_id=t['net_id'], o=t))
             for t in tracks] + \
        [('v', types.SimpleNamespace(x=v['x'], y=v['y'], size=v['size'], net_id=v['net_id'], o=v)) for v in vs]
    by_pc = collections.defaultdict(list)
    for _k, o, pc in pieces([o for k, o in items if k == 's'], [o for k, o in items if k == 'v']):
        by_pc[pc].append(o.o)
    rest = [[o for o in pc if id(o) not in gone] for pc in by_pc.values()
            if any(id(o) in gone for o in pc) and any(id(o) not in gone for o in pc)]
    if not rest:
        return []
    pcb, segs, vias, zones = _tie_view(board, bare_nets)
    r3 = lambda v: round(v, 3)      # noqa: E731
    out = []
    for rem in rest:
        nid = rem[0]['net_id']
        if nid not in pcb.nets:
            continue
        ks = {(t['layer'], r3(t['start'][0]), r3(t['start'][1]), r3(t['end'][0]), r3(t['end'][1]))
              for t in rem if 'start' in t}
        kv = {(r3(v['x']), r3(v['y'])) for v in rem if 'x' in v}
        s_without = [s for s in segs[nid] if (s.layer, r3(s.start_x), r3(s.start_y), r3(s.end_x), r3(s.end_y)) not in ks]
        v_without = [v for v in vias[nid] if (r3(v.x), r3(v.y)) not in kv]

        def parts(comp):
            groups = collections.defaultdict(set)
            for k, cs in comp.items():
                groups[min(cs)].add(k)
            return {frozenset(g) for g in groups.values()}
        if parts(_joins(pcb, nid, segs[nid], vias[nid], zones[nid])) == \
                parts(_joins(pcb, nid, s_without, v_without, zones[nid])):
            out += rem
    return out


def _pass(field, nets, pads, wayouts, within=None, outer=False, bare_outer=False, bare_nets=(), together=False,
          local=False):
    """the pass itself: route.py on the nets `nets` (names) of a copy of `field` -- the ways out laid on it, every
    other net with copper protected -- and of the copper it adds, the pieces
    that reach one of `pads` laid on `field` in place; with `within` [(x0, y0, x1, y1)] only those whose every end
    and via stands in one of the boxes; with `outer` the pass has the two outer layers alone and only pieces with
    no run on an inner one are kept; with `local` (and `within`) EVERY piece in the boxes is kept, one that reaches no
    pad as well -- a join of a load's sliver of pour to the rest starts in the pour. Returns {'tied': [(ref, pad)],
    'segments', 'vias', 'tracks', 'vs' (the copper kept), 'strayed': the pieces left out for leaving the boxes or the
    outer layers, 'exit': the pass's}"""
    import rules as _rules
    import awx_settings
    import route_bus as rb
    import ship_vias
    from kicad_writer import add_tracks_and_vias_to_pcb
    from protected_nets import persist_protected_nets, pro_path_for_board
    a = _load(field)
    R = _rules.active()
    names = {i: n.name for i, n in a.nets.items()}
    want = set(nets)
    cu_l = list(a.board_info.copper_layers)
    layers = [cu_l[0], cu_l[-1]] if outer and len(cu_l) > 2 else cu_l
    tmp = tempfile.mkdtemp(prefix='field_ties.', dir=os.path.dirname(os.path.abspath(field)))
    try:
        src, out = os.path.join(tmp, 'in.kicad_pcb'), os.path.join(tmp, 'tied.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(field, src, list(wayouts), [], [], net_id_to_name=names)
        pro = field[:-len('.kicad_pcb')] + '.kicad_pro'
        if os.path.exists(pro):
            shutil.copy(pro, pro_path_for_board(src))
        if bare_outer:
            # (the pass reads the board WITHOUT its outer layers' pours, lay_after: a pad such a pour alone joins is
            # then a pad to tie, by a track and a via to the net's plane)
            without_outer_pours(src, [cu_l[0], cu_l[-1]], bare_nets)
        # (every other net with copper on the field protected for the pass: its rip ladder and its reconciliation lap
        # took a fanned ball's stub to make room for a tie, and the bus's own step then refused the field -- "no
        # copper of its net at the end the group laid")
        cu = {s.net_id for s in a.segments if not getattr(s, 'graphic', False)} | {v.net_id for v in a.vias}
        persist_protected_nets(pro_path_for_board(src), {names[i]: 'bus' for i in cu if names.get(i) and
                                                         names[i] not in want}, verbose=False)
        # (sizes held to the board's own minimums: left to narrow to the fab's floor, a tie came out thinner than the
        # board allows and the field's measure threw every tie out; and no net class capped where the step keeps the
        # board's own rules)
        argv = [sys.executable, '-X', 'utf8', os.path.join(PYR, 'route.py'), src, '--output', out,
                '--nets', *sorted(want), '--no-bga-zone', '--no-stub-layer-swap', '--escalation', 'board',
                '--grid-step', str(2 * R.grid), '--track-width', str(R.fan_track),
                '--clearance' if rb.keeps_board_rules() else '--clearance-ceiling', str(R.clearance),
                '--via-size', str(R.via_size), '--via-drill', str(R.via_drill), '--layers', *layers]
        # (`together`: the pass's nets of few pads planned together before any is routed, and a rail of the packs with
        # them -- lay_after: a pack's stubs and its rail side share a third of a millimetre)
        env_ = dict(awx_settings.environ(), KICAD_PLAN_TOGETHER='1' if together else '0', KICAD_PLAN_TAPS='0',
                    KICAD_PLAN_MAX_PADS='64')
        r = subprocess.run(argv, env=env_, capture_output=True, text=True)
        with open(field[:-len('.kicad_pcb')] + '.ties.log', 'w', encoding='utf-8') as f:
            f.write(' '.join(argv) + '\n' + r.stdout + r.stderr)
        if not os.path.exists(out):
            return {'tied': [], 'segments': 0, 'vias': 0, 'exit': r.returncode, 'strayed': 0}
        s0, b = _load(src), _load(out)
        nm = lambda pcb, i: pcb.nets[i].name if i in pcb.nets else ''        # noqa: E731
        key = lambda pcb, s: (nm(pcb, s.net_id), s.layer, round(s.start_x, 3), round(s.start_y, 3),   # noqa: E731
                              round(s.end_x, 3), round(s.end_y, 3))
        had = {key(s0, s) for s in s0.segments if not getattr(s, 'graphic', False)}
        hadv = {(nm(s0, v.net_id), round(v.x, 3), round(v.y, 3)) for v in s0.vias}
        segs = [s for s in b.segments if not getattr(s, 'graphic', False) and nm(b, s.net_id) in want
                and key(b, s) not in had]
        vias = [v for v in b.vias if nm(b, v.net_id) in want
                and (nm(b, v.net_id), round(v.x, 3), round(v.y, 3)) not in hadv]
        by_name = collections.defaultdict(list)
        for p in pads:
            by_name[p.net_name].append(p)
        its = pieces(segs, vias)
        keep, tied = set(), set()
        for k, o, pc in its:
            for p in by_name.get(nm(b, o.net_id), ()):
                if _at(k, o, p):
                    keep.add(pc)
                    tied.add((p.component_ref, p.pad_number))
        # (...and a piece that meets the copper ALREADY ON one of `pads` -- a via in the pad, the run from it -- ties
        # that pad as one ending in it does: a capacitor whose via in its pad stood on a sliver of its pour, cut off
        # the rest, was joined by the pass's route to that via, and the piece was thrown away for missing the pad)
        olds = pieces([s for s in b.segments if not getattr(s, 'graphic', False) and nm(b, s.net_id) in want
                       and key(b, s) in had],
                      [v for v in b.vias if nm(b, v.net_id) in want and (nm(b, v.net_id), round(v.x, 3), round(v.y, 3))
                       in hadv])
        on_old = collections.defaultdict(set)
        for k, o, pc in olds:
            for p in by_name.get(nm(b, o.net_id), ()):
                if _at(k, o, p):
                    on_old[pc].add((p.component_ref, p.pad_number))
        through = collections.defaultdict(set)
        if on_old and its:
            olds = [t for t in olds if t[2] in on_old]
            both = {id(o): pc for _k, o, pc in pieces([o for k, o, _pc in its + olds if k == 's'],
                                                      [o for k, o, _pc in its + olds if k == 'v'])}
            pads_at = collections.defaultdict(set)
            for _k, o, pc in olds:
                pads_at[both[id(o)]] |= on_old[pc]
            for _k, o, pc in its:
                through[pc] |= pads_at.get(both[id(o)], set())
            for pc, ps in through.items():
                if ps:
                    keep.add(pc)
                    tied |= ps
        if local and within is not None:
            keep |= {pc for _k, _o, pc in its}
        strayed = set()
        if outer:
            strayed = {pc for k, o, pc in its if pc in keep and k == 's' and o.layer not in layers}
            keep -= strayed
        if within is not None:
            inb = lambda x, y: any(x0 - 1e-6 <= x <= x1 + 1e-6 and y0 - 1e-6 <= y <= y1 + 1e-6      # noqa: E731
                                   for x0, y0, x1, y1 in within)

            def run_in(o):
                # (every point of a run, not its two ends: a straight run from one part's fan to another's has both
                # ends in a fan and its middle across the strip between the parts, where the lanes run)
                n_ = max(1, int(math.ceil(math.hypot(o.end_x - o.start_x, o.end_y - o.start_y) / 0.1)))
                return all(inb(o.start_x + (o.end_x - o.start_x) * i / n_, o.start_y + (o.end_y - o.start_y) * i / n_)
                           for i in range(n_ + 1))
            strayed |= {pc for k, o, pc in its if pc in keep and not (inb(o.x, o.y) if k == 'v' else run_in(o))}
            keep -= strayed
        if strayed:
            tied = {(p.component_ref, p.pad_number) for k, o, pc in its if pc in keep
                    for p in by_name.get(nm(b, o.net_id), ()) if _at(k, o, p)} \
                | {t for pc, ps in through.items() if pc in keep for t in ps}
        ids = {n.name: i for i, n in a.nets.items()}
        tracks = [{'start': (o.start_x, o.start_y), 'end': (o.end_x, o.end_y), 'width': o.width, 'layer': o.layer,
                   'net_id': ids[nm(b, o.net_id)]} for k, o, pc in its if k == 's' and pc in keep]
        vs = [{'x': o.x, 'y': o.y, 'size': o.size, 'drill': o.drill, 'layers': ['F.Cu', 'B.Cu'],
               'net_id': ids[nm(b, o.net_id)]} for k, o, pc in its if k == 'v' and pc in keep]
        if tracks or vs:
            with contextlib.redirect_stdout(io.StringIO()):
                add_tracks_and_vias_to_pcb(field, field, tracks, vs, [], net_id_to_name=names)
            ship_vias.stamp(field, 'group ends')    # (a tie's via in a pad or under solder declared filled and capped)
        return {'tied': sorted(tied), 'segments': len(tracks), 'vias': len(vs), 'exit': r.returncode, 'tracks': tracks,
                'vs': vs, 'strayed': len(strayed)}
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def floors_to_drawn(board, tracks, vias):
    """THE PROJECT'S MINIMUMS FOLLOW WHAT WAS DRAWN, lower only: the minimum via diameter, annular width, hole and track
    width of the `board`'s sibling .kicad_pro lowered to the smallest of the copper `tracks` [{'width'}] and `vias`
    [{'size', 'drill'}] laid on it -- copper laid on a finer rung of the fab ladder graded at its own sizes, as a route
    step's writeback grades what it lays. (was, now) where a minimum was lowered, else None"""
    import json
    import route_bus
    pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
    if not (tracks or vias) or not os.path.isfile(pro) or route_bus.keeps_board_rules():       # (the board's own rules stay as they came: fanout_from_plan.copy_pro)
        return None
    with open(pro, encoding='utf-8') as f:
        pj = json.load(f)
    ru = pj.get('board', {}).get('design_settings', {}).get('rules')
    if ru is None:
        return None
    was = {k: ru.get(k) for k in ('min_via_diameter', 'min_via_annular_width', 'min_through_hole_diameter',
                                  'min_track_width')}
    for k, v in ([('min_via_diameter', min(x['size'] for x in vias)),
                  ('min_via_annular_width', min((x['size'] - x['drill']) / 2 for x in vias)),
                  ('min_through_hole_diameter', min(x['drill'] for x in vias))] if vias else []) \
            + ([('min_track_width', min(x['width'] for x in tracks))] if tracks else []):
        if ru.get(k) is not None and v < ru[k] - 1e-9:
            ru[k] = round(v, 4)
    now = {k: ru.get(k) for k in was}
    if now == was:
        return None
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump(pj, f, indent=2)
    return was, now


def pieces_of(tracks, vs, cut=None):
    """the copper a pass kept (`tracks`, `vs` as _pass returns them) in PIECES: [[its tracks and vias]]. A piece:
    tracks and vias of one net that share an end -- but not an end `cut(net id, x, y, layer)` names (one on a pad of
    the net: a rail run pad to pad is a piece a span, and where a span is in the way the span goes, not the rail).
    `layer`: a track end's layer; None for a via's, whose barrel stands on every layer"""
    items = [('s', t) for t in tracks] + [('v', v) for v in vs]
    par = list(range(len(items)))

    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    node = {}
    for i, (k, o) in enumerate(items):
        ends = [o['start'], o['end']] if k == 's' else [(o['x'], o['y'])]
        lay = o.get('layer') if k == 's' else None
        for x, y in ends:
            key = (o['net_id'], round(x, 3), round(y, 3))
            if cut is not None and cut(o['net_id'], x, y, lay):
                continue
            if key in node:
                par[find(i)] = find(node[key])
            else:
                node[key] = i
    out = collections.defaultdict(list)
    for i, (_k, o) in enumerate(items):
        out[find(i)].append(o)
    return list(out.values())


def _off(o, px, py):
    """the distance (mm) from the point to the centre line of a track, or the centre of a via (as _pass returns them)"""
    if 'x' in o:
        return math.hypot(o['x'] - px, o['y'] - py)
    (ax, ay), (bx, by) = o['start'], o['end']
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def on_way(tracks, vs, way, own=None):
    """THE COPPER STANDING ON A WAY: of `tracks`, `vs` (as _pass returns them), those of a net other than `own` that
    leave the way no room. `way`: {'runs': [(layer, [(x, y), ...])] -- the points a track's centre takes, a layer at
    a time --, 'places': [(x, y)] where it changes layer, 'half': half the track's width, 'via': the via's size,
    'clearance', 'slack': how much further a point of the way must stand from copper than the track itself needs
    (the measure the way was found on: route_bus._pour_reach's two cells, 0 for a way as drawn)}.
    A track stands on a run of its own layer where its copper comes nearer a point of the run than the clearance and
    the track's half width (and the slack); a via, on a run of any layer (a barrel is on them all); and on a place, a track of any
    layer or a via whose copper comes nearer the place than the clearance and half the via. Measured, each one:
    no radius round anything."""
    need = way['clearance'] + way['half'] + way.get('slack', 0.0)
    at = way['clearance'] + way['via'] / 2.0 + way.get('slack', 0.0)
    out = []
    for o in list(tracks) + list(vs):
        if own is not None and o['net_id'] == own:
            continue
        r = (o['size'] if 'x' in o else o['width']) / 2.0
        hit = any(_off(o, px, py) < r + at for px, py in way.get('places') or ())
        if not hit:
            for layer, pts in way.get('runs') or ():
                if 'x' not in o and o['layer'] != layer:
                    continue
                if any(_off(o, px, py) < r + need for px, py in pts):
                    hit = True
                    break
        if hit:
            out.append(o)
    return out


def relay(board, tracks, vs):
    """the copper `tracks`, `vs` (as _pass returns them) laid on `board` in place, as _pass lays what it keeps"""
    import ship_vias
    from kicad_writer import add_tracks_and_vias_to_pcb
    a = _load(board)
    names = {i: n.name for i, n in a.nets.items()}
    if tracks or vs:
        # (as planned: every stage that hands copper here planned it at the width its net's rule asks --
        # route_bus.net_rule_width, route.py's own for _pass -- and nothing is drawn wider than its room)
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(board, board, tracks, vs, [], net_id_to_name=names)
        ship_vias.stamp(board, 'group ends')


WAY_CELLS = 320         # the most grid points across a way's box: past it the board's grid is doubled until it fits


def _pad_shape(p):
    """a pad's copper as (a shape, the radius round it): a round pad its centre, an oval one its long axis, any other
    its rectangle with its residual tilt -- a rounded or cut corner read square"""
    from shapely.geometry import LineString, Point, Polygon
    sx, sy, rot = p.size_x, p.size_y, math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
    c, s = math.cos(rot), math.sin(rot)
    at = lambda u, v: (p.global_x + u * c - v * s, p.global_y + u * s + v * c)      # noqa: E731
    if p.shape == 'circle' or (p.shape == 'oval' and abs(sx - sy) < 1e-9):
        return Point(at(0.0, 0.0)), min(sx, sy) / 2
    if p.shape == 'oval':
        d = (max(sx, sy) - min(sx, sy)) / 2
        return LineString([at(-d, 0.0), at(d, 0.0)] if sx >= sy else [at(0.0, -d), at(0.0, d)]), min(sx, sy) / 2
    return Polygon([at(-sx / 2, -sy / 2), at(sx / 2, -sy / 2), at(sx / 2, sy / 2), at(-sx / 2, sy / 2)]), 0.0


def way(pcb, pad, box, fills, joined=(), pours=()):
    """A SUPPLY LOAD'S WAY INTO ITS ISLAND, AS COPPER: the shortest run of a tie's track (the active rules' fanout
    track, via and clearance: _pass's sizes) from `pad` to a point inside one of `fills` [(layer, polygon)] -- the fill
    of its island's balls' piece inside the load's box, as route_bus.supply_cuts hands both on -- that stays in `box`
    (x0, y0, x1, y1) and keeps its clearance from every other net's copper as it stands on `pcb`.

    route.py's pass (_pass) joins a net's PADS, on a grid twice the board's, and reads another net's pour as a wall
    (a run across it may cut it). A load whose island a via or a run of the lanes pinched off at a neck has no pad to
    go to that way: the rest of its island is fill, the neck an exact fit between two vias with another net's fill at
    its tip, and the pass's one answer was a run of 17 to 33 mm round the array at every rung -- thrown out for leaving
    the load's box -- so a 0.8 mm track through the neck was never laid and the whole group was routed again a rung
    down. Here the target is the fill itself and each clearance is MEASURED, not read off a raster:

      * the points of the board's own grid inside the box, on every copper layer; a step runs to one of a point's
        eight neighbours;
      * a point has room for the track where its distance to every other net's track, via, pad and unplated hole, to
        the board's edge and to a keep-out of tracks, less that copper's own radius and the clearance, is half the
        track's width (an exact fit is room); a step between two such points is measured as a segment wherever the
        two points' room alone does not prove it;
      * another net's FILL (`pours` [(layer, polygon)], every other net's as KiCad fills them) is no wall -- KiCad
        pours it again round the tie -- but a run across one may cut it, as the lanes cut this one: THE RUN THAT
        GOES THE LEAST WAY OVER OTHER NETS' POURS is taken, and of those the shortest. Taken by length alone, four
        loads' ways ran 8 to 17 mm along the split power layer, the one layer with no track on it, and cut a fifth
        load off the island beside theirs. Whether a run cut anything is the grade's to say, which reads every
        pour after the tie (route_bus.board_grade);
      * the load's pad is where the run starts, and a via of its own net in the box changes layer at no cost, each
        joined to the grid points round it by a measured stub; a NEW via stands on a grid point where its copper has
        room on every layer and its hole keeps the board's hole-to-hole distance from every other hole, and costs the
        track its own width and clearance would take;
      * the run ends at the first point reached that lies inside a fill of the island's on its layer, the four points
        round it inside too (a segment that ends in a fill joins it: kicad_exact_fill.exact_clusters) -- or at one of
        `joined` [(x, y, layer)], points of copper already joined to that piece: an earlier load's way (ways). Two
        loads of one island a millimetre apart each laid the same 12 mm to the fill, one run on top of the other.

    Returns {'tracks', 'vs'} (as _pass returns them), 'length' (mm), 'across' (mm of it over other nets' pours) -- or
    {'tracks': [], 'vs': [], 'why': the reason there is none}"""
    import heapq
    import numpy as np
    import shapely
    from PIL import Image, ImageDraw
    from shapely.geometry import LineString, Point, Polygon
    import rules as _rules
    from geometry_utils import via_on_layer
    from kicad_exact_fill import points_in_poly
    from kicad_parser import pad_drill_capsule
    from net_queries import pad_on_layer
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from board_rules import pad_ask
    from placement.reachability import outline_edges, rule_area_keepouts
    import route_bus as rb
    R = _rules.active()
    none = lambda why: {'tracks': [], 'vs': [], 'why': why}      # noqa: E731
    net, cu = pad.net_id, list(pcb.board_info.copper_layers)
    # (the track at the width the board's rules ask of its net, room made for it: route_bus.net_rule_width)
    tw_ = rb.net_rule_width(pcb, net, R.fan_track)
    h, clr, vsz, vdr, h2h = tw_ / 2, R.clearance, R.via_size, R.via_drill, R.hole_to_hole or 0.0
    EPS = 1e-6
    x0, y0, x1, y1 = box
    g = R.grid
    while max(x1 - x0, y1 - y0) / g > WAY_CELLS:
        g *= 2
    i0, i1 = int(math.ceil(x0 / g - 1e-9)), int(math.floor(x1 / g + 1e-9))
    j0, j1 = int(math.ceil(y0 / g - 1e-9)), int(math.floor(y1 / g + 1e-9))
    nx, ny = i1 - i0 + 1, j1 - j0 + 1
    if nx < 3 or ny < 3:
        return none('its box holds no points of the grid')
    X, Y = np.round((i0 + np.arange(nx)) * g, 9), np.round((j0 + np.arange(ny)) * g, 9)
    line = lambda a, b: Point(a) if tuple(a) == tuple(b) else LineString([tuple(a), tuple(b)])      # noqa: E731

    # ---- the walls: per layer (a shape, its reach) -- a track's centre keeps the reach and its own half width off
    # the shape; and every drilled hole (a shape, its radius), whoever's
    walls, holes, no_via = [[] for _ in cu], [], []
    for s in pcb.segments:
        if s.net_id != net and s.layer in cu:
            walls[cu.index(s.layer)].append((line((s.start_x, s.start_y), (s.end_x, s.end_y)), s.width / 2 + clr))
    for v in pcb.vias:
        holes.append((Point(v.x, v.y), v.drill / 2))
        if v.net_id != net:
            for k, L in enumerate(cu):
                if via_on_layer(v, L):
                    walls[k].append((Point(v.x, v.y), v.size / 2 + clr))
    for fp in pcb.footprints.values():
        for p in fp.pads:
            npth = getattr(p, 'pad_type', '') == 'np_thru_hole'
            if (p.drill or 0) > 0:
                a_, b_, r_ = pad_drill_capsule(p)
                holes.append((line(a_, b_), r_))
                if npth:
                    for k in range(len(cu)):
                        walls[k].append((line(a_, b_), r_ + clr))
            if npth or p.net_id == net:
                continue
            shp, r_ = _pad_shape(p)
            for k, L in enumerate(cu):
                if pad_on_layer(p, L):
                    walls[k].append((shp, r_ + max(clr, pad_ask(p, L))))
    for a_, b_ in outline_edges(pcb):
        for k in range(len(cu)):
            walls[k].append((line(a_, b_), R.edge_clearance or clr))
    for k, L in enumerate(cu):
        for poly, cuts, tracks_ok, vias_ok in rule_area_keepouts(pcb, L):
            shp = Polygon(poly, cuts)
            shp = shp if shp.is_valid else shp.buffer(0)
            if not tracks_ok:
                walls[k].append((shp, clr))
            if not vias_ok:
                no_via.append(shp)

    def window(shp, reach):
        """the grid points within `reach` of the shape's box: (their slices, their points), None where none"""
        bx0, by0, bx1, by1 = shp.bounds
        a0, a1 = max(0, int(math.floor((bx0 - reach) / g)) - i0), min(nx, int(math.ceil((bx1 + reach) / g)) - i0 + 1)
        b0, b1 = max(0, int(math.floor((by0 - reach) / g)) - j0), min(ny, int(math.ceil((by1 + reach) / g)) - j0 + 1)
        if a0 >= a1 or b0 >= b1:
            return None
        xs, ys = np.meshgrid(X[a0:a1], Y[b0:b1])
        return (slice(b0, b1), slice(a0, a1)), shapely.points(xs, ys)

    # ---- each point's room on each layer: its distance to the nearest wall less the wall's reach, read no further
    # than a track and a via need it
    far = max(h, vsz / 2) + 2 * g
    D = np.full((len(cu), ny, nx), far)
    for k in range(len(cu)):
        for shp, c in walls[k]:
            w_ = window(shp, c + far)
            if w_ is not None:
                D[k][w_[0]] = np.minimum(D[k][w_[0]], shapely.distance(w_[1], shp) - c)
    via_ok = (D >= vsz / 2 - EPS).all(axis=0)
    for shp, r_ in holes:
        w_ = window(shp, r_ + vdr / 2 + h2h)
        if w_ is not None:
            via_ok[w_[0]] &= shapely.distance(w_[1], shp) >= r_ + vdr / 2 + h2h - EPS
    for shp in no_via:
        w_ = window(shp, vsz / 2)
        if w_ is not None:
            via_ok[w_[0]] &= shapely.distance(w_[1], shp) >= vsz / 2 - EPS

    # ---- where the run may end
    xs, ys = np.meshgrid(X, Y)
    tgt = np.zeros((len(cu), ny, nx), dtype=bool)
    for L, P in fills:
        if L not in cu or len(P) < 3:
            continue
        m = points_in_poly(xs.ravel(), ys.ravel(), [tuple(q[:2]) for q in P]).reshape(ny, nx)
        deep = m.copy()
        deep[1:, :] &= m[:-1, :]
        deep[:-1, :] &= m[1:, :]
        deep[:, 1:] &= m[:, :-1]
        deep[:, :-1] &= m[:, 1:]
        deep[0, :] = deep[-1, :] = deep[:, 0] = deep[:, -1] = False
        tgt[cu.index(L)] |= deep
    tgt &= D >= h - EPS
    ends = [(float(x), float(y), cu.index(L)) for x, y, L in joined if L in cu and x0 <= x <= x1 and y0 <= y <= y1]
    if not tgt.any() and not ends:
        return none('no point of the grid inside its island\'s fill in its box has room for the track'
                    if fills else 'none of its island\'s fill lies in its box')

    # ---- the other nets' pours, a point over one marked: a step that ends on such a point counts its length ACROSS,
    # and a run's length across is compared before its length
    over = np.zeros((len(cu), ny, nx), dtype=bool)
    for L, P in pours:
        if L not in cu or len(P) < 3 or max(q[0] for q in P) < x0 or min(q[0] for q in P) > x1 \
                or max(q[1] for q in P) < y0 or min(q[1] for q in P) > y1:
            continue
        im = Image.new('1', (nx, ny), 0)
        ImageDraw.Draw(im).polygon([((q[0] - float(X[0])) / g, (q[1] - float(Y[0])) / g) for q in P], fill=1)
        over[cu.index(L)] |= np.array(im, dtype=bool)
    overl = over.tolist()
    ACROSS = 10 ** 12                    # (a length across, in a cost counted in nm: past any length in the box)

    # ---- the search. A state is (layer, point): a grid point j * nx + i, or past them a POST -- the load's pad, a via
    # of its net, a joined point to end at -- which need stand on no grid point and is joined to the grid points at
    # the corners of its cell
    trees = [shapely.STRtree([s_ for s_, _c in walls[k]]) if walls[k] else None for k in range(len(cu))]
    reach = [max((c for _s, c in walls[k]), default=0.0) + h for k in range(len(cu))]
    seen = {}

    def clear(k, a, b):
        """whether a track from a to b on layer k keeps its clearance -- the segment measured against each wall"""
        key = (k, a, b) if a <= b else (k, b, a)
        ok = seen.get(key)
        if ok is None:
            ln, m = line(a, b), reach[k]
            near = () if trees[k] is None else trees[k].query(shapely.box(
                min(a[0], b[0]) - m, min(a[1], b[1]) - m, max(a[0], b[0]) + m, max(a[1], b[1]) + m))
            ok = seen[key] = all(ln.distance(walls[k][q][0]) >= walls[k][q][1] + h - EPS for q in near)
        return ok
    NL = nx * ny
    Dl = D.tolist()
    xy = lambda n: (float(X[n % nx]), float(Y[n // nx])) if n < NL else posts[n - NL][0]      # noqa: E731
    posts = [((pad.global_x, pad.global_y), {k for k, L in enumerate(cu) if pad_on_layer(pad, L)})]
    posts += [((v.x, v.y), {k for k, L in enumerate(cu) if via_on_layer(v, L)}) for v in pcb.vias
              if v.net_id == net and x0 <= v.x <= x1 and y0 <= v.y <= y1]
    last = NL + len(posts)                                    # (the posts from here on are where the run may end)
    posts += [((x, y), {k}) for x, y, k in ends]
    corner, beside_ = {}, collections.defaultdict(list)       # post -> its grid points; grid point -> its posts
    for q, ((px, py), _ks) in enumerate(posts):
        fi, fj = px / g - i0, py / g - j0
        ii = sorted({int(math.floor(fi + 1e-9)), int(math.ceil(fi - 1e-9))})
        jj = sorted({int(math.floor(fj + 1e-9)), int(math.ceil(fj - 1e-9))})
        corner[q] = [j * nx + i for j in jj for i in ii if 0 <= i < nx and 0 <= j < ny]
        for n in corner[q]:
            beside_[n].append(q)
    nm_ = lambda v: int(round(v * 1e6))      # noqa: E731
    STEP = [(1, 0, nm_(g)), (1, 1, nm_(g * math.sqrt(2))), (0, 1, nm_(g)), (-1, 1, nm_(g * math.sqrt(2))),
            (-1, 0, nm_(g)), (-1, -1, nm_(g * math.sqrt(2))), (0, -1, nm_(g)), (1, -1, nm_(g * math.sqrt(2)))]
    VIA = nm_(vsz + 2 * clr)
    best, prev, heap, seq, end = {}, {}, [], 0, None
    for k in sorted(posts[0][1]):
        best[(k, NL)] = (0, 0)
        heap.append((0, 0, 0, k, NL, -1))

    def push(cost, bends, k, n, d, frm):
        nonlocal seq
        if (cost, bends) < best.get((k, n), (float('inf'), 0)):
            best[(k, n)], prev[(k, n)] = (cost, bends), frm
            seq += 1
            heapq.heappush(heap, (cost, bends, seq, k, n, d))
    while heap:
        cost, bends, _q, k, n, d = heapq.heappop(heap)
        if (cost, bends) != best.get((k, n)):
            continue
        if n >= last:
            end = (k, n)
            break
        if n >= NL:
            # (a post: on to the grid points round it by a measured stub, and to its other layers)
            pt, ks = posts[n - NL]
            for m in corner[n - NL]:
                if Dl[k][m // nx][m % nx] >= h - EPS and (xy(m) == pt or clear(k, pt, xy(m))):
                    push(cost + nm_(math.hypot(pt[0] - xy(m)[0], pt[1] - xy(m)[1])), bends, k, m, -1, (k, n))
            for k2 in ks:
                if k2 != k and (n > NL or (pad.drill or 0) > 0):
                    push(cost, bends, k2, n, -1, (k, n))
            continue
        i, j = n % nx, n // nx
        if tgt[k, j, i]:
            end = (k, n)
            break
        da, a = Dl[k][j][i], xy(n)
        for d2, (di, dj, ln) in enumerate(STEP):
            i2, j2 = i + di, j + dj
            if not (0 <= i2 < nx and 0 <= j2 < ny):
                continue
            db = Dl[k][j2][i2]
            if db < h - EPS:
                continue
            # (the room at a segment's two ends proves the segment where their sum covers its length: room falls by
            # no more than the distance moved)
            if da + db >= 2 * h + ln * 1e-6 or clear(k, a, xy(j2 * nx + i2)):
                push(cost + ln + (ACROSS * ln if overl[k][j2][i2] else 0), bends + (d >= 0 and d2 != d), k,
                     j2 * nx + i2, d2, (k, n))
        for q in beside_.get(n, ()):
            pt, ks = posts[q]
            if k in ks and (pt == a or clear(k, a, pt)):
                push(cost + nm_(math.hypot(pt[0] - a[0], pt[1] - a[1])), bends, k, NL + q, -1, (k, n))
        if via_ok[j, i]:
            for k2 in range(len(cu)):
                if k2 != k and Dl[k2][j][i] >= h - EPS:
                    push(cost + VIA, bends, k2, n, -1, (k, n))
    if end is None:
        return none(f'no way in its box at track {tw_:g} via {vsz}/{vdr} clearance {clr}: of '
                    f'{int(tgt.sum()) + len(ends)} point(s) to end at the search from the pad reached none '
                    f'({len(best)} point(s) reached on {len({k for k, _n in best})} layer(s))')

    # ---- the run as copper: the states back to the pad, each stretch on one layer a track -- steps in one line
    # merged -- and a via where the layer changes on a grid point
    path = [end]
    while path[-1] in prev:
        path.append(prev[path[-1]])
    path.reverse()
    r6 = lambda p: (round(p[0], 6), round(p[1], 6))      # noqa: E731
    tracks, vs = [], []
    for (ka, na), (kb, nb) in zip(path, path[1:]):
        a, b = r6(xy(na)), r6(xy(nb))
        if ka != kb:
            if na < NL:
                vs.append({'x': a[0], 'y': a[1], 'size': vsz, 'drill': vdr, 'layers': [cu[0], cu[-1]], 'net_id': net})
            continue
        if a == b:
            continue
        t = tracks[-1] if tracks and tracks[-1]['layer'] == cu[ka] and tracks[-1]['end'] == a else None
        if t is not None:
            ux, uy = t['end'][0] - t['start'][0], t['end'][1] - t['start'][1]
            wx, wy = b[0] - a[0], b[1] - a[1]
            if abs(ux * wy - uy * wx) < 1e-9 and ux * wx + uy * wy > 0:
                t['end'] = b
                continue
        tracks.append({'start': a, 'end': b, 'width': tw_, 'layer': cu[ka], 'net_id': net})
    return {'tracks': tracks, 'vs': vs, 'length': round(best[end][0] % ACROSS * 1e-6, 4),
            'across': round(best[end][0] // ACROSS * 1e-6, 4), 'why': None}


def _pours(board):
    """{(net name, layer): [polygon]}: every pour of `board` as KiCad fills it (kicad_exact_fill.refill_islands_ex --
    the fill the grade reads, kept by the board's bytes, so a board just graded is not filled again); {} without
    KiCad"""
    import kicad_exact_fill as kf
    isl, _st = kf.refill_islands_ex(board)
    return isl or {}


def ways(board, loads):
    """each of `loads` [('REF.PAD', its box, its island's fill [(layer, polygon)])] given its way into its island (way)
    on `board` in place, one after another: a later load's search reads the earlier ones' copper, its own net's free
    to change layer at and any other's a wall, and every search the other nets' pours as the board came with them
    (_pours). Returns {'tracks', 'vs', 'segments', 'vias', 'laid': {'REF.PAD': mm}, 'across': {'REF.PAD': mm of its
    way over other nets' pours}, 'none': {'REF.PAD': why it has no way}}"""
    from kicad_parser import Segment, Via
    a = _load(board)
    filled = _pours(board)
    name = {i: n.name for i, n in a.nets.items()}
    across = {}
    tracks, vs, laid, none = [], [], {}, {}
    joined = collections.defaultdict(list)      # net -> the ends of the ways laid for it: joined to its island
    for key, box, fills in loads:
        ref, num = key.rsplit('.', 1)
        pad = next((p for p in a.footprints[ref].pads if p.pad_number == num), None) if ref in a.footprints else None
        got = way(a, pad, box, fills, joined[pad.net_id],
                  [(L, P) for (nm, L), ps in filled.items() if nm != name.get(pad.net_id) for P in ps]) \
            if pad is not None else {'why': 'no such pad on the board'}
        if got.get('why'):
            none[key] = got['why']
            continue
        laid[key], across[key] = got['length'], got['across']
        tracks += got['tracks']
        vs += got['vs']
        joined[pad.net_id] += [(q[0], q[1], t['layer']) for t in got['tracks'] for q in (t['start'], t['end'])]
        a.segments += [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'], t['layer'],
                               t['net_id']) for t in got['tracks']]
        a.vias += [Via(v['x'], v['y'], v['size'], v['drill'], list(v['layers']), v['net_id']) for v in got['vs']]
    relay(board, tracks, vs)
    return {'tracks': tracks, 'vs': vs, 'segments': len(tracks), 'vias': len(vs), 'laid': laid, 'across': across,
            'none': none}


def lay_after(board, arrays, log=None, packs=(), lanes=()):
    """THE SUPPLY PADS BENEATH THE ARRAYS TIED BY COPPER ONCE THE LANES ARE LAID, on `board` in place: every pad of
    another part on a poured net inside the pad box of one of `arrays` that no copper of its net joins (joined) --
    a pour of its own layer alone does. Beneath an array that pour is no tie: every via and lane cuts it, and what
    the later steps lay cuts it again. A decoupling capacitor's ground pad stood in a cell of other nets' vias with
    the back pour reaching it through a neck a fifth of a millimetre wide; the route step read it joined, laid
    nothing for it, routed a supply's stub across the neck, and its net shipped open -- the one net of the board.

    The pass is the chain's own (route.py on those pads' nets), on a copy of the board read WITHOUT the pours of its
    outer layers (those of a net poured on an inner layer too), every other net with copper protected, so it rips
    nothing and the lanes stand as laid; of what it lays, the pieces that reach one of those pads are kept. Returns
    {'pads': those pads, 'tied': the ones the kept copper reaches, 'segments', 'vias', 'tracks', 'vs', 'bare_nets': the
    nets whose outer pours the pass did not read for being a pack's rail, 'secs'} -- None with no such pad"""
    import time
    t0 = time.time()
    a = _load(board)
    poured = {z.net_id for z in (a.zones or []) if z.net_id}
    cu = list(a.board_info.copper_layers)
    inner = {z.net_id for z in (a.zones or []) if z.net_id and z.layer not in (cu[0], cu[-1])}
    pads = [p for p in beneath(a, set(arrays), poured & inner, ring=True) if not joined(a, p)]
    # ...AND THE RAIL PADS OF THE PACKS (`packs`: the parts a lane's net ends on beside its two arrays -- a termination
    # pack, a pull-up): each pad of theirs on a poured net that no copper of its net joins, wherever the pack stands
    # and on whatever layer its rail is poured. The lanes' own stubs come in at the pack's other pads, a third of a
    # millimetre from these: laid first by a later step, they stood round the rail pads and cut the rail's pour from
    # them, and the rail shipped open at the pack. Their rail's outer pour is not read either (bare_nets).
    seen = {id(p) for p in pads}
    rail = [p for r in sorted(set(packs)) if r in a.footprints for p in a.footprints[r].pads
            if p.net_id in poured and not p.drill and p.pad_type != 'np_thru_hole' and id(p) not in seen
            and not joined(a, p)]
    # ...AND THE PACKS' OWN STUBS (`lanes`: the names of the nets the lanes carry): a pad of a pack on a lane's net
    # that no copper of the net joins yet. Its last hop from the lane and the pack's rail side are laid in ONE pass,
    # planned together: the rail tied first stood across the stubs' ways in, the stubs first across the rail's.
    stub = [p for r in sorted(set(packs)) if r in a.footprints for p in a.footprints[r].pads
            if p.net_name in set(lanes) and not p.drill and p.pad_type != 'np_thru_hole' and not joined(a, p)]
    pads = pads + rail + stub
    if not pads:
        return None
    bare = {a.nets[p.net_id].name for p in rail}
    got = _pass(board, {a.nets[p.net_id].name for p in pads}, pads, (), bare_outer=True, bare_nets=bare,
                together=bool(stub))
    if not got['tied'] and got['exit'] and log:
        log(f'  supply ties: the pass ended with exit {got["exit"]} -- ({board[:-len(".kicad_pcb")]}.ties.log)')
    return dict(got, pads=pads, bare_nets=sorted(bare), secs=time.time() - t0)


def beneath_nets(pcb, arrays, skip=()):
    """THE NETS WHOSE WHOLE ROUTE LIES BENEATH AN ARRAY {net name: [its pads]}: a net with a ball on one of `arrays`
    -- no pour, none of `skip` (names) -- whose every other pad is a surface pad of another part on the far face,
    inside that array's box of pads: a test point under its ball, a calibration resistor on the back of a memory"""
    poured = {z.net_id for z in (pcb.zones or []) if z.net_id}
    out = {}
    for r in arrays:
        f = pcb.footprints.get(r)
        if f is None or not f.pads:
            continue
        x0, y0 = min(p.global_x for p in f.pads), min(p.global_y for p in f.pads)
        x1, y1 = max(p.global_x for p in f.pads), max(p.global_y for p in f.pads)
        for nid in sorted({p.net_id for p in f.pads if p.net_id and p.net_name and p.pad_type != 'np_thru_hole'}):
            net = pcb.nets.get(nid)
            if net is None or nid in poured or net.name in skip or net.name in out:
                continue
            rest = [q for q in net.pads if q.component_ref != r and q.pad_type != 'np_thru_hole']
            if rest and all(not q.drill and f.layer not in q.layers and '*.Cu' not in q.layers
                            and x0 <= q.global_x <= x1 and y0 <= q.global_y <= y1 for q in rest):
                out[net.name] = [q for q in net.pads if q.pad_type != 'np_thru_hole']
    return out


def lay_beneath(board, arrays, skip=(), log=None):
    """THE BALLS JOINED BENEATH THEIR ARRAY, on `board` in place, before the array is fanned out: each net of
    beneath_nets that is one ball and one pad under it joined whole, as a hand lays a test point under its ball -- a
    dog-bone and a millimetre of track: a stub to a via on one of the four sites round the ball (the fanout's own
    lattice), and a track on the far face from the via to the pad, a diagonal run and a straight one (eight_ways); a site off the pad
    before one in it. Fanned out as any signal's, such a ball's escape leads out to the array's edge on a layer of
    its own, away from the pad that stands under it; a ball beside it takes the site next to that pad, and no later
    step finds a way back in between the field's vias. The nets' joins are chosen together, the shortest that
    stand clear of one another and of the board's copper (the fanout plan's own model of it, braid.build_obstacles,
    and its gates). A ball joined carries copper, and the group's ends read it served
    (group_ends.served_balls). Returns {'nets': those joined, 'left': those not, 'segments', 'vias', 'secs'} --
    None with no such net"""
    import itertools
    import time
    import braid as te
    import copper_gates
    import eight_ways
    import rules as _rules
    t0 = time.time()
    a = _load(board)
    nets = beneath_nets(a, arrays, skip)
    if not nets:
        return None
    import route_bus as rb
    R = _rules.active()
    cl, vsz, vdr = R.clearance, R.via_size, R.via_drill
    layers = list(a.board_info.copper_layers)
    gates = copper_gates.Gates(a)
    ids = {n.name: i for i, n in a.nets.items()}
    cache, tws = {}, {}

    def tw(nid):
        """the net's track, at the width the board's rules ask of it (route_bus.net_rule_width): room made for it"""
        if nid not in tws:
            tws[nid] = rb.net_rule_width(a, nid, R.fan_track)
        return tws[nid]

    def obs(nid, layer):
        if (nid, layer) not in cache:
            cache[nid, layer] = te.build_obstacles(a, nid, {nid}, layer, margin=cl + tw(nid) / 2)
        return cache[nid, layer]

    def track_ok(nid, layer, p, q):
        return obs(nid, layer).seg_clear(p, q) and gates.track_ok(p, q, layer, tw(nid), nid, cl)

    def via_ok(nid, q):
        return gates.via_ok(q, vsz, nid, cl) and all(
            not (obs(nid, L).point_violation(q, pad=vsz / 2 - tw(nid) / 2) or [0])[0] for L in layers)

    def on_pad(p, q, grow=0.0):
        return abs(q[0] - p.global_x) <= p.size_x / 2 + grow and abs(q[1] - p.global_y) <= p.size_y / 2 + grow

    def joins(nid, ball, pad, half):
        """a ball's joins to its pad, the cheapest first: (cost, [tracks (a, b, layer)], the via's site)"""
        face = next(L for L in layers if L in ball.layers)
        far = next(L for L in layers if L in pad.layers)
        b, c = (ball.global_x, ball.global_y), (pad.global_x, pad.global_y)
        out = []
        for sx, sy in itertools.product((-half, half), repeat=2):
            q = (round(b[0] + sx, 4), round(b[1] + sy, 4))
            if not via_ok(nid, q) or not track_ok(nid, face, b, q):
                continue
            if on_pad(pad, q):
                out.append((math.hypot(sx, sy) + 1.0, [(b, q, face)], q))       # (a via in the pad: after the others)
                continue
            for mid in eight_ways.turn_of(q, c):
                legs = [(u, v, far) for u, v in ((q, mid), (mid, c)) if math.dist(u, v) > 1e-6]
                if all(track_ok(nid, far, u, v) for u, v, _L in legs):
                    out.append((math.hypot(sx, sy) + sum(math.hypot(v[0] - u[0], v[1] - u[1]) for u, v, _L in legs)
                                + (0.5 if on_pad(pad, q, vsz / 2) else 0.0), [(b, q, face)] + legs, q))
                    break
        return sorted(out, key=lambda o: (o[0], o[2]))

    def clash(o1, n1, o2, n2):
        """two nets' joins nearer than the board's rules let them stand, each track at its own net's width"""
        if math.hypot(o1[2][0] - o2[2][0], o1[2][1] - o2[2][1]) < max(vsz + cl, vdr + (R.hole_to_hole or 0.0)) - 1e-9:
            return True
        for x, y, ny in ((o1, o2, n2), (o2, o1, n1)):
            if any(_on(x[2], types.SimpleNamespace(start_x=u[0], start_y=u[1], end_x=v[0], end_y=v[1]),
                       vsz / 2 + cl + tw(ny) / 2 - 1e-9) for u, v, _L in y[1]):
                return True
        return any(L1 == L2 and _seg_gap(u1, v1, u2, v2) < (tw(n1) + tw(n2)) / 2 + cl - 1e-9
                   for u1, v1, L1 in o1[1] for u2, v2, L2 in o2[1])

    import types
    menu = {}
    for name, ps in sorted(nets.items()):
        balls = [q for q in ps if q.component_ref in arrays]
        rest = [q for q in ps if q.component_ref not in arrays]
        if len(balls) != 1 or len(rest) != 1:
            continue                        # (one ball and one pad under it: any other is fanned out as a signal)
        if joined(a, balls[0]) and joined(a, rest[0]):
            del nets[name]                  # (joined on this board already -- one that keeps an earlier lay's copper)
            continue
        f = a.footprints[balls[0].component_ref]
        xs = sorted({round(p.global_x, 4) for p in f.pads})
        ys = sorted({round(p.global_y, 4) for p in f.pads})
        gaps = [v - u for u, v in zip(xs, xs[1:])] + [v - u for u, v in zip(ys, ys[1:])]
        if not gaps:
            continue
        opts = joins(ids[name], balls[0], rest[0], min(gaps) / 2)
        if opts:
            menu[name] = opts
    # the joins chosen together: the most nets joined, then the least copper
    def reach(name):
        at = [q for o in menu[name] for q in [o[2], *(e for u, v, _L in o[1] for e in (u, v))]]
        r = max(vsz + cl, vdr + (R.hole_to_hole or 0.0), tw(ids[name]) + cl)
        return [f(q[k] for q in at) + s for f, s in ((min, -r), (max, r)) for k in (0, 1)]
    best = _chosen(menu, lambda n1, o1, n2, o2: clash(o1, ids[n1], o2, ids[n2]), {n: reach(n) for n in menu})
    tracks = [{'start': u, 'end': v, 'width': tw(ids[name]), 'layer': L, 'net_id': ids[name]}
              for name, o in best for u, v, L in o[1]]
    vs = [{'x': o[2][0], 'y': o[2][1], 'size': vsz, 'drill': vdr, 'layers': [layers[0], layers[-1]],
           'net_id': ids[name]} for name, o in best]
    relay(board, tracks, vs)
    done = sorted(name for name, _o in best)
    out = dict(nets=done, left=sorted(set(nets) - set(done)), segments=len(tracks), vias=len(vs),
               secs=time.time() - t0)
    if log:
        short = lambda n: n.split('/')[-1]      # noqa: E731
        log(f'  joined beneath their array: {len(done)} of {len(nets)} net(s) whose every other pad stands under it '
            f'on the far face ({", ".join(short(n) for n in done) or "none"}), {out["segments"]} tracks and '
            f'{out["vias"]} vias' + (f'; not joined, fanned out as any signal: {", ".join(short(n) for n in out["left"])}'
                                     if out['left'] else ''))
    return out


#: how many times a group of nets in each other's way is asked for its next at the most (_chosen): a count, not a clock
CHOICES = 200_000


def _chosen(menu, clash, box):
    """ONE OPTION OF EACH NET of `menu` {net: [its options, (cost, ..)]}, none of two nets in each other's way (`clash`(net, option, net, option)): the most
    nets, then the least cost -> [(net, option)]. `box` {net: x0, y0, x1, y1}: nets whose boxes do not meet are in nobody's way.

    Nets are in the way of their neighbours alone, so they fall into groups that are chosen each for itself, and within one a choice is given up as soon as the
    cheapest of what is left makes it no better than the best so far. (Every net against every other, a board with some forty of them had more ways than there are
    seconds: the step stood there until its hour was over)"""
    order = sorted(menu, key=lambda n: (len(menu[n]), n))
    foes, group = collections.defaultdict(set), {n: {n} for n in order}
    for k, n1 in enumerate(order):
        a0, b0, a1, b1 = box[n1]
        for n2 in order[k + 1:]:
            c0, d0, c1, d1 = box[n2]
            if a1 < c0 or c1 < a0 or b1 < d0 or d1 < b0:
                continue
            met = [(i, j) for i, o1 in enumerate(menu[n1]) for j, o2 in enumerate(menu[n2]) if clash(n1, o1, n2, o2)]
            for i, j in met:
                foes[n1, i].add((n2, j))
                foes[n2, j].add((n1, i))
            if met and group[n1] is not group[n2]:
                group[n1] |= group[n2]
                for n in group[n2]:
                    group[n] = group[n1]
    out = {}
    for its in {id(g): [n for n in order if n in g] for g in group.values()}.values():
        rest = [0.0]                        # (the cheapest of each net from the k-th on, together)
        for n in reversed(its):
            rest.append(rest[-1] + min(o[0] for o in menu[n]))
        rest.reverse()
        best, asked = [{}, math.inf], [0]

        def choose(k, got, cost):
            if (len(got), -cost) > (len(best[0]), -best[1]):
                best[0], best[1] = dict(got), cost
            left = len(its) - k
            asked[0] += 1
            if not left or asked[0] > CHOICES or (len(got) + left, -cost - rest[k]) <= (len(best[0]), -best[1]):
                return
            for i, o in enumerate(menu[its[k]]):
                if not any((n, got[n]) in foes[its[k], i] for n in got):
                    choose(k + 1, {**got, its[k]: i}, cost + o[0])
            choose(k + 1, got, cost)
        choose(0, {}, 0.0)
        out.update(best[0])
    return [(n, menu[n][out[n]]) for n in order if n in out]


def rails_before(pcb, parts, lanes, first=(), searched=()):
    """the pads lay_rails ties: of each PACK -- a part none of `parts` with a pad on one of `lanes` (net names): a
    pull, a termination, a series part a bus's lane ends on, as route_bus._packs reads them -- each surface pad on a
    net poured on none of the pad's own layers (it reaches its pour by a via and nothing else), with another pad,
    that no copper of its net joins yet (joined); and of the pads `first` ['REF.PAD'] -- those a lay before this
    one taught: the poured nets' pads of a pocket its lanes left with fewer ways out than pads (pocket_ways,
    route_bus._pocket_ties) -- each that is such a pad too, whatever its part. Of the packs' none that stands in one of `searched`
    [(x0, y0, x1, y1)], the ground of the lattices the ends are searched on: there the pad is a party of the search, which finds it a
    way with the lanes and the parts' own pins about. Its via laid here, by the copper alone, stood before a pin of the part on the
    board's other side and left that pin no way out"""
    poured = collections.defaultdict(set)
    for z in pcb.zones or ():
        if z.net_id:
            poured[z.net_id].add(z.layer)
    lanes = set(lanes)
    packs = {p.component_ref for f in pcb.footprints.values() for p in f.pads if p.net_name in lanes} - set(parts)

    def rail(p):
        n = p.net_id
        return bool(n) and p.net_name not in lanes and bool(poured.get(n)) and not p.drill \
            and p.pad_type != 'np_thru_hole' and '*.Cu' not in p.layers and not poured[n] & set(p.layers) \
            and len(pcb.nets[n].pads) >= 2 and not joined(pcb, p)
    inside = lambda p: any(x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1 for x0, y0, x1, y1 in searched)      # noqa: E731
    got = [p for r in sorted(packs) for p in pcb.footprints[r].pads if rail(p) and not inside(p)]
    seen = {id(p) for p in got}
    for key in sorted(set(first)):
        r, _dot, num = key.rpartition('.')
        f = pcb.footprints.get(r)
        got += [p for p in (f.pads if f is not None and r not in parts else ())
                if str(p.pad_number) == num and id(p) not in seen and rail(p)]
    return got


def lay_rails(board, parts, lanes, log=None, first=(), searched=()):
    """THE PACKS' RAIL PADS TIED BEFORE THE LANES, on `board` in place: each pad of rails_before -- a pull-up's supply
    pad, its rail poured on an inner layer alone -- given a dog-bone: a track on its own layer from the pad to a via of
    its net beside it, the via standing on its rail's pour. Tied after the lanes (lay_after), it was too late: a pull
    beside a destination's pins has the lanes running to those pins round it on every layer, and its rail pad had no
    via place left -- the pass then tied two such pads to EACH OTHER, an island no pour reached, and the rail shipped
    open at both. Laid here, the via is the board's copper to the ends and to every bus's lanes, which go round it,
    and it is handed on with the board.
    ...AND THE PADS A LAY BEFORE THIS ONE TAUGHT (`first` ['REF.PAD'], rails_before): the poured nets' pads of a
    pocket the lanes left over-full -- a row of capacitors in one strip of their layer, the lanes of every other
    layer under the row: with the lanes laid no via of theirs had a place within the strip at any rung, and tied
    here each has the place beside its pad.

    A via site is tried round the pad, nearest first and away from the part's other pads first: clear of every other
    net's copper on every layer (braid.build_obstacles), of the board's gates (copper_gates), of every other hole by
    the hole-to-hole floor, and inside a pour of its net. The sites are chosen pad by pad, the pad with the fewest
    first, each clear of those chosen before it. `searched`: rails_before's, or board -> it. Returns {'pads', 'tied': [REF.PAD], 'left': [REF.PAD], 'segments',
    'vias', 'secs'} -- None with no such pad"""
    import time
    import types
    import braid as te
    import copper_gates
    import eight_ways
    import rules as _rules
    from shapely.geometry import Point, Polygon
    t0 = time.time()
    a = _load(board)
    pads = rails_before(a, parts, lanes, first, searched(a) if callable(searched) else searched)
    if not pads:
        return None
    import route_bus as rb
    R = _rules.active()
    cl, vsz, vdr = R.clearance, R.via_size, R.via_drill
    tws = {}

    def tw(nid):
        """the net's track, at the width the board's rules ask of it (route_bus.net_rule_width): room made for it"""
        if nid not in tws:
            tws[nid] = rb.net_rule_width(a, nid, R.fan_track)
        return tws[nid]
    h2h = R.hole_to_hole or 0.0
    layers = list(a.board_info.copper_layers)
    gates = copper_gates.Gates(a)
    pours = collections.defaultdict(list)
    for z in a.zones or ():
        if z.net_id and len(z.polygon or ()) >= 3:
            g = Polygon(z.polygon)
            pours[z.net_id].append(g if g.is_valid else g.buffer(0))
    holes = [(v.x, v.y, v.drill or 0.0) for v in a.vias] + \
        [(q.hole_x if q.hole_x is not None else q.global_x, q.hole_y if q.hole_y is not None else q.global_y, q.drill)
         for f in a.footprints.values() for q in f.pads if (q.drill or 0) > 0]
    cache = {}

    def obs(nid, layer):
        if (nid, layer) not in cache:
            cache[nid, layer] = te.build_obstacles(a, nid, {nid}, layer, margin=cl + tw(nid) / 2)
        return cache[nid, layer]

    def via_ok(nid, q):
        if not any(g.buffer(-vsz / 2).contains(Point(q)) for g in pours.get(nid, ())):
            return False
        if any(math.hypot(q[0] - x, q[1] - y) < (vdr + d) / 2 + h2h - 1e-9 for x, y, d in holes):
            return False
        return gates.via_ok(q, vsz, nid, cl) and all(
            not (obs(nid, L).point_violation(q, pad=vsz / 2 - tw(nid) / 2) or [0])[0] for L in layers)

    def menu(p):
        """the pad's dog-bones, the cheapest first: (cost, [(a, b, layer)], the via's site): a track of a diagonal run and a straight one (eight_ways)"""
        nid, L = p.net_id, next(L_ for L_ in layers if L_ in p.layers)
        c = (p.global_x, p.global_y)
        rest = [q for q in a.footprints[p.component_ref].pads if q is not p]
        ox, oy = (c[0] - sum(q.global_x for q in rest) / len(rest), c[1] - sum(q.global_y for q in rest) / len(rest)) \
            if rest else (1.0, 0.0)
        o = math.atan2(oy, ox) if math.hypot(ox, oy) > 1e-9 else 0.0
        out = []
        for k in range(16):
            t = o + k * math.pi / 8
            dx, dy = math.cos(t), math.sin(t)
            # (the via's rim off the pad: its centre past the pad's edge along the heading by half a via)
            edge = min(p.size_x / 2 / abs(dx) if abs(dx) > 1e-9 else math.inf,
                       p.size_y / 2 / abs(dy) if abs(dy) > 1e-9 else math.inf)
            for i in range(13):
                d = edge + vsz / 2 + 0.05 * i
                q = (round(c[0] + dx * d, 4), round(c[1] + dy * d, 4))
                if not via_ok(nid, q):
                    continue
                legs = next((its for v in eight_ways.turn_of(c, q) for its in ([(a_, b_, L) for a_, b_ in ((c, v), (v, q)) if math.dist(a_, b_) > 1e-6],)
                             if all(obs(nid, L).seg_clear(a_, b_) and gates.track_ok(a_, b_, L, tw(nid), nid, cl) for a_, b_, _L in its)), None)
                if legs is not None:
                    out.append((d + 0.1 * min(k, 16 - k), legs, q))
                    break
        return sorted(out, key=lambda o_: (o_[0], o_[2]))

    def clash(o1, n1, o2, n2):
        """two dog-bones nearer than the board's rules let them stand"""
        if math.hypot(o1[2][0] - o2[2][0], o1[2][1] - o2[2][1]) < max(vdr + h2h, 0.0 if n1 == n2 else vsz + cl) - 1e-9:
            return True
        if n1 == n2:
            return False
        for x, y, ny in ((o1, o2, n2), (o2, o1, n1)):
            if any(_on(x[2], types.SimpleNamespace(start_x=u[0], start_y=u[1], end_x=v[0], end_y=v[1]),
                       vsz / 2 + cl + tw(ny) / 2 - 1e-9) for u, v, _L in y[1]):
                return True
        return any(L1 == L2 and _seg_gap(u1, v1, u2, v2) < (tw(n1) + tw(n2)) / 2 + cl - 1e-9
                   for u1, v1, L1 in o1[1] for u2, v2, L2 in o2[1])

    menus = {id(p): menu(p) for p in pads}
    got = []
    for p in sorted(pads, key=lambda p_: (len(menus[id(p_)]), p_.component_ref, p_.pad_number)):
        o = next((o for o in menus[id(p)] if not any(clash(o, p.net_id, o2, n2) for o2, n2, _p in got)), None)
        if o is not None:
            got.append((o, p.net_id, p))
    tracks = [{'start': u, 'end': v, 'width': tw(n), 'layer': L, 'net_id': n} for o, n, _p in got for u, v, L in o[1]]
    vs = [{'x': o[2][0], 'y': o[2][1], 'size': vsz, 'drill': vdr, 'layers': [layers[0], layers[-1]], 'net_id': n}
          for o, n, _p in got]
    relay(board, tracks, vs)
    name = lambda p_: f'{p_.component_ref}.{p_.pad_number}'      # noqa: E731
    tied = sorted(name(p_) for _o, _n, p_ in got)
    out = dict(pads=pads, tied=tied, left=sorted(set(map(name, pads)) - set(tied)), segments=len(tracks),
               vias=len(vs), secs=time.time() - t0)
    if log:
        log(f'  the packs\' rail pads tied before the lanes: {len(tied)} of {len(pads)} (a via of its rail beside each, '
            f'its pour an inner layer\'s alone): {", ".join(tied) or "none"}'
            + (f'; no via place: {", ".join(out["left"])}' if out['left'] else '') + f' ({out["secs"]:.1f} s)')
        taught = sorted(set(first) & set(map(name, pads)))
        if taught:
            log(f'  ...of them the pads of the pockets the lay before left with fewer ways out than pads: '
                f'{", ".join(k_ + (" (tied)" if k_ in tied else " (no via place)") for k_ in taught)}')
    return out


def lay(field, parts, wayouts=(), log=None, ways=()):
    """the pads beneath `parts` (the group's: its arrays and every bus's destinations) on a poured net tied on the
    board `field`, in place. `wayouts` [{'start', 'end', 'width', 'layer', 'net_id'}]: the lanes' ways out, laid on
    the copy the pass works on -- and `ways`, the same of the arrays' other escapes: laid there too, a tie stands in
    no escape's mouth (a part's fan is its lanes' exits' alone). Returns {'pads': the pads beneath, 'tied': those the kept copper reaches, 'segments',
    'vias': the kept copper's counts, 'tracks', 'vs': the copper itself, 'strayed': the pieces not kept, 'secs'} --
    None with no pad beneath on a poured net"""
    import time
    t0 = time.time()
    a = _load(field)
    poured = {z.net_id for z in (a.zones or []) if z.net_id}
    pads = beneath(a, set(parts), poured)
    # ...AND THE PADS BESIDE THE PARTS (beside, TIE_BESIDE): a decoupling capacitor a millimetre outside an array's
    # last row stands where the lanes leave it. Left to the route step, two such ground pads had a lane over them on
    # every layer a via needs, and their net shipped open; tied here, each by copper that stays near its own pad
    # (TIE_NEAR), the lanes are planned round the one via.
    near = beside(a, set(parts), poured, TIE_BESIDE)
    if not pads and not near:
        return None
    # (...and a tie stays in its part's FAN: led out past the exits and round them, one ran 2.7 mm outside an array
    # on an inner layer, half way round it, across where the lanes of two faces leave)
    # (...and on the OUTER layers: a tie is a stub on its pad's face and a via. A rail with no pour beneath the part
    # was run pad to pad on an inner layer along an array's edge, and the lanes leaving that face could not be laid)
    # (...and the pass reads the field WITHOUT its outer layers' pours, as lay_after does: the field's back pour reaches
    # a pad beneath an array from every side, the pass read the pad joined and laid nothing, and the lanes then cut
    # the pour from it -- with no way left to it once they stood)
    box = fans(a, set(parts), wayouts) + [(p.global_x - TIE_NEAR, p.global_y - TIE_NEAR, p.global_x + TIE_NEAR,
                                          p.global_y + TIE_NEAR) for p in near]
    got = _pass(field, {a.nets[p.net_id].name for p in pads + near}, pads + near, list(wayouts) + list(ways),
                within=box, outer=True, bare_outer=True)
    if not got['tied'] and got['exit'] and log:
        log(f'  field ties: the pass ended with exit {got["exit"]} -- ({field[:-len(".kicad_pcb")]}.ties.log)')
    return dict(got, pads=pads + near, secs=time.time() - t0)
