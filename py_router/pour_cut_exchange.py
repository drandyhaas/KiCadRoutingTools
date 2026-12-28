"""A PIECE OF A POUR'S NET CUT OFF BY OTHER NETS' ROUTES OF THIS RUN, joined by a NECK through the ring of them: a
transaction.

Routes of this run that pass round a few pads of a poured net leave them on a piece of their own: the fill, cleared
round each track, has no way out between them, and KiCad reports the net unconnected. The plane finalize's oracle then
looks for a strap across the cut (kicad_oracle.oracle_reconnect); but a strap is a track of the pour's net through the
same ring, and the routes stand in it.

The piece needs no pad joined: it needs ONE GAP in the ring, wide enough for one track. So
  1. the neck is asked for first: the cheapest way from the piece to the rest of its net over the ground of the routes
     that may move, each of which it crosses at the price of laying it again (net_rescue's search and prices): over free
     ground first, then over one route, then two. It is a track at the run's width and runs FROM COPPER TO COPPER: ended
     in the pour, it would be gone round at its end by the routes laid again. What may move is this run's copper of the
     nets protected_nets.exchange_refusal lifts (movable_copper), never copper the step was handed, nor locked or held
     copper, nor the taps of another pour.
  2. the routes it crosses are laid again round it, TOGETHER, in a box about it (box_plan): the neck is a wall to them as
     any track is. Where one of them is left with no way, the routes in ITS way are laid again with it. The least is
     tried first: every neck with the routes it crosses alone, in a small box and then in a larger one, before any with
     more; a neck asked for later is dearer over the routes the ones before it crossed.
  3. KICAD DECIDES (kicad_oracle.kicad_unconnected, its own refill): kept is what leaves fewer links of the pour's net
     missing and no more of any other net's. Where as many are missing, a route laid again has cut off another place: that
     is given a neck in turn, and the two are kept as one or not at all.
Before, the route with the most copper along the piece was moved alone, and the whole ground then joined held as a wall
to it: on a board as full as its two layers hold, no route had a way round that much ground, and most had none alone.

It runs only when the oracle leaves links on a poured net, so a board the oracle completes pays nothing. The board file
is edited in place, as the oracle edits it, and the copper taken and laid is returned in the oracle's own keys
(new_segments / new_vias / removed_segments / removed_vias, on the caller's net ids) so the GUI merges it the way it
merges the oracle's."""
from __future__ import annotations

import contextlib
import io
import math
import os
import shutil
import tempfile
import time
from collections import Counter
from dataclasses import replace

NECKS = 4                  # ways for a neck asked of a piece
BOX_MM = (5.0, 12.0)       # the boxes routes are laid again in: this far past the neck and them
MORE = 2                   # ...with the routes a neck crosses, where one of them is left with no way, those in ITS way: so
                           # often
DEEPER = 1                 # (where a route laid again cuts off another place, so often its neck is asked for in turn)
DEEP_MM = 0.2              # a neck begins and ends on copper, or on fill this far inside its edge: the rest of the
                           # fill may go with the routes laid again
PIECES = 4                 # pieces of a net tried
DEARER = 4                 # a route a neck crossed in vain costs the next so many times more


def _seg_key(s):
    a = (round(s.start_x, 3), round(s.start_y, 3))
    b = (round(s.end_x, 3), round(s.end_y, 3))
    return (s.layer, min(a, b), max(a, b))


def _via_key(v):
    return (round(v.x, 3), round(v.y, 3))


def movable_copper(pcb_data, results) -> dict:
    """{net name: (segment keys, via keys)}: the copper of `results` (this run's) a transaction may move -- not copper
    the step was handed (rip_up_reroute.mark_input_copper), not locked or held copper, and only of the nets
    protected_nets.exchange_refusal lifts."""
    from kicad_parser import is_immutable_copper
    from protected_nets import exchange_refusal
    mark = getattr(pcb_data, '_input_copper', None)
    handed = mark[0] if mark else frozenset()
    out, refused = {}, {}
    for r in results or ():
        for o in list(r.get('new_segments') or ()) + list(r.get('new_vias') or ()):
            nid = getattr(o, 'net_id', None)
            if not nid or id(o) in handed or is_immutable_copper(o) or nid not in pcb_data.nets:
                continue
            if nid not in refused:
                refused[nid] = bool(exchange_refusal(pcb_data, nid))
            if refused[nid]:
                continue
            segs, vias = out.setdefault(pcb_data.nets[nid].name, (set(), set()))
            if hasattr(o, 'start_x'):
                segs.add(_seg_key(o))
            else:
                vias.add(_via_key(o))
    if mark:
        # (the file is read by key: a key the step was handed stays, whichever object carries it now)
        for o in tuple(mark[1]) + tuple(mark[2]):
            nm = pcb_data.nets[o.net_id].name if o.net_id in pcb_data.nets else None
            if nm in out:
                out[nm][0 if hasattr(o, 'start_x') else 1].discard(
                    _seg_key(o) if hasattr(o, 'start_x') else _via_key(o))
    return {n: sv for n, sv in out.items() if sv[0] or sv[1]}


def _quiet(fn, *a, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **kw)


def _clusters(pcb, net_id, islands):
    """KiCad-truth clusters of the net that hold a pad (kicad_exact_fill.exact_clusters), largest first by pads."""
    from kicad_exact_fill import exact_clusters
    cl = [c for c in _quiet(exact_clusters, pcb, net_id, islands) if c.get('has_pads')]
    return sorted(cl, key=lambda c: -len(c.get('pads') or ()))


def _net_islands(isl, name):
    return [(layer, poly) for (n, layer), polys in (isl or {}).items() if n == name for poly in polys]


def _stage(board_file, tmpdir, content):
    """`content` written as a board in `tmpdir` with `board_file`'s siblings -> its path"""
    stem = os.path.splitext(os.path.basename(board_file))[0]
    dst = os.path.join(tmpdir, stem + '.kicad_pcb')
    with open(dst, 'w', encoding='utf-8') as f:
        f.write(content)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = os.path.splitext(board_file)[0] + ext
        if os.path.exists(src):
            shutil.copyfile(src, os.path.join(tmpdir, stem + ext))
    return dst


def _links(board_file, project_from):
    """{net name: the links KiCad's own check finds missing} on the board, its pours refilled; None with no answer"""
    from kicad_oracle import find_kicad_cli, kicad_unconnected
    cli = find_kicad_cli()
    links = _quiet(kicad_unconnected, board_file, cli, project_from=project_from) if cli else None
    return None if links is None else Counter(lk[0] for lk in links)


def _bump(pcb):
    pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1


def _put(pcb, segments, vias):
    pcb.segments[:], pcb.vias[:] = segments, vias
    _bump(pcb)


def _line(s):
    from shapely.geometry import LineString
    return LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])


def _ends(clusters, islands, half, step, box=None):
    """where a neck may begin or end on the pieces `clusters`: [(x, y, layer)] of their pads, vias and track ends, and
    of their fill as deep inside its edge as DEEP_MM past a track of half width `half`, on a lattice of `step`; within
    `box` alone where one is given"""
    import numpy as np
    import shapely
    from shapely.geometry import Polygon
    out = []
    for c in clusters:
        out += [tuple(p) for p in c.get('copper_points') or ()]
        for k in (c.get('islands') or ()) if islands else ():
            layer, poly = islands[k]
            g = Polygon(poly).buffer(0).buffer(-(half + DEEP_MM)) if len(poly) >= 3 else None
            if g is not None and box is not None:
                g = g.intersection(shapely.box(*box))
            if g is None or g.is_empty:
                continue
            x0, y0, x1, y1 = g.bounds
            xs, ys = np.meshgrid(np.arange(math.ceil(x0 / step), math.floor(x1 / step) + 1) * step,
                                 np.arange(math.ceil(y0 / step), math.floor(y1 / step) + 1) * step, indexing='ij')
            ok = shapely.contains_xy(g, xs, ys)
            out += [(float(x), float(y), layer) for x, y in zip(xs[ok], ys[ok])]
    if box is not None:
        out = [p for p in out if box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]]
    return out


def _gap(a, b):
    """(distance, ax, ay, bx, by) of the two nearest points of `a` and `b`"""
    import numpy as np
    from scipy.spatial import cKDTree
    d, i = cKDTree(np.array([p[:2] for p in b])).query(np.array([p[:2] for p in a]))
    k = int(np.argmin(d))
    return (float(d[k]), *a[k][:2], *b[int(i[k])][:2])


def _way_over(pcb, nid, gap, cfg, ncl, may, dearer, **how):
    """THE CHEAPEST WAY for a gap of the net `nid` over ground the routes `may` (an item -> whether it may move) hold at a
    price, each net's `dearer` steps of DEARER times more -> (its tracks, its vias, the nets it cannot stand beside, its
    rung), or None. `how`: what else _attempt_edge is asked with"""
    from net_rescue import _attempt_edge
    from rip_restore import _conflict_sweep
    from rip_up_reroute import copper_alone
    _d, ax, ay, bx, by = gap
    m = BOX_MM[0]
    x0, y0, x1, y1 = min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m
    segs, vias = list(pcb.segments), list(pcb.vias)
    lift = {}
    for o in segs + vias:
        ex, ey = ((o.x, o.x), (o.y, o.y)) if hasattr(o, 'drill') else ((o.start_x, o.end_x), (o.start_y, o.end_y))
        if o.net_id != nid and max(ex) >= x0 and min(ex) <= x1 and max(ey) >= y0 and min(ey) <= y1 and may(o):
            lift.setdefault(o.net_id, []).append(o)
    off = {id(o) for copper in lift.values() for o in copper}
    _put(pcb, [s for s in segs if id(s) not in off], [v for v in vias if id(v) not in off])
    try:
        way, used = _quiet(_attempt_edge, pcb, nid, gap, cfg, ncl, fit_gap=True,
                           lifted=[(n, lift[n], DEARER ** dearer[n]) for n in sorted(lift)], **how)
    finally:
        _put(pcb, segs, vias)
    if way is None:
        return None
    laid = list(way['new_segments']), list(way.get('new_vias') or ())
    alone = copper_alone(pcb, *laid)
    # (a route the way passes at the clearance itself, which measures a rounding error under it, is not in its way)
    crossed = {n for n, copper in lift.items() for o in copper if _conflict_sweep(
        alone, used, set(), *(([], [o]) if hasattr(o, 'drill') else ([o], [])), tol=1e-6)}
    return (*laid, crossed, (nid, used, way))


def _same_way(a, b):
    """whether two ways of _way_over's are the same tracks and vias"""
    return all({key(o) for o in a[i]} == {key(o) for o in b[i]} for i, key in ((0, _seg_key), (1, _via_key)))


def _in_the_way(pcb, cfg, ncl, nid, nets, may):
    """the nets, `nets` aside, whose routes stand in the way of the net `nid`, which was laid again among `nets` and
    stands in parts: those its cheapest way over the others' ground crosses"""
    from net_rescue import _closest_pair, _main_component, _net_component_info
    _num, points, pads = _quiet(_net_component_info, pcb, nid)
    main = _main_component(pads)
    gaps = [(pair[0], cid, pair) for cid, pts in points.items() if cid != main and cid in pads
            for pair in (_closest_pair(points[main], pts),) if pair]
    if not gaps:
        return set()
    _d, cid, gap = min(gaps)
    got = _way_over(pcb, nid, gap, cfg, ncl, may, Counter(nets), island_points=points.island(cid))
    return got[2] - set(nets) if got else set()


def _whole_again(pcb, cfg, ncl, nets, box, goal, may, rungs):
    """the routes of `nets` laid again in `box` round what now stands there: planned together (box_plan), a net the plan
    leaves in more parts than `goal` joined by the rescue's search at the run's sizes -> the nets not as whole as they
    were: none, or those left when one of them had no way"""
    import routing_defaults as defaults
    from box_plan import draw_wide, replan_in_box
    from cleanup_pipeline import run_post_route_cleanup
    from net_rescue import _net_component_info, _rejoin_parts
    _quiet(replan_in_box, pcb, cfg, nets, box, ncl, may)
    own = cfg.grid_step > defaults.RESCUE_GRID_STEP + 1e-9      # (a finer grid to ask at the run's own sizes)
    left = [n for n in sorted(nets, key=lambda n: (len(pcb.nets[n].pads), n))
            if _quiet(_net_component_info, pcb, n)[0] > goal[n]]
    while left and _quiet(_rejoin_parts, pcb, left[0], cfg, ncl, goal[left[0]], rungs, run_sizes=own) <= goal[left[0]]:
        del left[0]
    if left:
        return left
    # (cleaned as the run cleans its own routes: what of their old copper leads nowhere any more goes, the plan's ways,
    # which come in steps of its grid, are straightened, and each joint is made one KiCad reads)
    ours = [{'net_id': n, 'net_name': pcb.nets[n].name, 'new_segments': [s for s in pcb.segments if s.net_id == n and may(s)],
             'new_vias': [v for v in pcb.vias if v.net_id == n and may(v)]} for n in sorted(nets)]
    _quiet(run_post_route_cleanup, ours, pcb, set(nets), cfg, phantom=False, smooth=True, keep_input_copper=True)
    _bump(pcb)
    _quiet(draw_wide, pcb, cfg, nets, may)
    return []


def _take_over(out, gone, new):
    """one repair's copper into the caller's lists: what an earlier repair of the same call laid is no copper of the board
    the caller has"""
    for what, laid, taken, key in (('segments', [o for o in new if not hasattr(o, 'drill')],
                                    [o for o in gone if not hasattr(o, 'drill')], _seg_key),
                                   ('vias', [o for o in new if hasattr(o, 'drill')],
                                    [o for o in gone if hasattr(o, 'drill')], _via_key)):
        at = lambda o: (o.net_id, key(o))                                                             # noqa: E731
        mine, off = {at(o) for o in out[f'new_{what}']}, {at(o) for o in taken}
        out[f'new_{what}'] = [o for o in out[f'new_{what}'] if at(o) not in off] + laid
        out[f'removed_{what}'] += [o for o in taken if at(o) not in mine]


class _Search:
    """THE NECK OF ONE PIECE of the net `pid`, looked for on the parsed board `pcb` (which every way out leaves as it was)"""

    def __init__(self, pcb, pid, cfg, thin, ncl, may, verdict, out):
        self.pcb, self.pid, self.cfg, self.thin, self.ncl, self.may = pcb, pid, cfg, thin, ncl, may
        self.verdict, self.out, self.necks_asked = verdict, out, 0
        self.first = list(pcb.segments), list(pcb.vias)
        self.was = {id(o) for o in self.first[0] + self.first[1]}

    def change(self):
        """(the items of the board as it was that are gone, those laid since)"""
        now = list(self.pcb.segments) + list(self.pcb.vias)
        on = {id(o) for o in now}
        return [o for o in self.first[0] + self.first[1] if id(o) not in on], [o for o in now if id(o) not in self.was]

    def join(self, piece, pieces, islands, deeper, rungs=()):
        """`piece` (one of `pieces`) given a neck and every route it takes ground from laid again -> (the verdict's
        answer, what the neck crosses, how many nets were laid again, the rungs of the ways found, the neck's length) with the
        board as they leave it, or None"""
        pcb, step, half = self.pcb, self.cfg.grid_step, self.thin.track_width / 2
        # (from copper to copper: a neck that ends in the fill is gone round at its end by the routes laid again. In the
        # fill only where the rest of the net has no copper near)
        a = _ends([piece], (), half, step)
        xs, ys = [p[0] for p in a], [p[1] for p in a]
        rest = [c for c in pieces if c is not piece]
        near_it = (min(xs) - BOX_MM[-1], min(ys) - BOX_MM[-1], max(xs) + BOX_MM[-1], max(ys) + BOX_MM[-1])
        b = _ends(rest, (), half, step, near_it) or _ends(rest, islands, half, step, near_it)
        if not b:
            return None
        gap, dearer, necks = _gap(a, b), Counter(), []      # (necks: [a way of _way_over's, the nets laid again round it])
        segs, vias = list(pcb.segments), list(pcb.vias)
        for turn, box_mm in enumerate((BOX_MM[0],) + (BOX_MM[1],) * (1 + MORE)):
            for k in range(NECKS):
                if k == len(necks) and (not necks or necks[-1][0] and necks[-1][0][2]):
                    # (another neck, where the last one crosses a route: none is cheaper than one that crosses none)
                    way = _way_over(pcb, self.pid, gap, self.thin, self.ncl, self.may, dearer, strict_endpoints=True,
                                    endpoints=(a, b))
                    new = way and not any(_same_way(way, n[0]) for n in necks)
                    necks.append([way, set(way[2])] if new else [None, None])
                    dearer.update(way[2] if new else ())
                    self.necks_asked += bool(new)
                if k >= len(necks) or not necks[k][0]:
                    break
                way, nets = necks[k]
                if nets is None:
                    continue
                self.out['tried'] += 1
                found = [*rungs, way[3]]
                left = self.lay(segs, vias, way, nets, box_mm, found)
                if left:
                    if 0 < turn < 1 + MORE:
                        beside = set().union(*(_in_the_way(pcb, self.cfg, self.ncl, n, nets, self.may) for n in left))
                        necks[k][1] = nets | beside if beside else None
                    _put(pcb, segs, vias)
                    continue
                said, then = self.verdict()
                mm = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in way[0])
                if said:
                    return said, way[2], len(nets), found, mm
                if then is not None and deeper:
                    # (every route is back and the net in no more pieces than before: a route laid again has cut another
                    # place, or the neck's far end, off it. That is asked for next, on the board as it is now, the neck standing)
                    old = {_pads_key(c) for c in pieces[1:]}
                    cut = [c for c in then[0][1:] if _pads_key(c) not in old] or [
                        c for c in then[0][1:] if _pads_key(c) == _pads_key(piece)]
                    got = self.join(cut[0], *then, deeper - 1, found) if cut else None
                    if got:
                        return got[0], way[2] | got[1], len(nets) + got[2], got[3], mm + got[4]
                _put(pcb, segs, vias)
        return None

    def lay(self, segs, vias, neck, nets, box_mm, rungs):
        """the board of `segs` and `vias` with the neck `neck` (its tracks, its vias) on it and the routes of `nets` laid
        again round it, in a box `box_mm` past it -> the nets left in more parts than they were"""
        import shapely
        from shapely.geometry import Point
        from net_rescue import _net_component_info
        pcb, step = self.pcb, self.cfg.grid_step
        _put(pcb, segs, vias)
        goal = {n: _quiet(_net_component_info, pcb, n)[0] for n in nets}
        _put(pcb, segs + neck[0], vias + neck[1])
        if not nets:
            return []
        x0, y0, x1, y1 = shapely.union_all([_line(s) for s in neck[0]] + [Point(v.x, v.y) for v in neck[1]]).bounds
        box = tuple(round(v / step) * step for v in (x0 - box_mm, y0 - box_mm, x1 + box_mm, y1 + box_mm))
        return _whole_again(pcb, self.cfg, self.ncl, nets, box, goal, self.may, rungs)


def _pads_key(cluster):
    """a piece by its first pad"""
    return min((str(p.component_ref), str(p.pad_number)) for p in cluster['pads'])


def repair_cut_pieces(board_file, links, movable, config, project_from=None, net_clearances_by_name=None,
                      net_widths_by_name=None, net_ids_by_name=None, log=print) -> dict:
    """The module's transaction for each poured net among `links` (the oracle's remaining links, [(net name, end,
    end), ...]) -> {'repaired': [net names joined], 'whole': [those with no link left], 'tried': necks tried, 'time': s,
    'new_segments', 'new_vias', 'removed_segments', 'removed_vias'}. `movable` is movable_copper's map, `config` the
    oracle's (never mutated)."""
    from design_rules import install_hole_spacing
    from kicad_exact_fill import refill_islands_ex
    from kicad_oracle import oracle_custom_rules, rekey_by_name
    from kicad_parser import board_uses_name_nets, is_immutable_copper, parse_kicad_pcb, pour_zones
    from kicad_writer import (generate_segment_sexpr, generate_via_sexpr, remove_segments_from_content,
                              remove_vias_from_content)
    from net_rescue import _note_rungs
    from progress_stages import doing

    t0 = time.time()
    out = {'repaired': [], 'whole': [], 'tried': 0, 'time': 0.0, 'new_segments': [], 'new_vias': [],
           'removed_segments': [], 'removed_vias': []}
    names = sorted({lk[0] for lk in links or ()})
    if not names or not movable:
        return out
    src = project_from or board_file
    movable = {n: (set(sv[0]), set(sv[1])) for n, sv in movable.items()}

    try:
        from kicad_dru import board_has_scoped_clearance_rules, read_board_track_clearances
        track_live = bool(read_board_track_clearances(src)[0]) or board_has_scoped_clearance_rules(src)
    except Exception:                                           # noqa: BLE001
        track_live = False

    def _install(pcb):
        """the oracle's config on the board just parsed: the by-name maps by ITS ids, and the board's own rules, its
        hole_clearance rules among them, bound to it (as kicad_oracle's _install_net_maps does): the config handed in was
        set up with no board, and carries none"""
        cfg = replace(config)
        if net_clearances_by_name:
            cfg.net_clearances = rekey_by_name(net_clearances_by_name, pcb.nets)
        for field, by_name in (net_widths_by_name or {}).items():
            setattr(cfg, field, rekey_by_name(by_name, pcb.nets))
        oracle_custom_rules(cfg, pcb, src)
        if getattr(cfg, 'rules', None) is not None:
            install_hole_spacing(cfg, cfg.rules, pcb)
        try:
            from design_rules import DesignRules
            from net_keepouts import attach, derive_mask_openings, derive_mating_keepouts, rule_regions
            attach(pcb, rule_regions(DesignRules.from_project(pcb, src), pcb, cfg) + derive_mating_keepouts(pcb)
                   + derive_mask_openings(pcb))
        except Exception as e:                                  # noqa: BLE001
            log(f"  Cut-piece repair: net-filtered keep-outs not derived ({e})")
        if track_live:
            from kicad_dru import install_track_clearances
            try:
                install_track_clearances(cfg, None, src, pcb, routed_net_ids=[
                    i for i, n in pcb.nets.items() if n.name in movable or n.name in names])
            except Exception as e:                              # noqa: BLE001
                log(f"  Cut-piece repair: .kicad_dru track rules not installed ({e})")
        cu = list(getattr(pcb.board_info, 'copper_layers', None) or [])
        if cu:
            cfg.board_copper_layers = cu
        return cfg

    def _written(content, pcb, gone, new):
        """the board's text with the items `gone` off it and `new` on it"""
        by_name = board_uses_name_nets(content)
        name = lambda n: pcb.nets[n].name if by_name else None                                        # noqa: E731
        nets = {o.net_id: pcb.nets[o.net_id].name for o in gone} if by_name else None
        content, _n = remove_segments_from_content(content, [o for o in gone if not hasattr(o, 'drill')], net_id_to_name=nets)
        content, _n = remove_vias_from_content(content, [o for o in gone if hasattr(o, 'drill')], net_id_to_name=nets)
        sx = [generate_via_sexpr(o.x, o.y, o.size, o.drill, list(o.layers or ['F.Cu', 'B.Cu']), o.net_id,
                                 net_name=name(o.net_id), via_type=getattr(o, 'via_type', None))
              if hasattr(o, 'drill') else
              generate_segment_sexpr((o.start_x, o.start_y), (o.end_x, o.end_y), o.width, o.layer, o.net_id, name(o.net_id))
              for o in new]
        i = content.rfind(')')
        return content[:i] + '\n'.join(sx) + '\n' + content[i:]

    tmpdir = tempfile.mkdtemp(prefix='cutpiece_')
    try:
        pcb = _quiet(parse_kicad_pcb, board_file)
        poured = {pcb.nets[z.net_id].name for z in pour_zones(pcb.zones or ()) if z.net_id in pcb.nets}
        names = [n for n in names if n in poured]
        before = _links(board_file, src) if names else None
        if before is None:
            return out
        with open(board_file, encoding='utf-8') as f:
            content = f.read()
        cfg = _install(pcb)
        for name in [n for n in names if before[n]]:
            given_up = set()
            while before[name] and len(given_up) < PIECES:
                isl, st = _quiet(refill_islands_ex, board_file, project_from=src)
                if not getattr(st, 'ok', False) or isl is None:
                    log(f"  Cut-piece repair: no exact fill ({getattr(st, 'why', st)}) -- not tried")
                    return out
                pid = next(i for i, n in pcb.nets.items() if n.name == name)
                islands = _net_islands(isl, name)
                pieces = _clusters(pcb, pid, islands)
                piece = next((c for c in pieces[1:] if _pads_key(c) not in given_up), None)
                if piece is None:
                    break
                ncl = getattr(cfg, 'net_clearances', None)
                # (the neck at the run's track, whatever width the net's own tracks are given)
                thin = replace(cfg, **{f: {n: w for n, w in getattr(cfg, f).items() if n != pid}
                                       for f in (net_widths_by_name or {}) if isinstance(getattr(cfg, f, None), dict)})
                ids = {n.name: i for i, n in pcb.nets.items()}
                # (a net with a pour of its own stays as it is: its pads hang on the pour by taps no plan of routes reads)
                moves = {ids[n]: sv for n, sv in movable.items() if n in ids and n not in poured}
                old = {id(o) for o in list(pcb.segments) + list(pcb.vias)}

                def may(o):
                    """whether an item is a route of this run that may move: by its place, or laid here in place of one"""
                    if o.net_id not in moves or is_immutable_copper(o):
                        return False
                    return id(o) not in old or (_via_key(o) in moves[o.net_id][1] if hasattr(o, 'drill') else
                                                _seg_key(o) in moves[o.net_id][0])

                def verdict():
                    """KiCad's answer on the board as it stands now -> ((the text, the links after) where the net has fewer links
                    missing and no other net more, else None; (the net's pieces, their fill) where it has as many)"""
                    gone, new = search.change()
                    text = _written(content, pcb, gone, new)
                    staged = _stage(board_file, tmpdir, text)
                    after = _links(staged, src)
                    if after is None or after[name] > before[name] or any(after[n] > before[n] for n in after):
                        return None, None
                    if after[name] < before[name]:
                        return (text, after), None
                    isl2, st2 = _quiet(refill_islands_ex, staged, project_from=src)
                    if not getattr(st2, 'ok', False) or isl2 is None:
                        return None, None
                    fill = _net_islands(isl2, name)
                    return None, (_clusters(pcb, pid, fill), fill)
                at = f"{piece['pads'][0].component_ref}.{piece['pads'][0].pad_number}"
                doing(f"a neck for {name}'s piece at {at}")
                search = _Search(pcb, pid, cfg, thin, ncl, may, verdict, out)
                got = search.join(piece, pieces, islands, DEEPER)
                if got is None:
                    log(f"  Cut-piece repair: {name}'s piece at {at} has no neck round which every route comes back "
                        f"({search.necks_asked} asked for)")
                    given_up.add(_pads_key(piece))
                    continue
                (content, after), crossed, n_again, rungs, mm = got
                gone, new = search.change()
                log(f"  Cut-piece repair: {name}'s piece at {at} joined by a neck of {mm:.1f} mm"
                    + (f" over {', '.join(sorted(pcb.nets[n].name for n in crossed))}; {n_again} route(s) laid again "
                       f"round it" if n_again else '')
                    + f" ({len(gone)} item(s) taken, {len(new)} laid); {name} {before[name]} -> {after[name]} link(s)")
                with open(board_file, 'w', encoding='utf-8') as f:
                    f.write(content)
                _note_rungs(pcb, cfg, rungs, 'pour cut repair: a neck, and the routes laid again round it')
                for o in new:
                    n = pcb.nets[o.net_id].name
                    if n != name and n in movable:
                        movable[n][1 if hasattr(o, 'drill') else 0].add(_via_key(o) if hasattr(o, 'drill') else _seg_key(o))
                for o in gone + new:
                    o.net_id = (net_ids_by_name or {}).get(pcb.nets[o.net_id].name, o.net_id)
                _take_over(out, gone, new)
                before = after
                out['repaired'].append(name)
                pcb = _quiet(parse_kicad_pcb, board_file)
                cfg = _install(pcb)
            if out['repaired'] and out['repaired'][-1] == name and not before[name]:
                out['whole'].append(name)
    except Exception as e:                                      # noqa: BLE001
        # an earner, never a blocker: what was kept stays (the file is written only with a repair's verdict), the
        # rest is left to the custody links as before
        log(f"  Cut-piece repair: stopped ({type(e).__name__}: {e})")
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
        out['time'] = round(time.time() - t0, 1)
    return out
