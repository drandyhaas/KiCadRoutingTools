"""A POUR PIECE CUT OFF ITS NET BY ANOTHER NET'S ROUTE OF THIS RUN, joined by moving that route: a transaction.

A route of this run that crosses a pour divides it where the fill, cleared round the track, can no longer pass. When
the far side still holds a pad of the pour's net, KiCad keeps it as an island and reports the net unconnected. The
plane finalize's oracle then welds a strap across the cut (kicad_oracle.oracle_reconnect), but a strap is a track of
the pour's net through the same gap, and the route that made the cut stands in it: the strap has no way, and the
custody links that follow ask the reconciliation to route the same gap again.

Here the route moves instead. For each net the oracle leaves with links and a pour (KiCad's own verdict, the round
it ends with), each piece of it with pads that is not its main one is read from an exact refill, and the routes of
this run beside the piece -- only those `movable_copper` lists, which protected_nets.exchange_refusal lifts, never
copper the step was handed or locked or held copper -- are the candidates, the one with the most copper along the
piece first. Its copper over the pour in a window round the piece is taken, and the board is refilled: when the piece
now joins its net, the joined island (its part in the window) is held as a barrier (GridRouteConfig.pour_barriers)
while the moved net's parts are joined again by the rescue's search (net_rescue._rejoin_parts), round it or under
it. The result is kept only if a final refill finds the pour's net in fewer pieces, the moved net in no more parts,
and no other pour in more pieces than before; otherwise the board file is left as it was. It runs only when the
oracle leaves links on a poured net, so a board the oracle completes pays nothing.

The board file is edited in place, as the oracle edits it, and the copper taken and laid is returned in the oracle's
own keys (new_segments / new_vias / removed_segments / removed_vias, on the caller's net ids) so the GUI merges it the
way it merges the oracle's."""
from __future__ import annotations

import contextlib
import io
import os
import shutil
import tempfile
import time
from dataclasses import replace

WINDOW_MM = 1.5          # round a cut piece: the moved net's copper over the pour taken within it
BARRIER_MARGIN_MM = 0.5  # the barrier: the joined island within the piece's and the taken copper's box and this
CANDIDATES = 2           # routes tried per piece
PIECES = 2               # pieces tried per net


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


def _pour_piece_counts(pcb, isl):
    """{net name: its pieces holding a pad} for every pour net on the board."""
    from kicad_parser import pour_zones
    out = {}
    for nid in sorted({z.net_id for z in pour_zones(pcb.zones or ()) if z.net_id}):
        name = pcb.nets[nid].name if nid in pcb.nets else None
        if name:
            out[name] = len(_clusters(pcb, nid, _net_islands(isl, name)))
    return out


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


def repair_cut_pieces(board_file, links, movable, config, project_from=None, net_clearances_by_name=None,
                      net_widths_by_name=None, net_ids_by_name=None, log=print) -> dict:
    """The module's transaction for each poured net among `links` (the oracle's remaining links, [(net name, end,
    end), ...]) -> {'repaired': [net names joined], 'tried': routes tried, 'time': s, 'new_segments', 'new_vias',
    'removed_segments', 'removed_vias'}. `movable` is movable_copper's map, `config` the oracle's (never mutated)."""
    from shapely.geometry import LineString, Point, Polygon, box
    from shapely.ops import unary_union
    from design_rules import install_hole_spacing
    from kicad_exact_fill import refill_islands_ex
    from kicad_oracle import oracle_custom_rules, rekey_by_name
    from kicad_parser import board_uses_name_nets, is_immutable_copper, parse_kicad_pcb, pour_zones
    from kicad_writer import (generate_segment_sexpr, generate_via_sexpr, remove_segments_from_content,
                              remove_vias_from_content)
    from net_rescue import _net_component_info, _note_rungs, _rejoin_parts

    t0 = time.time()
    out = {'repaired': [], 'whole': [], 'tried': 0, 'time': 0.0, 'new_segments': [], 'new_vias': [],
           'removed_segments': [], 'removed_vias': []}
    names = sorted({lk[0] for lk in links or ()})
    if not names or not movable:
        return out
    src = project_from or board_file

    try:
        from kicad_dru import board_has_scoped_clearance_rules, read_board_track_clearances
        track_live = bool(read_board_track_clearances(src)[0]) or board_has_scoped_clearance_rules(src)
    except Exception:                                           # noqa: BLE001
        track_live = False

    def _install(pcb, cfg, moved_id):
        """the by-name maps on the board just parsed, by ITS ids, and the board's own rules, its hole_clearance rules among
        them, bound to it (as kicad_oracle's _install_net_maps does): the config handed in was set up with no board, and
        carries none"""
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
                install_track_clearances(cfg, None, src, pcb, routed_net_ids=[moved_id])
            except Exception as e:                              # noqa: BLE001
                log(f"  Cut-piece repair: .kicad_dru track rules not installed ({e})")
        cu = list(getattr(pcb.board_info, 'copper_layers', None) or [])
        if cu:
            cfg.board_copper_layers = cu

    def _ncl(cfg):
        return getattr(cfg, 'net_clearances', None)

    tmpdir = tempfile.mkdtemp(prefix='cutpiece_')
    try:
        pcb = _quiet(parse_kicad_pcb, board_file)
        poured = {pcb.nets[z.net_id].name for z in pour_zones(pcb.zones or ()) if z.net_id in pcb.nets}
        names = [n for n in names if n in poured]
        if not names:
            return out
        isl, st = _quiet(refill_islands_ex, board_file, project_from=src)
        if not getattr(st, 'ok', False) or isl is None:
            log(f"  Cut-piece repair: no exact fill ({getattr(st, 'why', st)}) -- not tried")
            return out
        with open(board_file, encoding='utf-8') as f:
            content = f.read()
        v10 = board_uses_name_nets(content)
        for name in names:
            pid = next(i for i, n in pcb.nets.items() if n.name == name)
            islands = _net_islands(isl, name)
            pieces = _clusters(pcb, pid, islands)
            if len(pieces) < 2:
                continue
            zone_clr = max((float(z.clearance or 0.0) for z in pour_zones(pcb.zones or ()) if z.net_id == pid),
                           default=config.clearance)
            outline = {}
            for z in pour_zones(pcb.zones or ()):
                if z.net_id == pid and len(z.polygon or ()) >= 3:
                    outline.setdefault(z.layer, []).append(Polygon(z.polygon).buffer(0))
            outline = {L: unary_union(ps) for L, ps in outline.items()}
            done = False
            for piece in pieces[1:1 + PIECES]:
                geo = {}
                for k in piece.get('islands') or ():
                    layer, poly = islands[k]
                    if len(poly) >= 3:
                        geo.setdefault(layer, []).append(Polygon(poly).buffer(0))
                if not geo:
                    continue    # a piece with no fill of its own is a pad, not a pour piece: the rescue's
                geo = {L: unary_union(ps) for L, ps in geo.items()}
                env = unary_union(list(geo.values())).envelope.buffer(WINDOW_MM, join_style=2)
                score = {}
                for s in pcb.segments:
                    nm = pcb.nets[s.net_id].name if s.net_id in pcb.nets else None
                    if nm in movable and nm != name and s.layer in geo and _seg_key(s) in movable[nm][0] \
                            and not is_immutable_copper(s):
                        line = LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])
                        if line.distance(geo[s.layer]) <= zone_clr + s.width / 2 + 0.05:
                            score[s.net_id] = score.get(s.net_id, 0.0) + line.length
                for v in pcb.vias:
                    nm = pcb.nets[v.net_id].name if v.net_id in pcb.nets else None
                    if nm in movable and nm != name and _via_key(v) in movable[nm][1] and not is_immutable_copper(v) \
                            and any(Point(v.x, v.y).distance(g) <= zone_clr + v.size / 2 + 0.05 for g in geo.values()):
                        score[v.net_id] = score.get(v.net_id, 0.0) + v.size
                for cid in sorted(score, key=lambda n: (-score[n], n))[:CANDIDATES]:
                    cname = pcb.nets[cid].name
                    out['tried'] += 1
                    mseg, mvia = movable[cname]
                    take_s = [s for s in pcb.segments if s.net_id == cid and _seg_key(s) in mseg
                              and not is_immutable_copper(s) and s.layer in outline
                              and LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).intersects(env)
                              and LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).distance(
                                  outline[s.layer]) <= zone_clr + s.width / 2]
                    take_v = [v for v in pcb.vias if v.net_id == cid and _via_key(v) in mvia
                              and not is_immutable_copper(v) and env.contains(Point(v.x, v.y))
                              and any(Point(v.x, v.y).distance(g) <= zone_clr + v.size / 2
                                      for g in outline.values())]
                    if not take_s and not take_v:
                        continue
                    nm_map = {cid: cname} if v10 else None
                    c1, _n = remove_segments_from_content(content, take_s, net_id_to_name=nm_map)
                    if take_v:
                        c1, _n = remove_vias_from_content(c1, take_v, net_id_to_name=nm_map)
                    b1 = _stage(board_file, tmpdir, c1)
                    isl1, st1 = _quiet(refill_islands_ex, b1, project_from=src)
                    if not getattr(st1, 'ok', False) or isl1 is None:
                        continue
                    pcb1 = _quiet(parse_kicad_pcb, b1)
                    pid1 = next(i for i, n in pcb1.nets.items() if n.name == name)
                    isl1_p = _net_islands(isl1, name)
                    if len(_clusters(pcb1, pid1, isl1_p)) >= len(pieces):
                        log(f"  Cut-piece repair: {name}'s piece at {piece['pads'][0].component_ref}."
                            f"{piece['pads'][0].pad_number} is not joined with {cname}'s route off the pour")
                        continue
                    # the joined island, held while the moved net is joined again
                    near = unary_union([LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2)
                                        for s in take_s] + [Point(v.x, v.y).buffer(v.size / 2) for v in take_v]
                                       + list(geo.values()))
                    win = near.envelope.buffer(BARRIER_MARGIN_MM, join_style=2)
                    barriers = []
                    for layer, g in geo.items():
                        joined = [Polygon(q).buffer(0) for L, q in isl1_p if L == layer and len(q) >= 3]
                        joined = [h for h in joined if h.intersects(g)]
                        if not joined:
                            continue
                        held = unary_union(joined).intersection(win)
                        polys = [list(h.exterior.coords) for h in getattr(held, 'geoms', [held])
                                 if getattr(h, 'exterior', None) is not None and h.area > 1e-4]
                        if polys:
                            barriers.append({'net': name, 'layer': layer, 'polygons': polys,
                                             'clearance': zone_clr})
                    cfg = replace(config)
                    cfg.pour_barriers = list(getattr(config, 'pour_barriers', None) or []) + barriers
                    cid1 = next(i for i, n in pcb1.nets.items() if n.name == cname)
                    _install(pcb1, cfg, cid1)
                    goal = _quiet(_net_component_info, pcb, cid)[0]
                    seg_ids, via_ids = {id(s) for s in pcb1.segments}, {id(v) for v in pcb1.vias}
                    rejoined = []
                    got = _quiet(_rejoin_parts, pcb1, cid1, cfg, _ncl(cfg), goal, rejoined)
                    if got > goal:
                        log(f"  Cut-piece repair: {name}'s piece joined with {cname}'s route off the pour, but "
                            f"{cname} has no way round it ({got} part(s), {goal} before) -- undone")
                        continue
                    new_s = [s for s in pcb1.segments if id(s) not in seg_ids]
                    new_v = [v for v in pcb1.vias if id(v) not in via_ids]
                    sx = [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer,
                                                 cid, cname if v10 else None) for s in new_s]
                    sx += [generate_via_sexpr(v.x, v.y, v.size, v.drill, list(v.layers or ['F.Cu', 'B.Cu']), cid,
                                              net_name=cname if v10 else None, via_type=getattr(v, 'via_type', None))
                           for v in new_v]
                    idx = c1.rfind(')')
                    c2 = c1[:idx] + '\n'.join(sx) + '\n' + c1[idx:] if sx else c1
                    b2 = _stage(board_file, tmpdir, c2)
                    isl2, st2 = _quiet(refill_islands_ex, b2, project_from=src)
                    if not getattr(st2, 'ok', False) or isl2 is None:
                        continue
                    pcb2 = _quiet(parse_kicad_pcb, b2)
                    before, after = _pour_piece_counts(pcb, isl), _pour_piece_counts(pcb2, isl2)
                    cid2 = next(i for i, n in pcb2.nets.items() if n.name == cname)
                    moved_ok = (len(_clusters(pcb2, cid2, _net_islands(isl2, cname)))
                                <= len(_clusters(pcb, cid, _net_islands(isl, cname))))
                    worse = sorted(n for n in after if after[n] > before.get(n, after[n]))
                    if after.get(name, len(pieces)) >= len(pieces) or worse or not moved_ok:
                        log(f"  Cut-piece repair: {name} with {cname}'s route moved -- "
                            + (f"{', '.join(worse)} in more pieces" if worse else
                               f"{cname} left in more parts" if not moved_ok else f"{name} not joined")
                            + " -- undone")
                        continue
                    with open(board_file, 'w', encoding='utf-8') as f:
                        f.write(c2)
                    content = c2
                    for o in take_s + take_v + new_s + new_v:
                        o.net_id = (net_ids_by_name or {}).get(cname, o.net_id)
                    out['removed_segments'] += take_s
                    out['removed_vias'] += take_v
                    out['new_segments'] += new_s
                    out['new_vias'] += new_v
                    out['repaired'].append(name)
                    if after.get(name, 2) <= 1:
                        out['whole'].append(name)
                    _note_rungs(pcb1, cfg, rejoined, 'pour cut repair: a moved net joined again')
                    log(f"  Cut-piece repair: {name}'s piece at {piece['pads'][0].component_ref}."
                        f"{piece['pads'][0].pad_number} joined by moving {cname}'s route off it "
                        f"({len(take_s)} seg(s), {len(take_v)} via(s) taken; {len(new_s)} seg(s), "
                        f"{len(new_v)} via(s) laid); {name} {len(pieces)} -> {after.get(name)} piece(s)")
                    pcb, isl = pcb2, isl2
                    done = True
                    break
                if done:
                    break
    except Exception as e:                                      # noqa: BLE001
        # an earner, never a blocker: what was kept stays (the file is written only with a repair's verdict), the
        # rest is left to the custody links as before
        log(f"  Cut-piece repair: stopped ({type(e).__name__}: {e})")
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
        out['time'] = round(time.time() - t0, 1)
    return out
