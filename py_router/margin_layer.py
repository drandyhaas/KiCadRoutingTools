"""WHAT IS DRAWN ON THE MARGIN LAYER: a line for copper to stay behind, all along the board's edge or round a screw's head. KiCad holds copper off it as off
the edge itself (copper_edge_clearance), its stroke as wide as it is drawn, and its pours keep off it by themselves.

A track or a via of a net keeps off it by what the project asks at the edge (`asked`), and none stands across it, but the tracks of a net with a pad behind it:
that one has to come by (`keepouts`). No net stays open for it: the last question a gap is asked is asked without (mask_openings.lifted, `mask_opening` in the
regions). `rows` names what lies too near, for check_drc. Lines on it are no outline: nobody mills there."""
import collections
import mmap
import os
import re

_THERE = re.compile(rb'\(layer\s+"?Margin"?[\s)]')
_ON = re.compile(r'\(layer\s+"?(Margin)"?[\s)]')


def drawn(pcb_data):
    """[the shapes on the layer as KiCad draws them (shapely)], the board's and its parts', text apart; read from the board's file, once"""
    info = pcb_data.board_info
    if getattr(info, 'margin_drawn', None) is None:
        path, info.margin_drawn = getattr(pcb_data, 'source_path', '') or '', []
        if path and os.path.isfile(path) and os.path.getsize(path):
            with open(path, 'rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as text:
                there = _THERE.search(text) is not None
            if there:
                from kicad_parser import release_text_caches, text_to_read
                from mask_artwork import _graphics
                info.margin_drawn = [g for *_what, exact in _graphics(text_to_read(path), getattr(pcb_data, 'footprints', None), _ON) if exact for g in exact() if not g.is_empty]
                release_text_caches()
    return info.margin_drawn


def asked(pcb_data) -> float:
    """How far off it KiCad holds a track or a via (mm): the project's distance to the edge; where it says nothing, what our own rule beside it asks
    (fix_kicad_drc_settings.write_edge_rule); 0 where the board has that check off"""
    from check_drc import edge_clearance_severity
    from fix_kicad_drc_settings import _of_kicads_own, _project_edge_rule, edge_rule_beside, fab_edge_floor
    path = getattr(pcb_data, 'source_path', '') or ''
    if edge_clearance_severity(path) == 'ignore':
        return 0.0
    declared = _project_edge_rule(path)
    return fab_edge_floor(path) if _of_kicads_own(declared, edge_rule_beside(path)) else declared


def keepouts(pcb_data):
    """The regions of a run (net_keepouts), on every copper layer: closed to the vias of all nets, and to the tracks of those that have no pad behind it"""
    its = drawn(pcb_data)
    mm = asked(pcb_data) if its else 0.0
    bounds = pcb_data.board_info.board_bounds
    if not its or mm <= 0 or not bounds:
        return []
    from shapely import union_all
    from shapely.geometry import Point, box
    from mask_artwork import _rings
    line = union_all(its)
    ground = box(*bounds).difference(line.buffer(mm))
    pads = [(p.net_id, Point(p.global_x, p.global_y)) for ps in pcb_data.pads_by_net.values() for p in ps if p.net_id]
    # (the ground before the line: the piece of the board with the most pads)
    on = [[n for n, at in pads if g.covers(at)] for g in getattr(ground, 'geoms', [ground])]
    before = collections.Counter(max(on, key=len, default=[]))
    behind = {n for n, k in collections.Counter(n for n, _at in pads).items() if before[n] < k}
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    return [{'name': 'a line on the Margin layer', 'rule': None, 'polygon': ring, 'holes': holes, 'layers': set(pcb_data.board_info.copper_layers or ('F.Cu', 'B.Cu')),
             'tracks_allowed': by, 'vias_allowed': False, 'clearance': mm, 'mask_opening': True, 'nets': nets}
            for by in (False, True) for nets in [frozenset(name for nid, name in names.items() if (nid in behind) == by)] if nets for ring, holes in _rings(line)]


def rows(pcb_data, segments, vias):
    """[(what lies too near, 'segment' or 'via', by how much (mm))] of the tracks and vias"""
    its = drawn(pcb_data)
    mm = asked(pcb_data) if its else 0.0
    if not its or mm <= 0:
        return []
    from shapely import STRtree
    from shapely.geometry import LineString, Point
    tree, out = STRtree(its), []
    for kind, copper in (('segment', segments), ('via', vias)):
        for c in copper:
            at, half = (Point(c.x, c.y), c.size / 2) if kind == 'via' else (LineString([(c.start_x, c.start_y), (c.end_x, c.end_y)]), c.width / 2)
            near = tree.query(at, predicate='dwithin', distance=mm + half)
            short = max((mm + half - at.distance(its[i]) for i in near), default=0.0)
            if short > 1e-6:
                out.append((c, kind, short))
    return out
