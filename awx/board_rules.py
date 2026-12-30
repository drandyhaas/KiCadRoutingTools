"""The design rules as the ROUTER applies them on one board, read off that board through py_router's own resolvers --
one resolver, never a second (rules.py reads no board: py_router owns that, and two resolvers would be two chances to
disagree about one board).

- hole_track_clear / board_hole_clear: how far copper keeps off a hole with no copper of its own (an NPTH: a mounting
  hole, a peg). The router's NPTH keep-out (obstacle_map) is the largest of the clearance, the fab's NPTH-to-track floor
  and the board's own copper-to-hole rule (obstacle_map.resolve_hole_clearance); the plan, the geometry, the census,
  the audit and the lay held lanes to the clearance alone there, and the router refused what they had passed.
- pad_more / pad_off: how much farther than the clearance a pad keeps another net's copper (its own clearance: a
  fiducial's, a test pad's), a hole with no copper its wall; cutouts / edge_clear: the holes routed in the board and how
  far copper keeps off them. The router's map and the bus's ends held both; every stage between held neither, and a lane
  planned through a slot beside its part was found to have no way only when it was laid.
- standing_holes: how far a NEW via's centre keeps from the holes already on the board, where that is more than the copper
  round them asks: the one bar the polish places a plan's vias by and the audit holds them to.
- hold_classes: the nets whose net class keeps them farther off than the step's one clearance, and their copper read so.
- fan_via_at: the via the escape fanout lays under a part, stepped down the fab ladder where its plane pours could not
  pass between two of them."""
import contextlib
import io
import types

import rules as _rules


def hole_track_clear(pcb, clearance=None):
    """a track's copper off the wall of a hole with no copper on `pcb`: the clearance (the run's, else the active
    rules'), the fab's NPTH-to-track floor and the board's copper-to-hole rule, the largest"""
    import routing_defaults as _rd          # (py_router's: on the path once a board has been read)
    clr = _rules.active().clearance if clearance is None else clearance
    return max(clr, _rd.NPTH_TO_TRACK_CLEARANCE, board_hole_clear(pcb))


def board_hole_clear(pcb):
    """the board's own copper-to-hole rule (its min_hole_clearance, as declared before the chain lowered it), 0 where it
    declares none -- the floor a via's copper keeps off a hole with no copper, above the clearance, as the router keeps
    it. Read once per board"""
    if '_board_hole_clear' not in pcb.__dict__:
        from obstacle_map import resolve_hole_clearance
        # (quietly: the resolver says what it read, and an audit's output is read line by line)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb.__dict__['_board_hole_clear'] = \
                resolve_hole_clearance(pcb, types.SimpleNamespace(hole_clearance=0.0)) or 0.0
    return pcb.__dict__['_board_hole_clear']


def pad_ask(p, layer=None):
    """what pad p itself asks of another net's copper on `layer` (none named: of a via): its own clearance
    (pad.local_clearance -- the pad's override, else its footprint's), of which KiCad holds the larger with the
    copper's own, as check_drc grades it, or the opening of its solder mask, where that reaches further
    (mask_openings) and the run keeps out of it (rules.openings): beside an opening smaller than its pad for the narrowest
    track the step lays"""
    from mask_openings import pad_asks
    R = _rules.active()
    return pad_asks(p, layer, min(R.track, R.fan_track), from_pin=layer is not None) if getattr(R, 'openings', 1) else getattr(p, 'local_clearance', 0.0) or 0.0


def pad_more(p, clr):
    """how much more than the clearance `clr` pad p keeps another net's copper off (pad_ask). 0 for a pad that asks for
    no more than `clr`"""
    return max(0.0, pad_ask(p) - clr)


def hold_classes(pcb, lanes, copper=False, clr=None):
    """{net id: mm} THE NETS WHOSE CLASS KEEPS THEM FARTHER OFF THAN THE STEP'S ONE CLEARANCE, `lanes` (net ids) left out: of the classes that count
    (list_nets.classes_that_ask_more: they ask more than the board does of its ordinary nets) those that ask more than the run's. The step lays all its copper at one
    clearance `clr`, its lanes' (autoroute.lanes_ask). What such a net asks beyond it its pads ask from here on, on the board as read, as their own clearance, which every
    stage reads (pad_ask, and the router's own map); `copper`: and its tracks and vias stand wider by what they lack, for the stages that lay lanes past them"""
    from list_nets import classes_that_ask_more
    src, clr = getattr(pcb, 'source_path', None), _rules.active().clearance if clr is None else clr
    nets = {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1}
    of = {n: r['clearance'] for r in (classes_that_ask_more(src, nets) if src else {}).values() if r['clearance'] > clr + 1e-9 for n in r['nets']}
    out = {i: of[n] for i, n in nets.items() if n in of and i not in lanes}
    for i, mm in out.items():
        for p in pcb.nets[i].pads:
            p.local_clearance = max(p.local_clearance or 0.0, mm)
    for its, wide in ((pcb.segments, 'width'), (pcb.vias, 'size')) if copper and out else ():
        for x in its:
            if x.net_id in out:
                setattr(x, wide, getattr(x, wide) + 2 * (out[x.net_id] - clr))
    return out


def pad_off(pcb, p, clr):
    """how much more than the clearance `clr` a TRACK's copper keeps off pad p as the router stamps it: its own clearance
    (pad_more), and off the wall of a hole with no copper the router's floor too (hole_track_clear)"""
    more = pad_more(p, clr)
    return max(more, hole_track_clear(pcb, clr) - clr) if p.pad_type == 'np_thru_hole' else more


def edge_clear(pcb):
    """how far copper keeps off the board's edge on `pcb`, its cut-outs' too, where that is more than the run's clearance;
    None where the clearance is the bar: the run's supplied rule, else the board's own (min_copper_edge_clearance), as
    braid.make_config gives it to the router. Read once per board and rules"""
    r = _rules.active()
    got = pcb.__dict__.get('_edge_clear')
    if got is None or got[0] is not r:
        e = r.edge_clearance
        if e is None:
            from list_nets import board_constraint
            src = getattr(pcb, 'source_path', None)
            e = board_constraint(src, 'min_copper_edge_clearance') if src else None
        got = pcb.__dict__['_edge_clear'] = (r, float(e) if e and e > r.clearance else None)
    return got[1]


def cutouts(pcb):
    """the holes routed IN the board (a slot, a window): [its outline]. No copper on any layer within edge_clear of one"""
    return [c for c in (getattr(pcb.board_info, 'board_cutouts', None) or []) if len(c) >= 3]


def outlines(pcb):
    """the board's own edge: [each outline ring], its bounds where none is read. No copper on any layer within edge_clear of it"""
    b = pcb.board_info
    rings = [r for r in (getattr(b, 'board_outlines', None) or [getattr(b, 'board_outline', None) or []]) if len(r) >= 3]
    if not rings and b.board_bounds:
        x0, y0, x1, y1 = b.board_bounds
        rings = [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]]
    return rings


def standing_holes(ctx):
    """THE HOLES ALREADY ON THE BOARD THAT KEEP A NEW VIA FARTHER OFF THAN THE COPPER ROUND THEM DOES: [(x, y, how far the
    new via's centre keeps from that point, the hole's net id, its name as the audit prints it)] -- every via standing
    (`ctx.base_vias`) and every drilled pad (a slot by the circles along it, as the router stamps it), by the board's
    hole-to-hole rule between the two drills; a hole with no copper also by the via's copper off its wall
    (board_hole_clear, and the hole's own clearance). A hole whose own copper and the clearance ask as much is left out: every stage holds a via off
    copper already, and a board whose rule asks no more than its copper gives none. No grid allowance: each stage adds
    its own. Read once per context and its vias"""
    got = ctx.__dict__.get('_standing_holes')
    if got is None or got[0] is not ctx.base_vias:
        from kicad_parser import pad_drill_circles
        cfg = ctx.cfg
        r, drill, clr = cfg.via_size / 2, cfg.via_drill / 2, cfg.clearance
        h2h = getattr(cfg, 'hole_to_hole_clearance', 0.0) or 0.0
        name = lambda i: ctx.net_key(ctx.pcb.nets[i].name) if i in ctx.pcb.nets else str(i)     # noqa: E731
        out = []
        for v in ctx.base_vias:
            d = drill + (v.drill or 0.0) / 2 + h2h
            if d > r + v.size / 2 + clr + 1e-9:
                out.append((v.x, v.y, d, v.net_id, f'via {name(v.net_id)}'))
        for ref, fp in ctx.pcb.footprints.items():
            for p in fp.pads:
                bare = p.pad_type == 'np_thru_hole'
                for x, y, dia in pad_drill_circles(p) if (p.drill or 0) > 0 else ():
                    d = drill + dia / 2 + h2h
                    if bare:
                        d = max(d, r + max(board_hole_clear(ctx.pcb), clr + pad_more(p, clr)) + dia / 2)
                    if d > r + clr + (dia if bare else min(p.size_x, p.size_y)) / 2 + 1e-9:
                        out.append((x, y, d, p.net_id, f'hole {ref}.{p.pad_number}'))
        got = ctx.__dict__['_standing_holes'] = (ctx.base_vias, out)
    return got[1]

