"""The small vias of a finished board: the hole of the fab's standard class wherever there is room, the size asked for as near as there is room; and no hole at the edge of its pad.

    python3 py_router/grow_vias.py IN.kicad_pcb OUT.kicad_pcb --given BOARD.kicad_pcb --via-size MM --via-drill MM [--holes-only]

A fab prices a whole board by its finest feature: one hole of 0.15 mm costs what a hundred cost, and in a thick board it can hardly
be plated. Where the normal via finds no room, a step lays the smallest the fab drills: a fan-out in a narrow field, a plane's tap,
the last try of a net. What stood in its way is often drawn elsewhere later, or goes, and the via stays small. Measured on 603
finished boards: 223 had holes under 0.2 mm where the designer had none, 114 of them five such vias or fewer, 45 a single one.

This runs twice on the board to ship. First for THE HOLES (--holes-only), before the stairs are taken out (pull_straight.py): that
step leads the tracks to the middles of their vias and draws them close round the others, so the vias have to stand where they will
and to have their hole by then. And once more, for the copper round them, when the power tracks have been drawn wide: a ring wider
than the fab asks for takes no room that a supply could use. A via that found no place the first time is asked again there: its
neighbours have moved.

WHICH: a through via smaller than the one asked for, or with a smaller hole. None of the board as it was GIVEN to the run, and none
that a sense group holds. (A lock on one that the given board has not is the bus step's own: it says that no route step moves its
lanes.)

HOW FAR: to the size asked for, else to the largest on the way there (`sizes_between`). The first step is the hole of the fab's
standard class: it takes the board out of the dearer class. Then the ring round it grows to the class's own via, and last comes the
pair asked for. All vias take one step before one takes the next, so that of two side by side neither takes the room that both need
for the first. The two vias by which a pair changes its layer go together: its two lines stay alike.

A VIA WITH NO ROOM FOR THAT HOLE STEPS ASIDE (via_places.StandingVias.aside), ASIDE mm at most, to the nearest place that has it and
from where no track of its net turns back sharply, else the nearest; its tracks are led on to it at 0, 45 or 90 degrees. Mostly it
lacks a few hundredths of a millimetre. No via moves for more copper alone. One whose hole stands in a pad keeps it there, as far inside as it was or whole. The
two vias of a pair go the same way as far, or neither moves, nor does one whose partner has none beside it. And none moves on a net
whose length or shape was asked for.

A HOLE THAT THE EDGE OF A PAD CUTS steps aside as well, at the size its via has by then: the solder of that pad runs down it, or the
pad's rim tears. One whose middle lies in the pad's copper goes whole into it (a via that was set into a pad, to cool it or to feed it,
does not leave it); one that stands beside goes in, or clear of the copper and of its opening in the solder mask, whichever is
nearer; and none for whose sake a track would turn back sharply. Past the hole of the fab's class none grows into the edge of its pad.
One that lies on no solder any more loses the marks for filled and capped, one that has come under it gets them (fab_notes).

WHAT A VIA KEEPS is what it is held to while its net is routed, measured where it stands (via_places.StandingVias): the clearance KiCad
grades it and each neighbour at (net classes, pads' own, the rules of every scope), its hole's distance and theirs, the edge, the areas
and parts that keep vias out, the openings of the solder mask, and it touches no pad of its net that it did not touch before (a via
under solder has to be filled). A POUR OF ANOTHER NET is filled anew round a larger ring: none is parted by it or left on a thread
(via_places.whole, on KiCad's fill), and at the end the model check_connected grades on is asked whether a pad has lost its pour or its
net: the vias that did it go back.

OUT is the board with those vias and the tracks led on to them, everything else of it as it was; none: OUT is IN. The last line,
JSON_SUMMARY, holds {"asked": [size, drill], "small": how many there were, "grown": how many are larger, "full": how many of them as
asked for, "aside": how many stepped aside, "fine": [holes under the standard class's before, now], "cut": [holes cut by a pad's edge
before, now], "left": [those that have one under the standard class's still: {"net", "at", "size", "drill", "held_by"}]}.
"""
import collections
import copy
import json
import math
import os
import re
import sys

from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

NM = 1e-6           # the file's own step: a via that fits exactly fits
#: (mm) by which a ring grows on its way to the class's own via: the step the fab classes' sizes are in, so that a board keeps few sizes
STEP = 0.05
#: (mm) how far a via steps aside at most for the standard class's hole: so much track it adds to its net on a layer, 2 ps, a fifth of what a DDR's byte may
#: differ by. And by what it is tried: a cell of the finest grid boards are routed on, halved
ASIDE, BY = 0.3, 0.025


def sizes_between(now, asked, standard, ring):
    """[(size, hole)], the smallest first: what a via of NOW becomes on its way to ASKED. STANDARD: the via of the fab's standard class; RING: the
    narrowest copper round a hole. The hole takes one step, to that class's or to the one asked for where that is smaller, round it the RING or the
    one it has where that is narrower; then the ring grows to the class's own; ASKED comes last"""
    (s0, d0), (s1, d1) = now, asked
    if s0 > s1 + NM or d0 > d1 + NM or (s1 - s0 < NM and d1 - d0 < NM):
        return []
    hole = min(max(d0, standard[1]), d1)
    size, top, out = max(s0, hole + 2 * min(ring, (s0 - d0) / 2)), min(max(standard[0], s0), s1), []
    while size < top - NM:
        out.append((size, hole))
        size += STEP
    out = [(round(s, 4), round(d, 4)) for s, d in [*out, (top, hole), (s1, d1)]]
    return [q for i, q in enumerate(out) if q not in out[:i] and (q[0] > s0 + NM or q[1] > d0 + NM)]


def standard_class(pcb):
    """((the via of the fab's standard class, its hole), the narrowest ring of its finest class), for as many layers as PCB has"""
    import fab_tiers
    fab_tiers.set_board_thickness(pcb.board_info.board_thickness)
    sizes = fab_tiers.fab_floor_ladder(len(pcb.board_info.copper_layers), 'auto')           # (one alone where the board's own least via is larger than both)
    first, last = sizes[0], sizes[-1]
    return (first['via_diameter'], first['via_drill']), (last['via_diameter'] - last['via_drill']) / 2


def fine_vias(pcb, given, asked=None):
    """[{'net', 'at', 'size', 'drill'}] of PCB's vias that the board GIVEN to the run has not, with a hole finer than the fab's standard class
    drills, and finer than the run was ASKED for"""
    from improvement_gate import also_on
    hole, stays = min(standard_class(pcb)[0][1], asked or math.inf), also_on(pcb, pcb.vias, given, given.vias)
    return sorted(({'net': pcb.nets[v.net_id].name if v.net_id in pcb.nets else '', 'at': [round(v.x, 3), round(v.y, 3)], 'size': v.size, 'drill': v.drill}
                   for v in pcb.vias if v.drill and v.drill < hole - NM and id(v) not in stays), key=lambda q: (q['net'], q['at']))


def twins(pcb, vias):
    """({id(via): the via of VIAS, those of the run, that stands beside it on the other line of its pair, by which the two change their layer side by side: each the
    nearest of the other's, no farther off than two lines that go together}, {the nets of a pair}). Two supplies whose names read as a pair, for one has a pour, are none"""
    from kicad_parser import pour_zones
    from net_queries import find_differential_pairs
    from pull_straight import BESIDE
    poured = {z.net_id for z in pour_zones(pcb.zones)}
    mate = {a: b for q in find_differential_pairs(pcb, ['*']).values() for a, b in ((q.p_net_id, q.n_net_id), (q.n_net_id, q.p_net_id)) if not {a, b} & poured}
    of = collections.defaultdict(list)
    for v in pcb.vias:
        if v.net_id in mate:
            of[v.net_id].append(v)

    def nearest(v):
        return min(of.get(mate.get(v.net_id), ()), key=lambda o: math.hypot(o.x - v.x, o.y - v.y), default=None)
    mine, out = {id(v) for v in vias}, {}
    for v in vias:
        o = nearest(v)
        if o is not None and id(o) in mine and nearest(o) is v and math.hypot(o.x - v.x, o.y - v.y) <= BESIDE:
            out[id(v)] = o
    return out, set(mate)


def _step_by_step(room, groups, steps, held, took, least, upto=None):
    """TOOK {id(via): how many of its STEPS it has} brought as far as there is room for the vias of GROUPS, those of one together, to UPTO at most; HELD {id(via): why
    it goes no farther}. Past the hole of the class, LEAST, no hole grows into the edge of its pad"""
    limits = {id(v): room.most(v) for its in ticking(groups) for v in its}
    for k in range(max(map(len, steps.values()), default=0))[:upto]:
        for its in ticking(groups):
            if any(took[id(v)] != k or len(steps[id(v)]) <= k for v in its):
                continue
            was, why = [(v.size, v.drill) for v in its], ''
            for v in its:
                size, hole = steps[id(v)][k]
                (most, what), (widest, stands) = limits[id(v)]
                why = what if size > most + NM else stands if hole > widest + NM else room.beside(v, size, hole) or (
                    'the edge of its pad' if hole > v.drill + NM and v.drill > least - NM and cut_by_a_pad(room.pcb, v, hole) and not cut_by_a_pad(room.pcb, v) else '')
                if why:
                    break
                room.draw(v, size, hole)
            if why:
                for v, q in zip(its, was):
                    room.draw(v, *q)
                held.update((id(v), why) for v in its)
            else:
                took.update((id(v), k + 1) for v in its)
                for v in its:
                    held.pop(id(v), None)


def _ways(steps):
    """[(dx, dy)], the ways to step aside by each of STEPS mm along x, along y or along both, at 0, 45 and 90 degrees all, ASIDE mm at most, the nearest first"""
    return sorted({(round(i * far, 6), round(j * far, 6)) for far in steps for i in (-1, 0, 1) for j in (-1, 0, 1) if (i or j) and far * math.hypot(i, j) <= ASIDE + NM},
                  key=lambda q: (round(math.hypot(*q), 6), q))


_PLACES = tuple(_ways(n * BY for n in range(1, round(ASIDE / BY) + 1)))


def _depths(pcb, v, x, y):
    """[(how deep (x, y) lies in it, below 0 outside; the pad)] of the soldered pads of V's net near by: those with copper on one side of the board"""
    from check_drc import point_depth_in_pad
    from kicad_parser import pad_has_copper
    return [(point_depth_in_pad(x, y, q), q) for q in pcb.pads_by_net.get(v.net_id, ())
            if not q.drill and pad_has_copper(q) and math.hypot(x - q.global_x, y - q.global_y) < q.size_x + q.size_y + v.size]


def cut_by_a_pad(pcb, v, hole=None):
    """whether the edge of a soldered pad of its net goes through V's hole, or through a HOLE where V stands: the solder runs down there, or the pad's rim tears"""
    return any(abs(deep) < (hole or v.drill) / 2 - NM for deep, _q in _depths(pcb, v, v.x, v.y))


def _whole_or_clear(pcb, v, x, y, hole):
    """whether a HOLE at (x, y) is whole in each soldered pad of V's net, or clear of it and of its opening in the solder mask; whole in the one whose copper V's middle
    lies in: a via that was set into a pad, to cool it or to feed it, does not leave it"""
    from check_drc import point_depth_in_pad
    return all(deep > hole / 2 - NM or deep < NM - hole / 2 - (q.mask_reach or 0.0) and point_depth_in_pad(v.x, v.y, q) <= 0 for deep, q in _depths(pcb, v, x, y))


def _off_the_edge(pcb, v, hole):
    """[(dx, dy)], the ways to step aside by which a HOLE comes just whole into a pad whose edge cuts it where V stands, or just clear of it: a pad may be hardly wider"""
    half = hole / 2
    return _ways(math.ceil(far * 1e6) / 1e6 for deep, q in _depths(pcb, v, v.x, v.y) if abs(deep) < half - NM for far in (half - deep, half + deep + (q.mask_reach or 0.0)))


def _keeps_to_its_pads(pcb, v, x, y, hole):
    """whether no HOLE at (x, y) is nearer to the edge of a pad of its net than V's is where it stands, from the inside or the outside, but where it is clear of it; or it is
    whole or clear where V's is not"""
    from check_drc import point_depth_in_pad
    for q in pcb.pads_by_net.get(v.net_id, ()):
        was, now = point_depth_in_pad(v.x, v.y, q), point_depth_in_pad(x, y, q)
        if now < min(was, hole / 2) - NM if was > 0 else now > max(was, -hole / 2) + NM:
            return _whole_or_clear(pcb, v, x, y, hole)
    return True


def _pours_stay_whole(pcb, config, room, groups, steps, took, was, held, moved):
    """TOOK with every group back to the last step at which no other net's pour is parted by it or left on a thread; one of the vias MOVED (StandingVias.aside's) goes
    back to where it stood where even its first step does that"""
    from kicad_parser import pour_zones
    from via_places import dots, pour_check, whole
    # (each is asked for on the pours as they lie round the vias as they are, those before it as large as they will be)
    at = {id(v): (v.x, v.y) for its in groups for v in its}
    led = {id(s) for its in groups for v in its for s in moved.get(id(v), (0, ()))[1]}
    pcb.segments, now = [s for s in pcb.segments if id(s) not in led], pcb.segments
    for its in groups:
        for v in its:
            room.draw(v, *was[id(v)])
    pours, layers, back = pour_check(pcb, config), sorted({z.layer for z in pour_zones(pcb.zones)}), set()
    for its in ticking(groups):
        k = took[id(its[0])]
        while k and not whole(pours, [q for v in its for q in (*dots(config, v.net_id, *at[id(v)], *steps[id(v)][k - 1], layers), *moved.get(id(v), (0, ()))[1])]):
            k -= 1
            held.update((id(v), "another net's pour") for v in its)
        for v in its:
            took[id(v)] = k
            room.draw(v, *(steps[id(v)][k - 1] if k else was[id(v)]), *(at[id(v)] if k or id(v) not in moved else moved[id(v)][0]))
            if not k and id(v) in moved:
                back.update(id(s) for s in moved.pop(id(v))[1])
    pcb.segments = [s for s in now if id(s) not in back]


def _back_for_the_pours(pcb, brought, was, moved):
    """{id(via)} of BROUGHT, the fewest that go back to what they WERE, and those MOVED to where they stood, for a pad has lost its pour or its net by them
    (pour_guard.back_for_the_pours)"""
    from kicad_parser import pour_zones
    from pour_guard import back_for_the_pours

    def drawn(back):
        out, led = [], {id(s) for i in back if i in moved for s in moved[i][1]}
        for v in pcb.vias:
            if id(v) in back:
                (size, drill), i, v = was[id(v)], id(v), copy.copy(v)
                v.size, v.drill, (v.x, v.y) = size, drill, moved[i][0] if i in moved else (v.x, v.y)
            out.append(v)
        return [s for s in pcb.segments if id(s) not in led], out
    name_of = lambda v: pcb.nets[v.net_id].name                                                             # noqa: E731
    names = sorted({pcb.nets[z.net_id].name for z in pour_zones(pcb.zones) if z.net_id} | {name_of(v) for v in brought if id(v) in moved}) if brought else ()
    return back_for_the_pours(pcb, drawn({id(v) for v in brought}), drawn, names, lambda name: [id(v) for v in brought if name_of(v) != name or id(v) in moved])


def _settle(pcb, config, room, groups, steps, took, was, held, moved):
    """The vias of GROUPS as far as TOOK says, but where a pour or a net would be parted by it (TOOK, HELD, MOVED kept in step); those of one group go back together, and
    so does one that has come into the room of another that went back"""
    groups = [its for its in groups if took[id(its[0])]]
    if not groups:
        return

    def go_back(those, why):
        for v in (v for its in those for v in its):
            at, led = moved.pop(id(v), ((v.x, v.y), ()))
            room.draw(v, *was[id(v)], *at)
            gone = {id(s) for s in led}
            pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if id(s) not in gone], None
            took[id(v)], held[id(v)] = 0, why
    _pours_stay_whole(pcb, config, room, groups, steps, took, was, held, moved)
    pcb._foreign_seg_arr_cache = None
    back = _back_for_the_pours(pcb, [v for its in groups for v in its if took[id(v)]], was, moved)
    go_back([its for its in groups if any(id(v) in back for v in its)], 'a pour or a net that it would part')
    while any(not took[id(its[0])] for its in groups):
        groups, clear = [its for its in groups if took[id(its[0])]], room.tracks_clear()
        late = [its for its in groups if any(room.beside(v, v.size, v.drill) or not clear(moved.get(id(v), (0, ()))[1]) for v in its)]
        go_back(late, 'a via that had to go back')


@a_run
def grow(pcb, config, standard, ring, given, alone=(), rings=True, progress_callback=None):
    """([the vias of PCB that are larger now, or stand elsewhere], [the tracks that lead on to those that stepped aside], what is said of them as the module's
    JSON_SUMMARY has it). CONFIG: what the board holds copper to (`rules_for`), and the via asked for, net by net. STANDARD, RING:
    `sizes_between`'s. GIVEN: the board the run was given. ALONE: {ids of the nets whose tracks stay as they are}: their vias step nowhere. Not RINGS: the holes alone, no more copper round them than they need"""
    from fab_notes import TYPE_VII_STAMP, via_in_pad_sites, via_paste_sites
    from improvement_gate import also_on
    from single_ended_routing import fixed_copper
    from via_places import StandingVias
    say = progress_callback or (lambda *_a: None)
    say(0, 0, 'Small vias drawn larger...')
    name = lambda v: pcb.nets[v.net_id].name                                                               # noqa: E731
    stays, steps, hole = also_on(pcb, pcb.vias, given, given.vias), {}, min(standard[1], config.via_drill)
    own = sorted((v for v in pcb.vias if v.net_id in pcb.nets and v.drill and (v.via_type or 'through') == 'through' and id(v) not in stays and not v.held_by),
                 key=lambda v: (name(v), v.x, v.y, v.size))
    for v in own:
        steps[id(v)] = sizes_between((v.size, v.drill), config.net_via(v.net_id), standard, ring)
    small = [v for v in own if steps[id(v)]]
    fine = lambda: sum(v.drill < hole - NM for v in small)                                                 # noqa: E731
    cut = [v for v in own if cut_by_a_pad(pcb, v)]
    was, held, moved, took = {id(v): (v.size, v.drill) for v in own}, {}, {}, {id(v): 0 for v in own}
    said = {'asked': [config.via_size, config.via_drill], 'small': len(small), 'grown': 0, 'full': 0, 'aside': 0, 'fine': [fine()] * 2, 'cut': [len(cut)] * 2, 'left': []}
    if not small and not cut:
        return [], [], said
    (beside, paired), room = twins(pcb, own), StandingVias(pcb, config)

    def go_aside(its, sizes, more, stands=_keeps_to_its_pads, clean=False):
        """(the vias ITS and those that go with them, why they stay): StandingVias.aside, a via's partner on the other line of its pair as it is, by the same way. MORE: ways
        to ask besides _PLACES"""
        its = its + [o for v in its for o in (beside.get(id(v)),) if o is not None and all(o is not q for q in its)]
        why = ('its length or shape was asked for' if any(v.net_id in alone for v in its) else
               'the other line of its pair has no via beside it' if any(v.net_id in paired for v in its) and len(its) < 2 else
               'it stepped aside before' if any(id(v) in moved for v in its) else '')
        if not why:
            moved.update(room.aside(its, {id(v): sizes.get(id(v)) or (v.size, v.drill) for v in its}, [*_PLACES, *more], stands, clean))
        return its, why
    groups, seen = [], set()
    for v in small:
        o = beside.get(id(v))
        if id(v) not in seen:
            groups.append([v] if o is None or steps[id(o)] != steps[id(v)] else [v, o])
            seen.update(id(q) for q in groups[-1])
    with fixed_copper(pcb):
        _step_by_step(room, groups if rings else [its for its in groups if its[0].drill < hole - NM], steps, held, took, hole, upto=1)
    short, why_not = [its for its in groups if not took[id(its[0])] and its[0].drill < steps[id(its[0])][0][1] - NM], {}
    if short:
        say(0, 0, 'Small vias step aside...')
    for its in ticking(short):
        all_, why = go_aside(its, {id(v): steps[id(v)][0] for v in its}, [q for v in its for q in _off_the_edge(pcb, v, steps[id(v)][0][1])])
        why_not.update((id(v), f' ({why})') for v in its if why)
        if id(its[0]) in moved:
            for v in all_[len(its):]:               # (the partner goes with it as it is: one step, the size it has)
                steps[id(v)] = [(v.size, v.drill)]
                groups[:] = [g for g in groups if all(q is not v for q in g)]
            its[:] = all_
            took.update((id(v), 1) for v in its)
    if rings:
        with fixed_copper(pcb):
            _step_by_step(room, groups, steps, held, took, hole)
    _settle(pcb, config, room, groups, steps, took, was, held, moved)
    # (and the holes that a pad's edge cuts, at the size they have by now)
    now, groups = {id(v): (v.size, v.drill) for v in own}, []
    say(0, 0, "Holes at the edge of a pad step aside...")
    for v in ticking([v for v in own if cut_by_a_pad(pcb, v)]):
        its, why = go_aside([v], {}, _off_the_edge(pcb, v, v.drill), _whole_or_clear, clean=True)
        if not why and id(v) in moved:
            groups.append(its)
    steps, took = {id(v): [now[id(v)]] for v in own}, {id(v): 1 for its in groups for v in its}
    _settle(pcb, config, room, groups, steps, took, now, {}, moved)
    pcb._foreign_seg_arr_cache = pcb._foreign_via_arr_cache = None
    for v in own:                                   # (one that lies on no solder any more need not be filled and capped)
        if id(v) in moved and TYPE_VII_STAMP.items() <= (v.tenting_attrs or {}).items() and not via_in_pad_sites([v], pcb.pads_by_net) and not via_paste_sites([v], pcb):
            v.tenting_attrs = {k: s for k, s in v.tenting_attrs.items() if k not in TYPE_VII_STAMP}
    grown = [v for v in small if (v.size, v.drill) != was[id(v)]]
    said.update(grown=len(grown), full=sum((v.size, v.drill) == config.net_via(v.net_id) for v in grown), aside=len(moved), fine=[said['fine'][0], fine()],
                cut=[len(cut), sum(cut_by_a_pad(pcb, v) for v in own)],
                left=[{'net': name(v), 'at': [round(v.x, 3), round(v.y, 3)], 'size': v.size, 'drill': v.drill, 'held_by': held.get(id(v), '') + why_not.get(id(v), '')}
                      for v in small if v.drill < hole - NM])
    return [v for v in own if (v.size, v.drill) != was[id(v)] or id(v) in moved], [s for v in own if id(v) in moved for s in moved[id(v)][1]], said


def write_vias(text, vias):
    """(TEXT, a board's file, with the vias named by uuid ({uuid: via}) of the size and at the place these have, and without the marks for filled and capped that they
    have no more; how many blocks were changed). The rest of a block stays: its net, its lock, its group"""
    from kicad_parser import _via_blocks
    from kicad_writer import strip_via_protection_in_content
    num, out, pos, n = lambda x: f'{x:.6f}'.rstrip('0').rstrip('.'), [], 0, 0                               # noqa: E731
    for at, block in _via_blocks(text) if vias else ():
        m = re.search(r'\((?:uuid|tstamp)\s+"?([^")\s]+)"?\s*\)', block)
        v = vias.get(m.group(1)) if m else None
        if v is None:
            continue
        new = block
        for token, to in (('size', [v.size]), ('drill', [v.drill]), ('at', [v.x, v.y])):
            new = re.sub(rf'\({token}\s+([-\d.eE+\s]+)\)', lambda m: m.group(0) if all(abs(float(a) - b) < NM / 2 for a, b in zip(m.group(1).split(), to))    # noqa: B023
                         else f"({token} {' '.join(map(num, to))})", new, count=1)                          # noqa: B023
        out += [text[pos:at], new]
        pos, n = at + len(block), n + 1
    marks = {u: [t for t in ('capping', 'filling') if t not in (v.tenting_attrs or {})] for u, v in vias.items()}
    return strip_via_protection_in_content(''.join(out) + text[pos:], {u: ts for u, ts in marks.items() if ts})[0], n


def rules_for(pcb, board, via, clearance=None):
    """(the config `grow` takes for PCB, read from the file BOARD, with VIA (size, drill) as the one asked for; the via of the fab's standard class; the
    narrowest ring)"""
    from finish_rules import rules_of
    from list_nets import board_constraint
    config = rules_of(pcb, board, clearance)
    config.via_size, config.via_drill, config.net_via_sizes = *via, {}
    standard, ring = standard_class(pcb)
    return config, standard, max(ring, board_constraint(board, 'min_via_annular_width') or 0.0)


def said_lines(said):
    """what a run says of `grow`'s SAID"""
    out = [f"{said['grown']} of {said['small']} small via(s) drawn larger, {said['full']} of them as asked for ({said['asked'][0]:g}/{said['asked'][1]:g} mm); "
           f"{said['fine'][0]} -> {said['fine'][1]} with a hole finer than the fab's standard class drills" if said['small'] else 'no via of the run is smaller than asked for']
    if said['cut'][0]:
        out.append(f"{said['cut'][0]} -> {said['cut'][1]} with a hole that the edge of a pad cuts")
    if said['aside']:
        out.append(f"{said['aside']} stepped aside for that")
    by = collections.Counter(q['held_by'] for q in said['left'])
    if by:
        out.append('what holds those: ' + ', '.join(f'{why} ({n})' for why, n in by.most_common()))
        out += [f"  {q['net']} at {q['at'][0]:g}, {q['at'][1]:g}: {q['size']:g}/{q['drill']:g} mm, {q['held_by']}" for q in said['left'][:10]]
    return out


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from fab_notes import ship_via_protection_file, via_snapshot
    from kicad_exact_fill import refill_islands_ex
    from kicad_parser import parse_kicad_pcb
    from finish_rules import CLEARANCE_HELP
    from pull_straight import left_alone, write_tracks
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--given', metavar='BOARD', required=True, help='the board the run was given: a via it has as well stays as it is')
    p.add_argument('--via-size', type=float, required=True, metavar='MM', help='the via the run was asked for')
    p.add_argument('--via-drill', type=float, required=True, metavar='MM', help='its drill')
    p.add_argument('--holes-only', action='store_true', help="only the holes: the fab's standard one for each via that has a finer, and those that a pad's edge cuts "
                   "moved off it; the copper round them waits for a run after the power tracks are drawn wide")
    p.add_argument('--clearance', type=float, metavar='MM', help=CLEARANCE_HELP)
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    pcb.exact_fill_provider = lambda: refill_islands_ex(args.input)[0]
    config, standard, ring = rules_for(pcb, args.input, (args.via_size, args.via_drill), args.clearance)
    alone = {i for i, why in left_alone(pcb, args.input).items() if why != 'a pair'}
    given = parse_kicad_pcb(args.given)
    changed, led, said = grow(pcb, config, standard, ring, given, alone, not args.holes_only, progress_callback=line_callback())
    if not write_tracks(args.input, args.output, pcb, [], led):
        return 1
    with open(args.output, encoding='utf-8', newline='') as f:
        text, n = write_vias(f.read(), {v.uuid: v for v in changed if v.uuid})
    if n != len(changed):
        print(f'ERROR: of {len(changed)} via(s) to draw anew {n} are named in the file', file=sys.stderr)
        return 1
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if said['aside']:
        ship_via_protection_file(args.output, via_snapshot(given.vias, given), quiet=True)
    print('\n'.join('  Vias: ' + s if not s.startswith('  ') else '  ' + s for s in said_lines(said)))
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
