"""The last look at a finished board's tracks: the stairs taken out of them, and each ended in the middle of the pad or the via it goes to.

    python3 py_router/pull_straight.py IN.kicad_pcb OUT.kicad_pcb [--given BOARD] [--clearance MM]

A lane that goes along and aside is drawn in small steps wherever others lie beside it: each kept to the room there was when it
was laid, and stepped where its neighbour stepped. A straight run and a diagonal are as long, and that is how a designer draws
it. The route step's smoothing (pcb_modification.smooth_octolinear_chains) takes such steps out of the tracks it has laid
itself, asking each once: the neighbour that stood in the way may move after it was asked, and what a step before it laid, the
bus step's lanes above all, is never asked. And while it runs it leaves the stairs round a fine-pitch part alone: a pin that
still waits for its copper may need the room for a via (#958). Here every net is laid and none needs the room any more:

- each track ends in the middle of its pad or via (to_middles). The router's search ends on its grid, near it; the smoothing holds
  every corner that lies in a pad, and the end-of-run clean-up takes the piece from there to the middle for superfluous, so that
  the tracks stop beside it, three of four by more than 5 um, one of three by more than 0.1 mm (of designers' one of seven, and one of
  fourteen). An end in a via is taken to its very middle, as KiCad's own check asks (track_not_centered_on_via, ignored unless
  a project asks for it). A track that goes on past a pad is held by it once, at its corner nearest to the middle. Where KiCad's check
  would name it there, by the window in the mask of a ground pad, it ends as far out in its pad as that takes (out_of_windows). What was laid
  to lead a track there is not asked again whether the net needs it (still_leads); a dead bit at a via's rim goes before (rim_bits);
- every track is asked, again and again until none moves: the outermost lane of a bus has room first, then the next. Only a pad
  with no copper of its net yet keeps the room round it, for one via with a track beside it (the distance of #2294): where this
  is not the last step after all, a later one needs it there;
- a way is changed for one that is shorter, or as long with fewer corners, at 0, 45 and 90 degrees, clear of all that the
  router keeps clear of (pcb_modification.track_clears_fn) and of the bare openings of the mask, and that cuts no other net's
  pour in two, though another layer may join the parts;
- the two tracks of a PAIR are pulled together, where both run the same way at one distance, but for what the grid they were laid
  on makes of it (pull_pairs, ON_GRID): the line half way between them is pulled as a single track is, and both are drawn from it, or
  neither. A piece that stays keeps its distance, a new one has the distance the two go at most of their way, or have along the line of one
  that stays, but none is laid on which they run nearer to each other than they may (least_apart); and they come out no
  more different in length. Where they do not -- one turns into its pad, the two were laid as singles --, either goes by
  itself like a single track, where no more of the pair's way comes out apart, or nearer than its class or a rule asks, and the two no more
  different in length;
- of a net that was pulled, what joins nothing any more goes, as the route step takes it out of its own copper; and of a net with a
  pour, which that step leaves alone there, the bits that lie whole in a pad (crumbs);
- NONE IS LEFT AT AN ODD ANGLE, however short: the passes after the search shift a corner by some microns, and the last bit to a middle off
  the grid runs as it comes. A piece at no multiple of 45 degrees counts as long as the way at 0, 45 and 90 it should be, or no such way
  would ever be taken for it (octolinear_ways); what no pull reaches is mended bit by bit (odd_bits), and what has no clear way is said;
- no corner stays square that has room for a cut (cut_corners): where the whole way across is not free the two legs stayed at a right
  angle, 6 to 46 a board, where the boards that people draw have none to four;
- a track leaves a pin by its end and not into the narrow gap to the next one (by_the_short_side), where solder creeps along the two: the nearest
  way out of a pin is over its long side as often as not. Two neighbours of one net are joined outside, round their ends;
- a line stands 0.3 mm off a soldered pin that it passes, or as far as it has room on its other side (off_the_pins): pulled straight it leans on
  what it goes round, at the least distance, and beside a pin that is soldered in by hand or on a wave that is where solder bridges;
- vias, pads and joints stay where they are, and so does the copper whose shape was asked for: the tracks of the board the run
  was GIVEN, locked or held ones among them, matched groups and nets of a declared impedance (protected_nets), and a net that a
  length or skew rule of the board holds and that keeps to it now. So do tracks in their own net's pour, on its layer: what they
  join in passing no check here sees. A lock the GIVEN board has not is the run's own, on a lane the later steps are to leave
  where it is: the lane is pulled, and what comes for it is locked as it was. Without --given every lock is the user's, and so is
  every way that ends loose, an antenna drawn as a track, a line to measure at, a spur (loose_ways): it stays as it is drawn;
- the same tracks in another order in the file, as KiCad saves them, or each drawn the other way, come out the same.
"""
import json
import math
import os
import sys

from finish_rules import CLEARANCE_HELP, rules_of  # noqa: F401  (match_lengths asks for both here)
from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Times a track is asked at most in one pass. A way is taken where it is shorter, or as long with fewer corners, so that it comes to an end by itself; but of lanes side by side
#: each may have to wait for the one beside it, a round each. (4 to 25 on boards of up to 460 nets, the later rounds a few nets each.)
ROUNDS = 100

#: Times the whole of it is done at most: the ends led, the tracks pulled, what joins nothing any more taken out, which may free a corner of its own net or the room of
#: another's way. (Nothing was left to do after 2 to 4.)
PASSES = 6
#: (mm) how far a line is to stand off a soldered pin, the widest first: what designers keep, and what is still worth a move
STAND_OFF = (0.3, 0.25, 0.2, 0.15)
#: how often the lines beside pins are asked at most: one that moved makes room for the next. None moves back, so it ends by itself (after 3 to 6)
ROUNDS_OFF = 20

#: (mm) What moved farther than this from the box round a run is in none of its ways (by_what_moved)
NEIGHBOURS = 4.0

#: How many pieces of a run are straightened as one, and how many once a run is left whose ways, all together, would part a pour or a net
WHOLE, PART = 100, 8

#: Why protected_nets holds a net whose way is to be kept but whose shape nobody asked for: a lane of the bus step
LANES = ('bus', 'router bus')

#: (mm between the middles) Two members of a pair farther apart than this do not go together
BESIDE = 1.0
#: (mm) By how much a pour's neck has to stay wider than its least width where NARROW asks (_Exchange)
NECK = 0.02
#: (mm) What two distances may differ by and be one, and how far two members have to run beside each other where a stretch begins and ends
SAME, BEGIN = 1e-3, 0.02
#: (mm) ...and by what the grid the two were laid on may make of one distance: 0.2 mm apart on a straight they stand 0.212 apart on a diagonal, the nearest to it there, and
#: 0.3 at the tip of a bend: up to a cell of 0.1 mm
ON_GRID = 0.1 + SAME
#: (mm) A track that runs past a via's middle no farther aside than this is drawn to the middle itself: KiCad asks for the point to its last digit
KICAD_HAIR = 2.5e-3
#: (mm along either track) How far from a square corner it is cut, the farthest that is clear of these where the whole way across is not. They bound the effort alone
CUTS = (5.0, 3.0, 2.0, 1.5, 1.0, 0.8, 0.6, 0.5, 0.45, 0.4, 0.35, 0.3, 0.25, 0.2, 0.15, 0.1)


class _OfNet(dict):
    """{net id: what of ITS {net id: [..]} is that net's, by place (geometry_utils.ByPlace)}, each net's made when it is first asked for"""

    def __init__(self, its):
        super().__init__()
        self.lists = its

    def __missing__(self, net_id):
        from geometry_utils import ByPlace
        self[net_id] = got = ByPlace(self.lists.get(net_id, ()))
        return got


def _less_joined(pcb, net_id, vias, had, has):
    """whether the tracks HAS join a net less than those it HAD: more of its pads hang apart, or it lies in more pieces. (Without its pours: what they join no pass here reads)"""
    from check_connected import check_net_connectivity

    def apart(tracks):
        r = check_net_connectivity(net_id, tracks, vias, pcb.pads_by_net.get(net_id, []), [], pcb_data=pcb)
        return len(r.get('disconnected_pads') or ()), r.get('num_components') or 1
    now = apart(has)
    if now == (0, 1):                               # (whole: how it was makes no odds)
        return False
    was = apart(had)
    return now[0] > was[0] or now[1] > was[1]


def loose_ways(pcb):
    """{id(track)}: the tracks of every way that ends where no copper of its net stands, from that end back to the first pad, via or third track"""
    from check_drc import point_to_pad_distance
    from connectivity import end_touches
    from geometry_utils import point_to_segment_distance, via_on_layer
    from kicad_parser import pad_is_plated_through
    key, lies, vias, out = lambda p: (round(p[0], 3), round(p[1], 3)), {}, {}, set()                         # noqa: E731
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                            # noqa: E731
    for s in pcb.segments:
        if s.net_id:
            lies.setdefault((s.net_id, s.layer), []).append(s)
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    vias, pads, tracks = _OfNet(vias), _OfNet(pcb.pads_by_net), _OfNet(lies)

    def stands(e, s):
        """whether a via or a pad of the net stands at the end E of its track S"""
        return any(end_touches(math.dist(e, (v.x, v.y)), s.width, v.size) and via_on_layer(v, s.layer) for v in vias[s.net_id].near(s.width / 2, e)) or any(
            (s.layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)) and end_touches(point_to_pad_distance(*e, q), s.width, 0.0) for q in pads[s.net_id].near(s.width / 2, e))
    for its in lies.values():
        at = {}
        for s in its:
            for e in {key(e) for e in ends(s)}:
                at.setdefault(e, []).append(s)
        for s in its:
            for e in ends(s):
                if len(at[key(e)]) > 1 or stands(e, s) or any(
                        o is not s and end_touches(point_to_segment_distance(*e, *ends(o)[0], *ends(o)[1]), s.width, o.width) for o in tracks[s.net_id, s.layer].near(s.width / 2, e)):
                    continue
                t = s
                while t is not None and id(t) not in out:
                    out.add(id(t))
                    e = next((q for q in ends(t) if key(q) != key(e)), e)
                    t = next((o for o in at[key(e)] if o is not t), None) if len(at[key(e)]) == 2 and not stands(e, t) else None
    return out


def cut_tails(pcb, nets, free, settled=None):
    """A TRACK THAT RUNS PAST WHAT IT JOINS, of the NETS: where a track is drawn nearer to its pads, another of its net that ended on it crosses it now and goes on to
    where it was; an escape laid before the rest passes over the via or the pad the route took. Joined all the same, and a loose end to KiCad (track_dangling). Such
    an end of a track of FREE {id: the track}, with no copper of the net at it (a mere touch is no joint, to KiCad neither: connectivity.end_touches), is cut back to the first of the
    net's tracks (its middle line), vias and pads that the track meets from there. One that meets none before its other end is taken out, and after it what ends loose then: a dead way goes whole; but not on a net with a pad
    still open, which it may lead to. FREE is kept in step. How many. SETTLED: as to_middles has it, of the nets of which nothing was to be cut"""
    from check_connected import check_net_connectivity
    from check_drc import point_to_pad_distance
    from connectivity import end_touches
    from geometry_utils import ByPlace, point_to_segment_distance, via_on_layer
    from kicad_parser import Segment, pad_is_plated_through, pour_zones
    from pcb_modification import AT_BOUND, as_it_stands
    key, count, tracks, barrels = lambda x, y: (round(x, 3), round(y, 3)), 0, {}, {}                        # noqa: E731
    poured = {(z.net_id, z.layer) for z in pour_zones(pcb.zones)}
    for its, of in ((pcb.segments, tracks), (pcb.vias, barrels)):
        for it in its:
            of.setdefault(it.net_id, []).append(it)
    for net_id in sorted(nets):
        segs, vias, pads = tracks.get(net_id, []), barrels.get(net_id, []), pcb.pads_by_net.get(net_id, ())
        todo = [s for s in segs if id(s) in free and not s.graphic and not getattr(s, 'arc', 0) and (net_id, s.layer) not in poured]
        if not todo or settled is not None and as_it_stands(settled, net_id, segs, vias, [id(s) in free for s in segs]):
            continue
        its, vias_at, pads_at, done, whole = ByPlace(segs), ByPlace(vias), ByPlace(pads), 0, None
        while todo:
            s = todo.pop()
            for e, far in (((s.start_x, s.start_y), (s.end_x, s.end_y)), ((s.end_x, s.end_y), (s.start_x, s.start_y))):
                half, mm = s.width / 2, math.dist(e, far)
                # (a line the board draws with the net too)
                if mm < AT_BOUND or any(o is not s and o.layer == s.layer and end_touches(point_to_segment_distance(*e, o.start_x, o.start_y, o.end_x, o.end_y), s.width, o.width)
                                        for o in its.near(half, e)) \
                        or any(end_touches(math.dist(e, (v.x, v.y)), s.width, v.size) and via_on_layer(v, s.layer) for v in vias_at.near(half, e)) \
                        or any((s.layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)) and end_touches(point_to_pad_distance(*e, q), s.width, 0.0) for q in pads_at.near(half, e)):
                    continue
                dx, dy = (far[0] - e[0]) / mm, (far[1] - e[1]) / mm
                foot = lambda x, y: min(max((x - e[0]) * dx + (y - e[1]) * dy, 0.0), mm)                    # noqa: B023, E731
                others = [o for o in its.near(half, e, far) if o is not s and o.layer == s.layer]
                # (how far from the loose end the track meets each: beside a via's or a pad's middle, touching its copper)
                at = [foot(v.x, v.y) for v in vias_at.near(half, e, far) if via_on_layer(v, s.layer) and point_to_segment_distance(v.x, v.y, *e, *far) < v.size / 2 + half - 1e-3]
                at += [t for t, q in ((foot(q.global_x, q.global_y), q) for q in pads_at.near(half, e, far) if s.layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q))
                       if point_to_pad_distance(e[0] + dx * t, e[1] + dy * t, q) < half - 1e-3]
                for o in others:
                    ox, oy = o.end_x - o.start_x, o.end_y - o.start_y
                    den = dx * oy - dy * ox
                    if abs(den) > 1e-9:
                        t = ((o.start_x - e[0]) * oy - (o.start_y - e[1]) * ox) / den
                        u = ((o.start_x - e[0]) * dy - (o.start_y - e[1]) * dx) / den
                        if AT_BOUND < t <= mm + AT_BOUND and -1e-6 <= u <= 1 + 1e-6:
                            at.append(t)
                    # (and one that ends in its copper, a hair beside its middle: cut away past that, the two ends lay side by side)
                    at += [foot(*p) for p in ((o.start_x, o.start_y), (o.end_x, o.end_y)) if point_to_segment_distance(*p, *e, *far) < half - 1e-3]
                met = min(at, default=mm)
                if met > mm - AT_BOUND:
                    if not at and not any(key(*far) in (key(o.start_x, o.start_y), key(o.end_x, o.end_y)) for o in others):
                        continue
                    if whole is None:
                        whole = not check_net_connectivity(net_id, segs, vias, pads, [z for z in pcb.zones if z.net_id == net_id], pcb_data=pcb).get('disconnected_pads')
                        if settled is not None:
                            settled.pop(net_id, None)       # (what its pour joins hangs on the copper of other nets too)
                    if not whole:
                        continue
                cut = (round(e[0] + dx * met, 6), round(e[1] + dy * met, 6))
                new = [] if key(*cut) == key(*far) else [Segment(*far, *cut, s.width, s.layer, net_id)]
                its.drop(s)
                for n in new:
                    its.add(n)
                    free[id(n)] = n
                    todo.append(n)
                if not new:                         # (what it hung on may end loose there now)
                    todo += [o for o in its.near(0.0, far) if id(o) in free and o.layer == s.layer and key(*far) in (key(o.start_x, o.start_y), key(o.end_x, o.end_y))
                             and all(o is not t for t in todo)]
                done += 1
                break
        if done:
            if settled is not None:
                settled.pop(net_id, None)
            its = its.its
            if _less_joined(pcb, net_id, vias, segs, its):
                continue
            stay, had = {id(s) for s in its}, {id(s) for s in segs}
            pcb.segments = [s for s in pcb.segments if s.net_id != net_id or id(s) in stay] + [s for s in its if id(s) not in had]
            pcb._foreign_seg_arr_cache = None
            count += done
    return count


def left_alone(pcb, board):
    """{net id: why its tracks stay as they are} (the module's text)"""
    from check_drc import _length_rule_pass, _pair_rule_pass
    from cleanup_pipeline import _length_window_net_ids, _skew_bound_net_ids
    from net_queries import find_differential_pairs
    from protected_nets import impedance_reapplies, read_for_pcb_data, read_impedance_for_pcb_data
    out = {i: 'a pair' for q in find_differential_pairs(pcb, ['*']).values() for i in (q.p_net_id, q.n_net_id)}
    broken = []
    for grade in (_length_rule_pass, _pair_rule_pass):
        grade(board, pcb, None, broken, True)
    broken = {v.get('net1') for v in broken}
    out.update((i, 'a length or skew rule') for i in _skew_bound_net_ids(pcb) | _length_window_net_ids(pcb)
               if pcb.nets[i].name not in broken)
    kept = {n for n, why in read_for_pcb_data(pcb, board).items() if why not in (*LANES, 'diff-pair')}
    kept |= {n for n, spec in read_impedance_for_pcb_data(pcb, board).items() if impedance_reapplies(spec)}
    out.update((i, 'matched or of a declared impedance') for i, n in pcb.nets.items() if n.name in kept)
    return out


def beside_windows(pcb):
    """short(point, track): how far (mm, 0 or less: not at all) copper as wide as the track stands, at the point on its layer, inside of what KiCad's check asks by a window in
    the mask of another net's pad (mask_openings.set_reach). Nothing lies bare there, and the router leaves the ring open where a pin needs it. None on a board without one"""
    from check_drc import point_to_pad_distance
    from mask_openings import keep
    windows = [p for ps in pcb.pads_by_net.values() for p in ps if getattr(p, 'mask_window', None)]
    if not windows:
        return None

    def short(at, s):
        # (a pad asks for nothing on the side its mask is not on, nor of copper wider than its margin)
        asked = [(p, keep(p, s.layer, s.width, by_kicad=True)) for p in windows if p.net_id != s.net_id]
        return max((ring + s.width / 2 - point_to_pad_distance(*at, p) for p, ring in asked if ring > 0), default=0.0)
    return short


def out_of_windows(pcb, nets, free):
    """AN END STAYS OUTSIDE OF WHAT KICAD ASKS BY A WINDOW IN THE MASK where its pin reaches so far: the middle of a pin beside a ground pad may stand inside of it. A track of FREE
    {id: the track}, of one of the NETS, that comes from outside and ends there in the copper of its pad ends at the ring, in the pad still; one that ends in a via too stays, and
    so does one whose pad lies in the ring whole. How many; FREE is kept in step"""
    from check_drc import point_depth_in_pad
    from geometry_utils import via_on_layer
    from kicad_parser import Segment, pad_has_copper
    from pcb_modification import AT_BOUND
    short, vias, n = beside_windows(pcb), {}, 0
    if short is None:
        return 0
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    for i, s in enumerate(pcb.segments):
        if id(s) not in free or s.net_id not in nets:
            continue
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        far, e = (a, b) if short(b, s) > AT_BOUND else (b, a)
        if short(e, s) <= AT_BOUND or short(far, s) > -AT_BOUND:
            continue
        lo, hi = 0.0, 1.0                           # (from outside to its end: it comes nearer to the pad all the way, whose copper has no hollow)
        while (hi - lo) * math.dist(far, e) > AT_BOUND:
            t = (lo + hi) / 2
            lo, hi = (t, hi) if short((far[0] + (e[0] - far[0]) * t, far[1] + (e[1] - far[1]) * t), s) < -SAME else (lo, t)
        p = tuple(round(u + (v - u) * lo, 6) for u, v in zip(far, e))
        if any(math.dist(p, (v.x, v.y)) <= v.size / 2 + s.width / 2 and via_on_layer(v, s.layer) for v in vias.get(s.net_id, ())) or not any(
                pad_has_copper(q) and s.layer in q.layers and min(point_depth_in_pad(*e, q), point_depth_in_pad(*p, q)) > AT_BOUND for q in pcb.pads_by_net.get(s.net_id, ())):
            continue
        del free[id(s)]
        pcb.segments[i] = t = Segment(*far, *p, s.width, s.layer, s.net_id)
        t.locked, free[id(t)], n = s.locked, t, n + 1
    if n:
        pcb._foreign_seg_arr_cache = None
    return n


def to_middles(pcb, config, nets, free, least=0.0, over=True, laid=None, settled=None):
    """EACH TRACK ENDS IN THE MIDDLE of the pad or the via it goes to. An end of a track of FREE {id: the track}, of one of the NETS, that stands in the copper of
    a pad or a via of its net beside its middle is taken there, the first way that is clear: the track itself drawn on (or cut back) where it runs at the middle; the
    track moved over beside itself, its corner along the one before it (the way of #2296); a piece or two led on from its end, straight or by an elbow, of which the
    pulling then makes one way with what comes before. {net id: how many ends}; FREE is kept in step. In a pad an end that lies on another track of the net is that
    track's branch, and stays, and so does one within LEAST mm of the middle; for one within MIDDLE_NEAR of it no piece is led on. In a via, whose very middle KiCad
    asks for, every end is taken there, and the corner of a track that only passes gets a piece to it. Not OVER: no track is moved over (one of a pair, whose
    distance from the other it would change), and none where that would cut a pour in two. What other copper of the net touches a track that goes, it touches the one
    that comes, and a net less joined than it was keeps its tracks. No end goes to a pad's middle that stands in the ring of a window (out_of_windows).
    LAID {id: (a piece led on, the end it leads on from)} takes note of what comes so (still_leads).
    SETTLED: a dict the caller keeps from lap to lap (as_it_stands): a net none of whose ends was to go anywhere and that stands as it did is passed over."""
    import eight_ways
    from check_drc import point_depth_in_pad, point_to_pad_distance, segment_to_pad_copper_distance
    from clean_angles import ASIDE, clean_ways
    from geometry_utils import ByPlace, point_to_segment_distance, segment_to_segment_distance_seg as segment_to_segment_distance, via_on_layer
    from kicad_parser import Segment, pad_has_copper, pad_is_plated_through
    from pcb_modification import AT_BOUND, MIDDLE_NEAR, as_it_stands, clears_in_place, track_clears_fn
    from pour_guard import PourSplitCheck
    in_it = ASIDE + AT_BOUND                        # (how near to a pad's middle an end is as good as in it)
    clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
    short = beside_windows(pcb)
    pours, tracks = PourSplitCheck(pcb, base, by_layer=True), lambda way, s: [Segment(*a, *b, s.width, s.layer, s.net_id) for a, b in zip(way, way[1:])]  # noqa: E731
    key = lambda x, y: (round(x, 3), round(y, 3))                                                           # noqa: E731
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                            # noqa: E731
    segs, vias, led = {}, {}, {}
    for s in pcb.segments:
        if s.net_id in nets:
            segs.setdefault(s.net_id, []).append(s)
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    for net_id in ticking(sorted(segs, key=lambda i: pcb.nets[i].name)):
        if settled is not None and as_it_stands(settled, net_id, segs[net_id], vias.get(net_id, ()), [id(s) in free for s in segs[net_id]], least, over):
            continue
        # (a piece that begins and ends in one micron is none, to all that reads tracks by their corners)
        its = [s for s in segs[net_id] if id(s) not in free or key(s.start_x, s.start_y) != key(s.end_x, s.end_y)]
        at, its_at, vias_at = {}, ByPlace(its), ByPlace(vias.get(net_id, ()))
        pads_at = ByPlace(q for q in pcb.pads_by_net.get(net_id, ()) if q.size_x and q.size_y and pad_has_copper(q))
        on_layer = lambda q, layer: layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)       # noqa: E731
        for s in its:
            for q in {key(*e) for e in ends(s)}:
                at.setdefault((s.layer, q), []).append(s)
        may_go = lambda s: id(s) in free and any(s is o for o in at.get((s.layer, key(s.start_x, s.start_y)), ())) and not s.graphic and not getattr(s, 'arc', 0)  # noqa: E731
        beyond = lambda s, p: next((q for q in ends(s) if key(*q) != key(*p)), p)                             # noqa: E731

        def before(s, e):
            """[the track S, those before it on its way to its end E]"""
            found = [s]
            while True:
                e = beyond(s, e)
                s = next((o for o in at[s.layer, key(*e)] if all(o is not f for f in found)), None) if len(at[s.layer, key(*e)]) == 2 else None
                if s is None:
                    return found
                found.append(s)

        def in_via(s, e, rim=AT_BOUND):
            """[(how far off it, the middle)] of the vias in whose copper the end E of S stands, or no farther than RIM from it"""
            return [(round(math.dist(e, (v.x, v.y)), 6), (v.x, v.y)) for v in vias_at.near(s.width / 2, e) if math.dist(e, (v.x, v.y)) <= v.size / 2 + rim and via_on_layer(v, s.layer)]

        def in_pad(s, e):
            """[(how far outside of it, the middle)] of the pads whose copper the end E of S touches"""
            on = [(-point_depth_in_pad(*e, q), (q.global_x, q.global_y), q) for q in pads_at.near(s.width / 2, e) if on_layer(q, s.layer)
                  and math.dist(e, (q.global_x, q.global_y)) < q.size_x + q.size_y + s.width]
            return [(round(out, 6), c) for out, c, q in on if out <= s.width / 2 + AT_BOUND and point_depth_in_pad(*c, q) > 0]

        def on_a_track(s, e):
            """[the other tracks of the net in whose copper the end E of S lies]"""
            return [o for o in its_at.near(0.0, e) if o is not s and o.layer == s.layer and not o.graphic
                    and point_to_segment_distance(*e, o.start_x, o.start_y, o.end_x, o.end_y) <= o.width / 2 + AT_BOUND]

        def middle(s, e):
            """(the middle that the end E of S is to go to, how near an end is as good as in it), None where it is there, or in none, or where the track comes from that
            middle or out of that pad or via: a tail, which leads nowhere"""
            # (an end that only touches a via, by the side of the track, goes to the middle as one inside it does, where nothing else is at it)
            on = in_via(s, e) or len(at[s.layer, key(*e)]) == 1 and not in_pad(s, e) and not on_a_track(s, e) and in_via(s, e, s.width / 2 - AT_BOUND)
            if on:
                c, near = min(on)[1], 0.0
                if min(on)[0] <= AT_BOUND:
                    return None
            else:
                on = in_pad(s, e)
                if not on or any(math.dist(e, c) <= max(in_it, least) for _out, c in on):
                    return None
                c, near = min(on)[1], in_it
                if short is not None and short(c, s) > AT_BOUND:
                    return None
            for t in before(s, e):
                s, e = t, beyond(t, e)
                if math.dist(e, c) <= (near or AT_BOUND):
                    return None
            return None if any(c == q for _off, q in (in_pad if near else in_via)(s, e)) else (c, near)

        def led_in(s, e, c):
            """whether the corner E of S lies on a track's way to C, a via's middle, inside the via's copper"""
            v = next(v for v in vias_at.near(0.0, c) if (v.x, v.y) == c)
            for s in at[s.layer, key(*e)]:
                p, seen = e, []
                while s is not None and all(s is not o for o in seen) and math.dist(beyond(s, p), c) <= v.size / 2 + AT_BOUND:
                    p = beyond(s, p)
                    if key(*p) == key(*c):              # (one less than a micron beside it is taken there itself)
                        return True
                    seen.append(s)
                    s = next((o for o in at[s.layer, key(*p)] if o is not s), None) if len(at[s.layer, key(*p)]) == 2 else None
            return False

        def still_touched(old, way):
            """whether all copper of the net that touches one of the tracks OLD touches the WAY that comes for them as well, no less near"""
            layer, half = old[0].layer, old[0].width / 2
            by = half, *(e for t in old for e in ends(t))
            for off, reach in [(lambda *l, v=v: point_to_segment_distance(v.x, v.y, *l), v.size / 2) for v in vias_at.near(*by) if via_on_layer(v, layer)] + [
                    (lambda *l, q=q: segment_to_pad_copper_distance(*l, q), 0.0) for q in pads_at.near(*by) if on_layer(q, layer)] + [
                    (lambda *l, o=o: segment_to_segment_distance(o, Segment(*l, 0.0, layer, net_id)), o.width / 2) for o in its_at.near(*by) if o.layer == layer and all(o is not t for t in old)]:
                was = min(off(*a, *b) for a, b in map(ends, old))
                if was < half + reach - AT_BOUND and min(off(*a, *b) for a, b in zip(way, way[1:])) > max(was, 1e-3) + AT_BOUND:
                    return False
            return True

        def taken_to(s, e, c, near, alone):
            """([the tracks that go], [the points of the way that comes, ..]) of the first way, or None. ALONE: no other track ends there"""
            far = beyond(s, e)
            lies = lambda way, old=(far, e): clears_in_place(clears, config, way, old, s.layer, net_id, s.width)  # noqa: E731
            if alone and eight_ways.straight(far, e, SAME):
                dx, dy = _way(far, e)
                on = (c[0] - far[0]) * dx + (c[1] - far[1]) * dy
                foot = (round(far[0] + on * dx, 6), round(far[1] + on * dy, 6))
                way = [far, foot if near else c]
                if on > in_it and math.dist(foot, c) <= (near or KICAD_HAIR) and lies(way) and still_touched([s], way):
                    return [s], way
                o = next(iter(before(s, e)[1:]), None)
                if over and o is not None and may_go(o) and abs(o.width - s.width) < 1e-6 and not any(math.dist(far, (v.x, v.y)) < 1e-3 for v in vias_at.near(0.0, far)) \
                        and not any(on_layer(q, s.layer) and point_to_pad_distance(*far, q) <= s.width / 2 + AT_BOUND for q in pads_at.near(s.width / 2, far)):
                    back = beyond(o, far)
                    ux, uy = _way(back, far)
                    den = dx * uy - dy * ux
                    if abs(den) > 1e-6 and eight_ways.straight(back, far, SAME):
                        t = (dx * (c[1] - back[1]) - dy * (c[0] - back[0])) / den        # (how far along the track before the corner comes to stand)
                        way = [back, (round(back[0] + t * ux, 6), round(back[1] + t * uy, 6)), c]
                        if t >= min(2 * MIDDLE_NEAR, math.dist(back, far)) - 4 * AT_BOUND and (c[0] - way[1][0]) * dx + (c[1] - way[1][1]) * dy > in_it and lies(way, (back, far, e)) \
                                and still_touched([s, o], way) and not pours.cut(net_id, s.layer, s.width, [s, o], tracks(way, s)):
                            return [s, o], way
            if near and math.dist(e, c) <= MIDDLE_NEAR:
                return None
            ways = [w for w in clean_ways(e, c, beside=eight_ways.HAIR) if len(w) <= 3]
            # (the last bit of a way, as near to a pad's middle as good, is none; one within a hair of a via's goes there at once)
            bit = lambda w: math.dist(*w[-2:]) <= (near or KICAD_HAIR)                                      # noqa: E731
            ways = [(w[:-1] if near else [w[0], c]) if len(w) == 3 and bit(w) else w for w in sorted(ways, key=lambda w: not bit(w))]
            ways = [w for w in ways if lies(w)]
            # (not over a corner another track has there: the two would hold one another)
            way = next((w for w in ways if not any((s.layer, key(*p)) in at for p in w[1:-1])), None) or next(iter(ways), None)
            return way and ([], way)
        todo, new, taken = list(reversed(its)), [], 0
        while todo:
            s = todo.pop()
            for e in ends(s):
                if not may_go(s):
                    continue
                c, near = middle(s, e) or (None, None)
                here = at[s.layer, key(*e)]
                if c is None or len(here) > 1 and (near or key(*e) != key(*c) and led_in(s, e, c)):
                    continue
                across = on_a_track(s, e)
                if near and across and not {id(o) for o in across} <= {id(o) for o in before(s, e)}:
                    continue
                if settled is not None:
                    settled.pop(net_id, None)       # (whether it can go there hangs on the copper of other nets too)
                # (less than a micron beside a via's middle: every track of the joint itself ends there)
                old, way = ([s], [beyond(s, e), c]) if not near and key(*e) == key(*c) else taken_to(s, e, c, near, len(here) == 1) or (None, None)
                there = lambda p, q: any({key(*r) for r in ends(t)} == {key(*p), key(*q)} for t in at.get((s.layer, key(*p)), ()))  # noqa: E731
                if not way or not old and all(there(p, q) for p, q in zip(way, way[1:])):
                    continue
                taken += 1
                for o in old:
                    its_at.drop(o)
                    for q in {key(*p) for p in ends(o)}:
                        at[s.layer, q] = [t for t in at[s.layer, q] if t is not o]
                come = tracks(way, s)
                if laid is not None and not old:
                    laid.update((id(t), (t, way[0])) for t in come)
                pours.commit(net_id, old, come)
                for t in come:
                    new.append(t)
                    its_at.add(t)
                    free[id(t)] = t
                    for k in {key(*p) for p in ends(t)}:
                        at.setdefault((s.layer, k), []).append(t)
                    if old:
                        todo.append(t)              # (whose other end may be one too)
        if taken:
            its = its_at.its
            stay = {id(s) for s in its}
            if _less_joined(pcb, net_id, vias.get(net_id, ()), segs[net_id], its):
                pours.commit(net_id, [t for t in new if id(t) in stay], [s for s in segs[net_id] if id(s) not in stay])
                continue
            led[net_id] = taken
            pcb.segments = [s for s in pcb.segments if s.net_id != net_id or id(s) in stay] + [t for t in new if id(t) in stay]
            pcb._foreign_seg_arr_cache = None
    return led


def still_leads(pcb, laid):
    """{id} of the pieces LAID (to_middles) that still lead a track on: they lie on the board, and a track that is none of them ends where their way began. Such a piece is not
    asked again whether the net needs it: it was laid to end a track in the middle, and whoever knew it by its shape alone took it out, for the next pass to lay it once more"""
    key, here, ends = lambda p: (round(p[0], 3), round(p[1], 3)), {id(s) for s in pcb.segments}, set()       # noqa: E731
    for s in pcb.segments:
        if id(s) not in laid:
            ends |= {(s.net_id, s.layer, key((s.start_x, s.start_y))), (s.net_id, s.layer, key((s.end_x, s.end_y)))}
    return {i for i, (t, e) in laid.items() if i in here and (t.net_id, t.layer, key(e)) in ends}


def rim_bits(pcb, nets, free, idle):
    """A BIT AT THE RIM OF A VIA JOINS NOTHING: a track of FREE whose two ends touch one and the same via, and that touches nothing else of its net, goes, where the via joins two
    layers without it. Else the via would stand there idle, which is for the step that laid it to take out, with the line that leads to it: such a bit stays as it is, noted in
    IDLE {id}, or it would be led to the via's middle, taken out and laid again. How many went"""
    from geometry_utils import segment_to_segment_distance_seg as apart, via_on_layer
    from check_drc import segment_to_pad_copper_distance
    from check_weird import via_support_parts
    from kicad_parser import pad_is_plated_through
    from pcb_modification import AT_BOUND
    vias, lies, gone = {}, {}, set()
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    for s in pcb.segments:
        lies.setdefault((s.net_id, s.layer), []).append(s)
    vias, tracks, pads = _OfNet(vias), _OfNet(lies), _OfNet(pcb.pads_by_net)
    for s in pcb.segments:
        a, b, half = (s.start_x, s.start_y), (s.end_x, s.end_y), s.width / 2
        if s.net_id not in nets or id(s) not in free:
            continue
        on = [v for v in vias[s.net_id].near(half, a, b) if via_on_layer(v, s.layer) and min(math.dist(a, (v.x, v.y)), math.dist(b, (v.x, v.y))) <= v.size / 2 + half + AT_BOUND]
        if len(on) == 1 and max(math.dist(p, (on[0].x, on[0].y)) for p in (a, b)) <= on[0].size / 2 + half + AT_BOUND and not any(
                o is not s and apart(s, o) <= half + o.width / 2 + AT_BOUND for o in tracks[s.net_id, s.layer].near(half, a, b)) and not any(
                (s.layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)) and segment_to_pad_copper_distance(*a, *b, q) <= half + AT_BOUND
                for q in pads[s.net_id].near(half, a, b)):
            _span, fixed, by = via_support_parts(on[0], [o for ss in (t for (n, _l), t in lies.items() if n == s.net_id) for o in ss if o is not s and id(o) not in gone],
                                                 pcb.pads_by_net.get(s.net_id, ()), [z for z in pcb.zones if z.net_id == s.net_id], pcb.board_info.copper_layers)
            (gone if len({*fixed, *by.values()}) > 1 else idle).add(id(s))
    if gone:
        pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if id(s) not in gone], None
    return len(gone)


def crumbs(pcb, nets, free, settled=None):
    """THE BITS THAT JOIN NOTHING, of the NETS with a pour, which the route step's clean-up leaves alone: a track of FREE that lies in one pad's copper whole, as whatever
    ends at its ends does too, is taken out, unless it leads another on to the middle; and one that lies on another from end to end, as two ways between the same two
    points do once both are straight. How many. SETTLED: as to_middles has it, of the nets that have none"""
    from check_drc import point_depth_in_pad
    from kicad_parser import pad_has_copper, pad_is_plated_through
    from clean_angles import ASIDE
    from geometry_utils import ByPlace
    from pcb_modification import AT_BOUND, as_it_stands, pieces_to_middles
    gone, tracks, barrels = set(), {}, {}
    for s in pcb.segments:
        if s.net_id in nets and not s.graphic:
            tracks.setdefault(s.net_id, []).append(s)
    for v in pcb.vias:
        barrels.setdefault(v.net_id, []).append(v)
    for net_id in nets:
        segs, vias, had = tracks.get(net_id, []), barrels.get(net_id, []), len(gone)
        if settled is not None and as_it_stands(settled, net_id, segs, vias, [id(s) in free for s in segs]):
            continue
        pads = [q for q in pcb.pads_by_net.get(net_id, ()) if q.size_x and q.size_y and pad_has_copper(q)]
        pads_at = ByPlace(pads)
        # (what lies in a pad is no farther from its middle than the pad is long and wide)
        within = lambda s, q: max(abs(s.start_x - q.global_x), abs(s.start_y - q.global_y)) <= q.size_x + q.size_y   # noqa: E731
        while True:
            lead = pieces_to_middles(segs, vias, pads, pcb.board_info.copper_layers, ASIDE)
            its = {id(s) for i, s in enumerate(segs) if id(s) in free and i not in lead and any(
                within(s, q) and (s.layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q))
                and min(point_depth_in_pad(s.start_x, s.start_y, q), point_depth_in_pad(s.end_x, s.end_y, q)) >= s.width / 4 - AT_BOUND
                for q in pads_at.near(0.0, (s.start_x, s.start_y)))}
            if not its:
                break
            gone |= its
            segs = [s for s in segs if id(s) not in its]
        wide, at = {}, lambda x, y: (round(x, 3), round(y, 3))                                              # noqa: E731
        for s in sorted(segs, key=lambda s: (id(s) in free, -s.width)):
            k = s.layer, frozenset((at(s.start_x, s.start_y), at(s.end_x, s.end_y)))
            if id(s) in free and wide.get(k, 0.0) >= s.width - 1e-6:
                gone.add(id(s))
            wide[k] = max(wide.get(k, 0.0), s.width)
        if settled is not None and len(gone) > had:
            del settled[net_id]
    pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if id(s) not in gone], None
    return len(gone)


def own_ways(pcb, free, besides=()):
    """What the passes ask that lay a few tracks of a net anew, those of FREE {id: the track}, one after the other: (key(p), a corner by its micron; ends(s); on_from(s, e, but=None),
    the one track that goes on from the end E of S, where nothing else of the net stands there, the pad BUT aside; holds(old, new, but=()), whether all copper of the net that
    touches one of the tracks OLD touches one of NEW as well, no less near, what stands in one of the pads BUT aside, which joins it; put(old, new), which lays them: the board and FREE are
    kept in step; tracks[net id, layer], all of a net's there by place, of the nets BESIDES too)"""
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance_seg, via_on_layer
    from kicad_parser import Segment, pad_has_copper, pad_is_plated_through
    from pcb_modification import AT_BOUND
    key, ends = lambda p: (round(p[0], 3), round(p[1], 3)), lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))   # noqa: E731
    at, tracks, vias, nets = {}, {}, {}, {s.net_id for s in free.values()} | set(besides)
    for s in pcb.segments:
        if s.net_id in nets:
            tracks.setdefault((s.net_id, s.layer), []).append(s)
            for q in {key(e) for e in ends(s)}:
                at.setdefault((s.net_id, s.layer, q), []).append(s)
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    pads = _OfNet({n: [q for q in pcb.pads_by_net.get(n, ()) if q.size_x and q.size_y and pad_has_copper(q)] for n in nets})
    tracks, vias = _OfNet(tracks), _OfNet(vias)
    side = lambda q, layer: layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)              # noqa: E731

    def on_from(s, e, but=None):
        its = [o for o in at.get((s.net_id, s.layer, key(e)), ()) if o is not s]
        if len(its) != 1 or id(its[0]) not in free or its[0].graphic or getattr(its[0], 'arc', 0) or abs(its[0].width - s.width) > 1e-6:
            return None
        if any(math.dist(e, (v.x, v.y)) <= v.size / 2 + s.width / 2 and via_on_layer(v, s.layer) for v in vias[s.net_id].near(s.width / 2, e)) or any(
                q is not but and side(q, s.layer) and point_to_pad_distance(*e, q) <= s.width / 2 for q in pads[s.net_id].near(s.width / 2, e)):
            return None
        return its[0]

    def holds(old, new, but=()):
        net_id, layer, half = old[0].net_id, old[0].layer, old[0].width / 2
        joined = lambda *ps: any(point_to_pad_distance(*p, q) <= 0 for p in ps for q in but)                # noqa: E731
        by = half, *(e for s in old for e in ends(s))
        for off, reach in [(lambda *l, v=v: point_to_segment_distance(v.x, v.y, *l), v.size / 2) for v in vias[net_id].near(*by) if via_on_layer(v, layer) and not joined((v.x, v.y))] + [
                (lambda *l, q=q: segment_to_pad_copper_distance(*l, q), 0.0) for q in pads[net_id].near(*by) if side(q, layer)] + [
                (lambda *l, o=o: segment_to_segment_distance_seg(o, Segment(*l, 0.0, layer, net_id)), o.width / 2) for o in tracks[net_id, layer].near(*by)
                if all(o is not s for s in old) and not joined(*ends(o))]:
            was, now = (min(off(*a, *b) for s in ss for a, b in (ends(s),)) for ss in (old, new))
            if was < reach + half - AT_BOUND and now > max(was, 1e-3) + AT_BOUND:
                return False
        return True

    def put(old, new):
        net_id, layer = old[0].net_id, old[0].layer
        for ss, comes in ((old, False), (new, True)):
            for t in ss:
                for e in {key(e) for e in ends(t)}:
                    at[net_id, layer, e] = [o for o in at.get((net_id, layer, e), ()) if o is not t] + [t] * comes
                if comes:
                    t.locked, free[id(t)] = old[0].locked, t
                    tracks[net_id, layer].add(t)
                else:
                    free.pop(id(t), None)
                    tracks[net_id, layer].drop(t)
        gone = {id(t) for t in old}
        pcb.segments, pcb._foreign_seg_arr_cache = [o for o in pcb.segments if id(o) not in gone] + new, None
    return key, ends, on_from, holds, put, tracks


def by_the_short_side(pcb, config, free, pairs=(), apart=None):
    """A TRACK LEAVES A PIN BY ITS END AND NOT INTO THE GAP TO THE NEXT ONE (slender_pin), where that is narrower than the track with IN_THE_GAP mm on either side: along the
    pins' long sides solder creeps from one to the other. Pulled straight, a line takes the nearest way out of its pad, into that gap at one pin of three where designers do it
    at three of a hundred. A track of FREE {id: the track} that does is led from the middle of the pin along it, out over an end and PAST_THE_PIN mm on, and from there by at
    most one corner to its own way farther on, by the shortest such way that is clear and cuts no pour in two. Where none is, no longer than once round the pin, it stays. What
    goes into another pin the right way keeps that way; two neighbours of one net that a track joins across the gap are joined outside, round their ends. The tracks of one of
    the PAIRS {(net, net): their gap} are led out of one part together, else each by itself, up to where the two begin to run side by side at that gap, and stay where they
    come out more different in length than they were (APART, as in cut_corners). FREE is kept in step. (how many tracks were led so, the mm it took)"""
    from kicad_parser import Segment
    from pcb_modification import AT_BOUND, IN_THE_GAP, MIDDLE_NEAR, PAST_THE_PIN, _octolinear_bends, _sharp_corners, clears_in_place, slender_pin, track_clears_fn
    from pour_guard import PourSplitCheck
    nets = {s.net_id for s in free.values()}
    mate, between, apart = {n: m for p in pairs for n, m in (p, p[::-1])}, {n: pairs[p] for p in pairs for n in p}, {} if apart is None else apart
    # (in an order that is the same by the file and by KiCad's own reading of the board)
    pins = [(q, *got) for n in sorted(nets, key=lambda i: pcb.nets[i].name)
            for q in sorted(pcb.pads_by_net.get(n, ()), key=lambda q: (q.component_ref, str(q.pad_number), q.global_x, q.global_y)) for got in [slender_pin(pcb, q)] if got]
    if not pins:
        return 0, 0.0
    key, ends, on_from, holds, put, tracks = own_ways(pcb, free, mate)
    clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
    pours, in_ring, led, took = PourSplitCheck(pcb, base, by_layer=True), beside_windows(pcb), 0, 0.0
    along = lambda p, q, u: ((p[0] - q.global_x) * u[0] + (p[1] - q.global_y) * u[1], (p[1] - q.global_y) * u[0] - (p[0] - q.global_x) * u[1])             # noqa: E731

    def sideways(way, q, u, long, short, gaps, width):
        """whether the WAY, which begins in the pin Q, leaves it over a long side, more than half a track from its corner, into a gap too narrow for a track so wide; None
        where it does not leave it"""
        for a, b in zip(way, way[1:]):
            (a1, a2), (b1, b2) = along(a, q, u), along(b, q, u)
            if abs(b1) <= long + 1e-6 and abs(b2) <= short + 1e-6:
                continue
            t = ((short if b2 > a2 else -short) - a2) / (b2 - a2) if abs(b2) > short + 1e-6 else 2.0
            return t <= 1.0 and abs(a1 + t * (b1 - a1)) < long - max(0.05, width / 2) and gaps[b2 > a2] < width + 2 * IN_THE_GAP
        return None

    def tracks_of(q):
        """the tracks that may move and end at the middle of the pin Q"""
        middle = q.global_x, q.global_y
        return sorted((s for layer in dict.fromkeys(q.layers) for s in tracks[q.net_id, layer].near(MIDDLE_NEAR, middle) if id(s) in free and not s.graphic and not getattr(s, 'arc', 0)
                       and min(math.dist(e, middle) for e in ends(s)) <= MIDDLE_NEAR), key=lambda s: sorted(map(key, ends(s))))

    def beside(s):
        """whether the track S of one of a pair runs side by side with one of the other's, at the gap their class gives them, for longer than it is wide"""
        a, b = ends(s)
        mm = math.dist(a, b)
        d = ((b[0] - a[0]) / mm, (b[1] - a[1]) / mm) if mm > 1e-6 else (1.0, 0.0)
        for o in tracks[mate[s.net_id], s.layer].near(between[s.net_id] + s.width / 2 + 0.01, a, b):
            (x1, y1), (x2, y2) = (((e[0] - a[0]) * d[0] + (e[1] - a[1]) * d[1], (e[1] - a[1]) * d[0] - (e[0] - a[0]) * d[1]) for e in ends(o))
            if abs(y1 - y2) <= SAME and abs(y1) <= between[s.net_id] + (s.width + o.width) / 2 + 0.01 and min(max(x1, x2), mm) - max(min(x1, x2), 0.0) > s.width:
                return True
        return False

    def way_out(s, q, u, long, short, gaps):
        """(the tracks that go, those that come, the mm it takes) for the track S that leaves the pin Q into the gap beside it; None where it does not, or has no other way"""
        here = min(ends(s), key=lambda e: math.dist(e, (q.global_x, q.global_y)))
        way, its, o = [here, ends(s)[1] if here == ends(s)[0] else ends(s)[0]], [s], s
        while len(way) < 14:
            o = on_from(o, way[-1], q)
            if o is None or any(o is x for x in its):
                break
            its.append(o)
            way.append(ends(o)[1] if key(ends(o)[0]) == key(way[-1]) else ends(o)[0])
        if s.net_id in mate:
            n = next((k for k, t in enumerate(its) if beside(t)), len(its))
            way, its = way[:n + 1], its[:n]
        if not sideways(way, q, u, long, short, gaps, s.width):
            return None
        # (into another slender pin: the last leg stays where it enters that one by its end, else both ends are led out at once, as a bridge between two neighbours is)
        other = next((o for o in pins if o[0] is not q and o[0].net_id == q.net_id and s.layer in o[0].layers and math.dist(way[-1], (o[0].global_x, o[0].global_y)) <= MIDDLE_NEAR), None)
        wrong = other and sideways(way[::-1], *other, s.width)
        # (an end stands up to MIDDLE_NEAR beside the middle; one that a window in the mask keeps off it stays there)
        middle = lambda o, e: e if in_ring is not None and in_ring((o[0].global_x, o[0].global_y), s) > AT_BOUND else (o[0].global_x, o[0].global_y)     # noqa: B023, E731
        home, old, found = middle((q,), here), [0.0], []
        for a, b in zip(way, way[1:]):
            old.append(old[-1] + math.dist(a, b))

        def port(o, e, sign):
            """where a track from E in the pin O turns first, out over that end of it"""
            more = o[2] + PAST_THE_PIN - sign * along(e, *o[:2])[0]
            return tuple(round(c + sign * more * d, 6) for c, d in zip(e, o[1]))

        def weigh(new, k, room):
            new = [p for i, p in enumerate(new) if not i or math.dist(p, new[i - 1]) > 1e-4]
            turns = [(b[0] - a[0], b[1] - a[1]) for a, b in zip([*new, *way[k + 1:k + 2]], [*new[1:], *way[k + 1:k + 2]])]           # noqa: B023
            mm = sum(math.dist(a, b) for a, b in zip(new, new[1:])) - old[k]                             # noqa: B023
            # (no turn back, and no way longer than once round each pin that is led out)
            if mm <= room + 1e-3 and all(a[0] * b[0] + a[1] * b[1] >= -1e-9 for a, b in zip(turns, turns[1:])):
                found.append((round(mm + 0.2 * len(new) + 0.5 * _sharp_corners([*new, *way[k + 1:k + 2]]), 4), k, new, mm))              # noqa: B023
        for sign in (1.0, -1.0):
            out, once = port((q, u, long), home, sign), 2 * (long + PAST_THE_PIN)
            for k in range(1, len(way) - (other is not None and wrong is not None)):
                if abs(along(way[k], q, u)[0]) > long or abs(along(way[k], q, u)[1]) > short:
                    for bend in _octolinear_bends(out, way[k], 6):
                        weigh([home, out, *bend, way[k]], k, once)
            for back in (1.0, -1.0) if wrong else ():
                end = middle(other, way[-1])
                into = port(other, end, back)
                for bend in _octolinear_bends(out, into, 6):
                    weigh([home, out, *bend, into, end], len(way) - 1, once + 2 * (other[2] + PAST_THE_PIN))
        for _cost, k, new, mm in sorted(found, key=lambda t: t[:3]):
            laid = [Segment(*a, *b, s.width, s.layer, s.net_id) for a, b in zip(new, new[1:])]
            if clears_in_place(clears, config, new, way[:k + 1], s.layer, s.net_id, s.width) and holds(its[:k], laid, (q, *(other[:1] if wrong else ()))) \
                    and not pours.cut(s.net_id, s.layer, s.width, its[:k], laid):
                return its[:k], laid, mm
        return None

    def lead(some):
        """[(the tracks that went, those that came, the mm)] of the pins SOME"""
        done = []
        for pin in some:
            for s in tracks_of(pin[0]):
                got = way_out(s, *pin) if id(s) in free else None
                if got:
                    pours.commit(s.net_id, *got[:2])
                    put(*got[:2])
                    done.append(got)
        return done
    for got in lead([p for p in pins if p[0].net_id not in mate]):
        led, took = led + 1, took + got[2]
    mm = {n: sum(math.dist(*ends(s)) for s in pcb.segments if s.net_id == n) for n in mate}
    for n, m in mate.items():
        apart.setdefault(n, abs(mm[n] - mm[m]))
    parts = {}
    for p in pins:
        if p[0].net_id in mate:
            parts.setdefault((min(p[0].net_id, mate[p[0].net_id]), p[0].component_ref), []).append(p)
    for (n, _ref), its in parts.items():
        for some in ([its], [[p] for p in its]):
            kept = 0
            for one in some:
                done = lead(one)
                more = {i: sum(got[2] for got in done if got[0][0].net_id == i) for i in (n, mate[n])}
                if done and abs(mm[n] + more[n] - mm[mate[n]] - more[mate[n]]) > apart[n] + SAME:
                    for old, new, _mm in done[::-1]:
                        pours.commit(new[0].net_id, new, old)
                        put(new, old)
                    continue
                for i, x in more.items():
                    mm[i] += x
                led, took, kept = led + len(done), took + sum(more.values()), kept + len(done)
            if kept:
                break
    return led, took


def off_the_pins(pcb, config, free):
    """A LINE STANDS OFF A SOLDERED PIN WHERE IT HAS THE ROOM. Pulled straight, a line leans on what it goes round, at the least distance; beside a pin that is soldered in, by
    hand or on a wave, that is where solder bridges, and designers pass one pin of twenty-five nearer than 0.2 mm where the pulled lines did every third. A track of FREE {id:
    the track} between two corners of its own, nearer to a plated pad of another net than the first of STAND_OFF, is moved aside, square to itself, as far as it takes for the
    largest of these distances at which it is clear of everything on both sides: the middle of its channel, as far as the widest of them. The tracks before and after it keep
    their directions and grow or shrink at the corner, so no corner comes and none goes; one that ends in a pad or a via has none to move and stays. And no line closes
    the gap a pour of its layer passes on the other side. FREE is kept in step.
    (how many tracks were moved, the mm it took)"""
    from check_drc import segment_to_pad_copper_distance
    from geometry_utils import point_to_segment_distance
    from kicad_parser import Segment, pad_is_plated_through, pour_zones
    from pcb_modification import AT_BOUND, clears_in_place, track_clears_fn
    import eight_ways
    pins = {}
    for p in (p for ps in pcb.pads_by_net.values() for p in ps if p.drill and pad_is_plated_through(p)):
        r = max(p.size_x, p.size_y) / 2 + STAND_OFF[0] + 0.5
        for i in range(int((p.global_x - r) // 2), int((p.global_x + r) // 2) + 1):
            for j in range(int((p.global_y - r) // 2), int((p.global_y + r) // 2) + 1):
                pins.setdefault((i, j), []).append(p)
    if not pins:
        return 0, 0.0
    key, ends, on_from, holds, put, _tracks = own_ways(pcb, free)
    clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
    # (how far apart two things stand between which a pour of the layer passes)
    passes = {}
    for z in pour_zones(pcb.zones):
        passes[z.layer] = max(passes.get(z.layer, 0.0), 2 * max(z.clearance or 0.0, config.clearance) + (z.min_thickness or 0.25))

    def nearest(s):
        """(how near the track comes to a plated pad of another net, that pad), None where none is within reach"""
        (x0, x1), (y0, y1) = (sorted(v) for v in zip(*ends(s)))
        near = {id(p): p for i in range(int(x0 // 2), int(x1 // 2) + 1) for j in range(int(y0 // 2), int(y1 // 2) + 1) for p in pins.get((i, j), ()) if p.net_id != s.net_id
                and point_to_segment_distance(p.global_x, p.global_y, s.start_x, s.start_y, s.end_x, s.end_y) < math.hypot(p.size_x, p.size_y) / 2 + s.width / 2 + STAND_OFF[0]}
        return min(((segment_to_pad_copper_distance(*ends(s)[0], *ends(s)[1], p) - s.width / 2, p.component_ref, str(p.pad_number), p) for p in near.values()),
                   key=lambda t: t[:3], default=None)

    def moved(s, beside, d, pin):
        """S and the tracks BESIDE it, S moved D mm away from PIN; None where one of them would turn round or shrink to nothing"""
        a, b = ends(s)
        mm, new = math.dist(a, b), []
        ux, uy = (b[0] - a[0]) / mm, (b[1] - a[1]) / mm
        d = -d if uy * (a[0] - pin.global_x) - ux * (a[1] - pin.global_y) < 0 else d
        for e, o in zip((a, b), beside):
            far = ends(o)[0] if key(ends(o)[1]) == key(e) else ends(o)[1]
            wx, wy = e[0] - far[0], e[1] - far[1]
            across = wx * uy - wy * ux              # (how far the track beside it leads off the line of S)
            if abs(across) < 1e-6 or d / across < -1 + 0.05 / math.hypot(wx, wy):
                return None
            new.append((far, (round(e[0] + wx * d / across, 6), round(e[1] + wy * d / across, 6))))
        (pa, a2), (qb, b2) = new
        if (b2[0] - a2[0]) * ux + (b2[1] - a2[1]) * uy < 0.05 or not eight_ways.straight(a2, b2, SAME):
            return None
        return [Segment(*x, *y, s.width, s.layer, s.net_id) for x, y in ((a2, b2), (pa, a2), (qb, b2))]
    n_moved, took = 0, 0.0
    for _round in range(ROUNDS_OFF):
        todo, done = [], 0
        for s in list(free.values()):
            found = None if s.graphic or getattr(s, 'arc', 0) or math.dist(*ends(s)) < 0.05 or not eight_ways.straight(*ends(s), SAME) else nearest(s)
            if found and found[0] < STAND_OFF[0] - 5e-3:
                todo.append((round(found[0], 4), pcb.nets[s.net_id].name, s.layer, key(ends(s)[0]), key(ends(s)[1]), s))
        for *_order, s in sorted(todo, key=lambda t: t[:5]):
            beside = [on_from(s, e) for e in ends(s)] if id(s) in free else [None]
            if None in beside or beside[0] is beside[1]:
                continue
            (gap, _r, _p, pin), old = nearest(s), [s, *beside]
            least, near = base(s.net_id, s.layer), [(nearest(o) or (9,))[0] for o in beside]
            for c in STAND_OFF:
                if c < gap + 0.02 or c < least + 1e-6:
                    break
                # (a hair more than C, so that nobody measures less; and clear of the rest by as much, asked as a wider track, 5 um less: a round pad stands there as a polygon.
                # Those beside it, that grow, come no nearer to a pin than they stood, or than this one is to stand)
                new, more = moved(s, beside, c - gap + 5e-5, pin), max(0.0, c - least - 5e-3)
                if new is None or not all(clears_in_place(clears, config, ends(t), ends(o), s.layer, s.net_id, s.width + 2 * m) for o, t, m in zip(old, new, (more, 0.0, 0.0))) \
                        or any((nearest(t) or (9,))[0] < min(was, c) - 1e-3 for t, was in zip(new[1:], near)) or not holds(old, new):
                    continue
                # (where a pour passes: the line stands as clear as much farther on as the pour needs besides, so nothing is there for it to close the gap to)
                on = passes.get(s.layer, 0.0) - c
                there = moved(s, beside, c - gap + on, pin) if on > 0 else None
                if on > 0 and (there is None or not clears(*ends(there[0])[0], *ends(there[0])[1], s.layer, s.net_id, s.width + 2 * more)):
                    continue
                put(old, new)
                took += sum(math.dist(*ends(t)) for t in new) - sum(math.dist(*ends(t)) for t in old)
                done += 1
                break
        n_moved += done
        if not done:
            break
    return n_moved, took


def cut_corners(pcb, config, free, pairs=(), apart=None):
    """NO CORNER STAYS SQUARE, or sharper, that has room for a cut: where two tracks of FREE {id: the track} meet so, of one net and layer, and nothing else of the net is
    there, a piece at 45 degrees (of the wider one's width) joins them short of the corner, as far from it as is clear. The pulling leaves such a corner where the whole way
    across is not free, and where two widths meet. Of a leg at whose other end the track turns on the same way a cut takes half, so that no right angle is left in two steps.
    Long cuts first: in a bundle the inner corner makes room for the one round it. Two of one of the PAIRS [(net, net)] near one another are cut together, by one length, and
    where they turn side by side the outer one so much farther that they keep their distance: it is shorter by 0.34 of that distance more than the inner one then, which the next
    corner the other way gives back, and that much more unequal than it was a pair may come out; at any other corner, and by the cut of one alone, no more at all. One that turns
    away from its partner is cut no farther from the corner than the two stand apart, and not at all on a board with a rule on how much of a pair may run apart.
    FREE is kept in step, and so is APART {net id: how unequal its pair was before the first cut}, where a caller asks more than once. How many"""
    import eight_ways
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance_seg, via_on_layer
    from kicad_parser import Segment, pad_has_copper, pad_is_plated_through
    from pcb_modification import AT_BOUND, clears_in_place, pin_ports, track_clears_fn
    from pour_guard import PourSplitCheck
    key, at, tracks, nets = lambda p: (round(p[0], 3), round(p[1], 3)), {}, {}, {s.net_id for s in free.values()}     # noqa: E731
    ends, dot = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y)), lambda u, v: u[0] * v[0] + u[1] * v[1]       # noqa: E731
    mate = {n: m for p in pairs for n, m in (p, p[::-1])}
    for s in pcb.segments:
        if s.net_id in nets or s.net_id in mate:
            tracks.setdefault((s.net_id, s.layer), []).append(s)
            for q in {key(e) for e in ends(s)}:
                at.setdefault((s.net_id, s.layer, q), []).append(s)

    def leg(s, c):
        """(the far end of the track S from its end C, the way there as a step to one of the eight neighbours, how many mm along either axis), None where it runs at none of them"""
        near, far = ends(s) if key(ends(s)[0]) == c else ends(s)[::-1]
        if key(near) == key(far) or not eight_ways.straight(near, far, SAME):
            return None
        dx, dy = far[0] - near[0], far[1] - near[1]
        mm = max(abs(dx), abs(dy))
        return far, (round(dx / mm), round(dy / mm)), round(mm, 5)

    def corner(k):
        """the two legs of the square corner K, None where it is none (any more)"""
        its = at.get(k, ())
        if len(its) != 2 or any(id(s) not in free or s.graphic or getattr(s, 'arc', 0) for s in its):
            return None
        legs = [leg(s, k[2]) for s in its]
        if None in legs or legs[0][1] == legs[1][1] or dot(legs[0][1], legs[1][1]) < 0:
            return None
        return its, legs
    todo = sorted((k for k in at if corner(k)), key=lambda k: (pcb.nets[k[0]].name, *k[1:]))
    if not todo:
        return 0
    clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
    pours, vias, was, done = PourSplitCheck(pcb, base, by_layer=True), {}, {}, 0
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    pads = {n: [q for q in pcb.pads_by_net.get(n, ()) if q.size_x and q.size_y and pad_has_copper(q)] for n in nets}
    vias_at, pads_at, tracks = _OfNet(vias), _OfNet(pads), _OfNet(tracks)
    side = lambda q, layer: layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)              # noqa: E731
    lies = {}
    for (n, layer, q), its in at.items():
        lies.setdefault((n, layer), {})[q] = its
    # (how far a corner is cut is told along an axis, here too: of a pin at 45 degrees 0.7 of what lies past its end)
    ports = {(n, layer, q): past * max(abs(q[0] - e[0]), abs(q[1] - e[1])) / math.dist(q, e) for (n, layer), its in lies.items() if n in nets
             for q, (past, e) in pin_ports(pcb, its, [q for q in pads[n] if side(q, layer)]).items()}
    mm = {n: sum(math.dist(*ends(s)) for s in pcb.segments if s.net_id == n) for n in mate}
    apart = {} if apart is None else apart
    for n, m in mate.items():
        apart.setdefault(n, abs(mm[n] - mm[m]))
    ruled = any('diff_pair_uncoupled' in r.constraints for r in getattr(getattr(config, 'rules', None), 'rules', ()))

    def stands_at(net_id, layer, p):
        """whether a via or a pad of the net stands at the point P"""
        return any(math.dist(p, (v.x, v.y)) <= v.size / 2 and via_on_layer(v, layer) for v in vias_at[net_id].near(0.0, p)) \
            or any(side(q, layer) and point_to_pad_distance(*p, q) <= AT_BOUND for q in pads_at[net_id].near(0.0, p))

    def goes_on(net_id, layer, s, far, way):
        """whether the leg S may go altogether, the cut beginning at its far end FAR in the direction WAY: in a pad or a via, or where the one track there goes on so"""
        its = [o for o in at.get((net_id, layer, key(far)), ()) if o is not s]
        on = leg(its[0], key(far)) if len(its) == 1 else None
        return stands_at(net_id, layer, far) if not its else on is not None and dot(on[1], way) < 0 and (0 in on[1]) != (0 in way) \
            or on is not None and on[1] == (-way[0], -way[1])

    def most(k):
        """how far from the corner K it may be cut: along the shorter leg; along half of one at whose other end the track turns on the same way, a third where it does so squarely
        and is to be cut there too: else a bit of the leg is left between two slants, and the right angle to the eye with it"""
        its, legs = corner(k)
        out, turn = [], lambda u, v: u[0] * v[1] - u[1] * v[0]                                              # noqa: E731
        for s, (far, way, mm_), (_far, back, _mm) in zip(its, legs, legs[::-1]):
            beyond = [o for o in at.get((*k[:2], key(far)), ()) if o is not s]
            on = leg(beyond[0], key(far)) if len(beyond) == 1 and not stands_at(*k[:2], far) else None
            same = on is not None and turn((-back[0], -back[1]), way) * turn(way, on[1]) > 0
            out.append(max(mm_ / (3 if dot(on[1], way) <= 0 else 2), min(0.1, mm_ - 0.05)) if same else mm_)
        return min(*out, ports.get(k, math.inf))    # (the first turn of a track that has left a slender pin by its end: no deeper than to that end)

    def holds(net_id, its, pieces, new):
        """whether all copper of the net that touches one of the PIECES that go, one of each of the tracks ITS, touches one of the tracks NEW as well, no less near"""
        layer, line = its[0].layer, [((*a, *b), s.width / 2) for (a, b), s in zip(pieces, its)]
        by = max(s.width for s in its) / 2, *(p for piece in pieces for p in piece)
        for off, reach in [(lambda *l, v=v: point_to_segment_distance(v.x, v.y, *l), v.size / 2) for v in vias_at[net_id].near(*by) if via_on_layer(v, layer)] + [
                (lambda *l, q=q: segment_to_pad_copper_distance(*l, q), 0.0) for q in pads_at[net_id].near(*by) if side(q, layer)] + [
                (lambda *l, o=o: segment_to_segment_distance_seg(o, Segment(*l, 0.0, layer, net_id)), o.width / 2) for o in tracks[net_id, layer].near(*by)
                if all(o is not s for s in its)]:
            was, now = (min(off(*l) - half for l, half in ls) for ls in (line, [((*a, *b), s.width / 2) for s in new for a, b in (ends(s),)]))
            if was < reach - AT_BOUND and now > max(was, 1e-3 - line[0][1]) + AT_BOUND:
                return False
        return True

    def lay(net_id, its, new):
        """the tracks ITS of the net out of the board, NEW in"""
        layer = its[0].layer
        pours.commit(net_id, its, new)
        for ss, on in ((its, False), (new, True)):
            for s in ss:
                for e in {key(e) for e in ends(s)}:
                    at[net_id, layer, e] = [o for o in at.get((net_id, layer, e), ()) if o is not s] + [s] * on
                (tracks[net_id, layer].add if on else tracks[net_id, layer].drop)(s)
                if on:
                    free[id(s)] = s
        if net_id in mm:
            mm[net_id] += sum(math.dist(*ends(s)) for s in new) - sum(math.dist(*ends(s)) for s in its)
        gone = {id(s) for s in its}
        pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if id(s) not in gone] + new, None

    def beside_it(net_id, layer, lines):
        """how near the partner of the net runs to the track along one of the LINES, middle to middle, None where it runs beside none"""
        off = min((segment_to_segment_distance_seg(o, Segment(*a, *b, 0.0, layer, net_id)) for a, b in lines for o in tracks[mate.get(net_id), layer].near(BESIDE, a, b)), default=BESIDE)
        return off if off < BESIDE else None

    def cut(k, m, along=False):
        """(the tracks that went, those that came) where the corner K could be cut M mm from it, else None. ALONG: its pair turns there side by side"""
        found = corner(k)
        if not found or stands_at(*k):
            return None
        (net_id, layer, c), (its, legs) = k, found
        c = next(e for e in ends(its[0]) if key(e) == c)
        if m > most(k) + AT_BOUND or any(m + AT_BOUND < mm_ < m + 0.05 - AT_BOUND for _far, _way, mm_ in legs):
            return None                             # (no leg shorter than that, and none of which a crumb would stay)
        p, q = (f if m > mm_ - AT_BOUND else (round(c[0] + m * w[0], 6), round(c[1] + m * w[1], 6)) for f, w, mm_ in legs)
        way = tuple((v > 0.5) - (v < -0.5) for v in ((q[0] - p[0]) / m, (q[1] - p[1]) / m))
        if any(legs[i][2] <= m + AT_BOUND and not goes_on(net_id, layer, its[i], legs[i][0], w) for i, w in ((0, way), (1, (-way[0], -way[1])))):
            return None
        near = None if along else beside_it(net_id, layer, [(c, p), (c, q)])
        if near is not None and (ruled or m > near + AT_BOUND):
            return None
        width = max(s.width for s in its)
        new = [Segment(*a, *b, w, layer, net_id) for a, b, w in ((legs[0][0], p, its[0].width), (p, q, width), (q, legs[1][0], its[1].width)) if key(a) != key(b)]
        if not clears_in_place(clears, config, [p, q], [p, c, q], layer, net_id, width) or not holds(net_id, its, [(c, p), (c, q)], new) \
                or pours.cut(net_id, layer, width, its, new):
            return None
        if net_id not in was:
            was[net_id] = [s for s in pcb.segments if s.net_id == net_id]
        lay(net_id, its, new)
        return its, new

    def beside(k):
        """(the corner K and the nearest of its pair's other track, the inner one first where they turn side by side, how much farther the other is cut), None where none is near"""
        steps = {w for _f, w, _m in corner(k)[1]}
        inward = tuple(map(sum, zip(*steps)))
        o = min((o for o in todo if o[0] == mate[k[0]] and o[1] == k[1] and math.dist(o[2], k[2]) <= 2 * BESIDE and corner(o)), key=lambda o: math.dist(o[2], k[2]), default=None)
        if o is None:
            return None
        d = o[2][0] - k[2][0], o[2][1] - k[2][1]
        if {w for _f, w, _m in corner(o)[1]} != steps or abs(d[0] * inward[1] - d[1] * inward[0]) > 2 * SAME:
            return k, o, 0.0
        far = dot(d, inward) / dot(inward, inward)
        return (o, k, (2 - math.sqrt(2)) * far) if far > 0 else (k, o, -(2 - math.sqrt(2)) * far)

    def tried(k, least, above):
        """([the corners that are cut with K], LEAST from it or farther but nearer than ABOVE, none where there is no room; [those that are square now, one that doubled back
        being cut once])"""
        for both in ([beside(k), None] if k[0] in mate and beside(k) else [None]) if corner(k) else ():
            room = most(k) if both is None else min(most(both[0]), most(both[1]) - both[2])
            for m in sorted({room, round(int(round(room / 0.05 - 1.0, 3)) * 0.05, 3), *CUTS}, reverse=True):
                if m < least - AT_BOUND:
                    break
                if m > min(room + AT_BOUND, above - AT_BOUND):
                    continue                        # (no room, or asked before)
                its, went = [(k, m)] if both is None else [(both[0], m), (both[1], m + both[2])], []
                for q, far in its:
                    its_own = cut(q, far, both is not None and both[2] > 0)
                    if not its_own:
                        break
                    went.append((q[0], its_own))
                if len(went) == len(its) and (k[0] not in mate or abs(mm[k[0]] - mm[mate[k[0]]]) <= apart[k[0]] + SAME + ((2 - math.sqrt(2)) * both[2] if both else 0.0)):
                    return [q for q, _far in its], [q for net_id, (_old, new) in went for s in new for e in ends(s) for q in ((net_id, s.layer, key(e)),) if corner(q)]
                for net_id, (old, new) in went[::-1]:
                    lay(net_id, new, old)
        return [], []
    for least, above in zip(CUTS, (math.inf, *CUTS)):
        more = True
        while more:
            more, come = set(), []
            for k in todo:
                if k not in more:
                    its, new = tried(k, least, above)
                    more, come = more | set(its), come + new
            todo, done = list(dict.fromkeys([*(k for k in todo if k not in more), *come])), done + len(more)
    for net_id, segs in was.items():
        if _less_joined(pcb, net_id, vias.get(net_id, []), segs, [s for s in pcb.segments if s.net_id == net_id]):
            pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if s.net_id != net_id] + segs, None
    return done


def odd_bits(pcb, config, own):
    """WHAT STILL RUNS AT AN ODD ANGLE of the tracks OWN when all that can be is pulled: the last bit of a way, from the grid to a middle off it, at a joint of three tracks, in
    its own net's pour or at a via laid in a pad. One that joins nothing goes: without it the net is as joined, and no track is left to end beside the middle that it led to. Any
    other gets the first way at 0, 45 and 90 degrees between its ends that is clear. ({net id: how many}, [the tracks left])"""
    from check_connected import check_net_connectivity
    from check_drc import point_depth_in_pad
    from clean_angles import ASIDE, clean_ways
    from geometry_utils import off_eight_directions, via_on_layer
    from kicad_parser import Segment, pad_has_copper, pad_is_plated_through
    from pcb_modification import AT_BOUND, ODD, clears_in_place, track_clears_fn
    off = lambda s: off_eight_directions(s.end_x - s.start_x, s.end_y - s.start_y)                           # noqa: E731
    key = lambda p: (round(p[0], 3), round(p[1], 3))                                                        # noqa: E731
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                            # noqa: E731
    on_layer = lambda q, layer: layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)          # noqa: E731
    odd, mended, left = {}, {}, []
    for s in sorted((s for s in own if off(s) > ODD), key=lambda s: (s.layer, *sorted(ends(s)))):
        odd.setdefault(s.net_id, []).append(s)
    if not odd:
        return mended, left
    clears, _base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
    for net_id in ticking(sorted(odd, key=lambda i: pcb.nets[i].name)):
        its, at, gone, new = [s for s in pcb.segments if s.net_id == net_id], {}, set(), []
        vias = [v for v in pcb.vias if v.net_id == net_id]
        pads = [q for q in pcb.pads_by_net.get(net_id, ()) if q.size_x and q.size_y and pad_has_copper(q)]
        for s in its:
            for q in {key(e) for e in ends(s)}:
                at.setdefault((s.layer, q), []).append(s)
        there = lambda e, layer, but=None: [o for o in at.get((layer, key(e)), ()) if o is not but and id(o) not in gone]  # noqa: E731
        in_vias = lambda e, layer: [v for v in vias if via_on_layer(v, layer) and math.dist(e, (v.x, v.y)) <= v.size / 2]  # noqa: E731

        def leads_on(e, layer, v, but=None):
            """whether tracks on LAYER, not BUT, lead from the point E to the middle of the via V, inside its copper"""
            todo, seen = [e], {key(e)}
            while todo:
                p = todo.pop()
                if key(p) == key((v.x, v.y)):
                    return True
                for q in (q for o in there(p, layer, but) for q in ends(o) if key(q) not in seen and math.dist(q, (v.x, v.y)) <= v.size / 2):
                    seen.add(key(q))
                    todo.append(q)
            return False

        def spared(e, s):
            """whether what else ends at the end E of the track S has copper of the net there without it, and needs it for no way to a middle"""
            others = there(e, s.layer, s)
            if not others or in_vias(e, s.layer):
                return all(leads_on(e, s.layer, v, s) or not leads_on(e, s.layer, v) for v in (in_vias(e, s.layer) if others else ()))
            return any(on_layer(q, s.layer) and point_depth_in_pad(*e, q) > AT_BOUND and (len(others) > 1 or math.dist(e, (q.global_x, q.global_y)) <= ASIDE) for q in pads)

        def joined(ss):
            r = check_net_connectivity(net_id, ss, vias, pcb.pads_by_net.get(net_id, []), [], pcb_data=pcb)
            return len(r.get('disconnected_pads') or ()), r.get('num_components') or 1
        spare = []
        for s in odd[net_id]:
            if all(spared(e, s) for e in ends(s)):
                gone.add(id(s))
                spare.append(s)
        if spare and joined([s for s in its if id(s) not in gone]) > (was := joined(its)):
            gone.clear()
            for s in spare:
                if joined([o for o in its if id(o) not in gone and o is not s]) <= was:
                    gone.add(id(s))
        for s in odd[net_id]:
            if id(s) in gone or off(s) <= ASIDE:
                continue
            # (in a via to its very middle, but where another track ends beside it)
            a, b = (next(((v.x, v.y) for v in in_vias(e, s.layer) if key(e) == key((v.x, v.y)) or not there(e, s.layer, s)), e) for e in ends(s))

            def beyond(e):
                """the way out of S at its end E along the one track that goes on there"""
                on = there(e, s.layer, s)
                far = next((q for q in ends(on[0]) if key(q) != key(e)), None) if len(on) == 1 else None
                return far and (far[0] - e[0], far[1] - e[1])
            ways = clean_ways(a, b, (into := beyond(a)) and (-into[0], -into[1]), beyond(b))
            way = next((w for w in ways if clears_in_place(clears, config, w, [a, b], s.layer, net_id, s.width)), None)
            if way is None:
                left.append(s)
                continue
            gone.add(id(s))
            new += [Segment(*p, *q, s.width, s.layer, net_id) for p, q in zip(way, way[1:])]
        if gone:
            mended[net_id] = len(gone)
            pcb.segments = [s for s in pcb.segments if id(s) not in gone] + new
            pcb._foreign_seg_arr_cache = None
    return mended, left


def by_what_moved(was, now):
    """({net id}, {id(track)}): of the tracks NOW those that hang together end to end on one layer and have something that moved since the tracks WAS, on that layer, no
    farther than NEIGHBOURS from the box round them all, and their nets. Only they may find another way than when they were asked last: the ways between two corners of
    a run lie in the box round it"""
    import numpy as np
    from pcb_modification import AT_BOUND
    far, old, new, moved = NEIGHBOURS + AT_BOUND, {id(s) for s in was}, {id(s) for s in now}, {}
    box = lambda ss: np.array([(min(s.start_x, s.end_x), min(s.start_y, s.end_y), max(s.start_x, s.end_x), max(s.start_y, s.end_y)) for s in ss])  # noqa: E731
    for s in [s for s in was if id(s) not in new] + [s for s in now if id(s) not in old]:
        moved.setdefault(s.layer, []).append(s)
    nets, tracks, first = set(), set(), {}

    def root(k):
        while first.setdefault(k, k) != k:
            first[k] = k = first[first[k]]
        return k
    on = [s for s in now if s.layer in moved]
    at = [[(s.net_id, s.layer, round(x, 3), round(y, 3)) for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))] for s in on]
    for a, b in at:
        first[root(a)] = root(b)
    whole = {}
    for s, (a, _b) in zip(on, at):
        whole.setdefault(root(a), []).append(s)
    moved = {layer: box(ss) for layer, ss in moved.items()}
    for ss in whole.values():
        (x0, y0, x1, y1), b = (*box(ss)[:, :2].min(axis=0), *box(ss)[:, 2:].max(axis=0)), moved[ss[0].layer]
        if ((b[:, 0] <= x1 + far) & (b[:, 2] >= x0 - far) & (b[:, 1] <= y1 + far) & (b[:, 3] >= y0 - far)).any():
            nets.add(ss[0].net_id)
            tracks.update(map(id, ss))
    return nets, tracks


def corners(segments):
    """How many corners the tracks SEGMENTS have, those of a drawn shape aside: two that meet end to end on a layer, no third one there, in different directions"""
    at = {}
    for s in (s for s in segments if not s.graphic):
        for x, y, u, v in ((s.start_x, s.start_y, s.end_x, s.end_y), (s.end_x, s.end_y, s.start_x, s.start_y)):
            if math.hypot(u - x, v - y) > 1e-6:
                at.setdefault((s.net_id, s.layer, round(x, 3), round(y, 3)), []).append(math.atan2(v - y, u - x))
    return sum(len(a) == 2 and abs(math.pi - abs(a[0] - a[1]) % (2 * math.pi)) > math.radians(3) for a in at.values())


def own_runs(pcb, net_id, free, into_pads=False):
    """The tracks of one net that may move ({id: the track} in FREE) as runs: (layer, width, [its corners], [the tracks of each straight
    piece between two of them]). A run ends where other copper of the net stands: a via, a pad, a third track, another width, a
    track that stays; a piece that such copper stands on anywhere else is in none. INTO_PADS: one that leads to the middle of a pad goes on to it"""
    from check_drc import point_to_pad_distance
    from geometry_utils import segment_to_segment_distance_seg as segment_to_segment_distance
    from geometry_utils import point_to_segment_distance
    from kicad_parser import Segment
    from pcb_modification import AT_BOUND, corners_on_the_way_in, pin_ports
    key = lambda x, y: (round(x, 3), round(y, 3))                                                           # noqa: E731
    segs = [s for s in pcb.segments if s.net_id == net_id and not s.graphic]
    vias = [v for v in pcb.vias if v.net_id == net_id]
    stops, at = {key(v.x, v.y) for v in vias}, {}
    for s in segs:
        for x, y in {key(s.start_x, s.start_y), key(s.end_x, s.end_y)}:
            at.setdefault((s.layer, (x, y)), []).append(s)
    pads = {s.layer: [q for q in pcb.pads_by_net.get(net_id, ()) if s.layer in q.layers or '*.Cu' in q.layers] for s in segs}
    way_in = {layer: corners_on_the_way_in({p: its for (l_, p), its in at.items() if l_ == layer}, its_pads) for layer, its_pads in pads.items()} if into_pads else {}
    # (nor does one go on over the first turn of a track that has left a slender pin by its end: by_the_short_side)
    ports = {layer: pin_ports(pcb, {p: its for (l_, p), its in at.items() if l_ == layer}, its_pads) for layer, its_pads in pads.items()}
    loose = lambda s: id(s) in free and s.width > 0 and key(s.start_x, s.start_y) != key(s.end_x, s.end_y)  # noqa: E731

    def on(p, s):
        """the one track a run goes on in from the end P of the track S"""
        its = at[s.layer, p]
        o = next((o for o in its if o is not s), None) if len(its) == 2 else None
        return o if o is not None and loose(o) and o.width == s.width and p not in stops and p not in ports[s.layer] \
            and not any(point_to_pad_distance(*p, q) <= s.width / 2 + AT_BOUND and p not in way_in.get(s.layer, {}).get(id(q), ()) for q in pads[s.layer]) else None

    def held(points, run):
        """[whether other copper of the net stands on that track of the run, and at neither end of the run]"""
        s, w, mine = run[0], run[0].width, set(map(id, run))
        ends = [Segment(*q, *q, w, s.layer, net_id) for q in (points[0], points[-1])]
        hands = [(lambda t, v=v: point_to_segment_distance(v.x, v.y, t.start_x, t.start_y, t.end_x, t.end_y), (v.size + w) / 2 - AT_BOUND) for v in vias]
        hands += [(lambda t, o=o: segment_to_segment_distance(t, o), (o.width + w) / 2 - AT_BOUND) for o in segs if o.layer == s.layer and id(o) not in mine]

        def to_pad(q):
            def off(t):
                n = max(1, int(math.hypot(t.end_x - t.start_x, t.end_y - t.start_y) / 0.05))
                return min(point_to_pad_distance(t.start_x + (t.end_x - t.start_x) * k / n, t.start_y + (t.end_y - t.start_y) * k / n, q) for k in range(n + 1))
            return off, w / 2 + AT_BOUND
        hands += [to_pad(q) for q in pads[s.layer]]
        hands = [(off, r) for off, r in hands if min(off(e) for e in ends) >= r]
        return [any(off(t) < r for off, r in hands) for t in run]
    done, out = set(), []
    for s in segs:
        if not loose(s) or id(s) in done:
            continue
        run, points = [s], [(s.start_x, s.start_y), (s.end_x, s.end_y)]
        for back in (False, True):
            t = s
            while True:
                p = points[0 if back else -1]
                t = on(key(*p), t)
                if t is None or any(t is x for x in run):
                    break
                far = (t.end_x, t.end_y) if key(t.start_x, t.start_y) == key(*p) else (t.start_x, t.start_y)
                run.insert(0 if back else len(run), t)
                points.insert(0 if back else len(points), far)
        done.update(map(id, run))
        ways, tracks = [], []
        for p, q, t, stays in [*zip(points, points[1:], run, held(points, run)), (None, None, None, True)]:
            if stays:
                if tracks:
                    out.append((s.layer, s.width, ways, tracks))
                ways, tracks = [], []
                continue
            u, v = _way(*ways[-2:]) if tracks else None, _way(p, q)
            if u and u[0] * v[0] + u[1] * v[1] > 1 - 1e-9:
                ways[-1] = q
                tracks[-1].append(t)
            else:
                ways += [q] if tracks else [p, q]
                tracks.append([t])
    return out


def _way(a, b):
    """the direction from A to B, of length 1; that of 0, 45, 90 .. degrees itself where B lies on it but for a rounding"""
    x, y = b[0] - a[0], b[1] - a[1]
    k = round(math.atan2(y, x) / (math.pi / 4))
    d = math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)
    n = math.hypot(x, y) or 1.0
    return d if abs(d[0] * y - d[1] * x) <= SAME else (x / n, y / n)


def stretches(ps, ns):
    """Where two members of a pair go together: [(layer, width, P's run, its first piece, N's run, its first piece, the pieces, [how far N
    lies to the left of P along each])], the same directions piece by piece at one distance, but for what the grid makes of it
    (ON_GRID). A run of N that is walked the other way comes turned."""
    found = []
    for a, (layer, width, pa, _t) in enumerate(ps):
        ways = [_way(*q) for q in zip(pa, pa[1:])]
        for b, (l_, w_, pb, _t) in enumerate(ns):
            if l_ != layer or abs(w_ - width) > 1e-6:
                continue
            for turned in (False, True):
                pb_ = pb[::-1] if turned else pb
                others = [_way(*q) for q in zip(pb_, pb_[1:])]

                def beside(k, l):
                    """how far the piece K of P and L of N run beside each other"""
                    (dx, dy), p = ways[k], pa[k]
                    along = lambda r: dx * (r[0] - p[0]) + dy * (r[1] - p[1])                               # noqa: E731
                    return min(along(pa[k + 1]), along(pb_[l + 1])) - max(0.0, along(pb_[l]))
                for i in range(len(ways)):
                    for j in range(len(others)):
                        offs, m = [], 0
                        while i + m < len(ways) and j + m < len(others):
                            (dx, dy), (ex, ey), p, q = ways[i + m], others[j + m], pa[i + m], pb_[j + m]
                            offs.append(dx * (q[1] - p[1]) - dy * (q[0] - p[0]))
                            if dx * ex + dy * ey < 1 - 1e-9 or not width < abs(offs[m]) <= BESIDE + SAME or max(offs) - min(offs) > ON_GRID:
                                break
                            m += 1
                        while m > 1 and beside(i + m - 1, j + m - 1) < BEGIN:
                            m -= 1
                        if m > 1 and beside(i, j) >= BEGIN:
                            found.append((m, a, i, b, j, turned, offs[:m]))
    out, used = [], set()
    for m, a, i, b, j, turned, offs in sorted(found, key=lambda f: (-f[0], f[1:])):
        last = len(ns[b][3]) - 1
        its = {('P', a, i + k) for k in range(m)} | {('N', b, last - j - k if turned else j + k) for k in range(m)}
        if its & used:
            continue
        used |= its
        n = (*ns[b][:2], ns[b][2][::-1], ns[b][3][::-1]) if turned else ns[b]
        out.append((ps[a][0], ps[a][1], ps[a], i, n, j, m, offs))
    return out


def _sharp(points):
    """how many corners of more than 45 degrees that line has"""
    ways = [_way(*q) for q in zip(points, points[1:])]
    return sum(d[0] * e[0] + d[1] * e[1] < 0.7 for d, e in zip(ways, ways[1:]))


def legs_beside(line, sides):
    """P's and N's corners, half as far to the right and to the left of each piece of LINE as SIDES says of it (N on the left where that is
    positive); None where a piece of one would go back, or the line turns by more than 90 degrees, or the distance changes where it does
    not turn"""
    ways, legs = [_way(*q) for q in zip(line, line[1:])], ([], [])
    for k, (x, y) in enumerate(line):
        i, j = max(k - 1, 0), min(k, len(ways) - 1)
        (dx, dy), (ex, ey), g, h = ways[i], ways[j], sides[i] / 2, sides[j] / 2
        across = dx * ey - dy * ex
        if dx * ex + dy * ey < -1e-6 or abs(across) < 1e-6 and abs(g - h) > SAME / 20:
            return None
        ox, oy = (-dy * g, dx * g) if abs(across) < 1e-6 else ((ex * g - dx * h) / across, (ey * g - dy * h) / across)
        for leg, way in zip(legs, (-1, 1)):
            leg.append((x + way * ox, y + way * oy))
    if any((q[0] - p[0]) * d[0] + (q[1] - p[1]) * d[1] <= 0 for leg in legs for p, q, d in zip(leg, leg[1:], ways)):
        return None
    return legs


class _BesidePartner:
    """What the router asks of a track (pcb_modification.track_clears_fn), for one member of a pair: of the board without the
    partner, which goes the same way at the pair's own distance; and of what the partner has elsewhere, that the track comes no
    nearer to it than the rule lets the two, or than it was."""

    def __init__(self, pcb, config):
        from copy import copy
        from pcb_modification import AT_BOUND, track_clears_fn
        self.pcb, self.config, self.board = pcb, config, copy(pcb)
        self.board._clears_kept = None                  # (it asks for itself)
        self.clears, _base = track_clears_fn(self.board, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)

    def of(self, net_id, partner, layer, width, was, partner_was):
        """the question may_lie(a, b) for a piece of a track of NET_ID, in place of its tracks WAS beside the partner's PARTNER_WAS"""
        from check_drc import check_pad_segment_overlap, check_via_segment_overlap
        from geometry_utils import segment_to_segment_distance_seg as segment_to_segment_distance, via_on_layer    # (check_drc's own is measured from the four ends: too large where two cross)
        from kicad_parser import Segment
        from single_ended_routing import _foreign_seg_arrays
        pcb, board, config = self.pcb, self.board, self.config
        # (the partner's copper counts as the net's own, which is in nobody's way. What was read of the tracks is shared where whoever moves one says so)
        board.segments, board._own_too, told = pcb.segments, partner, getattr(pcb, '_foreign_seg_arr_trust', False)
        if told:
            _foreign_seg_arrays(pcb, layer)
        board._foreign_seg_arr_cache = pcb._foreign_seg_arr_cache if told else None
        board._foreign_seg_arr_trust = True             # (its copper is not touched again)
        gone = {id(s) for s in partner_was}
        rule = config.pair_clearance(net_id, partner, layer, kind='track')
        tracks = [(o, min([rule] + [segment_to_segment_distance(o, s) - (o.width + s.width) / 2 for s in was]))
                  for o in pcb.segments if o.net_id == partner and o.layer == layer and id(o) not in gone]
        # (nor to a via or a pad that it was nearer to. One whose own end kept the rule but for the last digit was asked about no more, and the new track lay 0.0025 mm too near)
        as_near = lambda r, its: r - max([0.0, *(got[1] for got in its if got[0])])                          # noqa: E731
        vias = [(v, as_near(rule, (check_via_segment_overlap(v, s, rule, 0.0) for s in was))) for v in pcb.vias if v.net_id == partner and via_on_layer(v, layer)]
        pads = [(q, config.pad_pair_clearance(q, net_id, layer, other_type='track')) for q in pcb.pads_by_net.get(partner, ())
                if layer in q.layers or '*.Cu' in q.layers]
        pads = [(q, as_near(r, (check_pad_segment_overlap(q, s, r, config.layers, 0.0) for s in was))) for q, r in pads]
        asked = {}

        def may_lie(a, b):
            if (a, b) not in asked:
                new = Segment(*a, *b, width, layer, net_id)
                asked[a, b] = (self.clears(*a, *b, layer, net_id, width)
                               and all(segment_to_segment_distance(o, new) - (o.width + width) / 2 >= r - 1e-4 for o, r in tracks)
                               and not any(check_via_segment_overlap(v, new, r - 1e-4, 0.0)[0] for v, r in vias)
                               and not any(check_pad_segment_overlap(q, new, r - 1e-4, config.layers, 0.0)[0] for q, r in pads))
            return asked[a, b]
        return may_lie


def pulled(stretch, side, asks, least=0.0):
    """(P's corners, N's corners) of a stretch when the line half way between its two members is pulled straight, or None. ASKS: the
    question may_lie(a, b) for a piece of P's track, and of N's. Both keep the ends they have and the direction they have there, and the
    distance they have along a piece that stays; along a new one they go SIDE apart. No corner of more than 45 degrees comes in: the two
    are farther apart round it. Nor do they run nearer to each other than LEAST (between their middles) for longer than they did: a new
    piece on the line of one that stays has the distance they have along that, and that one may be three microns long."""
    from pcb_modification import _SMOOTH_DEGENERATE_LEG, octolinear_ways
    _layer, _width, p, i, n, j, m, offs = stretch
    pp, pn = p[2][i:i + m + 1], n[2][j:j + m + 1]
    middle = lambda a, b: ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)                                            # noqa: E731

    def end(a, b, d):
        """the line's end square to where the later of the two starts, in the direction D from there"""
        t = max(a[0] * d[0] + a[1] * d[1], b[0] * d[0] + b[1] * d[1])
        return middle(*((x + d[0] * (t - x * d[0] - y * d[1]), y + d[1] * (t - x * d[0] - y * d[1])) for x, y in (a, b)))
    first, last = _way(pp[0], pp[1]), _way(pp[-2], pp[-1])
    line = [end(pp[0], pn[0], first), *map(middle, pp[1:-1], pn[1:-1]), end(pp[-1], pn[-1], (-last[0], -last[1]))]
    same = lambda d, e: d[0] * e[0] + d[1] * e[1] > 1 - 1e-9                                                # noqa: E731
    was_apart = [(a, b, _way(a, b), off) for a, b, off in zip(line, line[1:], offs)]

    def apart(corners):
        """how far the two go apart along each piece of the line with those CORNERS; None where its one piece would have to be both ends'"""
        out = []
        for a, b in zip(corners, corners[1:]):
            d = _way(a, b)
            along = lambda q: (q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1]                                    # noqa: E731
            on = [off for p, q, e, off in was_apart if same(d, e) and abs((p[0] - a[0]) * d[1] - (p[1] - a[1]) * d[0]) <= SAME / 10
                  and along(p) <= math.dist(a, b) + SAME and along(q) >= -SAME]
            ends = [off for c, e, off in ((a, line[0], offs[0]), (b, line[-1], offs[-1])) if c == e]
            if len(ends) > 1 and abs(ends[0] - ends[1]) > SAME / 20:
                return None
            out.append(ends[0] if ends else min(on, key=lambda off: (round(abs(off - side), 6), off)) if on else side)
        return out

    def near(corners, sides):
        """mm of the line with those CORNERS along which the two go nearer to each other than LEAST"""
        return sum(math.dist(a, b) for a, b, off in zip(corners, corners[1:], sides or ()) if abs(off) < least - 1e-4)

    def may_lie(corners, before):
        """the two legs of the line with those CORNERS, in place of the one with the corners BEFORE, if they may lie"""
        sides = apart(corners) if _sharp(corners) <= _sharp(before) else None
        if sides and near(corners, sides) > near(before, apart(before)) + SAME:
            return None
        legs = legs_beside(corners, sides) if sides else None
        return legs if legs and all(ask(a, b) for leg, ask in zip(legs, asks) for a, b in zip(leg, leg[1:])) else None

    def lies(poly, a, b, points):
        points = points[:1] + [q for q in points[1:-1] if min(math.dist(q, points[0]), math.dist(q, points[-1])) > _SMOOTH_DEGENERATE_LEG] + points[-1:]
        if a == 0 and not same(_way(*points[:2]), first) or b == len(poly) - 1 and not same(_way(*points[-2:]), last):
            return False
        return may_lie(poly[max(a - 1, 0):a] + points + poly[b + 1:b + 2], poly[max(a - 1, 0):b + 2]) is not None
    now, legs = [(q, k) for k, q in enumerate(line)], None
    for a, (b, points, _mm) in sorted(octolinear_ways(line, lies, to_the_nm=True).items()):
        # (asked piece by piece above, each beside the line as it was: now beside the ways already taken)
        x, y = (next(k for k, q in enumerate(now) if q[1] == c) for c in (a, b))
        new = now[:x + 1] + [(q, None) for q in points[1:-1]] + now[y:]
        got = may_lie(*([q for q, _k in its] for its in (new, now)))
        if got:
            now, legs = new, got
    # (a corner that stays is the old one to the last digit)
    return legs and [[was[0], *(next((q for q in was if math.dist(q, c) < SAME / 10), c) for c in leg[1:-1]), was[-1]]
                     for was, leg in zip((pp, pn), legs)]


class _Exchange:
    """Tracks of a pair's members on the board PCB given for others, where nothing is the worse for it: no net falls apart, no other net's pour is cut from a pad, no more
    track lies in a band the board keeps apart (keep_away), and no more of the pair's way is apart, as the pair step's own grade counts it (a part of one may have run
    beside another part of the other). FREE {id: the track}, those that may go, is kept in step. NARROW: the tracks that come make necks as
    narrow as the rules let them, meander by meander: a pour is asked for a little more still than a way pulled straight is"""

    def __init__(self, pcb, config, free, narrow=False):
        from pcb_modification import AT_BOUND, track_clears_fn
        from plane_fill_model import _PINCH_BAND
        from pour_guard import PourSplitCheck
        self.pcb, self.config, self.free, self.read, self.of = pcb, config, free, None, {}
        self.clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance, AT_BOUND)
        self.pours = PourSplitCheck(pcb, base, follow=narrow, by_layer=not narrow)
        # (a round knock-out is read as a polygon inside it, KiCad's is one outside: where it says a neck of 0.099 mm is none, 0.095 passed here)
        self.spares = (0.0, NECK / _PINCH_BAND) if narrow else (0.0,)

    def tracks(self, net):
        """the tracks of the net on the board as it is now"""
        if self.read is not self.pcb.segments:      # (a new list with each part that is laid, and many questions between two)
            self.read, self.of = self.pcb.segments, {}
            for s in self.read:
                self.of.setdefault(s.net_id, []).append(s)
        return self.of.get(net, [])

    def beside(self, ids, gaps, net, layer, width):
        """The question fits(old, new) for a part of the track of NET, one of the pair IDS, on LAYER: do the two members run no less beside each other at the GAPS, and come out no
        more different in length, with the corners NEW in place of OLD? What `lay` asks of the whole pair, of the one part, so that a search goes on to a shorter part
        where a long one fails it; and no more of it nearer to the other than the wider of the gaps"""
        from diff_pair_custody import COUPLED_GAP_FACTOR
        from geometry_utils import ByPlace
        from kicad_parser import Segment
        from net_queries import diff_pair_coupling
        other = ids[net == ids[0]]
        own, theirs = self.tracks(net), self.tracks(other)
        mm = lambda way: sum(math.dist(*q) for q in zip(way, way[1:]))                                      # noqa: E731
        longer = sum(mm(((s.start_x, s.start_y), (s.end_x, s.end_y))) for s in own) - sum(mm(((s.start_x, s.start_y), (s.end_x, s.end_y))) for s in theirs)
        theirs, known = ByPlace(s for s in theirs if s.layer == layer), {}

        def coupled(way, off):
            """how much of that way runs beside the other member no farther off than that"""
            k = (off, *way)
            if k not in known:                      # (each way that may come is asked beside the one that is there)
                known[k] = diff_pair_coupling(None, net, other, None, off, p_tracks=[Segment(*a, *b, width, layer, net) for a, b in zip(way, way[1:])],
                                              n_tracks=theirs.near(off + width, *way), obstruction=False)['coupled_mm']
            return known[k]

        def fits(old, new):
            less, near = mm(old) - mm(new), max(gaps) - 2 * SAME
            return abs(longer - less) <= abs(longer) + SAME and coupled(new, near) <= coupled(old, near) + SAME and all(
                coupled(new, COUPLED_GAP_FACTOR * gap) + max(longer, 0.0) - max(longer - less, 0.0) >= coupled(old, COUPLED_GAP_FACTOR * gap) - SAME for gap in gaps)
        return fits

    def lay(self, ids, gaps, its, level=False):
        """whether the tracks came for the ones that go: ITS [(net, layer, width, those that go, those that come)] of the pair IDS, GAPS the ones it is graded at. LEVEL: only
        where the two members come out no more different in length"""
        from check_connected import check_net_connectivity
        from diff_pair_custody import COUPLED_GAP_FACTOR
        from keep_away import band_meter
        from net_queries import diff_pair_coupling
        pcb = self.pcb
        for net, layer, width, was, new in its:
            meter = band_meter(pcb, self.config, net)
            if meter and sum(meter(layer, s.start_x, s.start_y, s.end_x, s.end_y, width) for s in new) > 1e-9 + sum(
                    meter(layer, s.start_x, s.start_y, s.end_x, s.end_y, width) for s in was):
                return False
        gone = {id(s) for *_q, was, _new in its for s in was}
        before = pcb.segments
        after = [s for s in before if id(s) not in gone] + [s for *_q, new in its for s in new]
        had, has = ({i: [s for s in tracks if s.net_id == i] for i in {*ids, *(net for net, *_q in its)}} for tracks in (before, after))
        mm = lambda tracks: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in tracks)       # noqa: E731
        uneven = lambda both: abs(mm(both[ids[0]]) - mm(both[ids[1]]))                                      # noqa: E731
        if level and uneven(has) > uneven(had) + SAME:
            return False

        def apart(both, gap):
            p, n = (both[i] for i in ids)
            return diff_pair_coupling(None, *ids, None, COUPLED_GAP_FACTOR * gap, p_tracks=p, n_tracks=n, obstruction=False)['uncoupled_mm']
        if any(apart(has, gap) > apart(had, gap) + SAME for gap in gaps):
            return False

        def parts(both, net):
            vias = [v for v in pcb.vias if v.net_id == net]
            return check_net_connectivity(net, both[net], vias, pcb.pads_by_net.get(net, []), [], pcb_data=pcb).get('num_components') or 1
        if any(1 < parts(has, net) > parts(had, net) for net, *_q in its):
            return False
        if self.pours.zones:
            for k, (net, layer, width, was, new) in enumerate(its):
                if any(self.pours.cut(net, layer, width, was, new, spare=s) for s in self.spares):
                    for other, _layer, _width, was_, new_ in its[:k]:
                        self.pours.commit(other, new_, was_)
                    return False
                self.pours.commit(net, was, new)
        pcb.segments, pcb._foreign_seg_arr_cache = after, None
        self.free.update((id(s), s) for *_q, new in its for s in new)
        return True


def least_apart(config, ids, layer, width, side, gap, ruled=False, floor=0.0):
    """(mm between the middles) How near the two members IDS of a pair, WIDTH wide on LAYER, may come where they are drawn anew, that go SIDE apart along most of their way:
    as KiCad grades them. By the clearance that the board asks of the two; by GAP, their class's, where that is less, but by no less than the board's own minimum
    (FLOOR), and not where a rule of the board sets the clearance of the pair; and where a rule gives the gap (RULED) by the larger of the two. Never held farther
    apart than they go now"""
    asked = config.pair_clearance(*ids, layer, kind='track')
    if ruled:
        asked = max(asked, gap)
    elif config.coupled_pair_value(*ids, 'track', layer) is None:
        asked = min(asked, max(gap, floor))
    return min(abs(side), width + asked)


def pull_pairs(pcb, config, pairs, free, ruled=(), floor=0.0):
    """The PAIRS {(P's net id, N's): the gap their class gives them} pulled straight on the board PCB, of the tracks in FREE {id: the track}, which is kept in step: (how
    many stretches of both members moved, how many ways of one alone). Where the two go together, both or neither (`pulled`); the rest of either by itself, as a single track
    is, where the two come out no more different in length, and no less of their way at the least gap a pair may be drawn at, be their class's a wider one. Neither where
    something is the worse for it (_Exchange), nor nearer to each other than they may be (`least_apart`; RULED: the pairs whose gap a rule of the board gives, FLOOR: its
    minimum clearance)."""
    from kicad_parser import Segment
    from single_ended_routing import fixed_copper
    asks, board = [_BesidePartner(pcb, config) for _ in range(2)], _Exchange(pcb, config, free)
    together = alone = 0
    for ids in ticking(pairs):
        runs, beside = [own_runs(pcb, i, free, into_pads=True) for i in ids], set()
        for stretch in stretches(*runs):
            layer, width, p, i, n, j, m, offs = stretch
            was, one = [[s for its in run[3][k:k + m] for s in its] for run, k in ((p, i), (n, j))], max(offs) - min(offs) <= SAME
            if one:
                beside.update(id(s) for its in was for s in its)
            # (a new piece as far apart as the two go along most of their way)
            along = {}
            for off, *q in zip(offs, p[2][i:], p[2][i + 1:]):
                along[round(off, 4)] = along.get(round(off, 4), 0.0) + math.dist(*q)
            side = min(offs, key=lambda off: (-round(along[round(off, 4)], 3), round(off, 4)))
            least = least_apart(config, ids, layer, width, side, pairs[ids], ids in ruled, floor)
            got = pulled(stretch, side, [q.of(a, b, layer, width, x, y) for q, a, b, x, y in zip(asks, ids, ids[::-1], was, was[::-1])], least)
            if not got:
                continue
            # (a straight piece that stays keeps its tracks)
            old = [{(run[2][q], run[2][q + 1]): run[3][q] for q in range(k, k + m)} for run, k in ((p, i), (n, j))]
            new = [[Segment(*a, *b, width, layer, i_) for a, b in zip(leg, leg[1:]) if (a, b) not in its] for i_, leg, its in zip(ids, got, old)]
            stay = {id(s) for leg, its in zip(got, old) for q in zip(leg, leg[1:]) for s in its.get(q, ())}
            if board.lay(ids, {abs(side) - width, pairs[ids]}, [(i_, layer, width, [s for s in w if id(s) not in stay], x) for i_, w, x in zip(ids, was, new)], level=not one):
                together += 1
                beside.update(id(s) for its in was for s in its)
        for i_, its in zip(ids, runs):
            for run in its:
                gaps = {pairs[ids], config.clearance}
                with fixed_copper(pcb):                 # (nothing is laid before all is asked)
                    ways = _alone(run, beside, i_, board, board.beside(ids, gaps, i_, *run[:2]))
                alone += sum(board.lay(ids, gaps, [(i_, *run[:2], was, new)], level=True) for was, new in ways)
    return together, alone


def _alone(run, beside, net_id, board, fits):
    """[(tracks that go, tracks that come)]: the ways, shorter or as long with fewer corners, of the parts of the RUN of one member that go beside the other nowhere (their
    tracks in none of BESIDE); no corner of more than 45 degrees comes in, and none that FITS (_Exchange.beside) refuses"""
    from kicad_parser import Segment
    from pcb_modification import _SMOOTH_DEGENERATE_LEG, clears_in_place, octolinear_ways
    layer, width, points, tracks = run
    free = [not any(id(s) in beside for s in its) for its in tracks]
    out, k = [], 0
    while k < len(tracks):
        m = k
        while m < len(tracks) and free[m]:
            m += 1
        if m - k > 1:
            line = points[k:m + 1]

            def lies(poly, a, b, way):
                # (the pieces before and after it count for the corners at its ends)
                before = poly[a - 1:a] or points[k - 1:k] if a or k else []
                after = poly[b + 1:b + 2] or points[m + 1:m + 2]
                return _sharp([*before, *way, *after]) <= _sharp([*before, *poly[a:b + 1], *after]) and clears_in_place(
                    board.clears, board.config, way, poly[a:b + 1], layer, net_id, width) and fits(poly[a:b + 1], way)
            beyond = points[k - 1] if k else None, points[m + 1] if m + 1 < len(points) else None
            for a, (b, way, _mm) in sorted(octolinear_ways(line, lies, to_the_nm=True, beyond=beyond).items()):
                new = [Segment(*p, *q, width, layer, net_id) for p, q in zip(way, way[1:]) if math.dist(p, q) > _SMOOTH_DEGENERATE_LEG]
                out.append(([s for its in tracks[k + a:k + b] for s in its], new))
        k = m + 1
    return out


def runs_own(pcb, given=None):
    """[the tracks of PCB that a last step may draw anew]: those the board GIVEN to the run has not; without it those that nobody has
    locked. No arc, and none that a group holds"""
    from improvement_gate import also_on
    had = also_on(pcb, pcb.segments, given, given.segments) if given else ()
    return [s for s in pcb.segments if id(s) not in had and s.net_id and not s.graphic and not getattr(s, 'arc', 0) and not s.held_by and (given or not s.locked)]


@a_run
def pull(pcb, board, given=None, progress_callback=None, own=None, config=None, clearance=None):
    """(the tracks of PCB, read from the file BOARD, that go; those that come for them; what was done), the tracks that the
    board GIVEN has as well left as they are, the others drawn at CLEARANCE (rules_of). OWN: the tracks that may go, where the caller knows them;
    CONFIG: the rules it holds them to"""
    from collections import Counter
    from kicad_parser import pour_zones
    from list_nets import board_constraint, class_diff_pair_geometry, read_design_rules, resolve_net_class
    from net_queries import find_differential_pairs
    from clean_angles import ASIDE
    from pcb_modification import MIDDLE_NEAR, collapse_strict_redundant, merge_collinear_segments, smooth_octolinear_chains, split_kicad_dangling_hosts, waiting_pad_rooms
    from single_ended_routing import spliced_copper
    config, alone, poured = config or rules_of(pcb, board, clearance), left_alone(pcb, board), {}
    for z in pour_zones(pcb.zones):
        poured.setdefault(z.net_id, set()).add(z.layer)
        if alone.get(z.net_id) == 'a pair':         # (two supplies whose names read as a pair)
            del alone[z.net_id]
    at, in_order = lambda x, y: (round(x, 4), round(y, 4)), {}                                              # noqa: E731

    def in_turn():
        """Put the tracks in the order they have in every look: the same tracks in another order, as KiCad saves them, come out the same, and the plugin's, whose coordinates
        differ from the file's in their last digits. And the same tracks drawn the other way: the passes walk a run from the start of its first track, so where two ways tie,
        the way it was drawn picked one. Each track starts at the end that sorts first; the copper a part draws is no track and stays as it is: check_drc knows its pieces by
        their two ends. Before every round and not once: what a round lays stands last, and the next look at the board would walk it another way and take the other of two"""
        for s in pcb.segments:
            if in_order.get(id(s), (None,))[0] is not s:            # (once for each track: none that lies on the board is drawn elsewhere, another comes for it)
                a, b = at(s.start_x, s.start_y), at(s.end_x, s.end_y)
                if b < a and not getattr(s, 'arc', 0) and not getattr(s, 'graphic', False):
                    s.start_x, s.start_y, s.end_x, s.end_y = s.end_x, s.end_y, s.start_x, s.start_y
                in_order[id(s)] = s, (s.net_id in pcb.nets and pcb.nets[s.net_id].name or '', s.layer, round(s.width, 4), *sorted((a, b)))
        pcb.segments, pcb._foreign_seg_arr_cache = sorted(pcb.segments, key=lambda s: in_order[id(s)][1]), None
    in_turn()
    rules = read_design_rules(board) or {}
    classes = rules.get('classes') or {}
    own_rules = getattr(config, 'rules', None)

    ruled = set()                                   # (the pairs whose gap a rule of the board or a tuning profile gives)

    def gap(name, q):
        """the gap that the class of the pair Q, NAME, gives it; the widest that a rule of the board or its tuning profile asks on a layer, where one does"""
        its = class_diff_pair_geometry(classes.get(resolve_net_class(q.p_net_name, rules)), classes.get('Default'))[1] or config.clearance
        if own_rules is None or not (any('diff_pair_gap' in r.constraints for r in own_rules.rules) or own_rules.tuning_profile(q.p_net_id)):
            return its
        ruled.add((q.p_net_id, q.n_net_id))
        return max(own_rules.draw_size('diff_pair_gap', q.p_net_id, layer, default=its, diff_pair=name) for layer in pcb.board_info.copper_layers)
    pairs = {(q.p_net_id, q.n_net_id): gap(name, q) for name, q in sorted(find_differential_pairs(pcb, ['*']).items(), key=lambda q: q[1].p_net_name)
             if alone.get(q.p_net_id) == alone.get(q.n_net_id) == 'a pair'}
    paired = {i for ids in pairs for i in ids}
    if own is None:
        own = runs_own(pcb, given)
        if given is None:                           # (nobody says whose the tracks are: what ends loose may be meant so, an antenna, a line to measure at, a spur)
            theirs = loose_ways(pcb)
            own = [s for s in own if id(s) not in theirs]
    free, beside = [], {}
    for s in own:
        if s.net_id in paired:
            beside[id(s)] = s
        elif s.net_id not in alone and s.layer not in poured.get(s.net_id, ()):
            free.append(s)
    was, nets = list(pcb.segments), {s.net_id for s in free}
    before, old, ours, known = corners(was), {id(s) for s in was}, {*map(id, free), *beside}, {id(s): s for s in free}
    spans, moved, legs, rounds, ends = 0, 0, 0, 0, 0
    pcb._clears_kept = {}                           # (nothing but tracks moves in here: whoever asks where one may lie shares what that was made of, pcb_modification.track_clears_fn)
    rooms = waiting_pad_rooms(pcb, config, config.clearance)
    say = progress_callback or (lambda *_a: None)
    idle = set()                                    # (bits at the rim of a via that joins nothing else, which stay as they are: rim_bits)
    its = lambda s: (id(s) not in old or id(s) in ours) and id(s) not in idle                               # noqa: E731
    every = asked = {*nets, *paired}
    pulled_, near = set(), None                     # (NEAR: the tracks that are to be asked, None all of them)
    say(0, 0, 'Tracks cut back to what they join...')
    for ids, may_go in ((nets, known), (paired, beside)):
        rim_bits(pcb, ids, may_go, idle)
        for i in idle & set(may_go):
            del may_go[i]
        cut_tails(pcb, ids, may_go)
    mine = {id(s) for s in own}
    drawn = lambda: [s for s in pcb.segments if id(s) in mine or id(s) not in old]                          # noqa: E731
    odd, squares, uneven, led_on, out = [], 0, {}, {}, (0, 0.0)
    settled = {q: {} for q in ('crumbs', 'ends', 'pairs', 'doubled', 'crumbs left', 'tails', 'split')}  # (each pass's own: what it need not look at again)
    for look in range(PASSES):                      # (a corner cut opens a straighter way beyond it: what the cuts moved is asked again, until none is cut)
        for again in range(PASSES * look, PASSES * (look + 1)):
            say(0, 0, 'Tracks led to the middle of their pads and vias...')
            in_turn()
            crumbs(pcb, nets & set(poured), known, settled['crumbs'])
            # (from the second time on the ends that what went has left beside their pads' middles; after a corner cut or a pin left by its end as at first, or the next look at
            # this board would find an end to lead)
            with spliced_copper(pcb):
                led = {**to_middles(pcb, config, nets, known, again % PASSES and MIDDLE_NEAR, laid=led_on, settled=settled['ends']),
                       **to_middles(pcb, config, paired, beside, again % PASSES and MIDDLE_NEAR, over=False, laid=led_on, settled=settled['pairs'])}
            asked = asked | set(led)
            if not asked:
                break
            ends += sum(led.values())
            at_once, in_parts = WHOLE, set()
            for _again in range(ROUNDS):
                in_turn()
                now = pcb.segments
                say(0, 0, f'Tracks pulled straight, round {rounds + 1}...')
                laid = [s for s in now if s.net_id in nets and its(s) and (near is None or id(s) in near or s.net_id in led)]
                with spliced_copper(pcb):
                    _n, _nets, _gone, _new, said = smooth_octolinear_chains(
                        [{'new_segments': laid}], pcb, asked & nets, clearance=config.clearance, keep_input_copper=True, net_clearances=config.net_clearances,
                        board_edge_clearance=config.board_edge_clearance, config=config, to_the_nm=True, last=rooms, max_chain_segs=at_once)
                    rounds += 1
                    spans += said['spans']
                    say(0, 0, f'Pairs pulled straight, round {rounds}...')
                    together, single = pull_pairs(pcb, config, {q: g for q, g in pairs.items() if set(q) & asked}, beside, ruled, board_constraint(board, 'min_clearance', rules) or 0.0)
                moved, legs = moved + together, legs + single
                in_parts |= said['kept_nets']
                asked, near = by_what_moved(now, pcb.segments)
                asked, led = asked & every, {}
                if not asked:
                    if at_once == PART or not in_parts:
                        break
                    at_once, asked, near = PART, in_parts, None
            # (a way pulled straight that joins the net elsewhere too leaves a piece that joins nothing. And one that ends on another
            # track's middle may read as loose to KiCad, which counts tracks' ends: that track is cut there. The route step does both
            # to its own copper, and check_weird names both on the board that ships)
            say(0, 0, 'Tracks pulled straight: what they no longer need...')
            pulled_, had = {s.net_id for s in pcb.segments if id(s) not in old}, pcb.segments
            if pulled_:
                rim_bits(pcb, pulled_, {id(s): s for s in pcb.segments if its(s)}, idle)
            stay = still_leads(pcb, led_on)
            theirs = lambda: [s for s in pcb.segments if s.net_id in pulled_ and its(s) and id(s) not in stay]  # noqa: E731
            if pulled_:
                collapse_strict_redundant([{'new_segments': theirs()}], pcb, pulled_, keep_input_copper=True, keep_middles=ASIDE, settled=settled['doubled'])
                crumbs(pcb, pulled_ & set(poured), {id(s): s for s in theirs()}, settled['crumbs left'])
                cut_tails(pcb, pulled_, {id(s): s for s in theirs()}, settled['tails'])
                # (a track cut here and not at the last only: where another ends on it a way may turn, and the next look would find it cut)
                split_kicad_dangling_hosts(pcb, pulled_, {id(s) for s in pcb.segments if not its(s)}, settled=settled['split'])
            known = {id(s): s for s in pcb.segments if s.net_id in nets and its(s)}
            beside = {id(s): s for s in pcb.segments if s.net_id in paired and its(s)}
            asked, near = by_what_moved(had, pcb.segments)
            asked &= every
        say(0, 0, 'Tracks pulled straight: the last bits at odd angles...')
        in_turn()
        with spliced_copper(pcb):
            mended, odd = odd_bits(pcb, config, drawn())
        pulled_ |= set(mended)
        say(0, 0, 'Tracks pulled straight: square corners cut...')
        had = pcb.segments
        with spliced_copper(pcb):
            cut = cut_corners(pcb, config, {id(s): s for s in drawn() if s.net_id in paired or s.net_id in nets and s.layer not in poured.get(s.net_id, ())}, pairs, uneven)
        squares += cut
        say(0, 0, 'Slender pins left by their short side...')
        two = {q: gap for q, gap in pairs.items() if q not in ruled}
        with spliced_copper(pcb):
            led, more = by_the_short_side(pcb, config, {id(s): s for s in drawn() if any(s.net_id in q for q in two) or s.net_id in nets and s.layer not in poured.get(s.net_id, ())},
                                          two, uneven)
        out = out[0] + led, out[1] + more
        if not cut and not led:
            break
        known = {id(s): s for s in pcb.segments if s.net_id in nets and its(s)}
        beside = {id(s): s for s in pcb.segments if s.net_id in paired and its(s)}
        asked, near = by_what_moved(had, pcb.segments)
        asked &= every
    say(0, 0, 'Lines moved off soldered pins...')
    with spliced_copper(pcb):
        off = off_the_pins(pcb, config, {id(s): s for s in drawn() if s.net_id in nets and s.layer not in poured.get(s.net_id, ())})
    out_of_windows(pcb, every, {id(s): s for s in drawn()})
    pulled_ |= {s.net_id for s in pcb.segments if id(s) not in old}
    if pulled_:
        cut_tails(pcb, pulled_, {id(s): s for s in drawn()})
        merge_collinear_segments([{'new_segments': [s for s in drawn() if s.net_id in pulled_]}], pcb, pulled_, keep_input_copper=True)
        split_kicad_dangling_hosts(pcb, pulled_, {id(s) for s in pcb.segments if not its(s)})
    pcb._clears_kept = None
    now = {id(s) for s in pcb.segments}
    gone, new = [s for s in was if id(s) not in now], [s for s in pcb.segments if id(s) not in old]
    fast = {(s.net_id, s.layer) for s in gone if s.locked}
    for s in new:
        s.locked = (s.net_id, s.layer) in fast
    mm = lambda ss: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in ss)                   # noqa: E731
    return gone, new, {'nets': len({s.net_id for s in new} - paired), 'of': len(nets), 'corners': [before, corners(pcb.segments)], 'ends': ends,
                       'pairs': sum(any(s.net_id in ids for s in new) for ids in pairs), 'pairs_of': len(pairs), 'stretches': moved, 'legs': legs,
                       'saved_mm': round(mm(gone) - mm(new), 2) + 0.0, 'rounds': rounds, 'spans': spans, 'cut': squares, 'odd_left': len(odd), 'off_pins': [off[0], round(off[1], 2)], 'short_side': [out[0], round(out[1], 2)],
                       'left': dict(sorted(Counter(why for i, why in alone.items() if i not in paired).items()))}


def write_tracks(board, out, pcb, gone, new):
    """The file OUT: the file BOARD, whose PCB this is, with the tracks GONE taken out and the tracks NEW put in, and its siblings by it.
    Whether every track that goes was in the file"""
    import shutil
    from copy_board import copy_siblings
    from kicad_parser import board_uses_name_nets
    from kicad_writer import generate_segment_sexpr
    from route import _strip_written_copper
    if os.path.abspath(out) != os.path.abspath(board):
        shutil.copyfile(board, out)
        copy_siblings(board, out)
    names, missed = {i: n.name for i, n in pcb.nets.items()}, []
    if gone:
        _strip_written_copper(out, gone, [], names, match_width=True, unmatched_out=missed)
        if missed:
            print(f'ERROR: {len(missed)} track(s) to take out are not in the file', file=sys.stderr)
            return False
    if new:
        with open(out, encoding='utf-8', newline='') as f:
            text = f.read()
        named = board_uses_name_nets(text)
        add = '\n'.join(generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, s.net_id,
                                               names[s.net_id] if named else None).replace(
                                                   '(layer ', '(locked yes)\n\t\t(layer ' if s.locked else '(layer ', 1) for s in new)
        end = text.rstrip().rindex(')')
        with open(out, 'w', encoding='utf-8', newline='') as f:
            f.write(text[:end].rstrip() + '\n' + add + '\n' + text[end:])
        from net_tie_order import put_first
        put_first(out)
    return True


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from kicad_parser import parse_kicad_pcb
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--given', metavar='BOARD', help='the board the run was given: a track it has as well stays as it is')
    p.add_argument('--clearance', type=float, metavar='MM', help=CLEARANCE_HELP)
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    gone, new, said = pull(pcb, args.input, parse_kicad_pcb(args.given) if args.given else None, progress_callback=line_callback(),
                           clearance=args.clearance)
    if not write_tracks(args.input, args.output, pcb, gone, new):
        return 1
    a, b = said['corners']
    print(f"  Pulled straight: {said['nets']} of {said['of']} net(s), " + (f"{said['pairs']} of {said['pairs_of']} pair(s), " if said['pairs_of'] else '')
          + f"corners {a} -> {b}, " + (f"{said['cut']} square one(s) cut, " if said['cut'] else '')
          + (f"{said['off_pins'][0]} line(s) moved off soldered pins, " if said['off_pins'][0] else '') + f"{said['ends']} end(s) taken to the middle of their pad or via, {abs(said['saved_mm']):g} mm "
          f"{'less' if said['saved_mm'] >= 0 else 'more'} track, in {said['rounds']} round(s)" + (f"; {said['odd_left']} track(s) left at an odd angle, no clear way at 0, 45 and 90" if said['odd_left'] else '') + ('; left alone: ' + ', '.join(f'{n} net(s) with {w}' for w, n in said['left'].items())
                                          if said['left'] else ''))
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
