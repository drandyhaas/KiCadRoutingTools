"""The stairs taken out of a finished board's tracks.

    python3 py_router/pull_straight.py IN.kicad_pcb OUT.kicad_pcb [--given BOARD] [--clearance MM]

A lane that goes along and aside is drawn in small steps wherever others lie beside it: each kept to the room there was when it
was laid, and stepped where its neighbour stepped. A straight run and a diagonal are as long, and that is how a designer draws
it. The route step's smoothing (pcb_modification.smooth_octolinear_chains) takes such steps out of the tracks it has laid
itself, asking each once: the neighbour that stood in the way may move after it was asked, and what a step before it laid, the
bus step's lanes above all, is never asked. Here every net is laid and none needs the room any more:

- every track of a signal net is asked, again and again until none moves: the outermost lane of a bus has room first, then
  the next;
- a way is changed for one that is shorter, or as long with fewer corners, at 0, 45 and 90 degrees, clear of all that the
  router keeps clear of (pcb_modification.track_clears_fn), and that parts no other net's pour from a pad;
- the two tracks of a PAIR are pulled together, where both run the same way at one distance (pull_pairs): the line half way
  between them is pulled as a single track is, and both are drawn from it, or neither. The gap between them stays, and so does
  the difference of their lengths. Where they do not -- one turns into its pad, the two were laid as singles --, either goes by
  itself like a single track, where no more of the pair's way comes out apart and the two no more different in length;
- of a net that was pulled, what joins nothing any more goes, as the route step takes it out of its own copper: the bit from a
  corner that now lies in a pad to the pad's middle;
- vias, pads and joints stay where they are, and so does the copper whose shape was asked for: the tracks of the board the run
  was GIVEN, locked or held ones among them, matched groups and nets of a declared impedance
  (protected_nets), a net with a pour, and one that a length or skew rule of the board holds and that keeps to it now. A lock
  the GIVEN board has not is the run's own, on a lane the later steps are to leave where it is: the lane is pulled, and what
  comes for it is locked as it was. Without --given every lock is the user's.
"""
import json
import math
import os
import sys

from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Times every track is asked at most. (Until none moves took 4 to 9 on boards of up to 460 nets.)
ROUNDS = 12

#: Why protected_nets holds a net whose way is to be kept but whose shape nobody asked for: a lane of the bus step
LANES = ('bus', 'router bus')

#: What `--clearance` is to a step on the finished board (match_lengths.py too)
CLEARANCE_HELP = ("the Default net class's clearance (default: the project's, which a step before that narrowed one net has written down to "
                  "that net's): for a board that keeps its own rules, theirs")
#: (mm between the middles) Two members of a pair farther apart than this do not go together
BESIDE = 1.0
#: (mm) By how much a pour's neck has to stay wider than its least width where NARROW asks (_Exchange)
NECK = 0.02
#: (mm) What two distances may differ by and be one, and how far two members have to run beside each other where a stretch begins and ends
SAME, BEGIN = 1e-3, 0.02


def rules_of(pcb, board, clearance=None):
    """The config that holds a track of PCB, read from the file BOARD, to all that the route step holds it to. CLEARANCE: the Default
    class's, where the project may say less: a step before that narrowed one net has written it down for all (#1160)"""
    import routing_defaults as RD
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    from kicad_dru import install_layer_clearances
    from keep_away import normalize_keep_away_specs, resolve_keep_away
    from list_nets import board_default_netclass_clearance, net_clearance_map_by_id
    from net_keepouts import attach
    from routing_config import GridRouteConfig
    config = GridRouteConfig(
        clearance=clearance or board_default_netclass_clearance(board) or RD.CLEARANCE, layers=list(pcb.board_info.copper_layers),
        board_edge_clearance=max(read_project_edge_clearance(board) or 0.0, fab_edge_floor(board)))
    config.net_clearances = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name}) or {}
    config.keep_away = normalize_keep_away_specs(resolve_keep_away(None, board, pcb, announce=False) or ())
    config.keep_away_free, config.keep_away_cost = RD.KEEP_AWAY_FREE, RD.KEEP_AWAY_COST
    install_layer_clearances(config, None, board, pcb, net_keepouts=True)
    attach(pcb, getattr(getattr(config, 'rules', None), 'net_keepouts', None))
    return config


def left_alone(pcb, board):
    """{net id: why its tracks stay as they are} (the module's text)"""
    from check_drc import _length_rule_pass, _pair_rule_pass
    from cleanup_pipeline import _length_window_net_ids, _skew_bound_net_ids
    from kicad_parser import pour_zones
    from net_queries import find_differential_pairs
    from protected_nets import impedance_reapplies, read_for_pcb_data, read_impedance_for_pcb_data
    out = {i: 'a pair' for q in find_differential_pairs(pcb, ['*']).values() for i in (q.p_net_id, q.n_net_id)}
    out.update((z.net_id, 'a pour') for z in pour_zones(pcb.zones))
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


def corners(segments):
    """How many corners the tracks SEGMENTS have: two that meet end to end on a layer, no third one there, in different directions"""
    at = {}
    for s in segments:
        for x, y, u, v in ((s.start_x, s.start_y, s.end_x, s.end_y), (s.end_x, s.end_y, s.start_x, s.start_y)):
            if math.hypot(u - x, v - y) > 1e-6:
                at.setdefault((s.net_id, s.layer, round(x, 3), round(y, 3)), []).append(math.atan2(v - y, u - x))
    return sum(len(a) == 2 and abs(math.pi - abs(a[0] - a[1]) % (2 * math.pi)) > math.radians(3) for a in at.values())


def own_runs(pcb, net_id, free):
    """The tracks of one net that may move ({id: the track} in FREE) as runs: (layer, width, [its corners], [the tracks of each straight
    piece between two of them]). A run ends where other copper of the net stands: a via, a pad, a third track, another width, a
    track that stays; a piece that such copper stands on anywhere else is in none."""
    from check_drc import point_to_pad_distance, segment_to_segment_distance
    from geometry_utils import point_to_segment_distance
    from kicad_parser import Segment
    key = lambda x, y: (round(x, 3), round(y, 3))                                                           # noqa: E731
    segs = [s for s in pcb.segments if s.net_id == net_id and not s.graphic]
    vias = [v for v in pcb.vias if v.net_id == net_id]
    stops, at = {key(v.x, v.y) for v in vias}, {}
    for s in segs:
        for x, y in {key(s.start_x, s.start_y), key(s.end_x, s.end_y)}:
            at.setdefault((s.layer, (x, y)), []).append(s)
    pads = {s.layer: [q for q in pcb.pads_by_net.get(net_id, ()) if s.layer in q.layers or '*.Cu' in q.layers] for s in segs}
    loose = lambda s: id(s) in free and s.width > 0 and key(s.start_x, s.start_y) != key(s.end_x, s.end_y)  # noqa: E731

    def on(p, s):
        """the one track a run goes on in from the end P of the track S"""
        its = at[s.layer, p]
        o = next((o for o in its if o is not s), None) if len(its) == 2 else None
        return o if o is not None and loose(o) and o.width == s.width and p not in stops \
            and not any(point_to_pad_distance(*p, q) <= s.width / 2 for q in pads[s.layer]) else None

    def held(points, run):
        """[whether other copper of the net stands on that track of the run, and at neither end of the run]"""
        s, w, mine = run[0], run[0].width, set(map(id, run))
        ends = [Segment(*q, *q, w, s.layer, net_id) for q in (points[0], points[-1])]
        hands = [(lambda t, v=v: point_to_segment_distance(v.x, v.y, t.start_x, t.start_y, t.end_x, t.end_y), (v.size + w) / 2) for v in vias]
        hands += [(lambda t, o=o: segment_to_segment_distance(t, o), (o.width + w) / 2) for o in segs if o.layer == s.layer and id(o) not in mine]

        def to_pad(q):
            def off(t):
                n = max(1, int(math.hypot(t.end_x - t.start_x, t.end_y - t.start_y) / 0.05))
                return min(point_to_pad_distance(t.start_x + (t.end_x - t.start_x) * k / n, t.start_y + (t.end_y - t.start_y) * k / n, q) for k in range(n + 1))
            return off, w / 2 + 1e-9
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
    """Where two members of a pair go together: [(layer, width, P's run, its first piece, N's run, its first piece, the pieces, how far
    N lies to the left of P)], the same directions piece by piece at one distance. A run of N that is walked the other way comes turned."""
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
                        side, m = None, 0
                        while i + m < len(ways) and j + m < len(others):
                            (dx, dy), (ex, ey), p, q = ways[i + m], others[j + m], pa[i + m], pb_[j + m]
                            off = dx * (q[1] - p[1]) - dy * (q[0] - p[0])
                            if dx * ex + dy * ey < 1 - 1e-9 or not width < abs(off) <= BESIDE or side is not None and abs(off - side) > SAME:
                                break
                            side, m = off if side is None else side, m + 1
                        while m > 1 and beside(i + m - 1, j + m - 1) < BEGIN:
                            m -= 1
                        if m > 1 and beside(i, j) >= BEGIN:
                            found.append((m, a, i, b, j, turned, side))
    out, used = [], set()
    for m, a, i, b, j, turned, side in sorted(found, key=lambda f: (-f[0], f[1:])):
        last = len(ns[b][3]) - 1
        its = {('P', a, i + k) for k in range(m)} | {('N', b, last - j - k if turned else j + k) for k in range(m)}
        if its & used:
            continue
        used |= its
        n = (*ns[b][:2], ns[b][2][::-1], ns[b][3][::-1]) if turned else ns[b]
        out.append((ps[a][0], ps[a][1], ps[a], i, n, j, m, side))
    return out


def _sharp(points):
    """how many corners of more than 45 degrees that line has"""
    ways = [_way(*q) for q in zip(points, points[1:])]
    return sum(d[0] * e[0] + d[1] * e[1] < 0.7 for d, e in zip(ways, ways[1:]))


def legs_beside(line, side):
    """P's and N's corners, half SIDE to the right and to the left of LINE (N on the left where SIDE is positive); None where a piece of
    one would go back, or the line turns by more than 90 degrees"""
    ways, legs = [_way(*q) for q in zip(line, line[1:])], ([], [])
    for k, (x, y) in enumerate(line):
        (dx, dy), (ex, ey) = ways[max(k - 1, 0)], ways[min(k, len(ways) - 1)]
        turn = 1 + dx * ex + dy * ey
        if turn < 1 - 1e-6:
            return None
        ox, oy = -(dy + ey) / turn, (dx + ex) / turn
        for leg, h in zip(legs, (-side / 2, side / 2)):
            leg.append((x + h * ox, y + h * oy))
    if any((q[0] - p[0]) * d[0] + (q[1] - p[1]) * d[1] <= 0 for leg in legs for p, q, d in zip(leg, leg[1:], ways)):
        return None
    return legs


class _BesidePartner:
    """What the router asks of a track (pcb_modification.track_clears_fn), for one member of a pair: of the board without the
    partner, which goes the same way at the pair's own distance; and of what the partner has elsewhere, that the track comes no
    nearer to it than the rule lets the two, or than it was."""

    def __init__(self, pcb, config):
        from copy import copy
        from pcb_modification import track_clears_fn
        self.pcb, self.config, self.board = pcb, config, copy(pcb)
        self.clears, _base = track_clears_fn(self.board, config, config.clearance, config.net_clearances, config.board_edge_clearance)

    def of(self, net_id, partner, layer, width, was, partner_was):
        """the question may_lie(a, b) for a piece of a track of NET_ID, in place of its tracks WAS beside the partner's PARTNER_WAS"""
        from check_drc import check_pad_segment_overlap, check_via_segment_overlap, segment_to_segment_distance
        from geometry_utils import via_on_layer
        from kicad_parser import Segment
        pcb, board, config = self.pcb, self.board, self.config
        for name in [n for n in vars(board) if n.startswith('_foreign_')]:
            delattr(board, name)
        board.segments = [s for s in pcb.segments if s.net_id != partner]
        board.vias = [v for v in pcb.vias if v.net_id != partner]
        board.pads_by_net = {i: its for i, its in pcb.pads_by_net.items() if i != partner}
        board._foreign_seg_arr_trust = True             # (its copper is not touched again)
        gone = {id(s) for s in partner_was}
        rule = config.pair_clearance(net_id, partner, layer, kind='track')
        tracks = [(o, min([rule] + [segment_to_segment_distance(o, s) - (o.width + s.width) / 2 for s in was]))
                  for o in pcb.segments if o.net_id == partner and o.layer == layer and id(o) not in gone]
        vias = [v for v in pcb.vias if v.net_id == partner and via_on_layer(v, layer)
                and not any(check_via_segment_overlap(v, s, rule, 0.0)[0] for s in was)]
        pads = [(q, config.pad_pair_clearance(q, net_id, layer, other_type='track')) for q in pcb.pads_by_net.get(partner, ())
                if layer in q.layers or '*.Cu' in q.layers]
        pads = [(q, r) for q, r in pads if not any(check_pad_segment_overlap(q, s, r, config.layers, 0.0)[0] for s in was)]
        asked = {}

        def may_lie(a, b):
            if (a, b) not in asked:
                new = Segment(*a, *b, width, layer, net_id)
                asked[a, b] = (self.clears(*a, *b, layer, net_id, width)
                               and all(segment_to_segment_distance(o, new) - (o.width + width) / 2 >= r - 1e-4 for o, r in tracks)
                               and not any(check_via_segment_overlap(v, new, rule - 1e-4, 0.0)[0] for v in vias)
                               and not any(check_pad_segment_overlap(q, new, r - 1e-4, config.layers, 0.0)[0] for q, r in pads))
            return asked[a, b]
        return may_lie


def pulled(stretch, asks):
    """(P's corners, N's corners) of a stretch when the line half way between its two members is pulled straight, or None. ASKS: the
    question may_lie(a, b) for a piece of P's track, and of N's. Both keep the ends they have and the direction they have there. No
    corner of more than 45 degrees comes in: the two are farther apart round it."""
    from pcb_modification import _SMOOTH_DEGENERATE_LEG, octolinear_ways
    _layer, _width, p, i, n, j, m, side = stretch
    pp, pn = p[2][i:i + m + 1], n[2][j:j + m + 1]
    middle = lambda a, b: ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)                                            # noqa: E731

    def end(a, b, d):
        """the line's end square to where the later of the two starts, in the direction D from there"""
        t = max(a[0] * d[0] + a[1] * d[1], b[0] * d[0] + b[1] * d[1])
        return middle(*((x + d[0] * (t - x * d[0] - y * d[1]), y + d[1] * (t - x * d[0] - y * d[1])) for x, y in (a, b)))
    first, last = _way(pp[0], pp[1]), _way(pp[-2], pp[-1])
    line = [end(pp[0], pn[0], first), *map(middle, pp[1:-1], pn[1:-1]), end(pp[-1], pn[-1], (-last[0], -last[1]))]
    same = lambda d, e: d[0] * e[0] + d[1] * e[1] > 1 - 1e-9                                                # noqa: E731

    def may_lie(corners, before):
        """the two legs of the line with those CORNERS, in place of the one with the corners BEFORE, if they may lie"""
        legs = legs_beside(corners, side) if _sharp(corners) <= _sharp(before) else None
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
    narrow as the rules let them, meander by meander: a pour is asked as KiCad fills it, not as leniently as a way pulled straight is"""

    def __init__(self, pcb, config, free, narrow=False):
        from pcb_modification import track_clears_fn
        from plane_fill_model import _PINCH_BAND
        from pour_guard import PourSplitCheck
        self.pcb, self.config, self.free = pcb, config, free
        self.clears, base = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance)
        self.pours = PourSplitCheck(pcb, base, follow=narrow)
        # (a round knock-out is read as a polygon inside it, KiCad's is one outside: where it says a neck of 0.099 mm is none, 0.095 passed here)
        self.spares = (0.0, NECK / _PINCH_BAND) if narrow else (0.0,)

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
        both = lambda tracks: [[s for s in tracks if s.net_id == i] for i in ids]                           # noqa: E731
        mm = lambda tracks: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in tracks)       # noqa: E731
        uneven = lambda tracks: abs(mm(both(tracks)[0]) - mm(both(tracks)[1]))                              # noqa: E731
        if level and uneven(after) > uneven(before) + SAME:
            return False

        def apart(tracks, gap):
            p, n = both(tracks)
            return diff_pair_coupling(None, *ids, None, COUPLED_GAP_FACTOR * gap, p_tracks=p, n_tracks=n, obstruction=False)['uncoupled_mm']
        if any(apart(after, gap) > apart(before, gap) + SAME for gap in gaps):
            return False

        def parts(tracks, net):
            tracks, vias = [s for s in tracks if s.net_id == net], [v for v in pcb.vias if v.net_id == net]
            return check_net_connectivity(net, tracks, vias, pcb.pads_by_net.get(net, []), [], pcb_data=pcb).get('num_components') or 1
        if any(parts(after, net) > parts(before, net) for net, *_q in its):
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


def pull_pairs(pcb, config, pairs, free):
    """The PAIRS {(P's net id, N's): the gap their class gives them} pulled straight on the board PCB, of the tracks in FREE {id: the track}, which is kept in step: (how
    many stretches of both members moved, how many ways of one alone). Where the two go together, both or neither (`pulled`); the rest of either by itself, as a single track
    is, where the two come out no more different in length, and no less of their way at the least gap a pair may be drawn at, be their class's a wider one. Neither where
    something is the worse for it (_Exchange)."""
    from kicad_parser import Segment
    asks, board = [_BesidePartner(pcb, config) for _ in range(2)], _Exchange(pcb, config, free)
    together = alone = 0
    for ids in ticking(pairs):
        runs, beside = [own_runs(pcb, i, free) for i in ids], set()
        for stretch in stretches(*runs):
            layer, width, p, i, n, j, m, side = stretch
            was = [[s for its in run[3][k:k + m] for s in its] for run, k in ((p, i), (n, j))]
            beside.update(id(s) for its in was for s in its)
            got = pulled(stretch, [q.of(a, b, layer, width, x, y) for q, a, b, x, y in zip(asks, ids, ids[::-1], was, was[::-1])])
            if not got:
                continue
            # (a straight piece that stays keeps its tracks)
            old = [{(run[2][q], run[2][q + 1]): run[3][q] for q in range(k, k + m)} for run, k in ((p, i), (n, j))]
            new = [[Segment(*a, *b, width, layer, i_) for a, b in zip(leg, leg[1:]) if (a, b) not in its] for i_, leg, its in zip(ids, got, old)]
            stay = {id(s) for leg, its in zip(got, old) for q in zip(leg, leg[1:]) for s in its.get(q, ())}
            together += board.lay(ids, {abs(side) - width, pairs[ids]}, [(i_, layer, width, [s for s in w if id(s) not in stay], x) for i_, w, x in zip(ids, was, new)])
        for i_, its in zip(ids, runs):
            for run in its:
                alone += sum(board.lay(ids, {pairs[ids], config.clearance}, [(i_, *run[:2], was, new)], level=True) for was, new in _alone(run, beside, i_, board.clears))
    return together, alone


def _alone(run, beside, net_id, clears):
    """[(tracks that go, tracks that come)]: the ways, shorter or as long with fewer corners, of the parts of the RUN of one member that go beside the other nowhere (their
    tracks in none of BESIDE); no corner of more than 45 degrees comes in"""
    from kicad_parser import Segment
    from pcb_modification import _SMOOTH_DEGENERATE_LEG, octolinear_ways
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
                return _sharp([*before, *way, *after]) <= _sharp([*before, *poly[a:b + 1], *after]) and all(
                    clears(*p, *q, layer, net_id, width) for p, q in zip(way, way[1:]))
            for a, (b, way, _mm) in sorted(octolinear_ways(line, lies, to_the_nm=True).items()):
                new = [Segment(*p, *q, width, layer, net_id) for p, q in zip(way, way[1:]) if math.dist(p, q) > _SMOOTH_DEGENERATE_LEG]
                out.append(([s for its in tracks[k + a:k + b] for s in its], new))
        k = m + 1
    return out


def runs_own(pcb, given=None):
    """[the tracks of PCB that a last step may draw anew]: those the board GIVEN to the run has not; without it those that nobody has
    locked. No arc, and none that a group holds"""
    from collections import Counter
    from improvement_gate import copper_item_key
    name = lambda b, s: b.nets[s.net_id].name if s.net_id in b.nets else ''                                 # noqa: E731
    drawn = Counter((name(given, s), copper_item_key(s)) for s in given.segments) if given else Counter()
    out = []
    for s in pcb.segments:
        key = name(pcb, s), copper_item_key(s)
        if drawn[key] > 0:
            drawn[key] -= 1
        elif s.net_id and not s.graphic and not getattr(s, 'arc', 0) and not s.held_by and (given or not s.locked):
            out.append(s)
    return out


@a_run
def pull(pcb, board, given=None, progress_callback=None, clearance=None):
    """(the tracks of PCB, read from the file BOARD, that go; those that come for them; what was done), the tracks that the
    board GIVEN has as well left as they are, the others drawn at CLEARANCE (rules_of)"""
    from collections import Counter
    from list_nets import class_diff_pair_geometry, read_design_rules, resolve_net_class
    from net_queries import find_differential_pairs
    from pcb_modification import collapse_strict_redundant, smooth_octolinear_chains, split_kicad_dangling_hosts
    config, alone = rules_of(pcb, board, clearance), left_alone(pcb, board)
    rules = read_design_rules(board) or {}
    classes = rules.get('classes') or {}
    gap = lambda name: class_diff_pair_geometry(classes.get(resolve_net_class(name, rules)), classes.get('Default'))[1] or config.clearance  # noqa: E731
    pairs = {(q.p_net_id, q.n_net_id): gap(q.p_net_name) for q in sorted(find_differential_pairs(pcb, ['*']).values(), key=lambda q: q.p_net_id)
             if alone.get(q.p_net_id) == alone.get(q.n_net_id) == 'a pair'}
    paired = {i for ids in pairs for i in ids}
    free, beside = [], {}
    for s in runs_own(pcb, given):
        if s.net_id in paired:
            beside[id(s)] = s
        elif s.net_id not in alone:
            free.append(s)
    was, nets = list(pcb.segments), {s.net_id for s in free}
    before, laid, ours = corners(was), [{'new_segments': free}], {*map(id, free), *beside}
    spans, moved, legs, rounds = 0, 0, 0, 0
    say = progress_callback or (lambda *_a: None)
    while rounds < ROUNDS:
        say(0, 0, f'Tracks pulled straight, round {rounds + 1}...')
        _n, _nets, _gone, _new, said = smooth_octolinear_chains(
            laid, pcb, nets, clearance=config.clearance, keep_input_copper=True, net_clearances=config.net_clearances,
            board_edge_clearance=config.board_edge_clearance, config=config, to_the_nm=True)
        rounds += 1
        spans += said['spans']
        say(0, 0, f'Pairs pulled straight, round {rounds}...')
        together, single = pull_pairs(pcb, config, pairs, beside)
        moved, legs = moved + together, legs + single
        if not (said['spans'] or together or single):
            break
    old = {id(s) for s in was}
    # (a way pulled straight into a pad has its last corner in it, and goes on there to the point it ended at: a piece that
    # joins nothing. And one that ends on another track's middle may read as loose to KiCad, which counts tracks' ends: that
    # track is cut there. The route step does both to its own copper, and check_weird names both on the board that ships)
    say(0, 0, 'Tracks pulled straight: what they no longer need...')
    pulled_ = {s.net_id for s in pcb.segments if id(s) not in old}
    if pulled_:
        its = lambda s: id(s) not in old or id(s) in ours                                                   # noqa: E731
        collapse_strict_redundant([{'new_segments': [s for s in pcb.segments if s.net_id in pulled_ and its(s)]}], pcb, pulled_, keep_input_copper=True)
        split_kicad_dangling_hosts(pcb, pulled_, {id(s) for s in pcb.segments if not its(s)})
    now = {id(s) for s in pcb.segments}
    gone, new = [s for s in was if id(s) not in now], [s for s in pcb.segments if id(s) not in old]
    fast = {(s.net_id, s.layer) for s in gone if s.locked}
    for s in new:
        s.locked = (s.net_id, s.layer) in fast
    mm = lambda ss: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in ss)                   # noqa: E731
    return gone, new, {'nets': len({s.net_id for s in new} - paired), 'of': len(nets), 'corners': [before, corners(pcb.segments)],
                       'pairs': sum(any(s.net_id in ids for s in new) for ids in pairs), 'pairs_of': len(pairs), 'stretches': moved, 'legs': legs,
                       'saved_mm': round(mm(gone) - mm(new), 2) + 0.0, 'rounds': rounds, 'spans': spans,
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
          + f"corners {a} -> {b}, {said['saved_mm']:g} mm less track, in "
          f"{said['rounds']} round(s)" + ('; left alone: ' + ', '.join(f'{n} net(s) with {w}' for w, n in said['left'].items())
                                          if said['left'] else ''))
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
