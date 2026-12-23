"""rail_widths.py -- THE LAST WIDTH PASS: every track of a net asked for a width of its own, as wide as it fits where it
lies.

A power net is asked for a width (`--power-nets-widths`), and the search that routes it keeps that width, necking only
where it does not fit. Not every step that lays its copper asks: a plan finds its ways for the run's track and draws them
at it, a tap or an escape of an earlier step was drawn before the width was known, and a search refuses by its grid what
fits by a few hundredths. Measured on eleven finished boards: 5158 mm of supply track under the width asked for, and room
for the whole of it beside 3337 mm; 115 mm had none.

`widen_rails` runs once, on the finished copper, and moves nothing: a track is drawn wider where the wider track keeps the
clearance KiCad holds it to AND everything the router holds the net to while it routes: the one question every pass that
redraws copper asks (pcb_modification.track_clears_fn: rules of every scope, holes, the edge, every kind of keep-out, the
net-bound ones too, guarded pours), the room round a terminal (single_ended_routing._terminal_room, the net's own sense
copper with it), the copper-to-hole floor (area_clearance._hole_room), and no more track in another net's keep-away band
than before. It has no reader of its own. ONE NET AT A TIME, each on the board as it then
stands, so of two rails side by side the second takes what room the first has left, and no pair is widened into the other.

ANOTHER NET'S POUR IS NOT PARTED for it: a wide track takes more of the fill it lies in, and by a ball's via that can be
the last channel of the pour to it. Each widening is asked of pour_guard.PourSplitCheck, as each straightened chain of the
smoothing is, and drawn a step narrower until no pad comes off its pour. (Measured without it: one ground ball off its
plane, a net open that was whole.)

WHAT STAYS AS IT IS: locked and held copper; what the caller skips (a branch to pads that carry no current); a track in a
rule region with a track_width rule of its own (area_clearance's pass drew it by that rule); and within `neckdown_length`
of a pad no track is wider than that pad's short side (#1318), as the search enters one.

A NECK IS ONE TIGHT SPOT, so a track is widened piece by piece, and three rules keep it from becoming a saw:
  - no track is cut finer than the width asked for: what is shorter lies under the round ends of its neighbours;
  - a piece takes one of `RUNGS` widths, evenly spaced from the run's track to the width asked for;
  - a wide piece no longer than twice the search's taper (`neckdown_taper_length`) with a narrower one beside it is drawn
    as narrow as that: the search's own rule for a wide island (_apply_neckdown_widths), kept here along the whole run of
    tracks and not track by track. A run that is wide from its pad to its via is no island, however short."""
import collections
import copy
import heapq
import math

RUNGS = 8           # widths from the run's track (not counted) to the one asked for: 0.025 mm apart from 0.1 to 0.3


def _node(x, y):
    return (round(x, 4), round(y, 4))


def _length(s):
    return math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)


def _pad_nodes(board, net_id, segs):
    """{(layer, node): the short side of the net's pad a track ends in there} (single_ended_routing._end_pad_caps)"""
    from types import SimpleNamespace
    from single_ended_routing import _end_pad_caps
    pads = (getattr(board, 'pads_by_net', None) or {}).get(net_id) or ()
    grid = collections.defaultdict(list)
    for p in pads:
        r = math.hypot(p.size_x, p.size_y) / 2.0 + 0.01
        for i in range(int((p.global_x - r) // 1), int((p.global_x + r) // 1) + 1):
            for j in range(int((p.global_y - r) // 1), int((p.global_y + r) // 1) + 1):
                grid[(i, j)].append(p)
    out = {}
    for s in segs:
        near = {id(p): p for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))
                for p in grid.get((int(x // 1), int(y // 1)), ())}
        if near:
            caps = _end_pad_caps([s], SimpleNamespace(pads_by_net={net_id: list(near.values())}), net_id)
            for (x, y), c in zip(((s.start_x, s.start_y), (s.end_x, s.end_y)), caps):
                if c is not None:
                    out[(s.layer, _node(x, y))] = c
    return out


def _pad_reach(segs, pad_at, reach):
    """{(layer, node): [(mm along the net's tracks from a pad, that pad's short side)]}, within `reach`"""
    ways = collections.defaultdict(list)
    for s in segs:
        a, b, ln = _node(s.start_x, s.start_y), _node(s.end_x, s.end_y), _length(s)
        ways[(s.layer, a)].append(((s.layer, b), ln))
        ways[(s.layer, b)].append(((s.layer, a), ln))
    out = collections.defaultdict(list)
    for at, cap in pad_at.items():
        seen, heap = {}, [(0.0, at)]
        while heap:
            d, n = heapq.heappop(heap)
            if n in seen:
                continue
            seen[n] = d
            out[n].append((d, cap))
            for m, ln in ways[n]:
                if m not in seen and d + ln < reach:
                    heapq.heappush(heap, (d + ln, m))
    return out


def _widths(want, base):
    """the widths a piece may be drawn at, the widest first"""
    if base >= want - 1e-9:
        return [want]
    return [round(base + (want - base) * k / RUNGS, 6) for k in range(RUNGS, 0, -1)]


def _no_islands(pieces, stops, floor):
    """draw a wide run no longer than `floor` with a narrower run beside it as narrow as that (the text above).
    `pieces`: [[piece, its width before]] of one net on one layer, `stops`: the nodes a run ends at (a pad, a via)"""
    at = collections.defaultdict(list)
    for k, (p, _w0) in enumerate(pieces):
        for n in {_node(p.start_x, p.start_y), _node(p.end_x, p.end_y)}:
            at[n].append(k)
    inner = {n for n, ks in at.items() if len(ks) == 2 and n not in stops}
    todo = list(range(len(pieces)))
    while todo:
        k0 = todo.pop()
        w = pieces[k0][0].width
        run, beside, stack = {k0}, set(), [k0]
        while stack:
            p = pieces[stack.pop()][0]
            for n in (_node(p.start_x, p.start_y), _node(p.end_x, p.end_y)):
                for m in at[n] if n in inner else ():
                    if m in run:
                        continue
                    if abs(pieces[m][0].width - w) < 1e-9:
                        run.add(m)
                        stack.append(m)
                    else:
                        beside.add(m)
        if (not beside or any(pieces[m][0].width > w for m in beside)
                or sum(_length(pieces[m][0]) for m in run) > floor):
            continue
        to = max(pieces[m][0].width for m in beside)
        lowered = [m for m in run if pieces[m][0].width > max(to, pieces[m][1]) + 1e-9]
        for m in lowered:
            pieces[m][0].width = max(to, pieces[m][1])
        todo += lowered


def widen_rails(board, config, net_ids, skip=None, stats=None):
    """THE TRACKS OF `net_ids` ON `board`, EACH AS WIDE AS IT FITS up to config.get_net_track_width (the module's text):
    [(track, its pieces)], the tracks that change. `board.segments` is left holding the pieces (pass a view), in the net
    ids `config` reads. `skip(track)`: leave it as it is. `stats` (a dict): 'pour_held', the tracks drawn narrower than
    fits, or as they were, for another net's pour. The nets go by name and their tracks by place, so that a board read
    from KiCad and the same board read from its file are drawn alike"""
    import numpy as np
    from area_clearance import WIDEN_SPARE, _hole_room, foreign_holes, room_width_of, split_segment
    from keep_away import band_meter
    from kicad_parser import is_immutable_copper
    from obstacle_map import resolve_hole_clearance
    from pcb_modification import track_clears_fn
    from pour_guard import PourSplitCheck
    from single_ended_routing import _keepout_gate, _terminal_room, fixed_copper
    hole = float(resolve_hole_clearance(board, config) or 0.0)
    area = getattr(config, 'area_clearance', None)
    keepout = _keepout_gate(board)
    reach = float(getattr(config, 'neckdown_length', 0.0) or 0.0)
    floor = 2.0 * float(getattr(config, 'neckdown_taper_length', 0.0) or 0.0)
    clears, _base = track_clears_fn(board, config, config.clearance, getattr(config, 'net_clearances', None),
                                    float(getattr(config, 'board_edge_clearance', 0.0) or 0.0))
    pours = PourSplitCheck(board, lambda n, L: config.layer_clearance(L, config.obstacle_clearance(n)))
    pairs, held = [], 0
    for nid in sorted(net_ids, key=lambda n: board.nets[n].name):
        own = sorted((s for s in board.segments if s.net_id == nid and not getattr(s, 'graphic', False)),
                     key=lambda s: (s.layer, *sorted((_node(s.start_x, s.start_y), _node(s.end_x, s.end_y))), s.width))
        thin = [s for s in own if s.width < config.get_net_track_width(nid, s.layer) - 1e-6 and _length(s) > 1e-6
                and not is_immutable_copper(s) and not (skip is not None and skip(s))]
        if not thin:
            continue
        pad_at = _pad_nodes(board, nid, own)
        caps = _pad_reach(own, pad_at, reach)
        band = band_meter(board, config, nid)
        holes = np.asarray(foreign_holes(board, nid), dtype=float).reshape(-1, 3) if hole > 0.0 else None

        def at_width(piece, w):
            q = copy.copy(piece)
            q.width = w
            return q

        def widest(piece, cap):
            """the width `piece` may be drawn at, its own where no wider one fits"""
            want = config.get_net_track_width(nid, piece.layer)
            top = min(want, cap)
            if top <= piece.width + 1e-9 or (area is not None
                                             and room_width_of(area, at_width(piece, want)) is not None):
                return piece.width
            q = at_width(piece, top)
            need, d, edge, _sense = _terminal_room(q, (), board, nid, config)
            room = 2.0 * (min(d - need, edge, _hole_room(board, nid, q, hole, holes) + top / 2.0) - WIDEN_SPARE)
            line = (piece.start_x, piece.start_y, piece.end_x, piece.end_y)
            for w in sorted({top, *_widths(want, config.track_width)}, reverse=True):
                if (piece.width + 1e-9 < w <= min(top, room) + 1e-9 and clears(*line, piece.layer, nid, w)
                        and (keepout is None or not keepout(segments=[at_width(piece, w)], vias=[]))
                        and (band is None or band(piece.layer, *line, w) <= band(piece.layer, *line, piece.width) + 1e-6)):
                    return w
            return piece.width

        drawn = {}                      # id(track) -> [[piece, its width before]]
        with fixed_copper(board):
            for s in thin:
                ln, want = _length(s), config.get_net_track_width(nid, s.layer)
                ends = [caps.get((s.layer, _node(*e)), ()) for e in ((s.start_x, s.start_y), (s.end_x, s.end_y))]

                def cap_of(t0, t1):
                    return min([c for got, off in zip(ends, (t0 * ln, (1.0 - t1) * ln)) for d, c in got
                                if d + off < reach], default=math.inf)
                w = widest(s, cap_of(0.0, 1.0))
                if w >= want - 1e-9:
                    drawn[id(s)] = [[at_width(s, w), s.width]]
                    continue
                n = max(1, int(ln / want))
                ts = [j / n for j in range(1, n)]
                got = []
                for p, t0, t1 in zip(split_segment(s, ts), [0.0, *ts], [*ts, 1.0]):
                    got.append([at_width(p, widest(p, cap_of(t0, t1))), s.width])
                if any(p.width > w0 + 1e-9 for p, w0 in got):
                    drawn[id(s)] = got
        if not drawn:
            continue
        stops = {(L, n) for L, n in pad_at}
        vias = {_node(v.x, v.y) for v in board.vias if v.net_id == nid}
        for L in {s.layer for s in own}:
            _no_islands([q for s in own if s.layer == L for q in drawn.get(id(s), [[s, s.width]])],
                        {n for l_, n in stops if l_ == L} | vias, floor)
        swap = {}
        for s in thin:
            got = [p for p, _w0 in drawn.get(id(s), ())]
            if not any(p.width > s.width + 1e-9 for p in got):
                continue
            for top in _widths(config.get_net_track_width(nid, s.layer), config.track_width):
                ws = [max(s.width, min(p.width, top)) for p in got]
                if max(ws) <= s.width + 1e-9:
                    held += 1
                    break
                # (one piece for each run of one width: the track is cut where its width changes and nowhere else)
                at = [j for j in range(1, len(ws)) if abs(ws[j] - ws[j - 1]) > 1e-9]
                new = [at_width(p, ws[j]) for p, j in zip(split_segment(s, [j / len(ws) for j in at]), [0, *at])]
                if pours.zones and pours.cut(nid, s.layer, max(ws), [s], new):
                    continue
                pours.commit(nid, [s], new)
                held += max(ws) < max(p.width for p in got) - 1e-9
                swap[id(s)] = new
                pairs.append((s, new))
                break
            else:
                held += 1
        if swap:
            board.segments = [p for s in board.segments for p in swap.get(id(s), (s,))]
            board._foreign_seg_arr_cache = None
    if stats is not None:
        stats['pour_held'] = held
    return pairs
