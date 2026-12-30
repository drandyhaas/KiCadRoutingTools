"""pair_legs.py -- THE LEGS OF A DIFFERENTIAL PAIR AS ITS NET CLASS ASKS THEM, once all is laid.

  closed(P, N, pitch)     two legs that walk side by side on a lattice farther apart than `pitch`, drawn that far apart: each a hair nearer the other along the
                          stretch they walk together, round every corner of it, the rest of each as it was. (A lattice's step is the array's: 0.40 mm between
                          balls 0.8 apart, whatever the pair asks.) What moves moves into the room between the two, so only what stands between them minds
  widened(..)             the legs' tracks as wide as the class draws them, wherever that keeps every clearance"""
import math

import numpy as np


def _dist(q, line):
    """how far point q is from the polyline `line`"""
    a, b = np.asarray(line[:-1], float), np.asarray(line[1:], float)
    d = b - a
    t = np.clip(((q - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-18), 0.0, 1.0)
    return float(np.hypot(*(a + d * t[:, None] - q).T).min())


def _abreast(line, other, far, near):
    """the least i from which on every point of `line` stands no farther than `far` from `other`, its first no farther than `near`; None: the last alone or none"""
    i = len(line)
    while i and _dist(np.asarray(line[i - 1], float), other) <= far:
        i -= 1
    while i < len(line) and _dist(np.asarray(line[i], float), other) > near:
        i += 1
    return i if i < len(line) - 1 else None


def _moved(line, d):
    """polyline `line` moved by d to its left, its corners mitred"""
    p = [np.asarray(line[0], float)]
    for q in line[1:]:
        if np.hypot(*(np.asarray(q, float) - p[-1])) > 1e-9:
            p.append(np.asarray(q, float))
    u = [(b - a) / np.hypot(*(b - a)) for a, b in zip(p, p[1:])]
    n = [np.array((-v[1], v[0])) for v in u]
    out = [p[0] + d * n[0]]
    for i in range(1, len(p) - 1):
        m = n[i - 1] + n[i]
        s = float(m @ m)
        if s < 1e-9:
            return None                 # (it turns back on itself)
        out.append(p[i] + d * m * 2.0 / s)
    return out + [p[-1] + d * n[-1]]


def closed(P, N, pitch, later=0):
    """(P, N), each [(layer, (x, y))] from its pad to the edge it leaves by, with the stretch they walk side by side drawn `pitch` apart; None: nothing to do --
    they come out no farther apart, on two layers, or do not walk together. `later`: from so many points on, past what stands where they come together"""
    if len(P) < 2 or len(N) < 2 or P[-1][0] != N[-1][0]:
        return None
    apart = math.dist(P[-1][1], N[-1][1])
    if apart <= pitch + 1e-4:
        return None
    L, tails = P[-1][0], []
    for pts in (P, N):
        i = len(pts)
        while i and pts[i - 1][0] == L:
            i -= 1
        tails.append((i, [q for _l, q in pts[i:]]))
    if min(len(t) for _i, t in tails) < 2:
        return None
    # (at a corner the outer leg's stands off the inner by the diagonal)
    at = [_abreast(t, o, apart * math.sqrt(2) + 1e-3, apart + 1e-3) for (_i, t), (_j, o) in (tails, tails[::-1])]
    if None in at:
        return None
    at = [a + later for a in at]
    if any(a > len(t) - 2 for a, (_i, t) in zip(at, tails)):
        return None
    out = []
    for (i, t), a, pts, other in zip(tails, at, (P, N), (tails[1][1], tails[0][1])):
        u, v = np.subtract(t[-1], t[-2]), np.subtract(other[-1], t[-1])
        side = 1.0 if u[0] * v[1] - u[1] * v[0] > 0 else -1.0
        run = _moved(t[a:], side * (apart - pitch) / 2)
        if run is None:
            return None
        # (where they come together at a via, its own copper covers the step)
        keep = pts[:i + a + 1] if i + a == 0 or pts[i + a - 1][0] != L else pts[:i + a]
        out.append(keep + [(L, (float(q[0]), float(q[1]))) for q in run])
    return tuple(out)


def widened(board, out, clearance, edge, before, log=None):
    """THE LEGS OF THE PAIRS A NET CLASS GIVES A WIDTH (pairs.width_of) DRAWN THAT WIDE on `board`, written to `out`: each track of theirs that is narrower,
    wherever it keeps `clearance` from every other net's copper and `edge` from the board's -- the lanes stand a hair farther apart than they must, so a few
    micrometres fit everywhere and more only in the open -- and from every net but its mate what its class or that net's asks, where that is more (board_rules.hold_classes). What is
    locked on `before`, the board as it came, stays (the step locks its own). The layers, the places and all else are as they were. {(P, N): (mm of its tracks as wide, of all)},
    None: nothing to widen, no board written"""
    import collections
    import contextlib
    import io
    from types import SimpleNamespace

    import board_rules
    import pad_agents
    import pairs
    from check_drc import BoardEdgeGate
    from copy_board import copy_board
    from kicad_parser import is_immutable_copper, parse_kicad_pcb
    from kicad_writer import POSITION_DECIMALS, modify_segment_layers
    spot = lambda s, to=4: (s.layer, *sorted(((round(s.start_x, to), round(s.start_y, to)), (round(s.end_x, to), round(s.end_y, to)))))       # noqa: E731
    want = {(p, n): w for _b, p, n, _s, *ws in pairs.declared() for w in ws if w}
    if not want:
        return None
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        came = {spot(s) for s in parse_kicad_pcb(before).segments if is_immutable_copper(s)}
    # (`mods` {a net and a place: its change}: a track drawn twice there is one, the writer changes both)
    ids, by, mods, told = {q.name: i for i, q in pcb.nets.items() if q.name}, collections.defaultdict(list), {}, {}
    for s in pcb.segments:
        by[s.net_id].append(s)
    gate, asks = BoardEdgeGate(pcb, edge), board_rules.hold_classes(pcb, (), clr=clearance)
    wide = {ids[x]: w for pr, w in want.items() for x in pr if x in ids}
    for (p, n), w in sorted(want.items()):
        if p not in ids or n not in ids:
            continue
        done = full = 0.0
        for net, mate in ((ids[p], ids[n]), (ids[n], ids[p])):
            segs = [s for s in by[net] if not getattr(s, 'graphic', False)]
            if not segs:
                continue
            xs, ys = [v for s in segs for v in (s.start_x, s.end_x)], [v for s in segs for v in (s.start_y, s.end_y)]
            copper = pad_agents._Copper(pcb, {'fan_track': w, 'clearance': clearance}, (min(xs) - 1, min(ys) - 1, max(xs) + 1, max(ys) + 1))
            # (its mate, and any other such leg beside it, as wide as they are to be; and each by so much wider as its class asks more than this leg's own)
            own = max(clearance, asks.get(net, 0.0))
            more = lambda i, own=own, mate=mate: clearance - own if i == mate else max(0.0, asks.get(i, 0.0) - own)                                       # noqa: E731
            copper.segs = [(s, max(h, wide.get(s.net_id, 0.0) / 2) + more(s.net_id)) for s, h in copper.segs]
            copper.vias = [SimpleNamespace(net_id=v.net_id, x=v.x, y=v.y, size=v.size + 2 * more(v.net_id)) for v in copper.vias]
            for s in segs:
                a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
                d = math.dist(a, b)
                full += d
                if s.width >= w - 1e-6:
                    done += d
                elif spot(s) not in came and copper.clear(a, b, net, s.layer, own - clearance) and not gate.segment_refused(*a, *b, w):
                    done += d
                    mods[net, spot(s, POSITION_DECIMALS)] = {'start': a, 'end': b, 'net_id': net, 'net_name': pcb.nets[net].name, 'old_layer': s.layer, 'new_layer': s.layer, 'new_width': w}
        if full:
            told[(p, n)] = done, full
    if not mods:
        return None
    copy_board(board, out)
    with open(board, encoding='utf-8') as f:
        missed = []
        text, _layers = modify_segment_layers(f.read(), list(mods.values()), missed)
    if missed:
        raise RuntimeError(f'pair_legs: {len(missed)} tracks to widen are not in {board} as read')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)
    if log is not None:
        log(f'route_bus: the pairs\' legs as wide as their net class draws them: {len(mods)} tracks of {len(told)} pairs, '
            f'{100 * sum(d for d, _f in told.values()) / sum(f for _d, f in told.values()):.0f}% of their length')
    return told
