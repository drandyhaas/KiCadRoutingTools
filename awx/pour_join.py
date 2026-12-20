"""pour_join.py -- THE BALL-LAYER POUR JOIN: a poured net's ball of a ball array that the bare array gives no via place
on its own pour -- no copper at all (lattice_ends.prepare's R.un0), or only a via off its pour -- that no strap along a
row or a column and no diagonal hang reaches, and whose net no track may leave it by -- the width the board's rules
bind the net to (lattice_ends.strap_width) more than the room two neighbouring balls leave, the pitch less the pad and
two clearances, where that room holds the step's own track (a gap narrower than that holds no copper the step lays) --
is joined by POUR COPPER on the pads' layer: a zone of its net from the ball, through the gaps
between the balls, to the nearest ball of its net the array serves on its pour (or hangs, or joined so before). A
track-width rule binds tracks, not zones: a designer's own escape pour does this at a minimum width the neck allows.

  pour_joins(cap_dir, board, out, log) -> the board the lattice is laid on

How a join is made and kept (group_ends.main runs it, once a rung, on the group's board as prepared):
  - the group's arrays prepared as the lattice prepares them (lattice_group._solve's arrays_only);
  - THE NECK: the room two neighbouring balls leave, the zone's width all along its path and its minimum width -- so
    no part of it is narrower than the filler keeps;
  - THE PATH: the shortest over the points of the pads' layer a track may stand on there, steps the lattice does not
    cut, from the ball to the nearest ball it may join; every segment of it at the neck's width clear of every other
    net's pad, track and via and of the joins laid before (lattice_ends._strap_clear), a segment that is not taken out
    of the search and the path found again;
  - THE ZONE: its outline the path grown by half the neck, tight, written as a zone of the net on the pads' layer, its
    pads joined solid, at the clearance the board is routed at, filled before any other zone of that layer; known again
    by its own uuid (lattice_ends.is_join_zone), so every prepare of the lattice reads it as the board's copper and
    closes round it, and its ball leaves the matching and the plan (lattice_ends.pour_joined);
  - THE CHECKS, on the board with the zone: the ball is joined; every item seated before is seated (or hung, or
    joined); the plan cuts off no ball it did not; no ball served on its pour is off it; no ball of another net loses
    its way out of the array on the bare array (the lattice's own escape test, lattice_group._solve's walled_only);
    and KiCad's own fill of the board joins the ball and the ball it reaches in one piece. Else the zone is taken off
    again and the ball keeps the handling it had.
The balls are tried in order, and again while a pass joins one (a ball joined is one a later ball may reach). Each
join -- its ball, the ball it reaches, its neck and its length -- is said on the step's console and written to
OUT/pour_joins.json."""
import contextlib
import heapq
import io
import json
import math
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _arrays(cap_dir, board, work):
    """(the board parsed, {ref: its array prepared}, the rules, the poured nets) as the lattice prepares them"""
    import lattice_group as LG
    with contextlib.redirect_stdout(io.StringIO()):
        return LG._solve(cap_dir, board, work, 4, {}, starts=[0], arrays_only=True)


def _walled(cap_dir, board, work):
    """{ref: the other nets' balls the lattice's own escape test finds no way out of the array for, on `board` bare}"""
    import lattice_group as LG
    with contextlib.redirect_stdout(io.StringIO()):
        return LG._solve(cap_dir, board, work, 4, {}, starts=[0], walled_only=True)


def neck(R, pad, rules):
    """the room two neighbouring balls of array R leave a copper of another net between them: the pitch less the pad
    and the clearance either side, the narrower way"""
    return min(2 * R.hx - pad.size_x, 2 * R.hy - pad.size_y) - 2 * rules['clearance']


def _starving(R, plane_nets):
    """the poured nets' balls the bare array gives no via place on their own pour and no strap, hang or drop reaches
    (a drop planned or laid, lattice_ends.drop): [(ball, net)] -- with no copper at all (R.un0), or served by a via
    off their pour"""
    net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
    out = []
    for b, net in sorted(net_of.items()):
        if net not in plane_nets or b in R.hung or b in R.pour_joined or b in (getattr(R, 'dropped', None) or ()):
            continue
        if b in R.un0 or (b in R.sup and b not in R.plane_need):
            out.append((b, net))
    return out


def _goals(R, net):
    """the balls of `net` a join may reach on array R as prepared: lattice_ends.joinable's, the reading the lattice
    joins a ball by"""
    import lattice_ends as FL
    net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
    return {b for b in FL.joinable(R, R.pour_joined) if net_of.get(b) == net and b not in R.un0}


def _path(R, pcb, rules, b, net, goals, w, laid):
    """THE PATH of a join from ball b to the nearest ball of `goals`: the shortest over the points of the pads' layer a
    track may stand on, by the lattice's steps it does not cut, each segment at width `w` clear of every other net's
    copper and of `laid` (lattice_ends._strap_clear) -- a segment that is not taken out and the path found again.
    ([lattice points], its goal ball) or None"""
    import lattice_ends as FL
    pl, m = R.pad_layer, R.m
    free, cut = R.free[pl], R.cut[pl]
    own = {q for q, o in R.own.items() if o == b or o in goals}
    steps = ((1, 0), (-1, 0), (0, 1), (0, -1), (m, m), (m, -m), (-m, m), (-m, -m))
    barred = set()
    for _ in range(4 * (R.ni + R.nj)):
        dist, prev, heap, got = {b: 0.0}, {}, [(0.0, b)], None
        while heap:
            d, p = heapq.heappop(heap)
            if d > dist.get(p, math.inf):
                continue
            if p in goals:
                got = p
                break
            for di, dj in steps:
                q = (p[0] + di, p[1] + dj)
                if not (0 <= q[0] < R.ni and 0 <= q[1] < R.nj) or (p, q) in cut or (p, q) in barred:
                    continue
                if not (q in free or q in own or q in goals):
                    continue
                a_, c_ = R.xy(p), R.xy(q)
                nd = d + math.hypot(c_[0] - a_[0], c_[1] - a_[1])
                if nd < dist.get(q, math.inf) - 1e-12:
                    dist[q], prev[q] = nd, p
                    heapq.heappush(heap, (nd, q))
        if got is None:
            return None
        pts = [got]
        while pts[-1] != b:
            pts.append(prev[pts[-1]])
        pts.reverse()
        bad = [(p, q) for p, q in zip(pts, pts[1:]) if not FL._strap_clear(R, pcb, net, p, q, w, rules, laid)]
        if not bad:
            return pts, got
        for p, q in bad:
            barred.add((p, q))
            barred.add((q, p))
    return None


def _outline(R, pts, w):
    """the zone's outline: the path grown by half the neck, tight -- [(x, y)] rounded as the zone is written"""
    from shapely.geometry import LineString
    P = LineString([R.xy(p) for p in pts]).buffer(w / 2, quad_segs=4)
    ring = [(round(x, 4), round(y, 4)) for x, y in P.exterior.coords[:-1]]
    return [q for k, q in enumerate(ring) if q != ring[k - 1]]


def _zone_text(pcb, net, layer, outline, rules, w):
    """the zone's s-expression: of net `net` on `layer`, its pads joined solid, at the clearance the board is routed
    at, its minimum width the neck, filled before every other zone of the layer, and its own uuid (is_join_zone)"""
    import re
    import lattice_ends as FL
    from kicad_parser import pcb_uses_name_nets
    from kicad_writer import generate_zone_sexpr
    name = pcb.nets[net].name
    pri = max([(z.priority or 0) for z in (pcb.zones or ()) if z.layer == layer] + [-1]) + 1
    txt = generate_zone_sexpr(net, name, layer, outline, clearance=rules['clearance'], min_thickness=round(w, 6),
                              direct_connect=True, use_net_name=pcb_uses_name_nets(pcb), priority=pri)
    return re.sub(r'\(uuid "[^"]*"\)', f'(uuid "{FL.join_zone_uuid(name, outline)}")', txt, count=1)


def _with_zones(board, out, texts):
    """`board` written to `out` (its siblings beside it) with the zones `texts` added"""
    import fanout_from_plan as fp
    txt = open(board, encoding='utf-8').read()
    end = txt.rstrip().rfind(')')
    txt = txt[:end].rstrip() + '\n' + ''.join(t + '\n' for t in texts) + txt[end:]
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    fp.copy_pro(board, out)
    return out


def _fill_joins(path, keys, net_name):
    """KiCad's own fill of the board at `path` joins the pads `keys` ('REF.PAD') of net `net_name` in one piece:
    (True, '') or (False, why)"""
    import kicad_exact_fill as kf
    from kicad_parser import parse_kicad_pcb
    isl, st = kf.refill_islands_ex(path)
    if isl is None:
        return False, f'the board not poured ({st.reason})'
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    nid = next((i for i, n in pcb.nets.items() if n.name == net_name), None)
    il = [(L, p) for (n, L), ps in isl.items() if n == net_name for p in ps]
    with contextlib.redirect_stdout(io.StringIO()):
        cl = kf.exact_clusters(pcb, nid, il)
    for c in cl:
        if set(keys) <= {f'{p.component_ref}.{p.pad_number}' for p in c.get('pads') or ()}:
            return True, ''
    return False, 'KiCad\'s fill does not join it'


def _state(arrays, plane_nets):
    """what the checks compare: {ref: (items seated, balls hung or joined, balls the plan cuts off, balls on their
    pour)}"""
    out = {}
    for ref, R in arrays.items():
        if R.kind != 'bga':
            continue
        seated = {it for it in R.resv.items if it not in set(R.unserved0)}
        net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
        on_pour = {b for b in R.sup if net_of.get(b) in plane_nets and b not in R.un0 and b in R.plane_need}
        out[ref] = (seated, set(R.hung) | set(R.pour_joined), set(R.un0), on_pour)
    return out


def _holds(before, after, ref, ball, goal):
    """the checks on the arrays: the ball joined, the ball it reaches served, every item seated before seated (or its
    balls hung or joined), no ball newly cut off, none moved off its pour -- [why]"""
    why = []
    for r_, (seat0, hj0, cut0, pour0) in before.items():
        seat1, hj1, cut1, pour1 = after.get(r_, (set(), set(), set(), set()))
        lost = {it for it in seat0 - seat1 if not (isinstance(it[1], tuple) and it[1] in hj1)}
        if lost:
            why.append(f'{r_}: {len(lost)} item(s) lost their seat')
        if cut1 - cut0:
            why.append(f'{r_}: {len(cut1 - cut0)} ball(s) newly cut off')
        if (pour0 - pour1) - hj1:
            why.append(f'{r_}: {len((pour0 - pour1) - hj1)} ball(s) off their pour')
    if ball in after.get(ref, (set(), set(), set(), set()))[3]:
        why.append(f'{ref}: the ball is served on its pour without the join')
    elif ball not in after.get(ref, (set(), set()))[1]:
        why.append(f'{ref}: the ball is not read joined')
    if goal in after.get(ref, (set(), set(), set()))[2]:
        why.append(f'{ref}: the ball it reaches is cut off')
    return why


def _walled_new(before, after):
    """the balls `after` ({ref: keys}) finds no way out of the array for that `before` found one -- [why]"""
    why = []
    for ref, keys in sorted(after.items()):
        new = set(keys) - set(before.get(ref, ()))
        if new:
            why.append(f'{ref}: {len(new)} ball(s) of other nets lose their way out of the array ({", ".join(sorted(new)[:4])})')
    return why


def pour_joins(cap_dir, board, out, log=print):
    """the group's board with the joins laid (the module's rule), written as OUT/joined_board.kicad_pcb; `board` itself
    where none is. OUT/pour_joins.json: {'joined': [...], 'kept_back': [...]}"""
    return join_on(board, lambda path, work: _arrays(cap_dir, path, work),
                   lambda path, work: _walled(cap_dir, path, work), _fill_joins, out, log)


def join_on(board, arrays_of, walled_of, fill_of, out, log=print):
    """pour_joins on `board`: its arrays read by `arrays_of(board path, a work directory)` -> (the board parsed, {ref: its
    array prepared}, the rules, the poured nets); the other nets' balls with no way out of the array on it by
    `walled_of(board path, a work directory)` -> {ref: keys}; and a fill's verdict by `fill_of(board path, the two pads
    'REF.PAD', the net's name)` -> (bool, why)"""
    import lattice_ends as FL
    work = os.path.join(out, 'join')
    os.makedirs(work, exist_ok=True)
    pcb, arrays, rules, plane_nets = arrays_of(board, os.path.join(work, 'arrays'))
    record = {'joined': [], 'kept_back': []}
    cur, texts, laid, walled, k = board, [], [], [None], 0
    tried, last = set(), {}         # (the balls a zone was tried for; each ball left, why)
    grew = True
    while grew:
        grew = False
        for ref, R in sorted(arrays.items()):
            if R.kind != 'bga':
                continue
            pad_of = {R.ball[p.pad_number]: p for p in R.pads}
            for b, net in _starving(R, plane_nets):
                if (ref, b) in tried:
                    continue
                key = f'{ref}.{pad_of[b].pad_number}'
                w, wr = neck(R, pad_of[b], rules), FL.strap_width(pcb, net, rules)
                if wr <= w + 1e-9 or w < rules['fan_track'] - 1e-9:
                    # (a track of its net may leave it -- or none the step lays at all, the gap narrower than its own
                    # track: its lane of its own stands)
                    continue
                goals = _goals(R, net) - {b}
                got = _path(R, pcb, rules, b, net, goals, w, laid) if goals else None
                if got is None:
                    last[(ref, b)] = (key, pcb.nets[net].name, 'no path a neck wide to a ball of its net the array serves')
                    continue
                pts, goal = got
                outline = _outline(R, pts, w)
                k += 1
                text = _zone_text(pcb, net, R.pad_layer, outline, rules, w)
                trial = _with_zones(board, os.path.join(work, f'try{k}.kicad_pcb'), texts + [text])
                _p2, arr2, _r2, _n2 = arrays_of(trial, os.path.join(work, f'arrays{k}'))
                why = _holds(_state(arrays, plane_nets), _state(arr2, plane_nets), ref, b, goal)
                if not why:
                    if walled[0] is None:
                        walled[0] = walled_of(cur, os.path.join(work, 'walled'))
                    w2 = walled_of(trial, os.path.join(work, f'walled{k}'))
                    why = _walled_new(walled[0], w2)
                if not why:
                    ok_, w_fill = fill_of(trial, [key, f'{ref}.{pad_of[goal].pad_number}'], pcb.nets[net].name)
                    if not ok_:
                        why = [w_fill]
                tried.add((ref, b))
                length = sum(math.hypot(R.xy(q)[0] - R.xy(p)[0], R.xy(q)[1] - R.xy(p)[1]) for p, q in zip(pts, pts[1:]))
                if why:
                    last[(ref, b)] = (key, pcb.nets[net].name, '; '.join(why))
                    continue
                last.pop((ref, b), None)
                walled[0] = w2
                texts.append(text)
                laid += [(R.xy(p), R.xy(q), net, w) for p, q in zip(pts, pts[1:])]
                cur, arrays = trial, arr2
                record['joined'].append({'ball': key, 'reaches': f'{ref}.{pad_of[goal].pad_number}',
                                         'net': pcb.nets[net].name, 'layer': R.pad_layer, 'neck_mm': round(w, 4),
                                         'length_mm': round(length, 3), 'rule_width_mm': round(wr, 4)})
                grew = True
                break
            if grew:
                break
    record['kept_back'] = [{'ball': k_, 'net': n_, 'why': w_} for k_, n_, w_ in (last[c] for c in sorted(last))]
    for j in record['joined']:
        log(f'group ends: pour join {j["ball"]} -> {j["reaches"]} ({j["net"]}) on {j["layer"]}: its rule\'s track '
            f'{j["rule_width_mm"]:g} mm passes no gap, the pour\'s neck {j["neck_mm"]:g} mm, {j["length_mm"]:.2f} mm long')
    for kb in record['kept_back']:
        log(f'group ends: no pour join for {kb["ball"]} ({kb["net"]}): {kb["why"]} -- its handling as it had')
    json.dump(record, open(os.path.join(out, 'pour_joins.json'), 'w'), indent=1)
    if not texts:
        return board
    final = os.path.join(out, 'joined_board.kicad_pcb')
    shutil.copyfile(cur, final)
    import fanout_from_plan as fp
    fp.copy_pro(cur, final)
    return final
