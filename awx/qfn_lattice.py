#!/usr/bin/env python3
"""The QFN lattice fan-out: a row part's pins led out on the lattice of its pads to a boundary past them.

Each lane arrives there in the order and on the layer its destination asks (lattice_qfn), and is laid as copper.

    python3 awx/qfn_lattice.py BOARD.kicad_pcb OUT.kicad_pcb --component U1 [--component J1 ..]
        [--clearance C] [--track-width W] [--via-size V] [--via-drill D] [--grid G]
        [--escalation off|board|fab] [--rounds N] [--cap-room] [--json-out OUT.json]

A --component is a row part, its pins on two faces or more (lattice_array.qfn_geometry: a QFN, a QFP, a two-row connector). The first
is the part the run is for: its lanes are headed for their PLACES in a plan of the whole ring round it
(lattice_qfn.PLAN_TARGETS) -- a lane the plan keeps on the pads' layer, or one of a layer's family, goes to its place
in that layer's order. Every other --component is that part's PARTNER: each lattice keeps to its half of the room
between the two (lattice_array.QfnArray's partners) and takes the other's exits, as last laid, for its lanes'
destinations -- place and layer (lattice_qfn.QfnLanes' ends). The lattices are laid in turn, each on the board with the
others' copper as last laid, --rounds times (2 where there are partners, else 1). No lane is carried to its
destination: the route after the lattices joins the two ends of a net.

Sizes: the flags, else the board's Default net class. The grid: 0.1 mm, or 0.05 where the first part's pin pitch is no
multiple of 0.1. --escalation board|fab (off by default): a lattice that leaves a lane with no way is laid again at
each rung fab_tiers.escalation_rungs gives under that policy, the first that leaves none kept (else the fewest); the
output's .kicad_pro then declares a net class `lattice_rung` of that rung's sizes on the part's lanes' nets, and Board
Setup minimums no higher. --cap-room: each decoupling cap's pad (a poured net's, on another part, in or near the
lattice) keeps its nearest via site and the way to it from every lane (lattice_qfn.CAP_ROOM; off by default).

A differential pair whose two pins stand side by side on a face is laid as one unit (lattice_qfn.PAIRS): its legs
together, out side by side on one layer in the order its destination asks -- the layer of its two destination pads
where they stand on one, of a part with no lattice of its own --, at the step's track and clearance; between
two parts, the first keeps round after round whether the pair's legs cross there, as the round before made the two
agree. Each part's pairs are reported (`pairs`), with why where one is not laid as a pair. That is the pair's PLAN --
every other lane is laid round it --, and the pair is LEFT TO THE ROUTE (leave_pairs_to_route): its copper is each
leg's stub alone, out of its pad on the pads' layer along its pin's way out, no via, the legs in their pins' order,
the two cut FLUSH -- at one depth, the shorter leg's straight start (each leg cut at its first bend), never inside the
pads (_flush) -- but a pair whose legs must cross, each leg cut at its own first bend; and the route after couples it
from there, its hand and its destination's layer included (its record: 'drawn' 'stubs', 'stub_mm' the depth past the
pads' middle). The one pair kept as laid is one dived with its vias side by side, its legs not crossing, its
destination not standing in front of it on the pads' layer (lattice_qfn.PAIR_FRONT_FLAT: such a pair is held flat).

The output carries every lane's copper and the supply copper (the supply pins' vias and straps, the rails' ways). A
via the lattice lays in a pad or a paste opening of its net is declared filled and capped (IPC-4761 Type VII,
fab_notes.via_protection_stamps). The board's siblings (.kicad_pro, .kicad_dru, ...) are carried over. One QFN_LATTICE
line a part; --json-out writes {"parts": {ref: {...}}, "escalation": {...}, "via_protection": {...}, "secs": s} -- a
part's exits {net: [layer, x, y, has a via, face]}, its pairs {"P/N": {...}}.

Opt-in: no chain step runs it.
"""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # a research tool (awx), catalogued, shown at no door
import argparse
import collections
import contextlib
import copy
import dataclasses
import io
import itertools
import json
import math
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import eight_ways  # noqa: E402

SIZE_KEYS = ('clearance', 'track_width', 'via_diameter', 'via_drill')


def _quiet_parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def _project(board):
    """the board's .kicad_pro, {} where it has none"""
    try:
        with open(board[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def default_sizes(pro):
    """the Default net class's clearance, track, via and drill -- routing_defaults' where the project gives none"""
    import routing_defaults as RD
    d0 = next((c for c in (pro.get('net_settings') or {}).get('classes') or [] if c.get('name') == 'Default'), {})
    return dict(clearance=float(d0.get('clearance', RD.CLEARANCE)), track_width=float(d0.get('track_width', RD.TRACK_WIDTH)),
                via_diameter=float(d0.get('via_diameter', RD.VIA_SIZE)), via_drill=float(d0.get('via_drill', RD.VIA_DRILL)))


def lattice_rules(sz, grid, board_rules, handoff=None):
    """the lattice's rules for sizes `sz` (SIZE_KEYS), the grid and the board's Board Setup rules; `handoff`: the pitch
    the route beyond the lattice lays two tracks at, where the lattice runs finer (an escalated rung). A VIA'S HOLE that
    has to stand farther off other copper than its ring and the clearance hold it (`board_rules`' 'kept_holes': a rule of
    the board's file, its Board Setup in a run that keeps it): the lattice spaces a via by one size, so by the one whose
    ring does, and lays it at `via_drawn`; the vias it finds on the board count as large (lay_part)"""
    rules = dict(clearance=sz['clearance'], track=sz['track_width'], fan_track=sz['track_width'], via_size=sz['via_diameter'],
                 via_drill=sz['via_drill'], grid=grid, hole_to_hole=float(board_rules.get('min_hole_to_hole', 0.25)),
                 edge=float(board_rules.get('min_copper_edge_clearance', 0.3)))
    if handoff is not None:
        rules['handoff_pitch'] = handoff
    rules['via_drawn'] = rules['via_size']
    if board_rules.get('kept_holes'):
        rules['kept_holes'] = board_rules['kept_holes']
        rules['via_size'] = max(rules['via_size'], round(rules['via_drill'] + 2 * (board_rules['kept_holes'] - rules['clearance']), 4))
    return rules


def grid_for(pcb, ref):
    """0.1 mm, or 0.05 where the part's pin pitch is no multiple of 0.1"""
    import lattice_array as RE
    geo = RE.qfn_geometry(pcb.footprints[ref])
    pitches = [p_ for p_ in (geo['pitch'] if geo else ()) if p_]
    return 0.05 if any(abs(p_ * 10 - round(p_ * 10)) > 1e-3 for p_ in pitches) else 0.1


def draw(Q, rules, cu):
    """lattice Q's copper: every lane's and rail way's tracks (straight runs merged) and vias, and the supply copper
    (lattice_ends.supply_copper, drawn once: it marks the vias it draws) -- {'tracks': [...], 'vias': [...]}.
    A pin's start runs on its own pad's line, and the hair between that and the lattice's (a part whose pads do not
    stand at one even pitch) is one step aside at 45 degrees within it (eight_ways.tracks)"""
    import lattice_ends as FL
    R = Q.R
    tracks, vias = [], []
    w_ = rules['fan_track']
    # (a pair's legs at the pair's own width: lattice_qfn.pair_geometry, no wider than the lattice's track)
    ways = [(Q.name[k], Q.nid[k], Q.pad[k], Q.pair_geo[Q.pair_key(k)]['drawn'] if k in Q.mate else w_) for k in Q.lanes] \
        + [(key, R.others[key][0], R.others[key][1][0], w_) for key in sorted(R.others)]
    for nm_, net, pad_, w_ in ways:
        r = R.routes.get(nm_)
        if r is None:
            continue
        if Q.rail_stops(nm_):
            continue            # (a ground's way with no via, short of its net's pads, stops at its pad: RAIL_VIA)
        pts = [(L, R.xy(p)) for L, p in r['pts']]
        st = R.pad_stub(pad_)
        if st is not None:
            if pts and pts[0] == (R.pad_layer, st[1]):
                pts.insert(0, (R.pad_layer, st[0]))
            else:
                tracks += eight_ways.tracks(st, w_, R.pad_layer, net)
        for L, run in itertools.groupby(pts, key=lambda q: q[0]):
            tracks += eight_ways.tracks(eight_ways.corners([xy for _L, xy in run]), w_, L, net)
        if r['via'] is not None:
            q = R.xy(r['via'])
            vias.append({'x': q[0], 'y': q[1], 'size': rules.get('via_drawn', rules['via_size']), 'drill': rules['via_drill'],
                         'layers': [cu[0], cu[-1]], 'net_id': net})
    # (a pin served on the pads' layer -- lattice_qfn.FRONT_FLAT: its straight start alone, out of its pad, as far as
    # the pin's start runs (QfnArray's keep_seg) and the board leaves a track room on the pads' layer)
    for k in getattr(Q, 'flat', ()):
        segs = Q.flat_stub(k)
        if segs:
            tracks += eight_ways.tracks([segs[0][0]] + [seg[1] for seg in segs], rules['fan_track'], R.pad_layer, Q.nid[k])
    st_, sv_, _left = FL.supply_copper(R, dict(rules, via_size=rules.get('via_drawn', rules['via_size'])))
    return {'tracks': tracks + st_, 'vias': vias + sv_}


def lay_part(board, ref, rules, partners=None, ends=None, plan=False, cap_room=False, log=print, cross=None, only=None, box=None,
             held_tracks=(), progress=None):
    """part `ref`'s lattice laid on `board` (a file, or the board parsed -- read, never changed): (its report, its
    copper). `cross` {(P net, N net): whether the pair's legs cross here} (lattice_qfn.QfnLanes'). `only` (pad numbers)
    and `box`: those pins' lanes alone, the board carrying the part's other copper laid by an earlier lattice inside
    `box` (its report's) -- QfnLanes' HELD; that copper's tracks `held_tracks` (Segments, not on the board).
    `progress`: progress(fraction done, stage, detail) as it lays (QfnLanes' PROGRESS), or None"""
    import lattice_qfn as LQ
    pcb = _quiet_parse(board) if isinstance(board, str) else board
    if rules.get('kept_holes'):
        # (the vias on the board, a lane's laid before among them, as large as their holes' distance makes them)
        need = lambda v: v.drill + 2 * (rules['kept_holes'] - rules['clearance'])               # noqa: E731
        pcb = copy.copy(pcb)
        pcb.vias = [dataclasses.replace(v, size=need(v)) if v.size < need(v) - 1e-9 else v for v in pcb.vias]
    cu = list(pcb.board_info.copper_layers)
    t0 = time.time()
    was = (LQ.PLAN_TARGETS, LQ.CAP_ROOM)
    LQ.PLAN_TARGETS, LQ.CAP_ROOM = (1 if plan else 0), (1 if cap_room else 0)
    try:
        Q = LQ.QfnLanes(pcb, ref, cu, rules, partners=set(partners) if partners else None,
                        ends={k: tuple(v) for k, v in ends.items()} if ends else None, log=log, cross=cross, only=only, box=box,
                        held_tracks=held_tracks, progress=progress)
        worth = Q.solve()
        g = Q.grade()
    finally:
        LQ.PLAN_TARGETS, LQ.CAP_ROOM = was
    R = Q.R
    rep = dict(lanes=len(Q.lanes), no_way=g['no_way'], vias=g['vias'], changes=g['changes'], cross=g['cross'],
               keepers=len(Q.keepers), planned=len(Q.place), start=Q.start, worth=list(worth), secs=round(time.time() - t0, 1),
               supply=dict(vias=g['supply']['vias'], served_by=g['supply']['served_by'], left=g['supply']['left']),
               rails=dict(ways=len(R.others), laid=sum(1 for k_ in R.others if k_ in R.routes),
                          stopped=sorted(R.others[k_][1][0].pad_number for k_ in R.others if Q.rail_stops(k_))),
               flat=sorted(Q.pad[k].pad_number for k in Q.flat), audit=len(g['audit']),
               exits={k: [R.routes[Q.name[k]]['exit'][0], *R.xy(R.routes[Q.name[k]]['exit'][1]), R.routes[Q.name[k]]['via'] is not None,
                          R.face_of[R.routes[Q.name[k]]['exit'][1]]] for k in Q.lanes if Q.name[k] in R.routes},
               box=[*R.xy((0, 0)), *R.xy((R.ni - 1, R.nj - 1))], pins={k: Q.pad[k].pad_number for k in Q.lanes})
    if g.get('pairs'):
        rep['pairs'] = g['pairs']
        rep['legs'] = Q.legs()
    if R.exits:
        # (the pins of other parts whose exits the lattice kept clear: lattice_array.facing_exits)
        rep['facing'] = sorted(f'{e_[2]}.{e_[3]}' for e_ in R.exits)
    if getattr(R, 'room_faces', None):
        # (the faces whose boundary stands at the room in front, not at their fan's depth: {face: [fan, boundary] mm})
        rep['room_faces'] = {f: list(v) for f, v in R.room_faces.items()}
    return rep, draw(Q, rules, cu)


def kept_as_laid(v):
    """a pair (its lay_part record `v`) whose copper is kept as the lattice laid it: laid together, both legs diving by
    vias side by side, its legs not crossing, its destination not in front of it on the pads' layer (lattice_qfn
    PAIR_FRONT_FLAT: the route reaches that with no via) -- every other pair is left to the route (leave_pairs_to_route)"""
    return bool(v.get('together') and v.get('vias') == 'side by side' and not v.get('crossed') and not v.get('legs_cross')
                and not v.get('dest_in_front'))


def leave_pairs_to_route(rep, cop):
    """A PAIR LEFT TO THE ROUTE: the lattice lays each pair's whole way -- every other lane laid round it -- but its
    copper is each leg's STUB alone: from its pad straight out along its pin's way out of the part, on the pads' layer,
    as far as its straight start reaches (lattice_qfn.QfnLanes.legs) and no further than the leg's first bend
    (_stub_of), the two then cut flush, at one depth (_flush; a pair whose legs must cross keeps each leg's own first
    bend), no via, so the two leave the part in their pins' order, side by side, their ends abreast, and the route
    after couples them from there, the hand and the layer its destination asks included. The one pair kept as laid is
    one the lattice took down with its vias side by side, its legs not crossing (kept_as_laid). `rep`, `cop`: a part's
    lay_part report and copper. Returns (copper, the pairs left to the route); each such pair's record says so ('drawn':
    'stubs', its left_to_route, and 'stub_mm' the stubs' common depth past the pads' middle)."""
    legs = rep.get('legs') or {}
    pairs = rep.get('pairs') or {}
    cut, left = {}, []
    for nm_, v in sorted(pairs.items()):
        nets = v.get('nets') or []
        if len(nets) != 2 or any(k not in legs for k in nets) or kept_as_laid(v):
            continue
        cut[nm_] = [legs[k] for k in nets]
        left.append(nm_)
        v['drawn'] = 'stubs'
        v['left_to_route'] = list(dict.fromkeys(list(v.get('left_to_route') or []) + ['the coupled route from its pins']))
    if not cut:
        return cop, left
    gone = {leg['net_id'] for two in cut.values() for leg in two}
    tracks = [t_ for t_ in cop['tracks'] if t_['net_id'] not in gone]
    vias = [v_ for v_ in cop['vias'] if v_['net_id'] not in gone]
    flush = {}
    for nm_, two in cut.items():
        straight = [_stub_of([t_ for t_ in cop['tracks'] if t_['net_id'] == leg['net_id']], leg) for leg in two]
        if pairs[nm_].get('crossed') or pairs[nm_].get('legs_cross'):
            # (A PAIR WHOSE LEGS MUST CROSS -- its pins stand the other way round from its destination -- keeps each
            # leg cut at its own first bend: there the lattice began the crossing the route after must make)
            flush[nm_] = (straight, None)
            continue
        flush[nm_] = _flush(straight, two)
    for nm_, (stubs, depth) in flush.items():
        for st in stubs:
            tracks += st
        if depth is not None:
            pairs[nm_]['stub_mm'] = depth
    return {'tracks': tracks, 'vias': vias}, left


def _flush(stubs, two):
    """THE TWO STUBS OF A PAIR LEFT TO THE ROUTE, FLUSH: `stubs` the two legs' straight starts (_stub_of), `two` their
    legs (lattice_qfn.QfnLanes.legs). Each leg is cut at its own first bend, and the two bend at different depths --
    kept so, the two ends stood staggered, the line between them slanted off square to the pins' way out, and the
    route after, which reads the pair's hand and launches its legs from the two ends, read a hand the pins do not have
    or laid one leg across the tip of the other's longer stub. So both are cut at ONE depth along the pins' way out:
    the shorter of the two straight starts' reach -- each is the lattice's own copper, cleared, cut shorter --, but
    never inside the pads: where that depth falls short of the pads' own copper (a leg bending at its pad), both run on
    to the pads' outer edge, a track there lying wholly in its own pad, so cleared by it. Two legs on different faces
    (a corner pair) are cut at one length along their own ways out. Returns (the two stubs, each one straight track
    from its pad's middle, none where its length is nought; the common depth past the pads' middle, mm, or None where
    a leg has no stub and no width to give it one)"""
    a, b = two
    da, db = a['dir'], b['dir']
    same = abs(da[0] * db[0] + da[1] * db[1] - 1.0) < 1e-6
    widths = [st[0]['width'] for st in stubs if st]
    if not widths:
        return stubs, None
    w = min(widths)

    def run(st):
        return sum(math.hypot(t_['end'][0] - t_['start'][0], t_['end'][1] - t_['start'][1]) for t_ in st)

    def base(leg):
        # (where the leg's pad's middle stands along the pins' way out -- along its own where the two ways differ)
        return leg['pad'][0] * da[0] + leg['pad'][1] * da[1] if same else 0.0
    depth = min(base(leg) + run(st) for leg, st in zip(two, stubs))
    if all(leg.get('pad_out') is not None and (leg.get('pad_across') or 0.0) >= w - 1e-9 for leg in two):
        # (the pads' outer edge, a track's half width in: no shorter than it, the stub a track inside its own pad)
        depth = max(depth, min(base(leg) + leg["pad_out"] - w / 2 for leg in two))
    out = []
    for leg, st in zip(two, stubs):
        ln = depth - base(leg)
        if ln <= 1e-6:
            out.append([])
            continue
        tpl = dict(st[0]) if st else dict(net_id=leg['net_id'], layer=leg['layer'], width=w)
        px, py = leg['pad']
        dx, dy = leg['dir']
        out.append([dict(tpl, start=(px, py), end=(round(px + ln * dx, 6), round(py + ln * dy, 6)))])
    return out, round(depth - min(base(leg) for leg in two), 6)


def _stub_of(tracks, leg):
    """leg `leg`'s stub out of its tracks: from its pad's middle along the tracks on the pads' layer, `reach` of them,
    the track that passes it cut there -- and none past the first that leaves the pin's way out (`dir`): the stub is the
    leg's straight start, cut at its first bend. A leg laid apart from its mate, or one that turns to cross it, bends
    inside its stub's reach: kept past the bend, the two ends stood mid-turn, the one leg heading across the other's
    line, and the route after read the pair's hand from those ends and could not attach its legs to them"""
    def key(q):
        return (round(q[0], 6), round(q[1], 6))
    at = collections.defaultdict(list)
    for t_ in tracks:
        if t_['layer'] == leg['layer']:
            at[key(t_['start'])].append(t_)
            at[key(t_['end'])].append(t_)
    out, seen, cur, run = [], set(), tuple(leg['pad']), 0.0
    while run < leg['reach'] - 1e-9:
        nxt = [t_ for t_ in at[key(cur)] if id(t_) not in seen]
        if not nxt:
            break
        t_ = nxt[0]
        seen.add(id(t_))
        far = t_['end'] if key(t_['start']) == key(cur) else t_['start']
        ln = math.hypot(far[0] - cur[0], far[1] - cur[1])
        dx, dy = leg.get('dir') or (0.0, 0.0)
        if ln > 1e-9 and (dx or dy) and (abs((far[0] - cur[0]) * dy - (far[1] - cur[1]) * dx) > 1e-6 * ln
                                        or (far[0] - cur[0]) * dx + (far[1] - cur[1]) * dy <= 0.0):
            # (the leg's first bend: off its pin's way out of the part)
            break
        if run + ln > leg['reach'] + 1e-9:
            f = (leg['reach'] - run) / ln
            far = (cur[0] + f * (far[0] - cur[0]), cur[1] + f * (far[1] - cur[1]))
            ln = leg['reach'] - run
        out.append(dict(t_, start=tuple(cur), end=tuple(far)))
        run += ln
        cur = tuple(far)
    return out


def compose(board, out, coppers, net_names):
    """`board` with the copper of `coppers` laid on it, written to `out` (no siblings)"""
    from kicad_writer import add_tracks_and_vias_to_pcb
    tr, vi = [], []
    for c_ in coppers:
        tr += c_['tracks']
        vi += c_['vias']
    with contextlib.redirect_stdout(io.StringIO()):
        ok = add_tracks_and_vias_to_pcb(board, out, tr, vi, [], net_id_to_name=net_names)
    if not ok:
        raise RuntimeError(f'could not write {out}')
    return tr, vi


def rungs_for(policy, pro, n_cu):
    """the distinct rungs fab_tiers.escalation_rungs gives under `policy` (the board's own floors read for 'board')"""
    import fab_tiers as F
    fl = {F.BOARD_RULE_TO_FLOOR_KEY[k]: float(v) for k, v in ((pro.get('board') or {}).get('design_settings') or {}).get('rules', {}).items()
          if k in F.BOARD_RULE_TO_FLOOR_KEY}
    F.set_escalation_policy(policy, board_floors=fl if policy == 'board' else None)
    out = []
    for r_ in F.escalation_rungs(n_cu):
        if all(any(abs(r_[q] - o[q]) > 1e-9 for q in SIZE_KEYS) for o in out):
            out.append(r_)
    return out


def declare_rung(pro_path, used, reports, sizes):
    """the output's .kicad_pro: a net class `lattice_rung` of the smallest sizes any escalated part was laid at, on the
    nets of those parts' lanes, and Board Setup minimums no higher. Returns the declaration. A board with no project
    gets the minimal one fix_kicad_drc_settings.fix_project_for_output seeds, so the class is declared all the same"""
    if os.path.isfile(pro_path):
        with open(pro_path) as fh:
            pro = json.load(fh)
    else:
        pro = {"board": {"design_settings": {"rules": {}, "rule_severities": {}}},
               "meta": {"filename": os.path.basename(pro_path), "version": 1},
               "net_settings": {"classes": [], "meta": {"version": 0}}}
    classes = pro.setdefault('net_settings', {}).setdefault('classes', [])
    d0 = next((c for c in classes if c.get('name') == 'Default'), classes[0] if classes else {})
    per_net, decl = {}, {}
    for ref, sz in used.items():
        decl[ref] = dict(sizes=sz)
        for k in list(reports[ref]['exits']) + list(reports[ref]['no_way']):
            per_net[k] = {q: min(per_net.get(k, sz)[q], sz[q]) for q in SIZE_KEYS}
    sz = {q: min(min(v[q] for v in per_net.values()), float(d0.get(q, sizes[q]))) for q in SIZE_KEYS}
    cls = dict(d0, name='lattice_rung', **sz)
    pro['net_settings']['classes'] = [c for c in pro['net_settings']['classes'] if c['name'] != 'lattice_rung'] + [cls]
    pro['net_settings']['netclass_patterns'] = [p_ for p_ in pro['net_settings'].get('netclass_patterns') or [] if p_.get('netclass') != 'lattice_rung'] \
        + [{'netclass': 'lattice_rung', 'pattern': n} for n in sorted(per_net)]
    rr = pro.setdefault('board', {}).setdefault('design_settings', {}).setdefault('rules', {})
    for key, val in (('min_clearance', sz['clearance']), ('min_track_width', sz['track_width']), ('min_via_diameter', sz['via_diameter']),
                     ('min_through_hole_diameter', sz['via_drill']), ('min_via_annular_width', (sz['via_diameter'] - sz['via_drill']) / 2)):
        if key in rr and rr[key] > val:
            rr[key] = round(val, 4)
    with open(pro_path, 'w') as fh:
        json.dump(pro, fh, indent=2)
    decl['class'] = dict(sizes=sz, nets=len(per_net))
    return decl


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('input')
    ap.add_argument('output')
    ap.add_argument('--component', action='append', required=True, help='a row part (repeat: the first is the part the run is for, the rest its partners)')
    ap.add_argument('--clearance', type=float)
    ap.add_argument('--track-width', type=float)
    ap.add_argument('--via-size', type=float)
    ap.add_argument('--via-drill', type=float)
    ap.add_argument('--grid', type=float, help='the lattice\'s grid (default: from the first part\'s pin pitch)')
    ap.add_argument('--escalation', default='off', choices=['off', 'board', 'fab'])
    ap.add_argument('--rounds', type=int, help='times every part is laid (default 2 with partners, else 1)')
    ap.add_argument('--cap-room', action='store_true', help='keep each decap\'s via site, and its way to it, from every lane (lattice_qfn.CAP_ROOM)')
    ap.add_argument('--json-out')
    a = ap.parse_args(argv)
    if not (a.input.endswith('.kicad_pcb') and a.output.endswith('.kicad_pcb')):
        ap.error('the input and the output are .kicad_pcb files')
    from copy_board import copy_siblings
    from fab_notes import apply_stamps_in_memory, print_via_protection_record, via_protection_stamps
    t0 = time.time()
    pcb0 = _quiet_parse(a.input)
    parts = list(dict.fromkeys(a.component))
    import lattice_array as RE
    for ref in parts:
        if ref not in pcb0.footprints or RE.qfn_geometry(pcb0.footprints[ref]) is None:
            ap.error(f'{ref} is not a row part: pins in rows on two faces or more on this board')
    pro = _project(a.input)
    board_rules = ((pro.get('board') or {}).get('design_settings') or {}).get('rules') or {}
    sizes = default_sizes(pro)
    for q, v in (('clearance', a.clearance), ('track_width', a.track_width), ('via_diameter', a.via_size), ('via_drill', a.via_drill)):
        if v is not None:
            sizes[q] = v
    grid = a.grid or grid_for(pcb0, parts[0])
    n_cu = len(pcb0.board_info.copper_layers)
    names = {i: n.name for i, n in pcb0.nets.items()}
    rounds = a.rounds or (2 if len(parts) > 1 else 1)
    rungs = rungs_for(a.escalation, pro, n_cu) if a.escalation != 'off' else []
    print(f'QFN lattice: {", ".join(parts)} -- clearance {sizes["clearance"]} track {sizes["track_width"]} via {sizes["via_diameter"]}/'
          f'{sizes["via_drill"]} grid {grid}; {rounds} round(s); escalation {a.escalation}' + (f' ({len(rungs)} rung(s))' if rungs else ''), flush=True)
    rep, cop, used = {}, {}, {}
    # (PROGRESS: with the KICAD_PROGRESS_LINES knob -- the Fanout tab's lattice child sets it -- the run as KRT_PROGRESS
    # lines, one rising fraction, a share each round of each part: progress_stages)
    from progress_stages import Stages, line_callback
    prog = Stages(line_callback(), prefix='QFN lattice: ')
    # (A PAIR BETWEEN PARTS, WHERE ITS LEGS CROSS: a pair whose pins stand the other way round at its two parts crosses
    # in one of them. The first part keeps, round after round, what the round before made agree -- its legs crossing
    # there or not, as the partner laid after it took them; else it reads the order off the partner's exits again)
    held = {}
    with tempfile.TemporaryDirectory() as td:
        for rnd in range(rounds):
            for ref in parts:
                others = [r for r in parts if r != ref and r in cop]
                inp = os.path.join(td, f'in_{ref}.kicad_pcb')
                compose(a.input, inp, [cop[r] for r in others], names)
                copy_siblings(a.input, inp)
                partners = [r for r in parts if r != ref] or None
                ends = {k: [r, e[1], e[2], e[0], e[4]] for r in others for k, e in rep[r]['exits'].items()} or None
                cross = held if ref == parts[0] else None
                j_ = rnd * len(parts) + parts.index(ref)
                sp = prog.span(j_ / (rounds * len(parts)), (j_ + 1) / (rounds * len(parts)), f'round {rnd + 1}/{rounds}, {ref}: ')
                got = lay_part(inp, ref, lattice_rules(sizes, grid, board_rules), partners, ends, plan=ref == parts[0],
                               cap_room=a.cap_room, log=lambda *_a, **_k: None, cross=cross,
                               progress=sp.span(0.0, 0.8 if rungs else 1.0, 'lattice ').report)
                used.pop(ref, None)
                if rungs and got[0]['no_way']:
                    for i_, r_ in enumerate(rungs):
                        sz = {q: min(sizes[q], r_[q]) for q in SIZE_KEYS}
                        g2 = lay_part(inp, ref, lattice_rules(sz, grid, board_rules, handoff=sizes['clearance'] + sizes['track_width']),
                                      partners, ends, plan=ref == parts[0], cap_room=a.cap_room, log=lambda *_a, **_k: None, cross=cross,
                                      progress=sp.span(0.8, 1.0).creep(f'rung {i_ + 1}/{len(rungs)}: ').report)
                        if len(g2[0]['no_way']) < len(got[0]['no_way']):
                            got, used[ref] = g2, sz
                        if not got[0]['no_way']:
                            break
                rep[ref], cop[ref] = got
                r_ = rep[ref]
                print(f'  round {rnd + 1} {ref}: lanes {r_["lanes"]}, no way {len(r_["no_way"])}, vias {r_["vias"]}, crossings beyond {r_["cross"]}'
                      + (f', laid at {used[ref]}' if ref in used else '') + f' [{r_["secs"]} s]', flush=True)
            if len(parts) > 1:
                # (the first part's pairs the partners laid after it agree with: whether their legs cross there, kept)
                held = {}
                for nm_, v in (rep[parts[0]].get('pairs') or {}).items():
                    oth = [rep[o]['pairs'][nm_] for o in parts[1:] if nm_ in (rep[o].get('pairs') or {})]
                    if 'legs_cross' in v and oth and all(o_.get('ok') and 'legs_cross' in o_ for o_ in oth):
                        held[tuple(v['nets'])] = v['legs_cross']
        # ---- the pairs left to the route: each part's pair copper its legs' stubs (leave_pairs_to_route)
        for ref in parts:
            cop[ref], _left = leave_pairs_to_route(rep[ref], cop[ref])
        # ---- the output: every part's copper on the input board, the vias in solder declared, the siblings carried
        tr, vi = [], []
        for ref in parts:
            tr += cop[ref]['tracks']
            vi += cop[ref]['vias']
        stamps, record = via_protection_stamps(vi, [], pcb0)
        apply_stamps_in_memory(stamps)
        print_via_protection_record(record, 'QFN lattice')
        compose(a.input, a.output, [dict(tracks=tr, vias=vi)], names)
    copy_siblings(a.input, a.output)
    decl = declare_rung(a.output[:-len('.kicad_pcb')] + '.kicad_pro', used, rep, sizes) if used else {}
    for ref in parts:
        r_ = rep[ref]
        print(f'QFN_LATTICE {ref}: lanes {r_["lanes"]} out {r_["lanes"] - len(r_["no_way"])} no_way {len(r_["no_way"])} vias {r_["vias"]} '
              f'changes {r_["changes"]} cross {r_["cross"]} supply_vias {r_["supply"]["vias"]} rails {r_["rails"]["laid"]}/{r_["rails"]["ways"]} '
              f'audit {r_["audit"]}' + (f' escalated {used[ref]}' if ref in used else '') + (f' NO WAY {r_["no_way"]}' if r_['no_way'] else '')
              + (f' pairs {sum(1 for v in r_["pairs"].values() if v.get("ok") and v.get("together"))}/{len(r_["pairs"])} as pairs' if r_.get('pairs') else '')
              + (f' left to the route {sum(1 for v in r_["pairs"].values() if v.get("drawn") == "stubs")}' if r_.get('pairs') else ''),
              flush=True)
        for nm_, v in sorted((r_.get('pairs') or {}).items()):
            if not (v.get('ok') and v.get('together')):
                print(f'  {ref} pair {nm_}: {v.get("why")}', flush=True)
    print(f'wrote {a.output}: {len(tr)} tracks, {len(vi)} vias [{time.time() - t0:.1f} s]', flush=True)
    if a.json_out:
        with open(a.json_out, 'w') as fh:
            json.dump(dict(parts=rep, escalation=decl, via_protection=record, sizes=sizes, grid=grid, rounds=rounds, secs=round(time.time() - t0, 1)),
                      fh, indent=1, default=str)
    return 0


if __name__ == '__main__':
    from redo_record import record_invocation
    record_invocation()     # the redo manifest (#132), a terminal run's or the Fanout tab's child's; no-op without REDO_MANIFEST
    sys.exit(main())
