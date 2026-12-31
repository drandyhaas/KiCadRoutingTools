"""ends_reescape.py OUT LANE [--avoid=LAYER] -- a CROWDED END's ball escaped again on the round's fanout bench (BENCH0,
else BENCH): the loop stopped on LANE found too close, right past its own tooth, to copper nothing may move -- another
net's track or pad on the tooth's layer, a locked via on every layer -- and the lane's ball takes another escape from
its source menu (fanout_from_plan.source_menu): one whose first stretch past its exit stands clear of every other net's
copper on its layer by a lane's clearance and a margin, on the same face and within a millimetre of the old tooth (the
solve's order was solved for that tooth: one moved further, or onto another face, crowded its neighbours there in
turn), off LAYER when given, nearest the old tooth, on its layer where it can, fewest vias. Laid by
source_realize.realize alone -- the whole-array plan of that one ball; every other ball, the bus's other teeth and every
earlier step's copper stay as they are, and the lane's copper not joined to its ball (its berth's stub) is put back.
Writes OUT and its plan sidecar (the bench's, the tooth re-measured). Exit 0 laid; 2 no escape clears; 3 none laid."""
import json
import math
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', 'py_router')))
import awx_settings  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
import braid as te  # noqa: E402
import escape_moves as em  # noqa: E402
import fanout_from_plan as ffp  # noqa: E402
import source_realize as sr  # noqa: E402

MARGIN = 0.05                # past the lane's clearance, as ends_nudge
REACH = 0.6                  # the stretch past a tooth's exit that must stand clear (mm)
RUN_OUT = 2.0                # the farthest a surface tooth's stub runs on past its exit to a via (mm)
RUN_STEP = 0.05              # ...in steps of
NEAR = 1.0                   # the farthest a tooth moves along its face (mm)
TRIES = 4                    # the escapes realize is asked to lay, best first
STRIP = 0.6                  # mm round the ball: the movable copper taken off for its menu where none clears

args = [a for a in sys.argv[1:] if not a.startswith('--')]
AVOID = next((a.split('=', 1)[1] for a in sys.argv[1:] if a.startswith('--avoid=')), None)
# (--spare=LANE,..: the lanes repaired after this one, whose surface teeth's ways straight on a run-out keeps clear of
# where it can -- the human's fan: the first stub's via laid beside the next one's way out shut it)
SPARE = [n_ for a in sys.argv[1:] if a.startswith('--spare=') for n_ in a.split('=', 1)[1].split(',') if n_]
# (--run-out-only: the run-out via alone, no other escape of the ball's menu -- whole_route's backup vias)
RUN_OUT_ONLY = '--run-out-only' in sys.argv[1:]
out, lane = args[0], args[1]
bench = awx_settings.get('BENCH0') or awx_settings.req('BENCH')
names = [n for n in awx_settings.req('NETS').split(',') if n]
pcb = parse_kicad_pcb(bench)
E, menu = ffp.source_menu(pcb, names, awx_settings.get('DEST') or '', lane)
# ---- NOT ONTO ANOTHER BUS'S COPPER (negotiated buses: joint_lanes.foreign -- the lanes of the buses this one plans
# round, and every bus's laid copper and ends, copper here as at every other stage). None of it is on the bench's
# file: a run-out via cleared against the file alone stood on a lane another bus had laid on an inner layer, three
# violations between the two buses on the merged board, and a whole round more to answer them
if awx_settings.get('JOINT_FOREIGN'):
    import joint_lanes
    joint_lanes.foreign(pcb)
byname, src_pad, sref = E.byname, E.src_pad, E.sref
# (the ends told apart by EVERY part of a group's destination, as the realize reads DEST: by its first part alone, a
# lane ending at another member had both free ends read as the source's, and the one farther from its own pad or
# via -- its berth's stub -- was taken for the tooth, the lane then of no length)
dest_all = '+'.join(E.dests)
bar = te.TRACK / 2 + te.CLEAR + MARGIN


def seg_d(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / L2))
    return math.hypot(ax + t * (bx - ax) - p[0], ay + t * (by - ay) - p[1])


FOREIGN = {}                 # (foreign_d) {(layer, net): every other net's copper on that layer, a row each: its middle line's ends and what it reaches past them}


def foreign_d(q, layer, nid):
    """clearance from point q on `layer` to the nearest copper of another net (tracks, vias, pads). (All of it asked at once, and what stands within a hair of
    the nearest by the distance itself: a run-out asks ten thousand places)"""
    if (layer, nid) not in FOREIGN:
        FOREIGN[layer, nid] = np.array(
            [(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2) for s in pcb.segments if s.net_id != nid and s.layer == layer]
            + [(v.x, v.y, v.x, v.y, v.size / 2) for v in pcb.vias if v.net_id != nid]
            + [(p.global_x, p.global_y, p.global_x, p.global_y, max(p.size_x, p.size_y) / 2) for fp in pcb.footprints.values() for p in fp.pads
               if p.net_id != nid and (layer in p.layers or '*.Cu' in p.layers or (p.drill or 0) > 0)], float).reshape(-1, 5)
    its = FOREIGN[layer, nid]
    ax, ay, bx, by, r = its.T
    dx, dy = bx - ax, by - ay
    t = np.clip(((q[0] - ax) * dx + (q[1] - ay) * dy) / np.maximum(dx * dx + dy * dy, 1e-30), 0.0, 1.0)
    d = np.hypot(ax + t * dx - q[0], ay + t * dy - q[1]) - r
    return min([seg_d(q, (x0, y0), (x1, y1)) - r_ for x0, y0, x1, y1, r_ in its[d <= d.min(initial=9e9) + 1e-6].tolist()], default=9e9)


def clears(m, nid):
    """(ok, its worst clearance): the escape's first REACH past its exit clear of every other net's copper on its
    layer by the bar, and its via, where it has one, clear of it on every copper layer by a via's own bar (a via in
    a memory bus's edge-ball pad, its exit run clear on B.Cu, stood on a neighbour's In2.Cu escape under the ball:
    the engine laid the ball's surface stub on the very layer it was asked off)"""
    dx, dy = em.DIRS[m.direction]
    worst = min(foreign_d((m.exit_pt[0] + dx * k * REACH / 4, m.exit_pt[1] + dy * k * REACH / 4), m.layer, nid)
                for k in range(5))
    ok = worst >= bar
    if m.vias and m.site is not None:
        need_ = te.VIA_SIZE / 2 + te.CLEAR + MARGIN
        via_ = min(foreign_d(m.site, L_, nid) for L_ in pcb.board_info.copper_layers)
        ok = ok and via_ >= need_
        worst = min(worst, via_ - need_ + bar)
    return ok, worst


# (the SOURCE end -- the bench is fanned at both arrays: the two ends told apart by the destination)
old = sr.measure_tooth(pcb, lane, src_pad[lane], byname, dest_ref=dest_all, which='src')
if old is None:
    print(f'ends_reescape: {lane} has no tooth on the bench')
    sys.exit(2)
nid = byname[lane][0]
print(f'ends_reescape: {lane} (tooth {old["tooth"]} {old["layer"]} {old["direction"]}), {len(menu)} escapes, '
      f'bar {bar:.3f}' + (f', off {AVOID}' if AVOID else ''))
cands = []
for m in menu:
    if AVOID and m.layer == AVOID:
        continue
    far = math.hypot(m.exit_pt[0] - old['tooth'][0], m.exit_pt[1] - old['tooth'][1])
    if m.layer == old['layer'] and m.direction == old['direction'] and far < 0.1:
        continue                      # (the escape it has)
    if m.direction != old['direction'] or far > NEAR:
        continue                      # (another face, or far along this one)
    ok, d = clears(m, nid)
    if ok:
        cands.append(((m.layer != old['layer'], round(far, 2), m.vias, -d), m, d))
cands.sort(key=lambda c: c[0])
# (A BALL ANOTHER BUS'S LANE COMES TO: the stub and the via both stand on are locked, lattice_group.told_whose. No other escape of it, which would take them off: the tooth may run on)
_off = lambda v, pad: math.hypot(v.x - pad.global_x, v.y - pad.global_y)            # noqa: E731
if any(v.locked and v.net_id == nid and _off(v, src_pad[lane]) < _off(v, E.dst_pad[lane]) for v in pcb.vias):
    RUN_OUT_ONLY = True
if RUN_OUT_ONLY:
    cands = []
for k, m, d in cands[:TRIES + 1]:
    print(f'  candidate {m!r} clear {d:.3f} key {k}')


import copper_gates  # noqa: E402
GATES = copper_gates.Gates(pcb)


def gated(q, layer, via):
    """True where the run's point q on `layer` (or, `via`, a via at q on every layer) stands clear of the outline,
    every keep-out on its layer(s) and foreign filled copper (copper_gates)"""
    if via:
        return GATES.via_ok(q, te.VIA_SIZE, nid, te.CLEAR)
    return GATES.track_ok(q, q, layer, te.TRACK, nid, te.CLEAR)


def run_out():
    """THE RUN-OUT VIA, where no escape of the ball's menu clears: the surface tooth's own stub run on past its exit to
    a site a via stands clear at, within RUN_OUT -- straight on, or straight a while and then 45 degrees to either
    side (a human's fan: the stubs of a face's edge balls a pitch apart, one's via standing beside the next one's way
    straight on), the shortest that clears -- the run clear on its layer by the bar, the via on every copper layer by
    a via's own, inside the board -- and the tooth that via, its lane's layer the plan's. A face's edge balls stub out
    a pitch apart and leave a via no room on the exit line itself; a human's lanes off such a face leave their stubs
    there and change layer a millimetre or two out, before the lane turns (a far face's lead-in round the source's
    corner, whose run the solve cannot change on). ([the run's points, the tooth first and the site last], its
    clearance) or None"""
    if old['layer'] not in pcb.board_info.copper_layers:
        return None
    dx, dy = em.DIRS[old['direction']]
    tx, ty = old['tooth']
    need = te.VIA_SIZE / 2 + te.CLEAR + MARGIN
    bb = pcb.board_info.board_bounds
    edge = te.VIA_SIZE / 2 + 0.2
    r2 = math.sqrt(0.5)
    sides = [(0.0, 0.0), ((dx - dy) * r2, (dy + dx) * r2), ((dx + dy) * r2, (dy - dx) * r2)]
    n_max = int(round(RUN_OUT / RUN_STEP))
    for keep in (True, False):
        got = _run_out(tx, ty, dx, dy, sides, n_max, need, bb, edge, rays if keep else ())
        if got is not None:
            return got
    return None


def _spare_rays():
    """the ways straight on of the SPARE lanes' surface teeth (the sidecar's), RUN_OUT long: [(a, b)]"""
    try:
        side_ = json.load(open(os.path.splitext(bench)[0] + '.plan.json'))
    except (OSError, ValueError):
        return []
    out_ = []
    for n_ in SPARE:
        if n_ == lane or n_ not in (side_.get('ends') or {}) or n_ not in (side_.get('tooth_dir') or {}):
            continue
        a_ = tuple(side_['ends'][n_][0])
        d_ = side_['tooth_dir'][n_]
        out_.append((a_, (a_[0] + d_[0] * RUN_OUT, a_[1] + d_[1] * RUN_OUT)))
    return out_


rays = _spare_rays()


def _run_out(tx, ty, dx, dy, sides, n_max, need, bb, edge, keep):
    """run_out's search, its run and via also kept clear of the ways `keep` ([(a, b)], a track's centreline each)"""
    seen_ok = {}

    def off_ways(q, room):
        return all(seg_d(q, a_, b_) >= room + te.TRACK / 2 for a_, b_ in keep)

    def ok_run(q):
        k_ = (round(q[0], 4), round(q[1], 4))
        if k_ not in seen_ok:
            seen_ok[k_] = (foreign_d(q, old['layer'], nid) >= bar and off_ways(q, bar) and (not bb or (
                bb[0] + edge <= q[0] <= bb[2] - edge and bb[1] + edge <= q[1] <= bb[3] - edge))
                and gated(q, old['layer'], False))
        return seen_ok[k_]
    best = None
    for a in range(0, n_max + 1):                        # the straight run's steps
        knee = (tx + dx * a * RUN_STEP, ty + dy * a * RUN_STEP)
        if a and not ok_run(knee):
            break                                         # (straight on meets copper: no knee farther out)
        for si, (ex, ey) in enumerate(sides):
            if si == 0 and a == 0:
                continue
            for b in range(0 if si == 0 else 1, (1 if si == 0 else n_max - a + 1)):
                q = (knee[0] + ex * b * RUN_STEP, knee[1] + ey * b * RUN_STEP)
                if b and not ok_run(q):
                    break
                L = (a + b) * RUN_STEP
                if best is not None and L >= best[0] - 1e-9:
                    break
                via_ = min(foreign_d(q, L_, nid) for L_ in pcb.board_info.copper_layers)
                if via_ >= need and off_ways(q, need) and gated(q, None, True):
                    pts = [(tx, ty)] + ([knee] if si and a else []) + [q]
                    best = (L, pts, via_ - need + bar)
                    break
    return (best[1], best[2]) if best else None


free = {}                             # (escape -> the nets outside the run whose escapes it frees, re-laid with it)
if not cands:
    ro_ = run_out()
    if ro_ is not None:
        pts_, d_ = ro_
        site_ = pts_[-1]
        from kicad_writer import add_tracks_and_vias_to_pcb
        add_tracks_and_vias_to_pcb(
            bench, out,
            [{'start': tuple(p_), 'end': tuple(q_), 'width': te.TRACK, 'layer': old['layer'], 'net_id': nid}
             for p_, q_ in zip(pts_, pts_[1:])],
            [{'x': site_[0], 'y': site_[1], 'size': te.VIA_SIZE, 'drill': te.VIA_DRILL,
              'layers': ['F.Cu', 'B.Cu'], 'net_id': nid}],
            net_id_to_name={i: n.name for i, n in pcb.nets.items()})
        side = json.load(open(os.path.splitext(bench)[0] + '.plan.json'))
        side['ends'][lane][0] = [round(site_[0], 4), round(site_[1], 4)]
        with open(os.path.splitext(out)[0] + '.plan.json', 'w') as fh_w_:
            json.dump(side, fh_w_, indent=1)
        for ext in ('.kicad_pro', '.kicad_dru'):
            s_ = os.path.splitext(bench)[0] + ext
            if os.path.isfile(s_) and not os.path.isfile(os.path.splitext(out)[0] + ext):
                shutil.copy(s_, os.path.splitext(out)[0] + ext)
        run_ = sum(math.hypot(q_[0] - p_[0], q_[1] - p_[1]) for p_, q_ in zip(pts_, pts_[1:]))
        print(f'ends_reescape: {lane} re-escaped: tooth {old["tooth"]} {old["layer"]} {old["direction"]} -> its stub '
              f'run on {run_:.2f} mm to a via at ({site_[0]:.3f}, {site_[1]:.3f}) (clear {d_:.3f})')
        sys.exit(0)
    print(f'  no run-out via within {RUN_OUT} mm of the tooth')
    if RUN_OUT_ONLY:
        print('ends_reescape: no run-out via laid')
        sys.exit(2)
if not cands:
    # NONE CLEARS: an escape whose way only another net's ESCAPE stands in -- a net outside the run, its track or via
    # unlocked, fanned and not yet routed -- is laid with that net's ball escaped again in the same call
    # (source_realize.realize's `free`: stripped and re-laid with no hint, wherever the engine puts it). A pad, the
    # run's own copper, or anything locked is no blocker to move. Its menu is the ball's own on the bench without those
    # nets' copper near the ball: an escape they stand in is no move of the bench's menu at all. A memory bus's edge
    # data line, its surface tooth's layer unable to hold: a command line's B.Cu escape ran under its ball to the face,
    # and its menu held no via -- its two escapes both surface ones on F.Cu
    import copy
    pcb0 = parse_kicad_pcb(bench)
    run_ids = {byname[n_][0] for n_ in names if n_ in byname}
    short = {v_[0]: k_ for k_, v_ in byname.items()}
    bx_, by_ = src_pad[lane].global_x, src_pad[lane].global_y
    near_ = lambda x_, y_: math.hypot(x_ - bx_, y_ - by_) <= STRIP   # noqa: E731
    movable_ = {s_.net_id for s_ in pcb0.segments if s_.net_id not in run_ids and s_.net_id != nid and not s_.locked
                and (near_(s_.start_x, s_.start_y) or near_(s_.end_x, s_.end_y)
                     or seg_d((bx_, by_), (s_.start_x, s_.start_y), (s_.end_x, s_.end_y)) <= STRIP)}
    movable_ |= {v_.net_id for v_ in pcb0.vias if v_.net_id not in run_ids and v_.net_id != nid and not v_.locked
                 and near_(v_.x, v_.y)}
    movable_ -= {s_.net_id for s_ in pcb0.segments if s_.locked} | {v_.net_id for v_ in pcb0.vias if v_.locked}
    # NOT a net more than one ball of which stands on the array -- a plane's: realize strips a freed net WHOLE, and
    # every other ball's way down is then laid again wherever the engine puts it (a ground net freed for one lane's
    # dogbone came back with a ball walled in and its copper across the lane's) -- and, on a group's field, NOT a lane
    # of another bus of the group: its tooth is that bus's end, and moved here it is moved on this bus's copy alone
    balls_ = {}
    for p_ in pcb0.footprints[sref].pads:
        balls_[p_.net_id] = balls_.get(p_.net_id, 0) + 1
    fixed_ = {i_ for i_, n_ in balls_.items() if n_ > 1}
    if awx_settings.get('GROUP_ENDS'):
        import group_ends
        theirs_ = group_ends.every_net(awx_settings.get('GROUP_ENDS'))
        fixed_ |= {v_[0] for k_, v_ in byname.items() if k_ in theirs_ and v_[0] not in run_ids}
    movable_ -= fixed_
    pcb2 = copy.copy(pcb0)
    pcb2.segments = [s_ for s_ in pcb0.segments if s_.net_id not in movable_]
    pcb2.vias = [v_ for v_ in pcb0.vias if v_.net_id not in movable_]
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        menu2 = ffp.source_menu(pcb2, names, awx_settings.get('DEST') or '', lane)[1]
    print(f'  none clears: {len(menu2)} escapes with the copper of {sorted(short.get(i_, i_) for i_ in movable_)} '
          f'near the ball taken off')

    def blockers(m):
        """the other copper in the escape's way -- its via at its site (every layer), its legs (their layers), its
        first REACH past the exit (its layer) -- by the bar: {net id: movable}"""
        out_ = {}
        dx, dy = em.DIRS[m.direction]
        ray = [(m.exit_pt[0] + dx * k * REACH / 4, m.exit_pt[1] + dy * k * REACH / 4) for k in range(5)]
        legs = [(a_, b_, L_) for a_, b_, L_ in (m.legs or ())]
        site = m.site if m.vias and m.site is not None else None

        def hit(nid_, ok_):
            out_[nid_] = out_.get(nid_, True) and ok_
        for s in pcb0.segments:
            if s.net_id == nid:
                continue
            p_, q_ = (s.start_x, s.start_y), (s.end_x, s.end_y)
            w_ = s.width / 2 + bar
            ok_ = not s.locked and s.net_id not in run_ids and s.net_id not in fixed_
            if site is not None and seg_d(site, p_, q_) < w_ + te.VIA_SIZE / 2 - te.TRACK / 2:
                hit(s.net_id, ok_)
            elif s.layer == m.layer and min(seg_d(r_, p_, q_) for r_ in ray) < w_:
                hit(s.net_id, ok_)
            elif any(L_ == s.layer and min(seg_d(r_, p_, q_) for r_ in (a_, b_)) < w_ for a_, b_, L_ in legs):
                hit(s.net_id, ok_)
        for v in pcb0.vias:
            if v.net_id == nid:
                continue
            pts_ = ray + [a_ for a_, _b, _L in legs] + [b_ for _a, b_, _L in legs] + ([site] if site else [])
            if min(math.hypot(v.x - r_[0], v.y - r_[1]) for r_ in pts_) - v.size / 2 < bar + \
                    (te.VIA_SIZE / 2 if site else 0.0):
                hit(v.net_id, not v.locked and v.net_id not in run_ids and v.net_id not in fixed_)
        for fp in pcb0.footprints.values():
            for p in fp.pads:
                if p.net_id != nid and (m.layer in p.layers or '*.Cu' in p.layers or (p.drill or 0) > 0) and \
                        min(math.hypot(p.global_x - r_[0], p.global_y - r_[1]) for r_ in ray) \
                        - max(p.size_x, p.size_y) / 2 < bar:
                    out_[p.net_id] = False
        return out_
    for m in menu2:
        if AVOID and m.layer == AVOID:
            continue
        far = math.hypot(m.exit_pt[0] - old['tooth'][0], m.exit_pt[1] - old['tooth'][1])
        if m.direction != old['direction'] or far > NEAR or (m.layer == old['layer'] and far < 0.1):
            continue
        b_ = blockers(m)
        print(f'  {m!r}: in its way ' + (', '.join(f'{short.get(i_, i_)}{"" if v_ else " (fixed)"}'
                                                  for i_, v_ in sorted(b_.items(), key=str)) or 'nothing'))
        if all(b_.values()) and all(i_ in short for i_ in b_):
            free[id(m)] = sorted(short[i_] for i_ in b_)
            cands.append(((m.layer != old['layer'], round(far, 2), m.vias, len(b_)), m, 0.0))
    cands.sort(key=lambda c: c[0])
if not cands:
    print('ends_reescape: NO escape clears the tooth')
    sys.exit(2)
# (realize strips the whole net and lays its source escape alone: the lane's other copper -- its berth's stub at the
# destination, every piece not joined to its source ball -- is put back after)
_items = [('s', s_) for s_ in pcb.segments if s_.net_id == nid] + [('v', v_) for v_ in pcb.vias if v_.net_id == nid]
_par = list(range(len(_items) + 1))           # (the last: the source ball)


def _f(i):
    while _par[i] != i:
        _par[i] = _par[_par[i]]
        i = _par[i]
    return i


def _ends(it):
    k_, o_ = it
    if k_ == 's':
        return [((o_.start_x, o_.start_y), o_.layer, o_.width / 2), ((o_.end_x, o_.end_y), o_.layer, o_.width / 2)]
    return [((o_.x, o_.y), '*', o_.size / 2)]


_sp = src_pad[lane]
_ball = [((_sp.global_x, _sp.global_y), '*' if (_sp.drill or 0) > 0 else _sp.layers[0], max(_sp.size_x, _sp.size_y) / 2)]
_all = [_ends(it) for it in _items] + [_ball]
for i in range(len(_all)):
    for j in range(i + 1, len(_all)):
        if any((la == '*' or lb == '*' or la == lb) and math.hypot(a[0] - b[0], a[1] - b[1]) <= max(ra, rb) + 1e-6
               for a, la, ra in _all[i] for b, lb, rb in _all[j]):
            _par[_f(i)] = _f(j)
_root = _f(len(_items))
keep_s = [o_ for i, (k_, o_) in enumerate(_items) if k_ == 's' and _f(i) != _root]
keep_v = [o_ for i, (k_, o_) in enumerate(_items) if k_ == 'v' and _f(i) != _root]
print(f'  the lane\'s other copper put back after: {len(keep_s)} track(s), {len(keep_v)} via(s)')
for _k, m, d in cands[:TRIES]:
    # (a freed net's own ball at the source array: the realize measures each stripped net there, before and after)
    pads_ = dict(src_pad)
    for n_ in free.get(id(m), ()):
        pads_[n_] = next((p_ for p_ in pcb.footprints[sref].pads if p_.net_id == byname[n_][0]), None)
    res = sr.realize(bench, {lane: m}, pads_, byname, sref, out, log=lambda s: print('  ' + s),
                     free=[n_ for n_ in free.get(id(m), ()) if pads_.get(n_) is not None])
    if lane in (res.get('ok') or []) and not res.get('rejected'):
        # (off LAYER: an escape the engine laid back on it -- its ladder falls to the surface when the asked via
        # cannot stand -- is no escape off it, and the next is tried)
        got_ = sr.measure_tooth(parse_kicad_pcb(out), lane, src_pad[lane], byname, dest_ref=dest_all, which='src') \
            if AVOID else None
        if got_ is None or got_['layer'] != AVOID:
            break
        print(f'  realize laid {m!r} back on {AVOID}: refused')
        continue
    print(f'  realize refused {m!r}: {res.get("rejected") or res.get("restored")}')
else:
    print('ends_reescape: no escape laid')
    sys.exit(3)
if keep_s or keep_v:
    from kicad_writer import add_tracks_and_vias_to_pcb
    _n2n = {i: n.name for i, n in pcb.nets.items()}
    add_tracks_and_vias_to_pcb(
        out, out,
        [{'start': (s_.start_x, s_.start_y), 'end': (s_.end_x, s_.end_y), 'width': s_.width, 'layer': s_.layer,
          'net_id': nid} for s_ in keep_s],
        [{'x': v_.x, 'y': v_.y, 'size': v_.size, 'drill': v_.drill, 'layers': list(v_.layers), 'net_id': nid,
          'tenting_attrs': getattr(v_, 'tenting_attrs', {}), 'inherit_when_unspecified': True} for v_ in keep_v],
        net_id_to_name=_n2n)
new = sr.measure_tooth(parse_kicad_pcb(out), lane, src_pad[lane], byname, dest_ref=dest_all, which='src')
side = json.load(open(os.path.splitext(bench)[0] + '.plan.json'))
side['ends'][lane][0] = list(new['tooth'])
side['tooth_layer'][lane] = new['layer']
side['tooth_dir'][lane] = list(em.DIRS[new['direction']])
with open(os.path.splitext(out)[0] + '.plan.json', 'w') as fh_w_:
    json.dump(side, fh_w_, indent=1)
for ext in ('.kicad_pro', '.kicad_dru'):
    s_ = os.path.splitext(bench)[0] + ext
    if os.path.isfile(s_) and not os.path.isfile(os.path.splitext(out)[0] + ext):
        shutil.copy(s_, os.path.splitext(out)[0] + ext)
print(f'ends_reescape: {lane} re-escaped: tooth {old["tooth"]} {old["layer"]} {old["direction"]} -> {new["tooth"]} '
      f'{new["layer"]} {new["direction"]} (clear {d:.3f})')
