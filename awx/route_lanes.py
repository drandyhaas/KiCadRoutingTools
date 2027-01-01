"""route_lanes.py -- route the lanes of a whole-route plan ONE AT A TIME, each in its band.

The bench is read as braid.setup reads it and the plan's lanes are installed
in the whole route's own frame (whole_ctx.lanes): its reservations, via
sites, bands and search windows are what the lanes route against. ONLY the
named lanes are routed -- pairs first (the braid's pair step), then the
singles (route_lane), each set in the berths' order round the destination --
each against every other lane's reservation. What the router does with ONE
lane in its band is then visible apart from what the rest of the run does to
it.

usage: route_lanes.py NETS|all --board B --nets N1,..|@FILE --dest REF --plan PLAN.json
                  [--mode alone|seq] [--write OUT.kicad_pcb]
                  [--png DIR] [--probe X,Y;..|stops] [--box X0,Y0,X1,Y1] [--viacheck]

  --plan PLAN   the WHOLE-ROUTE plan (whole_snap's) to route
  --mode alone  the copper is reset before each lane (each alone against the plan)
         seq    the lanes accumulate in order (these lanes only)
  --write OUT   the board the run leaves -- the bench plus every segment and via
                it added (seq: all the lanes together), its project stamped at
                the routed floor -- for check_connected / check_drc: a lane the
                router reports routed is not proof its net connects

Per lane: IN BAND / REFUSED, vias (routed vs the plan's layer changes), length
vs the plan, the copper's distance from the planned line (max, and the share
within 0.3 mm); on a refusal the router's split probe frontiers (forward from
the tooth, backward from the berth: iterations and how far along the plan
each got, and where it stopped).
  --png DIR   one render per lane: band F green / B magenta / both blue, plan
              white, reservations F yellow / B orange, reserved vias orange
              rings, the lane's copper (F red, B cyan), frontiers fwd cyan /
              bwd pink. --box fixes the view and draws the reservations at
              their blocking width.
  --probe     on a refusal, the refused call's own obstacle map around each
              point (or at the frontiers' stops): where a via or a track on
              each layer is legal, and the nearest obstacles.
  --viacheck  each routed via's distance to the reservations and copper.
"""
KRT_TOOL = {'scope': [], 'kind': 'conditional'}   # #937: a research tool (awx), catalogued, shown at no door
import argparse
import contextlib
import io
import json
import math
import os
import awx_settings
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import braid as bd  # noqa: E402
import connect as cn  # noqa: E402
from plan_audit import read_nets, dseg  # noqa: E402
# after a plan's seq lay, a ball of the bus's parts on no bus net that the lay WALLED IN (the step's own cage test,
# route_bus.walls_made) -- or another part's pad beside them that a later route must reach -- has the lanes walling
# it lifted and routed again round its way kept -- the via site it escapes
# by with them gone, reserved as a lane's line is (lift_walls); a ball that leaves walled in all the same has its
# whole way out kept BETWEEN the lanes (route_bus.ball_channel), the lanes it is short of room to parted round it
WALL_SITES = 6      # (lift_walls) the via sites a walled ball's lanes are routed again round, the nearest first
LANE_VIAS = 3       # ...and the vias a lane may have on its way then, its ends' with them: never four on a track, or no more than it had


def of_the_board(ctx):
    """(a point, a layer) of the frame the lanes are laid in as the board has them -- and back: a bus of the other chirality is laid on the board turned over in memory (braid.setup)"""
    from bga_fanout.flip_frame import other_layer
    return (ctx.M, other_layer) if getattr(ctx, 'M', None) is not None else ((lambda x, y: (x, y)), (lambda L: L))


def lift_walls(ctx, laid, routed, board, names, dest, base_s, base_v):
    """The balls of the source and `dest`'s parts on no bus net the lay walled in, against the bench as it came
    (`base_s`, `base_v`): each one's walling lanes (`laid`'s singles) lifted, the ball's way -- the via site its layer
    reaches with their lanes gone and their fanout standing, route_bus.ball_way -- reserved as a line from the ball and
    a via, and they routed again,
    in their order, round it. Kept when every one of them routes, the ball is reached and the lanes routed again wall
    no other ball or pad in (walls_elsewhere: the grade's question), else all as it was. A two-row
    connector's ball between a neighbour's lane run along the row's outer ends and an along-strip lane between the
    rows was reached from nowhere, and its net shipped open.
    A ball that leaves walled in all the same -- no lane lifted frees it, or its via site kept nothing open: the wall
    stood past the site, and the lanes routed again took the copper they had -- has its WHOLE WAY OUT kept, BETWEEN the
    lanes (`parted`: route_bus.ball_channel, the cage test's own way from the ball to the rest of its net or its
    view's edge, never across a lane): the laid singles a track along it is short of its clearance to are lifted, the
    way reserved, and they are routed again, in the lay's order, round it -- each within a lane's slice of its band.
    A REMEDY ONLY FOR A WALL THE LANES MAKE: a ball whose way out between them asks none of them to move
    (route_bus.lanes_to_move) is left as laid before any lane is lifted, named, and handed on"""
    import copy
    import route_bus as rb
    from coherent_nets import by_key
    byk = by_key(ctx.pcb)
    full = {n: byk[n][1].name for n in names if n in byk}
    short = {v: k for k, v in full.items()}
    # THE BUS, for what is a wall, is every lane of the fanout's -- the bench's plan sidecar names them -- and not this
    # lay's share of them: a mini re-route lays the one lane a round's lay left open on the board that lay made, and
    # the other lanes of its own bus, laid there, are copper no later step moves. Read as this lay's lanes alone they
    # were copper the route step takes up, and the lane laid last closed a pad's last way out with no guard asking
    whole = set(full.values())
    side_ = os.path.splitext(board)[0] + '.plan.json'
    if os.path.isfile(side_):
        with open(side_, encoding='utf-8') as f_:
            whole |= {byk[n][1].name for n in (json.load(f_).get('ends') or {}) if n in byk}
    refs = sorted(set(getattr(ctx, 'src_ref', {}).values()) | set(dest.split('+')))
    before = copy.copy(ctx.pcb)
    before.segments, before.vias = list(base_s), list(base_v)
    # (the walls by the copper a lift takes away -- each lane's own, its fanout standing)
    # (SELECTED on the raster, as its lifts and via sites are measured -- the route grid's question is the check's:
    # walls_elsewhere, `freed`; rb._caged_on's `grid`)
    only_ = {full[m]: {id(o) for o in laid[m][1] + laid[m][2]} for m in laid if m in full}
    cut = set()
    walls = rb.walls_made(before, ctx.pcb, refs, sorted(whole), [full[m] for m in laid if m in full],
                          project=board, only=only_, pads=True, grid=False, pour=True, cut=cut)
    rung = rb._cage_rung(ctx.pcb)

    def pocketed(r, n, fixed):
        """another part's pad `r`.`n` left in a pocket on ctx.pcb (route_bus._pocketed: walls_made asks it of the pads
        beside the arrays, not of their balls)"""
        return r not in refs and bool(rb._pocketed(ctx.pcb, {r: [n]}, fixed, rung))

    held, others = {'lines': [], 'vias': []}, []

    def planned():
        """([(a, b, layer)], [(x, y)]) WHAT THE OTHER BUSES HAVE PLANNED, laid or not yet (joint_lanes.foreign, every one's): kept off by a lane routed again in no band, as what is left
        of its own bus is. They planned round it where it lay; put down across them on their own layer it left eleven of a bus's sixteen lanes no way through"""
        if not others:
            import joint_lanes
            on = copy.copy(ctx.pcb)
            on.segments, on.vias = [], []
            joint_lanes.foreign(on, every=True)
            M, OL = of_the_board(ctx)
            others.append(([(M(s.start_x, s.start_y), M(s.end_x, s.end_y), OL(s.layer)) for s in on.segments], [M(v.x, v.y) for v in on.vias]))
        return others[0]

    def again(lanes, vline, sites, tries=((False, 0.0, True), (True, 0.0, True))):
        """`lanes` (lifted) routed again in turn round the reserved lines `vline` and via sites `sites`, each by the
        first of `tries` that routes it ((in no band, its band's slack, are the other buses' plans kept): in its band, else in none -- there first on the
        layers it was laid on, then on any): ({lane: its copper}, every one routed, how each). WITH NO MORE VIAS THAN A
        LANE MAY HAVE (LANE_VIAS): in no band the router changes layer where that is cheapest, and a lane planned on one
        layer came back from round a capacitor's via site with four. THE WAYS AND SITES A REMEDY KEPT BEFORE ARE RESERVED TOO
        (`held`): a lane routed again for a capacitor's ground pad took the site the same lane had just been routed
        round for the rail pad beside it, and walled that pad in once more"""
        vline, sites = list(vline) + held['lines'], list(sites) + held['vias']
        got, how = {}, []
        for m in lanes:
            cm = laid[m][0]
            later = [om for om in cm.members if om != m and om not in routed]
            # (in its band, else in none: a band that hugs a row's ends has no room round a via site off them)
            r_ = None
            # (its ends' vias, a branch's to a third pad not among them: that is no part of its way)
            most_ = max(LANE_VIAS - min(2, sum(v.net_id == byk[m][0] for v in ctx.pcb.vias)), len(laid[m][2]))
            own_ = {s.layer for s in laid[m][1]}
            for free_, slack_, keep_, on_ in [(f_, s_, k_, L_) for f_, s_, k_ in tries for L_ in ((own_, None) if f_ and own_ else (None,))]:
                said_ = ('free on its layers' if on_ else 'free') if free_ else f'in band +{slack_:g}' if slack_ else 'in band'
                lines_, vias_ = planned() if free_ and keep_ else ([], [])
                said_ += '' if keep_ else ', across what another bus has planned'
                try:
                    r_ = cm.route_lane(m, list(cm.virtual_of(later)) + vline + lines_,
                                       list(cm.virtual_vias_of(later) or []) + list(sites) + vias_, free=free_, slack=slack_, layers=on_)
                except Exception as e_:
                    # (a crash said as one, not read as "not routed again" -- main() books such crashes as errors)
                    print(f'  lift_walls: {m} {said_}: route_lane raised {type(e_).__name__}: {e_}', file=sys.stderr)
                    r_ = None
                if r_ is not None and len(r_[1]) > most_:
                    over_ = {id(o) for o in (*r_[0], *r_[1])}
                    ctx.pcb.segments = [s for s in ctx.pcb.segments if id(s) not in over_]
                    ctx.pcb.vias = [v for v in ctx.pcb.vias if id(v) not in over_]
                    r_ = None
                if r_ is not None:
                    how.append(f'{m} {said_}')
                    break
            if r_ is None:
                return got, False, how
            got[m] = r_
            routed.add(m)
        return got, True, how

    def walls_elsewhere(keep_s, keep_v, lanes):
        """A REMEDY MAKES NO WALL ELSEWHERE: the balls -- and the pads beside the arrays -- that `lanes`, routed again
        on ctx.pcb, wall in and the board before them (`keep_s`, `keep_v`) left free: route_bus.walls_made, the
        grade's own question, of the lanes' copper. A remedy is kept only when there are none, else the next site.
        Its own ball reached was all it was asked: a lane routed again out of its band round a supply pad's via site
        ran on the far layer beneath a pair of termination resistors and, with seven lanes beside it, closed a ring
        round both resistors' pads and their two balls -- two nets shipped open past the lanes, and the grade named
        four walled pads no remedy had been asked about"""
        was = copy.copy(ctx.pcb)
        was.segments, was.vias = list(keep_s), list(keep_v)
        return sorted(rb.walls_made(was, ctx.pcb, refs, sorted(whole), [full[m] for m in lanes if m in full],
                                    project=board, pads=True, pour=True))

    def cut_off(pad):
        """whether plane ball `pad` stands on a piece of its pour other than the main one on ctx.pcb (rb.pour_cut) with
        no way back to it on any layer (rb._pieces_with_way) -- walls_made's `pour` question of one ball"""
        view_, step_ = rb._pour_view(ctx.pcb, whole, refs)
        if view_ is None:
            return False
        got_, pcs_ = rb.pour_cut(ctx.pcb, {pad.net_id: [pad]}, view_, step_, rung)
        if not got_:
            return False
        nid_, r_ = next(iter(got_.values()))
        return r_ not in rb._pieces_with_way(ctx.pcb, nid_, pcs_[nid_], view_, step_, rung,
                                             rb._fixed_nets(ctx.pcb, board, whole))

    def parted(k, pad, chan=None):
        """ball `k`'s whole way out kept between the lanes (route_bus.ball_channel): the laid singles it is short of
        room to lifted and routed again round it -- each in its band, else in its band a lane's slice wider: it PARTS
        from the way and keeps its place in the bundle (in no band, a lane with room to part took two vias to another
        place in it). A lane that cannot part -- the next lane's via a track's room past the way's end -- STANDS, and
        the way is asked for again with its copper a wall: the way keeps its whole room off it, and the lane on its
        other side makes all of it. None when the ball is reached so (said); else why not, all as it was.
        `chan` the way's question (route_bus.ball_channel's arguments): the second pass's, as the grid asks it; 'pour'
        for a plane ball the lanes cut off its pour -- its piece's way to the main pour across the fewest lanes
        (route_bus.pour_channel), each lane it crosses routed again off the poured layer there or round, in no band
        where its band has no room for that; the ball reached where its piece is the main one again"""
        r, n = k.split('.', 1)
        fixed = rb._fixed_nets(ctx.pcb, board, whole)
        stand, why = [], 'no way out between the lanes'
        while True:
            soft = {id(o): m for m in laid if m not in stand for o in laid[m][1] + laid[m][2]}
            if chan == 'pour':
                ch = rb.pour_channel(ctx.pcb, pad, fixed, rung, soft, whole, refs=refs)
            else:
                ch = (chan or rb.ball_channel)(ctx.pcb, pad, fixed, rung, soft)
            if ch is None:
                return why
            lanes = [m for m in laid if m in set(ch['lanes'])]         # (the lay's order)
            if not lanes:
                return 'a way out between the lanes that asks none to move'
            drop_ = {id(o) for m in lanes for o in laid[m][1] + laid[m][2]}
            keep_s, keep_v = list(ctx.pcb.segments), list(ctx.pcb.vias)
            ctx.pcb.segments = [s for s in keep_s if id(s) not in drop_]
            ctx.pcb.vias = [v for v in keep_v if id(v) not in drop_]
            routed.difference_update(lanes)
            if chan == 'pour':
                # (THE POUR'S WAY, held a strip of the fill's width -- the lines either side of it where that is more
                # than a track -- and a lane it crosses routed again round it: in its band, a slice wider, else in
                # none, off the poured layer where it crosses or round, whichever the router lays)
                half_ = max(0.0, (ch.get('width') or bd.TRACK) - bd.TRACK) / 2.0
                lines_ = list(ch['lines'])
                if half_ > 1e-9:
                    for (ax_, ay_), (bx_, by_), L_ in ch['lines']:
                        n_ = math.hypot(bx_ - ax_, by_ - ay_) or 1.0
                        ox_, oy_ = -(by_ - ay_) / n_ * half_, (bx_ - ax_) / n_ * half_
                        lines_ += [((ax_ + ox_, ay_ + oy_), (bx_ + ox_, by_ + oy_), L_),
                                   ((ax_ - ox_, ay_ - oy_), (bx_ - ox_, by_ - oy_), L_)]
                got, ok_, how = again(lanes, lines_, ch['vias'],
                                      tries=((False, 0.0, True), (False, bd.TRACK + bd.CLEAR, True), (True, 0.0, True), *([(True, 0.0, False)] if planned()[0] else ())))
            else:
                got, ok_, how = again(lanes, list(ch['lines']), ch['vias'],
                                      tries=((False, 0.0, True), (False, bd.TRACK + bd.CLEAR, True)))
            if chan == 'pour':
                freed = ok_ and not cut_off(pad)
            else:
                freed = ok_ and not rb._caged_on(ctx.pcb, {r: [n]}, fixed, rung, reach=rb._cage_reach(ctx.pcb, whole)) \
                    and not rb._sites_closed(ctx.pcb, {r: [n]}, fixed, rung) and not pocketed(r, n, fixed) \
                    and not rb._ways_closed(ctx.pcb, {r: [n]}, fixed, rung)
            made = walls_elsewhere(keep_s, keep_v, lanes) if freed else []
            if freed and not made:
                for m in lanes:
                    laid[m] = (laid[m][0], list(got[m][0]), list(got[m][1]))
                held['lines'] += list(ch['lines'])
                held['vias'] += list(ch['vias'])
                if chan == 'pour':
                    print(f'{k} CUT OFF ITS POUR: its piece\'s way to the main pour kept, {ch["short"]:g} mm of it '
                          f'across a lane or with no room as laid -- {", ".join(lanes)} lifted and routed again round '
                          f'it, joined ({", ".join(how)})'
                          + (f'; {", ".join(stand)} with no room to part, left standing' if stand else ''))
                    return None
                print(f'{k} WALLED IN: its way out kept between the lanes, {ch["short"]:g} mm of it with no room as '
                      f'laid (to {"the rest of its net" if ch["end"] == "net" else "the edge of its view"}) -- '
                      f'{", ".join(lanes)} lifted and routed again round it, reached ({", ".join(how)})'
                      + (f'; {", ".join(stand)} with no room to part, left standing' if stand else ''))
                return None
            ctx.pcb.segments, ctx.pcb.vias = keep_s, keep_v
            routed.update(lanes)
            if made:
                return (f'its way out between {", ".join(lanes)} reached with them routed again round it, which '
                        f'walled {", ".join(made)} in -- not kept')
            if ok_:
                return f'its way out between {", ".join(lanes)} still walled with them routed again round it'
            stand.append(lanes[len(got)])
            why = f'its way out between the lanes not routed round ({", ".join(stand)} with no room to part)'

    def left(k, pad, said, chan=None):
        """the ball `k` no lift freed: parted from between the lanes, else `said`"""
        why = parted(k, pad, chan)
        if why is not None:
            print(f'{said}; {why} -- left as laid')

    def on_way(way):
        """the laid singles standing on the via site and the way of `way` (ball_way's): copper of theirs within a
        via's clearance of the site on any layer, or within a track's of the way on its layer -- those the site asks
        to move, in the lay's order; None where none does"""
        (sx, sy), home, wpts = way
        segs_ = [(a_, b_) for a_, b_ in zip(wpts, wpts[1:])]
        vr, tr = rung[1] / 2.0 + rung[2], rung[0] / 2.0 + rung[2]

        def gap(o, a_, b_):
            ends = ((o.start_x, o.start_y), (o.end_x, o.end_y))
            return min([dseg(e[0], e[1], a_, b_) for e in ends] + [dseg(q[0], q[1], *ends) for q in (a_, b_)])

        def hits(m):
            for o in laid[m][1]:
                if dseg(sx, sy, (o.start_x, o.start_y), (o.end_x, o.end_y)) - o.width / 2.0 < vr - 1e-9:
                    return True
                if o.layer == home and any(gap(o, a_, b_) - o.width / 2.0 < tr - 1e-9 for a_, b_ in segs_):
                    return True
            for v in laid[m][2]:
                if math.hypot(v.x - sx, v.y - sy) - v.size / 2.0 < vr - 1e-9 or \
                        any(dseg(v.x, v.y, a_, b_) - v.size / 2.0 < tr - 1e-9 for a_, b_ in segs_):
                    return True
            return False
        return [m for m in laid if hits(m)] or None

    def answer(k, who, chan=None):
        """the remedy of ball `k` the lanes wall in (`who` walls_made's nets): lifted and routed again round its
        via site, else its way out parted between the lanes; `chan` the way's question (parted's)"""
        lanes = [short[x] for x in who if short.get(x) in laid]
        r, n = k.split('.', 1)
        pad = next(p for p in ctx.pcb.footprints[r].pads if p.pad_number == n)
        fixed = rb._fixed_nets(ctx.pcb, board, whole)
        pocket_ = pocketed(r, n, fixed)
        tries, why_ = [], None
        if not who:
            why_ = f'{k} WALLED IN: no lane lifted frees it (its walls stand with every lane gone)'
        elif not lanes or len(lanes) < len(who):
            why_ = f'{k} WALLED IN by {", ".join(who)}: not lifted (not every one is a laid single)'
        else:
            # (A REMEDY ONLY FOR A WALL THE LANES MAKE: its way out between them, every laid lane soft, asks one to
            # move -- rb.lanes_to_move; a ball with no such way at all is tried as before. A ball whose wall is its VIA
            # SITE -- its first join one via, no site of its own within reach, rb._sites_closed; a supply pad with no
            # way of its own, rb._ways_closed -- is the lanes' by walls_made's own test, its site free with them gone:
            # its way out asks no lane to move, the site does)
            ch_ = (chan or rb.ball_channel)(ctx.pcb, pad, fixed, rung,
                                            {id(o): m for m in laid for o in laid[m][1] + laid[m][2]})
            if ch_ is not None and not rb.lanes_to_move(ch_, laid) and not pocket_ \
                    and not rb._sites_closed(ctx.pcb, {r: [n]}, fixed, rung) \
                    and not rb._ways_closed(ctx.pcb, {r: [n]}, fixed, rung):
                print(f'{k} WALLED IN by {", ".join(lanes)}: its way out between the lanes asks none of them to move '
                      f'-- no lift answers it, left as laid')
                none_moved.add(k)
                return
            # (the way on the board as the lanes are routed again on it: their lane copper gone, their fanout's --
            # which stays -- still a wall; with the whole net gone, a ball took a site under the walling lane's own
            # escape on an inner layer, which no lane routed again could clear)
            drop0 = {id(o) for m in lanes for o in laid[m][1] + laid[m][2]}
            gone = copy.copy(ctx.pcb)
            gone.segments = [s for s in ctx.pcb.segments if id(s) not in drop0]
            gone.vias = [v for v in ctx.pcb.vias if id(v) not in drop0]
            # (the nearest site first, then the next ones along the ball's ways: the nearest lay a clearance off the
            # lifted lane's own tooth, which stands, and the lane routed again had no room to leave it past the via
            # -- a supply ball's pocket between two memory lanes, a third lane's tooth beneath its mouth)
            ways = rb.ball_way(gone, pad, fixed, rung, with_path=True, sites=WALL_SITES)
            if ways:
                tries += [(lanes, w_) for w_ in ways]
            else:
                why_ = f'{k} WALLED IN by {", ".join(lanes)}: no via site reached with them gone either'
        if pocket_:
            # (...AND ANOTHER PART'S PAD LEFT IN A POCKET, the via places it had before the lanes, nearest first and
            # BEFORE those ways: each with the laid singles that stand on it or on the way to it lifted -- what its
            # via place asks to move. Two capacitors between a memory bus's arrays, every layer's lanes across the
            # spot: the lanes whose copper taken away freed the ground pad left its nearest via site six millimetres
            # off, its way there past four more lanes, and none was routed again round it; the site it had stood a
            # fifth of a millimetre from its pad, under one lane on each of two layers. Asked after those ways, the
            # rail pad beside it was freed by a lane routed round a site five millimetres off, and the lane ran on
            # past a resistor pair's pads, whose net the chain then shipped open)
            near_ = []
            for w_ in rb.ball_way(before, pad, fixed, rung, with_path=True, sites=WALL_SITES) or ():
                ls_ = on_way(w_)
                if ls_:
                    near_.append((ls_, w_))
            tries = near_ + tries
        if not tries:
            left(k, pad, why_ or f'{k} WALLED IN: no via site reached', chan)
            return
        keep_s, keep_v = list(ctx.pcb.segments), list(ctx.pcb.vias)
        done_, said_, by_ = False, None, lanes
        # (...and where no site serves with the other buses' plans kept, those no lane found a way round, again without them: a pad shut in for good weighs more than lanes still to be laid)
        turns = [(n_, t_, ()) for n_, t_ in enumerate(tries)]
        while turns:
            n_way, (lanes_, ((sx, sy), home, wpts)), how_ = turns.pop(0)
            # (the WAY reserved, as the ball reaches the site: a straight line from the ball crossed the walling
            # lane's own fanout run where the way went round its end, and the lane routed again took that end and
            # walled the ball once more -- a source ball beside an Ethernet lane's tooth run)
            vline = [(a_, b_, home) for a_, b_ in zip(wpts, wpts[1:])
                     if math.hypot(b_[0] - a_[0], b_[1] - a_[1]) > 1e-6]
            drop_ = {id(o) for m in lanes_ for o in laid[m][1] + laid[m][2]}
            ctx.pcb.segments = [s for s in keep_s if id(s) not in drop_]
            ctx.pcb.vias = [v for v in keep_v if id(v) not in drop_]
            routed.difference_update(lanes_)
            got, ok_, how = again(lanes_, vline, [(sx, sy)], *how_)
            if not ok_ and not how_ and planned()[0]:
                turns.append((n_way, tries[n_way], (((True, 0.0, False),),)))
            fixed_ = rb._fixed_nets(ctx.pcb, board, whole)
            # (reached, and left a via site of its own where its first join is one via: _sites_closed; out of its
            # pocket where it is another part's pad: _pocketed; a way of its own where it is a supply pad: _ways_closed)
            freed = ok_ and not rb._caged_on(ctx.pcb, {r: [n]}, fixed_, rung, reach=rb._cage_reach(ctx.pcb, whole)) \
                and not rb._sites_closed(ctx.pcb, {r: [n]}, fixed_, rung) and not pocketed(r, n, fixed_) \
                and not rb._ways_closed(ctx.pcb, {r: [n]}, fixed_, rung)
            made = walls_elsewhere(keep_s, keep_v, lanes_) if freed else []
            if freed and not made:
                for m in lanes_:
                    laid[m] = (laid[m][0], list(got[m][0]), list(got[m][1]))
                held['lines'] += vline
                held['vias'].append((sx, sy))
                print(f'{k} WALLED IN by {", ".join(by_ or lanes_)}: '
                      + (f'{", ".join(lanes_)} on a via place it had before the lanes ' if lanes_ != by_ else '')
                      + f'lifted and routed again round its via site ({sx:.3f},{sy:.3f}) -- reached ({", ".join(how)})'
                      + (f', the {n_way + 1}. site tried' if n_way else ''))
                done_ = True
                break
            ctx.pcb.segments, ctx.pcb.vias = keep_s, keep_v
            routed.update(lanes_)
            if made:
                print(f'{k}: {", ".join(lanes_)} routed again round its via site ({sx:.3f},{sy:.3f}) reached it and '
                      f'walled {", ".join(made)} in -- not kept')
            said_ = said_ or ((f'routed again round its via site, walling {", ".join(made)} in' if made
                               else 'routed again round its via site, still walled' if ok_
                               else 'not routed again round its via site') + f' ({sx:.3f},{sy:.3f} on {home})')
        if not done_:
            left(k, pad, f'{k} WALLED IN by {", ".join(by_ or who)}: {said_}'
                 + (f', nor round the {len(tries) - 1} next' if len(tries) > 1 else ''), chan)

    # (A PLANE BALL THE LANES CUT OFF ITS POUR with no way back -- walls_made's `pour`: its piece's way to the main
    # pour, across the fewest lanes, the lanes it crosses or is short of room to routed again round it. ONCE A PIECE:
    # its other balls stand on the same piece and ask the same way)
    piece_, tried_, none_moved = {}, set(), set()
    if cut:
        view_, step_ = rb._pour_view(ctx.pcb, whole, refs)
        if view_ is not None:
            piece_ = rb.pour_cut(ctx.pcb, rb.plane_balls_of(ctx.pcb, refs, whole), view_, step_, rung)[0]
    for k, who in walls.items():
        if k in cut:
            if piece_.get(k, k) in tried_:
                continue
            tried_.add(piece_.get(k, k))
            r, n = k.split('.', 1)
            pad = next(p for p in ctx.pcb.footprints[r].pads if p.pad_number == n)
            if not cut_off(pad):
                continue                # (joined again by a remedy before it)
            same = sorted(k_ for k_ in cut if piece_.get(k_) is not None and piece_.get(k_) == piece_.get(k))
            why = parted(k, pad, 'pour')
            if why is not None:
                print(f'{k} CUT OFF ITS POUR' + (f' ({", ".join(same)})' if len(same) > 1 else '')
                      + f' by {", ".join(who) or "the lanes"}: {why} -- left as laid')
            continue
        answer(k, who)
    # THE SECOND PASS: a ball the route grid's check walls in -- the grade's own question, walls_made at its default
    # -- that the raster's selection above freed, answered the same way with its way asked as the grid asks it
    # (route_bus.ball_channel's `far` and `spare`). Selected on the raster alone, a memory's reference ball the lanes
    # closed in a pocket that reached its view's edge inside them was asked of no remedy; the grade named it walled,
    # and its net shipped open. SO IS ONE THE FIRST PASS LEFT because its way out asked no lane to move: that way ends
    # at its view's edge, and a capacitor's pad at the near end of a corridor between two lanes was left so, the
    # corridor closed at its far end; the group was laid again at a finer fab's sizes for it
    only_ = {full[m]: {id(o) for o in laid[m][1] + laid[m][2]} for m in laid if m in full}
    more = {k_: v_ for k_, v_ in rb.walls_made(before, ctx.pcb, refs, sorted(whole), [full[m] for m in laid if m in full],
                                               project=board, only=only_, pads=True).items()
            if k_ not in walls or k_ in none_moved}
    if more:
        spare = rb._grid_spare(ctx.pcb)

        def far_chan(pcb_, pad_, fixed_, rung_, soft_):
            far_ = [o for o in pcb_.nets[pad_.net_id].pads if o.component_ref != pad_.component_ref]
            return rb.ball_channel(pcb_, pad_, fixed_, rung_, soft_, far=far_ or None, spare=spare)
        for k, who in more.items():
            where_ = "past its view's edge" if k in none_moved else 'on the route grid alone'
            print(f'{k} WALLED IN {where_} -- asked again as the grid asks it')
            answer(k, who, far_chan)


def along(w, P):
    """(position along the polyline w, distance from it) of every point of P,
    and w's length."""
    w = np.asarray(w, float)
    P = np.asarray(P, float)
    if len(w) < 2 or not len(P):
        return np.zeros(len(P)), np.full(len(P), 1e9), 0.0
    seg = w[1:] - w[:-1]
    L = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate([[0], np.cumsum(L)])
    best = np.full(len(P), 1e9)
    at = np.zeros(len(P))
    for i in range(len(seg)):
        t = np.clip(((P[:, 0] - w[i, 0]) * seg[i, 0] + (P[:, 1] - w[i, 1]) * seg[i, 1])
                    / max(L[i] * L[i], 1e-12), 0, 1)
        d = np.hypot(w[i, 0] + t * seg[i, 0] - P[:, 0], w[i, 1] + t * seg[i, 1] - P[:, 1])
        m = d < best
        best[m] = d[m]
        at[m] = cum[i] + t[m] * L[i]
    return at, best, cum[-1]


class Recorder:
    """Every connect call's inputs, and the router's result and obstacle map
    for it (the split probe frontiers live in the result)."""

    def __init__(self):
        self.calls = []
        self._rno, self._connect = cn.route_net_with_obstacles, cn.connect
        cn.route_net_with_obstacles, cn.connect = self.rno, self.connect

    def rno(self, *a_, **k_):
        r_ = self._rno(*a_, **k_)
        if self.calls:
            self.calls[-1].update(rno=r_, win=a_[0],
                                  obs=a_[3] if len(a_) > 3 else k_.get('obstacles'))
        return r_

    def connect(self, pcb, net_id, a, a_layer, b, b_layer, cfg, **kw):
        self.calls.append(dict(a=a, aL=a_layer, b=b, bL=b_layer, kw=kw, cfg=cfg, nid=net_id))
        res = self._connect(pcb, net_id, a, a_layer, b, b_layer, cfg, **kw)
        self.calls[-1]['ok'] = res is not None
        return res


def probe_at(ctx, cl, x, y, R=0.35):
    """Around (x, y), in the refused call's own obstacle map: where a via or a
    track on each layer is legal, and the obstacles nearest the point."""
    obs, cfg = cl.get('obs'), cl['cfg']
    if obs is None:
        print('    probe: no obstacle map captured')
        return
    g = cfg.grid_step
    gx0, gy0, n = int(round(x / g)), int(round(y / g)), int(R / g)
    print(f'    probe ({x:.2f},{y:.2f}) +-{R} mm, step {2 * g:.3f}: V via ok, b both tracks, '
          f'F/B one layer, . none (rows = y down)')
    for dj in range(-n, n + 1, 2):
        row = ''
        for di in range(-n, n + 1, 2):
            gx, gy = gx0 + di, gy0 + dj
            v = not obs.is_via_blocked(gx, gy)
            f, b = not obs.is_blocked(gx, gy, 0), not obs.is_blocked(gx, gy, 1)
            row += 'V' if v and f and b else 'b' if f and b else 'F' if f else 'B' if b else '.'
        print('      ' + row)
    name = lambda i: (ctx.net_key(ctx.pcb.nets[i].name) if i in ctx.pcb.nets else str(i))
    win, kw, nid = cl.get('win'), cl['kw'], cl.get('nid')
    near = [(dseg(x, y, p, q) - cfg.track_width / 2, 'reserved', L[0]) for (p, q, L) in (kw.get('virtual') or [])]
    near += [(math.hypot(x - vx, y - vy) - cfg.via_size / 2, 'reserved via', '*')
             for (vx, vy) in (kw.get('virtual_vias') or [])]
    if win is not None:
        near += [(dseg(x, y, (s.start_x, s.start_y), (s.end_x, s.end_y)) - s.width / 2, f'seg {name(s.net_id)}',
                  s.layer[0]) for s in win.segments if s.net_id not in (nid, cn.VIRTUAL_NET)]
        near += [(math.hypot(x - v.x, y - v.y) - v.size / 2, f'via {name(v.net_id)}', '*')
                 for v in win.vias if v.net_id not in (nid, cn.VIRTUAL_NET)]
        for fp in win.footprints.values():
            for pd in fp.pads:
                d_ = math.hypot(x - pd.global_x, y - pd.global_y) - max(pd.size_x, pd.size_y) / 2
                if pd.net_id != nid and d_ < 0.6:
                    near.append((d_, f'pad {fp.reference}.{pd.pad_number} {name(pd.net_id)}',
                                 ''.join(L[0] for L in pd.layers if L.endswith('.Cu'))[:2]))
    near.sort()
    print('    nearest obstacles (to their copper edge): '
          + ', '.join(f'{d_:.3f} {w} {L}' for d_, w, L in near[:8]))


def render(ctx, c, nm, cl, segs_nm, vias_nm, out, box=None):
    from route_render import BoardRenderer
    from kicad_parser import Segment as _S
    kw, cfg = cl['kw'], cl['cfg']
    w = list(c.lane_xy.get(nm) or [])
    P = w + [cl['a'], cl['b']]
    x0, y0, x1, y1 = box or (min(p[0] for p in P) - 1.0, min(p[1] for p in P) - 1.0,
                             max(p[0] for p in P) + 1.0, max(p[1] for p in P) + 1.0)
    band = kw.get('band')
    G = 0.05 if (x1 - x0) > 6 else 0.025
    xs, ys = np.arange(x0, x1, G), np.arange(y0, y1, G)
    ok = ({L: np.asarray(band(xs, ys, L), dtype=bool) for L in ('F.Cu', 'B.Cu')}
          if callable(band) else None)
    g = cfg.grid_step
    dot = lambda x, y, w_=0.035: _S(x, y, x + 0.001, y, w_, 'F.Cu', 0)

    def ov(d, rr):
        if ok is not None:
            both = ok['F.Cu'] & ok['B.Cu']
            for L, col in (('F.Cu', (0, 120, 50)), ('B.Cu', (130, 30, 130))):
                bi, bj = np.nonzero(ok[L] & ~both)
                rr._draw_segments(d, [dot(xs[i], ys[j]) for i, j in zip(bi, bj)], color=col)
            bi, bj = np.nonzero(both)
            rr._draw_segments(d, [dot(xs[i], ys[j]) for i, j in zip(bi, bj)], color=(70, 90, 140))
        virt = kw.get('virtual') or []
        if box:
            bw = cfg.track_width + 2 * cfg.clearance
            for L, col in (('F.Cu', (90, 80, 10)), ('B.Cu', (100, 50, 10))):
                rr._draw_segments(d, [_S(p[0], p[1], q[0], q[1], bw, L, 0) for (p, q, L_) in virt if L_ == L],
                                  color=col)
        for L, col in (('F.Cu', (230, 200, 0)), ('B.Cu', (255, 120, 0))):
            rr._draw_segments(d, [_S(p[0], p[1], q[0], q[1], 0.04, L, 0) for (p, q, L_) in virt if L_ == L],
                              color=col)
        for (vx, vy) in (kw.get('virtual_vias') or []):
            ring = [(vx + 0.2 * math.cos(2 * math.pi * k / 12), vy + 0.2 * math.sin(2 * math.pi * k / 12))
                    for k in range(13)]
            rr._draw_segments(d, [_S(p[0], p[1], q[0], q[1], 0.03, 'F.Cu', 0) for p, q in zip(ring, ring[1:])],
                              color=(255, 120, 0))
        rr._draw_segments(d, [_S(p[0], p[1], q[0], q[1], 0.03, 'F.Cu', 0) for p, q in zip(w, w[1:])],
                          color=(255, 255, 255))
        rno = cl.get('rno') or {}
        for key_, col in (('blocked_cells_forward', (0, 255, 255)), ('blocked_cells_backward', (255, 110, 200))):
            rr._draw_segments(d, [dot(cc[0] * g, cc[1] * g, 0.03) for cc in list(rno.get(key_) or [])[:20000]],
                              color=col)
        for L, col in (('F.Cu', (255, 60, 60)), ('B.Cu', (60, 220, 255))):
            rr._draw_segments(d, [_S(s.start_x, s.start_y, s.end_x, s.end_y, max(s.width, 0.08), s.layer, 0)
                                  for s in segs_nm if s.layer == L], color=col)
        for v in vias_nm:
            rr._draw_segments(d, [_S(v.x - 0.08, v.y, v.x + 0.08, v.y, 0.2, 'F.Cu', 0)], color=(255, 255, 255))
        for p, col in ((cl['a'], (255, 80, 80)), (cl['b'], (80, 160, 255))):
            rr._draw_segments(d, [_S(p[0] - 0.07, p[1], p[0] + 0.07, p[1], 0.14, 'F.Cu', 0)], color=col)
    nid = ctx.byname[nm][0]
    r = BoardRenderer(ctx.pcb, size=1500, supersample=2, show_zones=False, view=(x0, y0, x1, y1), layer_alpha=90)
    img = r.frame(segments=[s for s in ctx.pcb.segments if s.net_id != nid
                            and x0 - 1 < s.start_x < x1 + 1 and y0 - 1 < s.start_y < y1 + 1],
                  vias=[v for v in ctx.pcb.vias if v.net_id != nid and x0 < v.x < x1 and y0 < v.y < y1],
                  overlays=[ov], label=f'{nm}: band F green B magenta both blue | plan white | reserved F yellow '
                                       f'B orange, vias rings | lane F red B cyan | frontier fwd cyan bwd pink')
    img.save(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('only', help='the lanes to route (N1,N2,..) or all')
    ap.add_argument('--board', required=True)
    ap.add_argument('--nets', required=True, help='the bench nets: N1,N2,.. or @FILE')
    ap.add_argument('--dest', required=True, help="the destination part's reference (several, 'U4+U3': one source, "
                                                  "several ends -- the trunk's first)")
    ap.add_argument('--mode', choices=('alone', 'seq'), default='alone')
    ap.add_argument('--png', default='', help='a directory: one render per lane')
    ap.add_argument('--probe', default='', help="X,Y;X,Y;.. or 'stops'")
    ap.add_argument('--box', default='', help='X0,Y0,X1,Y1: the render view')
    ap.add_argument('--viacheck', action='store_true')
    ap.add_argument('--plan', required=True, help='the whole-route plan (JSON) to route')
    ap.add_argument('--write', default='', help='the board the run leaves (.kicad_pcb)')
    a = ap.parse_args(argv)
    for k in ('board', 'plan', 'write', 'png'):          # whole_ctx works from awx/: every path absolute first
        if getattr(a, k):
            setattr(a, k, os.path.abspath(getattr(a, k)))
    if a.nets.startswith('@'):
        a.nets = '@' + os.path.abspath(a.nets[1:])
    box = tuple(map(float, a.box.split(','))) if a.box else None
    # the bench as the braid's setup reads it, the plan's lanes in the whole route's own frame (whole_ctx.lanes),
    # routed pairs first, then the singles, each set in the berths' order round the destination
    import whole_ctx
    geo = json.load(open(a.plan))
    ctx, _groups = whole_ctx.bench_with(a.board, read_nets(a.nets), a.dest)
    logs = []
    lanes_ = whole_ctx.lanes(ctx, a.dest, geo, logs.append)
    corridors = [lanes_]
    prs_ = getattr(ctx, 'pairs', {}) or {}
    order = ([(lanes_, nm) for nm in lanes_.order if nm in prs_ and nm in geo['lanes']]
             + [(lanes_, nm) for nm in lanes_.order if nm not in prs_ and nm in geo['lanes']])
    print(f'installed {os.path.basename(a.plan)}: {len(geo["lanes"])} lanes, {len(geo["vias"])} vias')
    base_s, base_v = list(ctx.base_segments), list(ctx.base_vias)
    ctx.pcb.segments, ctx.pcb.vias = list(base_s), list(base_v)
    chosen = [p for p in order if a.only == 'all' or p[1] in a.only.split(',')]
    miss = set(a.only.split(',')) - {nm for _c, nm in chosen} - {'all'}
    if miss:
        print('not planned:', sorted(miss))
    rec = Recorder()
    if a.png:
        os.makedirs(a.png, exist_ok=True)
    routed = set()
    n_ok = n_free = v_tot = v_plan = 0
    errors = []                 # lanes whose routing RAISED: a crash, not a routing result
    laid = {}                   # (a plan's singles, seq: each laid lane's corridor and copper -- lift_walls')
    print(f'{a.mode}: {len(chosen)} lane(s)')
    # (a whole-route PLAN: every lane in its own band first -- a pair by its band rungs alone -- and a pair refused there
    # tried in a WIDER band, then FREE of the plan, only after them, round what they laid. Free in its turn, ahead of the
    # singles, a pair took the room the plan gave them: zynq LVDS round 3 with RX_D4's dive laid, RX_D1 routed free
    # 2.8 mm off its line, DATA_CLK and RX_D5 free after it, and 9 singles refused -- 13/24 in band where 22/23 were)
    work = [(c, nm, False) for (c, nm) in chosen]
    wi = 0
    while wi < len(work):
        c, nm, free_ok = work[wi]
        wi += 1
        if a.mode == 'alone':
            ctx.pcb.segments, ctx.pcb.vias = list(base_s), list(base_v)
            routed = set()
        k0 = len(rec.calls)
        how_ = 'IN BAND ok  '
        n_s, n_v = len(ctx.pcb.segments), len(ctx.pcb.vias)
        try:
            if nm in getattr(ctx, 'pairs', {}):
                # a pair routes FIRST by the braid's own pair step: its ends own
                # the fan-in
                n_log = len(logs)
                quiet = (contextlib.nullcontext() if awx_settings.get('BRAID_PAIR_DEBUG')
                         else contextlib.redirect_stdout(io.StringIO()))
                with quiet:
                    # (a pair tried after the others: its band WIDENED too, a pair pitch and two -- round what they
                    # laid, as the free rungs are)
                    done_ = bd._route_pairs_planned_in_order(
                        ctx, corridors, logs.append, [nm], free=free_ok,
                        slacks=(sorted(set(bd.pair_slacks()) | {bd.PP, 2 * bd.PP}) if free_ok else None))
                how_ = 'IN BAND ok  '
                for l_ in logs[n_log:]:
                    if ('pair ' + nm) in l_:
                        print('    ' + l_.strip()[:200])
                        if 'routed FIRST' in l_ and 'planned band' not in l_:
                            how_ = 'FREE        '            # a pair off its band: the pair step's own rung
                res = done_.get(nm)
                if res is None and not free_ok:
                    del ctx.pcb.segments[n_s:]
                    del ctx.pcb.vias[n_v:]
                    work.append((c, nm, True))
                    print(f'{nm:7s} pair refused in its band -- tried wider, then free, after the lanes in theirs')
                    continue
                if res is not None:
                    del ctx.pcb.segments[n_s:]
                    del ctx.pcb.vias[n_v:]
                    ctx.pcb.segments.extend(res[0])
                    ctx.pcb.vias.extend(res[1])
            else:
                unrouted = [om for om in c.members if om != nm and om not in routed]
                res = c.route_lane(nm, c.virtual_of(unrouted), c.virtual_vias_of(unrouted))
        except Exception as ex:
            res = None
            errors.append(nm)
            print(f'{nm:7s} ERROR {type(ex).__name__}: {ex}')
        calls = rec.calls[k0:]
        kind = ('pair' if nm in getattr(ctx, 'pairs', {})
                else 'swim' if c.sched_cur.page.get(nm) is None else 'page')
        exp = max(0, len(c.layer_profile(nm)) - 1) * (2 if kind == 'pair' else 1)   # a pair's change: a via per leg
        w = list(c.lane_xy.get(nm) or [])
        Lp = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(w, w[1:]))
        if res is not None:
            segs_nm, vias_nm = res
            routed.add(nm)
            n_ok += how_.startswith('IN BAND')
            n_free += not how_.startswith('IN BAND')
            v_tot += len(vias_nm)
            v_plan += exp
            Lr = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs_nm)
            if kind == 'pair':
                Lr /= 2                     # per leg, as the plan's line is
            pts = []
            for s in segs_nm:
                n = max(1, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.05))
                pts += [(s.start_x + (s.end_x - s.start_x) * t / n, s.start_y + (s.end_y - s.start_y) * t / n)
                        for t in range(n + 1)]
            _at, dd, _L = along(w, pts)
            print(f'{nm:7s} {kind:4s} {how_} vias {len(vias_nm)} (plan {exp})  len {Lr:5.1f} '
                  f'(plan {Lp:5.1f})  off-plan max {dd.max():.2f} mm, within 0.3: {100 * (dd < 0.3).mean():3.0f}%  '
                  f'calls {len(calls)}')
            if a.viacheck and calls:
                kw_, cfg_ = calls[-1]['kw'], calls[-1]['cfg']
                for v in vias_nm:
                    near = sorted((dseg(v.x, v.y, p, q), L[0]) for (p, q, L) in (kw_.get('virtual') or []))[:3]
                    vv = sorted(math.hypot(v.x - x, v.y - y) for (x, y) in (kw_.get('virtual_vias') or []))[:1]
                    print(f'    via ({v.x:.3f},{v.y:.3f}): nearest reserved lines '
                          f'{[(round(d, 3), L) for d, L in near]} (need >= '
                          f'{v.size / 2 + cfg_.clearance + cfg_.track_width / 2:.3f}); reserved via '
                          f'{[round(d, 3) for d in vv]}')
        else:
            del ctx.pcb.segments[n_s:]
            del ctx.pcb.vias[n_v:]
            segs_nm, vias_nm = [], []
            line = f'{nm:7s} {kind:4s} REFUSED      (plan {exp} vias, {Lp:5.1f} mm)  calls {len(calls)}'
            cl = calls[-1] if calls else None
            if cl and cl.get('rno'):
                rno, g = cl['rno'], cl['cfg'].grid_step
                parts = []
                for lab, key_, itk in (('fwd', 'blocked_cells_forward', 'iterations_forward'),
                                       ('bwd', 'blocked_cells_backward', 'iterations_backward')):
                    cells = list(rno.get(key_) or [])
                    if cells:
                        sv, _d, _Lw = along(w or [cl['a'], cl['b']], [(cc[0] * g, cc[1] * g) for cc in cells])
                        k_ = int(np.argmax(sv)) if lab == 'fwd' else int(np.argmin(sv))
                        stop = (cells[k_][0] * g, cells[k_][1] * g)
                        cl.setdefault('stops', []).append(stop)
                        parts.append(f'{lab} {rno.get(itk)} it, s {sv.min():.1f}..{sv.max():.1f} '
                                     f'(stops at {stop[0]:.2f},{stop[1]:.2f})')
                    else:
                        parts.append(f'{lab} {rno.get(itk)} it')
                line += f'  [probe {cl["cfg"].max_probe_iterations}: ' + ' | '.join(parts) + ']'
            print(line)
            if a.probe and cl:
                pts_ = (cl.get('stops', []) if a.probe == 'stops'
                        else [tuple(map(float, pt.split(','))) for pt in a.probe.split(';')])
                for pt in pts_:
                    probe_at(ctx, cl, *pt)
        if a.png and calls:
            render(ctx, c, nm, calls[-1], segs_nm, vias_nm, os.path.join(a.png, f'{nm}.png'), box)
        if a.mode == 'seq' and kind != 'pair' and res is not None:
            laid[nm] = (c, list(segs_nm), list(vias_nm))
    if a.mode == 'seq' and laid:
        lift_walls(ctx, laid, routed, a.board, read_nets(a.nets), a.dest, base_s, base_v)
    print(f'SUMMARY {a.mode}: {n_ok}/{len(chosen)} in band' + (f' (+{n_free} free)' if n_free else '')
          + f', {v_tot} vias (plan {v_plan} for those)' + (f'; {len(errors)} ERROR(S): {errors}' if errors else ''))
    if a.write:
        write(ctx, a.board, a.write, base_s, base_v)
    if errors:
        sys.exit(1)


def write(ctx, board, out, base_s, base_v):
    """the bench plus every segment and via the run added, its project stamped at the routed floor"""
    from kicad_writer import add_tracks_and_vias_to_pcb
    from fix_kicad_drc_settings import fix_project_for_output
    cfg = ctx.cfg
    old_s, old_v = set(map(id, base_s)), set(map(id, base_v))
    segs = [s_ for s_ in ctx.pcb.segments if id(s_) not in old_s]
    vias = [v_ for v_ in ctx.pcb.vias if id(v_) not in old_v]
    # the copper back in the board's own frame: the braid's setup turns a board of the other
    # chirality over (ctx.M maps a point of the turned board back, and the layers swap), and every lane here was laid
    # on the turned board -- written as laid, it lands mirrored (K15's own fanout: four nets open, a lane over a pad)
    M, OL = of_the_board(ctx)
    add_tracks_and_vias_to_pcb(board, out,
                               [dict(start=M(s_.start_x, s_.start_y), end=M(s_.end_x, s_.end_y), width=s_.width,
                                     layer=OL(s_.layer), net_id=s_.net_id) for s_ in segs],
                               # (every via a lane lays is a THROUGH via: written F.Cu to B.Cu whatever layers it
                               # joins -- KiCad's via names its span's two ends, and one written with every routing
                               # layer was a barrel kicad_parser, and so every check here, could not read)
                               [dict(x=M(v_.x, v_.y)[0], y=M(v_.x, v_.y)[1], size=v_.size, drill=v_.drill,
                                     layers=['F.Cu', 'B.Cu'], net_id=v_.net_id) for v_ in vias],
                               net_id_to_name={i: n.name for i, n in ctx.pcb.nets.items()})
    from copy_board import copy_siblings
    copy_siblings(board, out)           # (the project and the .kicad_dru's per-layer rules with it)
    import route_bus
    if not route_bus.keeps_board_rules():           # (fanout_from_plan.copy_pro)
        fix_project_for_output(out, board, clearance=cfg.clearance, track_width=cfg.track_width,
                               via_diameter=cfg.via_size, via_drill=cfg.via_drill, verbose=False)
    # (a via laid in a pad or a paste opening declares Type VII, as the fanout's do (#962): a lane's
    # change right at its tooth stood 0.15 mm into its own ball's paste opening on the zynq LVDS bus, and check_drc
    # graded the board's only violation, via-in-paste)
    import ship_vias
    ship_vias.stamp(out, 'route_lanes', print)
    print(f'wrote {out}: {len(segs)} segment(s), {len(vias)} via(s) added, routed at clearance {cfg.clearance}')


if __name__ == '__main__':
    main()
