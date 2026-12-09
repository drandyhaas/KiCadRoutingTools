"""relayer.py -- a lane's via ends moved onto the layers its plan gives them (whole_route, more routing layers than two).

A VIA END (whole_solve) is an end whose stub carries a via inside its array -- a dog-bone's, a via in its pad -- and
runs its last stretch, from that via out to the array's edge, on whichever routing layer the solve chose for the lane
there. The board's stub was laid on the layer the fanout chose; this moves that stretch onto the solve's, as it lies:
the stub's segments from its end back to the via, on the stub's layer, stripped and laid again on the other -- the
same path, no engine call. A stub whose run reaches no via is left as it is, and named. A via left with its net's
copper on one layer -- a run moved onto the layer of the neck or pad it leaves (F.Cu) -- serves nothing, and goes.

  python3 relayer.py BOARD OUT NET:X,Y:FROM:TO ...      (a move: the net, its stub's end, the layer it is on, the one)

Writes OUT with the board's siblings (its project, the fanout's plan sidecar) beside it."""
import contextlib
import io
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import pairs as _pairs  # noqa: E402

TOL = 1e-3                  # a stub's end, a segment's end and a via's centre: one point within this (mm)
SLACK = 0.01                # (clashes) on the layer a run is laid on, under the rule by more than this: the fanout's
                            # own grid lays a hair under it. On any other layer the rule is KiCad's (clashes)


def barrels(pcb, nid, vias=None):
    """net `nid`'s BARRELS, what joins its copper on every layer where it stands: its vias (`vias`, else the board's)
    and its plated through-hole PINS (a pin header's) -- each a thing with x, y and size, a pin's its pad's lesser
    side. A lane leaves a pin on any layer as it leaves a via: a stub that runs back to one is a via end's run"""
    import types
    from kicad_parser import pad_is_plated_through
    out = [v for v in (pcb.vias if vias is None else vias) if v.net_id == nid]
    net = (getattr(pcb, 'nets', None) or {}).get(nid)        # (a board with no net table: its vias alone)
    for p in (net.pads if net is not None else ()):
        if pad_is_plated_through(p):
            out.append(types.SimpleNamespace(x=p.global_x, y=p.global_y, size=min(p.size_x, p.size_y), net_id=nid,
                                             pin=p))
    return out


def run_to_via(pcb, nid, end_pt, layer, with_via=False):
    """the segments of net `nid` on `layer` from `end_pt` back along the stub to the first of its barrels (its vias,
    its through-hole pins: barrels) -- a chain through their shared ends, each step one segment on -- or None where the
    chain forks or ends short of one (`with_via`: (the segments, the barrel), or None). A SURFACE PAD of the net on
    `layer` ends the chain short too: the stub has reached the pad it serves, and the copper that leaves the pad on
    the far side is the pad's own -- its neck to a via that ties it to another pad of the net -- not this end's run.
    Read through the pad, that via made the end a via end: the solve chose it an inner layer, the relayer moved the
    stub AND the neck onto it, and the pad was left with no copper on its own layer -- the lane laid end to end in
    its band, the net open"""
    from kicad_parser import pad_is_plated_through
    segs = [s for s in pcb.segments if s.net_id == nid and s.layer == layer]
    # (a via reached anywhere in its copper: a via in a pad is clamped off the stub's line -- the zynq's U5, 25 um)
    vias = barrels(pcb, nid)
    net = (getattr(pcb, 'nets', None) or {}).get(nid)        # (a board with no net table: no pad to end at)
    pads = [p for p in (net.pads if net is not None else ()) if layer in p.layers and not pad_is_plated_through(p)]
    near = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1]) < TOL
    out, cur, used = [], (float(end_pt[0]), float(end_pt[1])), set()
    for _ in range(len(segs) + 1):
        at = [v for v in vias if math.hypot(cur[0] - v.x, cur[1] - v.y) < v.size / 2]
        if at:
            return ((out, at[0]) if out else None) if with_via else (out or None)
        if any(_pairs.in_pad(cur[0], cur[1], p) for p in pads):
            return None
        nxt = [s for s in segs if id(s) not in used
               and (near((s.start_x, s.start_y), cur) or near((s.end_x, s.end_y), cur))]
        if len(nxt) != 1:
            return None
        s = nxt[0]
        used.add(id(s))
        out.append(s)
        cur = (s.end_x, s.end_y) if near((s.start_x, s.start_y), cur) else (s.start_x, s.start_y)
    return None


# ---- the distance between segments, arrays of them at a time (clashes')
def _pt_seg_d2(P, S0, S1):
    """Squared distance from each point of P (n, 2) to each segment
    S0->S1 (m, 2): (n, m)."""
    dx = S1[:, 0] - S0[:, 0]
    dy = S1[:, 1] - S0[:, 1]
    ll = np.maximum(dx * dx + dy * dy, 1e-12)
    px = P[:, None, 0] - S0[None, :, 0]
    py = P[:, None, 1] - S0[None, :, 1]
    t = np.clip((px * dx[None] + py * dy[None]) / ll[None], 0.0, 1.0)
    ex = px - t * dx[None]
    ey = py - t * dy[None]
    return ex * ex + ey * ey


def _orient(P, Q, R):
    return ((Q[..., 0] - P[..., 0]) * (R[..., 1] - P[..., 1])
            - (Q[..., 1] - P[..., 1]) * (R[..., 0] - P[..., 0]))


def seg_seg_dist(A0, A1, B0, B1):
    """Distance between each segment A0->A1 (n, 2) and each B0->B1
    (m, 2): (n, m); 0 where they cross."""
    if not len(A0) or not len(B0):
        return np.zeros((len(A0), len(B0)))
    d2 = np.minimum(np.minimum(_pt_seg_d2(A0, B0, B1), _pt_seg_d2(A1, B0, B1)),
                    np.minimum(_pt_seg_d2(B0, A0, A1).T, _pt_seg_d2(B1, A0, A1).T))
    a0, a1 = A0[:, None, :], A1[:, None, :]
    b0, b1 = B0[None, :, :], B1[None, :, :]
    o1 = _orient(a0, a1, b0)
    o2 = _orient(a0, a1, b1)
    o3 = _orient(b0, b1, a0)
    o4 = _orient(b0, b1, a1)
    x = (o1 * o2 < 0) & (o3 * o4 < 0)
    return np.sqrt(np.where(x, 0.0, d2))


def _pad_polys(p):
    """a custom pad's copper outlines on the board (check_drc grades such a pad by them, not its anchor's size)"""
    return [q for q in (getattr(p, 'polygons', None) or ()) if len(q) >= 3]


def _in_polys(P, polys):
    """whether each point of P (n, 2) stands inside one of the outlines `polys` (even-odd, each on its own)"""
    out = np.zeros(len(P), bool)
    x, y = P[:, 0], P[:, 1]
    for q in polys:
        Q = np.asarray(q, float)
        Q1 = np.roll(Q, -1, axis=0)
        xi, yi, xj, yj = Q[:, 0][None], Q[:, 1][None], Q1[:, 0][None], Q1[:, 1][None]
        cross = ((yi > y[:, None]) != (yj > y[:, None])) & \
            (x[:, None] < (xj - xi) * (y[:, None] - yi) / np.where(yj == yi, 1e-12, yj - yi) + xi)
        out |= (cross.sum(axis=1) % 2) == 1
    return out


def clashes(pcb, runs, layers, clear, why=None):
    """what a via end's run would stand beside on another layer. `runs` {key: (its nets' ids, its segments)} -- each
    end's runs to its vias (run_to_via), a pair's both legs. Returns (ban {key: the layers whose copper -- another net's
    segment outside every run, or its pad there -- comes within the rule, `clear` past both half widths, of the run},
    sep [(key, key): two runs within the rule of each other, so on different layers wherever they end]). Each run
    segment is held off every net's copper but its own -- a pair's partner leg's too: its ball on the surface, where
    the run moved was the relayer's, shorted the zynq LVDS bus's TX_D5_P onto TX_D5_N's ball, U1.Y14. `why`, a dict:
    filled with {(key, layer): the copper that bans it -- 'segment NET' or 'pad REF.PAD NET', the first found}.
    THE RULE ON A LAYER THE RUN IS MOVED TO IS THE RULE ITSELF, to KiCad's own tolerance: SLACK (the fanout's grid a
    hair under) holds only on the layer a run is laid on, beside the copper the fanout laid it against, and between two
    runs laid on one layer. Moved, a run keeps its path and the copper beside it is another layer's, which nothing drew
    it to: a run moved onto the back with SLACK stood 0.0819 from a capacitor's pad there, 0.09 asked, and KiCad's DRC
    failed it"""
    from net_queries import KICAD_DRC_EPSILON_MM
    home = {k: {s.layer for s in segs} for k, (_n, segs) in runs.items()}
    slack = lambda k, L: SLACK if L in home[k] else KICAD_DRC_EPSILON_MM     # noqa: E731
    moving = {id(s) for _nids, segs in runs.values() for s in segs}
    arr = lambda segs: (np.array([(s.start_x, s.start_y) for s in segs], float).reshape(-1, 2),
                        np.array([(s.end_x, s.end_y) for s in segs], float).reshape(-1, 2),
                        np.array([s.width / 2 for s in segs], float))
    R = {k: arr(segs) for k, (_n, segs) in runs.items()}
    RN = {k: np.array([s.net_id for s in segs]) for k, (_n, segs) in runs.items()}
    ban, sep = {}, []
    # (each run's box, and the widest half track on it: the copper of the layer is asked only where it comes within
    # the rule of that box -- a segment or a pad farther off on either axis is farther than the rule from every
    # segment of the run, so the answers, and the first copper `why` names, are the ones asking all of it gives.
    # Asked of all of it, a bus's measures before its search spent most of their time here, every run against every
    # segment and pad of the bus's whole board)
    RB = {k: (min(a0[:, 0].min(), a1[:, 0].min()), min(a0[:, 1].min(), a1[:, 1].min()),
              max(a0[:, 0].max(), a1[:, 0].max()), max(a0[:, 1].max(), a1[:, 1].max()), ah.max())
          for k, (a0, a1, ah) in R.items() if len(ah)}
    for L in layers:
        fixed = [s for s in pcb.segments if s.layer == L and id(s) not in moving]
        # (a pad on the layer: its rectangle's four sides, its copper inside them -- a run's end inside one is in it)
        pads = [p for fp in pcb.footprints.values() for p in fp.pads
                if (L in p.layers or '*.Cu' in p.layers) and p.pad_type != 'np_thru_hole']
        F0, F1, FH = arr(fixed)
        FN = np.array([s.net_id for s in fixed])
        FB = (np.minimum(F0[:, 0], F1[:, 0]), np.minimum(F0[:, 1], F1[:, 1]),
              np.maximum(F0[:, 0], F1[:, 0]), np.maximum(F0[:, 1], F1[:, 1]))
        # (a pad's reach from its centre: its half diagonal, whatever its tilt -- a custom pad's, its outlines')
        PX = np.array([p.global_x for p in pads], float)
        PY = np.array([p.global_y for p in pads], float)
        PR = np.array([max([math.hypot(p.size_x / 2, p.size_y / 2)]
                           + [math.hypot(x_ - p.global_x, y_ - p.global_y) for q in _pad_polys(p) for x_, y_ in q])
                       for p in pads], float)
        for k, (nids, _segs) in runs.items():
            a0, a1, ah = R[k]
            an = RN[k]
            sl_ = slack(k, L)
            if k in RB:
                x0_, y0_, x1_, y1_, hm_ = RB[k]
                gap_ = hm_ + FH + clear + 1e-6
                near_ = (FB[0] <= x1_ + gap_) & (FB[2] >= x0_ - gap_) & (FB[1] <= y1_ + gap_) & (FB[3] >= y0_ - gap_)
                gp_ = hm_ + clear + PR + 1e-6
                pnear_ = (PX >= x0_ - gp_) & (PX <= x1_ + gp_) & (PY >= y0_ - gp_) & (PY <= y1_ + gp_)
            else:
                near_ = np.ones(len(fixed), bool)
                pnear_ = np.ones(len(pads), bool)
            if len(nids) == 1:
                near_ &= ~np.isin(FN, list(nids)) if len(FN) else near_
            ix_ = np.nonzero(near_)[0]
            oth = [fixed[i_] for i_ in ix_]
            b0, b1, bh = F0[ix_], F1[ix_], FH[ix_]
            foreign = an[:, None] != np.array([s.net_id for s in oth])[None, :]
            close_ = ((seg_seg_dist(a0, a1, b0, b1) < ah[:, None] + bh[None, :] + clear - sl_) & foreign) \
                if len(oth) else None
            hit = close_ is not None and bool(close_.any())
            if hit and why is not None:
                i_, j_ = (int(v_) for v_ in np.argwhere(close_)[0])
                o_ = oth[j_]
                g_ = float(seg_seg_dist(a0[i_:i_ + 1], a1[i_:i_ + 1], b0[j_:j_ + 1], b1[j_:j_ + 1])[0][0])
                why[(k, L)] = (f'segment {getattr(pcb.nets.get(o_.net_id), "name", None) or o_.net_id} '
                               f'({o_.start_x:.2f},{o_.start_y:.2f})-({o_.end_x:.2f},{o_.end_y:.2f}) w {o_.width:.3f}; '
                               f'run ({a0[i_][0]:.2f},{a0[i_][1]:.2f})-({a1[i_][0]:.2f},{a1[i_][1]:.2f}); centre gap '
                               f'{g_:.3f} < {ah[i_] + bh[j_] + clear - sl_:.3f}')
            for p, pn_ in zip(pads, pnear_):
                if hit:
                    break
                if not pn_:
                    continue
                own = an == p.net_id
                if own.all():
                    continue
                # (the pad's COPPER as check_drc grades it: a custom pad's outlines, else its rectangle with its
                # corners rounded (pairs.pad_corner_radius) -- the run read against the rectangle the corners leave,
                # that radius off it. Read as its square box, a round ball's corner stood 0.05 mm nearer a run than
                # its copper, which the rule itself on a layer moved to refuses)
                polys = _pad_polys(p)
                if polys:
                    e0 = np.array([q[i] for q in polys for i in range(len(q))], float)
                    e1 = np.array([q[(i + 1) % len(q)] for q in polys for i in range(len(q))], float)
                    r0, r1, cr = a0, a1, 0.0
                    inside = (_in_polys(r0, polys) & ~own).any()
                else:
                    # (the run in the pad's own frame, where its copper is axis-aligned: read on the board's axes, a
                    # 0402 turned 45 degrees stood 0.1 mm short of its corners, and a dog-bone's run moved onto its
                    # layer 0.053 mm off it, 0.1 asked)
                    hx, hy, t_ = p.size_x / 2, p.size_y / 2, _pairs.pad_tilt(p)
                    cr = min(_pairs.pad_corner_radius(p), hx, hy)
                    r0 = np.stack(_pairs.into_pad(a0[:, 0] - p.global_x, a0[:, 1] - p.global_y, t_), axis=1)
                    r1 = np.stack(_pairs.into_pad(a1[:, 0] - p.global_x, a1[:, 1] - p.global_y, t_), axis=1)
                    c = [(-hx + cr, -hy + cr), (hx - cr, -hy + cr), (hx - cr, hy - cr), (-hx + cr, hy - cr)]
                    e0, e1 = np.array(c, float), np.array(c[1:] + c[:1], float)
                    inside = ((_pairs.pad_distance(r0[:, 0], r0[:, 1], hx, hy, cr) <= 0) & ~own).any()
                hit = bool(inside or ((seg_seg_dist(r0, r1, e0, e1) - cr < ah[:, None] + clear - sl_).any(axis=1)
                                      & ~own).any())
                if hit and why is not None:
                    why[(k, L)] = (f'pad {p.component_ref}.{p.pad_number} {p.net_name or ""}'.rstrip()
                                   + f' at ({p.global_x:.2f},{p.global_y:.2f}) {p.size_x:.2f}x{p.size_y:.2f}'
                                   + ('; the run ends inside it' if inside else ''))
            if hit:
                ban.setdefault(k, set()).add(L)
    ks = sorted(runs)
    for i, k1 in enumerate(ks):
        for k2 in ks[i + 1:]:
            if runs[k1][0] & runs[k2][0]:
                continue
            (a0, a1, ah), (b0, b1, bh) = R[k1], R[k2]
            # (two runs laid on one layer stand as the fanout laid them; laid on two, wherever they meet is a layer
            # one of them moved to)
            sl_ = SLACK if home[k1] & home[k2] else KICAD_DRC_EPSILON_MM
            if (seg_seg_dist(a0, a1, b0, b1) < ah[:, None] + bh[None, :] + clear - sl_).any():
                sep.append((k1, k2))
    return ban, sep


def relayer(board, out, moves, log=print, stays=()):
    """`moves` [(net, its stub's end, the layer the stub is on, the layer to move it to[, group])] on `board`, written to
    `out` with its siblings. A GROUP (a pair end's legs, one key) moves whole or not at all: one leg moved alone leaves
    the pair on two layers there, which no coupled route launches from. `stays` [(net, its stub's end, its layer)]: the
    ends the plan LEAVES on the layer they stand on -- nothing of theirs moves, but one standing on its via, planned on
    its neck's own layer, has a via that joins nothing all the same (a dog-bone's at its stub's end, the lane arriving
    on the pad's layer), and it goes as a moved run's does. Returns (the nets moved, the nets left -- no run to a via,
    or a leg of a group one of whose legs has none)"""
    from kicad_parser import parse_kicad_pcb
    from kicad_writer import remove_segments_from_content, add_tracks_and_vias_to_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    from coherent_nets import by_key
    byname = {k: i for k, (i, n) in by_key(pcb).items() if n.name}
    strip, add, moved, left, at_via = [], [], [], [], []

    def got_of(m_):
        # the run to move, and its via -- or, an end standing ON its via (no run: the lane leaves the barrel on any
        # layer), no run and that via: the end's layer moves all the same (whole_solve's via end)
        nid = byname.get(m_[0])
        if nid is None:
            return None
        g_ = run_to_via(pcb, nid, m_[1], m_[2], with_via=True)
        if g_:
            return g_
        on = [v for v in pcb.vias if v.net_id == nid and math.hypot(v.x - m_[1][0], v.y - m_[1][1]) < v.size / 2]
        return ([], on[0]) if on else None
    gots = [got_of(m_) for m_ in moves]
    grp = lambda m_: m_[4] if len(m_) > 4 else None
    bad = {grp(m_) for m_, g in zip(moves, gots) if not g and grp(m_) is not None}
    for m_, got in zip(moves, gots):
        nm, pt, L0, L1 = m_[:4]
        nid = byname.get(nm)
        if not got or (grp(m_) is not None and grp(m_) in bad):
            left.append(nm)
            continue
        run, via = got
        at_via.append((nid, via, L1))
        strip += run
        add += [dict(start=(s.start_x, s.start_y), end=(s.end_x, s.end_y), width=s.width, layer=L1, net_id=s.net_id)
                for s in run]
        moved.append(nm)
    for nm, pt, L in stays:
        nid = byname.get(nm)
        on = [v for v in pcb.vias if v.net_id == nid and math.hypot(v.x - pt[0], v.y - pt[1]) < v.size / 2]
        if nid is not None and on:
            at_via.append((nid, on[0], L))
    n2n = {i: n.name for i, n in pcb.nets.items()}
    content, n_cut = remove_segments_from_content(open(board, encoding='utf-8').read(), strip, n2n)
    if n_cut != len(strip):
        raise SystemExit(f'relayer: {n_cut} of {len(strip)} stub segments found in {board} to move')
    # (a via whose net's copper there -- the segments ending in it, the moved run among them, and a pad it stands in
    # -- is all on one layer joins nothing: the run moved onto its neck's layer)
    gone_ = {id(s) for s in strip}
    drop = []
    for nid, via, L1 in at_via:
        r_ = via.size / 2 + TOL
        touch = lambda x, y: math.hypot(x - via.x, y - via.y) < r_
        lays = {L1}
        lays |= {s.layer for s in pcb.segments if s.net_id == nid and id(s) not in gone_
                 and (touch(s.start_x, s.start_y) or touch(s.end_x, s.end_y))}
        for p in pcb.nets[nid].pads:
            if _pairs.in_pad(via.x, via.y, p):
                lays |= ({'*'} if '*.Cu' in p.layers else {L for L in p.layers if L.endswith('.Cu')})
        if len(lays) == 1 and all(v is not via for v in drop):
            drop.append(via)
    if drop:
        from kicad_writer import remove_vias_from_content
        content, n_v = remove_vias_from_content(content, drop, n2n)
        if n_v != len(drop):
            raise SystemExit(f'relayer: {n_v} of {len(drop)} vias found in {board} to drop')
    tmp = out + '.relayer.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(content)
    with contextlib.redirect_stdout(io.StringIO()):
        add_tracks_and_vias_to_pcb(tmp, out, add, [], [], net_id_to_name=n2n)
    os.remove(tmp)
    stem_in, stem_out = board[:-len('.kicad_pcb')], out[:-len('.kicad_pcb')]
    from copy_board import copy_siblings
    copy_siblings(board, out)           # (the project and the .kicad_dru's per-layer rules with it)
    if os.path.isfile(stem_in + '.plan.json'):
        # the plan sidecar with each moved end's layer the one it now stands on: braid.setup reads a planned net's end
        # layers from it, not off the copper -- copied as it was, the loop held the stubs to the layers they had left,
        # and its first re-solve had no plan
        plan = json.load(open(stem_in + '.plan.json'))
        mv = set(moved)
        for nm, pt, _L0, L1 in (m_[:4] for m_ in moves):
            ends = plan.get('ends', {}).get(nm)
            if nm not in mv or not ends:
                continue
            for k_, key in ((0, 'tooth_layer'), (1, 'dest_layer')):
                if math.hypot(ends[k_][0] - pt[0], ends[k_][1] - pt[1]) < TOL and key in plan:
                    plan[key][nm] = L1
        with open(stem_out + '.plan.json', 'w', encoding='utf-8') as f:
            json.dump(plan, f, indent=1, sort_keys=True)
    log(f'relayer: {len(moved)} via end(s) moved onto the plan\'s layers'
        + (f', {len(drop)} via(s) left joining nothing dropped' if drop else '')
        + (f'; left as laid (no run to a via): {", ".join(left)}' if left else ''))
    return moved, left


def main():
    if len(sys.argv) < 3:
        print(__doc__.strip())
        sys.exit(2)
    moves = []
    for a in sys.argv[3:]:
        nm, xy, L0, L1 = a.split(':')
        x, y = (float(v) for v in xy.split(','))
        moves.append((nm, (x, y), L0, L1))
    relayer(sys.argv[1], sys.argv[2], moves)


if __name__ == '__main__':
    main()
