"""lattice_group.py -- THE GROUP'S ENDS ON THE BALL LATTICE (the group's ends step with GROUP_ENDS_LATTICE=1:
group_ends.py prepares the board, then solve() here answers in place of the group's model).

Several buses leaving ONE source array, each to a ball array or to ROW parts (connectors, QFNs, a group of them),
whose pads' order is fixed. Every ball array is a lattice (lattice_ends.prepare).

A lane's place round an array is the arc along the array's edge; its TARGET there is where the straight line from the
array's middle to its other end -- that end's way out, its ball before it has one, or its pad -- crosses the edge. Its
cost at an array, in vias: its via there; one more where its layer is not its other end's; how far it leaves from its
target; one for each lane of its own bus and layer it leaves in the wrong order with.
A ROW PART's end is one of its pad's own escapes (the capture's list, geometry alone): the stub on the pad's layer
where the lane leaves the source on that layer, else a stub and a via where one stands clear of the ends already
taken -- taken pad by pad, nothing searched.
The source array first, every bus's lanes together; then each destination array and the row parts' ends, their
targets the source's ways out; then the source once more, and the row parts' ends once more.
Writes OUT as the group's model writes its result: OUT/shared_field.kicad_pcb (the board and the ends' copper) and
OUT/group.json (each bus's plan in its own frame, with the frame and the cuts)."""
import bisect
import collections
import json
import math
import os
import pickle
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from lattice_ends import ORTH, DIAG  # noqa: E402

WHY, LANE, BERTH = False, '', ''        # (a reader's: each state's defects; one lane's ways; one pad's ends -- by name)
ALIGN_MM = 0.2      # JUDGEMENT: a lane leaving away from its target round the array, a via's worth every 5 mm
CROSS, CHANGE = 1.0, 1.5     # (JUDGEMENT: a change of layer on the way, dearer than a via at an end)


def ring(R):
    """the array's edge as an arc: (s_of a point of the edge, the point where the ray from the middle to q meets it, P)"""
    x0, y0 = R.xy((0, 0))
    x1, y1 = R.xy((R.ni - 1, R.nj - 1))
    W, H = x1 - x0, y1 - y0
    P = 2 * (W + H)

    def s_of(q):
        d = {'N': abs(q[1] - y0), 'E': abs(q[0] - x1), 'S': abs(q[1] - y1), 'W': abs(q[0] - x0)}
        f = min(d, key=d.get)
        return {'N': q[0] - x0, 'E': W + (q[1] - y0), 'S': W + H + (x1 - q[0]), 'W': 2 * W + H + (y1 - q[1])}[f]

    def toward(q):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dx, dy = q[0] - cx, q[1] - cy
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return 0.0
        ts = []
        if dx > 1e-12:
            ts.append((x1 - cx) / dx)
        if dx < -1e-12:
            ts.append((x0 - cx) / dx)
        if dy > 1e-12:
            ts.append((y1 - cy) / dy)
        if dy < -1e-12:
            ts.append((y0 - cy) / dy)
        t = min(ts)
        return s_of((cx + t * dx, cy + t * dy))
    return s_of, toward, P


WALL_ROUNDS = 3         # the field laid again at most this often for the pads it walls in


def solve(cap_dir, board, out, passes=4):
    """the group's ends on the lattice: CAP_DIR's captures (DEST.ends.pkl, each bus's ends model's inputs as its own run
    built them), BOARD the board the group's step prepared; written to OUT as the group's model writes its result --
    OUT/shared_field.kicad_pcb and OUT/group.json. Returns 0, or 1 where a bus net is left with no end.

    THE PADS THE FIELD WALLS IN (group_ends.field_walls, the step's own cage test: a decoupling capacitor's pad beneath
    an array, a test point's, caged by the vias the other balls were given): each one's lesson is the group's model's
    own -- the sites named are left to no other net's via -- and the field is laid again with them, at most
    WALL_ROUNDS times; a pad no sites free is named, and the field goes on as laid"""
    import contextlib
    import io
    import group_ends as ge
    ban, rc = {}, 1
    for rnd in range(WALL_ROUNDS + 1):
        rc, Bp, refs, bus_names = _solve(cap_dir, board, out, passes, ban)
        t0 = time.time()
        with contextlib.redirect_stdout(io.StringIO()):
            got = ge.field_walls(Bp, board, os.path.join(out, 'shared_field.kicad_pcb'), sorted(refs), bus_names)
        by_name = {n_.name: i_ for i_, n_ in Bp.nets.items() if n_.name}
        new, said = {}, []
        for key_, net_, kind_, what_ in got:
            if kind_ != 'sites':
                said.append(f'{key_} ({net_}): NO WAY KEPT -- {what_}')
                continue
            fresh = {(round(x_, 3), round(y_, 3)): by_name.get(net_, 0) for x_, y_ in what_
                     if (round(x_, 3), round(y_, 3)) not in ban}
            said.append(f'{key_} ({net_}): the site(s) ' + ', '.join(f'({x_:.2f}, {y_:.2f})' for x_, y_ in what_)
                        + (' left to no other net\'s via' if fresh else ' ruled out already, walled all the same'))
            new.update(fresh)
        print(f'  the field walls in {len(got)} pad(s) later routes must reach'
              + (' -- ' + '; '.join(said) if got else '') + f'  [{time.time() - t0:.1f} s]', flush=True)
        if not new or rnd == WALL_ROUNDS:
            break
        ban.update(new)
        print(f'  ...the field laid again with {len(new)} more site(s) left to those pads\' own nets (round {rnd + 2})', flush=True)
    return rc


def _solve(cap_dir, board, out, passes, ban):
    """one laying of the group's ends (solve): `ban` {(x, y): net} the points no via of another net may stand on.
    Returns (0 or 1, the board parsed, the arrays' references, the bus nets' full names)"""
    os.makedirs(out, exist_ok=True)
    from kicad_parser import parse_kicad_pcb
    import escape_moves as em
    import pairs as _pairs
    import whole_ends as we
    import whole_frame as wf
    Bp = parse_kicad_pcb(board)
    caps = {f[:-9]: pickle.load(open(os.path.join(cap_dir, f), 'rb')) for f in sorted(os.listdir(cap_dir)) if f.endswith('.ends.pkl')}
    env = next(iter(caps.values()))['env']
    rules = {k_: float(v) for k_, v in (kv.split('=') for kv in env['AWX_RULES'].split())}
    layers = env['ROUTE_LAYERS'].split(',')
    t0 = time.time()
    same = lambda pad: next(q for q in Bp.footprints[pad.component_ref].pads if q.pad_number == pad.pad_number)
    lanes, pads, bus_of, mate = [], {}, {}, {}
    for bus, cap in caps.items():
        st = cap['st']
        for l_ in st['src_pad']:
            if l_ in st['dst_pad']:
                k = (bus, l_)
                lanes.append(k)
                pads[k] = (same(st['src_pad'][l_]), same(st['dst_pad'][l_]))
                bus_of[k] = bus
        _nm, prs = _pairs.members(list(st['launch']))
        for pn, nn in prs.values():
            if (bus, pn) in pads and (bus, nn) in pads:
                mate[(bus, pn)], mate[(bus, nn)] = (bus, nn), (bus, pn)
    sref = next(iter(caps.values()))['st']['sref']
    zones = getattr(Bp, 'zones', []) or []
    plane_nets = {z.net_id for z in zones}
    cu_ = list(Bp.board_info.copper_layers)
    zl = {z.layer for z in zones if z.layer not in (cu_[0], cu_[-1])}     # (an INNER layer with a pour is a plane)
    cen = lambda ref: tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in Bp.footprints[ref].pads]))
    drefs = sorted({pads[k][1].component_ref for k in lanes})
    is_row = {r: em._row_pads(Bp.footprints[r]) is not None for r in drefs}
    # (a bus ends at an ARRAY where its destination is one part and that part a ball array; else at ROW PARTS -- a
    # connector, a QFN, a group of parts -- by its pads' own escapes, the capture's `dmenu`)
    arr_bus = {bus: (len(cap['st'].get('dests') or [cap['st']['dref']]) == 1 and not is_row.get(cap['st']['dref'], True))
               for bus, cap in caps.items()}
    # (each bus's own FRAME: the board turned by quarter turns -- its capture's board against the bare one, by the
    # source's pads)
    tf = {}
    for bus, cap in caps.items():
        cp = {p.pad_number: (p.global_x, p.global_y) for p in cap['st']['pcb'].footprints[sref].pads}
        bp = {p.pad_number: (p.global_x, p.global_y) for p in Bp.footprints[sref].pads}
        ks = sorted(cp)[:1] + sorted(cp)[len(cp) // 2:len(cp) // 2 + 1] + sorted(cp)[-1:]
        for k_ in range(4):
            def rot(q, k_=k_):
                x, y = q
                for _ in range(k_):
                    x, y = -y, x
                return (x, y)
            a_ = rot(cp[ks[0]])
            sh = (bp[ks[0]][0] - a_[0], bp[ks[0]][1] - a_[1])
            if all(math.hypot(rot(cp[n_])[0] + sh[0] - bp[n_][0], rot(cp[n_])[1] + sh[1] - bp[n_][1]) < 2e-3 for n_ in ks):
                tf[bus] = (k_, sh)
        if bus not in tf:
            raise SystemExit(f'lattice_group: {bus}: no quarter turn brings its capture\'s frame to the board')

    def to_board(bus, q):
        k_, sh = tf[bus]
        x, y = q
        for _ in range(k_):
            x, y = -y, x
        return (x + sh[0], y + sh[1])

    def vec_frame(bus, v):
        x, y = v
        for _ in range((4 - tf[bus][0]) % 4):
            x, y = -y, x
        return (x, y)

    def to_frame(bus, q):
        sh = tf[bus][1]
        return vec_frame(bus, (q[0] - sh[0], q[1] - sh[1]))
    berth = {}          # lane -> its row part's end as taken: {'move', 'layer' (the lane's), 'tracks', 'via', 'exit'}
    allc = (sum(pads[k][1].global_x for k in lanes) / len(lanes), sum(pads[k][1].global_y for k in lanes) / len(lanes))
    arrays = {}
    for ref, oc in [(sref, allc)] + [(caps[bus]['st']['dref'], cen(sref)) for bus in caps if arr_bus[bus]]:
        R = RE.Array(Bp, ref, layers, rules, oc)
        # (the sites a walled pad's lesson names: a via there of that pad's own net alone)
        for (bx_, by_), bn_ in ban.items():
            for i_ in range(R.ni):
                for j_ in range(R.nj):
                    q_ = R.xy((i_, j_))
                    if math.hypot(q_[0] - bx_, q_[1] - by_) < 0.01:
                        R.site_ok.discard((i_, j_))
                        R.site_nets[(i_, j_)] = bn_
        bus_pads = {(ref, pads[k][e].pad_number) for k in lanes for e in (0, 1) if pads[k][e].component_ref == ref}
        FL.prepare(R, Bp, layers, rules, bus_pads, plane_nets, 1.0)
        R.s_of, R.toward, R.P = ring(R)
        R.s = {n: R.s_of(R.xy(n)) for i in range(R.ni) for j in range(R.nj) for n in [(i, j)] if R.edge(n)}
        R.inner = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in zl] or [l_ for l_ in layers if l_ != R.pad_layer]
        if FL.PLANE:
            pour_ = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in R.inner]
            R.inner = R.inner + pour_
            R.dear = {l_: FL.PLANE for l_ in pour_}
        arrays[ref] = R
    nid = {k: pads[k][0].net_id for k in lanes}
    # (THE WAY BETWEEN A LANE'S EXITS on the pads' layer, FL.WAY: keep-outs and parts of more than two pads -- no pad of
    # the group's own parts)
    own_refs = {sref} | {r_ for cap in caps.values() for r_ in (cap['st'].get('dests') or [cap['st']['dref']])}
    pl0 = next((l_ for l_ in Bp.footprints[sref].pads[0].layers if l_ in layers), layers[0])
    WY = FL.Ways(env, Bp, layers, pl0, rules, own_refs) if FL.WAY else None
    # (THE ROOM IN FRONT OF A FACE, FL.CROWD: the lanes a face holds by the depth in front of it)
    RM = FL.Rooms(Bp, rules, own_refs) if FL.CROWD else None
    if RM is not None and WY is not None:
        RM.keepouts(pl0, WY.boxes)
    # (A BUS NET WITH A PAD OF ANOTHER PART ON ANOTHER LAYER BESIDE ITS BALL, FL.PULL: that end has a via)
    pull = set()
    if FL.PULL:
        for k in lanes:
            for e in (0, 1):
                b_ = pads[k][e]
                if b_.component_ref not in arrays:
                    continue
                plk = arrays[b_.component_ref].pad_layer
                R_ = arrays[b_.component_ref]
                (bx0, by0), (bx1, by1) = R_.xy((2, 2)), R_.xy((R_.ni - 3, R_.nj - 3))
                if any(q.net_id == nid[k] and not q.drill and plk not in q.layers and '*.Cu' not in q.layers
                       and bx0 - R_.ptx <= q.global_x <= bx1 + R_.ptx and by0 - R_.pty <= q.global_y <= by1 + R_.pty
                       for ref_, fp_ in Bp.footprints.items() if ref_ not in own_refs for q in fp_.pads):
                    pull.add((k, e))
    # (THE FRONT OF AN EXIT, FL.FRONT: what stands in the straight run out of an array on a layer, as the standard ends
    # model reads it -- a lane's end there costs a via more, or is barred where none fits before the block)
    FR = FL.Fronts(env, Bp, set(nid.values())) if FL.FRONT else None
    fskip = {(bus, e): FR.skip(cap['st'], e) for bus, cap in caps.items() for e in (0, 1)} if FR else {}
    key_name = lambda k: f'{k[0]}:{k[1]}'
    name_key = {key_name(k): k for k in lanes}
    circ = lambda R, x, y: ((x - y + R.P / 2) % R.P) - R.P / 2

    def other_end(k, e):
        """what stands at lane k's OTHER end than e: (a point to aim at, its layer or None)"""
        o = 1 - e
        pad = pads[k][o]
        R2 = arrays.get(pad.component_ref) if (o == 0 or arr_bus[k[0]]) else None
        if R2 is None:
            if k in berth:
                return berth[k]['exit'], berth[k]['layer']
            L = next((l_ for l_ in pad.layers if l_ in layers), None) if not pad.drill else None
            return (pad.global_x, pad.global_y), L
        r = R2.routes.get(key_name(k))
        if r is None:
            return (pad.global_x, pad.global_y), None
        return R2.xy(r['exit'][1]), r['exit'][0]

    way_ = {}

    def way_of(k):
        """the unit direction from lane k's source to its destination part, centre to centre: the way a lane's length is
        measured along (FL.along)"""
        ref = pads[k][1].component_ref
        if ref not in way_:
            a_, b_ = cen(sref), cen(ref)
            n_ = math.hypot(b_[0] - a_[0], b_[1] - a_[1]) or 1.0
            way_[ref] = ((b_[0] - a_[0]) / n_, (b_[1] - a_[1]) / n_)
        return way_[ref]

    def end_geom(k, e):
        """lane k's end e as it stands, on the board: (its exit point, its escape direction), or None"""
        pad = pads[k][e]
        R2 = arrays.get(pad.component_ref) if (e == 0 or arr_bus[k[0]]) else None
        if R2 is not None:
            r = R2.routes.get(key_name(k))
            return None if r is None else (R2.xy(r['exit'][1]), FL.NRMV[R2.face(r['exit'][1])])
        b_ = berth.get(k)
        if b_ is None:
            return None
        d = em.DIRS.get(b_['move'].direction)
        if d is None:
            return None
        x, y = d
        for _ in range(tf[k[0]][0]):            # (the move stands in its bus's own frame: turned back to the board's)
            x, y = -y, x
        return b_['exit'], (x, y)

    def pair_hand(k, e, at=None):
        """the hand of lane k's pair at its end e (FL.hand_sign), k's own exit and direction `at` where given; 0 where
        an end is not laid"""
        m2 = mate.get(k)
        if m2 is None:
            return 0
        g1, g2 = (at or end_geom(k, e)), end_geom(m2, e)
        if g1 is None or g2 is None:
            return 0
        a_, b_ = (g1[0], g2[0]) if k < m2 else (g2[0], g1[0])
        return FL.hand_sign(g1[1], a_, b_, arriving=(e == 1))

    def solve_array(R, e, mine, log):
        """every lane of `mine` routed out of array R (their end e), then again in passes; the state kept by est()"""
        tgt, want = {}, {}
        for k in mine:
            q, L = other_end(k, e)
            tgt[k], want[k] = R.toward(q), L
        far = {}
        for k in mine:
            # (no way out by the face turned away from where the lane goes)
            st_ = tgt[k]
            far[k] = (st_ + R.P / 2) % R.P
        pl, inner = R.pad_layer, R.inner
        nlay = 1 + len(inner)

        def exit_of(k):
            r = R.routes.get(key_name(k))
            return None if r is None else (r['exit'][0], R.s[r['exit'][1]], 1 if r['via'] is not None else 0)

        def between_(E_, p_, n_):
            """another lane's exit on the pair's layer BETWEEN its two exits -- a pair is one lane: the braid's own test of
            a field (a pair split by another lane's end on its layer between its tips), asked here of every state"""
            ea, eb = E_[p_], E_[n_]
            if nlay > 2 and ea[2] and eb[2]:
                # (a pair with a via at both legs, on more routing layers than two: the lanes' route chooses its layer
                # there. On two layers an end's layer is the one it is laid on, via or none)
                return []
            w_ = abs(circ(R, ea[1], eb[1]))
            out_ = []
            for o, eo in E_.items():
                if o in (p_, n_) or not eo or eo[0] != ea[0]:
                    continue
                om_ = mate.get(o)
                if nlay > 2 and eo[2] and (om_ is None or (E_.get(om_) and E_[om_][2])):
                    continue            # (...and so with the lane between, a via at each of its legs)
                da, db = abs(circ(R, eo[1], ea[1])), abs(circ(R, eo[1], eb[1]))
                if da > 1e-6 and db > 1e-6 and da + db <= w_ + 1e-6:
                    out_.append(o)
            return out_

        def face_count(but=None):
            """the lanes each face of this array holds: {(face, None): on every layer, (face, layer): on that layer}"""
            cnt = collections.Counter()
            for j in mine:
                r_ = R.routes.get(key_name(j))
                if r_ is not None and j != but:
                    cnt[(R.face(r_['exit'][1]), None)] += 1
                    cnt[(R.face(r_['exit'][1]), r_['exit'][0])] += 1
            return cnt

        def over_room():
            """the lanes the faces hold over their room, summed (FL.Rooms)"""
            return sum(max(0.0, n_ - RM.cap(R, f_, L_)) for (f_, L_), n_ in face_count().items()) if RM is not None else 0.0

        def way_blocked(k):
            """lane k's end here rigid -- on the pads' layer, no via -- with a keep-out or a part between its exits"""
            r = R.routes.get(key_name(k))
            return bool(WY is not None and r is not None and r['exit'][0] == pl and WY.between(R.xy(r['exit'][1]), other_end(k, e)[0]))

        def flev(k, L=None, p=None):
            """the level of lane k's exit (as it stands, or at p on L): 0 clear, 1 a via before the block, 2 blocked"""
            if FR is None:
                return 0
            if p is None:
                r = R.routes.get(key_name(k))
                if r is None:
                    return 0
                L, p = r['exit']
            return FR.level(R, fskip[(k[0], e)], nid[k], L, p)

        def make_exit(k):
            m_ = mate.get(k)
            em_ = exit_of(m_) if m_ else None
            hfar = pair_hand(k, 1 - e) if (FL.HANDS and m_) else 0
            oxy = other_end(k, e)[0]
            bxy = (pads[k][e].global_x, pads[k][e].global_y)
            cn_ = face_count(but=k) if RM is not None else None
            oth = [(exit_of(j), tgt[j]) for j in mine if j != k and bus_of[j] == bus_of[k] and exit_of(j)]
            gaps = collections.defaultdict(list)
            for p_, n_ in ((x, mate[x]) for x in mine if x in mate and x < mate[x] and x != k and mate[x] != k):
                ea, eb = exit_of(p_), exit_of(n_)
                if ea and eb and ea[0] == eb[0]:
                    gaps[ea[0]].append((abs(circ(R, ea[1], eb[1])), ea[1], eb[1]))
            # (THE CROSSINGS A PLACE MAKES with the bus's other lanes of its layer, counted by position: a lane whose
            # target stands on one side of this lane's and whose exit would stand on the other -- the same count as
            # lane by lane, read off two sorted lists a layer)
            xs_ = {}
            for ej, tj in oth:
                a_ = circ(R, tgt[k], tj)
                if a_:
                    xs_.setdefault((ej[0], a_ > 0), []).append(ej[1] % R.P)
            for v_ in xs_.values():
                v_.sort()
            hP_ = R.P / 2

            def ncross(L, s_):
                s0 = s_ % R.P
                n = 0
                for pos_ in (True, False):
                    xs = xs_.get((L, pos_))
                    if not xs:
                        continue
                    r0 = bisect.bisect_right(xs, s0)
                    hi = s0 + hP_
                    ahead = (bisect.bisect_right(xs, hi) - r0) if hi < R.P else (len(xs) - r0 + bisect.bisect_right(xs, hi - R.P))
                    # (ahead: the exits within half the way round after this place; a lane whose target is after this
                    # lane's crosses it where its exit is NOT ahead -- and the other way about)
                    n += ahead if pos_ else (len(xs) - ahead - (r0 - bisect.bisect_left(xs, s0)))
                return n

            def cost(L, p):
                s_ = R.s[p]
                c = ALIGN_MM * abs(circ(R, s_, tgt[k])) + (0.0, FL.FRONT, FL.FRONT2)[flev(k, L, p)]
                if FL.BACK and FL.behind(R, p, bxy, oxy) > FL.BACK:
                    c += 100.0                  # (an end behind its ball on the way to the lane's other end)
                if L == pl and (k, e) in pull:
                    c += FL.PULL                # (no via where a pad of the net on another layer wants one)
                if RM is not None:
                    f_ = R.face(p)
                    c += FL.CROWD * (max(0.0, cn_[(f_, None)] + 1 - RM.cap(R, f_)) + max(0.0, cn_[(f_, L)] + 1 - RM.cap(R, f_, L)))
                if FL.HANDS and hfar and em_ and pair_hand(k, e, (R.xy(p), FL.NRMV[R.face(p)])) * hfar < 0:
                    c += FL.HANDS               # (its pair's legs in opposite order at the two ends: a crossover)
                if WY is not None and L == pl and WY.between(R.xy(p), oxy):
                    c += FL.WAY                 # (a rigid end with a keep-out or a part between it and the lane's other end)
                if k in only:
                    # (a pair laid together: on the one layer asked, and its first leg where the second has a place
                    # beside it -- a free point of the edge two steps off at most, by the same face)
                    if L != only[k]:
                        c += 200.0
                    elif m_ is not None and not em_ and not any(
                            q_ != p and R.edge(q_) and R.face(q_) == R.face(p) and q_ in R.free[L] and R.occ[L].get(q_) is None
                            for d_ in (-2, -1, 1, 2) for q_ in ((p[0] + d_, p[1]), (p[0], p[1] + d_))):
                        c += 30.0
                if abs(circ(R, s_, far[k])) < R.P / 8:
                    c += 100.0
                if want[k] is not None and L != want[k]:
                    c += FL.SHORT_COST if (FL.SHORT and FL.along(R.xy(p), oxy, way_of(k)) < FL.short_len(rules, m_ is not None)) else CHANGE
                c += CROSS * ncross(L, s_)
                if em_:
                    c += (50.0 if L != em_[0] else 0.0) + (50.0 if abs(circ(R, s_, em_[1])) > 2.2 * max(R.hx, R.hy) else 0.0)
                    for ej, _t in oth:
                        if ej[0] == L and min(abs(circ(R, ej[1], s_)), abs(circ(R, ej[1], em_[1]))) < abs(circ(R, s_, em_[1])) \
                                and abs(circ(R, ej[1], s_)) + abs(circ(R, ej[1], em_[1])) <= abs(circ(R, s_, em_[1])) + 1e-6:
                            c += 50.0
                for w_, sa, sb in gaps.get(L, ()):
                    if abs(circ(R, s_, sa)) + abs(circ(R, s_, sb)) <= w_ + 1e-6:
                        c += 50.0
                return c
            return cost

        def escape(key):
            net, pds = R.others[key]
            forbid = set()
            for _ in range(4):
                best = None
                for pad in pds:
                    r = FL.route(R, key, pad, net, layers, pl, inner, lambda L, p: 0.0, forbid)
                    if r is not None and (best is None or r['cost'] < best['cost']):
                        best = r
                if best is None:
                    return False
                hold = FL.held_by(R, best)
                FL.put(R, key, best)
                ok_, cut = FL.settle(R, hold)
                if ok_:
                    return True
                FL.rip(R, key)
                forbid |= {p for _L, p in best['pts'][1:]} & (hold | {(h_[0] + a_, h_[1] + c_) for h_ in hold | cut for a_, c_ in ORTH + DIAG})
                if best['via'] is not None:
                    forbid.add(best['via'])
            return False

        budget = [600]
        n_evict = [0]
        only = {}           # lane -> the one layer its exit may take (a pair laid together, pair_fix)

        def blockers(s_):
            """the lanes that keep a via off site s_: a track on it on some layer, a via on it or a step beside it -- and,
            where the rules leave no room beside a via, a track a step beside it with a via past that"""
            out_ = {R.occ[L].get(s_) for L in R.occ} | {R.vias.get(s_)} | {R.vias.get((s_[0] + a_, s_[1] + c_)) for a_, c_ in ORTH}
            if R.tight:
                for a_, c_ in ORTH:
                    nb, far_ = (s_[0] + a_, s_[1] + c_), (s_[0] + 2 * a_, s_[1] + 2 * c_)
                    if far_ in R.vias or far_ in R.resv.match:
                        out_ |= {R.occ[L].get(nb) for L in R.occ}
            return out_ - {None}

        def do(k, deep=0, inn=None):
            name = key_name(k)
            old = FL.rip(R, name)
            forbid = set()
            ballp = R.ball[pads[k][e].pad_number]
            inn = inner if inn is None else inn
            for attempt in range(8):
                push = attempt >= 5 and deep <= 1 and budget[0] > 0
                r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=push)
                if r is None and attempt < 5 and deep <= 1 and budget[0] > 0:
                    forbid = set()
                    r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=True)
                if r is None:
                    break
                if attempt == 0 and not push and deep == 0 and budget[0] > 0 and want[k] is not None and r['exit'][0] != want[k]:
                    # (ITS OTHER END'S LAYER KEPT FROM IT BY ANOTHER LANE: where its way through the lanes is cheaper
                    # than the way round them onto another layer, that lane is moved -- and laid again after it)
                    r2 = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn, make_exit(k), forbid, push=True)
                    if r2 is not None and r2['exit'][0] == want[k] and r2['cost'] < r['cost'] - 0.5:
                        r = r2
                mv = FL.moved_by(R, name, r, layers)
                if any(v_[0] != '#' for v_ in mv):
                    budget[0] -= 1
                sn_ = FL.state(R)
                olds = {m_: FL.rip(R, m_) for m_ in mv}
                used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
                hold = FL.held_by(R, r)
                FL.put(R, name, r)
                ok, cut = FL.settle(R, hold)
                if hold and not ok and not cut and deep <= 1 and budget[0] > 0:
                    # (A SUPPLY GROUP'S SITE TAKEN AND NONE OTHER FREE: a lane standing on another of its sites makes
                    # room -- it is taken off, the group takes that site, and the lane is routed again with the rest)
                    for _t in range(3):
                        stuck = [R.resv.match[s_] for s_ in sorted(hold) if s_ in R.resv.match
                                 and not any(s2 not in used and s2 not in R.resv.match and not FL.taken(R, s2) for s2 in R.resv.items[R.resv.match[s_]])]
                        best_ = None
                        for it_ in stuck:
                            for s2 in R.resv.items[it_]:
                                if s2 in used or s2 in hold:
                                    continue
                                bl = blockers(s2) - {name}
                                if bl and all((b_ in name_key or b_[0] == '#') and b_ not in olds for b_ in bl) \
                                        and (best_ is None or len(bl) < len(best_)):
                                    best_ = bl
                        if not best_:
                            break
                        for b_ in best_:
                            olds[b_] = FL.rip(R, b_)
                        mv = mv | best_
                        budget[0] -= 1
                        ok, cut = FL.settle(R, hold)
                        if ok:
                            n_evict[0] += 1
                        if ok or cut:
                            break
                if cut:
                    hold = hold | {(b_[0] + a_, b_[1] + c_) for b_ in cut for a_, c_ in DIAG + ORTH}
                if ok:
                    for m_ in sorted(mv, key=lambda v: (v[0] == '#', v)):
                        if not (escape(m_) if m_[0] == '#' else do(name_key[m_], deep + 1)):
                            ok = False
                            break
                if ok:
                    return True
                # (undo, exactly: the array as it stood before this try)
                FL.restore(R, sn_)
                clash = {p for o_ in olds.values() if o_ for _L, p in o_['pts'][1:]} | {o_['via'] for o_ in olds.values() if o_ and o_['via']}
                beside = {(h_[0] + a_, h_[1] + c_) for h_ in hold for a_, c_ in ORTH}
                forbid |= ((used & (hold | beside | clash)) - {ballp}) or ({r['via']} if r['via'] is not None else used - {ballp})
            if old is not None:
                FL.put(R, name, old)
            return False

        def est():
            miss = sum(1 for k in mine if key_name(k) not in R.routes)
            lost = sum(1 for key in R.others if key not in R.routes and key not in walled0)
            cutn = 0        # (no supply ball is cut off in any state: the one gate every change passes holds that, FL.settle)
            v = x = nblk = 0
            fine = 0.0
            E = {k: exit_of(k) for k in mine}
            edges = []
            for k in mine:
                ek = E[k]
                if not ek:
                    continue
                lv_ = flev(k)
                # (an end with a blocked front, or a rigid end with something between, weighs what its exit is charged)
                v += ek[2] + (1 if want[k] is not None and ek[0] != want[k] else 0) + (max(FL.FRONT, 1) if lv_ == 1 else 0)
                nblk += lv_ == 2
                if way_blocked(k):
                    v += max(FL.WAY, 1)
                if (k, e) in pull and R.routes[key_name(k)]['via'] is None:
                    v += 1
                    nblk += 1                   # (a via that must be: only this step can leave that pad one)
                if FL.SHORT and want[k] is not None and ek[0] != want[k]:
                    q_, o_ = R.xy(R.routes[key_name(k)]['exit'][1]), other_end(k, e)[0]
                    nblk += FL.along(q_, o_, way_of(k)) < FL.short_len(rules, k in mate)
                if FL.HANDS and k in mate and k < mate[k] and pair_hand(k, e) * pair_hand(k, 1 - e) < 0:
                    v += 2
                fine += ALIGN_MM * abs(circ(R, ek[1], tgt[k])) + R.step * len(R.routes[key_name(k)]['pts'])
            for i_, k in enumerate(mine):
                for j in mine[i_ + 1:]:
                    if bus_of[j] == bus_of[k] and E[k] and E[j] and E[k][0] == E[j][0] \
                            and circ(R, E[k][1], E[j][1]) * circ(R, tgt[k], tgt[j]) < 0:
                        edges.append((k, j))
            x = len(edges)
            cover, es = 0, list(edges)
            while es:
                top = collections.Counter(n_ for ed in es for n_ in ed).most_common(1)[0][0]
                es = [ed for ed in es if top not in ed]
                cover += 1
            split = 0
            for p_ in mine:
                n_ = mate.get(p_)
                if n_ and p_ < n_ and E[p_] and E[n_]:
                    if E[p_][0] != E[n_][0] or abs(circ(R, E[p_][1], E[n_][1])) > 2.2 * max(R.hx, R.hy) or between_(E, p_, n_):
                        split += 1
            return (miss + lost + cutn + split + nblk, v + 2 * cover + FL.CROWD * over_room(), x, round(fine, 6))

        snap = lambda: FL.state(R)                  # noqa: E731
        back = lambda sn: FL.restore(R, sn)         # noqa: E731  (exact, and a state may be gone back to more than once)
        snap_of = lambda sn: sn                     # noqa: E731

        def split_now(p_):
            ea, eb = exit_of(p_), exit_of(mate[p_])
            if not (ea and eb) or ea[0] != eb[0] or abs(circ(R, ea[1], eb[1])) > 2.2 * max(R.hx, R.hy):
                return True
            return bool(between_({k: exit_of(k) for k in mine}, p_, mate[p_]))

        def pair_fix(among=None):
            """A PAIR NOT SIDE BY SIDE, LAID TOGETHER: both legs taken off, then laid on one layer -- each layer in turn,
            each leg first in turn -- the first where the second has a place beside it; the first state with the pair
            side by side that is worth more than the state it came from is kept (est: a split pair must not be).
            `among`: the pairs of these legs alone, and only those not one lane (a mend after lanes were laid again)"""
            n_ok = 0
            for p_ in order:
                n_ = mate.get(p_)
                if n_ is None or not p_ < n_ or n_ not in tgt:
                    continue
                if among is not None:
                    if (p_ not in among and n_ not in among) or not split_now(p_):
                        continue
                # (a pair with a defect here: its legs not side by side, an end with a blocked front or with something
                # between its exits, or its legs in opposite order at its two ends)
                elif not (split_now(p_) or flev(p_) or flev(n_) or way_blocked(p_) or way_blocked(n_)
                          or (FL.HANDS and pair_hand(p_, e) * pair_hand(p_, 1 - e) < 0)):
                    continue
                was, sn = est(), snap()
                best_ = None
                for Lp in [pl] + inner:
                    if best_ is not None and best_[0] < was:
                        break
                    for first, second in ((p_, n_), (n_, p_)):
                        if best_ is not None and best_[0] < was:
                            break
                        back(snap_of(sn))
                        FL.rip(R, key_name(first))
                        FL.rip(R, key_name(second))
                        only[first] = only[second] = Lp
                        budget[0] = 100
                        ok_ = do(first) and do(second)
                        if ok_ and split_now(p_):
                            ok_ = do(first)
                        del only[first], only[second]
                        if ok_ and key_name(first) in R.routes and key_name(second) in R.routes:
                            e_ = est()
                            if best_ is None or e_ < best_[0]:
                                best_ = (e_, snap())
                if best_ is not None and best_[0] < was:
                    back(best_[1])
                    n_ok += 1
                else:
                    back(sn)
            return n_ok

        n_route0 = FL.N_ROUTE[0]
        if not hasattr(R, 'walled0'):
            R.walled0 = [key for key in R.others if key not in R.routes and not escape(key)]    # (on the bare array, once)
        walled0 = R.walled0
        order = sorted(mine, key=lambda k: (bus_of[k], min(k, mate.get(k, k)), k))
        for k in order:
            if key_name(k) not in R.routes:
                do(k)
        hist = [est()]
        for _p in range(passes):
            moved = 0
            for k in order:
                before = R.routes.get(key_name(k))
                was, sn = est(), snap()
                do(k)
                if est() > was:
                    back(sn)
                moved += R.routes.get(key_name(k)) is not before and (before is None or R.routes[key_name(k)]['pts'] != before['pts'])
            hist.append(est())
            if not moved:
                break
        n_pair = pair_fix()
        hist.append(est())
        # (the last repairs: a leg still in is forced through the others, and they are routed again)
        for rnd in range(3):
            gone = [k for k in mine if key_name(k) not in R.routes]
            if not gone:
                break
            budget[0] = 300
            kept = set()
            queue = list(gone)
            for _it in range(60):
                if not queue:
                    break
                k = queue.pop(0)
                if do(k):
                    continue
                name = key_name(k)
                r = FL.route(R, name, pads[k][e], nid[k], layers, pl, inner, make_exit(k), set(), push=True, keep=kept)
                if r is None:
                    continue
                mv = FL.moved_by(R, name, r, layers)
                for m_ in mv:
                    FL.rip(R, m_)
                hold = FL.held_by(R, r)
                FL.put(R, name, r)
                if not FL.settle(R, hold)[0]:
                    FL.rip(R, name)
                    for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                        (escape(m_) if m_[0] == '#' else do(name_key[m_]))
                    continue
                kept.add(name)
                for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                    if m_[0] == '#':
                        escape(m_)
                    elif not do(name_key[m_]):
                        queue.append(name_key[m_])
        # (WHAT MUST NOT BE, ITS NEIGHBOURHOOD LAID AGAIN WITH IT FIRST: a leg still in, another net the lanes wall in, a
        # lane too short for the change its ends ask, A PAIR THAT IS NOT ONE LANE -- its legs on two layers, apart, or
        # another lane's end between them -- the lanes and the other nets' ways that pass near its ball(s) are taken
        # off, it takes its way (a pair both legs on one layer, each layer in turn), then the other nets theirs, then
        # the lanes again -- the ball with the fewest sites a via fits on first, then the deepest; kept where fewer
        # things that must not be are left)
        n_local = 0
        ver, failed_at = [0], {}        # (the state's count of repairs kept; what failed, at which count: not tried again on it)
        # (A PAIR'S REPAIR COSTS NO MORE THAN THE SEARCH IT REPAIRS: the pairs' neighbourhoods are laid again for at most
        # as many routes as this array's own passes asked for -- counted, not timed, so a run is the same on any load)
        work_pass, work_pair = FL.N_ROUTE[0] - n_route0, [0]

        def hard_(j):
            bj = R.ball[pads[j][e].pad_number]
            return (sum(1 for a_, c_ in DIAG if R.valid((bj[0] + a_, bj[1] + c_), nid[j])),
                    -min(bj[0], bj[1], R.ni - 1 - bj[0], R.nj - 1 - bj[1]), key_name(j))
        def short2(k):
            """lane k too short for a change of layer, its end here not on its other end's layer"""
            r_ = R.routes.get(key_name(k))
            if not FL.SHORT or r_ is None or want[k] is None or r_['exit'][0] == want[k]:
                return False
            q_, o_ = R.xy(r_['exit'][1]), other_end(k, e)[0]
            return FL.along(q_, o_, way_of(k)) < FL.short_len(rules, k in mate)
        for rnd in range(3):
            bad = [('leg', k) for k in mine if key_name(k) not in R.routes] \
                + [('other', key) for key in R.others if key not in R.routes and key not in walled0] \
                + [('short', k) for k in mine if short2(k)] \
                + ([('pair', k) for k in mine if mate.get(k) and k < mate[k] and split_now(k)] if rnd < 2 else [])
            if not bad:
                break
            for kind, it in bad:
                if (it in R.routes if kind == 'other' else (key_name(it) in R.routes) if kind == 'leg'
                        else not split_now(it) if kind == 'pair' else not short2(it)):
                    continue
                if kind == 'pair' and (failed_at.get(it) == ver[0] or work_pair[0] >= work_pass):
                    continue
                n_r0 = FL.N_ROUTE[0]
                was, sn = est(), snap()
                bs_ = [R.ball[p_.pad_number] for p_ in R.others[it][1]] if kind == 'other' else \
                    [R.ball[pads[j_][e].pad_number] for j_ in ((it, mate[it]) if kind == 'pair' else (it,))]
                rad = 6 if kind == 'pair' else 6 + 4 * rnd      # (a pair's neighbourhood: the lanes beside it, no wider)
                by_ = lambda r_: any(abs(p_[0] - b_[0]) <= rad and abs(p_[1] - b_[1]) <= rad for _L, p_ in r_['pts'] for b_ in bs_)   # noqa: E731
                its_ = () if kind == 'other' else (it, mate[it]) if kind == 'pair' else (it,)
                near_ = [j for j in mine if j not in its_ and key_name(j) in R.routes and by_(R.routes[key_name(j)])]
                oth_ = [key for key in R.others if (kind, it) != ('other', key) and key in R.routes and by_(R.routes[key])]
                for j in near_:
                    FL.rip(R, key_name(j))
                for key in oth_:
                    FL.rip(R, key)
                budget[0] = 300
                if kind == 'short':
                    # (the short lane first, held to its other end's layer; then the lanes that stood in its way)
                    FL.rip(R, key_name(it))
                    only[it] = want[it]
                    ok_k = do(it)
                    del only[it]
                elif kind == 'pair':
                    # (the pair first, BOTH LEGS ON ONE LAYER -- each layer in turn, each leg first in turn -- then the rest;
                    # the state worth the most of those where the pair is one lane)
                    n_ = mate[it]
                    FL.rip(R, key_name(it))
                    FL.rip(R, key_name(n_))
                    base_, best_ = snap(), None
                    lays_ = list(dict.fromkeys([l_ for l_ in (want[it], want[n_], pl) if l_ is not None] + [pl] + inner))[:2]
                    for Lp, first, second in [(Lp, a_, b_) for Lp in lays_ for a_, b_ in ((it, n_), (n_, it))]:
                        if best_ is not None and best_[0] < was:
                            break               # (the first state worth more than the one it came from is taken)
                        if True:
                            back(base_)
                            only[first] = only[second] = Lp
                            budget[0] = 300
                            ok_k = do(first) and do(second)
                            del only[first], only[second]
                            if not ok_k or split_now(it):
                                continue
                            for key in oth_:
                                escape(key)
                            for j in sorted(near_, key=hard_):
                                do(j)
                            for key in oth_:
                                if key not in R.routes:
                                    escape(key)
                            # (...and the pairs among the lanes laid again, each leg by itself, are made one lane again)
                            if est()[0]:
                                pair_fix(among=set(near_))
                            if WHY:
                                log(f'       the pair {key_name(it)} on {Lp}, {key_name(first)} first: est {est()[:2]} (was {was[:2]}); '
                                    f'still not one lane: {split_now(it)}; not out {[key_name(j) for j in mine if key_name(j) not in R.routes][:6]}')
                            if best_ is None or est() < best_[0]:
                                best_ = (est(), snap())
                    if WHY and best_ is None:
                        log(f'       the pair {key_name(it)}: on no layer are both legs out side by side with its neighbourhood off')
                    ok_k = best_ is not None
                    back(best_[1] if best_ else sn)
                else:
                    ok_k = do(it) if kind == 'leg' else escape(it)
                if kind != 'pair':
                    for key in oth_:
                        escape(key)
                    for j in sorted(near_, key=hard_):
                        do(j)
                    for key in oth_:
                        if key not in R.routes:
                            escape(key)
                if WHY:
                    log(f'       local, round {rnd} for {kind} {it if kind == "other" else key_name(it)}: {len(near_)} lanes + {len(oth_)} other nets taken off '
                        f'within {rad}; it is {"out" if ok_k else "NOT out"}; after: not out {[key_name(j) for j in mine if key_name(j) not in R.routes][:6]}, '
                        f'est {est()[:2]} (was {was[:2]})')
                if kind == 'pair':
                    work_pair[0] += FL.N_ROUTE[0] - n_r0
                if est() < was:
                    n_local += 1
                    ver[0] += 1
                else:
                    back(sn)
                    failed_at[it] = ver[0]
        n_pair += pair_fix()
        hist.append(est())
        for b_ in FL.audit(R)[:6]:
            log(f'  AUDIT FAILED {R.ref}: {b_}')
        if LANE:
            # (ONE LANE'S END HERE, ASKED: as it stands, and its cheapest way on the pads' layer alone and on any layer,
            # the others in place -- with what each exit is charged)
            for k in mine:
                if LANE not in k[1]:
                    continue
                name = key_name(k)
                r0_ = R.routes.get(name)
                ex_ = make_exit(k)
                q_, Lq_ = other_end(k, e)
                log(f'     LANE {name} at {R.ref} (ball {pads[k][e].pad_number} at {pads[k][e].global_x:.2f},{pads[k][e].global_y:.2f}); its other end at ({q_[0]:.2f}, {q_[1]:.2f}) on {Lq_}; '
                    + ('not out' if r0_ is None else f'now out on {r0_["exit"][0]} by {R.face(r0_["exit"][1])} at {R.xy(r0_["exit"][1])[0]:.2f},{R.xy(r0_["exit"][1])[1]:.2f}, via {r0_["via"]}, {len(r0_["pts"])} points, exit charged {ex_(*r0_["exit"]):.2f}'))
                old_ = FL.rip(R, name)
                for tag_, inn_, push_ in (('on the pads\' layer alone', [], False), ('on the pads\' layer alone, through the lanes', [], True), ('on any layer', inner, False)):
                    r_ = FL.route(R, name, pads[k][e], nid[k], layers, pl, inn_, ex_, set(), push=push_)
                    log(f'        {tag_}: ' + ('NO WAY' if r_ is None else f'cost {r_["cost"]:.2f}, out on {r_["exit"][0]} by {R.face(r_["exit"][1])} at {R.xy(r_["exit"][1])[0]:.2f},{R.xy(r_["exit"][1])[1]:.2f}, '
                        f'via {r_["via"]}, {len(r_["pts"])} points, exit charged {ex_(*r_["exit"]):.2f}, front level {flev(k, *r_["exit"])}, moves {sorted(FL.moved_by(R, name, r_, layers))[:5]}, holds {len(FL.held_by(R, r_))} kept site(s)'))
                    if r_ is not None:
                        num_ = {R.ball[p_.pad_number]: p_.pad_number for p_ in R.pads}
                        for s_ in sorted(FL.held_by(R, r_)):
                            it_ = R.resv.match[s_]
                            log(f'           holds site {s_} kept for net {Bp.nets[it_[0]].name} (ball {num_.get(it_[1])}); that ball\'s other sites: '
                                + str([(s2, 'no via fits' if not R.valid(s2, it_[0]) else 'kept for ' + Bp.nets[R.resv.match[s2][0]].name if s2 in R.resv.match else 'under copper ' + str(sorted({str(R.occ[L_].get(s2)) for L_ in R.occ if R.occ[L_].get(s2)} | ({str(R.vias[s2])} if s2 in R.vias else set()))) if FL.taken(R, s2) else 'free')
                                       for s2 in R.resv.items[it_] if s2 != s_]))
                        log(f'           its way: {[(L_[:2], p_) for L_, p_ in r_["pts"]]}')
                if old_ is not None:
                    FL.put(R, name, old_)
        E = {k: exit_of(k) for k in mine}
        byl = collections.Counter(E[k][0] for k in mine if E[k])
        top = sum(1 for k in mine if E[k] and E[k][0] == pl and not E[k][2])
        log(f'  {R.ref}: {len(mine)} legs of {len({bus_of[k] for k in mine})} bus(es); (must-not-be, vias, same-layer crossings) by pass: '
            + ' -> '.join(str(h[:3]) for h in hist))
        sp_ = [(key_name(p_), E[p_][0], E[mate[p_]][0], round(abs(circ(R, E[p_][1], E[mate[p_]][1])), 2),
                pads[p_][e].pad_number, pads[mate[p_]][e].pad_number) for p_ in mine
               if p_ in mate and p_ < mate[p_] and E[p_] and E[mate[p_]]
               and (E[p_][0] != E[mate[p_]][0] or abs(circ(R, E[p_][1], E[mate[p_]][1])) > 2.2 * max(R.hx, R.hy))]
        if sp_:
            log(f'     PAIRS NOT SIDE BY SIDE ({len(sp_)}): (leg, its layer, its mate\'s, mm apart round the array, the two balls) {sp_[:12]}')
        if RM is not None:
            fc_ = face_count()
            log('     room in front of its faces (lanes it holds on every layer / on the pads\' layer; lanes leaving by it): '
                + '; '.join(f'{f_} {min(RM.cap(R, f_), 999):.1f} / {min(RM.cap(R, f_, pl), 999):.1f}, {fc_[(f_, None)]}' for f_ in 'NESW') + f'; over {over_room():.1f}')
        if FL.PULL:
            np_ = [key_name(k) for k in mine if (k, e) in pull and E[k] and R.routes[key_name(k)]['via'] is None]
            log(f'     ends whose net has a pad on another layer beside the ball: {sum(1 for k in mine if (k, e) in pull)}; with no via there: {len(np_)} {np_[:8]}')
        if FL.HANDS:
            oh_ = [key_name(k) for k in mine if k in mate and k < mate[k] and pair_hand(k, e) * pair_hand(k, 1 - e) < 0]
            log(f'     pairs with opposite hands at their two ends: {len(oh_)} {oh_[:10]}')
        if WY is not None:
            wb_ = [(key_name(k), WY.between(R.xy(R.routes[key_name(k)]['exit'][1]), other_end(k, e)[0])[:2]) for k in mine
                   if E[k] and E[k][0] == pl and WY.between(R.xy(R.routes[key_name(k)]['exit'][1]), other_end(k, e)[0])]
            log(f'     rigid ends with something between the lane\'s exits on {pl}: {len(wb_)} {wb_[:8]}')
        if FR:
            fb_ = [(key_name(k), E[k][0], flev(k)) for k in mine if E[k] and flev(k)]
            log(f'     ends with a blocked front: {sum(1 for x_ in fb_ if x_[2] == 1)} with room for a via before the block, '
                f'{sum(1 for x_ in fb_ if x_[2] == 2)} with none {fb_[:10]}  [{FR.n} fronts read so far, {FR.t:.1f} s]')
        log(f'     ends by layer {dict(byl)}; on the pads\' layer with no via {top}; not out {[key_name(k) for k in mine if not E[k]][:8]}; '
            f'other nets walled by the lanes {sum(1 for key in R.others if key not in R.routes and key not in walled0)} '
            f'({len(walled0)} on the bare array of {len(R.others)}); supply balls cut off {len(FL.unserved(R) - R.un0)}; '
            f'lanes taken off a supply group\'s site to make room: {n_evict[0]} time(s); a stuck leg\'s neighbourhood laid again: {n_local} kept; '
            f'pairs not side by side laid together: {n_pair} kept; '
            f'PAIRS NOT SIDE BY SIDE, OR WITH ANOTHER LANE BETWEEN THEIR LEGS: {[key_name(k) for k in mine if mate.get(k) and k < mate[k] and split_now(k)]}')
        if WHY:
            # (WHY a leg is not out: its way on the array as the board alone leaves it -- no lane, no site held -- and
            # its way through the lanes as they stand, which of them it would move)
            for k in mine:
                if E[k]:
                    continue
                name = key_name(k)
                pad = pads[k][e]
                b0 = R.ball[pad.pad_number]
                sv = (R.routes, R.occ, R.vias, R.resv.match)
                R.routes, R.occ, R.vias, R.resv.match = {}, {L: {} for L in layers}, {}, {}
                rb = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, set())
                rs = FL.route(R, name, pad, nid[k], layers, pl, [], lambda L, p: 0.0, set())
                # (...and alone among the supply groups' kept sites: no lane, the sites as they are kept now)
                R.routes, R.occ, R.vias, R.resv.match = {}, {L: {} for L in layers}, {}, dict(sv[3])
                fb_ = set()
                for t_ in range(6):
                    ra = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, fb_)
                    if ra is None:
                        log(f'       alone, try {t_}: NO WAY (forbidden {sorted(fb_)[:10]})')
                        break
                    hd = FL.held_by(R, ra)
                    un_ = FL.unserved(R)
                    FL.put(R, name, ra)
                    keep_ = dict(R.resv.match)
                    gu = R.resv.give_up(hd, lambda s_: FL.taken(R, s_)) if hd else True
                    cut_ = FL.unserved(R) - un_ - R.un0
                    log(f'       alone, try {t_}: {[(L_[:3], p_) for L_, p_ in ra["pts"]]} via {ra["via"]}; holds {sorted(hd)} -> '
                        f'{"given up" if gu else "CANNOT be given up: " + str([(s_, keep_[s_], [(s2, "free" if not FL.taken(R, s2) and s2 not in R.resv.match else "kept" if s2 in R.resv.match else "taken") for s2 in R.resv.items[keep_[s_]]]) for s_ in sorted(hd) if s_ in keep_][:3])}; '
                        f'cuts off {sorted(cut_)[:4]}')
                    FL.rip(R, name)
                    R.resv.match = keep_
                    if gu and not cut_:
                        break
                    fb_ |= ({p_ for _L, p_ in ra['pts'][1:]} & (hd | {(h_[0] + a_, h_[1] + c_) for h_ in hd | cut_ for a_, c_ in ORTH + DIAG})) or {ra['via']} if ra['via'] else set(p_ for _L, p_ in ra['pts'][1:3])
                R.routes, R.occ, R.vias, R.resv.match = sv
                rp = FL.route(R, name, pad, nid[k], layers, pl, inner, lambda L, p: 0.0, set(), push=True)
                sites = [(b0[0] + a_, b0[1] + c_) for a_, c_ in DIAG]
                log(f'     WHY {name} ({R.ref}.{pad.pad_number}, ball {b0}): bare array -- '
                    + ('NO WAY' if rb is None else f'{len(rb["pts"])} points, via {rb["via"]}, out on {rb["exit"][0]}')
                    + (', on the pads\' layer NO WAY' if rs is None else f', on the pads\' layer {len(rs["pts"])} points')
                    + f'; sites beside it a via fits on {[s_ for s_ in sites if R.valid(s_, nid[k])]}, held for supply {[s_ for s_ in sites if s_ in R.resv.match]}, '
                    f'taken {[(s_, R.vias.get(s_) or [R.occ[L].get(s_) for L in layers if R.occ[L].get(s_)]) for s_ in sites if FL.taken(R, s_)]}; through the lanes -- '
                    + ('NO WAY' if rp is None else f'cost {rp["cost"]:.1f}, moves {sorted(FL.moved_by(R, name, rp, layers))[:8]}, holds {len(FL.held_by(R, rp))} supply site(s)'))
        return hist[-1]

    log = print
    S0 = arrays[sref]
    src_l = list(lanes)
    via_s, clr, trk = rules['via_size'], rules['clearance'], rules['fan_track']
    FAR = {'left': (-1, 0), 'right': (1, 0), 'up': (0, -1), 'down': (0, 1)}

    def seg_seg(a_, b_, c_, d_):
        """the least distance between segments a-b and c-d"""
        ccw = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])     # noqa: E731
        if ccw(a_, b_, c_) * ccw(a_, b_, d_) < 0 and ccw(c_, d_, a_) * ccw(c_, d_, b_) < 0:
            return 0.0
        return min(FL.seg_dist(a_, c_, d_), FL.seg_dist(b_, c_, d_), FL.seg_dist(c_, a_, b_), FL.seg_dist(d_, a_, b_))

    def copper_of(bus, m, L):
        """a row part's escape `m` as copper on the board, its lane on layer L: (tracks [(a, b, layer)], its via or None)
        -- the stub on its pad's layer; past its via, the run on the lane's"""
        site = tuple(m.site) if m.vias and m.site is not None else None
        at = lambda p_: site is not None and math.hypot(p_[0] - site[0], p_[1] - site[1]) < 1e-6    # noqa: E731
        tr, past = [], False
        for p_, q_, Lg in m.legs:
            past = past or at(p_)
            if math.hypot(q_[0] - p_[0], q_[1] - p_[1]) > 1e-6:
                tr.append((to_board(bus, p_), to_board(bus, q_), L if (Lg == m.layer and (past or not m.vias)) else Lg))
            past = past or at(q_)
        return tr, (to_board(bus, site) if site is not None else None)

    def choose_berths(bus):
        """each lane of a bus that ends at row parts takes one of its pad's escapes, pad by pad along the rows: the
        stub alone where the lane leaves the source on the pad's layer, else the cheapest escape with a via that
        stands clear of the ends taken before it (then the lane keeps its layer); else the stub, the lane to change"""
        dm = caps[bus]['st']['dmenu']
        src_c = to_frame(bus, cen(sref))
        mine = [k for k in lanes if k[0] == bus]
        got, n, away_ = [], collections.Counter(), []

        hug_ = 0.005 + rules.get('grid', 0.025) / 2

        def clash(tr, via, net):
            for tr2, via2, net2 in got:
                if net2 == net:
                    continue
                # (at the bar the lanes' route's own audit holds an end to -- the hug clearance and half a grid step
                # off the grid, plan_audit's static and pitch bars -- not the bare rule: a stub 9 um short of it between
                # two neighbours' vias was "ends crowded", no solve's to move)
                # (...two vias at the rule itself: a row of pads 0.4 mm apart takes a 0.3 via each at 0.09, and held
                # wider every second pad of a connector's far row lost its escape and took the stub turned away)
                if via is not None and via2 is not None and math.hypot(via[0] - via2[0], via[1] - via2[1]) < via_s + clr - 1e-6:
                    return True
                if via is not None and any(FL.seg_dist(via, a_, b_) < via_s / 2 + clr + trk / 2 + hug_ - 1e-6 for a_, b_, _L in tr2):
                    return True
                if via2 is not None and any(FL.seg_dist(via2, a_, b_) < via_s / 2 + clr + trk / 2 + hug_ - 1e-6 for a_, b_, _L in tr):
                    return True
                if any(L1 == L2 and seg_seg(a_, b_, c_, d_) < trk + clr + hug_ - 1e-6 for a_, b_, L1 in tr for c_, d_, L2 in tr2):
                    return True
            return False
        def options(k):
            """lane k's ends at its pad, the cheapest first: (cost, its place in the menu, the move, the lane's layer
            there). A stub on its own layer; an escape with a via on the layer the lane leaves the source on -- and,
            dearer by a change, on each other layer but the pad's own: a pad whose every escape toward the source on
            the lane's layer stands on an end already taken has another layer to take before the stub turned away
            from the source, which the lanes' route has no plan for under its own part"""
            r = S0.routes.get(key_name(k))
            Lw = r['exit'][0] if r is not None else None
            padL = next((l_ for l_ in pads[k][1].layers if l_ in layers), None)
            opts = []
            for m in dm.get(k[1], ()):
                fx, fy = FAR[m.direction]
                away = 3.0 if fx * (src_c[0] - m.exit_pt[0]) + fy * (src_c[1] - m.exit_pt[1]) < 0 else 0.0
                # (a STUB turned away holds the lane to its pad's layer past its own part: dearer than the escape
                # with a via turned the same way, whose lane the route lays on a layer of its own under the part)
                away += 3.0 if (away and not m.vias) else 0.0
                ln = sum(math.hypot(q_[0] - p_[0], q_[1] - p_[1]) for p_, q_, _L in m.legs)
                if not m.vias:
                    Ls = [m.layer]
                elif k in mate:
                    Ls = []                 # (a pair's legs: stubs on the pads' layer, side by side)
                else:
                    Ls = ([Lw] if Lw not in (None, padL) else []) + [l_ for l_ in [S0.pad_layer] + S0.inner if l_ not in (Lw, padL)]
                for L in Ls:
                    c = m.vias + (CHANGE if Lw is not None and L != Lw else 0.0) + S0.__dict__.get('dear', {}).get(L, 0.0) + away + 0.05 * ln \
                        + (0.01 if m.vias and m.layer != L else 0.0)
                    opts.append((c, len(opts), m, L))
            return Lw, sorted(opts, key=lambda o: o[:2])
        # (the pad with the fewest ends toward the source first -- a connector's far row, whose every way passes under
        # the part -- then along the rows)
        # (THE BOARD'S OWN COPPER BESIDE AN END: an escape was measured on the layer its menu laid it on; laid on another
        # layer it is measured again, against every other net's pad there -- a run under a connector on the far side's
        # layer met the capacitors standing on that side)
        refs_ = {pads[k][1].component_ref for k in mine}
        bx_ = [(min(p_.global_x for r_ in refs_ for p_ in Bp.footprints[r_].pads) - 6, min(p_.global_y for r_ in refs_ for p_ in Bp.footprints[r_].pads) - 6),
               (max(p_.global_x for r_ in refs_ for p_ in Bp.footprints[r_].pads) + 6, max(p_.global_y for r_ in refs_ for p_ in Bp.footprints[r_].pads) + 6)]
        stat_ = [(p_, RE.pad_reach(p_), bool(p_.drill) or '*.Cu' in p_.layers, frozenset(p_.layers), p_.net_id)
                 for fp_ in Bp.footprints.values() for p_ in fp_.pads
                 if p_.pad_type != 'np_thru_hole' and bx_[0][0] <= p_.global_x <= bx_[1][0] and bx_[0][1] <= p_.global_y <= bx_[1][1]]

        def static_clash(tr, via, net):
            # (each pad measured as the board is graded: RE.pad_gap)
            for p_, rch_, dr_, ls_, pn_ in stat_:
                if pn_ == net:
                    continue
                if via is not None and RE.pad_gap(p_, via, rch_) < via_s / 2 + clr - 1e-6:
                    return True
                for a_, b_, L_ in tr:
                    if not (dr_ or L_ in ls_):
                        continue
                    n_ = max(1, int(math.hypot(b_[0] - a_[0], b_[1] - a_[1]) / 0.02))
                    for i_ in range(n_ + 1):
                        q_ = (a_[0] + (b_[0] - a_[0]) * i_ / n_, a_[1] + (b_[1] - a_[1]) * i_ / n_)
                        if RE.pad_gap(p_, q_, rch_) < trk / 2 + clr - 1e-6:
                            return True
            return False
        order = sorted(mine, key=lambda k: (pads[k][1].component_ref, sum(1 for c_, _i, m_, L_ in options(k)[1] if c_ < 3.0 and not m_.vias) > 0,
                                             round(pads[k][1].global_x, 3), round(pads[k][1].global_y, 3)))
        for k in order:
            berth.pop(k, None)
        for k in order:
            Lw, opts = options(k)
            dbg_ = BERTH and BERTH in k[1]
            if dbg_:
                log(f'       BERTH {k[1]} pad {pads[k][1].component_ref}.{pads[k][1].pad_number} at ({pads[k][1].global_x:.2f}, {pads[k][1].global_y:.2f}); the lane leaves the source on {Lw}; '
                    f'its options: {[(round(c_, 2), m_.direction, m_.vias, L_, tuple(round(x_, 2) for x_ in to_board(bus, m_.exit_pt))) for c_, _i2, m_, L_ in sorted(opts, key=lambda o: o[:2])]}')
            for _c, _i, m, L in sorted(opts, key=lambda o: o[:2]):
                tr, via = copper_of(bus, m, L)
                if static_clash(tr, via, nid[k]):
                    n['an end set aside: not clear of the board\'s own copper'] += 1
                    continue
                if clash(tr, via, nid[k]):
                    n['an end set aside: not clear of one taken'] += 1
                    if dbg_:
                        log(f'          {m.direction} on {L}: not clear of an end taken')
                    continue
                berth[k] = {'move': m, 'layer': L, 'tracks': tr, 'via': via, 'exit': to_board(bus, m.exit_pt)}
                got.append((tr, via, nid[k]))
                fx_, fy_ = FAR[m.direction]
                if fx_ * (src_c[0] - m.exit_pt[0]) + fy_ * (src_c[1] - m.exit_pt[1]) < 0:
                    n['TURNED AWAY from the source'] += 1
                    away_.append(f'{k[1]} ({pads[k][1].component_ref}.{pads[k][1].pad_number})')
                n['with a via' if m.vias else ('stub' if Lw in (None, L) else 'stub, the lane to change layer')] += 1
                break
            else:
                n['NO END'] += 1
        if away_:
            log(f'  {bus}: ends turned away from the source: {away_[:12]}')
        log(f'  {bus}: {len(mine)} ends at row parts -- {dict(n)}; lanes\' layers there {dict(collections.Counter(b_["layer"] for k_, b_ in berth.items() if k_[0] == bus))}')

    r0 = solve_array(S0, 0, src_l, log)
    res = {sref: r0}
    for bus in caps:
        if arr_bus[bus]:
            ref = caps[bus]['st']['dref']
            res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log)
        else:
            choose_berths(bus)
    res[sref] = solve_array(S0, 0, src_l, log)          # (the source again: its targets the other ends as they stand now)
    for bus in caps:
        if arr_bus[bus]:
            ref = caps[bus]['st']['dref']               # (...and the other ends once more, to the source's ways out as they are)
            res[ref] = solve_array(arrays[ref], 1, [k for k in lanes if k[0] == bus], log)
        else:
            choose_berths(bus)
    dt = time.time() - t0
    vias = sum(v[1] for v in res.values())
    print(f'GROUP {sref} -> {", ".join(drefs)}: {len(lanes)} legs, {len(caps)} buses; at arrays {[b_ for b_ in caps if arr_bus[b_]]}, at row parts '
          f'{[b_ for b_ in caps if not arr_bus[b_]]}; vias + changes + 2 x dips counted at the arrays {vias}; not out {sum(v[0] for v in res.values())}; '
          f'ENDS FOUND IN {dt:.1f} s')
    # ---- the ends as copper on the bare board, and each bus's plan in its own frame
    NRM = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}
    tracks, vias_, ends = [], [], {}
    need = via_s / 2 + clr + trk / 2
    for ref, R in arrays.items():
        if FL.SUPPLY_DRAWN:
            # (the supply balls' copper first: a lane's track beside one of its vias is then drawn a hair off it too)
            t_, v_, left_ = FL.supply_copper(R, rules)
            tracks += t_
            vias_ += v_
            print(f'  {ref}: {sum(1 for b_, net_ in R.sup.items() if net_ in R.plane_nets)} supply balls -- {len(v_)} vias '
                  f'({sum(1 for x_ in v_ if x_["size"] < via_s - 1e-6)} finer, in a pad), {len(t_)} stubs and straps, {len(left_)} left unserved')
        pushes = {}
        for vp in R.vias:
            for a_, c_ in ORTH:
                dl, dl2 = FL.via_off(rules, R.hx if a_ else R.hy)
                if dl <= 0 and dl2 <= 0:
                    continue
                q, vq = R.xy((vp[0] + a_, vp[1] + c_)), R.xy(vp)
                pushes.setdefault((round(q[0], 4), round(q[1], 4)), []).append(((round(vq[0], 4), round(vq[1], 4)), (a_, c_), max(dl, 0.0), max(dl2, 0.0)))

        def off_(q_, own, L_=None):
            """point q_ drawn a hair off each via beside it but its lane's own -- on a layer other than the pads', by
            what the lanes' route's audit asks of a lane beside a via (FL.via_off)"""
            i_ = 1 if (L_ is None or L_ == R.pad_layer) else 2
            ps_ = [(d_[0][0] * d_[i_], d_[0][1] * d_[i_]) for vk_, *d_ in pushes.get((round(q_[0], 4), round(q_[1], 4)), ()) if vk_ != own]
            return (q_[0] + sum(d_[0] for d_ in ps_), q_[1] + sum(d_[1] for d_ in ps_))
        for k in lanes:
            for e in (0, 1):
                if pads[k][e].component_ref != ref or (e == 1 and not arr_bus[k[0]]):
                    continue
                r = R.routes.get(key_name(k))
                if r is None:
                    continue
                vq = R.xy(r['via']) if r['via'] is not None else None
                own = (round(vq[0], 4), round(vq[1], 4)) if vq is not None else None
                pts = []
                for i_, (L, p) in enumerate(r['pts']):
                    q = R.xy(p)
                    pts.append((L, tuple(q) if (i_ == 0 or (round(q[0], 4), round(q[1], 4)) == own) else off_(q, own, L)))
                for (L1, p1), (L2, p2) in zip(pts, pts[1:]):
                    if L1 == L2 and math.hypot(p2[0] - p1[0], p2[1] - p1[1]) > 1e-6:
                        tracks.append({'start': tuple(p1), 'end': tuple(p2), 'width': trk, 'layer': L1, 'net_id': nid[k]})
                if vq is not None:
                    vias_.append({'x': vq[0], 'y': vq[1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid[k]})
                ends.setdefault(k, [None, None])[e] = (pts[-1][1], r['exit'][0], vec_frame(k[0], NRM[R.face(r['exit'][1])]))
    for k, b_ in berth.items():
        for p_, q_, L_ in b_['tracks']:
            tracks.append({'start': tuple(p_), 'end': tuple(q_), 'width': trk, 'layer': L_, 'net_id': nid[k]})
        if b_['via'] is not None:
            vias_.append({'x': b_['via'][0], 'y': b_['via'][1], 'size': via_s, 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid[k]})
        ends.setdefault(k, [None, None])[1] = (b_['exit'], b_['layer'], FAR[b_['move'].direction])
    out_g = {'buses': {}, 'arrays': {}, 'status': 'the lattice\'s ends'}
    for bus, cap in caps.items():
        st = cap['st']
        plan = {'ends': {}, 'tooth_layer': {}, 'dest_layer': {}, 'tooth_dir': {}, 'stub_dir': {}, 'chi': int(st['chi']),
                'end_layers': {}, 'nets': [], 'front': {}, 'held_layers': []}
        for nm in st['launch']:
            e = ends.get((bus, nm))
            if not e or e[0] is None or e[1] is None:
                continue
            plan['nets'].append(nm)
            plan['ends'][nm] = [list(to_frame(bus, e[0][0])), list(to_frame(bus, e[1][0]))]
            plan['tooth_layer'][nm], plan['dest_layer'][nm] = e[0][1], e[1][1]
            plan['tooth_dir'][nm], plan['stub_dir'][nm] = [int(round(v)) for v in e[0][2]], [int(round(v)) for v in e[1][2]]
            plan['end_layers'][nm] = [None, None]
        # (THE CUTS, as the group's model gives them to the bus's own frame, each read off the bus's own board: the shared
        # source's far face's -- its middle, by the one side every reader takes; the destination's -- a ball array's
        # middle, a row part's the one its own capture's run chose; and to a destination of SEVERAL PARTS each lane's
        # WAY IN: the place on the group's walk nearest its berth)
        fpcb = st['pcb']
        sb_ = wf.box_of(fpcb, sref)
        plan['src_cut'] = float((sb_[1] + sb_[3]) / 2 + we.SRC_TIE)
        dests_ = list(st.get('dests') or [st['dref']])
        if arr_bus[bus]:
            db_ = wf.box_of(fpcb, st['dref'])
            plan['dest_cut'] = float((db_[1] + db_[3]) / 2)
        else:
            c_ = (cap.get('last') or {}).get('cut')
            if c_ is not None:
                plan['dest_cut'] = [c_[0]] + [float(v) for v in c_[1:]] if isinstance(c_, (list, tuple)) else float(c_)
            if len(dests_) > 1 or wf.group_of_one(fpcb, dests_, sref):
                G_ = wf.Group(fpcb, dests_, ((sb_[0] + sb_[2]) / 2, (sb_[1] + sb_[3]) / 2))
                plan['dest_entry'] = {nm: list(G_.pt(G_.s(tuple(plan['ends'][nm][1])))) for nm in plan['nets']}
        # (the bus's own frame, which two of the source's pads place)
        sp_ = sorted(Bp.footprints[sref].pads, key=lambda p: p.pad_number)
        fr = {p.pad_number: list(to_frame(bus, (p.global_x, p.global_y))) for p in (sp_[0], sp_[-1])}
        out_g['buses'][bus] = {'plan': plan, 'src': sref, 'frame': fr, 'state': {}}
        nl = [nm for nm in st['launch'] if nm not in plan['ends']]
        print(f'  {bus}: {len(plan["nets"])} of {len(st["launch"])} nets with both ends' + (f'; WITHOUT: {nl[:10]}' if nl else '')
              + f'; teeth by layer {dict(collections.Counter(plan["tooth_layer"].values()))}, berths {dict(collections.Counter(plan["dest_layer"].values()))}, '
              f'ends on two layers {sum(1 for nm in plan["nets"] if plan["tooth_layer"][nm] != plan["dest_layer"][nm])}')
    from kicad_writer import add_tracks_and_vias_to_pcb
    from copy_board import copy_board
    import shutil
    bare2, fld = os.path.join(out, 'bare.kicad_pcb'), os.path.join(out, 'shared_field.kicad_pcb')
    copy_board(board, bare2)
    if FL.SUPPLY_DRAWN:
        FL.read_back(list(arrays.values()), tracks, vias_)
    add_tracks_and_vias_to_pcb(bare2, fld, tracks, vias_, [], net_id_to_name={i: n.name for i, n in Bp.nets.items()})
    FL.declare_under_solder(fld, Bp)
    if os.path.isfile(bare2[:-10] + '.kicad_pro') and not os.path.isfile(fld[:-10] + '.kicad_pro'):
        shutil.copyfile(bare2[:-10] + '.kicad_pro', fld[:-10] + '.kicad_pro')
    # (THE PROJECT'S MINIMUMS FOLLOW WHAT WAS DRAWN, lower only -- a via laid in a pad on a finer rung of the fab ladder is
    # graded at its own size, as a route step's writeback does for one it lays)
    pro_ = fld[:-10] + '.kicad_pro'
    if vias_ and os.path.isfile(pro_):
        pj_ = json.load(open(pro_))
        ru_ = pj_.get('board', {}).get('design_settings', {}).get('rules')
        if ru_ is not None:
            was_ = {k_: ru_.get(k_) for k_ in ('min_via_diameter', 'min_via_annular_width', 'min_through_hole_diameter')}
            for k_, v_ in (('min_via_diameter', min(x_['size'] for x_ in vias_)),
                           ('min_via_annular_width', min((x_['size'] - x_['drill']) / 2 for x_ in vias_)),
                           ('min_through_hole_diameter', min(x_['drill'] for x_ in vias_))):
                if ru_.get(k_) is not None and v_ < ru_[k_] - 1e-9:
                    ru_[k_] = round(v_, 4)
            if {k_: ru_.get(k_) for k_ in was_} != was_:
                json.dump(pj_, open(pro_, 'w'), indent=2)
                print(f'  the project\'s minimums lowered to what was drawn: {was_} -> { {k_: ru_.get(k_) for k_ in was_} }')
    json.dump(out_g, open(os.path.join(out, 'group.json'), 'w'), indent=1)
    print(f'  drawn: {len(tracks)} tracks, {len(vias_)} vias -> {fld}; plans -> {out}/group.json  [{time.time() - t0:.1f} s in all]')
    bus_names = sorted({cap['st']['byname'][n_][1].name for cap in caps.values() for n_ in cap['st']['launch']
                        if n_ in cap['st']['byname']})
    rc = 0 if all(len(gb_['plan']['nets']) == len(caps[b_]['st']['launch']) for b_, gb_ in out_g['buses'].items()) else 1
    return rc, Bp, list(arrays), bus_names
