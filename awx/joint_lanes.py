"""joint_lanes.py -- the lanes of buses off one shared array routed NEGOTIATED (route_bus JOINT_DIR, each bus its own
whole route in its own frame and a process of its own), each bus's in sight of the others at every stage.

publish(...): a bus's lanes as its loop has them now -- a plan's (whole_geo, whole_polish, whole_snap: each lane's
pieces on their layers, its vias) or a laid board's (its own nets' tracks and vias) -- turned back into the BOARD's
frame and written to JOINT_DIR/lanes/BUS.json, whole (a temporary file replaced), the stage named.

foreign(pcb): every OTHER bus's lanes as published, turned into this bus's flow frame, put on a board this bus's stages
read (braid.setup's parse, whole_route's tracks of a bench) as copper of their own nets: tracks a lane's width wide (a
pair's lane its two legs' whole width), vias a via's (a pair's dive its two). The stages then plan round them as round
any copper that is not theirs -- the geometry, the polish and its audit, the snap and the lay -- and the stage cache,
which keys a stage by every file it opened, plans again when a peer publishes. The board's file is never changed.
Under the negotiation's standing order (JOINT_ORDER: `stands`) a bus's PLANNED lanes are copper only to the buses after
it; its bench's ends and its laid copper are copper to every bus."""
import json
import math
import os

import awx_settings


def _turn(p, q, cx, cy):
    import flow_frame as ff
    d = ff._q(p[0] - cx, p[1] - cy, q)
    return (cx + d[0], cy + d[1])


def _me():
    jd, bus, tr = awx_settings.get('JOINT_DIR'), awx_settings.get('JOINT_BUS'), awx_settings.get('JOINT_TURN')
    if not (jd and bus and tr):
        return None
    q, cx, cy = tr.split(',')
    return jd, bus, (int(float(q)), float(cx), float(cy))


def _write(jd, bus, doc):
    d = os.path.join(jd, 'lanes')
    os.makedirs(d, exist_ok=True)
    tmp = os.path.join(d, f'.{bus}.json.tmp')
    with open(tmp, 'w') as f:
        json.dump(doc, f)
    os.replace(tmp, os.path.join(d, f'{bus}.json'))
    # (...and KEPT, numbered: a reader reads the version a mark names (pins), never whichever was written last)
    vd = _vdir(jd, bus)
    os.makedirs(vd, exist_ok=True)
    n = _nver(vd) + 1
    tmp = os.path.join(vd, f'.{n:06d}.json.tmp')
    with open(tmp, 'w') as f:
        json.dump(doc, f)
    os.replace(tmp, os.path.join(vd, f'{n:06d}.json'))


# ------------------------------------------------------------------------------------------------ pinned reads
# WHICH VERSION OF A PEER'S LANES A STAGE READS, decided by the protocol, never by the clock. Every publication is kept
# numbered (BUS.v/NNNNNN.json); every place a bus passes in the negotiation is MARKED with the number of its last
# publication then (BUS.v/marks.jsonl: [key, n]). A key is (round, loop, i, k), END standing past every loop and
# re-solve, and the marks of one bus come in this order:
#   (r, 0, 0, 0)        its round r begun (whole_route.joint_round_start), before anything of the round;
#   (r, 0, 0, 1)        the round's coupled solve asked (joint_pos), (r, 0, 0, 2) its coupled plans published;
#   (r, L, i, 0)        its loop L's round i polished and published (joint_step_sync);
#   (r, L, i, 1)        the loop's exchange after round i (joint_pos), (r, L, END, 1) the loop ended, and
#   (r, END, END, 1)    every loop of the round ended;
#   (r, END, END, 2)    its turn to lay taken (joint_lay_turn) -- every bus before it has laid the round;
#   (r, END, END, 3)    its round r laid (joint_lay_done);
#   (END, 0, 0, 0)      its whole route ended (whole_route.chain).
# A peer's version at a cut is the one its FIRST mark at or past the cut names: what it had published when it passed
# that place. A BARRIER is a place every bus passes before any goes on (an exchange of the round's loops, the round's
# coupled plans): a peer is past this bus's last barrier as soon as this bus is, so a pin there waits for nobody. A
# reader resolves its pins before its stages run (whole_route), waiting only for a peer not yet past its cut; the
# stages read the pinned files (JOINT_PINS), which never change.

END = 10 ** 6       # (whole_route.LOOP_END) a loop's position once it has ended: past every re-solve of it


def _vdir(jd, bus):
    return os.path.join(jd, 'lanes', f'{bus}.v')


def _nver(vd):
    try:
        return sum(1 for f in os.listdir(vd) if f.endswith('.json') and f[:6].isdigit())
    except OSError:
        return 0


def mark(jd, bus, key):
    """this bus passes `key` (round, loop, i, k): recorded with the number of its last publication"""
    vd = _vdir(jd, bus)
    os.makedirs(vd, exist_ok=True)
    with open(os.path.join(vd, 'marks.jsonl'), 'a') as f:
        f.write(json.dumps([[int(x) for x in key], _nver(vd)]) + '\n')


def marks(jd, bus):
    """[(key, n)] the bus's marks, in the order made"""
    out = []
    try:
        with open(os.path.join(_vdir(jd, bus), 'marks.jsonl')) as f:
            for ln in f:
                try:
                    k, n = json.loads(ln)
                    out.append((tuple(k), int(n)))
                except ValueError:
                    break                       # (a line being written: the marks before it)
    except OSError:
        pass
    return out


def has_mark(jd, bus, key):
    """whether this bus has passed `key`"""
    return any(k == tuple(key) for k, _n in marks(jd, bus))


def last_barrier(jd, bus):
    """the key of this bus's last mark at a BARRIER (an exchange of the round's loops -- (r, L, i, 1), i short of END
    -- or the round's coupled solve, (r, 0, 0, 1) and (r, 0, 0, 2)): never its own steps, a loop's end, its lay, which
    the buses after it pass later. None before the first"""
    m = [k for k, _n in marks(jd, bus) if k[-1] in (1, 2) and k[2] < END]
    return m[-1] if m else None


def first_at(jd, peer, cut):
    """(key, n): `peer`'s first mark at or past `cut`, or None while it has none there"""
    for k, n in marks(jd, peer):
        if k >= tuple(cut):
            return k, n
    return None


def at_cut(jd, peer, cut):
    """the number of `peer`'s version at `cut`: its first mark at or past the cut's; None while it has none there (a
    peer whose process ended with no mark there: its last version)"""
    got = first_at(jd, peer, cut)
    if got is not None:
        return got[1]
    if os.path.isfile(os.path.join(jd, f'{peer}.finished')):
        return _nver(_vdir(jd, peer))
    return None


def ended_before(jd, peer, r):
    """whether `peer`'s whole route ended before its round `r` began: its first mark at or past (r, 0, 0, 0) is its
    route's end (END, 0, 0, 0) -- or its process ended with no mark there. None while neither is known"""
    got = first_at(jd, peer, (int(r), 0, 0, 0))
    if got is not None:
        return got[0][0] >= END
    return True if os.path.isfile(os.path.join(jd, f'{peer}.finished')) else None


def version_path(jd, peer, n):
    return os.path.join(_vdir(jd, peer), f'{n:06d}.json') if n else ''


def bench_path(jd, bus, r):
    """a bus's BENCH as relayed for round r's coupled plan, published by itself (publish_bench): JOINT_DIR/lanes/
    BUS.b/rR.json -- beside the numbered versions, never one of them: no mark names it and no number moves"""
    return os.path.join(jd, 'lanes', f'{bus}.b', f'r{int(r)}.json')


def bench_round(path):
    """(the peer, the round) a path names where it is a bench publication (bench_path), else None"""
    d_, f_ = os.path.split(path or '')
    if d_.endswith('.b') and f_.startswith('r') and f_.endswith('.json') and f_[1:-len('.json')].isdigit():
        return os.path.basename(d_)[:-len('.b')], int(f_[1:-len('.json')])
    return None


def pins(jd, bus, peers, cut, early=None, ended=(), wait=3600.0 * 4, poll=0.5, say=None):
    """'peer=path;...': each peer's version at `cut` -- at `early` for a peer whose PLANNED lanes this bus reads (it
    stands against this bus: stands), where given; and a peer whose whole route ENDED before this round (`ended`) at
    its end, its copper final -- waiting for a peer not yet past its cut (an empty path: the peer had published
    nothing).
    A PEER THIS BUS DOES NOT PLAN ROUND IS NOT WAITED FOR AT THE ROUND'S COUPLED PLANS (cut (r, 0, 0, 2)) once its
    bench stands published (bench_path): under the standing order this bus reads of such a peer its bench's copper
    alone (foreign: its planned lanes are no copper here), and the peer's version at that cut carries that same
    bench -- written from the same board -- beside the lanes of a layout this bus never reads. Waited for, every
    earlier bus sat through the layout of the slowest later one before its own loop began"""
    import time
    ordr = order()
    out, t0 = [], time.time()
    for p_ in sorted(peers):
        c_ = (END, 0, 0, 0) if p_ in ended else early if early is not None and stands(p_, bus, ordr) else cut
        # (the bench alone will do: a standing order, the peer not standing against this bus, the cut the coupled
        # plans' -- foreign()'s own test of whose planned lanes are copper)
        b_ = bench_path(jd, p_, c_[0]) if (ordr and c_ is cut and tuple(c_[1:]) == (0, 0, 2)
                                             and not stands(p_, bus, ordr)) else None
        path = None
        while True:
            n = at_cut(jd, p_, c_)
            if n is not None:
                break
            if b_ is not None and os.path.isfile(b_):
                path = b_
                break
            if time.time() - t0 > wait:
                n = _nver(_vdir(jd, p_))
                if say:
                    say(f'  pinned reads: {p_} not past {c_} after {wait:.0f} s -- its last version')
                break
            time.sleep(poll)
        out.append(f'{p_}={path if path is not None else version_path(jd, p_, n)}')
    return ';'.join(out)


def real_pin(jd, path, wait=3600.0 * 4, poll=0.5):
    """the numbered version a pinned path stands for: `path` itself, or -- a bench publication (bench_path), pinned
    where its bus's lanes were not yet laid out -- that bus's version at the round's coupled plans, waited for: what
    a reader of the peer's LANES (their names: whole_route.peer_lanes) is to read, as before there were bench
    publications"""
    import time
    br = bench_round(path)
    if br is None:
        return path
    peer, r = br
    t0 = time.time()
    while True:
        n = at_cut(jd, peer, (r, 0, 0, 2))
        if n is not None or time.time() - t0 > wait:
            return version_path(jd, peer, n or _nver(_vdir(jd, peer)))
        time.sleep(poll)


def publish(plan_path, stage):
    """the lanes of the plan JSON at `plan_path` (its 'lanes': {lane: {'pieces': [[x0, y0, x1, y1, layer], ..]}}, its
    'vias': [[lane, x, y], ..], in this bus's flow frame) published in the board's frame"""
    me = _me()
    if me is None or not os.path.isfile(plan_path):
        return
    jd, bus, (q, cx, cy) = me
    J = json.load(open(plan_path))
    # (a bus whose pairs read chirality -1 plans on its board TURNED OVER -- braid.setup: y mirrored, F.Cu and B.Cu
    # swapped -- and its plans are in that frame: mirrored back, and their layers, before the turn. The bench's own
    # reading, which every stage of the loop has planned already: whole_ctx's cache)
    import whole_ctx
    ctx, _cs = whole_ctx.plan()
    mir, lay = (lambda x, y: (x, y)), (lambda L: L)
    if getattr(ctx, 'chi', 1) < 0 and getattr(ctx, 'M', None) is not None:
        from bga_fanout.flip_frame import other_layer
        mir, lay = ctx.M, other_layer
    pcs, vs = [], []
    for n, v in (J.get('lanes') or {}).items():
        for x0, y0, x1, y1, L in v.get('pieces') or []:
            a, b = _turn(mir(x0, y0), -q, cx, cy), _turn(mir(x1, y1), -q, cx, cy)
            pcs.append([round(a[0], 4), round(a[1], 4), round(b[0], 4), round(b[1], 4), lay(L), n])
    for n, x, y in J.get('vias') or []:
        p = _turn(mir(x, y), -q, cx, cy)
        vs.append([round(p[0], 4), round(p[1], 4), n])
    # ...and its ENDS as its bench has them: the stubs and vias of its own nets there (the destination's berths, which
    # this bus's fanout lays each round and no other bus's bench has), at their own widths -- the plan's lanes run to
    # the berths' ends, and another bus ran its lane across a berth's stub, the berth crowded every round. Kept apart
    # ('bench'): copper for the other buses' stages (foreign), never a lane the coupled solve couples (whole_joint)
    kids = getattr(ctx, 'kids', set()) or set()
    pcs_b, vs_b = _bench_copper(awx_settings.get('BENCH'),
                                {nm for nm, v in (getattr(ctx, 'byname', None) or {}).items() if v[0] in kids},
                                q, cx, cy)
    _write(jd, bus, {'bus': bus, 'stage': stage, 'from': os.path.abspath(plan_path), 'pieces': pcs, 'vias': vs,
                     'bench': {'pieces': pcs_b, 'vias': vs_b}})


def publish_bench(r):
    """this bus's ENDS AS ITS BENCH HAS THEM NOW (BENCH: relayed for round r's coupled plan) published by themselves
    (bench_path), before that plan is laid out: the `bench` part publish() writes with the plan's lanes, from the
    same board by the same reading, and no lane -- for the buses that read this bus's bench alone (pins)"""
    me = _me()
    if me is None:
        return
    jd, bus, (q, cx, cy) = me
    import whole_ctx
    ctx, _cs = whole_ctx.plan()
    kids = getattr(ctx, 'kids', set()) or set()
    pcs_b, vs_b = _bench_copper(awx_settings.get('BENCH'),
                                {nm for nm, v in (getattr(ctx, 'byname', None) or {}).items() if v[0] in kids},
                                q, cx, cy)
    path = bench_path(jd, bus, r)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = os.path.join(os.path.dirname(path), f'.r{int(r)}.json.tmp')
    with open(tmp, 'w') as f:
        json.dump({'bus': bus, 'stage': f'round {int(r)} coupled bench', 'from': os.path.abspath(awx_settings.get('BENCH') or ''),
                   'pieces': [], 'vias': [], 'bench': {'pieces': pcs_b, 'vias': vs_b}}, f)
    os.replace(tmp, path)


def bench_to_version(jd, bus, r):
    """this bus's last publication written again as a numbered version with the bench published for round r
    (publish_bench) in place of its own: the version its mark at the round's coupled plans names then carries the
    bench the bench publication does"""
    try:
        with open(bench_path(jd, bus, r)) as f:
            b_ = json.load(f)
    except (OSError, ValueError):
        return
    try:
        with open(os.path.join(jd, 'lanes', f'{bus}.json')) as f:
            doc = json.load(f)
    except (OSError, ValueError):
        doc = {'bus': bus, 'pieces': [], 'vias': []}
    doc.update(stage=b_.get('stage'), bench=b_.get('bench') or {})
    _write(jd, bus, doc)


def _bench_copper(bench, names, q, cx, cy):
    """([pieces], [vias]) of the nets `names` (the whole route's) on `bench` (this bus's flow frame, as the file
    has it -- never turned over), in the board's frame, each at its own width and size"""
    if not bench or not os.path.isfile(bench) or not names:
        return [], []
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    from coherent_nets import namer
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(bench)
    sn = namer(pcb)
    name = {i: sn(n.name) for i, n in pcb.nets.items() if n.name}
    pcs, vs = [], []
    for s in pcb.segments:
        if name.get(s.net_id) in names and not getattr(s, 'graphic', False):
            a, b = _turn((s.start_x, s.start_y), -q, cx, cy), _turn((s.end_x, s.end_y), -q, cx, cy)
            pcs.append([round(a[0], 4), round(a[1], 4), round(b[0], 4), round(b[1], 4), s.layer, name[s.net_id],
                        s.width])
    for v in pcb.vias:
        if name.get(v.net_id) in names:
            p = _turn((v.x, v.y), -q, cx, cy)
            vs.append([round(p[0], 4), round(p[1], 4), name[v.net_id], v.size])
    return pcs, vs


def end_runs(bench, q, cx, cy):
    """[[x0, y0, x1, y1, layer, lane, 'end0' or 'end1']]: every lane's VIA-END RUNS on `bench` (this bus's flow frame, the fanout's, its
    plan sidecar beside it) -- each end's stub from its tooth or berth back to its via (relayer.run_to_via), a pair's
    every leg under the pair's lane -- in the board's frame. The round's relayer moves each onto the layer the solve
    gives the lane's end there, so the coupled solve couples them as the lane's own ways (whole_joint: a run before the
    lane's entry reads the layer at its entry, its first): two buses' runs inside one array, each moved onto the same
    layer across the other, were seen by neither relayer, each reading the other's run where the shared field laid it"""
    sc_ = os.path.splitext(bench or '')[0] + '.plan.json'
    if not bench or not os.path.isfile(bench) or not os.path.isfile(sc_):
        return []
    import contextlib
    import io
    import pairs as _pairs
    import relayer
    from coherent_nets import by_key
    from kicad_parser import parse_kicad_pcb
    sc = json.load(open(sc_))
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(bench)
    byk = by_key(pcb)
    lane_of = {leg: base for base, pr in _pairs.pair_names(list(sc.get('ends') or {})).items() for leg in pr}
    out = []
    for leg, ends in sorted((sc.get('ends') or {}).items()):
        if leg not in byk:
            continue
        for k_, key in ((0, 'tooth_layer'), (1, 'dest_layer')):
            L = (sc.get(key) or {}).get(leg)
            if not L or k_ >= len(ends):
                continue
            for s in relayer.run_to_via(pcb, byk[leg][0], ends[k_], L) or []:
                a, b = _turn((s.start_x, s.start_y), -q, cx, cy), _turn((s.end_x, s.end_y), -q, cx, cy)
                out.append([round(a[0], 4), round(a[1], 4), round(b[0], 4), round(b[1], 4), s.layer,
                            lane_of.get(leg, leg), f'end{k_}'])
    return out


def publish_board(board, nets, stage):
    """the copper of the run's nets `nets` (the whole route's names) on the laid `board`, in this bus's flow frame,
    published in the board's frame -- tracks at their own width, vias at their own size"""
    me = _me()
    if me is None or not os.path.isfile(board):
        return
    jd, bus, (q, cx, cy) = me
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    from coherent_nets import namer
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    sn = namer(pcb)
    want = set(nets)
    name = {i: sn(n.name) for i, n in pcb.nets.items() if n.name}
    pcs, vs = [], []
    for s in pcb.segments:
        if name.get(s.net_id) in want and not getattr(s, 'graphic', False):
            a, b = _turn((s.start_x, s.start_y), -q, cx, cy), _turn((s.end_x, s.end_y), -q, cx, cy)
            pcs.append([round(a[0], 4), round(a[1], 4), round(b[0], 4), round(b[1], 4), s.layer, name[s.net_id],
                        s.width])
    for v in pcb.vias:
        if name.get(v.net_id) in want:
            p = _turn((v.x, v.y), -q, cx, cy)
            vs.append([round(p[0], 4), round(p[1], 4), name[v.net_id], v.size])
    _write(jd, bus, {'bus': bus, 'stage': stage, 'from': os.path.abspath(board), 'pieces': pcs, 'vias': vs,
                     'laid': True})


def order():
    """the negotiation's STANDING ORDER (JOINT_ORDER, negotiated_buses.standing_order): the buses' names, the first
    standing against every later one"""
    return [b_ for b_ in (awx_settings.get('JOINT_ORDER') or '').split(',') if b_]


def stands(peer, bus, ordr):
    """does `peer`'s PLAN stand against `bus`'s (the standing order `ordr`): two buses' plans that cross on a layer
    are a finding in BOTH buses' audits, and both moving their lanes off it crossed again somewhere else next round,
    round after round -- so of every two buses ONE stands: the later bus plans round the earlier one's lanes as round
    copper, and the earlier one reads the later one's lanes only once they are LAID"""
    return peer in ordr and bus in ordr and ordr.index(peer) < ordr.index(bus)


def kept(pcb):
    """WHAT THE GROUP'S ROW PARTS' SUPPLY PINS KEEP, told to the lanes: GROUP_ENDS/group.json's 'kept'
    (route_bus.kept_ways, in the board's own frame) -- each pin's via place in it, as the ends keep it, a VIA of the
    pin's own net; its way into the strip, a stroke a via wide on the pin's layer to the place behind it -- turned into
    this bus's flow frame (ROUND_EDITS_TURN) and put on `pcb` as copper of the pin's net, its uuid marked ('kept-').
    Every stage plans and lays round it as round any copper not its own: a lane keeps every layer's copper off the
    place in the pin, and its vias and its tracks on the pin's layer off the way. No stage writes it -- the lay writes
    only the copper it added (route_lanes.write) -- and the walls' tests read it as no copper of the pin's
    (route_bus._kept_copper). The count"""
    gd, tr = awx_settings.get('GROUP_ENDS'), awx_settings.get('ROUND_EDITS_TURN')
    if not (gd and tr):
        return 0
    try:
        rows = json.load(open(os.path.join(gd, 'group.json'))).get('kept') or []
    except (OSError, ValueError):
        return 0
    if not rows:
        return 0
    from kicad_parser import Segment, Via
    import rules as _rules
    q, cx, cy = tr.split(',')
    q, cx, cy = int(float(q)), float(cx), float(cy)
    by = {n.name: i for i, n in pcb.nets.items() if n.name}
    cu = list(pcb.board_info.copper_layers)
    n_ = 0
    for row in rows:
        nid = by.get(row['net'])
        if nid is None:
            continue
        if row['kind'] == 'place':
            p = _turn(tuple(row['at']), q, cx, cy)
            pcb.vias.append(Via(x=p[0], y=p[1], size=float(row['size']),
                                drill=min(_rules.active().via_drill, float(row['size']) / 2.0),
                                layers=[cu[0], cu[-1]], net_id=nid, uuid=f'kept-v{n_}'))
        else:
            a, b = _turn(tuple(row['start']), q, cx, cy), _turn(tuple(row['end']), q, cx, cy)
            pcb.segments.append(Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                                        width=float(row['width']), layer=row['layer'], net_id=nid, uuid=f'kept-{n_}'))
        n_ += 1
    return n_


def foreign(pcb, every=False):
    """every other bus's published lanes put on `pcb` (this bus's flow frame) as copper of their own nets; the count.
    Only under JOINT_FOREIGN: 'all' every other bus's, 'finished' only a bus's whose whole route has ended (its laid
    copper final: a round's first solve, which the coupled solve builds again, and the coupled solve itself -- the buses
    still routing are coupled there, not copper). Under a standing order (`stands`) a bus's PLANNED lanes are copper
    only to the buses it stands against; its ends on its bench and its laid copper are copper to every bus. `every`: each
    bus's plan, whatever the order -- to a move of copper that is no bus's own, which they all planned round where it stood"""
    me = _me()
    mode = awx_settings.get('JOINT_FOREIGN')
    if me is None or mode not in ('all', 'finished'):
        return 0
    jd, bus, (q, cx, cy) = me
    d = os.path.join(jd, 'lanes')
    if not os.path.isdir(d):
        return 0
    # (JOINT_FINISHED: the buses ended when a round's first solve read them -- the coupled solve builds that solve's
    # model again, and a bus ending between the two made it another model)
    fin = awx_settings.get('JOINT_FINISHED')
    fin = None if fin is None else {b_ for b_ in fin.split(',') if b_}
    from kicad_parser import Segment, Via
    from coherent_nets import namer
    import pairs as _pairs
    import rules as _rules
    R = _rules.active()
    sn = namer(pcb)
    by = {}
    for i, n in pcb.nets.items():
        if n.name:
            by.setdefault(sn(n.name), i)
    base = {b_: legs[0] for b_, legs in _pairs.pair_names(sorted(by), admit_all=True).items()}
    w_pair = _pairs.pitch(R.track) + R.track
    ordr = order()
    n_ = 0
    # (pinned reads, JOINT_PINS: each peer's version the protocol names, else the last it published)
    pinned = None
    if awx_settings.get('JOINT_PINS') is not None:
        pinned = dict(kv.split('=', 1) for kv in awx_settings.get('JOINT_PINS').split(';') if '=' in kv)
    for f in sorted(os.listdir(d)):
        if not f.endswith('.json') or f.startswith('.') or f == f'{bus}.json':
            continue
        if mode == 'finished' and (f[:-len('.json')] not in fin if fin is not None else
                                   not os.path.isfile(os.path.join(jd, f[:-len('.json')] + '.finished'))):
            continue
        src_ = os.path.join(d, f)
        if pinned is not None and f[:-len('.json')] in pinned:
            src_ = pinned[f[:-len('.json')]]
            if not src_:
                continue                        # (the peer had published nothing by then)
        try:
            doc = json.load(open(src_))
        except (OSError, ValueError):
            continue
        bench = doc.get('bench') or {}
        plan = {} if ordr and not every and not doc.get('laid') and not stands(f[:-len('.json')], bus, ordr) else doc
        for row in (plan.get('pieces') or []) + (bench.get('pieces') or []):
            x0, y0, x1, y1, L, ln = row[:6]
            nid = by.get(ln) if ln in by else by.get(base.get(ln))
            if nid is None:
                continue
            w = row[6] if len(row) > 6 else (w_pair if ln in base and ln not in by else R.track)
            a, b = _turn((x0, y0), q, cx, cy), _turn((x1, y1), q, cx, cy)
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
                continue
            pcb.segments.append(Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w, layer=L,
                                        net_id=nid, uuid=f'joint-{doc.get("bus")}-{n_}'))
            n_ += 1
        for row in (plan.get('vias') or []) + (bench.get('vias') or []):
            x, y, ln = row[:3]
            nid = by.get(ln) if ln in by else by.get(base.get(ln))
            if nid is None:
                continue
            sz = row[3] if len(row) > 3 else (R.via_size + (_pairs.pitch(R.track) if ln in base and ln not in by
                                                            else 0.0))
            p = _turn((x, y), q, cx, cy)
            pcb.vias.append(Via(x=p[0], y=p[1], size=sz, drill=R.via_drill, layers=['F.Cu', 'B.Cu'],
                                net_id=nid, uuid=f'joint-{doc.get("bus")}-v{n_}'))
            n_ += 1
    return n_
