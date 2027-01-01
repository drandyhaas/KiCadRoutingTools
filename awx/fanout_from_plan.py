#!/usr/bin/env python3
"""fanout_from_plan.py -- what a bus's stages read of an array's fanout: the ends of the run's nets on a board (ends_of),
a ball's escapes at the source (source_menu: a crowded end's ball escaped again, ends_reescape), the room a pair needs past
an exit (pair_exit_clear), the tie vias at the balls with a pad of their own net under them (tie_vias_under), and a stage's
board given its project and rules (copy_pro)."""
import math
import contextlib
import io
import os
import awx_settings
import collections
import sys


HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
sys.path.insert(0, HERE)
import braid as te  # noqa: E402
import escape_moves as em  # noqa: E402
import source_realize as sr  # noqa: E402
import rules as _rules  # noqa: E402  ONE source for every design rule
import route_layers  # noqa: E402  the routing layers: the escapes' runs may take any of them

# SRC_CLIMB=k: the SOURCE menu also offers CLIMBS -- a dog-bone or via-in-pad
# whose run first travels up to k pitches along a gap under the array and
# leaves the face at a chosen row or column (escape_moves.enumerate_moves
# climb=); 0 = none. With SRC_RUN_INNER, six: a ball in the middle of a
# shared array whose only ways toward its destination were a surface run
# out of the far half, through another bus's balls, leaves by a dog-bone and
# a run on an inner layer under the array, as the human's does.
SRC_CLIMB = int(awx_settings.get('SRC_CLIMB', '6'))
# SRC_RUN_INNER=1 (more routing layers than two): a source via's run -- in its pad, a dog-bone, a climb -- may lie on
# the board's inner SIGNAL layers where it cannot on B.Cu (escape_moves run_layers): the human's escapes reorder the
# lanes under the array on the free inner layers, where the back layer holds the passives under it. 0 = the menu
# as on two layers
SRC_RUN_INNER = (awx_settings.get('SRC_RUN_INNER') or '1') == '1'

from escape_moves import DIRS, LAYERS  # noqa: E402  -- ONE source


def drc_side_net(side, keys=None):
    """The net of one side of a check_drc violation line, by the whole route's name (`keys`, coherent_nets.net_keys),
    else by its last part: the kind prefix (`Seg:`, `Pad:`) and the TRAILING annotations stripped (`(REF.PAD)`,
    `[SHORT]`, `(drill hole clearance)`) -- never split on whitespace: a board's nets may be `/DDR3 16x1/SDQ2`, so a
    space split yields `DDR3`."""
    import re as _re
    from coherent_nets import key_of
    side = side.strip()
    if ':' in side[:6]:
        side = side.split(':', 1)[1]
    for _ in range(3):
        side = _re.sub(r'\s*\[[^\]]*\]\s*$', '', side)
        side = _re.sub(r'\s*\([^)]*\)\s*$', '', side)
    return key_of(side.strip(), keys)


def copy_pro(src_board, dst_board):
    # every sibling: the project, and the .kicad_dru's per-layer rules (#498) a bus step on inner layers must keep
    from copy_board import copy_siblings
    copy_siblings(src_board, dst_board)
    # (WHERE THE STEP KEEPS THE BOARD'S OWN RULES ITS PROJECT STAYS AS IT CAME on every board between: lowered to this stage's sizes, hole distance and all, the step's own grades passed what the
    # chain then refused the whole step for, and an inner route step, told to keep the board's rules, read the lowered ones as its and set a 0.25 mm via on a board that allows 0.3)
    import route_bus
    if route_bus.keeps_board_rules():
        return
    # ...and stamp the floor this stage fans out at (0.1 / 0.1 / the braid's
    # via), lower-only, as the
    # production CLIs do: a bare copy was not enough (a Default class
    # clearance of 0.0 rode down every chain step).
    try:
        from fix_kicad_drc_settings import fix_project_for_output
        fix_project_for_output(dst_board, src_board, clearance=te.SPEC_CLEARANCE,
                               track_width=sr.FAN_TRACK,
                               via_diameter=te.VIA_SIZE, via_drill=te.VIA_DRILL,
                               verbose=False)
    except Exception as e:
        print(f'  project floor NOT stamped: {e}', flush=True)


def _drop_tie_siblings(tmp):
    # the writer seeds a temp board's siblings beside it (#1286); the shipped board keeps its own
    from copy_board import SIBLING_EXTS
    for ext in SIBLING_EXTS:
        try:
            os.unlink(tmp[:-len('.kicad_pcb')] + ext)
        except OSError:
            pass


def dedupe_climbs(moves):
    """One CLIMBED candidate per (kind, face, layer, exit row) -- the cheapest
    by (vias, run length) -- the plain candidates untouched, in the menu's
    own order (the CP-SAT model is built in it). enumerate_moves emits a
    climb per (start site, gap side, half-pitch step), so one exit row
    arrives four to six ways that differ only in the run's first bend;
    measured at K28 with DST_CLIMB=2: 2812 berth candidates and 718k
    pairwise exclusions, the solve stopping worse than without climbs and
    routing 42 against 34; deduped 1361. Inert when no move climbs."""
    best = {}
    for m in moves:
        if not getattr(m, 'climb', 0):
            continue
        ax = 0 if m.direction in ('up', 'down') else 1
        k = (m.kind, m.direction, m.layer, round(m.exit_pt[ax], 2))
        c = (m.vias, sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b, L in m.legs))
        if k not in best or c < best[k][0]:
            best[k] = (c, m)
    keep = {id(v[1]) for v in best.values()}
    return [m for m in moves if not getattr(m, 'climb', 0) or id(m) in keep]


def ends_of(pcb, names, dest):
    """the ends of the run's nets `names` on ONE board: a namespace of `byname` (coherent_nets.by_key), `ends` {net: (its
    launch, its landing, its destination part)} (braid.endpoints), `src_pad` / `dst_pad` {net: pad}, `sref` the source,
    `dref` the destination -- the first of `dest`'s parts, `A+B` naming several -- and `dests` them all"""
    import types
    from coherent_nets import by_key
    _nol = sorted(set(route_layers.layers()) - set(pcb.board_info.copper_layers or ()))
    if _nol:
        raise SystemExit(f'the bus: ROUTE_LAYERS names {", ".join(_nol)}, which the board has not (its copper layers: '
                         f'{", ".join(pcb.board_info.copper_layers or ())})')
    byname = by_key(pcb)
    # (each net's two ends told apart by the run's destination: on a board both arrays are fanned on -- a round's bench,
    # its crowded ends escaped again -- the source's free end is no longer the only one, and the first found was taken
    # for the tooth)
    ends = te.endpoints(pcb, names, byname, dest_ref=dest or None)
    dests = te.dest_refs(dest or '')
    dref = dests[0] if len(dests) > 1 else ends[names[0]][2]
    src_pad, dst_pad = {}, {}
    for nm in names:
        nid, net = byname[nm]
        fp = pcb.footprints[ends[nm][2]]
        bx, by = ends[nm][1]
        # (the net's OWN pad there, the nearest of them: a two-sided edge connector's fingers stand on each other, one
        # on each face, and the nearest pad of any net was the other face's -- another net's)
        dst_pad[nm] = min([p for p in fp.pads if p.net_id == nid] or fp.pads,
                          key=lambda p: (p.global_x - bx) * (p.global_x - bx) + (p.global_y - by) * (p.global_y - by))
        others = [p for p in net.pads if p.component_ref != ends[nm][2]]
        if len(others) > 1:
            # the source pad is the one the net's source stub leaves (its copper walked from the launch point), not
            # the first other pad: a pair's termination part between the arrays carries a pad of the net too, and first
            # in the net's pad order it took the source's place
            own = te._owner(ends[nm][0], [s for s in pcb.segments if s.net_id == nid], others)
            others.sort(key=lambda p: p.component_ref != own)
        src_pad[nm] = others[0] if others else None
    refs = collections.Counter(p.component_ref for p in src_pad.values() if p is not None)
    return types.SimpleNamespace(byname=byname, ends=ends, src_pad=src_pad, dst_pad=dst_pad,
                                 sref=max(refs, key=refs.get), dref=dref,
                                 dests=[dref] + [r_ for r_ in dests[1:] if r_ != dref] if len(dests) > 1 else [dref])


def source_menu(pcb, names, dest, lane):
    """(ends_of the run's nets `names` on `pcb`, the legal escapes of net `lane`'s ball at the source) -- escape_moves' menu
    priced against copper outside the run (ends_reescape: a crowded end's ball escaped again)"""
    E = ends_of(pcb, names, dest)
    byname, p = E.byname, E.src_pad[lane]
    nid = byname[lane][0]
    if p is None or p.component_ref != E.sref:
        return E, []
    kids = {byname[n][0] for n in names}
    cache = {}

    def obs(layer):
        if layer not in cache:
            cache[layer] = te.build_obstacles(pcb, nid, kids, layer)
        return cache[layer]
    # an escape on the outer layers (route_layers.escape_layers: a via's run on an inner layer is the solve's), its via
    # clear on every copper layer it stands through where the run may take an inner one
    RL = route_layers.layers()
    via_layers = list(pcb.board_info.copper_layers or ()) if len(RL) > 2 else None
    sgrid = em.grid_of(pcb.footprints[E.sref], pcb)
    # a tooth on the source's FAR face (the one facing away from the destination), or on a SIDE face, only from a ball in
    # the array's half beside that face. (Every destination's pads, where there are several: the far face faces away from
    # them all)
    dp = [(q.global_x, q.global_y) for r_ in sorted({E.ends[n][2] for n in names}) for q in pcb.footprints[r_].pads]
    sp = [(q.global_x, q.global_y) for q in pcb.footprints[E.sref].pads]
    fx, fy = (sum(v[k] for v in dp) / len(dp) - sum(v[k] for v in sp) / len(sp) for k in (0, 1))
    near = max(DIRS, key=lambda d_: DIRS[d_][0] * fx + DIRS[d_][1] * fy)
    box = sgrid.bbox

    def beside(d_):
        ax = 0 if DIRS[d_][0] else 1
        return ((p.global_x, p.global_y)[ax] - (box[ax] + box[ax + 2]) / 2) * DIRS[d_][ax] >= -1e-6

    def moves(run_layers):
        # (the straight escape along the ball's own line too: `straight`)
        got = em.enumerate_moves(
            p, sgrid, route_layers.escape_layers(pcb.board_info.copper_layers), lambda a, b, L: obs(L).seg_clear(a, b),
            lambda q, L: not any((obs(L_).point_violation(q, pad=(te.VIA_SIZE - te.TRACK) / 2) or [0])[0]
                                 for L_ in (via_layers or (L,))),
            climb=SRC_CLIMB, straight=True, net=lane, run_layers=run_layers)
        return [m for m in dedupe_climbs(got) if m.direction == near or beside(m.direction)]
    # the inner signal layers a via's run may take, the routing layers no plane fills (SRC_RUN_INNER) -- and a ball with NO
    # via escape on those (another step's copper across every via's run on the outer layers): its via's run on every inner
    # routing layer, a plane's too
    inner = tuple(L for L in RL if L not in ('F.Cu', 'B.Cu'))
    kinds = route_layers.plane_kinds(pcb, RL) if len(RL) > 2 else {}
    out = moves(tuple(L for L in inner if kinds.get(L, '-') == '-') if SRC_RUN_INNER else ())
    if inner and not any(m.vias for m in out):
        out = out + [m for m in moves(inner) if m.vias and any(L in inner for _a, _b, L in m.legs)]
    # (a PAIR's leg: the moves with room for the pair at the exit, against copper outside the run; all where none has it)
    import pairs as _pairs
    mate = next((o for pr in _pairs.pair_names(names).values() for n, o in (pr, pr[::-1]) if n == lane), None)
    if mate in byname:
        out = [m for m in out if pair_exit_clear(pcb, nid, byname[mate][0], m, free=kids)] or out
    return E, out


PAIR_EXIT_REACH = 1.2


def pair_exit_clear(pcb, nid, other, m, reach=None, free=(), layer=None, skip=frozenset()):
    """A pair leg's move has ROOM FOR THE PAIR at its exit (2026-09-20):
    the ray from its exit point along its escape direction, `reach` mm
    (the pose router's setback ladder reaches 1.09), is clear of static
    foreign copper on the move's layer at the leg's own line and a pair
    pitch either side of it -- where the partner leg may run
    (braid.build_obstacles: every foreign pad, segment and via, inflated
    by clearance and half a track; the partner is not foreign). A single
    lane's exit is checked by the engine only to the tooth's tip, and a
    pair's pose needs a millimetre more: on the zynq bench C105, a
    back-side capacitor 0.6 mm in front of DQS0's tooth, refused every
    pose at every setback. `free`: nets whose segments are no obstacle
    here -- the run's own stubs, which move with the ends search and whose
    options it tests against the pair's itself. `layer`: the layer to
    check (the move's own by default). On more routing layers than two a
    VIA move's run is laid on the layer the solve gives it (the relayer):
    room on any one of them is room. `skip`: the parts the pair itself
    runs to, their pads no copper here (braid.build_obstacles)."""
    import pairs as _pairs
    if reach is None:
        reach = PAIR_EXIT_REACH
    if reach <= 0 or getattr(m, 'exit_pt', None) is None:
        return True
    if layer is None and getattr(m, 'kind', 'surface') != 'surface':
        rl_ = route_layers.layers()
        if len(rl_) > 2:
            return any(pair_exit_clear(pcb, nid, other, m, reach, free, layer=L_, skip=skip)
                       for L_ in [m.layer] + [L_ for L_ in rl_ if L_ != m.layer])
    mp = te.build_obstacles(pcb, nid, {nid, other} | set(free), layer or m.layer, skip_refs=skip)
    d = DIRS.get(m.direction)
    if d is None:
        return True
    n = (-d[1], d[0])
    pitch = _pairs.pitch(te.TRACK)
    # the leg's own line must be clear, and the partner's line on ONE side
    # of it (either): a leg running along the array's edge has the balls
    # on one side and room on the other, which is where the partner goes
    side_ok = {1: True, -1: True}
    k = 1
    while k * 0.1 <= reach + 1e-9:
        x = m.exit_pt[0] + d[0] * 0.1 * k
        y = m.exit_pt[1] + d[1] * 0.1 * k
        if mp.point_violation((x, y)):
            if awx_settings.get('PLAN_PAIR_EXIT_DEBUG'):
                print(f'    exit blocked: {m.net} {m.kind}/{m.direction}/{m.layer[0]} at {0.1 * k:.1f} mm on its own line')
            return False
        for sg in (1, -1):
            if side_ok[sg] and mp.point_violation((x + n[0] * pitch * sg, y + n[1] * pitch * sg)):
                side_ok[sg] = False
        if not (side_ok[1] or side_ok[-1]):
            if awx_settings.get('PLAN_PAIR_EXIT_DEBUG'):
                print(f'    exit blocked: {m.net} {m.kind}/{m.direction}/{m.layer[0]} at {0.1 * k:.1f} mm on both sides')
            return False
        k += 1
    return True


def tie_stand_ins(pcb, names, byname, dst_pad):
    """the TIE VIAS' sites (tie_vias_under: a ball with a pad of its own net under it is tied by a via at the ball once
    its berth is laid) as stand-in vias, each its net's, for a plan of the destination's escapes (group_ends: the
    field's menus measured round them) -- the other nets' escapes go round each as round any via.
    Unknown to the plans, the zynq7020's DDR_CK_P escaped by a via in its pad and a run along its ball row across
    DDR_CK_N's ball, the tie via was laid on that run, and the bus handed on a short"""
    from kicad_parser import Via
    with contextlib.redirect_stdout(io.StringIO()):
        sites = tie_vias_under(pcb, list(names), byname, dst_pad, [], log=lambda *a_: None)
    return [Via(x=t['x'], y=t['y'], size=t['size'], drill=t['drill'], layers=['F.Cu', 'B.Cu'], net_id=t['net_id'],
                locked=True) for t in sites]


def tie_site(ball, net):
    """(x, y): where the TIE VIA of destination ball `ball` stands (tie_vias_under) -- at the ball, nudged toward the
    first pad of its `net` under it within the ball's own slack, so the barrel's far annulus lies in the pad's copper;
    None where no pad of its net lies under it"""
    import pairs as _pairs
    if ball is None:
        return None
    under = [q for q in net.pads if _pairs.under_pad(ball, q, te.VIA_SIZE)]
    if not under:
        return None
    q = under[0]
    r_ball = min(ball.size_x, ball.size_y) / 2
    bx, by = ball.global_x, ball.global_y
    slack = max(r_ball - te.VIA_SIZE / 2, 0.0)
    dx, dy = q.global_x - bx, q.global_y - by
    d = math.hypot(dx, dy)
    if d <= 1e-9:
        return bx, by
    m = min(slack, d)
    return bx + dx / d * m, by + dy / d * m


def hole_apart(pcb):
    """how far two holes' rims keep apart on this run (mm): the run's own rule, else the board's (min_hole_to_hole), no less than the fab's"""
    from list_nets import board_constraint
    from routing_defaults import HOLE_TO_HOLE_CLEARANCE
    got = _rules.active().hole_to_hole
    if got is None and getattr(pcb, 'source_path', ''):
        got = board_constraint(pcb.source_path, 'min_hole_to_hole')
    return max(got or 0.0, HOLE_TO_HOLE_CLEARANCE)


def tie_vias_under(pcb, nms, byname, dst_pad, vias_add, log=print):
    """A TIE VIA for every destination ball with a pad of its OWN net under
    it on the other layer (a back-side termination under a DDR clock ball,
    pairs.under_pad): the escape is whatever the plan chose; the pad is
    served by a via at the ball -- nudged toward the pad's centre within
    the ball's own slack, so the barrel's far annulus lies in the pad's
    copper -- unless a via of the net already stands in the ball (a
    via-in-pad escape ties it by itself). Checked clean of foreign pads
    on either layer and of every drill (its own net's too, by the board's
    hole-to-hole rule: hole_apart) before it is added;
    a graze leaves the pad open and says so. Returns via dicts for
    add_tracks_and_vias_to_pcb."""
    import pairs as _pairs
    out, holes = [], hole_apart(pcb)
    for nm in nms:
        nid, net = byname[nm]
        ball = dst_pad.get(nm)
        if ball is None:
            continue
        under = [q for q in net.pads if _pairs.under_pad(ball, q, te.VIA_SIZE)]
        if not under:
            continue
        r_ball = min(ball.size_x, ball.size_y) / 2
        bx, by = ball.global_x, ball.global_y
        if any(v['net_id'] == nid and math.hypot(v['x'] - bx, v['y'] - by) <= r_ball for v in (vias_add or [])) \
                or any(v.net_id == nid and math.hypot(v.x - bx, v.y - by) <= r_ball for v in pcb.vias):
            continue
        q = under[0]
        x, y = tie_site(ball, net)
        need = te.VIA_SIZE / 2 + sr.FAN_CLEAR
        bad = None
        for fp in pcb.footprints.values():
            for p in fp.pads:
                if p.net_id == nid:
                    continue
                if p.pad_type == 'np_thru_hole' or p.drill > 0:
                    if math.hypot(p.global_x - x, p.global_y - y) < (p.drill + te.VIA_DRILL) / 2 + holes - 1e-6:
                        bad = f'the hole of {fp.reference}.{p.pad_number}'
                        break
                if p.pad_type == 'np_thru_hole':
                    continue
                ex, ey = _pairs.into_pad(x - p.global_x, y - p.global_y, _pairs.pad_tilt(p))
                ex, ey = max(abs(ex) - p.size_x / 2, 0.0), max(abs(ey) - p.size_y / 2, 0.0)
                if math.hypot(ex, ey) < need - 1e-6:
                    bad = f'pad {fp.reference}.{p.pad_number}'
                    break
            if bad:
                break
        if not bad:
            # (a track of another net, on any layer: the via is a barrel on every one -- unchecked, the zynq7020's
            # DDR_CK_N tie was laid on DDR_CK_P's escape run along its ball row, a short the bus handed on)
            for sg in pcb.segments:
                if sg.net_id != nid and getattr(sg, 'graphic', False) is False and \
                        _pairs._pt_seg((x, y), (sg.start_x, sg.start_y), (sg.end_x, sg.end_y)) \
                        < need + sg.width / 2 - 1e-6:
                    bad = f'a track of {pcb.nets[sg.net_id].name if sg.net_id in pcb.nets else sg.net_id}'
                    break
        if not bad:
            for v in list(pcb.vias) + list(vias_add or []):
                vx, vy = (v.x, v.y) if hasattr(v, 'x') else (v['x'], v['y'])
                vn = v.net_id if hasattr(v, 'net_id') else v['net_id']
                vs = v.size if hasattr(v, 'size') else v['size']
                vd = v.drill if hasattr(v, 'drill') else v['drill']
                dd = math.hypot(vx - x, vy - y)
                if dd < 1e-6:
                    continue
                if vn != nid and dd < need + vs / 2 - 1e-6:
                    bad = 'a via'
                    break
                if dd < (vd + te.VIA_DRILL) / 2 + holes - 1e-6:
                    bad = 'a drill'
                    break
        if bad:
            log(f'  {nm}: {q.component_ref}.{q.pad_number} lies under the ball, but a tie via there '
                f'grazes {bad} -- left open')
            continue
        out.append({'x': round(x, 4), 'y': round(y, 4), 'size': te.VIA_SIZE, 'drill': te.VIA_DRILL,
                    'layers': list(LAYERS), 'net_id': nid})
        log(f'  {nm}: tie via at ({x:.2f},{y:.2f}) serves {q.component_ref}.{q.pad_number} under the ball')
    return out

