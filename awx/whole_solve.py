"""whole_solve.py OUT.json -- the WHOLE-ROUTE crossing and layer solve (CP-SAT), one permutation: the launch order
-> the berths' order round the destination's pad box (unrolled from a cut on its far face between the branches).
Each lane's route is ONE
coordinate u: trunk s from its entry (its tooth's projection) to the handoff, then its ring (u = handoff + s_b -
ring start) to its berth; a head lane's trunk s to its berth. Every inverted pair crosses once, at a u both share
(a pair in one branch may cross on the ring, up to the earlier leg); the braid triple rule over ALL triples;
each lane's crossings a pitch apart along its track (a stayer), or less for a sweep (a mover), and a pair's two
crossings of opposite ways its turning run and a pitch apart (no zigzag it cannot turn); up to KMAX changes per lane,
each a via's half-room from its own crossings and a via's room apart, a single's a change's room from both its ends
(END_ROOM) and a pair's its dive room; no crossing and no change in the band along the source's near face
(FACE_ROOM), where the teeth stand; neighbouring lanes' changes -- neighbours at either end, or two that cross --
staggered along the route so their vias clear; tooth layer at the start, berth layer at the end. Objective: the nets
over two vias first, then the vias, then HISTORY congestion (the crossings and changes in the places earlier rounds'
audits found the plan short, HIST).

The bench from BENCH / NETS / DEST (whole_ctx). HINT=SOLVE.json warm-starts from an earlier solve; CUTS=GEO.json,..
adds the geometry's cuts (whole_geo: the islands a lane could not be kept off, the changes it could not give their
room). HIST=HOT.json,.. prices the places earlier audits found short (whole_gate --hot). The solve is bounded in WORK,
not time: counts of CP-SAT's interleaved batches, its workers pinned and sharing no clauses, so the same model gives
the same answer on every run, later on a slower machine. A re-solve's warm start is laid out whole first (every
variable hinted), then the BOUND-RAISING workers run a probe of PROBE_BATCHES batches (10): their plan meeting
their bound is the solve. Else the PLAN-FINDING workers run on from the probe's plan and bound, ONE search of at most
SOLVE_BATCHES (100). Each stops sooner when the vias are proved (the plan's vias no more than the bound's whole
vias), and the probe, once it has a plan, when it STALLS (SOLVE_STALL of its own model reductions in a row with no
better plan or bound: events of the search, never a clock). Under SOLVE_WINDOWS=1 (whole_route's loop: its whole
re-solve) the search is in WINDOWS instead -- WINDOW_LANES neighbouring lanes searched again at a time, every other lane
held, then WINDOW_FULL batches of the whole model from their plan (solve's windows()). Only a plan PROVED optimal in its
vias is written;
one the search could not prove is no plan -- except under SOLVE_UNPROVED=1 (a round's first solve in whole_route,
which never ends with nothing): the best plan found is written marked 'proved': false, with the nets it leaves over
two vias ('over_nets'), and never as a floor for a later solve. Under SOLVE_CROWD=1 (that solve too) a model with NO
plan is solved again as its CROWD diagnosis, and the lanes whose crossings the ends leave no room for are written to
OUT.crowded.json (solve(crowd=True))."""
import sys, os, re, itertools, collections, json, math, hashlib, time
import awx_settings
import bus_events
import cp_seed  # noqa: E402  (every CP-SAT solve under the bus step's seed)
import board_rules
import whole_ctx
from whole_ctx import REGION_REACH, REGION_W
import whole_frame
import route_layers
from ortools.sat.python import cp_model
import numpy as np
import braid as bd
import change_places
import pairs as _pairs
# every length below is in the design rules' own units: track, clearance, via size, a via's room, the lane pitch
TRK, CLR, VIA, VNEED, PITCH = bd.TRACK, bd.CLEAR, bd.VIA_SIZE, bd.VIA_NEED, bd.LANE_MIN
LEGROOM = PITCH                        # a peeling leg crosses, then still runs a pitch to its berth
VR_STAY = 1.1                          # a change's room from a stayer's crossing: its via is passed at an angle
KMAX = 3                               # layer changes per lane at most (every proved plan K15-K51 has 2 at most: a
                                       # fourth only widened the model -- K51 proved in 37 s at 3 with SUBSOLVERS)
GRID = PITCH / 5                       # the solve's time grid: a fifth of the lane pitch
FINER = 2                              # ...and that many times finer for a model with no plan on it (main)
MARG = CLR                             # a crossing starts a clearance past both lanes' terminals (a lane leaving its tooth may cross at once)
# a crossing's room along each lane: a STAYER's crossings a pitch apart, a MOVER's (a sweep crossing a bundle nearly
# across the spine, its slope up to K_SWEEP) PITCH / sqrt(1 + K^2) apart along s; the geometry keeps the real pitch
K_SWEEP = 4.0
W_V = 10 ** 6                          # per via: vias first (an integer: the objective stays CP-SAT's exact one)
W_OVER_X = 5                           # each via a net carries past two costs this many vias MORE (whole_ends.W_OVER)
SOLVE_BATCHES = 100                    # CP-SAT interleaved batches: the plan-finders' most
PROBE_BATCHES = 10                     # the bound-raising workers' (run)
FIND_LNS_BATCHES = 50                  # (more routing layers than two, finders_split) the plan-finders' first search,
#                                        of their SOLVE_BATCHES, every neighbourhood worker on; the rest FIND_LNS_KEEP's
FIND_LNS_KEEP = ['graph_arc_lns', 'graph_var_lns']  # ...the neighbourhood workers the second search keeps, alone
FIRST_BATCHES = (100, 50, 100)          # a fresh solve's FIRST PLAN in two steps (below), its steps' batches: the layer
#                                         rule off, the layer puzzle, the places
PLANE_BATCHES = 20                     # the plane tie's search (_plane_tie), batches at most
PIN_W = 100                            # a lane on an outer layer across another part's pin's front, in vias a pin:
                                       # W_FIRM's, the pin's only way out on its layer gone (a passage overfilled)
PIN_PARTS = 8                          # ...a part of this many pads or more (an IC, a connector -- not a passive)
PIN_ASPECT = 1.5                       # ...a pin this many times as long as it is wide (a row's -- not a ball)
PIN_ROWS = 2                           # ...its front this many via sites deep (a fine-pitch row's vias stand in two)
SOLVE_WORKERS = 4
CHECK_WORK = 30.0                       # a check's deterministic work limit (solve(check=True)): past it, no verdict
CHECK_WORK_BATCHES = 8                  # ...the same check on the solve's workers, its interleaved batches: CHECK_WORK's
#                                         reach on a 9k-variable model (a first batch 0.5 of work, each after it 4); a
#                                         large model's first is 11 and each after it 5 to 7, so 30 of work is 4 batches
CHECK_BATCHES = 60                    # ...and, with no verdict from it, the batches of the same question on the solve's own workers
CHECK_RULES_MAX = 80                    # (rules=True) the core's rules dropped in turn to minimize it, at most --
#                                         and in all no more work than the verdict's own (core_minimal)
CHECK_RULES_CORES = 4                   # (rules=True) the small cores sought after the first, at most
CHECK_RULES_SMALL = 2                   # ...a small core: this many rules or fewer
# ...running these: two LP workers (the default and the strongest relaxation), core-based search and the objective's
# lower-bound search. The default four ran nothing that raises the bound, and a plan's vias are proved from below: K51's
# first solve stopped unproved at 421 s (best 56 vias, bound 40), with these it proves 42 in 141 s, K41 in 17 s (38)
SUBSOLVERS = ['default_lp', 'max_lp', 'core', 'objective_lb_search']
# ...and when they cannot prove it, the PLAN-FINDING workers the first four leave out, with core-based search to close
# the proof from their plan (the finders alone found K51-on-the-human's-fanout's plan and left its bound where it was)
FALLBACK = ['quick_restart', 'no_lp', 'core']


def det_work(s):
    """the DETERMINISTIC work a CP-SAT solver's last solve took (its response's deterministic_time): CP-SAT's own
    measure of the search, the same on every run of one model and parameters, where its wall seconds are the machine's"""
    return float(s.response_proto.deterministic_time)


def core_minimal(m, keep, lits, held, budget):
    """THE RULES CORE MINIMIZED, IN NO MORE WORK THAN `budget` (solve's check, rules=True): `keep` the core's rules as
    CP-SAT's verdict named them (its sufficient assumptions -- a core as it stands), `lits` each rule's assumption
    literal, `held` the literals held throughout (every crossing's window). Each rule dropped in turn -- its literal set
    free -- and kept out when the rest still has no plan; each such probe on one worker, at most CHECK_WORK / 6 of
    deterministic work and never more than the budget leaves. The budget is the verdict's own work: a check no slower
    than the search it checks, its minimization included. The rules it does not get to, and those a probe could not
    decide, are KEPT -- the verdict's core holds without them dropped. Returns (the rules kept, the probes' statuses as a
    Counter, the work spent, the rules left unasked)"""
    keep = list(keep)
    st, spent = collections.Counter(), 0.0
    todo = list(keep)[:CHECK_RULES_MAX]
    for i_, k_ in enumerate(todo):
        left = budget - spent
        if left <= 0:
            return keep, st, spent, len(todo) - i_
        m.ClearAssumptions()
        m.AddAssumptions(held + [lits[k2_] for k2_ in keep if k2_ != k_])
        s2_ = cp_seed.solver()
        s2_.parameters.num_workers = 1
        s2_.parameters.max_deterministic_time = min(CHECK_WORK / 6, left)
        r_ = s2_.Solve(m)
        spent += det_work(s2_)
        st[s2_.StatusName(r_)] += 1
        if r_ == cp_model.INFEASIBLE:
            keep.remove(k_)
    return keep, st, spent, 0


def cores_after(m, core, lits, inv, held, budget):
    """THE SMALL CORES AFTER THE FIRST, IN NO MORE WORK THAN `budget` (solve's check, rules=True, after core_minimal --
    the two share the verdict's work): `core` the first core's rules, set free; the rest asked again with every other
    rule held (`lits` each rule's literal, `inv` a literal's index to its rule, `held` the literals held throughout),
    and while it still has no plan the core that ask names, made minimal as core_minimal does, taken when it is small
    (CHECK_RULES_SMALL rules or fewer, a lane's own rule or two) and set free in turn -- at most CHECK_RULES_CORES of
    them. Each ask at most CHECK_WORK of work (a probe CHECK_WORK / 6) and never more than the budget leaves; a probe
    the budget does not reach keeps its rule, an ask it does not reach finds no core. Returns (every core's rules, the
    first's first, the work spent)"""
    all_, free_, spent = list(core), set(core), 0.0
    for _it in range(CHECK_RULES_CORES):
        if budget - spent <= 0:
            break
        m.ClearAssumptions()
        m.AddAssumptions(held + [v_ for k_, v_ in lits.items() if k_ not in free_])
        s3_ = cp_seed.solver()
        s3_.parameters.num_workers = 1
        s3_.parameters.max_deterministic_time = min(CHECK_WORK, budget - spent)
        r3_ = s3_.Solve(m)
        spent += det_work(s3_)
        if r3_ != cp_model.INFEASIBLE:
            break
        nxt_ = [inv[i_] for i_ in s3_.SufficientAssumptionsForInfeasibility() if i_ in inv]
        if not nxt_ or len(nxt_) > 2 * CHECK_RULES_SMALL:
            break
        for k_ in list(nxt_):
            if budget - spent <= 0:
                break
            m.ClearAssumptions()
            m.AddAssumptions(held + [lits[k2_] for k2_ in nxt_ if k2_ != k_])
            s4_ = cp_seed.solver()
            s4_.parameters.num_workers = 1
            s4_.parameters.max_deterministic_time = min(CHECK_WORK / 6, budget - spent)
            r4_ = s4_.Solve(m)
            spent += det_work(s4_)
            if r4_ == cp_model.INFEASIBLE:
                nxt_.remove(k_)
        if len(nxt_) > CHECK_RULES_SMALL:
            break
        all_ += nxt_
        free_ |= set(nxt_)
    return all_, spent


def finders_alone(subs, layers):
    """True for the plan-finders' own workers (FALLBACK, by what the list names) on TWO routing layers: their search
    runs with CP-SAT's neighbourhood workers off (solve's `once`). The bound-raising probe and a window's search
    keep theirs, and so does every search on more layers -- there the neighbourhood searches find the plans"""
    return layers == 2 and list(subs) == FALLBACK


def finders_split(layers):
    """True where the plan-finders' SOLVE_BATCHES are two searches (solve): on more routing layers than two,
    FIND_LNS_BATCHES with every neighbourhood worker, then the rest from the first's plan and bound with the
    neighbourhood workers FIND_LNS_KEEP alone beside the complete searches. On two layers one search, the complete
    searches alone (finders_alone)"""
    return layers > 2


FACE_ROOM = 2 * VNEED                 # the band along the source's near face: a change's room along its lane
W_BETWEEN = W_V // 10                 # a change BETWEEN the ends, over the via it is: it needs a place among the lanes that the plan only
#                                       assumes, where an end's via has its own. Unpriced, an end's via was dropped for one between
#                                       wherever a crossing's place gained by it: the same vias, one more thing to lay
NEAR_X_MM = 8.0                       # a crossing this far past the source's near face or more is free of the face's price
SOLVE_STALL = 3                        # the search's model reductions in a row with no progress: stalled
WARM_WORK = 30.0                       # deterministic work to lay a re-solve's warm start out whole (one worker)
WINDOW_LANES = 8                       # (SOLVE_WINDOWS) a window: this many lanes, neighbours in their entry order
WINDOW_STRIDE = 4                      # ...the next window this many lanes on, so each lane is in two
WINDOW_BATCHES = 10                    # ...a window's search, at most (it proves its window optimal well within)
WINDOW_FULL = 4                        # ...then the whole model's search from the windows' plan
W_FIRM = 100 * W_V                     # a broken FIRM cut (CUTS_FIRM=1, more layers than two): above everything else a
#                                        plan can buy -- the solve holds every cut it can and breaks one only where no
#                                        plan holds them all, in ONE solve (whole_route's loop: no hard pass first)
STATUS = {}                            # the last solve's outcome: 'plan', whether its search found any plan at all
W_SOFT = 3 * W_V                       # a broken SOFT cut: above a dive's two vias, below a net over two -- whole vias,
#                                        as the search's proof reads them (at two and a half, a plan holding a cut two
#                                        vias dearer than one breaking it floored to the same whole number, proved)


def _bus_prefer():
    """(this bus's preferred layers, a run off them in vias, a mm of a run off them in vias) as its group's ends model
    chose them (the group's group.json under GROUP_ENDS, its `prefer` for the bus JOINT_BUS; the run's price
    GROUP_PREFER's first, an end's, twice: a run has two; the mm's its fourth, 0 where it gives none) -- None for a
    bus alone, or a group that priced none"""
    import json
    import os
    import awx_settings
    raw, gd, bus = awx_settings.get('GROUP_PREFER'), awx_settings.get('GROUP_ENDS'), awx_settings.get('JOINT_BUS')
    if not (raw and gd and bus):
        return None
    try:
        buses = json.load(open(os.path.join(gd, 'group.json'))).get('buses') or {}
    except (OSError, ValueError):
        return None
    key = lambda n_: n_.replace('+', '_')       # noqa: E731
    pref = next((v_.get('prefer') for k_, v_ in buses.items() if key(k_) == key(bus)), None)
    vals = [float(v_) for v_ in raw.split(',')]
    return (tuple(pref), 2 * vals[0], vals[3] if len(vals) > 3 else 0.0) if pref else None


def _plane_weights(ctx, LAYN):
    """(the plane tie, _plane_tie) each routing layer's price per step of a lane's run on it, for the PLANE it splits
    (route_layers.plane_kinds): a ground plane's dearer than a power plane's, a signal layer free -- and between planes
    of one kind the one nearer F.Cu cheaper by a step. Returns ({layer: weight}, {layer: 'gnd' | 'pwr' | '-'})"""
    kinds = route_layers.plane_kinds(ctx.pcb, LAYN)
    kind = {L_: {'-': 0, 'pwr': 1, 'gnd': 2}[kinds[L_]] for L_ in LAYN}
    stack = [L_ for L_ in (ctx.pcb.board_info.copper_layers or []) if L_ in LAYN]
    rank = {}
    for kd_ in (1, 2):
        for i_, L_ in enumerate([L_ for L_ in stack if kind[L_] == kd_]):
            rank[L_] = i_
    w = {L_: (kind[L_] * (len(LAYN) + 1) + rank.get(L_, 0)) if kind[L_] else 0 for L_ in LAYN}
    return w, kinds


class _Held:
    """the main search's verdict -- its objective, its bound, its status -- and the plane tie's values"""
    def __init__(self, main, vals):
        self.main, self.vals = main, vals

    def Value(self, v):
        return self.vals.Value(v)

    def ObjectiveValue(self):
        return self.main.ObjectiveValue()

    def BestObjectiveBound(self):
        return self.main.BestObjectiveBound()

    def StatusName(self, st=None):
        return self.main.StatusName(st)

    def WallTime(self):
        return self.main.WallTime() + self.vals.WallTime()


class _Windowed(_Held):
    """(SOLVE_WINDOWS) the windows' plan -- a window's search its values and its objective, the whole model's (every
    lane in it, the rest held) -- with the whole model's bound, the full re-solve's"""
    def __init__(self, vals, bound):
        super().__init__(vals, vals)
        self.bound = bound

    def BestObjectiveBound(self):
        return self.bound


def _plane_tie(ctx, m, sv, OBJ, t, chg, YL, M, entry, end, LAYN, KMAX, Q):
    """the plan found, its runs' layers chosen again by the planes they split (_plane_weights): its crossings and
    changes held, nothing it pays allowed to grow (the objective no more than the plan's) -- a tie-break below every
    term, the mirror of an inner-layer plan resolved the same way every time. The plan's own values when no other
    layers price lower"""
    w, kinds = _plane_weights(ctx, LAYN)
    if len(set(w.values())) < 2:
        return sv
    wi = [w[L_] for L_ in LAYN]
    n0 = len(m.Proto().variables)
    terms, cur, runs = [], 0, []
    for n in M:
        if n not in YL:
            continue
        cs_, act = chg[n]
        a_ = [sv.Value(x_) for x_ in act]
        c_ = [sv.Value(x_) for x_ in cs_]
        start, e0 = Q(entry[n]), Q(end[n])
        for k in range(KMAX + 1):
            if k > 0 and not a_[k - 1]:
                break
            stop = c_[k] if (k < KMAX and a_[k]) else e0
            ln = max(0, stop - start)
            if ln:
                v_ = m.NewIntVar(0, max(wi) * ln, '')
                m.AddElement(YL[n][k], [wl_ * ln for wl_ in wi], v_)
                terms.append(v_)
                cur += wi[sv.Value(YL[n][k])] * ln
                runs.append((n, k))
            start = stop
    if not terms:
        return sv
    for v_ in t.values():
        m.Add(v_ == sv.Value(v_))
    for n in M:
        cs_, act = chg[n]
        for x_ in list(cs_) + list(act):
            m.Add(x_ == sv.Value(x_))
    m.Add(OBJ <= int(round(sv.ObjectiveValue())))
    m.ClearHints()
    for i_ in range(n0):                       # (the plan's own values: the variables the search solved)
        v_ = m.GetIntVarFromProtoIndex(i_)
        m.AddHint(v_, sv.Value(v_))
    old = {(n, k): sv.Value(YL[n][k]) for (n, k) in runs}
    m.Minimize(sum(terms))
    s_ = cp_seed.solver()
    s_.parameters.num_workers = SOLVE_WORKERS
    s_.parameters.subsolvers.extend(FALLBACK)
    s_.parameters.interleave_search = True
    s_.parameters.max_num_deterministic_batches = PLANE_BATCHES
    s_.parameters.share_glue_clauses = False
    s_.parameters.share_binary_clauses = False
    st_ = s_.Solve(m)
    ok_ = st_ in (cp_model.OPTIMAL, cp_model.FEASIBLE)
    if not ok_ or s_.ObjectiveValue() >= cur:
        print(f'   plane tie ({", ".join(f"{L_} {kinds[L_]} {w[L_]}" for L_ in LAYN)}): the plan kept '
              f'({cur}{"" if ok_ else ", no plan"}, {s_.WallTime():.1f}s)')
        return sv
    moved = sorted({n for (n, k) in runs if s_.Value(YL[n][k]) != old[(n, k)]})
    print(f'   plane tie ({", ".join(f"{L_} {kinds[L_]} {w[L_]}" for L_ in LAYN)}): {cur} -> '
          f'{s_.ObjectiveValue():.0f} [{s_.StatusName(st_)}] {s_.WallTime():.1f}s, {len(moved)} lane(s) on other layers: {", ".join(moved)}')
    return _Held(sv, s_)


def freed_of_hold(lcuts, held, own, end_layers, lane_of=None):
    """the lanes of `held` -- those a group's model holds to the layers it chose for their ends -- that the loop's
    layer cuts free of them: each has a FIRM cut against a laid track of another net (its island a net's bare name,
    none of the bus's `own`: no coupling with another bus's planned lane, no keep-out, no part's box, no wall) on a
    layer one of its ends is held on (`end_layers[lane]`, the cut's `blocked`). A cut naming a pair's leg stands for
    its pair (`lane_of`)."""
    freed = set()
    for c_ in lcuts:
        n_, isl_ = (lane_of or {}).get(c_.get('lane'), c_.get('lane')), str(c_.get('island') or '')
        if n_ in held and c_.get('firm') and isl_ and ' ' not in isl_ and isl_ not in own \
                and set(end_layers[n_]) & {int(b_) for b_ in c_.get('blocked') or ()}:
            freed.add(n_)
    return freed


def others_laid():
    """(negotiated buses, JOINT_DIR) True where EVERY other bus of the negotiation (JOINT_PEERS) stands as COPPER for
    this solve: read as laid (JOINT_FOREIGN 'finished') and named among the buses whose copper stands (JOINT_FINISHED:
    its whole route ended, or its round laid -- whole_route's joint_final). False for a bus alone, and wherever one
    other bus is still a plan"""
    bus, fin = awx_settings.get('JOINT_BUS'), awx_settings.get('JOINT_FINISHED')
    peers = {p_ for p_ in (awx_settings.get('JOINT_PEERS') or '').split(',') if p_ and p_ != bus}
    return bool(awx_settings.get('JOINT_DIR') and bus and peers and fin is not None
                and awx_settings.get('JOINT_FOREIGN') == 'finished' and peers <= {b_ for b_ in fin.split(',') if b_})


def _seg_seg(a_, b_, c_, d_):
    """two segments' least distance: 0 where they cross, else an end's against the other"""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a_, b_, c_), orient(a_, b_, d_), orient(c_, d_, a_), orient(c_, d_, b_)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(_pairs._pt_seg(a_, c_, d_), _pairs._pt_seg(b_, c_, d_), _pairs._pt_seg(c_, a_, b_),
               _pairs._pt_seg(d_, a_, b_))


def dive_clear(segments, vias, pads, nids, P, t, off_d, half, l_dive, via=None, trk=None, clr=None, holes=()):
    """does a PAIR's DIVE at `P`, its line along the unit `t`, stand clear of the copper given (`segments`, `vias`,
    `pads`: every other net's -- those of `nids`, the pair's own legs, skipped)? The dive as the pair router lays it:
    its two barrels `off_d` either side of the line, and each leg's straight run `half` either side of it, `l_dive`
    along the line each way from P. `holes`: the holes that keep a barrel farther than their copper does
    (board_rules.standing_holes)"""
    from routing_utils import point_to_pad_rect_dist
    via, trk, clr = VIA if via is None else via, TRK if trk is None else trk, CLR if clr is None else clr
    nrm = (-t[1], t[0])
    bars = [(P[0] + sg * off_d * nrm[0], P[1] + sg * off_d * nrm[1]) for sg in (-1.0, 1.0)]
    runs = [((P[0] + sg * half * nrm[0] - l_dive * t[0], P[1] + sg * half * nrm[1] - l_dive * t[1]),
             (P[0] + sg * half * nrm[0] + l_dive * t[0], P[1] + sg * half * nrm[1] + l_dive * t[1])) for sg in (-1.0, 1.0)]
    reach = max(off_d, half) + l_dive + via
    for s_ in segments:
        if s_.net_id in nids or min(math.hypot(s_.start_x - P[0], s_.start_y - P[1]),
                                    math.hypot(s_.end_x - P[0], s_.end_y - P[1])) > reach + math.hypot(
                s_.end_x - s_.start_x, s_.end_y - s_.start_y):
            continue
        a_, b_ = (s_.start_x, s_.start_y), (s_.end_x, s_.end_y)
        if any(_pairs._pt_seg(c_, a_, b_) < via / 2 + clr + s_.width / 2 for c_ in bars):
            return False
        if any(_seg_seg(r0_, r1_, a_, b_) < trk / 2 + clr + s_.width / 2 for r0_, r1_ in runs):
            return False
    for v_ in vias:
        if v_.net_id in nids or math.hypot(v_.x - P[0], v_.y - P[1]) > reach + v_.size:
            continue
        if any(math.hypot(v_.x - c_[0], v_.y - c_[1]) < via / 2 + clr + v_.size / 2 for c_ in bars):
            return False
        if any(_pairs._pt_seg((v_.x, v_.y), r0_, r1_) < trk / 2 + clr + v_.size / 2 for r0_, r1_ in runs):
            return False
    if any(i_ not in nids and math.hypot(x_ - c_[0], y_ - c_[1]) < d_ for x_, y_, d_, i_, _l in holes for c_ in bars):
        return False
    for p_ in pads:
        if p_.net_id in nids or p_.pad_type == 'np_thru_hole' or \
                abs(p_.global_x - P[0]) > reach + 2 or abs(p_.global_y - P[1]) > reach + 2:
            continue
        more_ = board_rules.pad_more(p_, clr)
        if any(point_to_pad_rect_dist(c_[0], c_[1], p_) < via / 2 + clr + more_ for c_ in bars):
            return False
        if any(_pairs.seg_pad_distance(r0_, r1_, p_) < trk / 2 + clr + more_ for r0_, r1_ in runs):
            return False
    return True


def blocked_spans(blocked, step):
    """the places `blocked` (ascending, `step` apart where they run on) merged into spans [first, last]"""
    spans, cur_ = [], None
    for s_ in blocked:
        if cur_ is not None and s_ - cur_[1] <= step * 1.5:
            cur_[1] = s_
        else:
            cur_ = [s_, s_]
            spans.append(cur_)
    return spans


def abreast(at, bar):
    """[(end, end)] that stand nearer to one another than `bar`, the pitch the lanes are drawn at: `at` {end (lane, 0 the source's, 1 its part's):
    [the point each of its legs leaves by]}. Legal beside one another on one layer as the fanout lays them (its own rule is less), and on one
    layer no drawing puts them right, their places being fixed: so on two"""
    ks = sorted(at)
    return [(a, b) for i, a in enumerate(ks) for b in ks[i + 1:] if a[0] != b[0] and any(math.dist(p, q) < bar - 1e-6 for p in at[a] for q in at[b])]


def as_laid(vban, vsep, on, whole):
    """the via ends' bans and separations (relayer.clashes': {end: the layers its run would stand beside copper on},
    [two ends whose runs come within the rule of each other]) less what stands as the fanout laid it: never the layer a
    run is laid on, nor two runs laid on one layer. `on(end)`: the layer the end's run is laid on -- a pair's, its
    first leg's; `whole(end)`: all of it is. A PAIR's end whose legs stand on two layers is laid on neither: whichever
    of them the end takes, the relayer moves a leg's run onto it, beside the copper of that layer and beside another
    end's run laid there -- so that end keeps every ban and every separation. Returns (the bans, the separations)"""
    ban = {k: v - ({on(k)} if whole(k) else set()) for k, v in vban.items()}
    return ({k: v for k, v in ban.items() if v},
            [(a, b) for a, b in vsep if not (whole(a) and whole(b) and on(a) == on(b))])


def solve(ctx, dest, cuts=(), hist=(), hint=None, soft_cuts=(), crowd=False, front=None, check=False,
          core=False, rules=False, lanecore=False, joint=None, cores=False, measure=False, folds=(), fine=1):
    """the solve of the bench ctx (whole_ctx.plan()) round the destination part `dest`: the JSON
    whole_geo reads (crossings, changes, each lane's route coordinate), or None when CP-SAT finds no plan or none it
    proves optimal in its vias. `cuts`
    names the geometry's cut files (whole_geo), `hist` the audits' hot files (whole_gate --hot), `hint` an earlier
    solve to warm-start from. `crowd`: the CROWD diagnosis of a model with no plan -- each lane's crossings may break
    their room along it (their spacing, and the stack of crossers at one point) and the layers they need (kept()), the
    plan's only price the lanes that do, so it breaks it on the fewest lanes there can be, named in the JSON's
    'crowded': the lanes whose crossings the ends leave no room for. Its plan is no plan to lay. `joint` (a namespace
    with `m`, a shared CpModel): the model built into it and not solved -- a part of a JOINT solve, whole_joint.py.
    `folds`: the pairs whose zigzag rule is left to the geometry (main), those of the plan `hint` with them.
    `measure`: no model at all -- each lane's ROOM as this solve reads it and the KEEP-OUTS on its way (measured_rooms'
    dict), an end read with NO via of its own at its stub's end (no tooth via, no berth via): group_ends' rules held
    before the search. `fine`: the time grid that many times finer (its plan's own 'fine', which a re-solve from it reads)"""
    if hint:
        with open(hint) as fh_:
            fine = max(fine, json.load(fh_).get('fine') or 1)
    G = GRID / fine
    Fr = whole_frame.build(ctx, dest)          # the whole route's own frame (whole_frame.py)
    short_ = whole_frame.short_rings(ctx, Fr) if front is None and not measure else ''
    if short_:
        print(f'   THE CUT IT {"CHOSE, the best there is," if getattr(Fr, "cut_room", None) else "WAS TOLD"} sends more lanes round '
              f'the destination than fit: {short_}')
    prs = getattr(ctx, 'pairs', {}) or {}
    M = list(Fr.M)

    def dest_boxes(L_):
        """the destination's boxes on routing layer L_ (its index): a GROUP's parts only where a pad of theirs stands --
        a lane passes under a part on a layer it leaves open (whole_frame.Group) -- a single part's on every layer"""
        if Fr.group is None:
            return list(Fr.DBs.values())
        return [B_ for r_, B_ in Fr.DBs.items() if LAYN[L_] in Fr.group.own[r_]]
    F = lambda x: 1 if x == 'B.Cu' else 0
    tl = {n: F(ctx.tooth_layer[n]) for n in M}
    dl = {n: F(ctx.dest_layer[n]) for n in M}
    # the ROUTING LAYERS (route_layers: F.Cu and B.Cu, and the inner ones ROUTE_LAYERS adds). On two a lane's layer is
    # one bit, flipped by each change; on more each run between changes has a layer of its own (YL, below), a change
    # going to any other, the end runs on the stubs' layers
    LAYN = route_layers.layers()
    NL = len(LAYN)
    tli = {n: LAYN.index(ctx.tooth_layer[n]) for n in M} if NL > 2 else tl
    dli = {n: LAYN.index(ctx.dest_layer[n]) for n in M} if NL > 2 else dl
    YL = {}
    # ...and VIA ENDS (more layers than two, VIA_ENDS=1, the default there): an end whose stub carries a via inside its
    # array -- a dog-bone's, a via in its pad, each leg of a pair -- can run its last stretch, from that via out to the
    # array's edge, on any routing layer its run fits on (below), and the relayer moves it there (whole_route): that
    # end's layer is the solve's to choose. So the human runs the AD9364's LVDS bus: a dog-bone at both arrays, each
    # net on one of two inner pages from its via out. On its neck's own layer (F.Cu) the via joins nothing, and the
    # relayer drops it: a synth bus whose crossings have no 2-colouring on the inner pages and no room for a change in
    # its 3 mm channel (shuffle seed 4) had no plan while F.Cu was refused there
    import relayer as _relayer

    def via_end(n, k_):
        """each leg's stub at end k_ (0 the tooth, 1 the berth) carries a via inside its array, and its end stands on
        that via or runs to it on one layer -- what the relayer can move (relayer.run_to_via): a via of the net in the
        box its stub does not reach would be an end the plan moves and the copper leaves where it was"""
        box = Fr.SB if k_ == 0 else Fr.DBs[Fr.dest_of[n]]
        if n in prs:
            (sp_, sn_), (tp_, tn_) = ctx.pair_ends[n]
            legs_ = ((prs[n][0], (sp_, tp_)[k_], (ctx.tooth_layer, ctx.dest_layer)[k_][n]),
                     (prs[n][1], (sn_, tn_)[k_], ctx.pair_layers[n][k_]))
        else:
            legs_ = ((n, ctx.ends[n][k_], (ctx.tooth_layer, ctx.dest_layer)[k_][n]),)
        for leg, pt_, L0_ in legs_:
            nid = ctx.byname[leg][0]
            # (an end standing ON a via of its net is a via end wherever the via is: a surface tooth's stub run on
            # past the exit line to a via -- ends_reescape's run-out -- ends beyond the box, grown to the stubs' median)
            if any(v.net_id == nid and math.hypot(v.x - pt_[0], v.y - pt_[1]) < v.size / 2 for v in ctx.base_vias):
                continue
            # (...its vias, and its through-hole pins there: a pin header's pin is a barrel as a via is -- relayer.
            # barrels -- and a lane held to the layer the fanout drew its stub on changed layer a via before each pin)
            vs_ = [v for v in _relayer.barrels(ctx.pcb, nid, ctx.base_vias) if whole_frame.via_in_box(v, box)]
            if not vs_:
                return False
            if not any(math.hypot(v.x - pt_[0], v.y - pt_[1]) < v.size / 2 for v in vs_) \
                    and not _relayer.run_to_via(ctx.pcb, nid, pt_, L0_):
                return False
        return True
    VEND = {}
    if NL > 2 and (awx_settings.get('VIA_ENDS') or '1') == '1':
        # (...but a lane a GROUP's model holds to its layers -- the plan's `held_layers`, group_ends: it crosses
        # another bus's lane, and their layers are what keeps the two apart)
        hl_ = getattr(ctx, 'held_layers', None) or ()
        held_ = {n for n in M if any(leg in hl_ for leg in (prs[n] if n in prs else (n,)))}
        # (...and a held lane is FREED where the loop has found another net's laid track across it on the very layer
        # one of its ends is held on (freed_of_hold): the hold keeps the lane and another bus's apart by the layers the
        # group chose for the crossings its model had, and a track laid across the lane on that layer is a crossing
        # the model had not. Held all the same, the lane could change layer nowhere before that track, a millimetre
        # past its tooth: the cut broke every round, the lane was planned through the other bus's lanes, and its net
        # was left open)
        freed_ = freed_of_hold(
            [c_ for fn_ in cuts for c_ in json.load(open(fn_)).get('lcuts', [])], held_,
            set(M) | {leg for n in prs for leg in prs[n]},
            {n: {tli[n], dli[n]} | ({LAYN.index(L_) for L_ in ctx.pair_layers[n]} if n in prs else set())
             for n in held_}, {leg: n for n in prs for leg in prs[n]})
        held_ -= freed_
        # (...and NO lane is held once every other bus of the negotiation is COPPER for this solve (others_laid): the
        # hold keeps two buses' lanes apart while both are plans, by the layers the group chose for their ends. Laid,
        # the other buses' lanes are tracks this solve reads layer by layer before any plan -- the layer walls, and
        # each via end's run against the copper beside it (the runs' test below) -- and a lane held to an end layer
        # those tracks lie across can leave it nowhere: a later bus's solve on an earlier bus's laid copper, nine lanes
        # held, broke 11 of its 93 walls; with none held, 3)
        laid_ = bool(held_) and others_laid()
        if laid_:
            held_ = set()
        VEND = {(n, k_): True for n in M for k_ in (0, 1) if n not in held_ and via_end(n, k_)}
        print(f'   {NL} routing layers {",".join(LAYN)}; via ends, their layers the solve\'s: '
              f'{sum(1 for k_ in VEND if k_[1] == 0)} teeth, {sum(1 for k_ in VEND if k_[1] == 1)} berths of {len(M)} lanes'
              + (f' ({len(held_)} lanes held to the group\'s layers)' if held_ else '')
              + (f'; {len(freed_)} freed of the group\'s layers, another net\'s copper across them there: '
                 f'{", ".join(sorted(freed_))}' if freed_ else '')
              + ('; none held to the group\'s layers, every other bus laid' if laid_ else ''))
    # ...where their runs can lie: a via end's run (its stub from the via out, as the relayer moves it) on another
    # layer lies beside the copper there -- another net's stub or pad within the rule bans that layer, and two runs
    # within the rule of each other (crossing, laid on two layers) end on different layers (the ns3_rev synth: two
    # berths' runs crossing on In2.Cu and B.Cu, both moved onto In2.Cu, shorted)
    VBAN, VSEP = {}, []
    VWHY = {}               # (lane, end, layer) -> what bans that via end's run from the layer (the verdict's vban_why)
    if VEND:
        import rules as _rules
        runs_ = {}
        for (n, k_) in sorted(VEND):
            if n in prs:
                (sp_, sn_), (tp_, tn_) = ctx.pair_ends[n]
                legs_ = ((prs[n][0], (sp_, tp_)[k_], (ctx.tooth_layer, ctx.dest_layer)[k_][n]),
                         (prs[n][1], (sn_, tn_)[k_], ctx.pair_layers[n][k_]))
            else:
                legs_ = ((n, ctx.ends[n][k_], (ctx.tooth_layer, ctx.dest_layer)[k_][n]),)
            segs_, nids_ = [], set()
            for leg, pt_, L0_ in legs_:
                nid = ctx.byname[leg][0]
                nids_.add(nid)
                segs_ += _relayer.run_to_via(ctx.pcb, nid, pt_, L0_) or []
            if segs_:
                runs_[(n, k_)] = (nids_, segs_)
        VWHY_ = {}
        VBAN, VSEP = _relayer.clashes(ctx.pcb, runs_, LAYN, _rules.active().fan_clear, why=VWHY_)
        VWHY.update({(k_[0], k_[1], L_): f'its run beside {w_}' for (k_, L_), w_ in VWHY_.items()})
        # ...and THE LAYERS THE END HAS ROOM ON, where a group's model read them (the plan's `end_layers`, each leg's:
        # the layers its exit's front is clear on -- a pair's, both legs'): every other layer banned. The runs' test
        # above reads the copper beside a run INSIDE its array; what stands in front of the exit, past the array's
        # edge, it does not -- a pair's berths were moved onto a layer with a capacitor 0.7 mm in front of one leg,
        # and no end connector could be laid
        el_ = getattr(ctx, 'end_layers', None) or {}
        n_el = 0
        for (n, k_) in sorted(VEND):
            ok_ = None
            for leg in (prs[n] if n in prs else (n,)):
                ls_ = (el_.get(leg) or (None, None))[k_]
                if ls_ is not None:
                    ok_ = set(ls_) if ok_ is None else ok_ & set(ls_)
            if ok_ is not None:
                ban_ = {L_ for L_ in LAYN if L_ not in ok_}
                if ban_ - (VBAN.get((n, k_)) or set()):
                    n_el += 1
                for L_ in ban_ - (VBAN.get((n, k_)) or set()):
                    VWHY[(n, k_, L_)] = 'no room in front of its exit (the model\'s end_layers)'
                VBAN[(n, k_)] = (VBAN.get((n, k_)) or set()) | ban_
        if n_el:
            print(f'   via ends\' fronts: {n_el} end(s) kept off the layers their exits have no room on (the group\'s ends)')
        # ...and THE ENDS THEMSELVES a lane's pitch apart on one layer (abreast): the runs above are asked by the fanout's rule. Two berths a
        # half pitch of their part apart, 0.200 mm, given two layers by the ends and one by this solve, were drawn nearer than two
        # lanes may run in every round; the repair, all others held, sent one through a ground plane
        at_ = {(n, k_): list(ctx.pair_ends[n][k_]) if n in prs else [ctx.ends[n][k_]] for n in M for k_ in (0, 1)}
        on_ = lambda key: (ctx.tooth_layer, ctx.dest_layer)[key[1]][key[0]]
        have_ = {frozenset(p_) for p_ in VSEP}
        for a_, b_ in abreast(at_, bd.LANE_MIN):
            if a_ in VEND and b_ in VEND:
                VSEP += [(a_, b_)] if frozenset((a_, b_)) not in have_ else []
            elif a_ in VEND or b_ in VEND:
                a_, b_ = (a_, b_) if a_ in VEND else (b_, a_)
                VBAN[a_] = (VBAN.get(a_) or set()) | {on_(b_)}
                VWHY[(a_[0], a_[1], on_(b_))] = f'the end of {b_[0]} beside it'
        # (never the layer a run is laid on, nor two already laid on one: the fanout's own, as it stands -- as_laid)
        VBAN, VSEP = as_laid(VBAN, VSEP, on_, lambda key: key[0] not in prs or ctx.pair_layers[key[0]][key[1]] == on_(key))
        # ...and a GROUP lane's LEG in its pocket (whole_frame.Group: from its landing at the pocket's mouth along the
        # strip to its berth's via): its last run lies there, beside whatever stands in the strip -- every layer whose
        # copper comes within the rule of it banned, its berth's own too (the leg is no laid stub: a part's decaps
        # straddling its edge on B.Cu filled the strip behind it there, and lanes run on B.Cu met them at their berths)
        import types
        legs_r = {}
        for n in (M if Fr.group is not None else ()):
            if n in Fr.gland and (n, 1) in VEND and n not in prs:
                pts_ = [Fr.gland[n]] + list((getattr(Fr, 'tail', None) or {}).get(n, ())) + [Fr.bend[n]]
                legs_r[(n, 1)] = ({ctx.byname[n][0]}, [types.SimpleNamespace(
                    start_x=g_[0], start_y=g_[1], end_x=b_[0], end_y=b_[1], width=TRK, net_id=ctx.byname[n][0],
                    layer=ctx.dest_layer[n]) for g_, b_ in zip(pts_, pts_[1:])])
        # ...and a group lane's way UNDER parts (Group.options' 'under' and 'straight': over their pads to the via at
        # its berth) on the layers open on every part it crosses alone -- its berth's stub layer, the part's pads', too
        n_un = 0
        for n in (M if Fr.group is not None else ()):
            w_ = Fr.way.get(n) if hasattr(Fr, 'way') else None
            if (n, 1) in VEND and w_ is not None and len(w_) > 6 and w_[6] is not None:
                ban_ = {L_ for L_ in LAYN if L_ not in w_[6]} - (VBAN.get((n, 1)) or set())
                for L_ in ban_:
                    VWHY[(n, 1, L_)] = 'its way under the parts to its berth (a pad there)'
                if ban_:
                    VBAN[(n, 1)] = (VBAN.get((n, 1)) or set()) | ban_
                    n_un += 1
        if n_un:
            print(f'   via ends\' ways under their parts: {n_un} berth(s) kept off the layers the parts\' pads stand on')
        if legs_r:
            lw_ = {}
            lb_, _ls = _relayer.clashes(ctx.pcb, legs_r, LAYN, _rules.active().fan_clear, why=lw_)
            for k_, v_ in lb_.items():
                for L_ in set(v_) - (VBAN.get(k_) or set()):
                    VWHY[(k_[0], k_[1], L_)] = f'its pocket leg beside {lw_.get((k_, L_), "copper")}'
                VBAN[k_] = (VBAN.get(k_) or set()) | set(v_)
        # ...and a layer the relayer found its run to WALL IN a ball on (whole_route.relay_ends, VBAN_WALLS)
        if awx_settings.get('VBAN_WALLS') and os.path.isfile(awx_settings.req('VBAN_WALLS')):
            nw_ = 0
            for lane_, k_, L_ in json.load(open(awx_settings.req('VBAN_WALLS'))):
                if (lane_, k_) in VEND and L_ in LAYN:
                    VWHY.setdefault((lane_, k_, L_), 'its run walled a ball in (the relayer)')
                    VBAN[(lane_, k_)] = (VBAN.get((lane_, k_)) or set()) | {L_}
                    nw_ += 1
            if nw_:
                print(f'   via ends\' runs: {nw_} layer(s) banned where the run walled a ball in')
        if VBAN or VSEP:
            print(f'   via ends\' runs: {sum(len(v_) for v_ in VBAN.values())} layer(s) banned by the copper there, '
                  f'{len(VSEP)} pair(s) of runs on different layers')
    Dv = {n: 2 * VNEED + (_pairs.pitch(TRK) if n in prs else 0.0) for n in M}     # a change's room along its lane
    Q = lambda s: int(round(s / G))
    QU = lambda s: int(math.ceil(s / G - 1e-9))
    # ---- the whole route of each lane in u: its trunk s from its entry, and for a ring lane (bname: its class, the
    # face of the destination it berths on) past the arrival line H0 its ring's
    spine, bname, H0, ring_of, Hk = Fr.spine, Fr.cls, Fr.H0, Fr.rings, Fr.Hk
    Hn = {n: Hk[bname[n]] for n in bname}         # where each ring lane leaves the trunk: its ring's start
    # a ring's route coordinate starts where the geometry starts it: ahead of every class lane's handoff point, on a
    # geometry column (two solve steps) -- ONE origin for the solve and the layout
    GG = 2 * GRID
    rs = {}
    for k_, b_ in ring_of.items():
        sbs = [b_.project_pt(spine.xy(Hk[k_], Fr.o_h[n]))[0] for n in M if bname.get(n) == k_]
        rs[k_] = math.ceil(max(sbs) / GG - 1e-9) * GG
    entry = {n: Fr.st[n][0] for n in M}
    def u_ring(n, s_b):
        return Hn[n] + (s_b - rs[bname[n]])
    end = {}
    for n in M:
        if n in bname:
            end[n] = u_ring(n, ring_of[bname[n]].project_pt(Fr.land[n])[0])     # where it lands (whole_frame)
        else:
            end[n] = spine.project_pt(Fr.land[n])[0]     # its landing: its berth, or a trunk pair's across its face
    tend = {n: (Hn[n] if n in bname else end[n]) for n in M}      # where the lane leaves the TRUNK frame
    # a PAIR's end: no CROSSING inside its END CONNECTOR (pairs.end_connector: the legs from its tips to the pose where the
    # pair router takes over; SDQS1 once crossed SDQ15 and SDQ13 in the last 0.3 mm before their berths), and no CHANGE of
    # its own nearer than its DIVE ROOM (pairs.dive_room: that connector, then the router's straight from the pose into the
    # via). A crossing lane is on the other layer there; only the pair's own dive has to stand beyond its pose
    RIN0 = {n: (_pairs.end_connector(ctx.cfg, ctx.pair_ends[n][0]) if n in prs else 0.0) for n in M}   # at the tooth end
    RIN1 = {n: (_pairs.end_connector(ctx.cfg, ctx.pair_ends[n][1]) if n in prs else 0.0) for n in M}   # ... the berth end
    _axis = lambda u: u if u is not None else (1.0, 0.0)
    # ...and a SINGLE's change stands a change's room from its own tooth and berth (as two of its changes stand apart):
    # there its neighbours have not spread from the array's edge yet, on either layer, and a via planned 0.2 past a
    # tooth had no room beside it (K28: SDQ11 0.47 and SCKE1 0.59 past theirs, each moved by a via cut a round later).
    # Its crossings keep their own windows
    END_ROOM = 2 * VNEED
    # (the fanout's plan sidecar beside the bench, when no candidate's ends are given: its escape flag and blocked fronts)
    SIDE = {}
    if front is None:
        try:
            _side = os.path.splitext(awx_settings.req('BENCH'))[0] + '.plan.json'
            SIDE = json.load(open(_side)) if os.path.isfile(_side) else {}
        except Exception:
            SIDE = {}
    VIN0 = {n: (_pairs.dive_room(ctx.cfg, ctx.pair_ends[n][0], _axis(ctx.tooth_dir.get(n))) if n in prs else END_ROOM)
            for n in M}
    VIN1 = {n: (_pairs.dive_room(ctx.cfg, ctx.pair_ends[n][1], _axis(ctx.stub_dir.get(n))) if n in prs else END_ROOM)
            for n in M}
    # ...and, on ESCAPE ends, every change stands outside both arrays' FACE ZONES -- the band in front of a face where
    # the ends' own copper is (two via rooms and a lane pitch), its own via room beyond it: inside, a dive has no room
    # beside it, the neighbours not yet spread from the array (a dive in a lane of 3.5 mm or less laid 20-34% open
    # against 4-8% without). Escape ends are checked against this solve before they are laid (whole_ends.solve_check:
    # a candidate's, FRONT given, its context saying whether its ends are an escape's -- ctx.escape; the plan sidecar's
    # 'escape' for the round's), so a lane's layer near the arrays is the ends' to choose. Other ends were never chosen
    # for it: a short lane, its crossings packed near the faces, has no window left for a change -- and a candidate of
    # such ends is held to the rooms its round's solve will hold it to, no wider: checked with the zones, fifteen
    # lanes of a plain bus read as having no room for a change that the round's solve gave a third of a millimetre.
    SZ = change_places.sizes(VIA, TRK, CLR)
    FACE_ZONE = SZ.zone
    if getattr(ctx, 'escape', True) if front is not None else SIDE.get('escape'):
        VIN0 = {n: max(v_, FACE_ZONE) for n, v_ in VIN0.items()}
        VIN1 = {n: max(v_, FACE_ZONE) for n, v_ in VIN1.items()}
    # ...a CROSSED pair's (pairs.opposite_hands: its legs swap once, at its first dive, a crossover) by the crossover's
    # own runs (pairs.crossover_room) -- its first change from its tooth, and at its berth where that change is its only
    # one; its other changes are plain dives, and its changes' cuts are the crossover's, the longer
    # a single's end whose stub runs into copper a via's room past its exit (the ends model's BLOCKED FRONT, priced as the
    # change before it: whole_ends FRONT_VIA; the fanout's plan sidecar, ends_model.front): the lane stands on the OTHER
    # layer across that copper (a LAYER cut, below), its change between the stub and the copper -- its end room there a
    # via's own. A ring lane's berth stub runs across its ring, not along its route: its front is the geometry's
    FRONT = front if front is not None else ((SIDE.get('ends_model') or {}).get('front') or {})
    LAYER_CUTS = []
    FAR = set(getattr(Fr, 'far', ()))      # (a far-face lane's tooth: its route starts round the source's corner)
    for n, ends_ in sorted(FRONT.items()):
        if n not in M or n in prs:
            continue
        # (from the exit, as the ends model measured it: the span where its TRACK meets the copper's clearance, the
        # stretch before it where a via of its own fits -- the change stands there, the lane's end room waived down to
        # it, and nowhere between it and the far side of the copper, a via's half width more than a track's)
        for k_, sp_ in sorted(ends_.items()):
            k_, vm_ = int(k_), (VIA - TRK) / 2
            if k_ == 1 and n in bname or k_ == 0 and n in FAR or len(sp_) != 4:
                continue
            v0_, v1_, d0_, d1_ = sp_
            if k_ == 1:
                LAYER_CUTS.append((n, k_, 1 - dl[n], end[n] - d1_, end[n] - d0_, end[n] - d1_ - vm_, end[n] - v1_ - G / 2,
                                   end[n] - v1_, end[n] - v0_))
                VIN1[n] = min(VIN1[n], v0_)
            else:
                LAYER_CUTS.append((n, k_, 1 - tl[n], entry[n] + d0_, entry[n] + d1_, entry[n] + v1_ + G / 2,
                                   entry[n] + d1_ + vm_, entry[n] + v0_, entry[n] + v1_))
                VIN0[n] = min(VIN0[n], v0_)

    # (what a via of a lane's own keeps off on this board, and where on a lane's way out of its end one first stands:
    # change_places, which the search of the ends reads too -- what it counts on is what is granted here)
    COPPER = change_places.Copper.on(ctx.pcb, board_rules.standing_holes(ctx), ctx.base_segments, ctx.base_vias)

    def via_room(n, k_, upto, own=False):
        """how far along single lane n's escape from its stub end k_ -- its tooth's way out, or back along its berth's
        way in -- a via of its own first stands clear, within `upto` mm (`own`: none where another net's copper stands
        at that end itself); None where none does"""
        d_ = ctx.tooth_dir.get(n) if k_ == 0 else ctx.stub_dir.get(n)
        s_ = COPPER.first([ctx.ends[n][k_][:2]], [d_], ctx.byname[n][0], upto, SZ, own)[0]
        return float(s_) if s_ < math.inf else None
    # ...and a lane (a single or a pair) the loop found blocked by an island on one layer -- its audit against it, or
    # its snap stuck beside it (whole_route's LAYER cuts, `lcuts` in the cut files: a wall the lanes cannot go round):
    # on the other layer across the island's box on the trunk, a track's clearance either side, its changes a via's
    # clearance off it
    CHAN_CUTS, CHAN_T0 = set(), set()
    CHAN_WALL = set()    # the cuts that are layer walls (whole_cells.walls)
    # (each by its whole cut: one island's name stands at several places -- a foreign net's tracks, an audit's cuts --
    # and keyed by the lane and the name, a later cut's layers overwrote an earlier one's)
    CHAN_BLK = {}             # cut -> the island's layers (more than two: the run held off each)
    CHAN_FIRM = set()         # a cut held FIRM, as a keep-out's (its cut file's 'firm')
    # (each cut once, by what it IS here -- its lane, its island, its layer and its stretch of the lane's route: one
    # the cut files carry twice -- a hard round's in CUTS and again in SOFT_CUTS, or two findings of one audit a box
    # apart whose stretch of the lane is the same -- read a second time after the first had waived its lane's end
    # room, found no window, and the two sorted None against a number. The second's layers and its firmness are the
    # first's too from there)
    _seen_lc = {}
    # ...and a GROUP lane's way UNDER a part (whole_frame.Group: straight under the part in front of its pocket, or under
    # its own part from its far side): held off that part's pad layers across its box, firm -- the geometry lets it pass
    # under the part on the layers left open there (whole_geo's per-layer boxes)
    _under = []

    def _ubox(r_):
        # (the box the geometry bounds a lane by: the part's pads' grown to its lanes' terminals -- whole_frame's DBs)
        b_, d_ = Fr.group.boxes[r_], (getattr(Fr, 'DBs', None) or {}).get(r_)
        return list(b_) if d_ is None else [min(b_[0], d_[0]), min(b_[1], d_[1]), max(b_[2], d_[2]), max(b_[3], d_[3])]
    for n_ in (M if Fr.group is not None else ()):
        if Fr.way[n_][0] in ('straight', 'under'):
            # (the layers open along the lane's own line under each part, whole_frame.under_open -- not every pad in
            # the part's box: one cap between a connector's rows held every lane over its rows off the front layer)
            for r_, op_ in sorted(whole_frame.under_open(Fr, ctx, n_).items()):
                blk_ = [LAYN.index(L_) for L_ in LAYN if L_ not in op_]
                if blk_:
                    # (a cut's 'layer' is, on two layers, the one the lane is held ON -- whole_route.layer_cut's -- and
                    # on more the one it is held off: written the blocked one on two, the lane was held under the part
                    # on the very layer its pads stand on)
                    _under.append({'lane': n_, 'island': f'under {r_}',
                                   'layer': (1 - blk_[0]) if NL == 2 else blk_[0],
                                   'box': _ubox(r_), 'blocked': blk_, 'firm': True, 'under': True})
    # ...and the board's KEEP-OUTS and the AREAS the agent driving the step asked the lanes to keep out of (whole_route's
    # ROUND EDITS, BUS_AREAS: plan_audit.bus_areas), held firm off their layers along the stretch of each lane's
    # REFERENCE route that comes within a lane's bar of one -- the audit holds every lane to them as to a keep-out, and
    # cuts one the order sends there. (A keep-out the audit alone held: one lane cut off it a round, the next lane the
    # order sent there in the round after -- two neighbouring lanes in turn, 2-3 mm deep in a rule area on In1/In2, the
    # loop ending on it)
    import plan_audit as _paa
    _kos = [(f'keepout K{i_}', P_, H_, L_, B_, None)
            for i_, (P_, H_, L_, B_) in enumerate(_paa.keepout_areas(ctx.pcb, ctx.cfg.layers))] if NL > 2 else []
    _areas = [(f'area {i_}',) + tuple(a_) for i_, a_ in enumerate(_paa.bus_areas())] if NL > 2 else []
    if _kos or _areas:
        import whole_passages as _wpa
        _refa = _wpa.references(ctx, Fr, G, rs, end, PITCH, TRK, CLR)
        _bara = TRK / 2 + CLR + ctx.cfg.grid_step / 2
        # (...a keep-out with a clearance of its own -- mask artwork: the mask's registration, no copper clearance --
        # at that, as the router stamps it and the audit measures it: plan_audit.keepout_clearances)
        _bark = {f'keepout K{i_}': _bara - CLR + c_ for i_, c_ in
                 enumerate(_paa.keepout_clearances(ctx.pcb, ctx.cfg.layers) if _kos else ()) if c_ is not None}
        for nm_a, pa_, ha_, la_, ba_, na_ in _kos + _areas:
            blk_ = sorted(LAYN.index(L_) for L_ in la_ if L_ in LAYN)
            if len(blk_) == NL and nm_a.startswith('keepout '):
                # (an area of the BOARD's on every layer -- a cut-out -- is no matter of a lane's layer: its lanes pass
                # beside it, as they pass a header's drilled pads, by the census's runs and the geometry, which read it.
                # Held off every layer they had no plan. An area of the round's the geometry does not read: held here)
                continue
            for n_ in M:
                if not blk_ or (na_ is not None and n_ not in na_) or not len(_refa.get(n_, ())):
                    continue
                ra_ = _refa[n_]
                us_ = ra_[_paa.keepout_dist(ra_[:, 1:3], pa_, ha_) <= _bark.get(nm_a, _bara), 0]
                if len(us_):
                    _under.append({'lane': n_, 'island': nm_a, 'layer': blk_[0], 'box': list(ba_),
                                   'blocked': blk_, 'firm': True, 'span': [float(us_.min()), float(us_.max())]})
        print(f'   keep-outs and areas to keep out of: {len(_kos)} on the board, {len(_areas)} the round\'s; '
              f'{sum(1 for c_ in _under if str(c_["island"]).startswith("keepout "))} and '
              f'{sum(1 for c_ in _under if str(c_["island"]).startswith("area "))} lane(s) held off them')
    # ...and the LAYER WALLS (whole_cells.walls): each layer's free space -- off every pad, and every track and via of
    # another net: an earlier bus's most of all -- falls into PIECES with no way between them, and where a lane's
    # reference line passes from one to another with no piece on both sides the lane cannot be on that layer: an end
    # shut in on a layer by the copper there, a layer shut across the lane's way. The lane is held off it there, firm
    # -- known before any plan, where the loop's cuts are found a geometry later. The pieces are those of the lane's
    # own band, its line and the bus's own width either side (all its lanes side by side: no way round farther off its
    # line than that is the lane's). Each end the lane's line starts or ends AT (not a far-face tooth's lead-in, a
    # pair's end run across the trunk, a group lane's landing), on every layer -- a via end's layer is the plan's, and
    # a laid end may change at its stub. The round's own solves only: a candidate's check (the ends model's, `front`
    # given) is not told them -- the pieces are cut again for every solve, and an ends search asks dozens
    LANE_SITES = {}      # a walled lane -> the stretches of its route with a via's place beside its line
    if front is None:
        import whole_cells
        import whole_passages as _wpw
        _ends_w = [(n_, 0) for n_ in M if n_ not in FAR and Fr.start[n_] == Fr.tooth[n_]] + \
                  [(n_, 1) for n_ in M if Fr.land[n_] == Fr.bend[n_]]
        _band = sum(PITCH + (_pairs.pitch(TRK) if n_ in prs else 0.0) for n_ in M)
        _walls = whole_cells.walls(ctx, Fr, LAYN, _wpw.references(ctx, Fr, G, rs, end, PITCH, TRK, CLR), entry, end,
                                   _ends_w, TRK, CLR, VIA, PITCH, band=_band, sites=LANE_SITES)
        _under += _walls
        print(f'   layer walls: {len(_walls)} on {len({c_["lane"] for c_ in _walls})} lane(s) -- the pieces of each '
              f'layer\'s free space within {_band:.2f} mm of a lane\'s line; a via\'s place beside its line on '
              f'{len(LANE_SITES)} of the lane(s), {sum(len(w_) for w_ in LANE_SITES.values())} stretch(es)')
    for fn_ in [None] + list(cuts) + list(soft_cuts):
        for c_ in (_under if fn_ is None else json.load(open(fn_)).get('lcuts', [])):
            n_ = c_['lane']
            # (a PAIR's lane too, on any number of layers: its legs run on one layer -- on two, its P leg's, the one bit
            # each of its changes (a dive) flips, as a single's: the parity below holds it as it holds a single. Left
            # out on two layers, a pair the audit found against a passive's pad there was given its layer cut every
            # round, the solve read none, planned the same, and the loop stopped NOT CONVERGING on the same finding)
            if n_ not in M:
                continue
            L_ = int(c_['layer'])
            blk_ = sorted(int(b_) for b_ in c_.get('blocked', [1 - L_])) if NL > 2 else None
            x0_, y0_, x1_, y1_ = c_['box']
            cnr_ = ((x0_, y0_), (x0_, y1_), (x1_, y0_), (x1_, y1_))
            ss_ = [float(spine.project_pt(q_)[0]) for q_ in cnr_]
            spans_ = []
            if c_.get('span'):
                # (the stretch of the lane's own route that met the island, in route u: whole_route.own_spans)
                lo_s, hi_s = (float(v_) for v_ in c_['span'])
                if hi_s >= entry[n_] and lo_s <= end[n_]:
                    spans_.append((max(lo_s, entry[n_]), min(hi_s, end[n_])))
            elif not (max(ss_) < entry[n_] or min(ss_) > tend[n_]):
                spans_.append((min(ss_), max(ss_)))              # (on the lane's trunk)
            if n_ in bname and not c_.get('span'):
                # (...and on its ring, past its handoff: the island's span along the ring's spine, in the lane's u -- on
                # two layers too, where no cut carries a span: the trunk's projection stops at the handoff, and an
                # island past it gave the lane no cut there, or one on a stretch of its trunk)
                us_ = [u_ring(n_, float(ring_of[bname[n_]].project_pt(q_)[0])) for q_ in cnr_]
                if max(us_) > Hn[n_] and min(us_) < end[n_]:
                    spans_.append((max(min(us_), Hn[n_]), max(us_)))
            for s0_, s1_ in spans_:
                t_, v_ = TRK / 2 + CLR, VIA / 2 + CLR
                if c_.get('under'):
                    # (a change before a part the lane then passes UNDER: where the geometry reads the lane clear of that
                    # part's box -- it takes a lane as on both layers within a via's need of its change, and bounds it
                    # by the box grown to the terminals while it stands on a layer the part's pads are on. A via's
                    # clearance off the pads' own box, a lane changed 0.09 mm before a two-row connector; the geometry
                    # read four of its columns as inside the box on the pads' layer, held it to the connector's far
                    # end 9 mm off, and two nets of the bus shipped open)
                    v_ = VNEED + TRK / 2 + G
                lo_c, hi_c, w0_, w1_ = s0_ - v_, s1_ + v_, None, None
                k_lc = (n_, c_['island'], L_, round(s0_ - t_, 4), round(s1_ + t_, 4), round(lo_c, 4), round(hi_c, 4))
                if k_lc in _seen_lc:
                    if blk_ is not None:
                        CHAN_BLK[_seen_lc[k_lc]] = sorted(set(CHAN_BLK[_seen_lc[k_lc]]) | set(blk_))
                    if c_.get('firm'):
                        CHAN_FIRM.add(_seen_lc[k_lc])
                    continue
                # (an island so near the lane's tooth -- or a trunk lane's berth -- that its end room leaves no change
                # before it -- after it: the change from the stub's end to the island, its end room and the face band
                # waived and no stagger there, its neighbours still a ball pitch apart, as at a blocked front. On more
                # layers than two: a single lane whose end there is fixed -- no via end -- on one of the island's layers.
                # A SINGLE's alone, on any number: the window is a via of its own at its stub's end (via_room), and a
                # pair's change is a dive, which keeps its dive room from its end whatever stands past it)
                if NL == 2:
                    off0 = n_ not in prs and tl[n_] != L_
                    off1 = n_ not in prs and dl[n_] != L_
                else:
                    off0 = n_ not in prs and (n_, 0) not in VEND and tli[n_] in blk_
                    off1 = n_ not in prs and (n_, 1) not in VEND and dli[n_] in blk_
                # The window opens where a via of the lane's own first stands clear on its escape (via_room), not at
                # its stub's end: at an exit two teeth leave stacked on two layers, a change at the stub's end stood on
                # the other tooth's stub -- a lane of a two-part Ethernet and USB bus, its island a millimetre past its
                # tooth, shipped open
                # (...and where NO via of its own stands clear before the island, no window at all: the cut stands as
                # any other, and a plan breaks it at its price -- read as 0, the window opened at the stub's end, where
                # a via had just been refused, its end room and stagger waived there)
                if off0 and lo_c < entry[n_] + VIN0[n_] + G:
                    r_ = via_room(n_, 0, lo_c - entry[n_])
                    if r_ is not None:
                        w0_, w1_ = entry[n_] + r_, lo_c
                        VIN0[n_] = r_
                        CHAN_T0.add(n_)
                elif n_ not in bname and off1 and hi_c > end[n_] - VIN1[n_] - G:
                    r_ = via_room(n_, 1, end[n_] - hi_c)
                    if r_ is not None:
                        w0_, w1_ = hi_c, end[n_] - r_
                        VIN1[n_] = r_
                cut_ = (n_, 'chan ' + c_['island'], L_, round(s0_ - t_, 4), round(s1_ + t_, 4), round(lo_c, 4),
                        round(hi_c, 4), w0_, w1_)
                CHAN_CUTS.add(cut_)
                _seen_lc[k_lc] = cut_
                if blk_ is not None:
                    CHAN_BLK[cut_] = blk_
                if c_.get('firm'):
                    CHAN_FIRM.add(cut_)
                if blk_ is not None and fn_ is None and str(c_['island']).startswith('wall '):
                    CHAN_WALL.add(cut_)
    CHAN_CUTS = sorted(CHAN_CUTS, key=lambda c_: c_[:7])
    XO = {n for n in prs if n in M and _pairs.opposite_hands(ctx, n)}
    for n in XO:
        VIN0[n] = _pairs.crossover_room(ctx.cfg, ctx.pair_ends[n][0], _axis(ctx.tooth_dir.get(n)), 0)
        VIN1[n] = max(VIN1[n], _pairs.crossover_room(ctx.cfg, ctx.pair_ends[n][1], _axis(ctx.stub_dir.get(n)), 1))
    # a PAIR's KNOWN TURNS: the pair router neither turns at its via nor within its straight run of one, so its changes
    # stay out of every stretch of its route where the frames already turn (below, as built-in via cuts) -- and, where an
    # end's stub stands more than its connector's 45 degrees off the route's own way there, beyond the turn onto that way
    # as well. A turn is one the router must make: half a router step or more. The rest -- a lane's own sweep onto its
    # berth -- only the geometry knows, and it and the polish send those (whole_geo / whole_polish vcuts)
    TURN_DEG = 22.5
    L_DIVE = _pairs.via_straight(ctx.cfg, (math.sqrt(0.5), math.sqrt(0.5))) + ctx.cfg.grid_step   # the longer (diagonal) run
    _xs = _pairs.crossover_shape(ctx.cfg, (math.sqrt(0.5), math.sqrt(0.5)))
    L_XO = (max(_xs[1], _xs[2]) + ctx.cfg.grid_step) if _xs else L_DIVE                        # ... a crossover's
    LD = lambda n: L_XO if n in XO else L_DIVE


    def turn_room(deg):
        """half the stretch a pair's turn of `deg` takes: its 45-degree turns, a turning radius's straight run apart"""
        return _pairs.turn_straight_steps(ctx.cfg) * ctx.cfg.grid_step * max(0, math.ceil(abs(deg) / 45.0 - 1e-9) - 1) / 2


    def _deg(a, b):
        return math.degrees(math.acos(max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (math.hypot(*a) * math.hypot(*b))))))


    def route_dir(n, u):
        """the unit way lane n's route runs at u: its trunk's spine, or past the handoff its ring's"""
        if n in bname and u > Hn[n]:
            sp_ = ring_of[bname[n]]
            return tuple(sp_.d[sp_.seg_of(u - Hn[n] + rs[bname[n]])])
        return tuple(spine.d[spine.seg_of(u)])


    for n in prs:
        if n not in M:
            continue
        for k_, (u_e, esc, sg) in enumerate(((entry[n], ctx.tooth_dir.get(n), 1.0), (end[n], ctx.stub_dir.get(n), -1.0))):
            if esc is None:
                continue
            rd = route_dir(n, u_e)
            th = _deg((esc[0] * sg, esc[1] * sg), rd) - 45.0         # what the connector's 45 degrees leave to turn
            if th >= TURN_DEG:
                if k_ == 0:
                    VIN0[n] += 2 * turn_room(th) + LD(n)
                else:
                    VIN1[n] += 2 * turn_room(th) + LD(n)
    # ...and TOOTH VIAS (more routing layers than two): a lane whose tooth is no via end -- its stub laid on the surface
    # by the source's own fanout -- may change layer right at its tooth, a via at its stub's end on the array's edge, as
    # at a blocked front: no end room (a pair keeps its dive room), the face band waived, and in its window no stagger
    # (its neighbours a ball pitch across along the face) and no built-in via cut -- at a via's cost, as any change. So
    # the lanes leave the source's surface escapes for whichever layer the plan gives them where the gap between the
    # arrays has no room for their changes (the zynq's U1 to U5)
    # (not a far-face lane: its route starts at the end of its lead-in round the source's corner, not at its tooth)
    # A single's tooth via only where a via at its stub's end is measured clear, as a berth via's is: the source's fanout
    # ends two to five nets' stubs at one point of a channel's exit, each on its own layer, and a via there stood on the
    # others' copper -- a lane changing layer 0.22 mm from where its neighbour's inner-layer stub ends with its own left
    # the neighbour, laid after it, not one step to take; on four DDR buses, 12 to 18 of 14 to 25 surface teeth
    # were so. Such a tooth's change keeps its end room and its stagger, as any lane's
    # (...from the first place on its way out where the holes on the board let a via stand too, via_room: at the stub's end
    # where none forbids it. A stub's end on the diagonal of a neighbour's via stood 0.13 mm short of a wide hole rule:
    # read as clear, its change was laid where no via may stand; read as no place, the change went back behind the whole
    # face band, among its neighbours' own)
    ROOM0 = {n: via_room(n, 0, VIN0[n], own=True) for n in M if NL > 2 and not measure and n not in prs and not via_end(n, 0)
             and n not in FAR}
    TVIA = {n for n in M if not via_end(n, 0) and n not in FAR and (n in prs or ROOM0.get(n) is not None)} \
        if NL > 2 and not measure else set()
    for n in TVIA:
        if n not in prs:
            VIN0[n] = ROOM0[n]
    # ...and BERTH VIAS, the same at the destination: a single lane whose berth is a surface escape may change layer
    # right at it, where a via at its stub's end is measured clear -- no end room, and in its window no stagger and no
    # built-in via cut (a surface berth kept its whole end room, and its lane's last change stood that far back)
    ROOM1 = {n: via_room(n, 1, VIN1[n], own=True) for n in M if NL > 2 and not measure and n not in prs and not via_end(n, 1)}
    BVIA = {n for n in ROOM1 if ROOM1[n] is not None}
    for n in BVIA:
        VIN1[n] = ROOM1[n]
    print('classes:', dict(collections.Counter(bname.get(n, 'W') for n in M)), 'W ends', sorted(round(end[n], 2) for n in M if n not in bname))
    Ln, Fn = list(Fr.launch), list(Fr.final)                  # both north to south (whole_frame)
    li = {n: i for i, n in enumerate(Ln)}; fi = {n: i for i, n in enumerate(Fn)}
    inv = lambda a, b: (li[a] < li[b]) == (fi[a] > fi[b])
    pairs = [(a, b) for a, b in itertools.combinations(Ln, 2) if inv(a, b)]
    same = lambda a, b: a in bname and b in bname and bname[a] == bname[b]
    # the FACE BAND: no crossing and no change within a change's room (FACE_ROOM) of the source's near face line --
    # lanes leaving its corner and its side faces (still running along them, beside its pad box) have not spread
    # there, and the geometry folded or squeezed what the solve put in it (K28: SCKE1's via beside the SCK pair at the
    # south-east corner; K35: SA9 and SCK short of their pitch along the south face). A side face's lanes run in the
    # band and cross beyond it
    S_FACE = float(spine.project_pt((Fr.SB[2], (Fr.SB[1] + Fr.SB[3]) / 2))[0])
    BAND = S_FACE + FACE_ROOM
    win = {}
    # (more routing layers than two: two lanes cross on different layers, always -- a crossing in the band is one run
    # over another, which the geometry orders and spaces per layer; the band holds the CHANGES, whose vias stand on
    # every layer, alone. The band's evidence is two-layer: a pitch folded on one layer, K28/K35)
    BAND_X = BAND if NL == 2 else 0.0
    n_empty = 0
    U_LO, U_HI = min(entry[n] for n in M), max(end[n] for n in M)
    for a, b in pairs:
        lo = max(entry[a] + max(MARG, RIN0[a]), entry[b] + max(MARG, RIN0[b]), BAND_X)
        # a crossing on the ring leaves the earlier lane's leg LEGROOM to reach its berth after it
        hi = min(end[a] - max(LEGROOM, RIN1[a]), end[b] - max(LEGROOM, RIN1[b])) if same(a, b) else \
            min(tend[a] - (max(MARG, RIN1[a]) if a not in bname else MARG), tend[b] - (max(MARG, RIN1[b]) if b not in bname else MARG))
        n_empty += hi < lo + G
        win[(a, b)] = (lo, max(hi, lo + G))
    if n_empty:
        # (an inverted pair with no room to cross is given a grid step at its window's start: a plan the geometry then
        # pays for -- the frame's rings started at the source on zynq's U1 to U5)
        print(f'   crossing windows EMPTY, held open a grid step: {n_empty} of {len(win)}')
    m = joint.m if joint is not None else cp_model.CpModel()
    NV0 = len(m.Proto().variables)
    WLIT = {}
    if check and core:
        # (the check's CORE: each crossing's window held by two assumption literals, so a model with no plan names the
        # crossings whose windows it could not hold together -- the ends model prices those crossings and searches again,
        # whole_ends.checked. The model is the same: every assumption holds)
        # (...its domain never empty: a frame whose lanes end before they start -- a destination against its source's
        # face -- has no place for a crossing, and its windows' assumptions say so: no plan, the crossings named)
        t = {k: m.NewIntVar(Q(U_LO), max(Q(U_HI + G), Q(U_LO)), f't_{k[0]}_{k[1]}') for k in win}
        for k, (lo, hi) in win.items():
            a_l, a_h = m.NewBoolVar(''), m.NewBoolVar('')
            m.Add(t[k] >= Q(lo)).OnlyEnforceIf(a_l); m.Add(t[k] <= Q(hi)).OnlyEnforceIf(a_h)
            WLIT[a_l.Index()], WLIT[a_h.Index()] = k, k
    else:
        t = {k: m.NewIntVar(Q(lo), Q(hi), f't_{k[0]}_{k[1]}') for k, (lo, hi) in win.items()}
    CROWD = {n: m.NewBoolVar(f'crowd_{n}') for n in M} if crowd else {}
    # (the check's RULES core, rules=True: every rule kept() and present() guard held by an assumption of its own, one
    # per (lane, rule family) -- a model with no plan names the lanes and the rules of theirs it could not hold
    # together, which a core of crossing windows cannot: a lane with no change position left (its window empty or all
    # cut) or a clique of crossings the layers cannot colour holds whatever the windows are. The model is the same:
    # every assumption holds)
    RLIT = {}

    def rlit(n_, fam):
        if lanecore:
            fam = '*'                  # (lanecore: every rule of a lane on one literal -- the core names LANES)
        if (n_, fam) not in RLIT:
            RLIT[(n_, fam)] = m.NewBoolVar(f'rule_{n_}_{fam}')
        return RLIT[(n_, fam)]
    rules_on = bool(check and core and rules and not crowd)

    def present(lit, n):
        """a crossing's room along lane n is there when `lit` -- and, in the CROWD diagnosis, n is not crowded"""
        if rules_on:
            q_, a_ = m.NewBoolVar(''), rlit(n, 'space')
            m.AddBoolAnd([lit, a_]).OnlyEnforceIf(q_)
            m.AddBoolOr([lit.Not(), a_.Not(), q_])
            return q_
        if not CROWD:
            return lit
        q_ = m.NewBoolVar('')
        m.AddBoolAnd([lit, CROWD[n].Not()]).OnlyEnforceIf(q_)
        m.AddBoolOr([lit.Not(), CROWD[n], q_])
        return q_

    def kept(*ns, fam=''):
        """the enforcement of a rule on lanes `ns` that a CROWDED one sheds: none, or (the CROWD diagnosis) each of
        them not crowded -- a crowded lane keeps only its order in the braid and its count of changes: its crossings'
        layers, its changes' room from them, its ends' layers (VBAN, VSEP, a pair's tips) and a pair's zigzag and
        crossover go with its spacing, so the diagnosis names lanes on the layers' account too (the zynq LVDS bus on
        escapes: five lanes up the channel between the arrays across five along it, their ends' runs crossing in U5's
        own escapes, VSEP -- the spacing alone freed, no lane named, and three rounds laid the same ends)"""
        if rules_on:
            return [rlit(n_, fam) for n_ in ns]
        return [CROWD[n_].Not() for n_ in ns if n_ in CROWD]
    # (a fresh solve's first plan in two steps, below: each crossing's two layers there, and the constraint that holds
    # them apart -- emptied in the first step's copy of the model, the model itself untouched)
    FIRST = NL > 2 and not hint and not check and not crowd
    LAB, LAB_CT = {}, []
    # ---- geometry cuts (whole_geo.py's islands a lane could not be kept off): none of that lane's crossings in the span
    CUTS = []
    for fn_ in cuts:
        CUTS += json.load(open(fn_)).get('cuts', [])
    ncut = 0
    # (CUTS_FIRM=1: each of the CUTS files' cuts held unless its BROKEN flag, priced W_FIRM -- held wherever a plan
    # holds them all, broken only where none does)
    FIRM = awx_settings.get('CUTS_FIRM') == '1'
    firm_broken = {}
    for cu_ in sorted({(c_['lane'], round(c_['u_lo'], 3), round(c_['u_hi'], 3)) for c_ in CUTS}):
        n_, lo_, hi_ = cu_
        brk_ = []
        if FIRM:
            firm_broken[('island',) + cu_] = m.NewBoolVar('')
            brk_ = [firm_broken[('island',) + cu_].Not()]
        for key in t:
            if n_ not in key:
                continue
            a_ = m.NewBoolVar('')
            m.Add(t[key] <= Q(lo_)).OnlyEnforceIf([a_] + brk_)
            m.Add(t[key] >= Q(hi_) + 1).OnlyEnforceIf([a_.Not()] + brk_)
            ncut += 1
    if CUTS:
        print(f'   geometry cuts: {len(CUTS)} island spans, {ncut} crossing constraints')
    VCUTS = []
    for fn_ in cuts:
        VCUTS += json.load(open(fn_)).get('vcuts', [])
    # ...and a pair's built-in via cuts, at its route's known turns: its trunk's spine corners, its ring's (the pad box's
    # corners) and the handoff from the one onto the other
    NVC0 = len(VCUTS)
    for n in prs:
        if n not in M:
            continue
        turns = [(s_, d_) for _i, s_, d_ in spine.corners(TURN_DEG) if entry[n] < s_ < tend[n]]
        if n in bname:
            sp_ = ring_of[bname[n]]
            turns += [(u_, d_) for _i, sb_, d_ in sp_.corners(TURN_DEG) for u_ in [u_ring(n, sb_)] if Hn[n] < u_ < end[n]]
            dh = _deg(route_dir(n, Hn[n] - G), route_dir(n, Hn[n] + G))
            if dh >= TURN_DEG and entry[n] < Hn[n] < end[n]:
                turns.append((Hn[n], dh))
        VCUTS += [{'lane': n, 'u': u_, 'w': LD(n) + turn_room(d_)} for u_, d_ in turns]
    if len(VCUTS) > NVC0:
        print(f'   built-in via cuts at the pairs\' known turns: {len(VCUTS) - NVC0}')
    # ...and at the OTHER PARTS' PADS on the trunk and the TEETH of the nets outside the bus (whole_ctx.foreign_teeth:
    # their stubs' ends on the arrays' box lines): a lane whose reference (its taut path, whole_frame.ref) passes within
    # a via's reach of one -- its half size, a via's copper and clearance, a pair's barrel offset, and a lane pitch the
    # geometry may move it -- keeps its changes off that stretch (K35: SDQS0's dive planned beside C5's pad, 0.127 from
    # it where 0.242 was asked, and the geometry folded the pair round it). A PAIR's stretch is longer by its dive's
    # straight run (L_DIVE) either side: its lane bends round the item, and the pair router neither turns at its via
    # nor within that run of one (K41: SDQS0's dive planned 0.6 past its tooth, where its lane bent round SDQ4's tooth
    # beside it, turned 75 degrees at the via)
    NVC1 = len(VCUTS)
    off_ = {n: (_pairs.dive_offset(ctx.cfg, _pairs.pitch(TRK) / 2) if n in prs else 0.0) for n in M}
    items = whole_frame.via_cut_items(ctx, Fr)
    en_, te_ = (np.array([v_[n] for n in M]) for v_ in (entry, tend))         # (the stretch reaches into the trunk's route)
    run_ = np.array([LD(n) if n in prs else 0.0 for n in M])
    for (px_, py_), rp_ in items:
        sp_, op_ = (float(v_) for v_ in spine.project_pt((px_, py_)))
        yes_, w_ = change_places.beside(sp_, op_, rp_, np.array([whole_frame.ref(Fr, n, sp_) for n in M]), en_, te_, SZ,
                                        np.array([off_[n] for n in M]), run_)
        VCUTS += [{'lane': M[i_], 'u': sp_, 'w': float(w_[i_]), 'built': 1} for i_ in np.nonzero(yes_)[0]]
    if len(VCUTS) > NVC1:
        print(f'   built-in via cuts at other parts\' pads and the teeth outside the bus: {len(VCUTS) - NVC1}')
    # (the same past the HANDOFF, on a ring lane's ring stretch -- the cuts above read the trunk
    # alone, and the passives hugging the destination's faces stand under the rings: a ring lane's change planned on a
    # 0402's pad there (zynq LVDS: CTRL_OUT2, TX_D1, TX_D0 on C145 / C146 under U5's south face). A pad across the
    # ring's stack (its lanes' pitches and a standoff out) cuts each lane by that lane's own place in the stack)
    NVC2 = len(VCUTS)
    if ring_of:
        VCUTS += whole_frame.ring_via_cuts(ctx, Fr, items, Hn, rs, end, u_ring, LD, off_)
        if len(VCUTS) > NVC2:
            print(f'   built-in via cuts on the rings at other parts\' pads: {len(VCUTS) - NVC2}')
    # ...and where a PAIR's DIVE meets the copper in front of its tooth: a pair whose tooth is a surface stub may change
    # layer in the face band (TVIA -- the band waived, its dive room kept), where the arrays' ends stand thick -- its
    # neighbours' stubs and their dog-bone vias, the bus's own among them, which no cut above reads. The dive as the pair
    # router lays it -- its two barrels a dive offset either side of the line and each leg's straight run either side of
    # them along the line -- tested against every other net's copper on the bench at each step of its window there;
    # where it does not stand clear, no change. Unread, a DDR strobe pair's dive stood a dive room past its tooth
    # between two neighbours' tooth vias, the embed laid it square across its way to fit, the pair router could not lay
    # it, and the dive moved on along its tooth's face crowded a neighbour there
    NVC3 = len(VCUTS)
    off_d = _pairs.dive_offset(ctx.cfg, _pairs.pitch(TRK) / 2)
    hp_ = _pairs.pitch(TRK) / 2
    pads_ = [p_ for fp_ in ctx.pcb.footprints.values() for p_ in fp_.pads]
    for n in sorted(TVIA):
        if n not in prs or n not in M:
            continue
        nids_ = {ctx.byname[leg][0] for leg in prs[n]}
        lo_, hi_ = entry[n] + VIN0[n], min(BAND, end[n] - VIN1[n])
        blocked, s_ = [], lo_
        while s_ <= hi_ + 1e-9:
            P0, P1 = spine.xy(s_ - G, whole_frame.ref(Fr, n, s_ - G)), spine.xy(s_ + G, whole_frame.ref(Fr, n, s_ + G))
            P = spine.xy(s_, whole_frame.ref(Fr, n, s_))
            dl_ = math.hypot(P1[0] - P0[0], P1[1] - P0[1]) or 1.0
            if not dive_clear(ctx.base_segments, ctx.base_vias, pads_, nids_, P,
                              ((P1[0] - P0[0]) / dl_, (P1[1] - P0[1]) / dl_), off_d, hp_, L_DIVE,
                              holes=board_rules.standing_holes(ctx)):
                blocked.append(s_)
            s_ += G
        # (not a built-in cut: those are waived in a tooth via's own window, which is where this one stands)
        VCUTS += [{'lane': n, 'u': (a_ + b_) / 2, 'w': (b_ - a_) / 2 + G} for a_, b_ in blocked_spans(blocked, G)]
    if len(VCUTS) > NVC3:
        print(f'   built-in via cuts where a pair\'s dive meets the copper in front of its tooth: {len(VCUTS) - NVC3}')
    # ...and at the board's KEEP-OUT areas (plan_audit.keepout_areas: the rule areas with tracks not allowed, the mask
    # artwork): a via stands on every layer, so a lane whose reference route passes within a via's reach of one -- its
    # half size, the area's own clearance, a pair's barrel offset, and a lane pitch the geometry may move it -- keeps
    # its changes off that stretch, whatever layer it runs on there, as it does at another part's pad. Not a built-in
    # cut: a tooth's own via has no place in a keep-out either. Unread, a logo in the mask a millimetre in front of an
    # array's face had three changes planned in the strip between the two, where four lanes of the face's layer fit and
    # no via beside them: the embedding moved each via out of the area to the nearest free place, on the wrong side of
    # a lane the plan keeps it clear of, and two lanes of one layer stood across each other for every round after
    NVC4 = len(VCUTS)
    if NL > 2 and _kos:
        for (nm_a, pa_, ha_, _la, _ba, _na), ck_ in zip(_kos, _paa.keepout_clearances(ctx.pcb, ctx.cfg.layers)):
            for n in M:
                ra_ = _refa.get(n, ())
                if not len(ra_):
                    continue
                near_k = _paa.keepout_dist(ra_[:, 1:3], pa_, ha_) < VIA / 2 + (CLR if ck_ is None else ck_) + off_[n] + PITCH
                us_ = sorted(float(u_) for u_ in ra_[near_k, 0] if entry[n] <= u_ <= end[n])
                VCUTS += [{'lane': n, 'u': (a_ + b_) / 2, 'w': (b_ - a_) / 2 + G} for a_, b_ in blocked_spans(us_, G)]
    if len(VCUTS) > NVC4:
        print(f'   via cuts at the board\'s keep-out areas: {len(VCUTS) - NVC4} -- ' + ', '.join(
            f"{c_['lane']} {c_['u'] - c_['w']:.2f}..{c_['u'] + c_['w']:.2f}" for c_ in VCUTS[NVC4:][:12]))
    if measure:
        # (MEASURED: each lane's change domain as the rows below have it -- its first place past its tooth's end room
        # and the face band (a blocked front's and an island's own window aside), its last before its berth's end room
        # -- and whether a change has a place in it at all, the built-in via cuts taken out; each KEEP-OUT on its way
        # whose span stands before that first place (or past that last), with no via of its own clear before it on
        # its escape: an end on the keep-out's layers there has no plan)
        T0m = {c_[0] for c_ in LAYER_CUTS if c_[1] == 0} | CHAN_T0
        DOGm = collections.defaultdict(list)
        for c_ in LAYER_CUTS + [c_ for c_ in CHAN_CUTS if c_[7] is not None]:
            DOGm[c_[0]].append((Q(c_[7]), Q(c_[8])))
        BAND_m = float(spine.project_pt((Fr.SB[2], (Fr.SB[1] + Fr.SB[3]) / 2))[0]) + FACE_ROOM
        out_ = {'rooms': {}, 'short': [], 'cutout': [], 'islands': [], 'band': BAND_m, 'grid': G}
        for n in M:
            lo_q, hi_q = (int(v_) for v_ in change_places.window(entry[n], end[n], VIN0[n], VIN1[n], BAND_m, G,
                                                                 waived=n in T0m, ahead=NL == 2))
            out_['rooms'][n] = [float(entry[n]), float(end[n]), float(VIN0[n]), float(VIN1[n]), lo_q * G, hi_q * G]
            if lo_q >= hi_q + 1:
                out_['short'].append(n)
                continue
            may_ = [True] * (hi_q - lo_q + 1)
            for c_ in VCUTS:
                if c_['lane'] != n:
                    continue
                for x_ in range(max(lo_q, Q(c_['u'] - c_['w']) + 1), min(hi_q, Q(c_['u'] + c_['w']) - 1) + 1):
                    if not (c_.get('built', 0) and any(a_ <= x_ <= b_ for a_, b_ in DOGm.get(n, ()))):
                        may_[x_ - lo_q] = False
            if not any(may_):
                out_['cutout'].append(n)
        for c_ in sorted(CHAN_CUTS, key=lambda c_: c_[:7]):
            n_, isl_, _L, _lu, _hu, lo_c, hi_c, _w0, _w1 = c_
            if not str(isl_).startswith('chan keepout') or n_ not in out_['rooms']:
                continue
            blk_ = [LAYN[q_] for q_ in CHAN_BLK.get(c_, [])]
            _e, _d, _v0, _v1, lo_, hi_ = out_['rooms'][n_]
            for k_, ahead_ in ((0, lo_c < lo_), (1, hi_c > hi_)):
                if not ahead_:
                    continue
                # (a single's own window before the island, as the rows above open one: a via of its own clear on
                # its escape -- the tooth's always, the berth's on a trunk lane -- its change stands there)
                if n_ not in prs and k_ == 0 and lo_c < entry[n_] + VIN0[n_] + G and \
                        via_room(n_, 0, lo_c - entry[n_]) is not None:
                    continue
                if n_ not in prs and k_ == 1 and n_ not in bname and hi_c > end[n_] - VIN1[n_] - G and \
                        via_room(n_, 1, end[n_] - hi_c) is not None:
                    continue
                out_['islands'].append([n_, k_, blk_, float(lo_c), float(hi_c), str(isl_)])
        return out_
    # ---- the braid rule over every triple
    nt = 0
    for i, j, k in itertools.combinations(Ln, 3):
        ij, ik, jk = (i, j) in t, (i, k) in t, (j, k) in t
        if ij and ik and jk:
            b1 = m.NewBoolVar('')
            m.Add(t[(i, j)] < t[(i, k)]).OnlyEnforceIf(b1); m.Add(t[(i, k)] < t[(j, k)]).OnlyEnforceIf(b1)
            m.Add(t[(j, k)] < t[(i, k)]).OnlyEnforceIf(b1.Not()); m.Add(t[(i, k)] < t[(i, j)]).OnlyEnforceIf(b1.Not())
            nt += 1
        elif ij and ik:
            m.Add(t[(i, j)] < t[(i, k)]); nt += 1
        elif ik and jk:
            m.Add(t[(j, k)] < t[(i, k)]); nt += 1
        elif ij and jk:
            raise SystemExit(f'inconsistent triple {i} {j} {k}')
    ev = collections.defaultdict(list)
    for key in t:
        for n in key: ev[n].append(key)
    P_STAY = PITCH                        # along a STAYER two crossings sit a pitch apart (its crossers are parallel there)
    MV = {}
    # (the mover / stayer model) every crossing has a MOVER (the steep lane, crossing over) and a STAYER; along a stayer
    # its crossings are P_STAY apart in s, along a mover PITCH / sqrt(1 + K_SWEEP^2) (a sweep): the mover chosen by the solve
    ivs_of = collections.defaultdict(list)
    w_move, w_stay = max(1, QU(PITCH / math.sqrt(1 + K_SWEEP * K_SWEEP))), max(1, QU(P_STAY))
    for key in t:
        a, b = key
        mv = m.NewBoolVar('')                           # True: a moves, b stays
        MV[key] = mv
        if NL > 2:
            continue                    # (spaced per the crosser's layer, below, where the runs' layers are known)
        ivs_of[a].append(m.NewOptionalFixedSizeIntervalVar(t[key], w_move, present(mv, a), ''))
        ivs_of[a].append(m.NewOptionalFixedSizeIntervalVar(t[key], w_stay, present(mv.Not(), a), ''))
        ivs_of[b].append(m.NewOptionalFixedSizeIntervalVar(t[key], w_move, present(mv.Not(), b), ''))
        ivs_of[b].append(m.NewOptionalFixedSizeIntervalVar(t[key], w_stay, present(mv, b), ''))
    for n, ivs in ivs_of.items():
        m.AddNoOverlap(ivs)
    # a PAIR does not ZIGZAG: two of its crossings that pass lanes in OPPOSITE directions (one taking it north of a lane,
    # the other south of one) stand a pair's turn apart -- two 45-degree bends, each with its straight run, and its own
    # width -- or the geometry folds it between them (K35: SDQS0 run north on B to cross some lanes and back south to
    # cross others, a V in half a millimetre)
    zq = QU(2 * _pairs.turn_straight_steps(ctx.cfg) * ctx.cfg.grid_step + _pairs.pitch(TRK))
    n_zz = 0
    folds = set(folds)
    if hint and prs:
        with open(hint) as fh_:
            folds |= set(json.load(fh_).get('folds') or ())
    for n in M:
        if n not in prs or n in folds:
            continue
        ks = [k for k in t if n in k]
        way = {k: (1 if li[n] > li[k[1] if k[0] == n else k[0]] else -1) for k in ks}
        for k1, k2 in itertools.combinations(ks, 2):
            if way[k1] != way[k2]:
                # (only where the two crossings' WINDOWS hold a turn between them: two windows with no room for it --
                # a tight channel's crossings held open a grid step -- made the rule alone a model with no plan, and
                # the round laid nothing (a synth bus on a 4 mm gap: SYP3 between SYP1 and SYP0). The geometry pays
                # for the fold there, as it pays for the window held open)
                (l1, h1), (l2, h2) = [(Q(win[k_][0]), Q(win[k_][1])) for k_ in (k1, k2)]
                if h2 - l1 < zq and h1 - l2 < zq:
                    n_zz += 1
                    continue
                zb = m.NewBoolVar('')
                m.Add(t[k1] + zq <= t[k2]).OnlyEnforceIf([zb] + kept(n, fam='zigzag'))
                m.Add(t[k2] + zq <= t[k1]).OnlyEnforceIf([zb.Not()] + kept(n, fam='zigzag'))
    if n_zz:
        print(f'   pair zigzags with no room in their windows for a turn, left to the geometry: {n_zz}')
    # ---- layer changes
    cost = []
    # (a PLANE's layer priced (route_layers.plane_kinds, more layers than two and a signal layer among them): a GROUND
    # plane's per run, the flat price of each run a lane lays on it whatever its length (route_layers.gnd_run_vias) --
    # the layer kept for the lanes that save that many vias by it; a POWER plane's per run too
    # (route_layers.pwr_run_vias: a fallback, as a ground plane's) and by the run's LENGTH
    # (route_layers.pwr_vias_per_mm). Priced per cell (by the pour's fragility), a DDR bus's first solve took 709 s for
    # 308 and laid 78 vias for 40)
    PL_IDX, PW_IDX = [], []
    PL_PRICE = [0] * NL         # (a run's flat price on each layer, in vias: a ground plane's, a power plane's)
    PW_MM = 0.0                 # (a power plane's run, in vias a mm)
    PF_IDX, PF_MM = [], 0.0     # (a run off the bus's preferred layers, in vias a mm)
    if NL > 2:
        _w, kinds_ = _plane_weights(ctx, LAYN)
        if any(kinds_[L_] == '-' for L_ in LAYN):          # (every layer a plane's: no layer to keep them off)
            # (every inner layer a plane's -- no inner signal layer: a run on any plane a via, flat)
            in_ = route_layers.inner_signal(kinds_)
            PL_PRICE = [route_layers.gnd_run_vias(in_) if kinds_[L_] == 'gnd' else
                        route_layers.pwr_run_vias(in_) if kinds_[L_] == 'pwr' else 0.0 for L_ in LAYN]
            # (THE BUS'S PREFERRED LAYERS, its group's choice -- group_ends.prefer_rows: a run on a signal layer
            # outside them priced here as the group prices an end there. The group's split is where this solve
            # starts, and its via ends' layers are this solve's to choose: unpriced, a memory bus that had left the
            # back layer to a header in the group's model took it back in its own)
            pf_ = _bus_prefer()
            if pf_:
                PL_PRICE = [pf_[1] if kinds_[L_] == '-' and L_ not in pf_[0] else PL_PRICE[i_]
                            for i_, L_ in enumerate(LAYN)]
                # (...AND BY ITS LENGTH, on every layer outside them: an array lets a lane out on the layer it has
                # room on, and a lane left there for its whole length ran on a layer another bus had been left --
                # a header's lanes on three inner layers round an array, each a fence to the memory lanes beside it.
                # Priced by the mm, the lane changes to its bus's own layer where a via is cheaper than the run)
                if pf_[2] > 0:
                    PF_IDX, PF_MM = [i_ for i_, L_ in enumerate(LAYN) if L_ not in pf_[0]], pf_[2]
                print(f'   the bus\'s preferred layers ({", ".join(pf_[0])}): a run on another signal layer '
                      f'{pf_[1]:g} via(s)' + (f', a mm of a run on any other layer {PF_MM:g}' if PF_IDX else ''))
            PL_IDX = [i_ for i_ in range(NL) if PL_PRICE[i_] > 0]
            PW_MM = route_layers.pwr_vias_per_mm() if in_ else 0.0
            PW_IDX = [i_ for i_ in range(NL) if kinds_[LAYN[i_]] == 'pwr'] if PW_MM > 0 else []
        if PL_IDX or PW_IDX:
            print('   a run on a plane\'s layer priced: '
                  + ', '.join([f'{LAYN[i_]} ({kinds_[LAYN[i_]]}) {PL_PRICE[i_]:g} via(s) a run' for i_ in PL_IDX]
                              + [f'{LAYN[i_]} (pwr) {PW_MM:.3g} via(s) a mm' for i_ in PW_IDX]))
    # (the runs priced by their length: a power plane's, and one off the bus's preferred layers)
    MM_GROUPS = ([(PW_IDX, PW_MM)] if PW_IDX else []) + ([(PF_IDX, PF_MM)] if PF_IDX else [])
    chg, tot = {}, {}
    CDOM = {}                 # each lane's change places: (first, last) in steps of G
    EARLY_W = {}              # a walled lane -> the via's places beside its line before those, each (first, last)
    T0 = {c_[0] for c_ in LAYER_CUTS if c_[1] == 0} | CHAN_T0 | TVIA   # (a blocked tooth's change may stand in the face's band)
    for n in M:
        # (more layers than two: never before the lane's own entry -- a tooth via's window starts AT the tooth, no end
        # room, and rounded to the nearest step it opened half a step before it: the change laid ahead of the tooth,
        # the band TOOTH-OUT)
        lo_n, hi_n = (int(v_) for v_ in change_places.window(entry[n], end[n], VIN0[n], VIN1[n], BAND, G,
                                                                  waived=n in T0, ahead=NL == 2))
        # (a lane whose end rooms overlap has no room for a change: its changes stand inactive -- a domain from past its
        # end was no domain at all, and CP-SAT refused the whole model. The zynq LVDS on the human's ends: RX_D1, a pair
        # 1.14 mm of route u from its tooth to its berth, a dive room of 0.69 at each end)
        lo_n = min(lo_n, hi_n + 1)
        # (a WALLED lane's change may stand before that too -- in its end's room, in the face's band -- at a via's
        # place measured beside its line there (whole_cells.site_windows), and nowhere else before it: the room and
        # the band keep a change off places where its neighbours have not spread, and the place is measured clear of
        # them. A lane whose layer is shut a little past the band has its change there or none. Only there: where
        # the lanes have not spread a lane's line IS its reference line, the one the place was measured from --
        # farther on the plan sets it among its neighbours, a place beside the reference line may be the far side of
        # one of them, and a wall's cut keeps the lane's changes out of its stretch as ever)
        early_ = [(max(QU(a_), QU(entry[n])), min(Q(b_), lo_n - 1)) for a_, b_ in LANE_SITES.get(n, ())]
        early_ = EARLY_W[n] = sorted({w_ for w_ in early_ if w_[0] <= w_[1]})
        cs_ = [m.NewIntVar(min([lo_n] + [w_[0] for w_ in early_]), hi_n + 1, f'c_{n}_{k}') for k in range(KMAX)]
        CDOM[n] = (lo_n, hi_n + 1)
        act = [m.NewBoolVar('') for _ in range(KMAX)]
        for k in range(KMAX):
            m.Add(cs_[k] <= hi_n).OnlyEnforceIf(act[k]); m.Add(cs_[k] == hi_n + 1).OnlyEnforceIf(act[k].Not())
            if early_:
                at_e = [m.NewBoolVar('') for _ in range(len(early_) + 1)]
                m.Add(cs_[k] >= lo_n).OnlyEnforceIf(at_e[0])
                for (a_, b_), e_ in zip(early_, at_e[1:]):
                    m.Add(cs_[k] >= a_).OnlyEnforceIf(e_); m.Add(cs_[k] <= b_).OnlyEnforceIf(e_)
                m.AddBoolOr(at_e)
            if k:
                m.Add(cs_[k] >= cs_[k - 1] + Q(Dv[n])).OnlyEnforceIf(act[k]); m.AddImplication(act[k], act[k - 1])
        # a change's room from each of its lane's crossings, along s: a STAYER's via is passed by a steep mover at an
        # angle (VR_STAY x the room), a MOVER's via sits on its own steep track (the room itself) -- the room of both
        # lanes there, a PAIR crossing the via's lane the wider by its second leg: sized by the via's lane alone, SDQ13's
        # via stood 0.40 before SDQS1 swept across it, and the pair folded round it twice (K41). On more layers than two
        # the room is ONE row each way, its size the mover/stayer bit's (the stayer's where n stays): the same plans
        # as a row per choice
        before = {}
        for key in ev[n]:
            wide = Dv[n] + (_pairs.pitch(TRK) if (key[1] if key[0] == n else key[0]) in prs else 0.0)
            h_st, h_mv = QU(VR_STAY * wide / 2), QU(wide / 2)               # a room rounds UP to the grid
            stay = MV[key].Not() if key[0] == n else MV[key]
            bits = []
            for k in range(KMAX):
                bb = m.NewBoolVar('')
                if NL > 2:
                    h_e = h_mv + (h_st - h_mv) * ((1 - MV[key]) if key[0] == n else MV[key])
                    m.Add(cs_[k] + h_e <= t[key]).OnlyEnforceIf([bb] + kept(n, fam='room'))
                    m.Add(cs_[k] - h_e >= t[key]).OnlyEnforceIf([bb.Not(), act[k]] + kept(n, fam='room'))
                else:
                    for h_, lit in ((h_st, stay), (h_mv, stay.Not())):
                        m.Add(cs_[k] + h_ <= t[key]).OnlyEnforceIf([bb, lit] + kept(n, fam='room'))
                        m.Add(cs_[k] - h_ >= t[key]).OnlyEnforceIf([bb.Not(), act[k], lit] + kept(n, fam='room'))
                m.AddImplication(bb, act[k]); bits.append(bb)
            before[key] = bits
        if NL > 2:
            # (more layers than two: run k's layer y[k], after the lane's k-th change -- a change goes to another
            # layer, an unused one keeps it; the first run on its tooth's layer, the last on its berth's -- a via
            # end's on any its run fits on)
            y_ = [m.NewIntVar(0, NL - 1, f'y_{n}_{k}') for k in range(KMAX + 1)]
            for y_e, L_e, k_e in ((y_[0], tli[n], 0), (y_[KMAX], dli[n], 1)):
                if (n, k_e) in VEND:
                    for L_b in sorted(VBAN.get((n, k_e), ())):
                        m.Add(y_e != LAYN.index(L_b)).OnlyEnforceIf(kept(n, fam='vban'))
                    if check and not hint:
                        # (a check's first plan starts each via end on the layer its ends gave it: the layers it
                        # answers with (ends_y) are then the ends' own but where the plan needs another -- unhinted,
                        # 45 of a bus's 47 lanes came back on other layers)
                        m.AddHint(y_e, L_e)
                else:
                    # (the rule's family names the END whose layer is fixed: a rules core then says which of a lane's
                    # ends cannot hold its layer -- the tooth's, or the berth's)
                    m.Add(y_e == L_e).OnlyEnforceIf(kept(n, fam=('toothlay', 'berthlay')[k_e]))
            for k in range(KMAX):
                m.Add(y_[k + 1] != y_[k]).OnlyEnforceIf(act[k])
                m.Add(y_[k + 1] == y_[k]).OnlyEnforceIf(act[k].Not())
            YL[n] = y_
            if PL_IDX:
                # (run k is laid when k is 0 or its change is active; a run past the last change keeps that one's layer)
                tab_ = [int(round(W_V * PL_PRICE[i_])) if i_ in PL_IDX else 0 for i_ in range(NL)]
                for k in range(KMAX + 1):
                    on_ = m.NewIntVar(0, max(tab_), '')
                    m.AddElement(y_[k], tab_, on_)
                    if k == 0:
                        cost.append(on_)
                    else:
                        b_ = m.NewIntVar(0, max(tab_), '')
                        m.Add(b_ >= on_).OnlyEnforceIf(act[k - 1])
                        cost.append(b_)
            for idx_mm_, per_mm_ in MM_GROUPS:
                # (a power plane's run by its length, and an outer layer's: run k from the change before it -- the
                # lane's entry, for the first -- to its own, or the lane's end; a run not laid priced nothing)
                isp_tab = [1 if i_ in idx_mm_ else 0 for i_ in range(NL)]
                w_st = int(round(W_V * per_mm_ * G))        # (a step of G)
                e0_, e1_ = Q(entry[n]), Q(end[n])
                for k in range(KMAX + 1):
                    isp = m.NewBoolVar('')
                    m.AddElement(y_[k], isp_tab, isp)
                    a0_ = e0_ if k == 0 else cs_[k - 1]
                    a1_ = cs_[k] if k < KMAX else e1_
                    p_ = m.NewIntVar(0, w_st * max(1, e1_ - e0_ + 2), '')
                    m.Add(p_ >= w_st * (a1_ - a0_)).OnlyEnforceIf([isp] + ([act[k - 1]] if k else []))
                    cost.append(p_)
        else:
            m.AddBoolXOr(act + ([m.NewConstant(1)] if tl[n] == dl[n] else []))
        tot[n] = sum(act); chg[n] = (cs_, act)
        ev[n] = before
    # an OPPOSITE-HANDS pair (pairs.opposite_hands) swaps its legs at a dive, a crossover: it changes layer at least once.
    # On two layers, where its tooth and berth are on different layers the berth rule's parity already asks an odd
    # number; only where they share one could it plan none (and be laid uncrossed) -- the rule is added there alone, since
    # an added constraint that binds nothing still moves the solver to another of its equal optima. On more, a via end's
    # layer is the solve's: a pair from an F tooth to a via berth could end on F with no change at all, and no crossover
    # would be laid (whole_geo's XO_AT) -- the rule for every one
    for n in M:
        if n in prs and (NL > 2 or tl[n] == dl[n]) and _pairs.opposite_hands(ctx, n):
            m.Add(chg[n][1][0] == 1).OnlyEnforceIf(kept(n, fam='hands'))
    # two lanes' changes apart along one frame far enough that two on NEIGHBOURING lanes -- a lane pitch across -- clear
    # the via-to-via rule as the geometry plans it (a grid step over it): a via apart along left them 0.36 where the rule
    # is 0.38, for the geometry to spread. Only lanes that can BE neighbours: adjacent at the launch or at the berths,
    # or crossing each other (adjacent where they cross). Vias on lanes far apart across a frame stand side by side,
    # as the human's do; held single file along the whole frame, K35's trunk (6.5 mm between the arrays, a change
    # every 0.28) could not hold its changes. The geometry keeps the real via-to-via rule between every two vias, and
    # sends back a via cut where it cannot
    from fab_tiers import min_via_center_distance
    _VV = min_via_center_distance(VIA, CLR, ctx.cfg.via_drill, getattr(ctx.cfg, 'hole_to_hole_clearance', 0.0) or 0.0) \
        + ctx.cfg.grid_step
    STAGGER = max(VIA, math.sqrt(max(_VV * _VV - PITCH * PITCH, 0.0)))
    fr_ivs = collections.defaultdict(lambda: collections.defaultdict(list))      # frame -> lane -> its changes there
    w_s = max(1, Q(STAGGER))
    # (more layers than two: two CROSSING lanes stand stacked where they cross, not a lane pitch across -- their
    # changes apart by the whole via-to-via rule)
    fr_vv = collections.defaultdict(lambda: collections.defaultdict(list))
    w_v = max(1, QU(_VV))
    # (a change in its blocked end's window, between the stub and the copper, is a dog-bone's via at the array's edge,
    # its neighbours' a ball pitch across: no stagger along)
    DOG = collections.defaultdict(list)
    for (n_, k_, _L, lo_u, hi_u, lo_c, hi_c, w0, w1) in LAYER_CUTS + [c_ for c_ in CHAN_CUTS if c_[7] is not None]:
        DOG[n_].append((Q(w0), Q(w1)))
    for n in sorted(TVIA):
        DOG[n].append((Q(entry[n] + VIN0[n]), Q(entry[n] + VIN0[n] + VNEED)))
    # (a berth via's window, the same at its end -- for a single lane whose site is measured clear)
    for n in sorted(BVIA):
        DOG[n].append((Q(end[n] - VIN1[n] - VNEED), Q(end[n] - VIN1[n])))
    INWIN = {}                                          # (lane, change) -> it stands in its blocked end's window
    for n in M:
        cs_, act = chg[n]
        for i_x, (x, a_) in enumerate(zip(cs_, act)):
            if DOG.get(n):
                ins_ = []
                for lo_w, hi_w in DOG[n]:
                    w1, w2, w_ = m.NewBoolVar(''), m.NewBoolVar(''), m.NewBoolVar('')
                    m.Add(x >= lo_w).OnlyEnforceIf(w1); m.Add(x < lo_w).OnlyEnforceIf(w1.Not())
                    m.Add(x <= hi_w).OnlyEnforceIf(w2); m.Add(x > hi_w).OnlyEnforceIf(w2.Not())
                    m.AddBoolAnd([w1, w2]).OnlyEnforceIf(w_); m.AddBoolOr([w1.Not(), w2.Not(), w_])
                    ins_.append(w_)
                a2 = m.NewBoolVar('')                        # active and in no window: staggered
                m.AddImplication(a2, a_)
                for w_ in ins_:
                    m.AddImplication(a2, w_.Not())
                m.AddBoolOr([a_.Not(), a2] + ins_)
                INWIN[(n, i_x)] = ins_
                a_ = a2
            if n in bname:
                # its frame is the trunk before the handoff, its ring after
                inT, inR = m.NewBoolVar(''), m.NewBoolVar('')
                m.Add(x <= Q(Hn[n])).OnlyEnforceIf(inT); m.Add(x > Q(Hn[n])).OnlyEnforceIf(inR)
                m.AddBoolOr([inT.Not(), a_]); m.AddBoolOr([inR.Not(), a_])
                m.Add(inT + inR == 1).OnlyEnforceIf(a_); m.Add(inT + inR == 0).OnlyEnforceIf(a_.Not())
                fr_ivs['T'][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_s, inT, ''))
                fr_ivs[bname[n]][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_s, inR, ''))
                if NL > 2:
                    fr_vv['T'][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_v, inT, ''))
                    fr_vv[bname[n]][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_v, inR, ''))
            else:
                fr_ivs['T'][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_s, a_, ''))
                if NL > 2:
                    fr_vv['T'][n].append(m.NewOptionalFixedSizeIntervalVar(x, w_v, a_, ''))
    nbr = {frozenset(p_) for p_ in zip(Ln, Ln[1:])} | {frozenset(p_) for p_ in zip(Fn, Fn[1:])} | \
        {frozenset(k) for k in t}
    crossing_ = {frozenset(k) for k in t}
    for f_, by_lane in fr_ivs.items():
        for p_ in sorted(nbr, key=lambda p_: sorted(p_)):
            a_, b_ = sorted(p_)
            src_ = fr_vv[f_] if NL > 2 and p_ in crossing_ else by_lane
            if src_.get(a_) and src_.get(b_):
                m.AddNoOverlap(src_[a_] + src_[b_])
    # a PAIR's tips stand together (whole_frame: no other lane's end between them on the pair's layer): where the solve
    # chooses the ends' layers (more routing layers than two, via ends), every lane with an end between a pair's two
    # tips is on another layer than the pair at that end -- the relayer then lays them so (on the zynq's U1 the solve
    # put SPI_DI's tooth on RX_D4's layer between its tips, and the frame refused the pair split)
    if NL > 2:
        end_y = lambda n, k_: YL[n][0] if k_ == 0 else YL[n][KMAX]
        for (n, k1_), (o_, k2_) in VSEP:
            m.Add(end_y(n, k1_) != end_y(o_, k2_)).OnlyEnforceIf(kept(n, o_, fam='vsep'))
        for (n, k_), between_ in sorted(Fr.tip_between.items()):
            for o_ in between_:
                if n in YL and o_ in YL:
                    m.Add(end_y(n, k_) != end_y(o_, k_)).OnlyEnforceIf(kept(n, o_, fam='tips'))

    def run_at(n, before):
        """(more layers than two) the layer of lane n's run where `before` -- its changes before a point, in order --
        says it is: the run after the last of them"""
        i_ = m.NewIntVar(0, KMAX, '')
        m.Add(i_ == sum(before))
        L_ = m.NewIntVar(0, NL - 1, '')
        m.AddElement(i_, YL[n], L_)
        return L_
    # (more layers than two) a lane's crossings are spaced along it only among the crossers ON ONE LAYER: two lanes on
    # two other layers cross it at one point, stacked, as a human's families on B and In1 run over one another. Spaced
    # whatever the crossers' layers, as two layers need it (every crosser on the other one), the zynq LVDS bus's round 1
    # (215 crossings, U5 3.7 mm from U1) was infeasible on three layers and on four; spaced per layer, four layers
    # planned it at 28 vias. A change is a via, through every layer: its room from each crossing stands as before
    LS = collections.defaultdict(list)              # (lane, the crosser's layer) -> its crossings' rooms there
    # ...and STACKED crossers clear of each other's vias: a crosser's change is a through via, its room kept from its own
    # lane's crossings only -- a crosser on another layer stacked at the same point stood over it. A crosser with an
    # active change within two via rooms of its crossing takes the lane's whole stacking room there (a cumulative per
    # crossed lane, capacity NL - 1: a via-free crosser one unit, so up to NL - 1 stack; one with a via near, all)
    CU = collections.defaultdict(lambda: ([], []))   # crossed lane -> (its crossings' rooms, their demands)
    DQ = QU(2 * VNEED)

    # (a crossing's before-bits are tied to the places by the room rule, which the CROWD diagnosis and a check's rules
    # may shed: there each change's nearness, and each run, is read off the places)
    MONO = not rules_on and not CROWD

    def via_near(c_, key):
        """the crosser c_ has an active change within DQ of crossing `key`: its stacking room there whole"""
        if MONO:
            vb = m.NewBoolVar('')
            # (one way: the bit only RAISES a demand, so a change near forces it and nothing more is needed -- each
            # active change past DQ on the side of the crossing its before-bit there puts it: the same plans as the
            # bit read both ways off the places, in a model with 30% fewer variables)
            for x_, a_, bb_ in zip(*chg[c_], ev[c_][key]):
                m.Add(x_ <= t[key] - DQ - 1).OnlyEnforceIf([vb.Not(), a_, bb_])
                m.Add(x_ >= t[key] + DQ + 1).OnlyEnforceIf([vb.Not(), a_, bb_.Not()])
            return vb
        nears = []
        for x_, a_ in zip(*chg[c_]):
            lo_b, hi_b, nb = m.NewBoolVar(''), m.NewBoolVar(''), m.NewBoolVar('')
            m.Add(x_ - t[key] <= DQ).OnlyEnforceIf(lo_b); m.Add(x_ - t[key] > DQ).OnlyEnforceIf(lo_b.Not())
            m.Add(t[key] - x_ <= DQ).OnlyEnforceIf(hi_b); m.Add(t[key] - x_ > DQ).OnlyEnforceIf(hi_b.Not())
            m.AddBoolAnd([a_, lo_b, hi_b]).OnlyEnforceIf(nb); m.AddBoolOr([a_.Not(), lo_b.Not(), hi_b.Not(), nb])
            nears.append(nb)
        vb = m.NewBoolVar('')
        m.AddMaxEquality(vb, nears)
        return vb
    # (MONO) a lane's run j on each layer, and its layer where monotone bits say -- the bits a point's, in order, the
    # active changes a prefix: its run there is j where bit j-1 holds and bit j does not
    run_enf = lambda before, j_: ([before[j_ - 1]] if j_ else []) + ([before[j_].Not()] if j_ < len(before) else [])
    ZL = {}

    def run_lits(n, j_):
        """lane n's run j_ on each layer: one literal per layer, exactly one"""
        if (n, j_) not in ZL:
            zs_ = [m.NewBoolVar('') for _ in range(NL)]
            for l_, z_ in enumerate(zs_):
                m.Add(YL[n][j_] == l_).OnlyEnforceIf(z_); m.Add(YL[n][j_] != l_).OnlyEnforceIf(z_.Not())
            m.AddExactlyOne(zs_)
            ZL[(n, j_)] = zs_
        return ZL[(n, j_)]

    def layer_lits(n, before):
        """lane n's layer where its monotone bits `before` put it, one literal per layer: exactly one, and set wherever
        the run there is on that layer -- clauses one way, no Element, no integer, for the presolve to expand (the
        layers' rule at a crossing and its spacing presence read the literals; a sixth of the presolved model's
        constraints and two fifths of its clauses left out)"""
        F_ = [m.NewBoolVar('') for _ in range(NL)]
        m.AddExactlyOne(F_)
        for j_ in range(1, len(before)):
            m.AddImplication(before[j_], before[j_ - 1])
        for j_ in range(len(before) + 1):
            enf_ = run_enf(before, j_)
            zs_ = run_lits(n, j_)
            for l_ in range(NL):
                m.AddBoolOr([e_.Not() for e_ in enf_] + [zs_[l_].Not(), F_[l_]])
        return F_
    for key in t:
        a, b = key
        if NL > 2:
            # crossing lanes DIFFER: the run each is on there (its changes before the crossing: they stand in order)
            if MONO:
                La_, Lb_ = layer_lits(a, ev[a][key]), layer_lits(b, ev[b][key])
                for l_ in range(NL):
                    LAB_CT.append(m.AddBoolOr([La_[l_].Not(), Lb_[l_].Not()]).Index())
            else:
                La_, Lb_ = run_at(a, ev[a][key]), run_at(b, ev[b][key])
                ct_ = m.Add(La_ != Lb_)
                ct_.OnlyEnforceIf(kept(a, b, fam='layers'))
                LAB_CT.append(ct_.Index())
            LAB[key] = (La_, Lb_)
            # each side's room ONE interval, its size the mover/stayer bit's (w_move along the lane that moves, w_stay
            # along the one that stays), shared by the stack's cumulative and the spacing on the crosser's layer: the
            # same plans as a mover's and a stayer's interval each, in a model some 30% smaller whose search finds and
            # proves them sooner
            dom_t = list(m.Proto().variables[t[key].Index()].domain)
            for lane_, c_, mv_, Lx_ in ((a, b, MV[key], Lb_), (b, a, 1 - MV[key], La_)):
                vb = via_near(c_, key)
                sz_ = w_stay + (w_move - w_stay) * mv_
                e_ = m.NewIntVar(dom_t[0] + min(w_move, w_stay), dom_t[-1] + max(w_move, w_stay), '')
                m.Add(e_ == t[key] + sz_)
                if not rules_on and not CROWD:
                    CU[lane_][0].append(m.NewIntervalVar(t[key], sz_, e_, ''))
                else:
                    CU[lane_][0].append(m.NewOptionalIntervalVar(t[key], sz_, e_, present(m.NewConstant(1), lane_), ''))
                CU[lane_][1].append(1 + (NL - 2) * vb)
                for l_ in range(NL):
                    if MONO:
                        on_l = Lx_[l_]
                    else:
                        on_l = m.NewBoolVar('')
                        m.Add(Lx_ == l_).OnlyEnforceIf(on_l); m.Add(Lx_ != l_).OnlyEnforceIf(on_l.Not())
                    LS[(lane_, l_)].append(m.NewOptionalIntervalVar(t[key], sz_, e_, present(on_l, lane_), ''))
            continue
        # crossing lanes DIFFER: tl_a ^ tl_b ^ Ca ^ Cb == 1, i.e. XOR(parity bits [+ 1 when the teeth differ]) == 1
        lits = ev[a][key] + ev[b][key]
        if tl[a] ^ tl[b] == 1: lits = lits + [m.NewConstant(1)]
        m.AddBoolXOr(lits)
    for _k in sorted(LS):
        if len(LS[_k]) > 1:
            m.AddNoOverlap(LS[_k])
    for _k in sorted(CU):
        if len(CU[_k][0]) > 1:
            m.AddCumulative(CU[_k][0], CU[_k][1], NL - 1)
    # ---- via cuts (whole_geo.py: a change the geometry could not give its room): that lane's changes stay out of the window
    # (a BUILT-IN cut gives way in a lane's blocked end's window: the ends model measured a via there clear of every
    # copper on every layer, where the built-in cut only reads a pad within reach of the lane's reference path)
    filed = {(c_['lane'], round(c_['u'], 3), round(c_['w'], 3)) for c_ in VCUTS[:NVC0]}     # (the cut files')
    for vc_ in sorted({(c_['lane'], round(c_['u'], 3), round(c_['w'], 3), c_.get('built', 0)) for c_ in VCUTS}):
        n_, u_, w_, bi_ = vc_
        if n_ not in chg:
            continue
        brk_ = []
        if FIRM and not bi_ and vc_[:3] in filed:
            firm_broken[('via',) + vc_[:3]] = m.NewBoolVar('')
            brk_ = [firm_broken[('via',) + vc_[:3]]]
        cs_v, act_v = chg[n_]
        for i_x, (x_, a_) in enumerate(zip(cs_v, act_v)):
            lo_b, hi_b = m.NewBoolVar(''), m.NewBoolVar('')
            m.Add(x_ <= Q(u_ - w_)).OnlyEnforceIf(lo_b); m.Add(x_ >= Q(u_ + w_)).OnlyEnforceIf(hi_b)
            m.AddBoolOr([lo_b, hi_b, a_.Not()] + (INWIN.get((n_, i_x), []) if bi_ else []) + brk_)
    if VCUTS:
        print(f'   via cuts: {len(VCUTS)}')
    # ---- SOFT cuts (SOFT_CUTS=GEO.json,..: the geometry's cuts, as CUTS reads them, that left no plan as hard ones --
    # whole_route's fallback): each its own BROKEN flag, its constraints held while the flag is off, the flag priced
    # W_SOFT vias -- above a dive's two, so the solve still buys the vias to keep a lane off an island or a change out of
    # a window as a hard cut would, but takes the break where nothing else gives a plan; below a net over two (W_OVER)
    SOFT = []
    for fn_ in soft_cuts:
        j_ = json.load(open(fn_))
        SOFT += [('island', c_['lane'], round(c_['u_lo'], 3), round(c_['u_hi'], 3)) for c_ in j_.get('cuts', [])]
        SOFT += [('via', c_['lane'], round(c_['u'], 3), round(c_['w'], 3)) for c_ in j_.get('vcuts', [])]
    soft_broken = {}
    for sc_ in sorted(set(SOFT)):
        kind_, n_, p_, q_ = sc_
        br_ = m.NewBoolVar('')
        if kind_ == 'island':
            hit_ = False
            for key in t:
                if n_ not in key:
                    continue
                a_ = m.NewBoolVar('')
                m.Add(t[key] <= Q(p_)).OnlyEnforceIf([a_, br_.Not()])
                m.Add(t[key] >= Q(q_) + 1).OnlyEnforceIf([a_.Not(), br_.Not()])
                hit_ = True
        else:
            hit_ = n_ in chg
            if hit_:
                for x_, a_ in zip(*chg[n_]):
                    lo_b, hi_b = m.NewBoolVar(''), m.NewBoolVar('')
                    m.Add(x_ <= Q(p_ - q_)).OnlyEnforceIf(lo_b); m.Add(x_ >= Q(p_ + q_)).OnlyEnforceIf(hi_b)
                    m.AddBoolOr([lo_b, hi_b, a_.Not(), br_])
        if hit_:
            soft_broken[sc_] = br_
        else:
            m.Add(br_ == 0)
    if SOFT:
        print(f'   soft cuts: {len(soft_broken)} ({sum(1 for s_ in soft_broken if s_[0] == "island")} island, '
              f'{sum(1 for s_ in soft_broken if s_[0] == "via")} via), each {W_SOFT / W_V:g} vias when broken')
    # ---- LAYER cuts (the blocked fronts, above): no change of the lane inside the span, and its layer there -- its end's
    # layer flipped by the changes before the span -- the other; soft as the geometry's cuts are, priced W_SOFT broken
    # (a keep-out area's, W_FIRM)
    for (n_, k_, L_, lo_u, hi_u, lo_c, hi_c, w0, w1) in LAYER_CUTS + CHAN_CUTS:
        cut_ = (n_, k_, L_, lo_u, hi_u, lo_c, hi_c, w0, w1)
        # (its broken flag by its span and layer too: two cuts of one lane and name from one place shared a flag, and
        # the earlier was free to break)
        bkey_ = ('layer', n_, str(k_), round(lo_u, 3), round(hi_u, 3), L_)
        cs_l, act_l = chg[n_]
        br_ = m.NewBoolVar('')
        bef = []
        # (a WALL's cut and a via's place beside the lane's line near its tooth, EARLY_W: a change may stand at such
        # a place inside the wall's stretch, and the run it begins is held off the wall's layer as the run before the
        # stretch is)
        sites_ = EARLY_W.get(n_, ()) if cut_ in CHAN_WALL else ()
        ins_l = []
        for x_, a_ in zip(cs_l, act_l):
            lo_b, hi_b, b_ = m.NewBoolVar(''), m.NewBoolVar(''), m.NewBoolVar('')
            m.Add(x_ <= Q(lo_c)).OnlyEnforceIf(lo_b); m.Add(x_ >= QU(hi_c)).OnlyEnforceIf(hi_b)
            at_ = []
            for a0_, a1_ in sites_:
                s_b = m.NewBoolVar('')
                m.Add(x_ >= a0_).OnlyEnforceIf(s_b); m.Add(x_ <= a1_).OnlyEnforceIf(s_b)
                at_.append(s_b)
            m.AddBoolOr([lo_b, hi_b, a_.Not(), br_] + at_)
            m.Add(x_ <= Q(lo_u)).OnlyEnforceIf(b_); m.Add(x_ > Q(lo_u)).OnlyEnforceIf(b_.Not())
            bef.append(b_)
            if at_:
                past_, in_ = m.NewBoolVar(''), m.NewBoolVar('')
                m.Add(x_ > Q(hi_u)).OnlyEnforceIf(past_); m.Add(x_ <= Q(hi_u)).OnlyEnforceIf(past_.Not())
                m.AddBoolOr([b_, past_, in_]); m.AddImplication(in_, b_.Not()); m.AddImplication(in_, past_.Not())
                ins_l.append((in_, a_))
            else:
                ins_l.append(None)
        if NL > 2:
            # (more layers than two: off the BLOCKED layers across the span -- a front's, its end's own; an island's,
            # every layer it stands on -- on any other)
            blks_ = [(tli[n_] if k_ == 0 else dli[n_])] if k_ in (0, 1) else CHAN_BLK.get(cut_, [1 - L_])
            run_ = run_at(n_, bef)
            for blk_ in blks_:
                m.Add(run_ != blk_).OnlyEnforceIf(br_.Not())
                for i_x, in_a in enumerate(ins_l):
                    if in_a is not None:
                        m.Add(YL[n_][i_x + 1] != blk_).OnlyEnforceIf([in_a[0], in_a[1], br_.Not()])
            # (a KEEP-OUT area's cut FIRM: the router stamps the area exactly, so a lane planned through it is a lane not
            # laid, dearer than any vias -- soft, sdi_mipi_conv's SDI_D1 on four layers was planned through the area
            # round U15 every round, its changes off In2.Cu and back dearer than the break, and never laid; firm, the
            # cut held and the lane was laid. Another net's TRACK the same, a cut its file marks firm (whole_route's
            # audit_layer_cuts): a lane planned across it on its layer is not laid either -- soft, sdi_mipi_conv's
            # SDI_D6, already over two vias, broke its cut under ~{DDR3_CS} three rounds running, the same plan and
            # the same crossing each, and the loop stopped NOT CONVERGING with the lane open)
            (firm_broken if str(k_).startswith('chan keepout') or cut_ in CHAN_FIRM else soft_broken)[
                bkey_] = br_     # (k_ a front's end, or an island's name)
            if check and str(k_).startswith('chan keepout'):
                # (A CHECK asks whether these ends have a plan the router can lay, with no objective: a keep-out's
                # cut, breakable at a price in the solve, was free to break there, and ends whose lane has no way
                # off the area's layer before it -- a surface tooth, another part's pads between it and the area, no
                # place for a via among them -- read "a plan". The bus's own solve then broke that cut in its first
                # plan and the lane was never laid. Held here, by the lane's own rule: ends with no plan clear of
                # the area are refused, and the core names the end whose layer cannot hold)
                m.Add(br_ == 0).OnlyEnforceIf(kept(n_, fam='keepout'))
            continue
        par = m.NewBoolVar('')
        # (each change BEFORE the span that is LAID: an unused one stands one step past the lane's last change place,
        # so a span past that place -- in the lane's end room -- has every unused change before it, and counted, its
        # KMAX of them flipped the layer the span is read on: a lane on its cut's layer all the way to its end read as
        # off it, the cut broken whatever the plan, and the hard solve with no plan. A crossing's bits are a laid
        # change's only (before[key]); so are these)
        laid_ = []
        for b_, a_ in zip(bef, act_l):
            o_ = m.NewBoolVar('')
            m.AddBoolAnd([b_, a_]).OnlyEnforceIf(o_); m.AddBoolOr([b_.Not(), a_.Not()]).OnlyEnforceIf(o_.Not())
            laid_.append(o_)
        m.AddBoolXOr(laid_ + [par.Not()])                      # par: an odd number of laid changes before the span
        m.Add(par == (tl[n_] ^ L_)).OnlyEnforceIf(br_.Not())
        # (a cut held FIRM priced so on two layers too: soft here whatever its file said)
        (firm_broken if cut_ in CHAN_FIRM else soft_broken)[bkey_] = br_
    # (a cut's layer as the model holds it: on two layers the one the lane is held ON; on more, the one it is held OFF)
    held = lambda c_: (f'on {"FB"[c_[2]]}' if NL == 2 else
                       'off ' + ','.join(LAYN[b_] for b_ in ([tli[c_[0]] if c_[1] == 0 else dli[c_[0]]] if c_[1] in (0, 1)
                                                            else CHAN_BLK.get(tuple(c_), [1 - c_[2]]))))
    if LAYER_CUTS:
        print(f'   layer cuts (blocked fronts): {len(LAYER_CUTS)} -- ' + ', '.join(
            f'{c_[0]} {"tooth" if c_[1] == 0 else "berth"} {held(c_)} over {c_[3]:.2f}..{c_[4]:.2f}'
            for c_ in LAYER_CUTS))
    if CHAN_CUTS:
        print(f'   layer cuts (islands in the way): {len(CHAN_CUTS)} -- ' + ', '.join(
            f'{c_[0]} {held(c_)} under {c_[1][5:]} over {c_[3]:.2f}..{c_[4]:.2f}' for c_ in CHAN_CUTS))
    # ---- PART GATES (more routing layers than two): a part whose pads stand on some routing
    # layers only is no wall the frame goes round (whole_frame._rings_round) -- the lanes pass it on the others -- so
    # across it the lanes ON its layers must fit in what those layers have free. Each such ISLAND (whole_ctx.part_islands:
    # pads no lane passes between, one box, as the geometry holds it), in each frame it stands in: the frame's columns at
    # its two edges and its middle, board edge to board edge (a ring's on its own side of the destination), less every
    # island and the arrays' boxes on the layer, each grown by a lane's bar, read as lane pitches; every lane of that
    # frame there, on that layer there, counts its pitch (a pair's, its legs' too). A lane over it is priced W_FIRM: the
    # geometry has nowhere to lay it. The frame lays its rings over such a part and the solve, blind to it, put every lane
    # on its layer there -- synth wwP's twelve lanes all on B under two walls of 0402s on B, a plan no geometry lays,
    # left to the loop to undo a cut at a time
    GATE_OVER = []
    if NL > 2:
        g2_ = ctx.cfg.grid_step / 2
        BAR_ = TRK / 2 + CLR + g2_                     # a lane's centreline off copper (whole_geo's LANE_ST)
        PMIN_ = max(PITCH, TRK + CLR + 2 * g2_)        # two lanes' centrelines apart (whole_geo's P_MIN)
        wid_ = {n: PMIN_ + (_pairs.pitch(TRK) if n in prs else 0.0) for n in M}
        # (THE BOARD'S RULES THAT SPACE TWO KINDS OF NETS APART, pair_rules.pair_view -- the conservative room: where lanes
        # of two kinds pass a gap together, the gap's room less the rule's extra once for each change of kind in the
        # bus's order, the lanes' order across it -- None: every gap's room as it was)
        import pair_rules as _pr_pv
        PV_ = _pr_pv.pair_view()
        if PV_ is not None:
            def legs_(n):
                return tuple(prs.get(n) or (n,))
            KIND_ = {n: frozenset(PV_.kind.get(x) for x in legs_(n)) for n in M}
            CHANGES_ = sum(1 for a_, b_ in zip(M, M[1:]) if KIND_[a_] != KIND_[b_])

            TT_ = PV_.values.get('track/track')

            def kinds_less(pres_):
                ks_ = {KIND_[n] for n, _u in pres_}
                if len(ks_) < 2 or TT_ is None:
                    return 0.0
                return CHANGES_ * max([max(0.0, TT_[x][y] - PV_.base) for a_ in ks_ for b_ in ks_ for x in a_
                                       for y in b_ if x is not None and y is not None] or [0.0])
        LIDX_ = {L_: i_ for i_, L_ in enumerate(LAYN)}
        ALL_ = frozenset(range(NL))
        ISLB = {}                                      # (island, its layers) -> its box
        for (ref_, i_), lab_ in whole_ctx.part_islands(ctx, skip=(Fr.src, *Fr.dests)).items():
            p_ = ctx.pcb.footprints[ref_].pads[i_]
            if p_.pad_type == 'np_thru_hole':
                hx_ = hy_ = (p_.drill or 0) / 2
                ls_ = ALL_
            else:
                # (a tilted pad by the box round its copper turned, as the geometry boxes it: pairs.pad_extent)
                hx_, hy_ = _pairs.pad_extent(p_.size_x / 2, p_.size_y / 2, _pairs.pad_tilt(p_),
                                             _pairs.pad_corner_radius(p_))
                ls_ = ALL_ if ((p_.drill or 0) > 0 or '*.Cu' in p_.layers) else \
                    frozenset(LIDX_[L_] for L_ in p_.layers if L_ in LIDX_)
            if not ls_:
                continue
            # (grown by what the router keeps a track off it past the clearance, board_rules.pad_off, as the geometry and
            # the census grow it)
            more_ = board_rules.pad_off(ctx.pcb, p_, CLR)
            hx_, hy_ = hx_ + more_, hy_ + more_
            b_ = ISLB.setdefault((lab_, ls_), [math.inf, math.inf, -math.inf, -math.inf])
            b_[0], b_[1] = min(b_[0], p_.global_x - hx_), min(b_[1], p_.global_y - hy_)
            b_[2], b_[3] = max(b_[2], p_.global_x + hx_), max(b_[3], p_.global_y + hy_)
        BX0_, BY0_, BX1_, BY1_ = ctx.pcb.board_info.board_bounds
        EDGE_ = (float(getattr(ctx.cfg, 'board_edge_clearance', 0.0) or 0.0) or ctx.cfg.clearance) + TRK / 2
        SPAN_ = max(BX1_ - BX0_, BY1_ - BY0_)
        OS_ = np.arange(-SPAN_, SPAN_, PMIN_ / 8)
        dcen_ = ((Fr.DB[0] + Fr.DB[2]) / 2, (Fr.DB[1] + Fr.DB[3]) / 2)

        def column(sp_, s_):
            k_ = sp_.seg_of(s_)
            t_ = s_ - sp_.S[k_]
            return (sp_.P[k_, 0] + t_ * sp_.d[k_, 0] + OS_ * sp_.nrm[k_, 0],
                    sp_.P[k_, 1] + t_ * sp_.d[k_, 1] + OS_ * sp_.nrm[k_, 1])

        ISLA_ = {}                  # layer -> its boxes (the arrays', then each island's on it) as an array, and their reach

        def free_room(sp_, s_, L_, ring_):
            """lane pitches layer L_ has free across frame sp_'s column at s_ (a ring's: outside the destination)"""
            X_, Y_ = column(sp_, s_)
            ok_ = (X_ >= BX0_ + EDGE_) & (X_ <= BX1_ - EDGE_) & (Y_ >= BY0_ + EDGE_) & (Y_ <= BY1_ - EDGE_)
            if L_ not in ISLA_:
                bx_ = np.array([Fr.SB] + dest_boxes(L_) + [b2_ for (_l, ls2_), b2_ in ISLB.items() if L_ in ls2_],
                               dtype=float)
                ISLA_[L_] = (bx_, (bx_[:, 0] + bx_[:, 2]) / 2, (bx_[:, 1] + bx_[:, 3]) / 2,
                             np.hypot((bx_[:, 2] - bx_[:, 0]) / 2 + BAR_, (bx_[:, 3] - bx_[:, 1]) / 2 + BAR_))
            bx_, cx_, cy_, hd_ = ISLA_[L_]
            # (only the boxes the column's LINE can meet -- the centre within the grown box's half-diagonal of it: a box
            # farther off marks no sample, and the column's ~4000 samples were compared with every box on the layer,
            # ~100 of them, 2439 columns a solve)
            k_ = sp_.seg_of(s_)
            px_, py_ = sp_.P[k_, 0] + (s_ - sp_.S[k_]) * sp_.d[k_, 0], sp_.P[k_, 1] + (s_ - sp_.S[k_]) * sp_.d[k_, 1]
            nx_, ny_ = float(sp_.nrm[k_, 0]), float(sp_.nrm[k_, 1])
            near_ = np.abs((cx_ - px_) * ny_ - (cy_ - py_) * nx_) <= hd_ * math.hypot(nx_, ny_) + 1e-6
            for b_ in bx_[near_]:
                ok_ &= ~((X_ > b_[0] - BAR_) & (X_ < b_[2] + BAR_) & (Y_ > b_[1] - BAR_) & (Y_ < b_[3] + BAR_))
            # (a ring's room is outside the destination)
            oc_ = float(sp_.project_pt(dcen_)[1]) if ring_ else None
            # (the column's free RUNS found at once -- each run's ends, then each run summed in turn as before: the same
            # floats in the same order. Walked a sample at a time, the ~4000 samples of a column were 4 of a check's
            # 5-8 s: 2439 columns a solve on the zynq LVDS bus)
            idx_ = np.flatnonzero(ok_)
            room_ = 0.0
            if idx_.size:
                cut_ = np.flatnonzero(np.diff(idx_) > 1)
                for i_, j_ in zip(np.concatenate((idx_[:1], idx_[cut_ + 1])).tolist(),
                                  np.concatenate((idx_[cut_], idx_[-1:])).tolist()):
                    a_, b_ = float(OS_[i_]), float(OS_[j_])
                    if not ring_ or ((a_ + b_) / 2 - oc_) * (0.0 - oc_) > 0:
                        room_ += b_ - a_ + PMIN_              # (centrelines a pitch apart from a_ to b_)
            return room_
        frames_ = [('T', spine, None)] + [(k_, sp_, k_) for k_, sp_ in sorted(ring_of.items())]
        # (a lane held off the layer from a VIA'S ROOM before the island to one past it: its change is a via, standing
        # on every layer -- held only across the island's own span, a lane came back to B 0.03 mm past synth wwP's
        # wall of 0402s, its via and its track inside the wall's clearance, and the audit found it under the wall)
        VROOM_ = bd.VIA_SIZE / 2 + CLR + g2_
        seen_ = set()
        for (lab_, ls_), b_ in sorted(ISLB.items(), key=lambda kv: (kv[0][0], sorted(kv[0][1]))):
            if ls_ == ALL_:
                continue                                    # (a wall on every layer: the frame goes round it)
            cnr_ = ((b_[0], b_[1]), (b_[0], b_[3]), (b_[2], b_[1]), (b_[2], b_[3]))
            for fk_, sp_, ring_ in frames_:
                ss_ = [float(sp_.project_pt(q_)[0]) for q_ in cnr_]
                s0_, s1_ = max(min(ss_), 0.0), min(max(ss_), sp_.L)
                if s1_ < s0_:
                    continue
                # the island's room on each of its layers: the least across its span
                rooms_ = {L_: min(free_room(sp_, s_, L_, ring_) for s_ in (s0_, (s0_ + s1_) / 2, s1_)) for L_ in ls_}
                for s_ in sorted({round(max(s0_ - VROOM_, 0.0), 3), round((s0_ + s1_) / 2, 3),
                                  round(min(s1_ + VROOM_, sp_.L), 3)}):
                    if ring_ is None:
                        pres_ = [(n, s_) for n in M if entry[n] < s_ < tend[n]]
                    else:
                        pres_ = [(n, u_ring(n, s_)) for n in M if bname.get(n) == ring_
                                 and Hn[n] < u_ring(n, s_) < end[n]]
                    if not pres_:
                        continue
                    need_ = sum(wid_[n] for n, _u in pres_)
                    for L_ in sorted(ls_):
                        if (fk_, lab_, L_, s_) in seen_:
                            continue
                        seen_.add((fk_, lab_, L_, s_))
                        room_ = rooms_[L_]
                        if PV_ is not None:
                            room_ = room_ - kinds_less(pres_)
                        if need_ <= room_:
                            continue                        # (it cannot bind: no row)
                        terms_ = []
                        for n, u_ in pres_:
                            bef_ = []
                            for x_, a_ in zip(*chg[n]):
                                c_ = m.NewBoolVar('')
                                m.Add(x_ <= Q(u_)).OnlyEnforceIf(c_); m.Add(x_ > Q(u_)).OnlyEnforceIf(c_.Not())
                                bef_.append(c_)
                            on_ = m.NewBoolVar('')
                            r_ = run_at(n, bef_)
                            m.Add(r_ == L_).OnlyEnforceIf(on_); m.Add(r_ != L_).OnlyEnforceIf(on_.Not())
                            terms_.append((int(round(wid_[n] * 1000)), on_))
                        ov_ = m.NewIntVar(0, 4 * len(pres_), '')
                        m.Add(sum(c_ * v_ for c_, v_ in terms_) <= int(round(room_ * 1000)) + int(round(PMIN_ * 1000)) * ov_)
                        GATE_OVER.append(((fk_, lab_, LAYN[L_], round(s_, 2), round(room_ / PMIN_, 1),
                                           [n for n, _u in pres_]), ov_))
        if GATE_OVER:
            print(f'   part gates: {len(GATE_OVER)} -- ' + ', '.join(
                f'{k_[1][:28]} {k_[2]} {k_[0]} s {k_[3]:.2f}: room {k_[4]:.1f} for {len(k_[5])}' for k_, _v in GATE_OVER[:10])
                + (' ...' if len(GATE_OVER) > 10 else ''))
    # ---- PASSAGES (more routing layers than two): the gaps the copper that stands leaves on a layer across a frame's
    # column -- between two parts' pads, a row of holes, the board's edge, an array's box, each by its own shape
    # (whole_frame.lane_room: one reading with the frame's own count of its rings) -- hold the lanes on that layer there at
    # the lane pitch (whole_passages.passage_rows: near one of its ends a lane in the gap its end stands in, elsewhere in
    # any). A lane over is priced W_FIRM, as a part gate's.
    # A part gate sums a column's every gap on the layer: three lanes on F.Cu and a pair between an array's face and a
    # WSON 1.35 mm off it, its one gap holding 4.9 lane pitches, passed it on the room beyond the WSON, and the solve put
    # two via ends' teeth on that layer there too
    PASS_OVER = []
    if NL > 2 and MONO:
        import whole_passages as _wp
        CEN = whole_frame.lane_room(ctx, Fr)
        REFP = _wp.references(ctx, Fr, G, rs, end, PITCH, TRK, CLR)
        QW_ = lambda v_: int(round(v_ * 1000))       # (widths and rooms in microns, as the part gates')
        widp_ = {n: QW_(CEN.PMIN + (_pairs.pitch(TRK) if n in prs else 0.0)) for n in M}
        PB_ = {}

        def on_p(n, u_, L_):
            """a literal set wherever lane n's run at route u_ is on layer L_ (one way: it only raises a row's demand)"""
            q_ = Q(u_)
            if (n, q_) not in PB_:
                bef_ = []
                for x_, _a in zip(*chg[n]):
                    c_ = m.NewBoolVar('')
                    m.Add(x_ <= q_).OnlyEnforceIf(c_)
                    m.Add(x_ > q_).OnlyEnforceIf(c_.Not())
                    bef_.append(c_)
                for j_ in range(1, len(bef_)):
                    m.AddImplication(bef_[j_], bef_[j_ - 1])
                PB_[(n, q_)] = (bef_, {})
            bef_, lits_ = PB_[(n, q_)]
            if L_ not in lits_:
                on_ = m.NewBoolVar('')
                for j_ in range(len(bef_) + 1):
                    m.AddBoolOr([e_.Not() for e_ in run_enf(bef_, j_)] + [run_lits(n, j_)[L_].Not(), on_])
                lits_[L_] = on_
            return lits_[L_]
        seen_p = set()
        for fk_, sp_, ring_ in _wp.frames(Fr):
            s_ = 0.0
            while s_ <= sp_.L:
                pres_ = _wp.present(Fr, fk_, s_, entry, tend, end, Hn, u_ring)
                if len(pres_) > 1:
                    col_ = CEN.column(fk_, sp_, s_, ring_)
                    lanes_ = []
                    for n, u_ in pres_.items():
                        if not len(REFP[n]):
                            continue
                        q_ = _wp.ref_at(REFP[n], u_)
                        # (a lane whose reference stands, at this column, in its OWN array's box -- the bar round its
                        # destination's pads a step before its berth, its source's a step past its tooth -- is arriving
                        # or leaving there, not passing: read into the nearest gap beside the array, every lane ending
                        # on a row part overfilled the gaps at its two ends, 24 lanes over on one layer a column before
                        # a connector, each priced as a part gate's; the plan paid a dive to take a lane off that layer
                        # for its last 0.9 mm and back up at its own pad)
                        if any(b_[0] - CEN.beside.bar < q_[0] < b_[2] + CEN.beside.bar and
                               b_[1] - CEN.beside.bar < q_[1] < b_[3] + CEN.beside.bar for b_ in (Fr.SB, Fr.DBs[Fr.dest_of[n]])):
                            continue
                        lanes_.append((n, float(sp_.project_pt(q_)[1]), widp_[n] / 1000,
                                       u_ - entry[n] < FACE_ZONE or end[n] - u_ < FACE_ZONE))
                    for L_ in range(NL):
                        runs_ = col_[L_]
                        for ls_, (a_, b_), rm_ in _wp.passage_rows(runs_, lanes_, CEN.PMIN):
                            room_ = QW_(rm_)
                            # (the end runs a lane's tooth or berth stands on: fixed or the solve's, each counted)
                            key_ = (fk_, L_, runs_[a_][2], runs_[b_][3], tuple(sorted(ls_)), int(s_ / 0.5))
                            if key_ in seen_p:
                                continue
                            seen_p.add(key_)
                            ov_ = m.NewIntVar(0, len(ls_), '')
                            m.Add(sum(widp_[n] * on_p(n, pres_[n], L_) for n in ls_)
                                  <= room_ + QW_(CEN.PMIN) * ov_)
                            PASS_OVER.append(((fk_, LAYN[L_], round(s_, 2), runs_[a_][2], runs_[b_][3],
                                               round(rm_ / CEN.PMIN, 1), sorted(ls_)), ov_))
                s_ += 0.25
        if PASS_OVER:
            print(f'   passages: {len(PASS_OVER)} row(s) that can overfill -- ' + ', '.join(sorted(
                {f'{k_[3][:14]}/{k_[4][:14]} {k_[1]} {k_[0]}' for k_, _v in PASS_OVER}))[:400])
    # ---- PASSIVE REGIONS (more routing layers than two): parts whose pads stand on some routing layers
    # only -- decoupling caps, an RF network's 0402s -- leave a lane passing them on THEIR layers a channel a pad's
    # clearance wide, and the plan threads it with hundredths to spare (the zynq LVDS bus: lanes on F.Cu in the 1.2 mm
    # between U5's south face and its row of passives, a dive 0.33 mm off C151, a pair through C150/C152's gap). The
    # human runs the bus on the inner layers under them. A REGION is such parts within a lane pitch's reach of each
    # other; a lane whose reference route (the frame's, as the geometry draws it) passes within REG_REACH (REGION_REACH
    # lane pitches) of one is priced W_REGION (REGION_W vias) on the region's layers there, and the lanes it holds on one
    # of them take at most half the room that layer has open across the region (W_FIRM past it)
    REGION, REG_OVER, REG_ON = [], [], []
    RBITS, REG_SAMP = {}, {}                           # (MONO) a lane's bits at a sample point; a priced lane's points
    if NL > 2:
        W_REGION = REGION_W * W_V                      # (whole vias: the proof reads them so)
        g2r_ = ctx.cfg.grid_step / 2
        BARr_ = TRK / 2 + CLR + g2r_
        PMINr_ = max(PITCH, TRK + CLR + 2 * g2r_)
        widr_ = {n: PMINr_ + (_pairs.pitch(TRK) if n in prs else 0.0) for n in M}
        REG_REACH = REGION_REACH * PITCH
        _dc = Fr.dpads
        DCEN_ = (sum(x_ for x_, _y in _dc) / len(_dc), sum(y_ for _x, y_ in _dc) / len(_dc))
        _deps = [abs(ring_of[bname[n]].project_pt(Fr.land[n])[1]
                     - ring_of[bname[n]].project_pt(_pairs.mid(*ctx.pair_ends[n][1]))[1])
                 for n in M if n in bname and n in prs]
        STAND_ = max(_deps) if _deps else _pairs.turn_straight_steps(ctx.cfg) * ctx.cfg.grid_step + TRK + CLR

        def ref_route(n):
            """[(u, x, y)]: lane n's reference route on the board in its route coordinate -- the frame's mid path on
            the trunk; a ring lane's ramped at 45 degrees onto its handoff offset, then out to its ring's standoff
            (a pair: its landing's offset), held there and in to its landing (whole_geo's references)"""
            ms_ = np.array([p_[0] for p_ in Fr.mid[n]])
            mo_ = np.array([p_[1] for p_ in Fr.mid[n]])
            r_ = lambda s_: float(np.interp(s_, ms_, mo_))
            s0_ = Fr.st[n][0]
            pts_ = []
            if n not in bname:
                return [(float(s_),) + spine.xy(float(s_), r_(s_)) for s_ in np.arange(s0_, end[n] + 1e-9, G)]
            k_ = bname[n]
            hk_, oh_ = Hk[k_], Fr.o_h[n]
            a_ = max(hk_ - abs(oh_ - r_(hk_)), s0_)
            for s_ in np.arange(s0_, hk_ + 1e-9, G):
                o_ = r_(s_) if s_ <= a_ else r_(a_) + (oh_ - r_(a_)) * (s_ - a_) / max(hk_ - a_, 1e-9)
                pts_.append((float(s_),) + spine.xy(float(s_), o_))
            sp_ = ring_of[k_]
            sb0_, ob0_ = (float(v_) for v_ in sp_.project_pt(spine.xy(hk_, oh_)))
            sb1_, ob1_ = (float(v_) for v_ in sp_.project_pt(Fr.land[n]))
            out_ = 1.0 if ob1_ >= sp_.project_pt(DCEN_)[1] else -1.0
            orun_ = ob1_ if n in prs else ob1_ + out_ * STAND_
            srun_ = sb1_ - (STAND_ + TRK + CLR)
            sout_ = sb0_ + abs(orun_ - ob0_)
            rp_ = ([(sb0_, ob0_), (sout_, orun_), (srun_, orun_), (sb1_, ob1_)] if sout_ < srun_ else
                   [(sb0_, ob0_), (srun_, orun_), (sb1_, ob1_)] if srun_ > sb0_ + 1e-9 else [(sb0_, ob0_), (sb1_, ob1_)])
            for sb_ in np.arange(sb0_, sb1_ + 1e-9, G):
                o_ = float(np.interp(sb_, [q_[0] for q_ in rp_], [q_[1] for q_ in rp_]))
                pts_.append((u_ring(n, float(sb_)),) + sp_.xy(float(sb_), o_))
            return pts_
        REF = {n: np.array(ref_route(n)) for n in M}
        # the islands on some layers only, outside the arrays' boxes, joined into regions where they stand within a
        # lane pitch of each other on a layer they share (whole_ctx.passive_regions: the ends hold to the same ones)
        regions_, isl_ = whole_ctx.passive_regions(ctx, (Fr.src, *Fr.dests), [Fr.SB, *Fr.DBs.values()], PITCH)
        for lab_, bx_, lays_ in regions_:
            # the lanes passing within reach: the stretch of each one's reference route that does, in route u
            near_ = {}
            for n in M:
                P_ = REF[n]
                if not len(P_):
                    continue
                dx_ = np.maximum(0.0, np.maximum(bx_[0] - P_[:, 1], P_[:, 1] - bx_[2]))
                dy_ = np.maximum(0.0, np.maximum(bx_[1] - P_[:, 2], P_[:, 2] - bx_[3]))
                hit_ = np.hypot(dx_, dy_) < REG_REACH + widr_[n] / 2
                if hit_.any():
                    us_ = P_[hit_, 0]
                    near_[n] = (float(us_.min()), float(us_.max()), P_[hit_])
            if not near_:
                continue
            # the room each layer of the region has open across the lanes' way through it: a line through its middle,
            # square to their mean heading there, over the region grown by the reach, less every island on the layer
            # and the arrays' boxes (grown by a lane's bar)
            hd_ = np.zeros(2)
            for n, (_a, _b, Q_) in near_.items():
                if len(Q_) > 1:
                    d_ = Q_[-1, 1:] - Q_[0, 1:]
                    if np.hypot(*d_) > 1e-9:
                        d_ = d_ / np.hypot(*d_)
                        hd_ += d_ if np.dot(d_, hd_) >= 0 else -d_
            if np.hypot(*hd_) < 1e-9:
                continue
            hd_ /= np.hypot(*hd_)
            nr_ = np.array([-hd_[1], hd_[0]])
            cx_, cy_ = (bx_[0] + bx_[2]) / 2, (bx_[1] + bx_[3]) / 2
            half_ = (abs(nr_[0]) * (bx_[2] - bx_[0]) + abs(nr_[1]) * (bx_[3] - bx_[1])) / 2 + REG_REACH
            ts_ = np.arange(-half_, half_, PMINr_ / 8)
            X_, Y_ = cx_ + ts_ * nr_[0], cy_ + ts_ * nr_[1]
            for L_ in sorted(lays_):
                ok_ = np.ones(len(ts_), bool)
                for b_ in [Fr.SB] + dest_boxes(L_) + [b2_ for (_l, ls2_), b2_ in isl_.items() if L_ in ls2_]:
                    ok_ &= ~((X_ > b_[0] - BARr_) & (X_ < b_[2] + BARr_) & (Y_ > b_[1] - BARr_) & (Y_ < b_[3] + BARr_))
                room_, i_ = 0.0, 0
                while i_ < len(ts_):
                    if not ok_[i_]:
                        i_ += 1
                        continue
                    j_ = i_
                    while j_ + 1 < len(ts_) and ok_[j_ + 1]:
                        j_ += 1
                    room_ += float(ts_[j_] - ts_[i_]) + PMINr_
                    i_ = j_ + 1
                terms_ = []
                for n, (ua_, ub_, _q) in sorted(near_.items()):
                    if ub_ < entry[n] or ua_ > end[n]:
                        continue
                    if MONO:
                        # (one way: the bit only prices and caps, so it is set wherever a sample point's run is on the
                        # layer and nothing more is needed -- its points' bits shared by the region's layers, the
                        # plan's own lanes there what the plan reports)
                        on_ = m.NewBoolVar('')
                        qs_ = sorted({round(ua_, 3), round((ua_ + ub_) / 2, 3), round(ub_, 3)})
                        for u_ in qs_:
                            if (n, u_) not in RBITS:
                                bef_ = []
                                for x_, _a in zip(*chg[n]):
                                    c_ = m.NewBoolVar('')
                                    m.Add(x_ <= Q(u_)).OnlyEnforceIf(c_)
                                    m.Add(x_ > Q(u_)).OnlyEnforceIf(c_.Not())
                                    bef_.append(c_)
                                for j_ in range(1, len(bef_)):
                                    m.AddImplication(bef_[j_], bef_[j_ - 1])
                                RBITS[(n, u_)] = bef_
                            bef_ = RBITS[(n, u_)]
                            for j_ in range(len(bef_) + 1):
                                m.AddBoolOr([e_.Not() for e_ in run_enf(bef_, j_)] + [run_lits(n, j_)[L_].Not(), on_])
                        terms_.append((n, on_))
                        REG_ON.append(((lab_, LAYN[L_], n), on_))
                        REG_SAMP[(lab_, LAYN[L_], n)] = (n, [Q(u_) for u_ in qs_], L_)
                        continue
                    ons_ = []
                    for u_ in sorted({round(ua_, 3), round((ua_ + ub_) / 2, 3), round(ub_, 3)}):
                        bef_ = []
                        for x_, _a in zip(*chg[n]):
                            c_ = m.NewBoolVar('')
                            m.Add(x_ <= Q(u_)).OnlyEnforceIf(c_)
                            m.Add(x_ > Q(u_)).OnlyEnforceIf(c_.Not())
                            bef_.append(c_)
                        e_ = m.NewBoolVar('')
                        r_ = run_at(n, bef_)
                        m.Add(r_ == L_).OnlyEnforceIf(e_)
                        m.Add(r_ != L_).OnlyEnforceIf(e_.Not())
                        ons_.append(e_)
                    on_ = m.NewBoolVar('')
                    m.AddMaxEquality(on_, ons_)
                    terms_.append((n, on_))
                    REG_ON.append(((lab_, LAYN[L_], n), on_))
                if not terms_:
                    continue
                ov_ = m.NewIntVar(0, 4 * len(terms_), '')
                m.Add(sum(int(round(widr_[n] * 1000)) * v_ for n, v_ in terms_)
                      <= int(round(room_ / 2 * 1000)) + int(round(PMINr_ * 1000)) * ov_)
                REG_OVER.append(((lab_, LAYN[L_], round(room_, 2)), ov_))
                REGION.append((lab_, LAYN[L_], round(room_, 2), [n for n, _v in terms_]))
        if REGION:
            print(f'   passive regions: {len(REGION)} region-layers, {len(REG_ON)} lanes priced -- ' + '; '.join(
                f'{r_[0]} {r_[1]} room {r_[2]:.2f}: {len(r_[3])}' for r_ in REGION[:12]) + (' ...' if len(REGION) > 12 else ''))
    # ---- THE FRONTS OF OTHER PARTS' PINS (more routing layers than two): a pin on an outer layer -- a QFN's, a
    # connector's: a part of PIN_PARTS pads or more, the pin PIN_ASPECT times as long as it is wide -- of a net none of
    # the bus's, with another pad and no copper of its net on it yet, leaves its part by a run straight out of its row
    # on its own layer to a via a site or two beyond (its FRONT: PIN_ROWS via sites deep). A lane run along the row on
    # that layer takes every front it passes, and the pin has no way out left; the human runs the bus on the inner
    # layers there. A lane whose reference route (the passive regions' reading) passes within a lane pitch of a pin's
    # front, at a part none of its own net's pads stand on, is priced PIN_W vias for each such pin, on the pin's layer
    # there: a FIRM price, as a passage overfilled -- the pin left no way out on its layer is a net left open, and the
    # solve pays it only where it has no plan without it. Unpriced, a connector's lane ran round three sides of a QFN
    # on the top layer, the outer layer costing it nothing the inner ones did not, and three of the QFN's pins' nets
    # shipped open; at a via a pin it stayed there, its dive costing the plan nine vias' worth elsewhere
    PIN_ON = []                                        # ((part, layer, lane, pins), its bit, pins)
    PIN_SAMP = {}                                      # (MONO) a priced stretch's points
    if NL > 2 and PIN_W > 0:
        fronts_ = whole_ctx.pin_fronts(ctx.pcb, set(getattr(ctx, 'kids', ()) or ()), {Fr.src}, (LAYN[0], LAYN[-1]),
                                       PIN_ROWS * (VIA + CLR), PIN_PARTS, PIN_ASPECT)
        if fronts_:
            hits_ = {}                                 # (lane, part, layer) -> [(u at, u to, front)]
            for n in M:
                own_ = {q_.component_ref for l_ in (prs.get(n) or (n,)) if l_ in ctx.byname
                        for q_ in ctx.byname[l_][1].pads}
                for (ref_, Lnm_), hs_ in whole_ctx.front_hits(REF[n], fronts_, own_, widr_[n] / 2 + CLR + PITCH).items():
                    hits_[(n, ref_, LAYN.index(Lnm_))] = hs_
            for (n, ref_, L_), hs_ in sorted(hits_.items()):
                ua_, ub_ = max(min(h_[0] for h_ in hs_), entry[n]), min(max(h_[1] for h_ in hs_), end[n])
                if ub_ < ua_:
                    continue
                k_pins = len({h_[2] for h_ in hs_})
                qs_ = sorted({round(ua_, 3), round((ua_ + ub_) / 2, 3), round(ub_, 3)})
                on_ = m.NewBoolVar('')
                if MONO:
                    # (one way, as a passive region's bit: set wherever a sample point's run is on the layer)
                    for u_ in qs_:
                        if (n, u_) not in RBITS:
                            bef_ = []
                            for x_, _a in zip(*chg[n]):
                                c_ = m.NewBoolVar('')
                                m.Add(x_ <= Q(u_)).OnlyEnforceIf(c_)
                                m.Add(x_ > Q(u_)).OnlyEnforceIf(c_.Not())
                                bef_.append(c_)
                            for j_ in range(1, len(bef_)):
                                m.AddImplication(bef_[j_], bef_[j_ - 1])
                            RBITS[(n, u_)] = bef_
                        bef_ = RBITS[(n, u_)]
                        for j_ in range(len(bef_) + 1):
                            m.AddBoolOr([e_.Not() for e_ in run_enf(bef_, j_)] + [run_lits(n, j_)[L_].Not(), on_])
                    PIN_SAMP[(ref_, LAYN[L_], n, k_pins)] = (n, [Q(u_) for u_ in qs_], L_)
                else:
                    ons_ = []
                    for u_ in qs_:
                        bef_ = []
                        for x_, _a in zip(*chg[n]):
                            c_ = m.NewBoolVar('')
                            m.Add(x_ <= Q(u_)).OnlyEnforceIf(c_)
                            m.Add(x_ > Q(u_)).OnlyEnforceIf(c_.Not())
                            bef_.append(c_)
                        e_ = m.NewBoolVar('')
                        r_ = run_at(n, bef_)
                        m.Add(r_ == L_).OnlyEnforceIf(e_)
                        m.Add(r_ != L_).OnlyEnforceIf(e_.Not())
                        ons_.append(e_)
                    m.AddMaxEquality(on_, ons_)
                PIN_ON.append(((ref_, LAYN[L_], n, k_pins), on_, k_pins))
        if PIN_ON:
            print(f'   pin fronts: {len(fronts_)} pin(s) of other parts on the outer layers, {len(PIN_ON)} lane '
                  f'stretch(es) priced {PIN_W:g} via(s) a pin -- ' + '; '.join(
                      f'{k_[2][:16]} {k_[1]} at {k_[0]}: {k_[3]}' for k_, _v, _p in PIN_ON[:10])
                  + (' ...' if len(PIN_ON) > 10 else ''))
    # ---- HISTORY congestion (negotiated, as PathFinder prices a resource that was overused before): HIST=HOT.json,.. are
    # the audits' findings of earlier rounds (whole_gate --hot: where a plan was short -- a dive, a pitch, a static, a
    # shape), one file per audit. A finding marks the bins of route within a via's room of it, on the frame whose spine is
    # nearest; a bin's price is the number of audits it was hot in. Only those bins carry terms: a crossing in one pays a
    # crossing's copper area (a pitch across, a pitch along), a change a via's patch (a pair's two) -- after the vias and
    # the nets over two, so it moves crossings and changes out of the places the plan could not fit, never adds a via
    LB = 2 * PITCH                         # a history bin: two lane pitches of route
    R_HOT = 2 * VNEED                      # a finding marks the bins within a via's room of it
    SC = 1000.0                            # objective units per mm^2 of copper area
    A_V, A_X = 2 * (2 * VNEED) * (2 * VNEED), PITCH * PITCH
    # a frame's bins from its own origin: the trunk's from H0, a ring's from where it leaves the trunk (Hk)
    origin = lambda fr: H0 if fr == 'T' else Hk[fr]
    kof = lambda fr, u: int(math.floor((u - origin(fr)) / LB + 1e-9))
    HOT = collections.Counter()
    # (more layers than two: the lanes each bin's findings named -- every finding's, and a DIVE's, whose vias stand on
    # every layer -- for the terms below: two lanes stacked on other layers are not the ones a finding was about)
    HLANE, HDIVE = collections.defaultdict(set), collections.defaultdict(set)
    HFILES = list(hist)
    for fn_ in HFILES:
        marked = set()
        for x_, y_, *_k in json.load(open(fn_)).get('hot', []):
            kind_ = _k[0] if _k else ''
            lanes_ = set(_k[1]) if len(_k) > 1 and isinstance(_k[1], list) else set()
            # the frame whose spine the finding stands nearest -- a ring's only past where its lanes leave the trunk (a
            # ring's spine runs back along the trunk before that, and a finding at the source's face, nearer it than the
            # trunk's, was priced on the ring before any of its lanes is on it: nothing, K41's SDQS0 dive)
            fr_u = [('T',) + tuple(spine.project_pt((x_, y_)))]
            fr_u += [e_ for k_ in ring_of for e_ in [(lambda so: (k_, Hk[k_] + so[0] - rs[k_], so[1]))(
                ring_of[k_].project_pt((x_, y_)))] if e_[1] >= Hk[k_]]
            fr, u, _o = min(fr_u, key=lambda e_: abs(e_[2]))
            bins_ = {(fr, k) for k in range(kof(fr, u - R_HOT), kof(fr, u + R_HOT) + 1)}
            marked |= bins_
            for b_ in bins_:
                HLANE[b_] |= lanes_
                if kind_ == 'DIVE':
                    HDIVE[b_] |= lanes_
        HOT.update(marked)


    def in_bin(v_, u0, u1, lit=None):
        """a bool that is 1 whenever v_ lies in [u0, u1) (and lit holds): it carries a positive price, so it is 1 only then"""
        x_, lo_b, hi_b = m.NewBoolVar(''), m.NewBoolVar(''), m.NewBoolVar('')
        m.Add(v_ >= Q(u0)).OnlyEnforceIf(lo_b); m.Add(v_ < Q(u0)).OnlyEnforceIf(lo_b.Not())
        m.Add(v_ < Q(u1)).OnlyEnforceIf(hi_b); m.Add(v_ >= Q(u1)).OnlyEnforceIf(hi_b.Not())
        m.AddBoolOr([lo_b.Not(), hi_b.Not(), x_] + ([lit.Not()] if lit is not None else []))
        return x_


    def in_frame(fr, n, u0, u1):
        """the part of frame fr's bin [u0, u1) where lane n's route is in that frame -- a ring lane's is its ring's past
        where it leaves the trunk (Hn), the trunk's before it -- or None"""
        if fr == 'T':
            lo_, hi_ = u0, (min(u1, Hn[n]) if n in bname else u1)
        elif bname.get(n) == fr:
            lo_, hi_ = max(u0, Hn[n]), u1
        else:
            return None
        return (lo_, hi_) if lo_ < hi_ else None

    nh_x = nh_v = 0
    # (more routing layers than two) a RUN of neighbouring bins of one price priced ONCE: a crossing or a change lies in
    # one bin at most, so the run's one term is the same price wherever in it it lies -- the same objective. Bin by bin,
    # a finding marking every bin within a via's room of it, zynq's LVDS bus on four layers had 5053 terms, the model
    # 28986 variables against 12588 without them, and its plan-finding workers past 1.5 GB; on two the bins are priced
    # one by one, as every ladder was measured
    runs = [((fr, k), h_, 1) for (fr, k), h_ in sorted(HOT.items(), key=lambda e_: (str(e_[0][0]), e_[0][1]))]
    if NL > 2:
        # (one price AND the same lanes named: the run's one term the bins' own)
        merged = []
        for (fr, k), h_, w_ in runs:
            p_ = merged[-1] if merged else None
            if p_ and p_[0][0] == fr and p_[1] == h_ and p_[0][1] + p_[2] == k \
                    and HLANE[(fr, k)] == HLANE[p_[0]] and HDIVE[(fr, k)] == HDIVE[p_[0]]:
                merged[-1] = (p_[0], h_, p_[2] + 1)
            else:
                merged.append(((fr, k), h_, w_))
        runs = merged
    for (fr, k), h_, w_ in runs:
        u0, u1 = origin(fr) + k * LB, origin(fr) + (k + w_) * LB
        named, dived = (HLANE[(fr, k)], HDIVE[(fr, k)]) if NL > 2 else (set(), set())
        for key, (lo, hi) in win.items():
            a, b = key
            # (a crossing is on a ring only between two lanes of that ring)
            sp_ = in_frame(fr, a, u0, u1) if same(a, b) else ((u0, u1) if fr == 'T' else None)
            if sp_ is None or hi < sp_[0] or lo >= sp_[1] or (named and not ({a, b} & named)):
                continue
            cost.append(int(round(SC * A_X * h_)) * in_bin(t[key], *sp_)); nh_x += 1
        for n in M:
            sp_ = in_frame(fr, n, u0, u1)
            if sp_ is None or end[n] < sp_[0] or entry[n] >= sp_[1] or (named and n not in (dived or named)):
                continue
            cs_, act = chg[n]
            for cv_, a_ in zip(cs_, act):
                cost.append(int(round(SC * A_V * (2 if n in prs else 1) * h_)) * in_bin(cv_, *sp_, a_)); nh_v += 1
    if HFILES:
        print(f'   history: {len(HFILES)} audit(s), {len(HOT)} hot bin(s) (hottest {max(HOT.values(), default=0)})'
              + (f' in {len(runs)} run(s)' if len(runs) != len(HOT) else '') + f', {nh_x} crossing and {nh_v} change terms')
    # ---- A CROSSING CLOSE TO THE SOURCE, priced by how close (NEAR_X_MM): on more layers than two a
    # crossing may fall a clearance past its lanes' teeth (BAND_X 0), and nothing says where along its window it
    # falls -- a lane last in the berths' order crossed twelve of its bus's lanes at its tooth, and was laid along the
    # source's face past another bus's teeth on its own layer, which no change of layer could settle. Each crossing
    # pays a unit a grid step it falls short of the near face's line and this reach: below a via and a net over two,
    # with the history's terms -- it moves a crossing out along the trunk where its window lets it, never adds a via
    if not check:
        top_, n_nx = Q(S_FACE + NEAR_X_MM), 0
        for key, (lo, hi) in sorted(win.items()):
            if Q(lo) >= top_ or hi <= lo + G:
                continue
            c_ = m.NewIntVar(0, top_ - Q(lo), '')
            m.Add(c_ >= top_ - t[key])
            cost.append(c_)
            n_nx += 1
        print(f'   crossings near the source: {n_nx} of {len(win)} priced by how far short of {NEAR_X_MM:g} mm past the '
              f'near face they fall')
    if hint:
        Hj = json.load(open(hint))
        nh = 0
        for k_, v_ in Hj['cross'].items():
            a_, b_ = k_.split('|')
            key_ = (a_, b_) if (a_, b_) in t else (b_, a_)
            if key_ in t:
                m.AddHint(t[key_], int(round(v_['u'] / G))); nh += 1
        for n_, chs_ in Hj['changes'].items():
            if n_ not in chg:
                continue                # (a lane of the hint's this bench does not plan: nothing to hint)
            cs_h, act_h = chg[n_]
            for i_ in range(KMAX):
                if i_ < len(chs_):
                    m.AddHint(cs_h[i_], int(round(chs_[i_] / G))); m.AddHint(act_h[i_], 1)
                else:
                    m.AddHint(act_h[i_], 0)
        for n_, ls_ in (Hj.get('layers') or {}).items():
            if n_ in YL and all(L_ in LAYN for L_ in ls_):
                for i_ in range(KMAX + 1):
                    m.AddHint(YL[n_][i_], LAYN.index(ls_[min(i_, len(ls_) - 1)]))
        print(f'   warm start from {os.path.basename(hint)}: {nh} crossing hints')

    def hold_lanes(held_from):
        """(SOLVE_HOLD, the loop's re-solve: every lane but the FREE ones -- those the round's cuts and audit name -- held
        as the plan `held_from` laid it: its changes, its layers, and its crossings with another held lane where they
        were. A repair of what the round found, not a new plan: the re-solve given the whole model again wandered to
        plans of their own, each with findings of its own, and the loop stopped not converging on the first round's)"""
        Hj = json.load(open(held_from))
        free_ = set(json.load(open(awx_settings.req('SOLVE_HOLD'))).get('free') or ())
        held_ = [n_ for n_ in M if n_ not in free_]
        for n_ in held_:
            chs_ = Hj['changes'].get(n_) or []
            cs_h, act_h = chg[n_]
            for i_ in range(KMAX):
                if i_ < len(chs_):
                    m.Add(cs_h[i_] == int(round(chs_[i_] / G)))
                    m.Add(act_h[i_] == 1)
                else:
                    m.Add(act_h[i_] == 0)
            ls_ = (Hj.get('layers') or {}).get(n_)
            if n_ in YL and ls_ and all(L_ in LAYN for L_ in ls_):
                for i_ in range(KMAX + 1):
                    m.Add(YL[n_][i_] == LAYN.index(ls_[min(i_, len(ls_) - 1)]))
        hs_ = set(held_)
        nhx_ = 0
        for k_, v_ in Hj['cross'].items():
            a_, b_ = k_.split('|')
            key_ = (a_, b_) if (a_, b_) in t else (b_, a_)
            if key_ in t and a_ in hs_ and b_ in hs_:
                m.Add(t[key_] == int(round(v_['u'] / G)))
                nhx_ += 1
        print(f'   held: {len(held_)} of {len(M)} lanes as {os.path.basename(held_from)} laid them, {nhx_} crossings '
              f'between them; free: {", ".join(sorted(free_ & set(M)))}')
    if hint and awx_settings.get('SOLVE_HOLD'):
        hold_lanes(hint)
    elif joint is not None and awx_settings.get('SOLVE_HOLD') and awx_settings.get('HINT'):
        # (...and in the COUPLED solve of that repair, the same lanes held from the same plan: its model is the repair's
        # own, built again. Built with no lane held, and with the free lanes' cuts alone, the coupled search had every
        # lane of every bus to move after a repair of five: four buses' first audits found 41 lanes short of their
        # bar from another object, their second 73, each bus's lanes moved from under the others')
        hold_lanes(awx_settings.req('HINT'))
    # ---- no more than TWO VIAS on a net where that can be had (Andy, 2026-09-25): a net's vias on the board are its stubs'
    # own (the bench's copper) and its lane's changes -- a pair's leg a barrel at each dive. Each via past two costs
    # W_OVER_X vias more, then the vias, then congestion -- a price, never a cap, so a board that cannot keep it still
    # plans. A TIE via (a ball's via to a pad of its own under it, laid by the fanout) is not counted toward the two:
    # it serves that pad, not the lane -- per leg, as the ends model counts it, and only where the board has one
    VIA_PREF = 2

    def _leg_vias(leg):
        nid = ctx.byname[leg][0]
        vs = [v for v in ctx.base_vias if v.net_id == nid]
        pads = ctx.pcb.nets[nid].pads
        dref_ = ctx.ends[leg][2] if leg in ctx.ends else Fr.dst       # (its own destination: DEST may name several)
        ties = [d_ for d_ in pads if d_.component_ref == dref_ and any(_pairs.under_pad(d_, q_, bd.VIA_SIZE) for q_ in pads)]
        tie = any(_pairs.in_pad(v.x, v.y, d_) for v in vs for d_ in ties)
        return len(vs) - int(tie), tie
    LV = {leg: _leg_vias(leg) for n in M for leg in (prs[n] if n in prs else (n,))}
    SV = {n: max(LV[leg][0] for leg in (prs[n] if n in prs else (n,))) for n in M}
    if any(t_ for _v, t_ in LV.values()):
        print(f"   tie vias, not counted toward two: {sorted(leg for leg, (_v, t_) in LV.items() if t_)}")
    # ...less the via the relayer DROPS (more layers than two): a via end planned on its NECK's own layer -- the layer of
    # the ball's pad its via joins, a dog-bone's neck or the pad a via-in-pad stands in -- has all its copper at the via
    # on one layer, and the via joins nothing (relayer.relayer). The solve chose it: a via saved, on the board and
    # toward the two
    DROP = collections.defaultdict(list)
    for (n, k_) in sorted(VEND):
        necks = set()
        for leg in (prs[n] if n in prs else (n,)):
            ref_ = ctx.src_ref.get(leg) if k_ == 0 else Fr.dest_of[n]
            cu_ = {L for p_ in ctx.pcb.nets[ctx.byname[leg][0]].pads if p_.component_ref == ref_
                   for L in p_.layers if L in LAYN}
            necks |= cu_ if len(cu_) == 1 else {None}
        if len(necks) == 1 and None not in necks:
            y_e, Ln_ = (YL[n][0] if k_ == 0 else YL[n][KMAX]), LAYN.index(next(iter(necks)))
            d_ = m.NewBoolVar('')
            m.Add(y_e == Ln_).OnlyEnforceIf(d_); m.Add(y_e != Ln_).OnlyEnforceIf(d_.Not())
            DROP[n].append(d_)
    dr = {n: sum(DROP[n]) for n in M}
    over = {n: m.NewIntVar(0, KMAX + SV[n], f'over_{n}') for n in M}
    for n in M:
        m.Add(over[n] >= SV[n] - dr[n] + tot[n] - VIA_PREF)
    VIAS = sum(tot.values()) - sum(dr.values()) if DROP else sum(tot.values())   # the route's vias, less those dropped
    W_OVER = W_V * W_OVER_X
    # ---- the ROOT's proof, a floor for every re-solve of the bench: the first solve (no geometry cuts) proved the least
    # nets over two and vias there are; a re-solve only adds cuts to it (a flip drops only an island cut a re-solve
    # added) and history below a via, so it can do no better -- and a plan it finds AT the root's is proved at once. A
    # re-solve left short of that proof ran out its budget on the proof alone (K51: best 1 over two and 42 vias, the
    # root's own, bound 36, 193 s unproved, and the loop stopped). The root is carried in each solve's JSON and read from
    # the warm start's, and taken only for the same model: its lanes, their orders, end layers, stub vias, KMAX and the
    # built-in cuts (the bench's own), by a signature
    sig = hashlib.sha1(json.dumps([sorted(M), list(Ln), list(Fn), [(n, tl[n], dl[n], SV[n]) for n in sorted(M)], KMAX,
                                   VIA_PREF, [(c_['lane'], round(c_['u'], 4), round(c_['w'], 4)) for c_ in VCUTS[NVC0:]]] + [fine] * (fine > 1)
                                  + ([list(LAYN), [(n, tli[n], dli[n]) for n in sorted(M)],
                                      # (the via ends' model: which ends, their banned layers, the runs kept apart, the
                                      # tooth vias -- a floor proved on another is none here)
                                      sorted(VEND), sorted((list(k_), sorted(v_)) for k_, v_ in VBAN.items()),
                                      sorted(list(map(list, p_)) for p_ in VSEP), sorted(TVIA), sorted(BVIA)] if NL > 2 else []),
                                  sort_keys=True).encode()).hexdigest()
    if DROP:
        cost.append(W_BETWEEN * sum(tot.values()))
    OBJ = W_OVER * sum(over.values()) + W_V * VIAS + W_SOFT * sum(soft_broken.values()) + sum(cost) \
        + W_FIRM * sum(firm_broken.values()) + W_FIRM * sum(v_ for _k, v_ in GATE_OVER) \
        + W_FIRM * sum(v_ for _k, v_ in PASS_OVER)
    if REG_ON:
        OBJ = OBJ + W_REGION * sum(v_ for _k, v_ in REG_ON) + W_FIRM * sum(v_ for _k, v_ in REG_OVER)
    if PIN_ON:
        OBJ = OBJ + int(round(PIN_W * W_V)) * sum(k_ * v_ for _k, v_, k_ in PIN_ON)
    # (the root's floor on the WHOLE objective, in whole vias: a re-solve's objective is the root's and more -- its cuts
    # narrow the plans, its history and its cuts' prices add -- so no plan of it is cheaper. On the nets over two and the
    # vias ALONE it was no floor: the root's plan had paid vias to keep the regions' and gates' prices down,
    # and a re-solve was barred from a plan of fewer vias that paid them instead)
    root = None
    if hint and not CROWD:
        r_ = json.load(open(hint)).get('root')
        if r_ and r_.get('sig') == sig and r_.get('obj') is not None:
            root = r_
            m.Add(OBJ >= W_V * r_['obj'])
            print(f"   the root's proof as a floor: {r_['obj']} vias' worth ({r_['over']} via(s) over two, "
                  f"{r_['vias']} vias)")
    if CROWD:
        # (the diagnosis asks only for the fewest crowded lanes -- a whole via each, so the search stops, proved, as
        # soon as their count is)
        OBJ = W_V * sum(CROWD.values())
    NV1 = len(m.Proto().variables)

    def _finish(sv, st, proved, solve_secs):
        """the plan of a solved model (`sv` its values, `st` its status): the JSON whole_geo reads, or None --
        this solve's own, or (`joint`) the shared model's for this bus"""
        print(f'whole_solve: {len(t)} crossings ({sum(1 for k in t if same(*k))} same-branch), {nt} triples, K<={KMAX}, '
              f'mover/stayer (stay {P_STAY}), stagger {STAGGER:.3f}, MARG {MARG}: [{sv.StatusName(st)}] {solve_secs:.0f}s', end=' ')
        # only a plan PROVED optimal in its vias -- the nets over two and the vias, whole multiples of W_V; the history
        # terms below one are congestion's tie-break -- goes on to the geometry: one the search could not prove is a plan
        # whose ends it found hard, and the geometry would be laid on a guess (K35's round 2: best and bound a thousandth
        # of a via apart, refused for the tie-break alone)
        # ...except where the caller takes an UNPROVED plan (SOLVE_UNPROVED=1: whole_route's first solve of a round, which
        # never ends with nothing -- the round lays it, and the nets it leaves over two go back to the ends, which had
        # counted on keeping them at two: K51's ends promised 0 over two, the search held 1 over and 51 vias against a
        # bound of 0 and 45, and the round stopped with nothing). It is marked so, and no later solve takes it as a floor
        STATUS['plan'], STATUS['none'] = st in (cp_model.OPTIMAL, cp_model.FEASIBLE), st == cp_model.INFEASIBLE
        keep = not proved and st == cp_model.FEASIBLE and (awx_settings.get('SOLVE_UNPROVED') == '1' or bool(CROWD))
        bus_events.emit('solve', 'end', status=sv.StatusName(st), secs=round(solve_secs), crossings=len(t),
                        proved=bool(proved), plan=bool(STATUS['plan'] and (proved or keep)),
                        **({'obj': round(sv.ObjectiveValue()), 'bound': round(sv.BestObjectiveBound())}
                           if STATUS['plan'] else {}))
        if not proved and not keep:
            print(('(not proved optimal: best ' + f'{sv.ObjectiveValue():.0f}, bound {sv.BestObjectiveBound():.0f} -- no plan)')
                  if st == cp_model.FEASIBLE else '')
            return None
        if keep:
            print(f'(not proved optimal: best {sv.ObjectiveValue():.0f}, bound {sv.BestObjectiveBound():.0f} -- kept UNPROVED) ',
                  end='')
        per = {n: int(sv.Value(tot[n])) for n in M}
        drp = {n: int(sum(sv.Value(d_) for d_ in DROP[n])) for n in M}
        ov = [n for n in M if SV[n] - drp[n] + per[n] > VIA_PREF]
        print(f'vias {sum(per.values())}' + (f' (and {sum(drp.values())} via end(s) dropped)' if any(drp.values()) else '')
              + f', nets over {VIA_PREF} vias on the board: {len(ov)} {ov}, changes per lane {dict(sorted(collections.Counter(per.values()).items()))}, obj {sv.ObjectiveValue():.0f} bound {sv.BestObjectiveBound():.0f}')
        # verify: every crossing on two layers, every lane on its berth layer
        lay = lambda n, u: tl[n] ^ (sum(1 for x, a_ in zip(*chg[n]) if sv.Value(a_) and sv.Value(x) * G < u) & 1)
        if NL > 2:
            lay = lambda n, u: sv.Value(YL[n][sum(1 for x, a_ in zip(*chg[n]) if sv.Value(a_) and sv.Value(x) * G < u)])
        bad = [(a, b) for (a, b), v in t.items() if lay(a, sv.Value(v) * G) == lay(b, sv.Value(v) * G)]
        badb = [n for n in M if lay(n, 1e9) != dli[n] and (n, 1) not in VEND]
        print(f'   check: crossings on one layer {len(bad)}, lanes off their berth layer {len(badb)}')
        J = {'H0': H0, 'Hk': Hk, 'rs': rs, 'cross': {}, 'changes': {}, 'entry': entry, 'end': end, 'tend': tend, 'branch': bname,
             'final': Fn, 'launch': Ln}
        if Fr.group is not None and Fr.dcut is not None:
            # (a GROUP's ring cut, the frame this plan is of: every bench relayed from the plan carries it --
            # whole_route.keep_frame_cut)
            J['dcut'] = float(Fr.dcut)
        for (a, b), v in t.items():
            J['cross'][f'{a}|{b}'] = {'u': sv.Value(v) * G, 'ring': same(a, b) and sv.Value(v) * G > Hn[a] + 1e-9}
        for n in M:
            cs_, act = chg[n]
            J['changes'][n] = [sv.Value(x) * G for x, a_ in zip(cs_, act) if sv.Value(a_)]
            if NL > 2:
                # (more layers than two: each run's layer, one more than its changes -- on two they alternate from its
                # tooth's)
                J.setdefault('layers', {})[n] = [LAYN[sv.Value(YL[n][k])] for k in range(len(J['changes'][n]) + 1)]
        # (the root: this solve's own proof when it has no geometry cuts, else the one it was floored by -- never an
        # unproved plan's, which proves nothing. Nor a COUPLED solve's (`joint`, whole_joint: `sv` is the solver of
        # every bus's model in one, its objective all of theirs and the couplings' prices): its proof is of the whole,
        # no floor of this bus's part. Recorded as this bus's root it floored the bus's own re-solve two million
        # vias' worth above any plan its model has -- no plan, in no time -- and the loop ended after one round on
        # the plan it held, a lane open, whenever the re-solve's model was still the root's)
        J['root'] = root if root is not None else \
            ({'over': int(sum(sv.Value(over[n]) for n in M)), 'vias': int(sum(per.values()) - sum(drp.values())),
              'obj': int(math.floor(sv.ObjectiveValue() / W_V + 1e-9)), 'sig': sig}
             if not CUTS and not SOFT and NVC0 == 0 and proved and not CROWD and joint is None else None)
        J['proved'] = bool(proved)
        if fine > 1:
            J['fine'] = fine
        if folds:
            J['folds'] = sorted(folds)
        if CROWD:
            J['crowded'] = [n for n in M if sv.Value(CROWD[n])]
            print(f"   crowded: {len(J['crowded'])} lane(s) whose crossings break their room -- {', '.join(J['crowded'])}")
            # (WHERE each crowded lane is crowded: its crossings in this plan, in order along it, that stand closer than a
            # crossing's width or leave its change no room -- each run of them, a stretch of the lane, a CORE of
            # crossings (lane pairs) the ends model is told not to make all again, wherever their ends stand: the
            # crowding of that stretch, not the ends that made it -- told only those, the ends moved one end over and
            # made it again, three checks running)
            if NL == 2:
                J['crowd_cores'] = []
                for n in J['crowded']:
                    xs_ = sorted((sv.Value(t[k_]), k_, (w_move if sv.Value(MV[k_]) == (k_[0] == n) else w_stay),
                                  QU((1.0 if sv.Value(MV[k_]) == (k_[0] == n) else VR_STAY) * Dv[n] / 2))
                                 for k_ in ev.get(n) or () if k_ in t)
                    bad_ = set()
                    for (u1_, k1_, w1_, _h1), (u2_, k2_, _w2, _h2) in zip(xs_, xs_[1:]):
                        if u2_ - u1_ < w1_:
                            bad_ |= {k1_, k2_}
                    cs_, act_ = chg[n]
                    for c_, a_ in zip(cs_, act_):
                        if sv.Value(a_):
                            bad_ |= {k_ for u_, k_, _w, h_ in xs_ if abs(sv.Value(c_) - u_) < h_}
                    run_, last_ = [], None
                    for u_, k_, w_, _h in xs_:
                        if k_ not in bad_:
                            continue
                        if last_ is not None and u_ - last_ > 2 * max(w_move, w_stay):
                            if len(run_) > 1:
                                J['crowd_cores'].append(run_)
                            run_ = []
                        run_.append(list(k_))
                        last_ = u_
                    if len(run_) > 1:
                        J['crowd_cores'].append(run_)
                if J['crowd_cores']:
                    print(f"   crowded where: {len(J['crowd_cores'])} stretch(es) of crossings too close -- "
                          + '; '.join(f'{len(c_)} on ' + '/'.join(sorted({l_ for k_ in c_ for l_ in k_} & set(J['crowded'])))
                                      for c_ in J['crowd_cores']))
        if REG_ON:
            if MONO:
                # (a lane's bit set one way: the plan's own runs at its points say whether it is there)
                def _on_plan(k_):
                    n_, qs_, L_ = REG_SAMP[k_]
                    cs_v = [sv.Value(x_) for x_ in chg[n_][0]]
                    return any(sv.Value(YL[n_][sum(1 for x_ in cs_v if x_ <= q_)]) == L_ for q_ in qs_)
                J['regions'] = sorted([k_[0], k_[1], k_[2]] for k_, v_ in REG_ON if _on_plan(k_))
            else:
                J['regions'] = sorted([k_[0], k_[1], k_[2]] for k_, v_ in REG_ON if sv.Value(v_))
            J['region_over'] = [[k_[0], k_[1], int(sv.Value(v_))] for k_, v_ in REG_OVER if sv.Value(v_)]
        if PIN_ON:
            if MONO:
                def _pin_plan(k_):
                    n_, qs_, L_ = PIN_SAMP[k_]
                    cs_v = [sv.Value(x_) for x_ in chg[n_][0]]
                    return any(sv.Value(YL[n_][sum(1 for x_ in cs_v if x_ <= q_)]) == L_ for q_ in qs_)
                J['pin_fronts'] = sorted(list(k_) for k_, _v, _p in PIN_ON if _pin_plan(k_))
            else:
                J['pin_fronts'] = sorted(list(k_) for k_, v_, _p in PIN_ON if sv.Value(v_))
            print(f"   pin fronts: {len(J['pin_fronts'])} of {len(PIN_ON)} priced stretch(es) left on a pin's layer, "
                  f"{sum(k_[3] for k_ in J['pin_fronts'])} pin(s)"
                  + (f" -- {', '.join(f'{k_[2][:16]} {k_[1]} at {k_[0]}: {k_[3]}' for k_ in J['pin_fronts'][:10])}"
                     if J['pin_fronts'] else ''))
        if REG_ON:
            print(f"   passive regions: {len(J['regions'])} of {len(REG_ON)} priced lane(s) on a region's layer"
                  + (f" -- {', '.join(f'{a_} {b_} {c_}' for a_, b_, c_ in J['regions'][:12])}" if J['regions'] else '')
                  + (f"; over half the room: {J['region_over']}" if J['region_over'] else ''))
        if GATE_OVER:
            J['gate_over'] = [[k_[0], k_[1], k_[2], k_[3], int(sv.Value(v_))] for k_, v_ in GATE_OVER if sv.Value(v_)]
            print(f"   part gates over: {len(J['gate_over'])} of {len(GATE_OVER)}"
                  + (f" -- {', '.join(f'{g_[1][:28]} {g_[2]} {g_[0]} s {g_[3]} +{g_[4]}' for g_ in J['gate_over'])}"
                     if J['gate_over'] else ''))
        if PASS_OVER:
            J['pass_over'] = [[k_[0], k_[1], k_[2], k_[3], k_[4], int(sv.Value(v_)), k_[6]] for k_, v_ in PASS_OVER
                              if sv.Value(v_)]
            print(f"   passages over: {len(J['pass_over'])} of {len(PASS_OVER)}"
                  + (f" -- {', '.join(f'{g_[3][:14]}/{g_[4][:14]} {g_[1]} {g_[0]} s {g_[2]} +{g_[5]}' for g_ in J['pass_over'][:8])}"
                     if J['pass_over'] else ''))
        if firm_broken:
            J['firm_broken'] = [list(s_) for s_, b_ in sorted(firm_broken.items()) if sv.Value(b_)]
            print(f"   firm cuts broken: {len(J['firm_broken'])} of {len(firm_broken)}"
                  + (f" -- {', '.join(f'{s_[1]} {s_[0]} {s_[2]}' for s_ in J['firm_broken'])}" if J['firm_broken'] else ''))
        if soft_broken:
            J['soft_broken'] = [list(s_) for s_, b_ in sorted(soft_broken.items()) if sv.Value(b_)]
            print(f"   soft cuts broken: {len(J['soft_broken'])} of {len(soft_broken)}")
        # each lane over two vias on the board, by how many: an unproved plan's go back to the ends (whole_route)
        J['over_nets'] = {n: SV[n] - drp[n] + per[n] - VIA_PREF for n in ov}
        if joint is None and awx_settings.get('JOINT_DIR'):
            # (JOINT_DIR: this bus's plan, every variable of its model in order, the warm start of the round's joint
            # solve -- whole_joint.py builds the same model into the shared one)
            STATUS['vals'] = [int(sv.Value(m.GetIntVarFromProtoIndex(i_))) for i_ in range(NV0, NV1)]
        if not proved:
            J['unproved'] = {'best': sv.ObjectiveValue(), 'bound': sv.BestObjectiveBound(),
                             'over': int(sum(sv.Value(over[n]) for n in M)),
                             'bound_over': int(math.floor(sv.BestObjectiveBound() / W_OVER))}
        return J

    def _lane_map():
        """the plan model's lanes for its own neighbourhood search (lane_lns): each lane's own variables, each crossing's,
        the lanes in entry order, their paths"""
        idx_ = lambda v_: v_.Index() if hasattr(v_, 'Index') else None   # noqa: E731
        own_ = {}
        for n in M:
            vs_ = [idx_(v_) for v_ in list(chg[n][0]) + list(chg[n][1]) + list(YL.get(n, ()))]
            vs_ += [idx_(z_) for (n2_, _j), zs_ in ZL.items() if n2_ == n for z_ in zs_]
            own_[n] = [v_ for v_ in vs_ if v_ is not None]
        cross_ = []
        for key, tv_ in t.items():
            vs_ = [idx_(tv_), idx_(MV.get(key))]
            for n in key:
                bf_ = ev.get(n)
                if isinstance(bf_, dict):
                    vs_ += [idx_(b_) for b_ in bf_.get(key, ())]
            for L_ in LAB.get(key, ()):
                vs_ += [idx_(x_) for x_ in L_] if isinstance(L_, (list, tuple)) else [idx_(L_)]
            cross_.append([key[0], key[1], [v_ for v_ in vs_ if v_ is not None]])
        paths_ = {}
        for n in M:
            pp_ = (getattr(ctx, 'paths', None) or {}).get(n) or []
            paths_[n] = [[float(p_[0]), float(p_[1])] for p_ in pp_]
        return {'lanes': sorted(M, key=lambda n: (entry[n], n)), 'entry': {n: float(entry[n]) for n in M},
                'end': {n: float(end[n]) for n in M}, 'own': own_, 'cross': cross_, 'W_V': W_V, 'NL': NL,
                'paths': paths_, 'nv': [NV0, NV1]}
    if joint is not None:
        # (JOINT: the model built into the shared one, the solve the caller's -- whole_joint.py: each bus's part,
        # its objective, its plan's write-out, and what couples its lanes to another bus's)
        def u_of(n, p):
            """lane n's route coordinate u at the frame point p: its trunk s, or past its handoff its ring's"""
            s_ = float(spine.project_pt(p)[0])
            if n in bname and s_ > Hn[n]:
                return u_ring(n, float(ring_of[bname[n]].project_pt(p)[0]))
            return s_
        import types
        return types.SimpleNamespace(OBJ=OBJ, finish=_finish, M=M, chg=chg, YL=YL, layer_lits=layer_lits, Q=Q, QU=QU,
                                     u_of=u_of, entry=entry, end=end, Fr=Fr, prs=prs, ctx=ctx, LAYN=LAYN,
                                     lanemap=_lane_map,
                                     nv=(NV0, NV1), VNEED=VNEED, VIN0=VIN0, VIN1=VIN1, t=t, KMAX=KMAX, G=G,
                                     terms={'vias': W_V * VIAS, 'over two': W_OVER * sum(over.values()),
                                            'soft cuts': W_SOFT * sum(soft_broken.values()), 'priced': sum(cost),
                                            'firm cuts': W_FIRM * sum(firm_broken.values()),
                                            'gates': W_FIRM * sum(v_ for _k, v_ in GATE_OVER),
                                            'passages': W_FIRM * sum(v_ for _k, v_ in PASS_OVER),
                                            'regions': (W_REGION * sum(v_ for _k, v_ in REG_ON) +
                                                        W_FIRM * sum(v_ for _k, v_ in REG_OVER)) if REG_ON else 0,
                                            'pin fronts': int(round(PIN_W * W_V)) * sum(k_ * v_ for _k, v_, k_ in PIN_ON)
                                            if PIN_ON else 0})
    m.Minimize(OBJ)
    if check and not CROWD:
        # (whole_ends.solve_check: has this model a plan at all? Its first plan ends the search -- the verdict alone)
        m.ClearObjective()
        s_ = cp_seed.solver()
        # (the rules' assumptions with no crossing as well: unassumed, a rule's literal was free, and a lane with no
        # crossing and no change position read 'plan' with its rules dropped)
        s_.parameters.num_workers = 1 if WLIT or RLIT else SOLVE_WORKERS        # (a core is one worker's)
        if WLIT or RLIT:
            m.AddAssumptions([m.GetBoolVarFromProtoIndex(i_) for i_ in sorted(WLIT)] + list(RLIT.values()))
            s_.parameters.stop_after_first_solution = True
            s_.parameters.max_deterministic_time = CHECK_WORK
        else:
            # (several workers REPRODUCIBLY, as the whole solve runs them: interleaved, sharing no clauses -- in parallel
            # under a deterministic-time cap, a model near it read a plan on one run and none on the next, and the ends
            # chose on the verdict. Bounded by a count of batches, not by work: a work limit is dealt out to a batch's
            # tasks as each starts, and which start first is the machine's. Nor stopped at the first plan a worker hands
            # in: with the objective set aside the search ends with the batch it found its first plan in, the batch's
            # plans all in -- the same plan every run, and the layers the check answers with)
            s_.parameters.interleave_search = True
            s_.parameters.share_glue_clauses = False
            s_.parameters.share_binary_clauses = False
            s_.parameters.max_num_deterministic_batches = CHECK_WORK_BATCHES
        st_ = None
        if hint:
            # (THE PLAN A CHECK BEFORE FOUND, asked first, every value the hint has held: a plan there is this model's
            # plan, in a second or two, and the layers it answers with are the ones it answered with before. A bus's
            # check on ends no repair had touched since its last was the whole search again -- 169 to 581 s of a
            # 53-lane bus's three checks, once with no verdict in its time where the check before had a plan)
            sh_ = cp_seed.solver()
            sh_.parameters.num_workers = 1
            sh_.parameters.fix_variables_to_their_hinted_value = True
            sh_.parameters.max_deterministic_time = WARM_WORK
            sth_ = sh_.Solve(m)
            print(f'   check: the plan before, its values held: [{sh_.StatusName(sth_)}] {sh_.WallTime():.0f}s')
            if sth_ in (cp_model.OPTIMAL, cp_model.FEASIBLE):
                s_, st_ = sh_, sth_
        if st_ is None:
            st_ = s_.Solve(m)
            print(f'   check: the verdict [{s_.StatusName(st_)}] {s_.WallTime():.0f}s ({len(M)} lanes, {len(t)} crossings, '
                  f'{len(m.Proto().variables)} variables)')
        if st_ == cp_model.UNKNOWN and WLIT and not RLIT:
            # NO VERDICT on the core's one worker: asked again as the solve itself searches -- its workers
            # interleaved, every window held outright, no assumption -- for its first plan, in CHECK_BATCHES. A state
            # the one worker could not decide was laid on in hope; this second question said "a plan" for every
            # state of a two-layer bus the solve then planned
            t2_ = time.time()
            m2_ = m.clone()
            m2_.ClearAssumptions()
            m2_.AddBoolAnd([m2_.GetBoolVarFromProtoIndex(i_) for i_ in sorted(WLIT)])
            s2_ = cp_seed.solver()
            s2_.parameters.num_workers = SOLVE_WORKERS
            s2_.parameters.interleave_search = True
            s2_.parameters.max_num_deterministic_batches = CHECK_BATCHES
            s2_.parameters.share_glue_clauses = False
            s2_.parameters.share_binary_clauses = False
            sa_, sta_ = cp_seed.solve_apart(m2_, s2_)
            print(f'   check: no verdict on one worker ({s_.WallTime():.0f}s); on {SOLVE_WORKERS}, its windows held: '
                  f'[{sa_.StatusName(sta_)}] {time.time() - t2_:.0f}s')
            if sta_ in (cp_model.OPTIMAL, cp_model.FEASIBLE):
                s_, st_ = sa_, sta_
            elif sta_ == cp_model.INFEASIBLE:
                st_ = sta_              # (no plan, proved with no assumption: no core to name)
        STATUS['plan'] = st_ in (cp_model.OPTIMAL, cp_model.FEASIBLE)
        out_ = {'plan': STATUS['plan'], 'status': s_.StatusName(st_), 'crossings': len(t), 'lanes': len(M)}
        # (the lanes with no room for a change on these ends -- each a fact of its own tooth and berth alone: those two
        # ends on one layer, whatever the rest; whole_ends' joint loop holds such a lane to one layer)
        out_['nochange'] = sorted(n_ for n_ in M if CDOM[n_][0] >= CDOM[n_][1])

        def cut_out(n_):
            # (the places lane n_'s changes may stand -- its window, less its via cuts, a built-in one giving way in
            # its blocked end's windows and a filed firm one where it may break, as the model's own rows have them --
            # are none, of a window that has places)
            lo_w, hi_w = CDOM[n_][0], CDOM[n_][1] - 1
            may_ = [True] * max(0, hi_w - lo_w + 1)
            for c_ in VCUTS:
                if c_['lane'] != n_ or (FIRM and not c_.get('built', 0)
                                        and (c_['lane'], round(c_['u'], 3), round(c_['w'], 3)) in filed):
                    continue
                for x_ in range(max(lo_w, Q(c_['u'] - c_['w']) + 1), min(hi_w, Q(c_['u'] + c_['w']) - 1) + 1):
                    if not (c_.get('built', 0) and any(lo_d <= x_ <= hi_d for lo_d, hi_d in DOG.get(n_, ()))):
                        may_[x_ - lo_w] = False
            return bool(may_) and not any(may_)
        # (...and those whose window HAS places, every one under a via cut: no room for a change on these ends
        # either, and nothing names them -- a cut is no window's assumption and no rule's)
        out_['cutout'] = sorted(n_ for n_ in M if cut_out(n_))
        # (...and each lane's room as measured: its entry and its end along the frame, each end's room, the change's own)
        out_['rooms'] = {n_: [float(entry[n_]), float(end[n_]), float(VIN0[n_]), float(VIN1[n_]), float(Dv[n_]),
                              int(CDOM[n_][0]), int(CDOM[n_][1]), float(G)] for n_ in M}
        # (...and what each end's layer may be: the ends that are VIA ENDS, their layer the solve's, and the layers the
        # copper beside each one's run bans it -- the group's ends learn an end's banned layers from a refusal)
        if NL > 2:
            out_['vend'] = sorted([n_, k_] for (n_, k_) in VEND)
            out_['vban'] = sorted([n_, k_, sorted(v_)] for (n_, k_), v_ in VBAN.items() if v_)
            # (...each banned layer's reason, and the pairs of runs held on different layers -- a check's trace)
            out_['vban_why'] = sorted([n_, k_, L_, VWHY.get((n_, k_, L_), '?')] for (n_, k_), v_ in VBAN.items()
                                      for L_ in v_)
            out_['vsep'] = sorted([list(a_), list(b_)] for a_, b_ in VSEP)
        # (...and, with a plan on more layers than two, the layer it gives each lane's two ENDS -- a via end's is the
        # solve's to choose: the group's ends take them, group_ends.py)
        if STATUS['plan'] and NL > 2:
            out_['ends_y'] = {n_: [LAYN[s_.Value(YL[n_][0])], LAYN[s_.Value(YL[n_][KMAX])]] for n_ in M if n_ in YL}
        if STATUS['plan']:
            # (...and the plan itself in a warm start's form, for the next check of these ends to ask first: `hint`)
            hp_ = {'cross': {f'{a_}|{b_}': {'u': s_.Value(v_) * G} for (a_, b_), v_ in t.items()},
                   'changes': {n_: [s_.Value(x_) * G for x_, a_ in zip(*chg[n_]) if s_.Value(a_)] for n_ in M}}
            if NL > 2:
                hp_['layers'] = {n_: [LAYN[s_.Value(YL[n_][k_])] for k_ in range(len(hp_['changes'][n_]) + 1)]
                                 for n_ in M if n_ in YL}
            out_['hint'] = hp_
        if (WLIT or RLIT) and st_ == cp_model.INFEASIBLE:
            suff_ = list(s_.SufficientAssumptionsForInfeasibility())
            out_['core'] = sorted({WLIT[i_] for i_ in suff_ if i_ in WLIT})
            if cores and not RLIT and out_['core']:
                # (EVERY CORE of the crossings' windows, `cores`: the first one's crossings set free -- their windows
                # no longer held -- and the rest asked again, core after core, until a plan stands with them free, or
                # what is left has no plan whatever the windows. One core a check, a bus whose ends held three was
                # refused at three checks running, each with a repair of the group's model between)
                found_, free_w = [list(out_['core'])], set(out_['core'])
                for _it in range(len(win)):         # (each pass sets a crossing free at least: it ends)
                    m.ClearAssumptions()
                    m.AddAssumptions([m.GetBoolVarFromProtoIndex(i_) for i_ in sorted(WLIT) if WLIT[i_] not in free_w])
                    s5_ = cp_seed.solver()
                    s5_.parameters.num_workers = 1
                    s5_.parameters.stop_after_first_solution = True
                    s5_.parameters.max_deterministic_time = CHECK_WORK
                    if s5_.Solve(m) != cp_model.INFEASIBLE:
                        break
                    nxt_ = sorted({WLIT[i_] for i_ in s5_.SufficientAssumptionsForInfeasibility() if i_ in WLIT})
                    if not nxt_:
                        break
                    found_.append(nxt_)
                    free_w |= set(nxt_)
                out_['core'] = sorted(free_w)
                out_['cores'] = found_
                print(f'   check: {len(found_)} core(s) of crossings with no window: '
                      + '; '.join(', '.join(f'{a_}/{b_}' for a_, b_ in c_) for c_ in found_)[:600])
            if RLIT:
                # (the rules of the core, minimal: each dropped in turn -- its rule set free -- and kept out when the
                # rest, with every window held, still has no plan; a core as CP-SAT returns it is sufficient, not
                # minimal: the zynq LVDS at K47, 59 rules where 44 held the clique. In no more work than the verdict's
                # own, the solve s_ whose sufficient assumptions these are -- core_minimal: a 62-lane bus's check gave
                # its verdict in 19 s and minimized for 795 s, 29 of its 41 probes undecided)
                inv_ = {v_.Index(): k_ for k_, v_ in RLIT.items()}
                keep_ = [inv_[i_] for i_ in suff_ if i_ in inv_]
                wl_ = [m.GetBoolVarFromProtoIndex(i_) for i_ in sorted(WLIT)]
                t_r, n_r0, w_v = time.time(), len(keep_), det_work(s_)
                keep_, st_r, w_r, unasked_ = core_minimal(m, keep_, RLIT, wl_, w_v)
                print(f'   check: the rules core {n_r0} -> {len(keep_)} by {sum(st_r.values())} solves {dict(st_r)} '
                      f'{time.time() - t_r:.0f}s, work {w_r:.2f} of the verdict\'s {w_v:.2f}'
                      + (f', {unasked_} rule(s) kept unasked' if unasked_ else ''))
                # ...and the cores after it while each is small (a lane's own rule or two: a crossed pair's HANDS with
                # no place to cross over): set free in turn, as many as there are -- the zynq LVDS K47's RX_D1 and RX_D4
                # each a core of its hands alone, and a sweep that settled one left the model as infeasible as before.
                # In what the minimization left of the verdict's work: all the check's work after its verdict no more
                # than the verdict's own -- cores_after
                all_, w_a = cores_after(m, keep_, RLIT, inv_, wl_, w_v - w_r)
                if w_a or len(all_) > len(keep_):
                    print(f'   check: the small cores after it: {len(all_) - len(keep_)} rule(s) in {w_a:.2f} of work')
                out_['rules'] = sorted([list(k_) for k_ in all_])
        return out_
    # ...and STOPPED when it STALLS: once it has a plan, SOLVE_STALL of the search's own model reductions in a row with
    # no better plan and no better bound (its log's '#Model' lines against its new plans and its bound's rises, events
    # of the deterministic search, never a clock). K35: its one plan at 46 s, then 145 s with neither -- the budget spent
    # on nothing. Before its first plan the budget decides: K41's re-solve, stopped at 31 s with none, proved a plan of
    # 33 vias by 255 s. And DONE once the vias are PROVED: the plan's vias no more than the bound's whole vias -- the
    # nets over two and the vias settled, only the history's tie-break open (K35's re-solve: 167 s, most of it on the
    # tie-break).
    # BOTH STOPS AT THE END OF A BATCH, so the same model stops at the same plan on every run, alone or beside others.
    # A '#Model' line is written between two batches, by the thread that runs them, and a stop there ends the search
    # where it stands. A new plan and a rise of the bound are each written by the worker that found it, in the middle
    # of a batch: a search stopped there kept whichever of its batch's plans the other workers had handed in by then --
    # one model's probe, stopped so, ended at three different plans in three runs beside each other (best 188.58,
    # 188.20, 188.19 vias' worth against one bound). So the proof is CP-SAT's own gap test (absolute_gap_limit, a whole
    # via less one): met in a batch, the search ends with that batch -- every worker's plan of it in, the best kept --
    # and the proof is read off the plan and the bound it ends with (run). The stall counts '#Model' lines (the first
    # twenty of a search are never thinned by the log's rate limit; a probe has far fewer) and a new plan or a rise of
    # the bound sets it back (each said to the reader as it happens: the bound by its callback, as the '#Bound' lines
    # are thinned past twenty).
    first_only = [False]                # (LANE_LNS: the plan-finders' search stopped at its first plan)

    def once(subs, batches, known_, model=None, keep=None):
        s_ = cp_seed.solver()
        s_.parameters.num_workers = SOLVE_WORKERS
        s_.parameters.subsolvers.extend(subs)
        if first_only[0]:
            # (LANE_LNS: the plan-finders to their first plan, the own neighbourhood search on from it)
            s_.parameters.stop_after_first_solution = True
        # REPRODUCIBLE: stopped by a count of interleaved batches, the workers sharing no clauses. Measured on this
        # model (OR-tools 9.15): bounded by deterministic time, four solves of one model gave four answers (36051281 ..
        # 36051642); by batches with clause sharing on, two gave two; by batches with sharing off, two concurrent
        # solves agree exactly
        s_.parameters.interleave_search = True
        s_.parameters.max_num_deterministic_batches = batches
        s_.parameters.share_glue_clauses = False
        s_.parameters.share_binary_clauses = False
        # ON TWO LAYERS THE PLAN-FINDERS' search is its complete searches' ALONE (finders_alone): an interleaved
        # search shares its deterministic work evenly among all its subsolvers, and beside the three named here
        # CP-SAT adds ten neighbourhood searches once a plan is known -- which then take two thirds of every batch,
        # where only a complete search raises the bound. Off, each batch is a turn of each complete search: the
        # same batches, the same workers, the search as reproducible as before
        if finders_alone(subs, NL):
            s_.parameters.use_lns = False
        # (the plan-finders' second search on more layers, finders_split: of the neighbourhood workers `keep` alone,
        # beside the complete searches -- each of those runs a task at a time, and with two neighbourhood workers they
        # have nearly one each in every batch, the two the rest of it)
        if keep is not None:
            s_.parameters.filter_subsolvers.extend(list(subs) + list(keep))
        # (the proof, in the batch it is met: the plan within a whole via of the bound -- run reads the whole vias)
        s_.parameters.absolute_gap_limit = W_V - 1
        stall = {'n': 0, 'plan': False}

        def _progress(line):
            if re.match(r'#\d+\s', line):
                stall['n'], stall['plan'] = 0, True
            # (not the FALLBACK's: started from the first run's plan, it has one from its first line, and a stall there is
            # the last chance lost -- K51 on the human's fanout on Linux stopped so, unproved, holding the plan it proves
            # optimal when it runs on, and the bench had no plan)
            elif line.startswith('#Model') and stall['plan'] and subs is not FALLBACK:
                stall['n'] += 1
                if stall['n'] >= SOLVE_STALL:
                    s_.StopSearch()

        def _risen(_bound):
            stall['n'] = 0
        s_.parameters.log_search_progress = True
        s_.parameters.log_to_stdout = False
        s_.log_callback = bus_events.solver_progress(
            'solve', 'the plan-finding workers' if subs is FALLBACK else 'the bound-raising workers', W_V,
            then=_progress)
        s_.best_bound_callback = _risen
        st_ = s_.Solve(m if model is None else model)
        return s_, st_

    # ---- the BOUND-RAISING workers a PROBE (PROBE_BATCHES): their bound meeting a plan is the proof, and the solve
    # done; else the PLAN-FINDING workers run on from its plan and bound (SOLVE_BATCHES their most). On the two-end
    # USB and Ethernet bus the bound-raising workers' bound stood at 38 from 4 s on, and given 100 batches they ran
    # 159 s to it, their plans (from 35 s) the plan-finders' work, who found them from 22 s
    def run(subs, batches, known=-math.inf, keep=None):
        """(solver, status, proved, its bound, seconds) of one search of `batches`; `known` a bound proved before it;
        `keep` the neighbourhood workers it keeps alone (None: every one)"""
        t0_ = time.time()
        OK_ = (cp_model.OPTIMAL, cp_model.FEASIBLE)
        s_, st_ = once(subs, batches, known, keep=keep)
        b_ = max(s_.BestObjectiveBound(), known)
        pr_ = st_ in OK_ and math.floor(s_.ObjectiveValue() / W_V) <= math.floor(b_ / W_V)
        if st_ in OK_ and not pr_ and s_.ObjectiveValue() - b_ < W_V:
            # (THE GAP MET ACROSS A WHOLE VIA: the plan within a via of the bound, but the two on either side of a whole
            # via -- the search ended there, where the vias are not yet proved and it searched on. The question it was
            # left with asked alone, in a search of the same batches: a plan of the bound's whole vias? One found is
            # proved; none there proves the plan's; with neither the plan stands unproved, as a search out of batches)
            f_ = math.floor(b_ / W_V)
            mq_ = m.clone()
            mq_.Add(OBJ <= W_V * (f_ + 1) - 1)
            mq_.Add(OBJ >= int(math.ceil(b_ - 1e-6)))
            mq_.ClearHints()
            for i_ in range(len(m.Proto().variables)):
                v_ = m.GetIntVarFromProtoIndex(i_)
                mq_.AddHint(v_, s_.Value(v_))
            t1_ = time.time()
            sq_, stq_ = once(subs, batches, b_, model=mq_, keep=keep)
            print(f'   the gap met across a whole via (best {s_.ObjectiveValue():.0f}, bound {b_:.0f}): a plan of '
                  f'{f_} whole vias\' worth? [{sq_.StatusName(stq_)}] {time.time() - t1_:.0f}s')
            if stq_ in OK_:
                s_, st_, pr_, b_ = sq_, stq_, True, max(b_, sq_.BestObjectiveBound())
            elif stq_ == cp_model.INFEASIBLE:
                b_, pr_ = W_V * (f_ + 1), True
                s_ = _Windowed(s_, b_)
        if st_ == cp_model.OPTIMAL and s_.ObjectiveValue() > s_.BestObjectiveBound():
            # (ended by the gap test: a plan, not one proved optimal -- the status a stopped search has)
            st_ = cp_model.FEASIBLE
        return s_, st_, pr_, b_, time.time() - t0_
    # ---- the WARM START, laid out whole: a re-solve starts from the round before's plan, and when that plan is one of
    # this model (no cut the round added excludes it) at the root's floor, it is PROVED -- the floor is the root's own
    # proof. The search is given it as a hint and may still lose it (K41 with the stub check per layer, a round whose
    # solve heard of the geometry by its history alone: its warm start at the floor, the search's best eleven nets
    # over two, no plan). Laid out here -- every hinted value held, the rest completed by one worker -- it is kept,
    # and taken only when the search proves no plan of its own: where the search proves one, nothing changes
    warm = None
    sw, st_w = None, None
    if hint and root is not None:
        sw = cp_seed.solver()
        sw.parameters.num_workers = 1
        sw.parameters.fix_variables_to_their_hinted_value = True
        sw.parameters.max_deterministic_time = WARM_WORK
        st_w = sw.Solve(m)
        if st_w in (cp_model.OPTIMAL, cp_model.FEASIBLE) and \
                math.floor(sw.ObjectiveValue() / W_V) <= root['obj']:
            warm = sw
    # ...and the warm start laid out whole is EVERY variable's hint: the round before's plan hints its crossings,
    # changes and layers, and the search found no plan of its own for 16 s on the two-end USB and Ethernet bus's
    # re-solve -- the rest of the plan unhinted, nothing for its neighbourhood searches to start from. Laid out (0.1 s
    # there), the search has a plan from its first batch
    vals_h = None
    if hint:
        if sw is not None:
            # (the very solve just asked -- the same model, its hints, one worker, the seed and the work: its answer,
            # not the solve again. A loop's held re-solve whose warm start ran to its work twice took 293 s, 0 s of
            # them the search)
            sh, st_h = sw, st_w
        else:
            sh = cp_seed.solver()
            sh.parameters.num_workers = 1
            sh.parameters.fix_variables_to_their_hinted_value = True
            sh.parameters.max_deterministic_time = WARM_WORK
            st_h = sh.Solve(m)
        if st_h in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            vals_h = [sh.Value(m.GetIntVarFromProtoIndex(i_)) for i_ in range(len(m.Proto().variables))]
            m.ClearHints()
            for i_, v_ in enumerate(vals_h):
                m.AddHint(m.GetIntVarFromProtoIndex(i_), v_)
        print(f'   the warm start laid out whole: [{sh.StatusName(st_h)}]'
              + (f' {sh.ObjectiveValue():.0f}, every variable hinted' if st_h in (cp_model.OPTIMAL, cp_model.FEASIBLE)
                 else ' -- its own hints alone'))
    # ---- a fresh solve's FIRST PLAN in two steps. Where the search must find one alone it may find it
    # late or never: on a bus of 44 lanes on four layers its first plan came at 897 s of the plan-finders' 1056 (one
    # seed of four found none in 100 batches), and the plan the batches left was what the rest bought -- 409, 241, 217
    # against a bound of 24. What it could not find was the LAYERS: with the rule that two crossing lanes stand on two
    # layers switched off, a plan in seconds; with every room shrunk to a grid step, still none. So: (1) a plan with that
    # rule off, every other rule held -- its crossings' places the board's; (2a) the LAYER PUZZLE alone on its crossings'
    # order along each lane, no places: a layer per lane per crossing, the two at a crossing apart, at most KMAX changes
    # a lane, one to a gap between two crossings (a via joins any two layers), and only where that gap can reach a place
    # the lane's changes may stand (its two crossings slide within their windows -- judged by the step's own places, a
    # crossing it laid before its lanes' windows open left the puzzle no plan -- and its via cuts kept), the ends as the
    # model's, and priced as the solve prices (a via past two, its stub vias counted, W_OVER_X more; a change a via; a
    # plane's run its price); (2b) the model with each lane's order, its
    # layers at its crossings and its count of changes held -- the places (the count held too, or a search that stops at its first plan strews changes
    # wherever it stopped). The puzzle has no LENGTHS: where a lane's crossings crowd a short stretch, its changes may
    # find no room among them that the order leaves, and (2b) no plan (a bus's lanes crossing in a millimetre by the
    # source). Its plan, one of this very model, is every variable's hint: the 44-lane bus's first solve found 79 (46
    # vias) from it where alone it found 409 (71), and over four seeds its step laid 81 to 88 vias where alone 88 to
    # 108, one seed leaving 14 lanes open; an eight-layer bus's proved its 48 in 78 s where alone in 284. Each step
    # stops at its first plan, in batches, on a copy of the model (reproducible, and the model's own constraints
    # untouched); a step with no plan leaves the solve as ever.
    if FIRST:
        OK_ = (cp_model.OPTIMAL, cp_model.FEASIBLE)

        def _first(model_, batches_, first_=True, one_=False):
            """a plan of `model_` in `batches_`: its first, the objective set aside (`first_`), else its best; on ONE
            worker (`one_`) where several would race to it. On several, the search is not stopped the moment one of
            them reports a plan -- which one did was a race, (1)'s plan differing in one of six runs of a bus and every
            step after it with it -- but at the end of the batch it found one in: the same plan every run, the rest of
            that batch its price (8 to 14 s on a bus of 40 lanes)"""
            if first_:
                model_.ClearObjective()
            sf_ = cp_seed.solver()
            sf_.parameters.num_workers = 1 if one_ else SOLVE_WORKERS
            sf_.parameters.interleave_search = True
            sf_.parameters.max_num_deterministic_batches = batches_
            sf_.parameters.share_glue_clauses = False
            sf_.parameters.share_binary_clauses = False
            sf_.parameters.stop_after_first_solution = first_ and one_
            # (in a process of its own, cp_seed.solve_apart: CP-SAT 9.15 dies in these solves on Linux -- the places'
            # one-worker search stopped at its first plan, glibc reporting its heap corrupted as the search is taken
            # down; the layer rule off, a segmentation fault in a worker's propagation -- and its death here ended the
            # whole step, every stage of it. There it is a step with no plan, and the solve goes on as ever)
            return cp_seed.solve_apart(model_, sf_)
        t1_ = time.time()
        m1_ = m.clone()
        for i_ in LAB_CT:
            c_ = m1_.Proto().constraints[i_]
            if hasattr(c_, 'Clear'):            # (an empty constraint holds nothing)
                c_.Clear()
            else:
                c_.copy_from(type(c_)())
        s1_, st1_ = _first(m1_, FIRST_BATCHES[0])
        msg_ = f'   first plan, (1) the layer rule off: [{s1_.StatusName(st1_)}] {time.time() - t1_:.0f}s'
        if st1_ in OK_:
            # (2a) the layer puzzle on (1)'s order
            ordr_ = {n: sorted((k_ for k_ in t if n in k_), key=lambda k_: (s1_.Value(t[k_]), k_)) for n in M}
            pz_ = cp_model.CpModel()
            PLV, at_, chg_pz, over_pz, runs_pz = {}, {}, {}, [], []
            # (in tenths of a via, as the outer layers' lengths are)
            tab_pl = [int(round(10 * PL_PRICE[i_])) if i_ in PL_IDX else 0 for i_ in range(NL)]
            for n in M:
                ks_ = ordr_[n]
                for i_ in range(len(ks_) + 2):
                    PLV[(n, i_)] = pz_.NewIntVar(0, NL - 1, '')
                for i_, k_ in enumerate(ks_):
                    at_[(n, k_)] = i_ + 1
                for k_e, i_e, L_e in ((0, 0, tli[n]), (1, len(ks_) + 1, dli[n])):
                    if (n, k_e) in VEND:
                        for L_b in sorted(VBAN.get((n, k_e), ())):
                            pz_.Add(PLV[(n, i_e)] != LAYN.index(L_b))
                    else:
                        pz_.Add(PLV[(n, i_e)] == L_e)
                # the places its changes may stand: its window, less its via cuts (a built-in one gives way in its
                # blocked end's windows, as the model's)
                lo_w, hi_w = CDOM[n][0], CDOM[n][1] - 1
                may_ = [True] * max(0, hi_w - lo_w + 1)
                for c_ in VCUTS:
                    if c_['lane'] == n:
                        for x_ in range(max(lo_w, Q(c_['u'] - c_['w']) + 1), min(hi_w, Q(c_['u'] + c_['w']) - 1) + 1):
                            if not (c_.get('built', 0) and any(lo_d <= x_ <= hi_d for lo_d, hi_d in DOG.get(n, ()))):
                                may_[x_ - lo_w] = False
                los_ = [lo_w] + [Q(win[k_][0]) for k_ in ks_]
                his_ = [Q(win[k_][1]) for k_ in ks_] + [hi_w]
                ds_ = []
                for i_ in range(len(ks_) + 1):
                    d_ = pz_.NewBoolVar('')
                    pz_.Add(PLV[(n, i_)] != PLV[(n, i_ + 1)]).OnlyEnforceIf(d_)
                    pz_.Add(PLV[(n, i_)] == PLV[(n, i_ + 1)]).OnlyEnforceIf(d_.Not())
                    a_, b_ = max(los_[i_], lo_w), min(his_[i_], hi_w)
                    if not any(may_[x_ - lo_w] for x_ in range(a_, b_ + 1)):
                        pz_.Add(d_ == 0)
                    ds_.append(d_)
                    if PL_IDX:
                        on_ = pz_.NewIntVar(0, max(tab_pl), '')
                        pz_.AddElement(PLV[(n, i_ + 1)], tab_pl, on_)
                        r_ = pz_.NewIntVar(0, max(tab_pl), '')
                        pz_.Add(r_ >= on_).OnlyEnforceIf(d_)
                        runs_pz.append(r_)
                if PL_IDX:
                    on0_ = pz_.NewIntVar(0, max(tab_pl), '')
                    pz_.AddElement(PLV[(n, 0)], tab_pl, on0_)
                    runs_pz.append(on0_)
                for idx_mm_, per_mm_ in MM_GROUPS:
                    # (a layer priced by its length: each point of the lane's order -- its ends, its crossings at
                    # (1)'s places -- on its layer for its CELL, half the way to each neighbour)
                    pos_ = [Q(entry[n])] + [s1_.Value(t[k_]) for k_ in ks_] + [Q(end[n])]
                    for i_ in range(len(pos_)):
                        cell_ = (pos_[min(i_ + 1, len(pos_) - 1)] - pos_[max(i_ - 1, 0)]) / 2 * G
                        c10_ = int(round(10 * per_mm_ * max(0.0, cell_)))
                        if c10_:
                            v_ = pz_.NewIntVar(0, c10_, '')
                            pz_.AddElement(PLV[(n, i_)], [c10_ if j_ in idx_mm_ else 0 for j_ in range(NL)], v_)
                            runs_pz.append(v_)
                pz_.Add(sum(ds_) <= KMAX)
                if n in XO:
                    pz_.Add(sum(ds_) >= 1)
                ov_ = pz_.NewIntVar(0, KMAX + SV[n], '')
                pz_.Add(ov_ >= SV[n] + sum(ds_) - VIA_PREF)
                over_pz.append(ov_)
                chg_pz[n] = ds_
            for k_ in t:
                pz_.Add(PLV[(k_[0], at_[(k_[0], k_)])] != PLV[(k_[1], at_[(k_[1], k_)])])
            end_lv = lambda n, k_e: PLV[(n, 0 if k_e == 0 else len(ordr_[n]) + 1)]
            for (n, k1_), (o_, k2_) in VSEP:
                pz_.Add(end_lv(n, k1_) != end_lv(o_, k2_))
            for (n, k_e), btw_ in sorted(Fr.tip_between.items()):
                for o_ in btw_:
                    if n in M and o_ in M:
                        pz_.Add(end_lv(n, k_e) != end_lv(o_, k_e))
            pz_.Minimize(10 * (W_OVER_X * sum(over_pz) + sum(d_ for ds_ in chg_pz.values() for d_ in ds_))
                         + sum(runs_pz))
            sp_, stp_ = _first(pz_, FIRST_BATCHES[1], first_=False)
            msg_ += f'; (2a) the layer puzzle: [{sp_.StatusName(stp_)}] {time.time() - t1_:.0f}s' + \
                (f', {sum(sp_.Value(d_) for ds_ in chg_pz.values() for d_ in ds_)} changes, '
                 f'{sum(sp_.Value(o_) for o_ in over_pz)} past two' if stp_ in OK_ else '')
            if stp_ in OK_:
                # (2b) the places: each lane held -- its order, its layers at its crossings, its count of changes
                cnt_ = {n: sum(sp_.Value(d_) for d_ in chg_pz[n]) for n in M}
                m2_ = m.clone()
                for n in M:
                    for k1_, k2_ in zip(ordr_[n], ordr_[n][1:]):
                        if s1_.Value(t[k1_]) < s1_.Value(t[k2_]):
                            m2_.Add(t[k1_] < t[k2_])
                        else:
                            m2_.Add(t[k1_] <= t[k2_])
                    m2_.Add(tot[n] <= cnt_[n])
                for k_, lab_ in LAB.items():
                    for n, L_ in zip(k_, lab_):
                        v_ = sp_.Value(PLV[(n, at_[(n, k_)])])
                        if MONO:
                            # (its run there on that layer, whichever run the bits put there)
                            for j_ in range(len(ev[n][k_]) + 1):
                                m2_.Add(YL[n][j_] == v_).OnlyEnforceIf(run_enf(ev[n][k_], j_))
                        else:
                            m2_.Add(L_ == v_)
                for i_ in range(len(m.Proto().variables)):
                    v_ = m.GetIntVarFromProtoIndex(i_)
                    m2_.AddHint(v_, s1_.Value(v_))
                # (on one worker: (1)'s plan breaks the layers (2a) set, and the workers repairing it find plans in
                # one batch -- which of them stops the search was a race, three plans in six runs of one model)
                s2_, st2_ = _first(m2_, FIRST_BATCHES[2], one_=True)
                msg_ += f'; (2b) the places: [{s2_.StatusName(st2_)}] {time.time() - t1_:.0f}s'
                if st2_ in OK_:
                    msg_ += f', its plan {s2_.Value(OBJ) / W_V:.0f} -- every variable hinted'
                    m.ClearHints()
                    for i_ in range(len(m.Proto().variables)):
                        v_ = m.GetIntVarFromProtoIndex(i_)
                        m.AddHint(v_, s2_.Value(v_))
        print(msg_)
    # ---- (SOLVE_WINDOWS=1, the loop's whole re-solve in whole_route) the re-solve in WINDOWS, from its warm start laid
    # out whole: WINDOW_LANES neighbouring lanes (in their entry order along the trunk) searched again with every other
    # lane held as the plan has it -- its changes, its layers, its crossings with another held lane -- a window taken
    # when its plan is better, the next window WINDOW_STRIDE lanes on; sweeps until one gains nothing. Each window is a
    # small model, proved optimal in a second or three. Then the whole model's search from the windows' plan,
    # WINDOW_FULL batches -- what no window could do alone, two lanes far apart in the order moved together -- and its
    # bound the solve's. Two buses of 45 and 41 lanes on eight layers, three of their loop's re-solves: the whole search
    # 251, 273 and 211 s, plans of 88.9, 367.1 and 260.0 vias-worth; in windows 75, 68 and 57 s, plans of 95.1, 371.3
    # and 263.9, every firm cut the whole search held held
    def windows(cur, s0):
        """(solver, status, proved, bound, seconds) of the re-solve in windows from `cur` (every variable's value: the
        warm start laid out whole, `s0` its solver)"""
        t0_ = time.time()
        OK_ = (cp_model.OPTIMAL, cp_model.FEASIBLE)
        NV_ = len(m.Proto().variables)
        lanes_ = sorted(M, key=lambda n: (entry[n], n))
        own_ = {n: [v_.Index() for v_ in list(chg[n][0]) + list(chg[n][1]) + list(YL.get(n, ()))] for n in M}
        starts_ = list(range(0, max(1, len(lanes_) - WINDOW_LANES + 1), WINDOW_STRIDE))
        if starts_[-1] + WINDOW_LANES < len(lanes_):
            starts_.append(len(lanes_) - WINDOW_LANES)
        best_, obj_, took_, sweeps_ = s0, s0.ObjectiveValue(), 0, 0
        while True:
            sweeps_ += 1
            gained_ = False
            for a_ in starts_:
                free_ = set(lanes_[a_:a_ + WINDOW_LANES])
                m2_ = m.clone()
                for n in M:
                    if n not in free_:
                        for i_ in own_[n]:
                            m2_.Add(m2_.GetIntVarFromProtoIndex(i_) == cur[i_])
                for (a2_, b2_), v_ in t.items():
                    if a2_ not in free_ and b2_ not in free_:
                        m2_.Add(m2_.GetIntVarFromProtoIndex(v_.Index()) == cur[v_.Index()])
                m2_.ClearHints()
                for i_ in range(NV_):
                    m2_.AddHint(m2_.GetIntVarFromProtoIndex(i_), cur[i_])
                s_ = cp_seed.solver()
                s_.parameters.num_workers = SOLVE_WORKERS
                s_.parameters.interleave_search = True
                s_.parameters.max_num_deterministic_batches = WINDOW_BATCHES
                s_.parameters.share_glue_clauses = False
                s_.parameters.share_binary_clauses = False
                if s_.Solve(m2_) in OK_ and s_.ObjectiveValue() < obj_ - 0.5:
                    cur = [s_.Value(m2_.GetIntVarFromProtoIndex(i_)) for i_ in range(NV_)]
                    best_, obj_, gained_ = s_, s_.ObjectiveValue(), True
                    took_ += 1
            if not gained_:
                break
        secw_ = time.time() - t0_
        m.ClearHints()
        for i_ in range(NV_):
            m.AddHint(m.GetIntVarFromProtoIndex(i_), cur[i_])
        sf_, stf_, prf_, bf_, secf_ = run([], WINDOW_FULL)
        print(f'   windows of {WINDOW_LANES} lanes: {sweeps_} sweep(s) of {len(starts_)}, {took_} taken, '
              f'{s0.ObjectiveValue() / W_V:.1f} -> {obj_ / W_V:.1f} vias-worth, {secw_:.0f}s; the whole model from '
              f'there, {WINDOW_FULL} batches: [{sf_.StatusName(stf_)}] {secf_:.0f}s'
              + (f', {sf_.ObjectiveValue() / W_V:.1f}' if stf_ in OK_ else '') + f' (bound {bf_ / W_V:.1f})')
        if stf_ in OK_ and sf_.ObjectiveValue() <= obj_:
            return sf_, stf_, prf_, bf_, time.time() - t0_
        return (_Windowed(best_, bf_), cp_model.FEASIBLE, math.floor(obj_ / W_V) <= math.floor(bf_ / W_V), bf_,
                time.time() - t0_)
    windowed = awx_settings.get('SOLVE_WINDOWS') == '1' and vals_h is not None and \
        not awx_settings.get('SOLVE_HOLD') and not CROWD and not check
    LNS_ = (awx_settings.get('LANE_LNS') or '1') == '1'
    if windowed and LNS_:
        # (LANE_LNS, on unless it is 0: the re-solve by the lanes' own neighbourhood search from its warm start laid
        # out whole, in place of the windows and the whole model's batches after them -- lane_lns)
        import lane_lns
        sv, _S = lane_lns.search(m, vals_h, {'': _lane_map()}, seed=int(awx_settings.get('BUS_SEED') or 0),
                                 say=print, label='the re-solve: the lanes\' own search', unit=W_V)
        st, known, secs = cp_model.FEASIBLE, sv.BestObjectiveBound(), sv.WallTime()
        proved = math.floor(sv.ObjectiveValue() / W_V) <= math.floor(known / W_V)
        solve_secs = secs
        proved = proved or warm is not None
    elif windowed:
        sv, st, proved, known, secs = windows(vals_h, sh)
        solve_secs = secs
        # (a warm start at the root's floor proves the windows' plan too: it is no dearer, and the floor holds it;
        # unproved, it is kept as the loop's re-solve keeps one, SOLVE_UNPROVED -- no plan-finding search after it)
        proved = proved or warm is not None
    else:
        sv, st, proved, known, secs = run(SUBSOLVERS, PROBE_BATCHES)
        solve_secs = secs
    if not proved and not windowed and warm is not None:
        print(f'   bound-raising workers: [{sv.StatusName(st)}] {secs:.0f}s, no proved plan -- the warm start, '
              f'at the root\'s floor ({warm.ObjectiveValue():.0f})')
        sv, st, proved = warm, cp_model.FEASIBLE, True
    if not proved and not windowed:
        # the FALLBACK: the bound-raising workers could not prove it (the plan they found was not good enough to meet
        # their bound: K51 on the human's fanout, best 2 over two + 38 vias against 0 + 32, 124 s). The PLAN-FINDING
        # workers run on from there -- its best plan as their start, and its bound, proved on this very model, a
        # constraint (no worker proves it again)
        print(f'   bound-raising workers: [{sv.StatusName(st)}] {secs:.0f}s' +
              (f', best {sv.ObjectiveValue():.0f}' if st in (cp_model.OPTIMAL, cp_model.FEASIBLE) else ', no plan') +
              f', bound {known:.0f} -- the plan-finding workers on from there')
        if st in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            m.ClearHints()
            for i_ in range(len(m.Proto().variables)):
                v_ = m.GetIntVarFromProtoIndex(i_)
                m.AddHint(v_, sv.Value(v_))
        if known > -math.inf:
            m.Add(OBJ >= int(math.ceil(known - 1e-6)))
        t_first = secs
        # (ON MORE ROUTING LAYERS THAN TWO the batches are TWO searches, finders_split: with every neighbourhood worker
        # on the complete searches -- the only ones that raise the bound -- had a quarter of the work, and a 45-lane
        # eight-layer bus kept 82 vias' worth unproved against 68; alone they left it at 92. The second search, from
        # the first's plan and bound, keeps two neighbourhood workers beside them)
        split_ = finders_split(NL)
        if LNS_:
            # (LANE_LNS: from the probe's plan -- else the plan-finders' first, their search stopped there -- the
            # lanes' own neighbourhood search, in place of the plan-finders' batches -- lane_lns)
            import lane_lns
            t_l = time.time()
            OK_ = (cp_model.OPTIMAL, cp_model.FEASIBLE)
            start_ = None
            if st in OK_:
                start_ = [int(sv.Value(m.GetIntVarFromProtoIndex(i_))) for i_ in range(len(m.Proto().variables))]
            else:
                first_only[0] = True
                s1_, st1_ = once(FALLBACK, FIND_LNS_BATCHES if split_ else SOLVE_BATCHES, known)
                first_only[0] = False
                print(f'   plan-finding workers to their first plan: [{s1_.StatusName(st1_)}] {time.time() - t_l:.0f}s'
                      + (f', {s1_.ObjectiveValue():.0f}' if st1_ in OK_ else ''))
                if st1_ in OK_:
                    start_ = [int(s1_.Value(m.GetIntVarFromProtoIndex(i_))) for i_ in range(len(m.Proto().variables))]
                else:
                    sv, st = s1_, st1_
            if start_ is not None:
                sv, _S = lane_lns.search(m, start_, {'': _lane_map()}, seed=int(awx_settings.get('BUS_SEED') or 0),
                                         bound=known, say=print, label='the plan-finders: the lanes\' own search', unit=W_V)
                st, known = cp_model.FEASIBLE, sv.BestObjectiveBound()
                proved = math.floor(sv.ObjectiveValue() / W_V) <= math.floor(known / W_V)
            secs = time.time() - t_l
            split_ = False                  # (the own search is one search: no second after it)
        else:
            sv, st, proved, known, secs = run(FALLBACK, FIND_LNS_BATCHES if split_ else SOLVE_BATCHES, known)
        if split_ and not proved:
            print(f'   plan-finding workers, {FIND_LNS_BATCHES} batches: [{sv.StatusName(st)}] {secs:.0f}s' +
                  (f', best {sv.ObjectiveValue():.0f}' if st in (cp_model.OPTIMAL, cp_model.FEASIBLE) else ', no plan') +
                  f', bound {known:.0f} -- on from there, {SOLVE_BATCHES - FIND_LNS_BATCHES} batches, the '
                  f'neighbourhood workers {", ".join(FIND_LNS_KEEP)} alone')
            if st in (cp_model.OPTIMAL, cp_model.FEASIBLE):
                m.ClearHints()
                for i_ in range(len(m.Proto().variables)):
                    v_ = m.GetIntVarFromProtoIndex(i_)
                    m.AddHint(v_, sv.Value(v_))
            if known > -math.inf:
                m.Add(OBJ >= int(math.ceil(known - 1e-6)))
            sv2_, st2_, _pr2, known, secs2_ = run(FALLBACK, SOLVE_BATCHES - FIND_LNS_BATCHES, known, FIND_LNS_KEEP)
            secs += secs2_
            # (the second search's plan where it has one no dearer -- it starts from the first's, hinted whole -- and
            # the bound of both)
            if st2_ in (cp_model.OPTIMAL, cp_model.FEASIBLE) and \
                    (st not in (cp_model.OPTIMAL, cp_model.FEASIBLE) or sv2_.ObjectiveValue() <= sv.ObjectiveValue()):
                sv, st = sv2_, st2_
            proved = st in (cp_model.OPTIMAL, cp_model.FEASIBLE) and \
                math.floor(sv.ObjectiveValue() / W_V) <= math.floor(known / W_V)
        print(f'   plan-finding workers: [{sv.StatusName(st)}] {secs:.0f}s (after {t_first:.0f}s)')
        solve_secs += secs
    # (the plane tie: the inner layers' MIRROR broken by the board. Every term prices two inner layers alike,
    # so a plan and its mirror -- each lane's In1 runs on In2 and back -- cost the same and the search returns either:
    # the zynq LVDS's loop re-solves flipped 18% of their lanes so, 24 of 33 at once, and a layer cut learned on one
    # layer was moot on the next round's plan. From the plan found, its crossings and changes held and nothing it
    # pays allowed to grow, the runs' layers chosen again by the PLANES they would split: a GND plane's dearer than a
    # power plane's, a layer with no plane free; between planes of one kind the one nearer F.Cu -- per step of run)
    if NL > 2 and st in (cp_model.OPTIMAL, cp_model.FEASIBLE) and not CROWD:
        sv = _plane_tie(ctx, m, sv, OBJ, t, chg, YL, M, entry, end, LAYN, KMAX, Q)
    return _finish(sv, st, proved, solve_secs)


def main():
    files = lambda var: [x for x in awx_settings.get(var, '').split(',') if x]
    out = sys.argv[1] if len(sys.argv) > 1 else '/dev/null'
    ctx, _cs = whole_ctx.plan()
    fine = 1
    J = solve(ctx, awx_settings.req('DEST'), files('CUTS'), files('HIST'), awx_settings.get('HINT') or None,
              soft_cuts=files('SOFT_CUTS'))
    if J is None and STATUS.get('none'):
        # (NO PLAN ON THIS GRID, PROVED: asked again on a finer one. Two crossings of a lane stand a step apart at least, on whatever layers, and a crossing with
        # its own layer's a whole number of steps: a lane over eighteen others in three pitches of the trunk had room for all of them and one step too few)
        fine = FINER
        ctx, _cs = whole_ctx.plan()
        print(f'   no plan on a grid of {GRID:.3f} mm: solved again on one {FINER} times finer')
        J = solve(ctx, awx_settings.req('DEST'), files('CUTS'), files('HIST'), awx_settings.get('HINT') or None, soft_cuts=files('SOFT_CUTS'), fine=fine)
    if J is None:
        # (SOLVE_CROWD=1, a round's first solve in whole_route: a model with NO plan is solved again as its CROWD
        # diagnosis, and the lanes it names, whose crossings the ends leave no room for, go to OUT.crowded.json: the
        # round's log reads it, and a round with no plan names them to the next fanout (whole_feedback --name). Zynq
        # LVDS round 1's TX_D4 and DATA_CLK, round 3's DATA_CLK)
        if awx_settings.get('SOLVE_CROWD') == '1' and STATUS.get('plan') is False and out.endswith('.json'):
            ctx, _cs = whole_ctx.plan()
            Jc = solve(ctx, awx_settings.req('DEST'), files('CUTS'), files('HIST'), None,
                       soft_cuts=files('SOFT_CUTS'), crowd=True, fine=fine)
            # ...and its RULES core (solve's check, rules=True): each lane with the rule families it could not hold --
            # a tooth's fixed layer ('toothlay') the round repairs there and then (whole_route.repair_layers)
            ctx, _cs = whole_ctx.plan()
            Jr = solve(ctx, awx_settings.req('DEST'), files('CUTS'), files('HIST'), None,
                       soft_cuts=files('SOFT_CUTS'), check=True, core=True, rules=True, fine=fine)
            rules_ = [list(r_) for r_ in (Jr or {}).get('rules') or []]
            if rules_:
                print(f'   rules core: {rules_}')
            # (...and what no rule of a lane's names: the lanes with no place for a change of layer on these ends, and
            # the crossings whose windows the check could not hold together -- a model with no plan and an empty rules
            # core said nothing of either, and its round's log named no cause)
            noch_, xcore_ = list((Jr or {}).get('nochange') or []), [list(c_) for c_ in (Jr or {}).get('core') or []]
            if noch_ or xcore_:
                print(f'   crossings core: {xcore_}; lanes with no place for a change of layer: {noch_}')
            if (Jc is not None and Jc.get('crowded')) or rules_:
                with open(out[:-len('.json')] + '.crowded.json', 'w') as fh_w_:
                    json.dump({'crowded': (Jc or {}).get('crowded') or [], 'rules': rules_}, fh_w_, indent=0)
            if rules_ and all(set(r_[1:]) == {'zigzag'} for r_ in rules_):
                # (NO RULE BUT A PAIR'S ZIGZAG STANDS IN THE WAY OF A PLAN: left to the geometry, as where two of its crossings' windows hold no turn between them.
                # Two arrays a millimetre and a half apart: the pair, crossed by four lanes one way and one the other, each on a layer of its own, runs
                # straight between its ends whatever they do, and was the one lane of the bus with no plan)
                pairs_ = sorted({r_[0] for r_ in rules_})
                print(f'   the zigzag of {", ".join(pairs_)} left to the geometry: solved again')
                ctx, _cs = whole_ctx.plan()
                J = solve(ctx, awx_settings.req('DEST'), files('CUTS'), files('HIST'), None, soft_cuts=files('SOFT_CUTS'), folds=pairs_, fine=fine)
        if J is None:
            sys.exit(1)
        if os.path.isfile(out[:-len('.json')] + '.crowded.json'):
            os.remove(out[:-len('.json')] + '.crowded.json')
    with open(out, 'w') as fh_w_:
        json.dump(J, fh_w_, indent=0)
    if STATUS.get('vals') is not None and out.endswith('.json'):
        with open(out[:-len('.json')] + '.vals.json', 'w') as fh_w_:
            json.dump(STATUS['vals'], fh_w_)


if __name__ == '__main__':
    main()
