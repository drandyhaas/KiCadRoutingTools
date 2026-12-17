"""plane_supply.py -- THE BUS STEP'S OWN SUPPLY TEST, ASKED OF A BOARD BEFORE IT IS ROUTED.

The bus step serves every ball of a poured net under its ball arrays with copper of its own -- a via on a place
beside the ball that stands on the net's pour, a strap along a row or a column to a ball of its net that has one, a
diagonal strap (hang) -- planned ONCE on the bare array (lattice_ends.prepare, then serve), before any lane is laid.
A poured ball that plan leaves without a via on its pour ships on no pour, or is cut off, whatever the lanes do.
This module asks that plan of a board whose pours are drawn and nothing routed -- the planes step's board -- at the
sizes the bus step will route at and at each rung of its escalation below them, and returns what it answers, ball
by ball, and the places a via of the ball's net can stand near it with the net whose pour lies over each. It is the
step's own reading (the same Array, prepare and serve the group's lattice runs), not a model of it: no lane is
routed, no CP-SAT model is built.

`read(board, sizes)`; `python3 awx/plane_supply.py BOARD [--via-size V --via-drill D ...]` prints it. It installs
the step's rules and escalation policy as the step's own process does: a caller that routes afterwards runs it in a
process of its own (autoroute does). `tally` and `seed_places` read its answer; they import nothing of the step's."""
KRT_TOOL = {'scope': [], 'kind': 'instrument'}   # #937: a research tool (awx), catalogued, shown at no door; it reads a board and writes none
import collections
import contextlib
import io
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

#: HOW A BALL IS SERVED, as the step's plan reads it: its planned copper ends at a via place that stands on its
#: net's pour (lattice_ends.prepare's on_plane, the step's own gate) -- a via beside it or in its pad (via); a strap
#: along a row or a column to a ball so served (strap); a diagonal strap to one (hung); a lane of its own out of the
#: array to such a place (lane); its drop -- a way on the pads' layer to a via of its net on its pour, inside the
#: array or at its edge, for a ball the bare array leaves no via place -- where the drop is laid, or where it is sure
#: to be: its net's rule width wider than the room two neighbouring balls leave, and a ball on every side of it, so
#: every way out of it breaks the rule (drop); or the board's own copper already joins it (board)
SERVED = ('via', 'strap', 'hung', 'lane', 'drop', 'board')
#: ...AND WHY ONE IS NOT: off pour -- its copper ends at a via place, or its group's every place stands, off its net's
#: pour (the step takes it for a signal's ball, a via for a track to reach); no place -- the bare array gives its
#: group no via place at all (the step sends it out on a lane of its own, which ends at no place on its pour); cut off
#: -- its group has places on its pour, but the plan gives the ball none (another via too near each); drop planned --
#: the bare array gives it no via place and prepare plans its drop, which the step lays only where the ball's own
#: lane, as drawn, breaks a rule: a plan, not a promise, so not counted served (no pour gives such a ball a place)
NOT_SERVED = ('off pour', 'no place', 'cut off', 'drop planned')


def step_groups(pcb, board, sizes, buses=None):
    """THE BUS STEP'S GROUPS on `pcb` (`board` parsed) at `sizes` -- route_bus._route_buses' own: the buses of
    route_bus.bus_plan (or `buses` [(source, destination)], as the step's --bus names them), each source's buses one
    group. [(the group's parts, its source first; {part: the bus nets' names on it})]"""
    import route_bus as rb
    if buses is None:
        with contextlib.redirect_stdout(io.StringIO()):
            plan = rb.bus_plan(pcb, rb.resolve_rules(board, log=lambda *a, **k: None, **rb.step_sizes(sizes)))
        buses = [(b['src'], b['dest']) for b in plan['buses']]
    with rb.step_policy():
        import make_bench as mb
    groups = collections.OrderedDict()
    for s, dest in buses:
        g = groups.setdefault(s, collections.OrderedDict({s: set()}))
        for d in dest.split('+'):
            names = set(mb.pair_nets(pcb, s, d))
            g[s] |= names
            g.setdefault(d, set()).update(names)
    return [(list(g), dict(g)) for g in groups.values()]


def _rules_dict(run_rules):
    """`run_rules` as the lattice reads its rules (lattice_group: the run's AWX_RULES, name=value -- its numbers; the
    table of pair clearances, `pairs`, a file the installed rules carry, is no number of it)"""
    import rules as _rules
    return {k: float(v) for k, v in (kv.split('=', 1) for kv in _rules.as_setting(run_rules).split())
            if k != 'pairs' and v != 'none'}


def _centre(fp):
    xs, ys = [p.global_x for p in fp.pads], [p.global_y for p in fp.pads]
    return ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)


def read(board, sizes, buses=None, log=None):
    """WHAT THE BUS STEP'S SUPPLY PLAN ANSWERS on `board` -- its pours drawn, nothing routed -- at the step's `sizes`
    (route_bus.SIZE_ARGS: what the chain passes it) and at each rung of its escalation below them. Each group of
    buses (step_groups: the step's own, or of `buses`) at its own sizes (route_bus.region_sizes) and its own ladder
    (route_bus._ladder), each ball array of the group prepared as the group's lattice prepares it (lattice_group._solve:
    the tie vias' sites stood in on a destination array, the bus nets' balls its lanes') and its supply planned on the
    bare array (lattice_ends.serve).
    {'arrays': {ref: {'pitch', 'ladder': [one reading a rung, the step's sizes first: {'rung', 'rules', 'secs',
    'said': what prepare printed, 'balls': {pad number: {'net', 'xy', 'how' (SERVED or NOT_SERVED), 'end': (x, y) where its
    planned copper ends at a via place, or None, and 'end_by' the nets whose pour fills there, as a place's are; 'on':
    the ball a strap or a hang reaches, 'places': [(x, y, kind,
    stands, {layer: the net whose pour fills there})]}}}]}}, 'secs'} -- every ball of a net with a pour on the board. A
    place is one of the ball's own (kind 'site' beside it, 'edge' straight off an outer ball, 'pad' in its pad) or, for a
    ball not served, one of the nearest on the lattice's ring outside the balls ('ring'); `stands`: a via of its net may
    stand there (the step's own test); the layers are those its net pours on (None: no pour, or a keep-out)."""
    import route_bus as rb
    import rules as _rules
    import awx_settings
    from kicad_parser import parse_kicad_pcb
    say = log or (lambda *a: None)
    t0 = time.time()
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    groups = step_groups(pcb, board, sizes, buses)
    layers = (awx_settings.get('ROUTE_LAYERS') or rb.all_layers(pcb)).split(',')
    out = {'arrays': {}}
    # (the rules the caller's process had, put back after: each rung's are installed in the modules it reads, as the
    # step's own process installs its run's)
    had, had_active = _rules.ACTIVE, _rules.active()
    try:
        for refs, names in groups:
            with contextlib.redirect_stdout(io.StringIO()):
                gs = rb.region_sizes(board, pcb, refs, sizes, log=lambda *a, **k: None)
                run_rules, _policy, rungs = rb._ladder(board, gs)
            for k, r_ in enumerate([run_rules] + list(rungs)):
                rules = _rules_dict(r_)
                with rb.step_policy(r_, settings={'ROUTE_LAYERS': ','.join(layers)}):
                    _rules.install(r_)
                    for ref in refs:
                        if ref not in pcb.footprints or not rb.is_array(pcb.footprints[ref]):
                            continue
                        lad = out['arrays'].setdefault(ref, {'ladder': []})['ladder']
                        if len(lad) > k:
                            continue                # (an array of an earlier group)
                        t1 = time.time()
                        said = io.StringIO()
                        with contextlib.redirect_stdout(said):
                            got = _array(pcb, ref, refs, names, layers, rules)
                        out['arrays'][ref]['pitch'] = got.pop('pitch')
                        got.update(rung=k, rules={q: rules[q] for q in ('clearance', 'fan_track', 'via_size', 'via_drill')},
                                   secs=round(time.time() - t1, 2), said=said.getvalue().splitlines())
                        lad.append(got)
                        say(f'  {ref}, rung {k} (via {rules["via_size"]:g}/{rules["via_drill"]:g}): '
                            f'{summary_line(got)} ({got["secs"]} s)')
    finally:
        _rules.install(had_active)
        _rules.ACTIVE = had
    out['secs'] = round(time.time() - t0, 2)
    return out


def _array(pcb, ref, refs, names, layers, rules):
    """one array's reading at one rung (read): prepared and planned as the group's lattice prepares and plans it"""
    import copy
    import lattice_array as RE
    import lattice_ends as FL
    import joint_escape as je
    import fanout_from_plan as ffp
    from coherent_nets import by_key
    from obstacle_map import point_in_polygon
    fp = pcb.footprints[ref]
    src = refs[0]
    # (THE TIE VIAS' SITES on a destination array, stood in as its nets' vias -- lattice_group._solve: a bus net's ball
    # with a pad of its own net under it is tied by a via at the ball)
    B = pcb
    if ref != src and names.get(ref):
        byk = by_key(pcb)
        nms = [k for k, (_i, n) in byk.items() if n.name in names[ref]]
        dpad = {k: next((p for p in byk[k][1].pads if p.component_ref == ref), None) for k in nms}
        stand = ffp.tie_stand_ins(pcb, nms, byk, dpad)
        if stand:
            B = copy.copy(pcb)
            B.vias = list(pcb.vias) + stand
    # (the place it faces, as the lattice signs its ring: a source the middle of its destinations, a destination its
    # source -- the supply plan reads none of it)
    others = [pcb.footprints[r] for r in refs if r != ref and r in pcb.footprints]
    oc = _centre(pcb.footprints[src]) if ref != src else (
        tuple(sum(c) / len(others) for c in zip(*[_centre(f) for f in others])) if others else _centre(fp))
    R = RE.Array(B, ref, layers, rules, oc)
    R.far_keep = frozenset()
    bus_pads = {(ref, p.pad_number) for p in fp.pads if p.net_name in names.get(ref, ())}
    plane_nets = {z.net_id for z in (B.zones or ()) if z.net_id}
    FL.prepare(R, B, layers, rules, bus_pads, plane_nets, 1.0)
    _vnet, own, _left = FL.serve(R)
    regions = je.zone_regions(B)
    poured = collections.defaultdict(set)
    for L, zs in regions.items():
        for n, _pr, _poly in zs:
            poured[n].add(L)

    def owner(L, q, net):
        """the net whose pour fills at q on layer L, as on_own_plane reads it: the highest priority outline there --
        its own where no other net's fills before it; None where none, or a keep-out forbids a pour"""
        best = None
        for n, pr, poly in regions.get(L, ()):
            if point_in_polygon(q[0], q[1], poly):
                if best is None or pr > best[1] or (pr == best[1] and n == net):
                    best = (n, pr)
        return None if best is None or best[0] < 0 else best[0]
    name = {i: n.name for i, n in pcb.nets.items()}

    def place(s, kind, net):
        q = R.xy(s)
        return (round(q[0], 4), round(q[1], 4), kind, bool(R.valid(s, net)),
                {L: name.get(owner(L, q, net)) for L in sorted(poured[net])})
    m = R.m
    ring = [(i, j) for i in range(R.ni) for j in range(R.nj)
            if i < 2 * m or j < 2 * m or i > R.ni - 1 - 2 * m or j > R.nj - 1 - 2 * m]
    num = {R.ball[p.pad_number]: p for p in R.pads}
    hung = R.hung                       # (prepare's diagonal straps: {ball: the ball it hangs on})
    # (prepare's drops: {ball: its plan}, each to a via on its pour -- and, where no place on its pour can be reached,
    # the nearest place a via of its net can stand, off its pour. Read off the BARE prepared array: there a drop is
    # planned and none of it laid (the bus step lays it on its lanes as laid), so its balls stay in R.sup and serve()
    # still leaves them unserved; each such ball is counted here once, as its drop serves it)
    drops = {b: R.drop_plans[k] for b, k in R.dropped.items()}
    drop_off = R.drop_off
    import pour_join as pj
    balls_at = set(R.ball.values())
    pad_at = {R.ball[p.pad_number]: p for p in R.pads}

    def drop_sure(b, net):
        """ball b's planned drop is sure to be laid: laid already (R.drop_laid), or every way out of b breaks its rule
        -- the width the step draws its net at (lattice_ends.strap_width, the board's rules where the step reads them)
        wider than the room two neighbouring balls leave (pour_join.neck), and a ball at each of the eight places
        round b, so that any way out runs between two of them"""
        if b in (R.drop_laid or ()):
            return True
        if FL.strap_width(B, net, rules) <= pj.neck(R, pad_at[b], rules) + 1e-9:
            return False
        return all((b[0] + di, b[1] + dj) in balls_at for di in (-2, 0, 2) for dj in (-2, 0, 2) if di or dj)
    item_of = {b: it for it, (grp, _t) in R.groups.items() for b in grp}
    no_place = set(R.unserved0)

    def end_of(b, seen=()):
        """where ball b's planned copper ends: the via place its own, its strap's or its hang's chain reaches -- None
        where the plan gives it none"""
        if b in seen:
            return None
        if b in hung:
            return end_of(hung[b], seen + (b,))
        t = own.get(b)
        if t is None:
            return None
        if t != b and t in num:
            return end_of(t, seen + (b,))
        return t
    balls = {}
    for b, p in sorted(num.items()):
        net = p.net_id
        if not net or net not in plane_nets or (b not in R.sup and b not in hung and b not in drops
                                                 and b not in drop_off and p.pad_number not in R.served):
            continue
        rec = {'net': name.get(net), 'xy': (round(p.global_x, 4), round(p.global_y, 4)), 'end': None, 'on': None}
        t = drops[b]['via'] if b in drops else drop_off[b]['via'] if b in drop_off else end_of(b)
        if t is not None:
            rec['end'] = tuple(round(v, 4) for v in R.xy(t))
            rec['end_by'] = place(t, 'end', net)[4]
        if b in hung:
            rec['on'] = num[hung[b]].pad_number
        elif own.get(b) is not None and own[b] != b and own[b] in num:
            rec['on'] = num[own[b]].pad_number
        if p.pad_number in R.served:
            rec['how'] = 'board'
        elif b in drops:
            rec['how'] = 'drop' if drop_sure(b, net) else 'drop planned'
        elif b in drop_off:
            rec['how'] = 'off pour'             # (its drop's nearest place stands off its pour: a pour's to serve)
            rec['drop_off'] = True
        elif t is not None and R.on_plane(t, net):
            rec['how'] = ('hung' if b in hung else 'strap' if rec['on'] else
                          'via' if t == b or R.is_site(b, t) else 'lane')
        elif t is not None or b not in R.plane_need and item_of.get(b) not in no_place:
            rec['how'] = 'off pour'
        elif item_of.get(b) in no_place and b not in hung:
            rec['how'] = 'no place'
        else:
            rec['how'] = 'cut off'
        kinds = [(s, 'site') for s in FL.sites_of(R, b)[:4]] + [(s, 'edge') for s in FL.sites_of(R, b)[4:]] \
            + ([(b, 'pad')] if b in R.inpad else [])
        rec['places'] = [place(s, k, net) for s, k in kinds]
        if rec['how'] in NOT_SERVED:
            # (...and the nearest places on the lattice's ring outside the balls where a via of its net stands: as far
            # as the ball is deep in the array and a pitch more)
            bx, by = R.xy(b)
            x0, y0 = R.xy((2 * m, 2 * m))
            x1, y1 = R.xy((R.ni - 1 - 2 * m, R.nj - 1 - 2 * m))
            reach = min(bx - x0, x1 - bx, by - y0, y1 - by) + 2 * R.pt
            near = sorted((math.hypot(R.xy(s)[0] - bx, R.xy(s)[1] - by), s) for s in ring if R.valid(s, net))
            rec['places'] += [place(s, 'ring', net) for d, s in near if d <= reach][:8]
        balls[p.pad_number] = rec
    return {'pitch': R.pt, 'balls': balls}


def summary_line(got):
    """one array's reading at one rung in a line: how its poured balls are served, and those that are not"""
    c = collections.Counter(r['how'] for r in got['balls'].values())
    bad = [f'{k} ({r["net"]}, {r["how"]})' for k, r in sorted(got['balls'].items()) if r['how'] in NOT_SERVED]
    return (f'{sum(c[k] for k in SERVED)} of {len(got["balls"])} poured balls served ('
            + ', '.join(f'{c[k]} {k}' for k in SERVED + NOT_SERVED if c[k]) + ')'
            + (': not ' + ', '.join(bad) if bad else ''))


def rungs_of(got):
    """how many rungs `got` (read's) was read at: its longest array's ladder"""
    return max((len(a['ladder']) for a in got['arrays'].values()), default=0)


def at_rung(got, k):
    """{'REF.PAD': ball record} of every array at rung k -- an array whose ladder is shorter at its last rung"""
    return {f'{ref}.{n}': r for ref, a in got['arrays'].items() if a['ladder']
            for n, r in a['ladder'][min(k, len(a['ladder']) - 1)]['balls'].items()}


def _own_on(r):
    """ball record r's own places a via of its net stands on, on its net's pour"""
    return [(x, y) for x, y, kind, st, by in r['places'] if kind != 'ring' and st and r['net'] in by.values()]


def tally(got, nets):
    """THE STEP'S ANSWER AS A COUNT, for the balls of `nets` (names): per rung, the step's sizes first, (served, balls,
    places -- each served ball's own places a via stands on on its pour, summed --, [('REF.PAD', net, how)] not
    served)"""
    out = []
    for k in range(rungs_of(got)):
        bs = {key: r for key, r in at_rung(got, k).items() if r['net'] in nets}
        ok = [r for r in bs.values() if r['how'] in SERVED]
        out.append((len(ok), len(bs), sum(len(_own_on(r)) for r in ok),
                    sorted((key, r['net'], r['how']) for key, r in bs.items() if r['how'] not in SERVED)))
    return out


def seed_places(got, nets, tried=()):
    """WHERE A POUR WOULD SERVE A BALL THE STEP LEAVES OFF IT: for each ball of `nets` the step's plan does not serve at
    some rung (the step's sizes first), its first place that is
    - the place its planned copper ends at (an off-pour ball's via, a strap's or a hang's, a lane of its own's end),
      else a place of its own beside it that a via of its net stands on;
    - off its net's pour on a layer its net pours on, where ANOTHER net's pour fills (the net to give way there; never
      a keep-out, never no pour);
    - no other net's ball's planned via, and not the last of a ball's own places on its pour that a via stands on;
    - not in `tried` ({(net, x, y)}).
    A ball cut off by its neighbours' vias is not a pour's to serve; nor is a ball the array gives no place whose
    lane's end the step does not plan: the end it plans is the place a pour would serve it at; nor a ball whose drop
    is planned (its drop's via is on its pour already: the place it lacks is beside it). {'REF.PAD': (net,
    layer, (x, y), the net that gives way)} -- and {'REF.PAD': why no place} of the rest, the reason at the first rung
    it is not served"""
    seeds, left = {}, {}
    for k in range(rungs_of(got)):
        bs = at_rung(got, k)
        taken_by = {tuple(r['end']): r['net'] for r in bs.values() if r['how'] in SERVED and r['end']}
        last = collections.Counter()
        for r in bs.values():
            if r['how'] in SERVED:
                on = _own_on(r)
                if len(on) == 1:
                    last[on[0]] += 1
        for key, r in sorted(bs.items()):
            if r['net'] not in nets or r['how'] in SERVED or key in seeds or key in left:
                continue
            at = f' (at rung {k} of the step\'s escalation)' if k else ''
            if r['how'] == 'cut off':
                left[key] = 'cut off by via spacing' + at
                continue
            if r['how'] == 'drop planned':
                left[key] = ('a drop to a via on its pour planned, laid only if its own lane breaks a rule -- no pour '
                             'gives it a via place') + at
                continue
            got_ = None
            why = 'no admissible place'
            cand = ([(r['end'][0], r['end'][1], 'end', True, r.get('end_by') or {})] if r['end'] else []) \
                + [q for q in r['places'] if q[2] != 'ring']
            for x, y, kind, st, by in cand:
                if not st or r['net'] in by.values():
                    continue
                if (r['net'], x, y) in tried:
                    why = 'its places tried'
                    continue
                if taken_by.get((x, y), r['net']) != r['net'] or last[(x, y)]:
                    continue
                layer, giver = next(((L, n) for L, n in sorted(by.items()) if n), (None, None))
                if layer is None:
                    continue
                got_ = (r['net'], layer, (x, y), giver)
                break
            if got_:
                seeds[key] = got_
                continue
            if r['how'] == 'no place' and not r['end']:
                ring = any(q[2] == 'ring' and q[3] and r['net'] in q[4].values() for q in r['places'])
                why = ('the step plans no end for its lane of its own'
                       + (' (a place on its pour stands on the ring)' if ring else
                          ' (no place on its pour stands on the ring)'))
            left[key] = f'{r["how"]}, {why}' + at
    return seeds, left


def main():
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board')
    for a in ('clearance', 'clearance-ceiling', 'track-width', 'fanout-track-width', 'via-size', 'via-drill'):
        ap.add_argument('--' + a, type=float)
    ap.add_argument('--escalation', help='the step\'s --escalation, as route_bus.py takes it')
    ap.add_argument('--bus', action='append', help='SRC:DEST, as route_bus.py takes it; default the step\'s plan')
    ap.add_argument('--json-out')
    args = ap.parse_args()
    if args.escalation:
        import route_bus as rb
        os.environ[rb.ESCALATION_SETTING] = args.escalation
    sizes = {k: v for k, v in vars(args).items() if k not in ('board', 'json_out', 'bus', 'escalation') and v is not None}
    got = read(args.board, sizes, [tuple(b.split(':', 1)) for b in args.bus] if args.bus else None, log=print)
    print(f'plane_supply: {got["secs"]} s')
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(got, f, indent=1)


if __name__ == '__main__':
    main()
