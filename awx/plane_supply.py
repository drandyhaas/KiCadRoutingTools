"""plane_supply.py -- THE BUS STEP'S OWN SUPPLY TEST, ASKED OF A BOARD BEFORE IT IS ROUTED.

The bus step serves every ball of a poured net under its ball arrays with copper of its own -- a via on a place
beside the ball that stands on the net's pour, a strap along a row or a column to a ball of its net that has one, a
diagonal strap (hang) -- planned ONCE on the bare array (lattice_ends.prepare, then serve), before any lane is laid.
A poured ball that plan leaves without a via on its pour ships on no pour, or is cut off, whatever the lanes do.
This module asks that plan of a board whose pours are drawn and nothing routed -- the planes step's board -- at the
sizes the bus step will route at, and returns what it answers, ball by ball, and the places a via of the ball's net
can stand near it with the net whose pour lies over each. It is the step's own reading (the same Array, prepare and
serve the group's lattice runs), not a model of it: no lane is routed, no CP-SAT model is built.

`read(board, sizes)`; `python3 awx/plane_supply.py BOARD [--via-size V --via-drill D ...]` prints it."""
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

#: HOW A BALL IS SERVED, as the step's plan reads it. The first four are a ball dropped to its own pour; the rest are
#: not, each for the reason it names
SERVED = ('via', 'strap', 'hung', 'board')
#: (via: a via on a place beside it, or in its pad, on its net's pour; strap: a strap along a row or a column to a ball
#: of its net served so; hung: a diagonal strap to one; board: copper the board already carries joins it)
#: off pour: every place a via of its net can stand beside its group stands on no pour of its net -- the step takes it
#: for a signal's ball, a via for a track to reach; no place: the bare array gives its group no via place at all --
#: the step sends it out on a lane of its own; cut off: its group has places, but the plan gives none of them a via
#: (another via too near each)
NOT_SERVED = ('off pour', 'no place', 'cut off')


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
    """`run_rules` as the lattice reads its rules (lattice_group: the run's AWX_RULES, name=value)"""
    import rules as _rules
    return {k: float(v) for k, v in (kv.split('=') for kv in _rules.as_setting(run_rules).split()) if v != 'none'}


def _centre(fp):
    xs, ys = [p.global_x for p in fp.pads], [p.global_y for p in fp.pads]
    return ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)


def read(board, sizes, buses=None, log=None):
    """WHAT THE BUS STEP'S SUPPLY PLAN ANSWERS on `board` -- its pours drawn, nothing routed -- at the step's `sizes`
    (route_bus.SIZE_ARGS: what the chain passes it). Each group of buses (step_groups: the step's own, or of `buses`)
    at its own sizes (route_bus.region_sizes, as _route_buses takes them), each ball array of the group prepared as
    the group's lattice prepares it (lattice_group._solve: the tie vias' sites stood in on a destination array, the
    bus nets' balls its lanes') and its supply planned on the bare array (lattice_ends.serve).
    {'arrays': {ref: {'pitch', 'rules': the sizes it was read at, 'secs', 'said': what prepare printed, 'balls':
    {pad number: {'net', 'how' (SERVED or NOT_SERVED), 'via': (x, y) of the via that serves it or None, 'on': the
    ball a strap or a hang reaches, 'places': [(x, y, kind, stands, {layer: the net whose pour fills there})]}}}},
    'secs'} -- every ball of a net with a pour on the board. A place is one of the ball's own (kind 'site' beside it,
    'edge' straight off an outer ball, 'pad' in its pad) or, for a ball not served, one of the nearest on the
    lattice's ring outside the balls ('ring'); `stands`: a via of its net may stand there (the step's own test), and
    the layers are those its net pours on."""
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
    # (the rules the caller's process had, put back after: a group's are installed in the modules it reads, as the
    # step's own process installs its run's)
    had, had_active = _rules.ACTIVE, _rules.active()
    try:
        for refs, names in groups:
            with contextlib.redirect_stdout(io.StringIO()):
                gs = rb.region_sizes(board, pcb, refs, sizes, log=lambda *a, **k: None)
                run_rules = rb.resolve_rules(board, log=lambda *a, **k: None, **rb.step_sizes(gs))
            rules = _rules_dict(run_rules)
            with rb.step_policy(run_rules, settings={'ROUTE_LAYERS': ','.join(layers)}):
                _rules.install(run_rules)
                for ref in refs:
                    if ref in out['arrays'] or ref not in pcb.footprints or not rb.is_array(pcb.footprints[ref]):
                        continue
                    t1 = time.time()
                    said = io.StringIO()
                    with contextlib.redirect_stdout(said):
                        got = _array(pcb, ref, refs, names, layers, rules)
                    got.update(rules={k: rules[k] for k in ('clearance', 'fan_track', 'via_size', 'via_drill')},
                               secs=round(time.time() - t1, 2), said=said.getvalue().splitlines())
                    out['arrays'][ref] = got
                    say(f'  {ref}: {summary_line(got, pcb)} ({got["secs"]} s)')
    finally:
        _rules.install(had_active)
        _rules.ACTIVE = had
    out['secs'] = round(time.time() - t0, 2)
    return out


def _array(pcb, ref, refs, names, layers, rules):
    """one array's reading (read): prepared and planned as the group's lattice prepares and plans it"""
    import copy
    import lattice_array as RE
    import lattice_ends as FL
    import joint_escape as je
    import fanout_from_plan as ffp
    from coherent_nets import by_key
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
    from obstacle_map import point_in_polygon

    def owner(L, q, net):
        """the net whose pour fills at q on layer L, as on_own_plane reads it: the highest priority outline there --
        its own where no other net's fills before it"""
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
    item_of = {b: it for it, (grp, _t) in R.groups.items() for b in grp}
    no_place = set(R.unserved0)

    def served_on(b, seen=()):
        """ball b's copper ends at a via on its pour: its own (its group's place on its pour, plane_need), a strap to a
        ball whose does, or a hang on one"""
        if b in seen:
            return False
        if b in R.hung:
            return served_on(R.hung[b], seen + (b,))
        if b not in own or b not in R.plane_need:
            return False
        t = own[b]
        return R.is_site(b, t) or served_on(t, seen + (b,))
    balls = {}
    for b, p in sorted(num.items()):
        net = p.net_id
        if not net or net not in plane_nets or (b not in R.sup and b not in R.hung and p.pad_number not in R.served):
            continue
        rec = {'net': name.get(net), 'via': None, 'on': None}
        t = own.get(b)
        if p.pad_number in R.served:
            rec['how'] = 'board'
        elif b in R.hung:
            rec['how'], rec['on'] = ('hung' if served_on(b) else 'cut off'), num[R.hung[b]].pad_number
        elif item_of.get(b) in no_place:
            rec['how'] = 'no place'
        elif b not in R.plane_need:
            rec['how'] = 'off pour'
            rec['via'] = R.xy(t) if t is not None and R.is_site(b, t) else None
        elif t is None or not served_on(b):
            rec['how'] = 'cut off'
        elif R.is_site(b, t):
            rec['how'], rec['via'] = 'via', R.xy(t)
        else:
            rec['how'], rec['on'] = 'strap', num[t].pad_number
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


def summary_line(got, pcb=None):
    """one array's reading in a line: how its poured balls are served, and those that are not"""
    c = collections.Counter(r['how'] for r in got['balls'].values())
    bad = [f'{k} ({r["net"]}, {r["how"]})' for k, r in sorted(got['balls'].items()) if r['how'] in NOT_SERVED]
    return (f'{sum(c[k] for k in SERVED)} of {len(got["balls"])} poured balls served ('
            + ', '.join(f'{c[k]} {k}' for k in SERVED + NOT_SERVED if c[k]) + ')'
            + (': not ' + ', '.join(bad) if bad else ''))


def main():
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board')
    for a in ('clearance', 'clearance-ceiling', 'track-width', 'fanout-track-width', 'via-size', 'via-drill'):
        ap.add_argument('--' + a, type=float)
    ap.add_argument('--bus', action='append', help='SRC:DEST, as route_bus.py takes it; default the step\'s plan')
    ap.add_argument('--json-out')
    args = ap.parse_args()
    sizes = {k: v for k, v in vars(args).items() if k not in ('board', 'json_out', 'bus') and v is not None}
    got = read(args.board, sizes, [tuple(b.split(':', 1)) for b in args.bus] if args.bus else None, log=print)
    print(f'plane_supply: {got["secs"]} s')
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(got, f, indent=1)


if __name__ == '__main__':
    main()
