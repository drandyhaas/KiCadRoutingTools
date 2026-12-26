"""ends_findings.py -- the findings of the whole route's audits AT A BUS'S ENDS, asked by its loop (whole_route.loop):
ends_findings.py --own SIDECAR.plan.json HOT.json -- each finding at the ends with the lanes it names that END there,
one line `OWN [{"xy": [x, y] (the plan's frame, as HOT has it), "kind", "lanes", "own"}, ..]`: which of two lanes found
short of their pitch ends there and which passes.
ends_findings.py --now SIDECAR.plan.json HOT.json -- exit 0 (and name them) when a finding at the ends is one no solve
moves: a pitch or a static clearance there comes of where the ends stand (a dive there is the solve's: its via cut
moves it; a fold, the crossings the solve put round it) -- the loop stops at once, before paying a solve. Only where
EVERY lane the finding names is at its OWN end there (near_own): a lane that only passes in front of that face, on
its way to a berth on another face or another part, is the solve's to move -- off that layer, the loop's layer cut.
ends_findings.py --repeat SIDECAR.plan.json HOT_BEFORE.json HOT_NOW.json -- exit 0 (and name them) when a finding at
the ends -- its kind, its lanes, its end -- stands in both rounds' audits: the solve had its round and did not move it,
and only the ends can (the loop stops there) -- but not while the round has a finding of the solve's own that the
round before had not: the solve answers that first.

A finding (whole_gate --hot: its place, its kind, the lanes it names) is AT an array's ends -- the teeth or the berths --
where their own copper is: beside a side face, within the width that face's lanes stack to (its ends' count, a lane
pitch each, and two more); in front of a face, within its face band (a change's room, as whole_solve keeps clear) and a
lane pitch. One out between the arrays is the solve's.

The findings are in the PLAN's frame -- a board of pair chirality -1 turned over (braid.setup) -- and the sidecar's
ends in the board's: a finding is turned back before it is placed (y -> 2 CY - y about the board's mirror axis, read
from the board beside the sidecar). A lane is named as the solve names it: a pair by its base (pairs.pair_names),
never by a leg."""
KRT_TOOL = {'scope': [], 'kind': 'instrument'}   # #937: a research tool (awx), catalogued, shown at no door

import json
import os
import sys

import braid as bd
import ends_near
import pairs as _pairs


ASK = sys.argv[1] if len(sys.argv) > 1 else ''
if ASK not in ('--own', '--now', '--repeat') or len(sys.argv) != (5 if ASK == '--repeat' else 4):
    print('usage: ends_findings.py --own|--now SIDECAR.plan.json HOT.json | --repeat SIDECAR.plan.json HOT_BEFORE.json HOT_NOW.json')
    sys.exit(0 if ASK == '--help' else 2)
sidecar, before, hot = sys.argv[2], sys.argv[3] if ASK == '--repeat' else None, sys.argv[-1]
S = json.load(open(sidecar))
ends = dict(S['ends'])
# the lanes: a pair one lane
PAIRS = _pairs.pair_names(list(ends))
LANE = {leg: base for base, pr in PAIRS.items() for leg in pr}
CY = None
if int(S.get('chi', 1)) < 0:
    from kicad_parser import parse_kicad_pcb
    from bga_fanout.flip_frame import mirror_axis
    CY = mirror_axis(parse_kicad_pcb(sidecar[:-len('.plan.json')] + '.kicad_pcb'))


def board_xy(x, y):
    """a finding's point (the plan's frame) in the board's"""
    return (x, 2.0 * CY - y) if CY is not None else (x, y)


def legs_of(lane):
    """the sidecar's nets of a lane: itself, or a pair's two legs"""
    if lane in PAIRS:
        return [n for n in PAIRS[lane] if n in ends]
    return [lane] if lane in ends else []


def lanes_named(names):
    """the lanes a finding names (a leg read as its pair), in order, each once"""
    return list(dict.fromkeys(ln for ln in (LANE.get(n, n) for n in names) if legs_of(ln)))


# (at the ends: ends_near's one test, the ends' repair's too -- whole_route.repair_ends)
# (a run to several parts, one source and several ends -- the sidecar's dest_of, fanout_from_plan: the berths' box of
# each part, which the ends near one of them are at; one box round them all would span the gap between the parts)
BOXES = ends_near.boxes(ends, S.get('dest_of') or {})
FRONT = 2 * bd.VIA_NEED + bd.LANE_MIN           # in front of a face: its band (whole_solve FACE_ROOM) and a lane pitch


def near(k, x, y):
    """is (x, y) at array k's ends: beside a side face within its stack, else in front within the band (of the box
    of its ends nearest it)"""
    return ends_near.near(ends, BOXES, k, x, y, FRONT, bd.LANE_MIN)


DIRK = {0: dict(S.get('tooth_dir') or {}), 1: dict(S.get('stub_dir') or {})}   # each net's end's escape direction:
#                                                                                 its FACE (none given: every end one
#                                                                                 face, near_own then near's own test)
_FACE_BOXES = {}


def near_own(lane, k, x, y):
    """is (x, y) at lane's OWN end k: at the ends of its face -- the ends k leaving the array the way its own does --
    as `near` tests the array's (ends_near). Near the array's ends alone, a lane passing in front of one face on its
    way to a berth on another was named at that berth, 12 mm from the finding"""
    lg = legs_of(lane)
    f = tuple(DIRK[k].get(lg[0]) or ()) if lg else ()
    if (k, f) not in _FACE_BOXES:
        sub = {n: e for n, e in ends.items() if tuple(DIRK[k].get(n) or ()) == f}
        _FACE_BOXES[(k, f)] = (sub, ends_near.boxes(sub, S.get('dest_of') or {}) if sub else None)
    sub, bxs = _FACE_BOXES[(k, f)]
    return bool(sub) and ends_near.near(sub, bxs, k, x, y, FRONT, bd.LANE_MIN)


def all_own(lanes, k, x, y):
    """is the finding at (x, y), near the ends k, the ENDS' own: every lane it names at its OWN end there. One of
    whose lanes only passes -- its own end on another face, or another part -- is the solve's: that lane can leave
    the layer there, and no other place for the end it passes answers it. Read at the array's ends alone, a lane to
    a part's far side squeezed past the last berth of its near side on that berth's layer was "at the berths": the
    loop stopped on it with nothing asked of the solve, and the berth's lane shipped open"""
    return bool(lanes) and near(k, x, y) and all(near_own(ln, k, x, y) for ln in lanes)


def at_ends(fn):
    """the findings of a hot file at the ends -- every lane they name at its own end there: {(kind, lanes, end)}"""
    got = set()
    for x, y, kind, *rest in json.load(open(fn)).get('hot', []):
        x, y = board_xy(x, y)
        lanes = tuple(sorted(lanes_named(rest[0] if rest else [])))
        for k in (0, 1):
            if all_own(lanes, k, x, y):
                got.add((kind, lanes, k))
    return got


def solves(fn):
    """the findings of a hot file that are the solve's to move, {(kind, lanes)}: all but a pitch or a static
    clearance at the ends"""
    got = set()
    for x, y, kind, *rest in json.load(open(fn)).get('hot', []):
        x, y = board_xy(x, y)
        lanes = tuple(sorted(lanes_named(rest[0] if rest else [])))
        if not (kind in ('PITCH', 'STATIC') and any(all_own(lanes, k, x, y) for k in (0, 1))):
            got.add((kind, lanes))
    return got


if ASK == '--own':
    rows = []
    for x0, y0, kind, *rest in json.load(open(hot)).get('hot', []):
        x, y = board_xy(x0, y0)
        lanes = lanes_named(rest[0] if rest else [])
        ks = [k for k in (0, 1) if near(k, x, y)]
        if lanes and ks:
            rows.append({'xy': [x0, y0], 'kind': kind, 'lanes': lanes,
                         'own': sorted({ln for k in ks for ln in lanes if near_own(ln, k, x, y)})})
    print('OWN ' + json.dumps(rows))
    sys.exit(0)
if ASK == '--now':
    fanouts = sorted(f for f in at_ends(hot) if f[0] in ('PITCH', 'STATIC'))
    # (...and NOT while the round has a pitch or a static clearance that IS the solve's -- two lanes out between
    # the arrays, or one passing another's end: the solve has not been asked about it yet, and the round it is owed
    # may be the one that lays the lane. Stopped at once for two pairs of berths the fanout must part, a round whose
    # third finding was a lane crossing another's approach on its layer never went back to the solve; the pairs
    # were laid all the same, and the crossed lane shipped open)
    theirs = sorted(f for f in solves(hot) if f[0] in ('PITCH', 'STATIC')) if fanouts else []
    if theirs:
        print(f'  {len(fanouts)} finding(s) at the ends, and {len(theirs)} of the solve\'s own -- the solve\'s first: '
              + ', '.join(f'{kind} {"/".join(lanes)}' for kind, lanes in theirs))
        sys.exit(1)
    for kind, lanes, k in fanouts:
        print(f'  {kind} {"/".join(lanes)} at the {"teeth" if k == 0 else "berths"}')
    sys.exit(0 if fanouts else 1)
if ASK == '--repeat':
    both = at_ends(before) & at_ends(hot)
    # ...and NOT while the round has a finding of the SOLVE's that the round before had not (a dive anywhere, anything
    # out between the arrays): the solve is still answering what its rounds turn up, and the finding at the ends
    # stands beside that, not in place of it. Stopped there, a loop whose first round's three findings were down to a
    # berth 0.07 mm from a capacitor's pad and one new dive beside another bus's lane handed on a plan the snap laid a
    # lane short at that dive -- the dive one more round's via cut away, the berth laid round the pad with no violation
    fresh = sorted(solves(hot) - solves(before)) if both else []
    if fresh:
        print(f'  {len(both)} finding(s) at the ends in both rounds, and {len(fresh)} of the solve\'s this round the '
              f'round before had not -- the solve\'s to answer first: '
              + ', '.join(f'{kind} {"/".join(lanes)}' for kind, lanes in fresh))
        sys.exit(1)
    for kind, lanes, k in sorted(both):
        print(f'  {kind} {"/".join(lanes)} at the {"teeth" if k == 0 else "berths"}, both rounds')
    sys.exit(0 if both else 1)
