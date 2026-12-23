#!/usr/bin/env python3
"""Route a board through a deterministic plan built from the board itself.

    python3 py_router/autoroute.py board.kicad_pcb routed.kicad_pcb
    python3 py_router/autoroute.py board.kicad_pcb routed.kicad_pcb --dry-run

The plan-pcb-routing skill has an agent read a board and choose a command
chain. This makes the same kinds of choices from board facts alone -- the
footprints, net names, layer count and the board's own design rules -- and
runs the chain, so routing without an agent gets the steps that remove most
congestion before the router starts:

  1. design rules  the standard fab tier first, every net class capped at
                   it, with each step's own escalation narrowing a net that
                   cannot complete; the working via (fine via for fine-pitch
                   escapes); then the fab floor below it, which the fanouts
                   and the route step step down to as the plan skill does
                   on aspirational rules (#2021); all from
                   list_nets.read_design_rules. --floor-first starts every
                   step at the fab floor (#1522). Every rung, a pair's
                   width and gap, the via and the fine via are held at what
                   the board's own .kicad_dru holds every net to
                   (custom_rule_floors)
  1b. align       a fine-pitch QFN/QFP whose pin rows stand off the 0.1 mm
                   routing grid is nudged onto it (place_pose), so its
                   escapes end on the grid; not under --keep-placement, nor
                   for a locked part, one with copper on its pads, a BGA, or
                   a pitch the grid cannot hold
  2. planes        on 4+ layer boards the fewest inner layers that put a
                   plane next to every signal layer (In1+In2 on 4 layers,
                   In1+In4 on 6, In1+In3+In6 on 8): GND, then the dominant
                   rail, then GND again; a rail with balls on two ball arrays
                   a region of the dominant rail's layer (shared_rails). Every
                   other supply with as many pads as the stack asks (17 on 4
                   layers, 10 on 6, 6 on 8: poured_supplies, which also says
                   what is no supply and what is a reference) is poured too:
                   on that rail's layer or, on a stack with more than three
                   inner layers no plane takes, as a LOCAL pour round its own
                   pads (route_planes --local-layers) on one of those, one of
                   which stays the signals' -- each rail
                   where the whole costs least, a rail that is not one piece
                   paying its joins and the room taken from the tracks what
                   they then pay (rail_layers, spread_pours);
                   GND on B.Cu on 2-layer boards;
                   poured first, and signals kept off the inner planes
                   until the route step's later passes. A pour the board
                   already has of that net on that layer, covering half the
                   board or more, is kept as drawn (its holes, its setback
                   from the edge); a smaller one is redrawn to the full pour
  2'. planes       with the bus step, on a layer several nets share: the bus
      reshaped     step's own supply test (awx/plane_supply.py, no routing)
                   read on the poured board at each rung of its ladder; a
                   ball it leaves off its net's pour has the place a via of
                   it stands at handed to the planes step (--via-place), the
                   layer poured again. A round is kept only when the balls
                   served rise (at the step's sizes, a tie a rung down) and
                   no ball served before is lost at any rung (seed_pours)
  2''. planes      with the bus step: its ENDS found alone on the poured
      round the    board (route_bus --ends-only: teeth, vias at the balls,
      ends         ways out, berths), judged by the step's real-fill audit;
                   the planes poured again round that copper (keep-copper),
                   seeded at the ends' vias of balls left off their pour and,
                   where that is not enough, their nets local on a spare
                   layer; kept only for more balls joined, the ends found
                   again on the board kept, at most twice; the best round's
                   ends handed to the bus step as found (--group-from)
                   (repour_after_ends)
  2a. buses        EXPERIMENTAL, with --bus-step (routing_defaults.BUS_STEP),
                   on a board with a ball array: the buses
                   awx/route_bus.py finds at the chain's sizes (bus_plan, what
                   its --find prints) routed whole in one call on the poured
                   board, as the plan skill's bus step -- lane order, layers,
                   vias and both ends' fanout planned together, every ball of
                   each bus's arrays served, the lanes handed on protected
                   and locked. Kept when it laid copper on an array it serves,
                   nothing on the board it hands on refuses it (every bus's
                   process ended, no violation added; its own nets left open
                   are said: the route step joins them) and that board ranks
                   no lower than the board before it; else
                   the chain goes on from that board. With --board-rules it
                   routes at the widest net class with a net on the ball
                   arrays (one clearance for every lane), so no class is
                   clamped. Needs ortools: without
                   it the plan says so, with how to install it, and the chain
                   runs without the step
  2b. planes       after a kept bus step, when the step's own real-fill audit
      again        (its summary) leaves a ball of a net sharing a layer cut
                   off or on no pour: the planes poured once more round the
                   step's copper (--keep-copper, the planes and places of the
                   first pour), kept only when the same audit then joins more
                   balls and loses none it joined (repour_after_bus)
  3. fanout       every grid array with interior depth or fine pitch
                   (bga_fanout) and every fine-pitch four-sided perimeter
                   package (qfn_fanout), and every dense mezzanine (a
                   CM4/CM5's 200+ pads at 0.4 mm, qfn_fanout under the
                   pads), read from the pads and their pitch
                   along a row -- never a connector, socket or magnetics --
                   plane nets excluded; a part that drops escapes or leaves
                   grazes at the first size rung is retried at the fab floor,
                   then with the fine via (BGA), then with the
                   dogbone (BGA) or under-pad (QFN) method, keeping the attempt
                   that escaped most, then grazed least; an array the kept bus
                   step laid copper on is not fanned out again but for the
                   balls of its differential pairs the step does not route,
                   fanned out again as pairs first (refan_served_pairs), and
                   every fanout leaves out the nets it handed on protected
  4. decaps        place_fanout_clearance once, after the fanouts (after a
                   kept bus step only by the ball arrays the chain fanned out:
                   the parts by an array the bus step served stand where its
                   escapes were judged); a part it
                   leaves shorted to a BGA's fanout copper is held in a re-fan
                   of that BGA (bga_fanout --immovable-refs, the BGA's whole
                   ladder, every later fanout replayed at its accepted rung),
                   then place_fanout_clearance again, keeping the board with
                   fewer shorts, then fewer dropped escapes
  5. diff pairs    name-detected pairs routed first with route_diff, but for
                   a pair the bus step handed on routed; a pair net it leaves
                   in a DRC violation is ripped and routed again
                   single-ended; what its single-ended fallback laid for a
                   pair it could not couple is taken up, and the route step
                   routes those members with every other net
  6. route         route.py over every net with the poured nets and rails as
                   power nets, a first pass that keeps signals off the planes,
                   on the 0.1 mm grid when every fine-pitch part's escapes
                   end on it (read off the board each fanout wrote, whatever
                   its method: fanout_tips_off_grid), else on 0.05 mm,
                   deeper rip-up on
                   congested boards, and leave to rip the stubs of any pair
                   route_diff could not couple; up to two further passes on the result
                   while nets are left open, which may cross the planes at
                   PLANE_FALLBACK_COST (after a kept bus step every step
                   prices them so, the first pass too: the bus step's lanes
                   cross the planes); then, while nets stay open, the same
                   passes from the step's start at each narrower size rung,
                   shipping the best pass

--finish runs step 6 alone on a board another chain has already prepared and
routed (an agent's chain, say): the poured planes are read from the board's
pours, and the input board is itself a candidate, so a pass ships only if it
beats it. route.py works on the nets still open, but like any route step it
may rip and reroute existing copper and runs its plane finalize.

Every step runs as its own process in <output>.autoroute/, so a step that
fails is skipped and the chain continues from the last good board. Each route
pass is graded: open nets as check_connected reports them (the KiCad
cross-check off, so the grade is deterministic) and real violations as
check_drc reports them. A pass is kept when it ranks above the best board so
far, completion first: fewer open nets, then fewer violations at the same open
count. The first pass that is not kept ends the passes. A further pass
starts only while the router iterations spent, plus the last pass's again,
stay within --effort-factor times the first pass's -- a forecast from counts
the router reproduces exactly, not a cap on the pass itself -- and not at all
when a pass reported no iterations. If no route pass succeeds, the best board
the chain has ships (with --finish, the input board itself). The chain and
every grade are written to <output>.autoroute/plan.json.

Besides its prose the run prints machine-readable lines, one JSON object
each, which the plugin's Autorouter tab reads (and a script may):

  AUTOROUTE_ANALYSIS: {...}  what analyze() read off the board
  AUTOROUTE_PLAN: {...}      the steps it means to run, in order, each with
                             what it does and why; a row marked optional runs
                             only if what comes before it calls for it (a
                             route pass while nets are open, an array's
                             fanout when the bus step lays no copper on it);
                             with --bus-step, on a board with a ball array,
                             `bus`: the buses
                             found and the pairs not taken, each with why,
                             the arrays the step serves and its via
  AUTOROUTE_STEP: {...}      a step starting (state "running") and ending
                             (state "done" or "failed"), one of each per step
                             run, or a planned step that never ran (state
                             "skipped", with the reason). An ending carries
                             the step's seconds, exit code, a short result,
                             its own summary, and on failure the tail of its
                             log. Steps the run adds (a fanout's next rung, a
                             re-fan, the pair re-route) appear as they start,
                             with the planned row they belong to as `parent`
  AUTOROUTE_SUMMARY: {...}   the shipped board and its grade, last
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import argparse
import contextlib
import fnmatch
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import env_knobs  # noqa: E402
import routing_defaults  # noqa: E402

TOOLS = {
    'planes': os.path.join(HERE, 'route_planes.py'),
    'bus': os.path.join(REPO, 'awx', 'route_bus.py'),
    'bga': os.path.join(HERE, 'bga_fanout.py'),
    'qfn': os.path.join(HERE, 'qfn_fanout.py'),
    'decap': os.path.join(REPO, 'py_placer', 'place_fanout_clearance.py'),
    'pose': os.path.join(REPO, 'py_placer', 'place_pose.py'),
    'diff': os.path.join(HERE, 'route_diff.py'),
    'route': os.path.join(HERE, 'route.py'),
    'frame': os.path.join(HERE, 'board_frame.py'),
    'strips': os.path.join(HERE, 'pour_strips.py'),
}

GRID_FINE_PITCH = 0.5        # a part at or under this pitch routes on 0.05
GRID_COARSE = 0.1            # the grid a board routes on
GRID_FINE = 0.05             # ... with a fine-pitch part whose escapes cannot end on GRID_COARSE
CONGESTED_NETS = 150         # skill: CONGESTED = fine BGA or > 150 nets
RAIL_WIDTH = 0.3
PLANE_LAYER_COST = -1.0      # inner planes stay solid; a positive price lets signals cross
PLANE_FALLBACK_COST = 3.0    # a later pass's price on a solid plane, the route step's in the plan skill
ROUTE_PASSES = 3             # the first pass plus up to two on its result
EFFORT_FACTOR = 2.0          # --effort-factor's default
FINE_VIA_PITCH = 0.65        # an array at or under this pitch escapes on the fine via first


def _num(x):
    return round(float(x), 4)


_DASH_DIGIT = re.compile(r'^-\d')


def _exact_ok(name):
    """A net name the tools' argparse accepts as an exact value: it may start
    with '-' only before a digit (cli_nets.pin_dash_digit_values)."""
    return not name.startswith('-') or bool(_DASH_DIGIT.match(name))


def _glob(name):
    """A pattern that selects exactly this net through every selector the
    chain's tools use, and that argparse passes as a value.

    The selectors (net_queries) match a pattern with no '/' against a net's
    last sheet component too ('GND' selects '/Analog/GND'), and read a leading
    '!' as an exclusion. A sheet-qualified name ('/Analog/GND') is already
    full-matched only. Any other name gets its LAST character as a class that
    also holds '/' -- a net name never ends in '/', so the class admits no
    other net -- and a leading '-' or '!' becomes a class that is not read as
    an option or an exclusion: '[--]' (only '-') and '[ -!]' (a space or '!';
    no net name starts with a space). 'GND' -> 'GN[D/]', '-BATT' ->
    '[--]BAT[T/]', '!RESET' -> '[ -!]RESE[T/]'. Glob metacharacters are
    bracketed. `_selects_exactly` still checks each pattern against the
    board's own nets."""
    def esc(c):
        return f'[{c}]' if c in '[]*?' else c

    def tail(c):
        return {']': '[]/]', '!': '[/!]'}.get(c, f'[{c}/]')

    if name.startswith('/'):
        return ''.join(esc(c) for c in name)
    head = {'-': '[--]', '!': '[ -!]'}.get(name[0])
    if len(name) == 1:
        return head or tail(name)
    return (head or esc(name[0])) + ''.join(esc(c) for c in name[1:-1]) + tail(name[-1])


def _selects_exactly(pattern, name, names):
    """True when PATTERN selects NAME and no other of NAMES, read the ways the
    chain's tools read it: net_queries.net_pattern_matches (--nets, the
    fanouts' filters and their '!' exclusions) and plain fnmatchcase
    (route.py --power-nets)."""
    from net_queries import net_pattern_matches
    if pattern.startswith(('!', '-')):
        return False
    return all(net_pattern_matches(n, pattern) == (n == name)
               and fnmatch.fnmatchcase(n, pattern) == (n == name) for n in names)


# --------------------------------------------------------------------------
# Board analysis


#: Footprint-name fragments of parts that are never escape-routed: connectors,
#: sockets and headers (pins reached in place) and magnetics. Matched against
#: the upper-cased library:footprint name.
MEZZANINE_PADS = 200         # the plan skill's dense mezzanine (CM4/CM5): 200+ pads,
MEZZANINE_PITCH = 0.4        # in rows at 0.4 mm, escaped under the pads
NOT_FANOUT_NAMES = ('CONN', 'SOCKET', 'HEADER', 'PINHEADER', 'BUS_M.2', 'M.2_',
                    'USB', 'RJ45', 'HDMI', 'SFP', 'TRANSFORMER', 'TRANS_', 'XFMR',
                    'MAGJACK', 'MAGNETIC')


def _mode(values):
    """The most common value after rounding to 1 um, the smallest on a tie."""
    from collections import Counter
    c = Counter(round(v, 3) for v in values if v > 1e-3)
    return min(c, key=lambda v: (-c[v], v)) if c else None


def pad_shape(fp):
    """('grid', pitch, depth), ('perimeter', pitch, None) or None for FP's pads.

    Read in the footprint's own frame (local_x/local_y), from the copper pads
    (a paste-only aperture is not one; a pin drawn as several pads is its
    largest) left once each marker (a net-less pad unlike the commonest pad,
    such as a BGA's corner outline pads off the ball lattice), each exposed
    pad (a pad over 3x the median area) and anything inside one (its sub-pads)
    is set aside. An unused ball or pin is net-less too, but keeps the common
    size.

    grid: no exposed pad, >= 3 rows and >= 3 columns of 3 or more pads, at
    least one pad off the bounding edges, and the columns and rows each on a lattice of their
    own pitch: the commonest spacing between neighbouring pads of one row (x)
    or one column (y), the two within 2x of each other. The part's pitch is
    the finer of the two; depth is rows from the edge to the centre.
    perimeter (when not a grid): at least two pads on each of the four
    bounding edges away from its corners, and every other pad within 1.5
    pitches of an edge -- a second staggered ring (aQFN) or corner pads set
    in. The pitch is the median spacing between neighbours along a side.
    Anything else -- two rows (a connector, a DFN, a transformer), one row, a
    scatter -- is neither."""
    from collections import Counter
    pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole'
            and any(l.endswith('.Cu') for l in p.layers)]
    dims = lambda p: tuple(sorted((round(p.size_x, 3), round(p.size_y, 3))))
    if pads:
        common = Counter(map(dims, pads)).most_common(1)[0][0]
        pads = [p for p in pads if p.net_id or dims(p) == common]
    if len(pads) < 6:
        return None
    area = sorted(p.size_x * p.size_y for p in pads)
    med = area[len(area) // 2]
    big = [p for p in pads if p.size_x * p.size_y > 3 * med]
    # Pad sizes are in board space; local_x/local_y in the footprint's frame.
    turned = round(fp.rotation / 90) % 2 == 1

    def copper(p):
        return {l for l in p.layers if l.endswith('.Cu')}

    def under(p, q):
        hx, hy = (q.size_y, q.size_x) if turned else (q.size_x, q.size_y)
        shared = '*.Cu' in copper(p) | copper(q) or copper(p) & copper(q)
        return (shared and abs(p.local_x - q.local_x) <= hx / 2
                and abs(p.local_y - q.local_y) <= hy / 2)
    kept = [p for p in pads if p not in big and not any(under(p, q) for q in big)]
    # One land per pin: a pin drawn as two overlapping pads is one pad, and
    # an exposed pad's fingers out to the edge (which carry its number) are
    # one pad, not a side. The number alone is no test: libraries number the
    # exposed pad like a pin (orangecrab's RGY-24 calls it 12).
    largest = {}
    for p in kept:
        if p.pad_number and (p.pad_number not in largest or
                             p.size_x * p.size_y > largest[p.pad_number].size_x * largest[p.pad_number].size_y):
            largest[p.pad_number] = p
    kept = [p for p in kept if not p.pad_number or largest[p.pad_number] is p]
    if len(kept) < 6:
        return None
    # The exposed pad is a big pad in the middle of the part; big pads at its
    # corners (a sensor's mounting lands) are not one.
    kx = [p.local_x for p in kept]
    ky = [p.local_y for p in kept]
    cx, cy = (min(kx) + max(kx)) / 2, (min(ky) + max(ky)) / 2
    exposed = any(abs(q.local_x - cx) <= (max(kx) - min(kx)) / 4
                  and abs(q.local_y - cy) <= (max(ky) - min(ky)) / 4 for q in big)
    tol = 0.02

    def snap(vals):
        # Library coordinates jitter by a micron or two (IMX283: -9.001 and
        # -9.0 are one column); within tol, a value joins the one before it.
        out = {}
        for v in sorted(vals):
            prev = out[max(out)] if out else None
            out[v] = prev if prev is not None and v - prev <= tol else v
        return out
    sx = snap({p.local_x for p in kept})
    sy = snap({p.local_y for p in kept})
    pts = sorted({(sx[p.local_x], sy[p.local_y]) for p in kept})
    if len(pts) < 6:
        return None
    xs = sorted({x for x, _ in pts})
    ys = sorted({y for _, y in pts})
    x0, x1, y0, y1 = xs[0], xs[-1], ys[0], ys[-1]

    def steps(vals):
        v = sorted(vals)
        return [b - a for a, b in zip(v, v[1:])]

    def on_lattice(vals, pitch):
        return all(round(d / pitch) >= 1 and abs(d / pitch - round(d / pitch)) < 0.1
                   for d in steps(vals))

    interior = [(x, y) for x, y in pts
                if x0 + tol < x < x1 - tol and y0 + tol < y < y1 - tol]
    rows = {}
    cols = {}
    for x, y in pts:
        rows.setdefault(y, []).append(x)
        cols.setdefault(x, []).append(y)
    # An exposed pad makes it a QFN, however many rings of pads surround it.
    if (len(xs) >= 3 and len(ys) >= 3 and interior and not exposed
            and sum(len(r) >= 3 for r in rows.values()) >= 3
            and sum(len(c) >= 3 for c in cols.values()) >= 3):
        # Each axis has its own pitch (LPDDR packages: 0.8 x 0.65 mm); the
        # finer one is the part's escape pitch.
        px = _mode([d for r in rows.values() for d in steps(r)])
        py = _mode([d for c in cols.values() for d in steps(c)])
        # Two parallel pad rows a module's width apart (a compute module's
        # board-to-board connectors) also sit on a lattice, just not a square one.
        if (px and py and max(px, py) <= 2 * min(px, py)
                and on_lattice(xs, px) and on_lattice(ys, py)):
            return ('grid', min(px, py), min(len(xs), len(ys)) // 2)
    # A side counts only the pads strictly between the two perpendicular
    # edges: a two-row part's end pads sit on a corner, not on a side.
    mid_x = lambda x: x0 + tol < x < x1 - tol
    mid_y = lambda y: y0 + tol < y < y1 - tol
    sides = {'l': [y for x, y in pts if abs(x - x0) <= tol and mid_y(y)],
             'r': [y for x, y in pts if abs(x - x1) <= tol and mid_y(y)],
             't': [x for x, y in pts if abs(y - y0) <= tol and mid_x(x)],
             'b': [x for x, y in pts if abs(y - y1) <= tol and mid_x(x)]}
    if any(len(v) < 2 for v in sides.values()):
        return None
    d = sorted(s for v in sides.values() for s in steps(v) if s > 1e-3)
    if not d:
        return None
    pitch = d[len(d) // 2]
    depth = max(min(x - x0, x1 - x, y - y0, y1 - y) for x, y in pts)
    return ('perimeter', round(pitch, 3), None) if depth <= 1.5 * pitch + tol else None


def mezzanine_pitch(fp):
    """The pitch of FP when it is a dense board-to-board mezzanine -- at least
    MEZZANINE_PADS surface pads on at most four lines of one axis (two
    connectors of two rows), each line at MEZZANINE_PITCH or finer -- else
    None. Read in the footprint's own frame."""
    pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole'
            and any(l.endswith('.Cu') for l in p.layers)]
    if len(pads) < MEZZANINE_PADS or any((p.drill or 0) > 0 for p in pads):
        return None
    for across, along in (('local_x', 'local_y'), ('local_y', 'local_x')):
        lines = {}
        for p in pads:
            lines.setdefault(round(getattr(p, across), 2), []).append(getattr(p, along))
        if len(lines) > 4:
            continue
        steps = sorted(b - a for v in lines.values()
                       for a, b in zip(sorted(v), sorted(v)[1:]))
        if steps and steps[len(steps) // 2] <= MEZZANINE_PITCH + 1e-3:
            return round(steps[len(steps) // 2], 3)
    return None


def fanout_census(pcb):
    """{ref: (tool or None, pitch or None, why)} for every footprint: the
    decision fanout_parts takes on it and the reason, in words."""
    out = {}
    for ref, fp in pcb.footprints.items():
        name = (fp.footprint_name or '').upper()
        hit = next((k for k in NOT_FANOUT_NAMES if k in name), None)
        if hit:
            out[ref] = (None, None, f'a connector, socket or magnetics by name ({hit})')
            continue
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        th = sum(1 for p in pads if (p.drill or 0) > 0)
        if th > len(pads) - th and 'PGA' not in name:
            out[ref] = (None, None, 'mostly through-hole pins')
            continue
        shape = pad_shape(fp)
        if shape is None:
            pitch = mezzanine_pitch(fp)
            if pitch:
                out[ref] = ('mezz', pitch, f'a dense mezzanine ({MEZZANINE_PADS}+ pads '
                                          f'at {pitch:g} mm): escaped under the pads')
            else:
                out[ref] = (None, None, 'neither a grid array nor a four-sided package')
            continue
        kind, pitch, depth = shape
        if kind == 'grid':
            if pitch < 2.0 and (depth > 2 or pitch <= 0.5):
                out[ref] = ('bga', pitch, f'a grid array at {pitch:g} mm pitch, '
                                          f'{depth} rows deep')
            else:
                out[ref] = (None, pitch, f'a grid array at {pitch:g} mm pitch only '
                                         f'{depth} rows deep: routed from its pads')
        elif pitch < 1.27 and (pitch <= 0.5 or (len(pads) > 40 and pitch <= 0.8)):
            out[ref] = ('qfn', pitch, f'a four-sided package at {pitch:g} mm pitch')
        else:
            out[ref] = (None, pitch, f'a four-sided package at {pitch:g} mm pitch: '
                                     f'coarse enough to route from its pads')
    return out


def fanout_parts(pcb):
    """[(ref, tool, pitch)] for the parts the skill fans out (Step 3): a grid
    array (bga_fanout), a four-sided perimeter package (qfn_fanout) or a dense
    mezzanine ('mezz', qfn_fanout under the pads), read from the pads
    themselves -- never a connector or magnetics by name."""
    return sorted((ref, tool, pitch) for ref, (tool, pitch, _why)
                  in fanout_census(pcb).items() if tool)


#: The smallest part the plan names when it is NOT fanned out, with why: a
#: two-pad passive is never a candidate, and listing them all says nothing.
NOT_FANNED_MIN_PADS = 16


def _row_offset(vals, grid):
    """The move (mm) that puts every coordinate in VALS on a GRID line, the
    shorter way; 0.0 for none given; None when they sit at different
    offsets from the grid, so no one move puts them all on it."""
    if not vals:
        return 0.0
    rs = []
    for v in vals:
        r = v / grid - math.floor(v / grid)
        rs.append(0.0 if r > 1 - 1e-6 else r)
    if max(rs) - min(rs) > 1e-6:
        return None
    r = rs[0] * grid
    return -r if r <= grid / 2 + 1e-9 else grid - r


def _pads_carry_copper(pcb, fp):
    """True when a track end or via of a pad's own net lies on one of FP's
    pads: moving the part would leave that copper behind."""
    pads = [p for p in fp.pads if p.net_id]
    nets = {p.net_id for p in pads}

    def on(x, y, nid):
        return any(p.net_id == nid and abs(x - p.global_x) <= p.size_x / 2 + 1e-6
                   and abs(y - p.global_y) <= p.size_y / 2 + 1e-6 for p in pads)
    return (any(s.net_id in nets and not getattr(s, 'graphic', False)
                and (on(s.start_x, s.start_y, s.net_id) or on(s.end_x, s.end_y, s.net_id))
                for s in pcb.segments)
            or any(v.net_id in nets and on(v.x, v.y, v.net_id) for v in pcb.vias))


def lattice_plan(pcb, fine_parts, grid, may_move=True, origin=(0.0, 0.0)):
    """How every fine-pitch part to fan out (FINE_PARTS, [(ref, tool)]) gets
    its pins onto GRID -- in the frame the fanouts run in, the board shifted by
    ORIGIN (field_frame) --, so its fanout can end every escape there:
    ({ref: [dx, dy]} for the parts to move -- empty when all are on it
    already -- , '') or (None, why) when one cannot: a grid array (its
    escapes are vias between balls, not stubs), a part whose pin rows are not
    along the grid or not one move off it, or one off it that is locked, has
    copper on its pads, or may not move (MAY_MOVE False, --keep-placement).
    Only the pin rows' positions ALONG each row matter: a stub runs out
    from its pin and can stop at any grid line."""
    from qfn_fanout.layout import analyze_qfn_layout, analyze_pad
    moves = {}
    for ref, tool in fine_parts:
        fp = pcb.footprints[ref]
        if tool != 'qfn':
            return None, f"{ref} is fanned out by {'bga_fanout' if tool == 'bga' else 'a via-drop'}"
        lay = analyze_qfn_layout(fp)
        if lay is None:
            return None, f"{ref}'s pin rows could not be read"
        xs, ys = [], []
        for pad in fp.pads:
            if pad.pad_type == 'np_thru_hole':
                continue
            info = analyze_pad(pad, lay)
            if info.side == 'center':
                continue
            ex, ey = info.escape_direction
            if abs(ex) < 1e-6:
                xs.append(pad.global_x + origin[0])        # a row along x, escaping along y
            elif abs(ey) < 1e-6:
                ys.append(pad.global_y + origin[1])
            else:
                return None, f"{ref} sits at an angle to the grid"
        dx, dy = _row_offset(xs, grid), _row_offset(ys, grid)
        if dx is None or dy is None:
            return None, f"{ref}'s pin pitch is not a whole number of {grid:g} mm steps"
        if abs(dx) < 1e-6 and abs(dy) < 1e-6:
            continue
        off = f"{ref}'s pins are {max(abs(dx), abs(dy)):g} mm off the {grid:g} mm grid"
        if not may_move:
            return None, off + ' and --keep-placement holds it'
        if getattr(fp, 'locked', False):
            return None, off + ' and it is locked'
        if _pads_carry_copper(pcb, fp):
            return None, off + ' and copper already ends on its pads'
        moves[ref] = [round(dx, 6) + 0.0, round(dy, 6) + 0.0]   # no -0.0
    return moves, ''


def plane_layers(n):
    """Indices of the fewest inner layers of an N-layer stack such that
    every other layer is next to one: each signal layer then has a reference
    plane. The first such set in order, so the same stack always gets the
    same planes."""
    from itertools import combinations
    for k in range(1, n - 1):
        for combo in combinations(range(1, n - 1), k):
            if all(i in combo or i - 1 in combo or i + 1 in combo for i in range(n)):
                return list(combo)
    return list(range(1, n - 1))


#: A rail is poured from this many pads: the dominant rail as the rail
#: layer's plane.
RAIL_PLANE_PADS = 10

#: A rail with balls on two ball arrays or more is poured as a region of the
#: rail layer from this many balls on them in all (shared_rails): one more
#: than a reference can have. A reference has one or two balls on a chip (a
#: memory's command and data references, a bank's), four at most on two
#: arrays, and is joined by a track or two; a net with more balls on the
#: arrays than that is a supply, whose balls tracks would have to join
#: through both arrays.
SHARED_RAIL_BALLS = 5


def shared_rails(pcb, rails, census):
    """The rails of RAILS ([(name, pads)], the dominant rail's left out) poured
    as REGIONS of the rail layer, beside its dominant rail: each with balls on
    two ball arrays or more (CENSUS's 'bga' parts), SHARED_RAIL_BALLS of them
    in all. Such a rail is the supply of what runs between the arrays -- a
    memory's and its controller's I/O bank -- and its balls stand among the
    signal balls at both ends. Joined by tracks, its balls each need a way out
    of their array and on across the field between the arrays: the room the
    signals between them need, taken twice. A region of the rail layer joins
    them all, each by the via under it, with no track; the dominant rail keeps
    the rest of the layer. A net of one or two balls on each array (a
    reference) is joined by a track or two, and is not one."""
    from collections import Counter
    arrays = {ref for ref, (tool, _p, _w) in census.items() if tool == 'bga'}
    by_name = {n.name: n for n in pcb.nets.values() if n.name}
    out = []
    for name, _n in rails:
        net = by_name.get(name)
        on = Counter(p.component_ref for p in (net.pads if net else ())
                     if p.component_ref in arrays)
        if len(on) >= 2 and sum(on.values()) >= SHARED_RAIL_BALLS:
            out.append(name)
    return out


def rail_width_sources(pcb, names, board):
    """{name: [(why, width mm)]} for the nets of NAMES whose width the board
    asks, by each of its records and its net classes: the width a route step
    was asked for (`power_widths`), the current the analyze-power-nets skill
    traced (`net_current_ma`, through its own width table), and the track
    width of its net class (a non-Default one). A net the board says nothing
    about is left out."""
    from protected_nets import (read_power_widths, read_power_analysis,
                                pro_path_for_board)
    from power_paths import current_to_width_mm
    from list_nets import net_track_width_map_by_id
    pro = pro_path_for_board(board)
    asked = read_power_widths(pro)
    _roles, currents = read_power_analysis(pro)
    by_name = {n.name: n for n in pcb.nets.values() if n.name}
    try:
        class_w = net_track_width_map_by_id(
            board, {n.net_id: n.name for n in by_name.values()})
    except Exception:                                       # noqa: BLE001
        class_w = {}
    out = {}
    for name in names:
        net = by_name.get(name)
        if net is None:
            continue
        src = []
        if asked.get(name):
            src.append((f'asked {asked[name]:g} mm', asked[name]))
        if class_w.get(net.net_id):
            src.append((f'its class draws it {class_w[net.net_id]:g} mm',
                        class_w[net.net_id]))
        ma = currents.get(name)
        if ma is not None:
            src.append((f'{ma:g} mA traced', current_to_width_mm(ma)))
        if src:
            out[name] = src
    return out


def rail_widths(pcb, names, board):
    """{name: mm} the route steps ask each power net of NAMES for: the widest
    width the board asks of it (rail_width_sources), never under RAIL_WIDTH."""
    src = rail_width_sources(pcb, names, board)
    return {n: max([RAIL_WIDTH] + [w for _why, w in src.get(n, ())]) for n in names}


def rail_width(a, name):
    """The width the route steps ask of power net NAME in plan A: the board's
    (analyze's power_widths), else RAIL_WIDTH (a plan read back from an
    older JSON carries none)."""
    return (a.get('power_widths') or {}).get(name, RAIL_WIDTH)


def spare_pour_layers(n_layers, at):
    """Indices of the inner layers that carry no plane (AT: plane_layers')
    and may be given to the pours of supplies (spread_pours), in the
    order they are given. All of them but one: a board keeps an
    inner signal layer, since the balls deep in an array have no way out on
    the outer layers alone. First a layer with another such layer beside it:
    two signal layers side by side share one pair of planes, and giving one
    of them to pours leaves the other between two. Then the rest. Each group
    nearest the rail layer (AT[1]) first, the lower index on a tie; the last
    in that order is the one kept for signals."""
    free = [i for i in range(1, n_layers - 1) if i not in at]
    rail = at[1] if len(at) > 1 else (at[0] if at else 0)
    paired = [i for i in free if i - 1 in free or i + 1 in free]
    key = lambda i: (abs(i - rail), i)
    order = sorted(paired, key=key) + sorted((i for i in free if i not in paired), key=key)
    return order[:-1]


def bus_missing():
    """What the bus step needs and this Python lacks (ortools; constrained triangles), in one line
    with how to install it, or None. The bus step's own gate
    (startup_checks.check_bus_dependencies) loads the library; this only finds
    it, so autoroute itself never imports it."""
    from startup_checks import bus_dependency_problems, bus_triangulation_problem, quoted_requirements
    problems = bus_dependency_problems(load=False)
    if problems:
        return ('the bus step needs ' + '; '.join(p.describe().strip() for p in problems)
                + f'; install with: "{sys.executable or "python3"}" -m pip install --upgrade '
                + quoted_requirements(problems))
    tri = bus_triangulation_problem()
    return f'the bus step cannot triangulate the free space here: {tri}' if tri else None


def _awx():
    """route_bus, imported from the awx tree on first use."""
    path = os.path.join(REPO, 'awx')
    if path not in sys.path:
        sys.path.append(path)
    import route_bus
    return route_bus


def bus_chain_env():
    """The bus chain's settings (awx_settings.CHAIN_ENV): what the steps after a
    kept bus step run with, each an opt-in of the shared router."""
    _awx()
    import awx_settings
    return dict(awx_settings.CHAIN_ENV)


#: Why the bus step is not run under --keep-placement: route_bus moves the
#: passives by its arrays (place_fanout_clearance) and has no way to hold them.
BUS_KEEP_PLACEMENT = ('--keep-placement: no step moves a part, and the bus step '
                      'moves the parts by its arrays')


def bus_census(board, pcb, census, clearance, track, via, drill, fine_via, fine_drill,
               keep_placement=False, board_rules=False):
    """The buses the bus step (awx/route_bus.py) finds on PCB at the chain's
    sizes, or None when the board has no ball array (route_bus.is_array):
    {buses: [{src, dest, nets, why}], not_taken: [{src, dest, nets, why}],
    arrays: the ball arrays the step serves (each bus's source and its
    ball-array destinations: every ball of them leaves the step escaped,
    dropped to its plane or strapped), via/drill: the via it routes at (the
    fine via when one of those arrays is at FINE_VIA_PITCH or finer, as the
    fanout's first rung takes it), missing: why it cannot run here (ortools
    absent, with how to install it; KEEP_PLACEMENT, since it moves the parts
    by its arrays), error: why the buses could not be found, clearance (with
    BOARD_RULES) and clearance_why: the clearance it routes at (bus_clearance).
    Read-only, in this process: route_bus.bus_plan, as `route_bus.py --find`
    prints it."""
    try:
        rb = _awx()
        arrays = [ref for ref, fp in pcb.footprints.items() if rb.is_array(fp)]
        if not arrays:
            return None
        bc, bc_why = bus_clearance(board, pcb, clearance, board_rules, arrays)
        with contextlib.redirect_stdout(sys.stderr):
            sizes = (dict(clearance=bc) if board_rules else dict(clearance_ceiling=clearance))
            rules = rb.resolve_rules(board, log=lambda *a, **k: None, track_width=track,
                                     fanout_track_width=track, via_size=via, via_drill=drill,
                                     **sizes)
            plan = rb.bus_plan(pcb, rules)
    except Exception as e:                                  # noqa: BLE001
        why = f'the buses could not be found: {type(e).__name__}: {e}'
        print(f"AUTOROUTE: {why}; the chain runs without the bus step", flush=True)
        return {'buses': [], 'not_taken': [], 'arrays': [], 'via': via, 'drill': drill,
                'missing': None, 'error': why}
    served = []
    for b in plan['buses']:
        for ref in [b['src']] + b['dest'].split('+'):
            if ref in pcb.footprints and ref not in served and rb.is_array(pcb.footprints[ref]):
                served.append(ref)

    def pitch(ref):
        p = census.get(ref, (None, None))[1]
        if p is None:
            shape = pad_shape(pcb.footprints[ref])
            p = shape[1] if shape and shape[0] == 'grid' else None
        return p
    fine = any((pitch(r) or 1e9) <= FINE_VIA_PITCH for r in served)
    v, d = (fine_via, fine_drill) if fine else (via, drill)
    missing = bus_missing() if plan['buses'] else None
    if plan['buses'] and not missing and keep_placement:
        missing = BUS_KEEP_PLACEMENT
    if missing:
        print("AUTOROUTE: the board has buses, but the chain runs without the bus "
              "step: " + missing, flush=True)
    return {'buses': [dict(b) for b in plan['buses']],
            'not_taken': [dict(b) for b in plan['left']],
            'arrays': served, 'via': v, 'drill': d, 'missing': missing, 'error': None,
            'clearance': bc, 'clearance_why': bc_why}


def field_frame(pcb, arrays, track, clearance, grid=GRID_COARSE):
    """The frame the chain routes in (board_frame): {'dx', 'dy': the shift in mm, 'on', 'of': the ball rows and
    columns of ARRAYS ({ref: the via its field is laid with}: the ball arrays the bus step serves and every other the
    chain fans out) it puts within their channels' spare of the GRID grid, of all, 'arrays': those with a channel} --
    or None when the arrays stand on that grid already, or none of them has a channel.

    The bus step (and a fanout) escapes every ball of an array to a via beside it, a half pitch off on each axis, so
    the field's channels -- the way between two neighbouring vias -- run along the ball rows and columns, each with a
    spare of (pitch - via - track - 2 x clearance) / 2 either side of its middle: the via the field's own (the
    commonest size inside the array, else the one ARRAYS gives), the track and clearance the chain's. A grid passes
    such a channel only where a line of it lies inside that spare, and every channel of one array lies as far off the
    grid as its balls; an array a few hundredths of a millimetre off the coarse grid closes its whole field to it.
    Shifted by this frame, the arrays' rows and columns stand on the grid (board_frame.array_frame, per axis: the most
    balls, then as far inside their spare as they go; no shift on an axis where every row or column is inside it
    already)."""
    from collections import Counter
    from bga_fanout.grid import analyze_bga_grid
    import board_frame
    slack = {}
    for ref in arrays:
        fp = pcb.footprints.get(ref)
        g = analyze_bga_grid(fp) if fp is not None else None
        if g is None:
            continue
        sizes = Counter(round(v.size, 4) for v in pcb.vias
                        if g.min_x <= v.x <= g.max_x and g.min_y <= v.y <= g.max_y)
        v = sizes.most_common(1)[0][0] if sizes else arrays[ref]
        slack[ref] = (min(g.pitch_x, g.pitch_y) - v - track - 2 * clearance) / 2
    dx, dy, said = board_frame.array_frame(pcb, slack, grid)
    if not (dx or dy):
        return None
    return {'dx': dx, 'dy': dy, 'on': said['x'][0] + said['y'][0], 'of': said['x'][1] + said['y'][1],
            'arrays': said['arrays'], 'grid': grid}


def field_vias(served, served_via, parts, via, fine_via):
    """field_frame's ARRAYS: each ball array the bus step serves (SERVED) with the via it lays (SERVED_VIA), and each
    other the chain fans out (PARTS' grid arrays) with the via its fanout's first rung takes -- the fine via at
    FINE_VIA_PITCH or finer, else VIA"""
    out = {r: served_via for r in served}
    for ref, tool, pitch in parts:
        if tool == 'bga' and ref not in out:
            out[ref] = fine_via if pitch <= FINE_VIA_PITCH else via
    return out


def frame_text(fr):
    """the frame's shift as the board file writes it: (dx, dy) decimal strings"""
    import board_frame
    return board_frame.nm_text(fr['dx']), board_frame.nm_text(fr['dy'])


def enter_frame(ch, fr):
    """The chain onto the frame FR (field_frame) after the bus step, or after the planes on a board with none, before
    every fanout: the board it stands on and its baseline (the chain's input, which its DRC grades are measured
    against) shifted, said as a decision. Refused (the shifted board would not be the board shifted), the chain routes
    in the board's own frame."""
    dx, dy = frame_text(fr)
    out, _, _ = ch.run('frame', ['{IN}', '{OUT}', '--shift', dx, dy], 'frame')
    if not out:
        ch.decide('frame', False, "the shift was refused (its log says why): the chain routes in the board's own frame")
        return
    if getattr(ch, 'baseline', None):
        import board_frame
        base = os.path.join(ch.work, 'baseline_frame.kicad_pcb')
        with contextlib.redirect_stdout(sys.stderr):
            ch.baseline = board_frame.shift_board(ch.baseline, base, dx, dy)
    ch.accept(out)
    ch.frame = fr
    ch.decide('frame', True,
              f"the steps from here on route on the board shifted by ({dx}, {dy}) mm, and it ships shifted "
              f"back: {fr['on']} of the {fr['of']} ball rows and columns of {', '.join(fr['arrays'])} then lie "
              f"inside their channels' spare of the {fr.get('grid', GRID_COARSE):g} mm grid -- the channels between "
              f"the escape vias of their fields, which a grid passes only where a line of it lies inside that spare",
              shift=[fr['dx'], fr['dy']])


def leave_frame(ch, board):
    """BOARD, routed in the chain's frame, shifted back to the board's own: the board to ship, or None (refused)"""
    fr = getattr(ch, 'frame', None)
    if not fr or not board:
        return board
    import board_frame
    ch.cur = board
    out, _, _ = ch.run('frame', ['{IN}', '{OUT}', '--shift', board_frame.nm_text(-fr['dx']),
                                 board_frame.nm_text(-fr['dy'])], 'frame_back', parent='frame')
    return out


def finish_rails(ch, board, grade):
    """THE FINISHING STEP (route.py --rails-only): the power nets' tracks of BOARD, the board to ship, as wide as they
    fit. Once, after every route pass: what it draws wide is room a later pass would not have, and no pass knows that it
    is the last. (the board to ship, its grade): the finished one, graded again -- or BOARD as it was, where the step
    failed or its board grades worse"""
    ch.cur = board
    out, _, _ = ch.run('route', ['{IN}', '{OUT}', '--rails-only'], 'rails', hold=True)
    if not out:
        ch.end_step()
        return board, grade
    got = ch.grade(out)
    said = f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it'
    if grade and (not got or got['open'] > grade['open'] or got['drc'] > grade['drc']):
        ch.end_step(result=said + ': not kept', grade=got, kept=False)
        print(f"AUTOROUTE: the finished board grades worse than the routed one "
              f"({said}): the routed one ships", flush=True)
        return board, grade
    ch.end_step(result=said + ': kept', grade=got, kept=True)
    return out, got


def bus_clearance(board, pcb, clearance, board_rules, parts):
    """(the clearance the bus step routes at, why) -- the chain's CLEARANCE,
    a ceiling every net class is clamped to in the project the step ships;
    with BOARD_RULES, where every class keeps its own, the widest clearance a
    class declares for a net with a pad on PARTS (the ball arrays: the nets
    whose pads the step's lattice and lanes stand among), when it is above
    CLEARANCE. The step lays every lane at ONE clearance, so only that keeps
    KiCad's max(class A, class B) for every pair it lays there, and no class
    is clamped. A class with no net there is not asked: a lane that comes
    near one anyway is a violation the step's keep test (bus_shortfalls)
    refuses, and the chain goes on without the step."""
    if not board_rules:
        return clearance, None
    from list_nets import net_clearance_map_by_id
    there = {p.net_id for r in parts if r in pcb.footprints for p in pcb.footprints[r].pads if p.net_id}
    by_net = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name and i in there})
    wide = max(by_net.values(), default=0.0)
    if wide <= clearance + 1e-9:
        return clearance, None
    return _num(wide), (f"the widest net class with a net on the ball arrays ({wide:g} mm): the "
                        f"bus step lays every lane at one clearance, and --board-rules keeps "
                        f"every class at its own")


#: A pour the board already has, of a planned net on its planned layer, that
#: covers at least this share of the board is that plane as the designer drew
#: it; a smaller one is a local fill.
PLANE_POUR_SHARE = 0.5


def _polygon_area(poly):
    return abs(sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2)
                   in zip(poly, list(poly[1:]) + list(poly[:1])))) / 2.0


def kept_pours(planes, zones, board_area, regions=()):
    """The planned (net, layer) planes the board has already poured, for the
    planes step to keep as drawn (its outline, its holes, its setback from
    the edge) rather than redraw to the board's bounds; [] to redraw them
    all. A planned plane whose only same-net pour on its layer is a local
    fill (under PLANE_POUR_SHARE of the board) needs the full pour, and the
    step keeps all or none, so then none is kept. A planned REGION (of
    REGIONS: a net poured as a region of a layer, spread_pours) is a local
    fill by design: any pour of it is it as drawn. ZONES are the board's own
    pours (no footprint's, no teardrop)."""
    if not board_area:
        return []
    share = {}
    for z in zones:
        key = (z.net_name, z.layer)
        if key in planes:
            share[key] = max(share.get(key, 0.0), _polygon_area(z.polygon) / board_area)
    if any(s < PLANE_POUR_SHARE for k, s in share.items() if k not in regions):
        return []
    return sorted(share)


def _board_area(board_info):
    if len(board_info.board_outline or ()) >= 3:
        return _polygon_area(board_info.board_outline)
    b = board_info.board_bounds
    return (b[2] - b[0]) * (b[3] - b[1]) if b else 0.0


def _board_rule_sizes(rules, floor):
    """The sizes a --board-rules run routes at: the board's Default net class
    (clearance, track width, via, diff-pair gap and width), each held at the
    board's own Board Setup minimums (rules.min_*), the via grown to the
    minimum annular ring. A value the board does not declare falls back to the
    fab-floor one in `floor`. -> dict(clearance, track, via, drill, pair_gap,
    pair_width)."""
    d = (rules.get('classes') or {}).get('Default') or {}
    c = rules.get('constraints') or {}

    def pos(*vals):
        vs = [float(v) for v in vals if v]
        return max(vs) if vs else None
    clearance = d.get('clearance') or c.get('min_clearance') or floor['clearance']
    track = pos(d.get('track_width'), c.get('min_track_width')) or floor['track']
    via = pos(d.get('via_diameter'), c.get('min_via_diameter')) or floor['via']
    drill = pos(d.get('via_drill'), c.get('min_through_hole_diameter')) or floor['drill']
    ring = c.get('min_via_annular_width')
    if ring and (via - drill) / 2.0 < float(ring) - 1e-9:
        via = drill + 2.0 * float(ring)
    return dict(clearance=_num(clearance), track=_num(track), via=_num(via), drill=_num(drill),
                pair_gap=_num(d.get('diff_pair_gap') or floor['pair_gap']),
                pair_width=_num(d.get('diff_pair_width') or floor['pair_width']))


def custom_rule_floors(board, pcb, layers):
    """What the board's own rules file (its sibling .kicad_dru) holds every
    copper the chain lays to: {'track': (mm, rule) -- the narrowest track_width
    minimum a custom rule sets for a net of two or more pads on a copper layer
    (design_rules.DesignRules, KiCad's precedence), when such a rule binds
    every one; 'clearance': (mm, None) -- the smallest clearance of the layer
    rules every step routes to (kicad_dru.read_board_layer_clearances), when
    they cover every copper layer; 'via': DesignRules.via_meeting_rules, a via
    (diameter, drill) raised as far as the board's via rules require;
    'fanout_track': (mm, rule) -- the widest of the per-layer floors, each the
    narrowest minimum a custom rule sets for every net on that layer: the one
    width a fanout draws on any layer it may use}. A kind nothing binds
    everywhere is left out; {} without a rules file."""
    if not os.path.isfile(os.path.splitext(board)[0] + '.kicad_dru'):
        return {}
    from design_rules import DesignRules
    from kicad_dru import read_board_layer_clearances
    out = {}
    try:
        with contextlib.redirect_stdout(sys.stderr):
            dr = DesignRules.from_project(pcb, board, copper_layers=list(layers))
        per_layer = {layer: None for layer in layers}   # False: a net it leaves unbound
        for nid, net in pcb.nets.items():
            if not nid or len(net.pads) < 2:
                continue
            for layer in layers:
                if per_layer[layer] is False:
                    continue
                c = dr.resolve('track_width', dr.item_for_net(nid, 'track', layer), None, layer)
                if c.min is None or c.min_rule is None:
                    per_layer[layer] = False
                elif per_layer[layer] is None or c.min < per_layer[layer][0]:
                    per_layer[layer] = (_num(c.min), c.min_rule)
        bound = [v for v in per_layer.values() if v]
        if bound and len(bound) == len(per_layer):
            out['track'] = min(bound)
        if bound:
            out['fanout_track'] = max(bound)
        lmap, _ = read_board_layer_clearances(board, list(layers))
        if layers and all(l in lmap for l in layers):
            out['clearance'] = (_num(min(lmap[l] for l in layers)), None)
        if dr.via_floors(0):
            out['via'] = dr.via_meeting_rules
    except Exception as e:                                      # noqa: BLE001
        print(f"AUTOROUTE: the board's .kicad_dru not read for the chain's sizes ({e})",
              flush=True)
        return {}
    return out


def _raise_to_rules(sizes, floors):
    """SIZES (a dict of clearance, track, via, drill, pair_gap, pair_width;
    any subset) with each raised to the custom-rule floor FLOORS sets for it
    (custom_rule_floors): a track or a pair's width to its track floor, a
    clearance or a pair's gap to its clearance floor, the via as far as the
    via rules require. Never lowered."""
    out = dict(sizes)
    pairs = (('track', 'track'), ('pair_width', 'track'),
             ('clearance', 'clearance'), ('pair_gap', 'clearance'))
    for key, kind in pairs:
        if key in out and kind in floors and floors[kind][0] > out[key] + 1e-9:
            out[key] = floors[kind][0]
    if 'via' in out and 'drill' in out and floors.get('via'):
        out['via'], out['drill'] = (_num(x) for x in floors['via'](out['via'], out['drill']))
    return out


def _floor_pair_sizes(eff):
    """(pair_gap, pair_width) at the fab floor EFF (effective_floors): the
    floor's clearance and track, each at least 0.1 mm."""
    return (_num(max(0.1, _num(eff['drc_clearance']))),
            _num(max(0.1, _num(max(eff['fab_track_width'], 0.1)))))


def pair_step_sizes(board, board_rules=False):
    """(width, gap): the track and P/N gap the chain's pair step routes a
    differential pair at on BOARD -- analyze's pair_width and pair_gap, read
    the same way: the fab floor's (_floor_pair_sizes), or with BOARD_RULES the
    board's Default class's diff-pair width and gap (_board_rule_sizes), each
    raised to the board's custom rules (custom_rule_floors). The
    bus step lays the teeth of a served array's pairs at them, so the pair
    step goes on from a tooth as a pair."""
    from list_nets import read_design_rules, effective_floors
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    n_layers = len(pcb.board_info.copper_layers)
    rules = read_design_rules(board)
    eff = rules.get('effective') or effective_floors(rules.get('constraints') or {}, n_layers)
    gap, width = _floor_pair_sizes(eff)
    if board_rules:
        br = _board_rule_sizes(rules, dict(clearance=_num(eff['drc_clearance']),
                                           track=_num(max(eff['fab_track_width'], 0.1)),
                                           via=0.0, drill=0.0, pair_gap=gap, pair_width=width))
        gap, width = br['pair_gap'], br['pair_width']
    up = _raise_to_rules(dict(pair_gap=gap, pair_width=width),
                         custom_rule_floors(board, pcb, list(pcb.board_info.copper_layers)))
    return up['pair_width'], up['pair_gap']


def analyze(board, finish=False, plane_cost=PLANE_LAYER_COST, board_rules=False,
            floor_first=False, keep_placement=False, bus_step=None):
    """The board read for the chain. BUS_STEP (None: routing_defaults.BUS_STEP,
    the --bus-step default) asks the bus step for the board's buses (step 2a);
    off, the analysis carries no bus record and the plan no bus step."""
    if bus_step is None:
        bus_step = routing_defaults.BUS_STEP
    from kicad_parser import parse_kicad_pcb, pour_zones
    from list_nets import (read_design_rules, effective_floors,
                           find_power_nets, find_differential_pairs,
                           power_pin_parts, power_net_order, route_group_steps)

    pcb = parse_kicad_pcb(board)
    layers = list(pcb.board_info.copper_layers)
    n_layers = len(layers)
    rules = read_design_rules(board)
    eff = rules.get('effective') or effective_floors(rules.get('constraints') or {}, n_layers)

    # The deepest floor the fab reaches (#1522): where --floor-first starts
    # every step, and the last size rung of the default ladder.
    clearance = _num(eff['drc_clearance'])
    track = _num(max(eff['fab_track_width'], 0.1))
    via, drill = _num(eff['working_via_diameter']), _num(eff['working_via_drill'])
    fine_via, fine_drill = _num(eff['fine_via_diameter']), _num(eff['fine_via_drill'])
    pair_gap, pair_width = _floor_pair_sizes(eff)
    floor = dict(name='floor', clearance=clearance, track=track)
    rungs = [floor]
    if not (board_rules or floor_first):
        # #2021: a board's net classes are aspirational unless --board-rules
        # says they are the user's own, so the plan skill routes at the fab
        # floor rather than at the class: start at the standard tier (what
        # route.py's --fab-tier auto starts at), then the deepest floor, each
        # rung strictly narrower than the one before.
        std = eff.get('fab') or {}
        std_r = dict(name='standard',
                     clearance=_num(max(std.get('clearance') or clearance, clearance)),
                     track=_num(max(std.get('track_width') or track, track)))
        rungs = [std_r] if (std_r['clearance'], std_r['track']) != (
            floor['clearance'], floor['track']) else []
        rungs.append(floor)
        clearance, track = rungs[0]['clearance'], rungs[0]['track']
    if board_rules:
        # --board-rules: the board's own declared rules instead of the fab
        # floor; no via smaller than the board allows, so the fine via is the
        # working one (a fanout that cannot escape at it is left to the route
        # step, which routes the part from its pads).
        br = _board_rule_sizes(rules, dict(clearance=clearance, track=track,
                                           via=via, drill=drill, pair_gap=pair_gap,
                                           pair_width=pair_width))
        clearance, track, via, drill = br['clearance'], br['track'], br['via'], br['drill']
        fine_via, fine_drill = via, drill
        pair_gap, pair_width = br['pair_gap'], br['pair_width']
        rungs = [dict(name='board', clearance=clearance, track=track)]
    # The board's own rules file binds every copper the chain lays: every size
    # rung -- the first, which every step starts at, and the narrower ones it
    # descends to -- the via, the fine via and a pair's sizes meet what its
    # custom rules hold all the nets to. A rung held to the one above it goes.
    rule_floors = custom_rule_floors(board, pcb, layers)
    up = _raise_to_rules(dict(clearance=clearance, track=track, via=via, drill=drill,
                              pair_gap=pair_gap, pair_width=pair_width), rule_floors)
    held = []
    for k, r in enumerate(rungs):
        h = _raise_to_rules(dict(clearance=r['clearance'], track=r['track']), rule_floors)
        nr = dict(r, clearance=h['clearance'], track=h['track'])
        if not k and (nr['clearance'], nr['track']) != (r['clearance'], r['track']):
            nr['name'] = 'rules'
        if not held or (nr['clearance'], nr['track']) != (held[-1]['clearance'], held[-1]['track']):
            held.append(nr)
    rungs = held
    fv = _raise_to_rules(dict(via=fine_via, drill=fine_drill), rule_floors)
    fine_via, fine_drill = fv['via'], fv['drill']
    clearance, track, via, drill = up['clearance'], up['track'], up['via'], up['drill']
    pair_gap, pair_width = up['pair_gap'], up['pair_width']

    pairs = []
    for pr in find_differential_pairs(pcb) or []:
        p, n = (pr[0], pr[1]) if isinstance(pr, (tuple, list)) else (pr.p, pr.n)
        pairs += [getattr(p, 'name', p), getattr(n, 'name', n)]

    # Name-matched grounds and supplies, not find_power_nets' pad-count
    # candidates: those include keyboard matrix rows and unconnected pins.
    gnd, vcc, _cand = find_power_nets(pcb)
    # A rail no pattern names (V+, /CM5_3V3, /M2_3v3) still carries power
    # pins of two or more parts; power pins of one part are that part's own
    # supply tap, an enable or a connector's misdeclared pins, and a diff
    # pair is a pair whatever its pins say.
    named = {n for n, _ in gnd + vcc} | set(pairs)
    vcc = vcc + [(n.name, len(n.pads)) for n in pcb.nets.values()
                 if n.name and n.name not in named
                 and len(power_pin_parts(n)) >= 2]
    real = lambda t: t[1] >= 3 and not t[0].lower().startswith('unconnected-')
    # ties by name, never by board file order (#1755)
    gnd = sorted(filter(real, gnd), key=power_net_order)
    rails = sorted(filter(real, vcc), key=power_net_order)
    census = fanout_census(pcb)
    planes = []                         # [(net, layer)]
    regions = []                        # the rails poured as regions of the rail layer
    supplies, pour_said = [], {}        # the other supplies the planes step pours (poured_supplies)
    if gnd:
        if n_layers >= 4:
            at = plane_layers(n_layers)
            nets = [gnd[0][0]] * len(at)
            if rails and rails[0][1] >= RAIL_PLANE_PADS and len(nets) > 1:
                nets[1] = rails[0][0]
                regions = shared_rails(pcb, rails[1:], census)
            planes = [(n, layers[i]) for n, i in zip(nets, at)]
            planes += [(n, layers[at[1]]) for n in regions]
            from poured_supplies import poured_supplies, supplies_lines
            supplies, pour_said = poured_supplies(pcb, n_layers, track, clearance, skip=set(nets) | set(regions))
            for line in supplies_lines(supplies, pour_said):
                print(f'AUTOROUTE: {line}', flush=True)
        else:
            planes.append((gnd[0][0], layers[-1]))
    # route_planes takes EXACT names: a name argparse cannot carry stays a
    # power net (passed as a pattern) instead of a plane.
    planes = [(n, l) for n, l in planes if _exact_ok(n)]
    regions = [(n, l) for n, l in planes if n in regions]
    supplies = [n for n in supplies if _exact_ok(n)]
    keep = kept_pours(planes, [z for z in pour_zones(pcb.zones)
                               if not z.in_footprint and z.net_name],
                      _board_area(pcb.board_info), regions=regions)
    plane_nets = list(dict.fromkeys(n for n, _ in planes))
    power_nets = plane_nets + [n for n, _ in rails if n not in plane_nets]
    power_nets += [n for n, _ in gnd[1:] if n not in power_nets]

    if finish:
        # The board's own pours: their nets are power nets, and an INNER
        # layer carrying one is a plane the signals should keep off. Teardrops
        # are zones too, but routing output on a signal net, not a pour.
        zones = [z for z in pour_zones(pcb.zones) if not z.in_footprint and z.net_name]
        planes = sorted({(z.net_name, z.layer) for z in zones})
        plane_nets = sorted({n for n, _ in planes})
        power_nets = plane_nets + [n for n, _ in rails if n not in plane_nets]
        power_nets += [n for n, _ in gnd if n not in power_nets]
    solid = {l for _, l in planes if l not in (layers[0], layers[-1])}
    if n_layers == 2:
        layer_costs = [1.0, 1.5]
    else:
        layer_costs = [plane_cost if l in solid else 1.0 for l in layers]

    parts = sorted((ref, tool, pitch) for ref, (tool, pitch, _w) in census.items() if tool)
    fanout_why = {ref: census[ref][2] for ref, _t, _p in parts}
    not_fanned = sorted(
        ({'ref': ref, 'pads': n, 'why': census[ref][2]}
         for ref, fp in pcb.footprints.items() if not census[ref][0]
         for n in [sum(1 for p in fp.pads if p.pad_type != 'np_thru_hole')]
         if n >= NOT_FANNED_MIN_PADS),
        key=lambda d: (-d['pads'], d['ref']))
    # The buses, on a board with a ball array: the bus step routes them whole
    # on the poured board, before the fanouts (not on a board --finish takes,
    # and only with --bus-step).
    extra = {}
    by_bus = False
    if not finish and bus_step:
        bus = bus_census(board, pcb, census, clearance, track, via, drill,
                         fine_via, fine_drill, keep_placement=keep_placement,
                         board_rules=board_rules)
        if bus is not None:
            extra['bus'] = bus
            by_bus = bool(bus.get('buses') and not bus.get('missing'))
    # A fine-pitch part routes the board on the fine grid, unless every such
    # part is a four-sided package whose pins are on the coarse grid or can
    # be nudged onto it (lattice_plan): then it is fanned out on the coarse
    # grid, and the board routes there when every escape ends on it
    # (run_plan decides, after the fanouts).
    fine_parts = [(ref, t) for ref, t, p in parts if p <= GRID_FINE_PITCH]

    def lattice(fr_):
        """lattice_plan in the frame FR_ (None: the board's own)"""
        return (lattice_plan(pcb, fine_parts, GRID_COARSE, may_move=not keep_placement,
                             origin=(fr_['dx'], fr_['dy']) if fr_ else (0.0, 0.0))
                if fine_parts and not finish else ({}, ''))
    # The chain routes in the frame of the ball arrays it routes through
    # (field_frame): those the bus step serves and every other it fans out,
    # the fine-pitch parts' pins put on the grid of that frame. After a bus
    # step, the frame of the coarse grid. Without one, the frame of the grid
    # the board routes on, never at the cost of the coarse grid: when the
    # fine-pitch parts' pins can go onto the coarse grid in the board's own
    # frame but not in the arrays', the board routes coarse in its own; when
    # in neither, it routes fine, in the arrays' frame of the fine grid. A
    # part may also be refused its move (place_pose, at run time): the board's
    # own frame is then the one it routes in (own_frame, run_plan).
    arrays = {} if finish else field_vias(extra['bus']['arrays'] if by_bus else [],
                                          extra['bus']['via'] if by_bus else None, parts, via, fine_via)
    fr = field_frame(pcb, arrays, track, clearance) if arrays else None
    moves, fine_why = lattice(fr)
    own = None
    if fr and not by_bus:
        moves0, why0 = lattice(None)
        fine_fr = field_frame(pcb, arrays, track, clearance, grid=GRID_FINE)
        if moves is None:
            fr, moves, fine_why = (None, moves0, why0) if moves0 is not None else (fine_fr, None, why0)
        elif moves:
            own = {'moves': moves0, 'frame': fine_fr, 'fine_why': why0}
    if fr:
        extra['frame'] = fr

    def posed(mv):
        """MV ({ref: [dx, dy]}) with each part's pose: {ref: [dx, dy, x, y, rot]}"""
        return {ref: d + [pcb.footprints[ref].x, pcb.footprints[ref].y, pcb.footprints[ref].rotation]
                for ref, d in (mv or {}).items()}
    if own is not None:
        # the plan in the board's own frame, when the align the frame needs is refused (run_plan): its moves
        # (None: none puts its pins on the coarse grid), and FRAME, the arrays' frame of the fine grid, the one the
        # board routes in when it routes fine
        extra['own_frame'] = dict(own, moves=None if own['moves'] is None else posed(own['moves']))
    grid = GRID_FINE if moves is None else GRID_COARSE
    lattice_parts = [ref for ref, _t in fine_parts] if moves is not None else []
    n_nets = sum(1 for n in pcb.nets.values() if n.name and len(n.pads) >= 2)
    congested = n_nets > CONGESTED_NETS or any(t == 'bga' and p <= 0.8 for _, t, p in parts)

    # Every net the chain names by pattern, with the pattern that selects it
    # alone on this board. A net no pattern isolates is left out of the
    # lists that name it (a diff pair goes as a pair) and reported.
    names = sorted({n.name for n in pcb.nets.values() if n.name})
    globs, unnamed = {}, []
    for n in dict.fromkeys(plane_nets + power_nets + pairs + supplies):
        g = _glob(n)
        if _selects_exactly(g, n, names):
            globs[n] = g
        else:
            unnamed.append(n)
    if unnamed:
        print(f"AUTOROUTE: no pattern selects only {', '.join(unnamed)} on this "
              f"board; left out of the power, exclusion and pair lists", flush=True)
    power_nets = [n for n in power_nets if n in globs]
    supplies = [n for n in supplies if n in globs]
    # the width each route step asks of a power net: what the board asks of it
    # (a supply the planes step pours, too)
    widths = rail_widths(pcb, list(dict.fromkeys(power_nets + supplies)), board)
    pairs = [n for i in range(0, len(pairs) - 1, 2) for n in pairs[i:i + 2]
             if pairs[i] in globs and pairs[i + 1] in globs]

    return dict(layers=layers, clearance=clearance, track=track, via=via,
                drill=drill, fine_via=fine_via, fine_drill=fine_drill,
                pair_gap=pair_gap, pair_width=pair_width, board_rules=bool(board_rules),
                floor_first=bool(floor_first), bus_step=bool(bus_step), size_rungs=rungs,
                planes=planes, kept_pours=[] if finish else keep,
                regions=[] if finish else regions,
                supplies=[] if finish else supplies, supplies_said={} if finish else pour_said,
                plane_nets=plane_nets, power_nets=power_nets, power_widths=widths,
                layer_costs=layer_costs, parts=parts, grid=grid,
                # the fine-pitch parts whose fanout must end every escape on
                # the grid for the board to route there, the moves that put
                # their pins on it ({ref: [dx, dy, x, y, rot]}), and why a
                # board routes on the fine grid from the start
                lattice_parts=lattice_parts,
                moves=posed(moves),
                fine_why=fine_why,
                congested=congested, n_nets=n_nets, pair_nets=pairs,
                globs=globs,
                # a .kicad_dru rule keeping groups of nets apart: each route
                # pass routes them in these steps, in this order ([] = one call)
                route_groups=route_group_steps(pcb, board),
                # Why, for a reader (AUTOROUTE_PLAN, the plugin's tab): where
                # the rules came from, why each part is fanned out or not,
                # and the grounds and rails found by name and power pins.
                rules_source=(os.path.basename(rules['source']) if rules.get('source')
                              else None),
                # the floors the board's .kicad_dru holds every net to, which
                # the sizes above were raised to (custom_rule_floors)
                custom_floors={k: list(v) for k, v in rule_floors.items()
                               if k in ('track', 'clearance', 'fanout_track')},
                fanout_why=fanout_why, not_fanned=not_fanned,
                grounds=[n for n, _ in gnd], rails=[n for n, _ in rails],
                unselectable=unnamed, **extra)


# --------------------------------------------------------------------------
# Running steps


#: Prints the nets check_connected leaves incomplete (unrouted or broken),
#: one JSON list on its own line; run in a child so its output and state stay
#: out of this process.
_CONN_PROBE = (
    "import contextlib, io, json, sys\n"
    "sys.path.insert(0, sys.argv[1])\n"
    "from check_connected import run_connectivity_check\n"
    "with contextlib.redirect_stdout(io.StringIO()):\n"
    "    issues = run_connectivity_check(sys.argv[2], quiet=True)\n"
    "print('AUTOROUTE_OPEN: ' + json.dumps(sorted({i['net_name'] for i in issues"
    " if i.get('net_name')})))\n")


def _recorded_clearance(board):
    """The clearance BOARD's .kicad_pro records, or None. check_drc grades at
    the board's own recorded floors when there is one -- copper a step routed
    below the chain's clearance (a fine tap) is legal there -- and only
    otherwise at the chain's clearance, as the corpus grader does."""
    from fix_kicad_drc_settings import project_copper_clearance
    try:
        with open(board[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
            return project_copper_clearance(json.load(fh))
    except (OSError, ValueError):
        return None


def _child_env():
    env = dict(os.environ)
    env.pop('REDO_MANIFEST', None)   # the parent records the one invocation
    return env


def emit(token, payload):
    """One machine-readable line: TOKEN, a colon, PAYLOAD as JSON."""
    print(f"{token}: " + json.dumps(payload, sort_keys=True, default=str), flush=True)


#: Lines of a failed step's log its ending event carries.
ERROR_TAIL_LINES = 15

#: Fault injection for the tests of a failed step (this file's and the
#: plugin tab's): the steps named in KRT_AUTOROUTE_FAIL_STEPS (tags, comma
#: separated) run a stand-in that prints FAIL_STEP_MESSAGE and exits 3, so
#: the chain's failure path runs on a real board. Unset, nothing changes.
FAIL_STEPS_ENV = 'KRT_AUTOROUTE_FAIL_STEPS'
FAIL_STEP_MESSAGE = 'step failed on purpose (KRT_AUTOROUTE_FAIL_STEPS)'


def _fail_steps():
    return {s.strip() for s in os.environ.get(FAIL_STEPS_ENV, '').split(',') if s.strip()}

#: place_fanout_clearance's own summary line (pinned byte for byte by its
#: tests); it prints a JSON_SUMMARY only when given an intent.
_DECAP_MOVED = re.compile(r'^Moved (\d+) cap\(s\); resolved (\d+)/(\d+) initial '
                          r'violations; (\d+) unresolved', re.M)


def _tail(text, n=ERROR_TAIL_LINES):
    lines = [ln for ln in (text or '').splitlines() if ln.strip()]
    return lines[-n:]


def bus_summary_path(out):
    """The summary route_bus writes for its OUT: <OUT stem>.bus/summary.json."""
    return out[:-len('.kicad_pcb')] + '.bus/summary.json'


def bus_events_path(out):
    """The progress events route_bus writes for its OUT (awx/bus_events.py):
    <OUT stem>.bus/events.jsonl, one JSON object a line from every process of
    the step -- named in the bus step's AUTOROUTE_STEP events as `events`, so
    the Autorouter tab follows the step while it runs."""
    return out[:-len('.kicad_pcb')] + '.bus/events.jsonl'


def bus_grade_fields(line):
    """{lanes, vias, copper, connected, open, drc, walled} from a bus's BUS grade
    line (`BUS U1->U2 ... lanes=34/34 ... open=0 | on the board: vias=..
    copper=..mm connected=1 drc=0 ... walled=0 ...`): the lanes laid, the bus's
    own nets left open, and the rest as graded on the board the step handed on."""
    if not line:
        return {}
    head, _, board = line.partition('| on the board:')
    got = dict(re.findall(r'(\w+)=(\S+)', head))
    got.update(re.findall(r'(\w+)=(\S+)', board))
    return {k: got[k] for k in ('lanes', 'vias', 'copper', 'connected', 'open', 'drc',
                                'walled') if k in got}


def step_summary(kind, text, summary, summary_min):
    """(summary dict, one-line result) for a finished step of tool KIND, from
    its log TEXT and the JSON_SUMMARY / JSON_SUMMARY_MIN it printed: the
    numbers a reader needs to judge the step, not the whole summary."""
    s = summary or {}
    if kind in ('bga', 'qfn'):
        d = {k: s[k] for k in ('requested', 'escaped', 'failed', 'escape_method',
                               'via_size', 'via_drill') if k in s}
        d['grazes'] = rung_grazes(s)
        d['unescaped_nets'] = len(s.get('unescaped_nets') or ())
        if not s:
            return d, 'no fanout summary printed'
        return d, (f"escaped {d.get('escaped', 0)}/{d.get('requested', 0)}, "
                   f"{d.get('failed', 0)} dropped, {d['grazes']} graze(s)")
    if kind == 'bus':
        buses = [dict(bus=f"{b.get('src')}->{b.get('dest')}", exit=b.get('exit'),
                      **bus_grade_fields(b.get('grade')))
                 for b in s.get('buses') or ()]
        d = {'exit': s.get('exit'), 'buses': buses}
        if not s:
            return d, 'no bus summary written'
        if not buses:
            return d, 'no bus routed: the board handed on as it came'
        walled = sum(int(b.get('walled') or 0) for b in buses)
        return d, (f"{sum(b['exit'] == 0 for b in buses)}/{len(buses)} bus(es) handed on "
                   f"routed, " + ', '.join(f"{b['bus']} lanes {b.get('lanes', '?')}"
                                           for b in buses)
                   + (f", {walled} ball(s) walled in" if walled else ''))
    if kind == 'planes':
        zones = [f"{z.get('net')} on {z.get('layer')}" for z in s.get('plane_zones') or ()]
        d = {'zones': zones, 'status': s.get('status')}
        return d, ('poured ' + ', '.join(zones)) if zones else 'no zone poured'
    if kind == 'pose':
        if not s:
            return {}, 'no pose summary printed'
        refs = [str(m.get('ref', m)) if isinstance(m, dict) else str(m)
                for m in s.get('moved') or ()]
        d = {'moved': len(refs), 'moved_refs': refs, 'legal': s.get('legal')}
        return d, (f"moved {', '.join(refs) or 'nothing'}"
                   + (f", legal {d['legal']}" if d['legal'] is not None else ''))
    if kind == 'decap':
        m = _DECAP_MOVED.search(text or '')
        if not m:
            if 'No caps moved' in (text or ''):
                # its early exit: no fanout via on the board to clear caps off
                return {'moved': 0}, 'moved 0 caps: no fanout via to clear them off'
            return {}, 'no summary line'
        d = dict(zip(('moved', 'resolved', 'initial', 'unresolved'),
                     map(int, m.groups())))
        return d, (f"moved {d['moved']} cap(s), resolved {d['resolved']}/"
                   f"{d['initial']}, {d['unresolved']} unresolved")
    if kind == 'diff':
        if not s:
            if 'nothing to route' in (text or ''):
                return {}, 'nothing to route: every pair already connected'
            return {}, 'no summary printed'

        def n(k):
            return len(s.get(k) or ())
        d = {'routed': n('routed_diff_pairs'), 'failed': n('failed_diff_pairs'),
             'single_ended': n('single_ended_diff_pairs'),
             'uncoupled': n('uncoupled_diff_pairs'),
             'followup_nets': list(s.get('single_ended_followup_nets') or ()),
             'vias': s.get('total_vias')}
        return d, (f"{d['routed']} pair(s) routed, {d['failed']} failed"
                   + (f", {d['single_ended']} left to the route step"
                      if d['single_ended'] else ''))
    if kind == 'frame':
        said = [ln for ln in (text or '').splitlines() if ln.startswith('board_frame: ')]
        return {}, said[-1][len('board_frame: '):] if said else 'no line printed'
    if kind == 'strips':
        m = re.search(r'^POUR_STRIPS: (\{.*\})$', text or '', re.M)
        if not m:
            return {}, 'no line printed'
        d = json.loads(m.group(1))
        n = len(d['pieces'])
        return {'strips': d['strips'], 'pieces': n}, (
            f"{d['strips']} strip(s) of ground laid for {n} piece(s) of pours that hang by too little" if n
            else 'no piece of a pour hangs by too little')
    if kind == 'route':
        m = summary_min or {}
        d = {k: m[k] for k in ('routed', 'failed', 'vias', 'failed_single',
                               'open_single', 'multipoint_deficit') if k in m}
        if 'pad_pairs_open' in m:
            d['open_nets'] = list((m['pad_pairs_open'] or {}).get('nets') or ())
        if not m:
            return d, 'no route summary printed'
        return d, (f"routed {d.get('routed', 0)}, {d.get('failed', 0)} failed, "
                   f"{d.get('vias', 0)} via(s)")
    return {}, ''


class ChainEvents:
    """A chain's event side: the steps that started, the planned steps that
    will not and why, the decisions it made, and a step whose ending waits on
    its grade. Its state is made on first use, so a scripted chain in a test
    gets it by inheriting this class alone."""

    held = None                     # a step whose ending waits on its grade

    @property
    def started(self):              # tags with a `running` event
        return self.__dict__.setdefault('_started', set())

    @property
    def skipped(self):              # planned tag -> why it did not run
        return self.__dict__.setdefault('_skipped', {})

    @property
    def decisions(self):            # AUTOROUTE_DECISION payloads, in order
        return self.__dict__.setdefault('_decisions', [])

    def skip(self, tag, reason):
        """A planned step that will not run, and why (emitted by main)."""
        self.skipped.setdefault(tag, reason)

    def decide(self, tag, kept, why, **extra):
        """A choice the chain made about step TAG -- the fanout rung it kept,
        a re-fan or route pass kept or not -- and why: AUTOROUTE_DECISION."""
        self.end_step()
        d = dict(extra, tag=tag, kept=kept, why=why)
        self.decisions.append(d)
        emit('AUTOROUTE_DECISION', d)

    def end_step(self, result=None, **extra):
        """Emit the held step's ending, with RESULT and EXTRA (a grade)."""
        ev, self.held = self.held, None
        if ev is None:
            return
        if result is not None:
            ev['result'] = result
        ev.update(extra)
        self.steps[ev.pop('_index')].update(
            {k: ev[k] for k in ('result', 'kept') if k in ev})
        emit('AUTOROUTE_STEP', ev)


class Chain(ChainEvents):
    def __init__(self, board, work, clearance=None, baseline=None):
        self.work = work
        self.cur = os.path.abspath(board)
        self.n = 0
        self.steps = []
        self.last_iterations = None
        self.clearance = clearance
        self.baseline = baseline
        # the chain input's declared minimum clearance, which a relaxed
        # class is measured against (#2060)
        self.board_min = declared_min_clearance(baseline) if baseline else None
        # settings of the shared router the steps from here on run with (the bus chain's, once a bus step is kept:
        # run_plan); one the environment already sets is kept as it is (child_env)
        self.env = {}
        # the frame the fanouts and every step after them route in (field_frame, enter_frame), None in the board's own
        self.frame = None

    def grade(self, board):
        """{'open': n, 'open_nets': [...], 'drc': n} for BOARD, or None when a
        checker could not grade it.

        open: the nets check_connected reports unrouted or broken, every one
        (no capped name list, no pad counts), with its KiCad cross-check off
        so the same board always grades the same. drc: check_drc's real
        violations at the board's recorded floors (else the chain's
        clearance), the chain's input as baseline."""
        env = _child_env()
        env['KICAD_NO_GRADE_RECONCILE'] = '1'
        r = subprocess.run([sys.executable, '-X', 'utf8', '-c', _CONN_PROBE, HERE, board],
                           capture_output=True, text=True, env=env)
        m = re.search(r'^AUTOROUTE_OPEN: (\[.*\])$', r.stdout, re.M)
        if r.returncode != 0 or not m:
            print(f"  grade: check_connected failed on {os.path.basename(board)}",
                  flush=True)
            return None
        open_nets = json.loads(m.group(1))
        d = self.check_drc(board)
        if d is None:
            return None
        ungraded = ungraded_rule_names(d)
        return {'open': len(open_nets), 'open_nets': open_nets, 'drc': int(d['violations']),
                'drc_by_type': dict(d.get('by_type') or {}),
                'drc_items': _named_items(d),
                # #2060: what the count is not -- the .kicad_dru rules it
                # left ungraded, and the classes it graded relaxed
                'ungraded_rules': len(ungraded), 'ungraded_rule_names': ungraded,
                'relaxed_rules': relaxed_rules(board, self.board_min)}

    def check_drc(self, board):
        """check_drc's JSON report for BOARD at the board's recorded floors
        (else the chain's clearance), the chain's input as baseline; None when
        it could not grade."""
        fd, jpath = tempfile.mkstemp(suffix='.json', dir=self.work)
        os.close(fd)
        argv = [sys.executable, '-X', 'utf8', os.path.join(HERE, 'check_drc.py'),
                board, '--quiet', '--json', jpath]
        if self.clearance is not None and _recorded_clearance(board) is None:
            argv += ['--clearance', str(self.clearance)]
        if self.baseline:
            argv += ['--baseline', self.baseline]
        subprocess.run(argv, capture_output=True, text=True, env=_child_env())
        try:
            with open(jpath) as fh:
                d = json.load(fh)
            int(d['violations'])
            return d
        except (OSError, ValueError, KeyError, TypeError):
            print(f"  grade: check_drc failed on {os.path.basename(board)}", flush=True)
            return None
        finally:
            os.remove(jpath)

    def drc_nets(self, board):
        """The nets named in BOARD's DRC violations that involve a track or
        via -- copper a routing step lays -- or None when ungraded. An item
        check_drc accepts (a protected via in a pad) is no violation."""
        d = self.check_drc(board)
        if d is None:
            return None
        return {n for it in d.get('items') or []
                if not it.get('accepted')
                and any(k in it.get('type', '') for k in ('segment', 'via', 'track'))
                for n in (it.get('net1'), it.get('net2')) if n}

    def child_env(self):
        """A step's environment: this process's, with the chain's own settings (`env`) where it sets none"""
        env = _child_env()
        env.update({k: v for k, v in self.env.items() if k not in os.environ})
        return env

    def run(self, kind, args, tag, parent=None, hold=False):
        """Run one tool from the current board to a fresh output; returns
        (output path or None, JSON_SUMMARY dict or None, JSON_SUMMARY_MIN).
        ``last_iterations`` is the router iterations its JSON_SUMMARY lines
        report, summed -- the same effort count the replay harness uses --
        or None when the run printed no JSON_SUMMARY at all.

        Emits the step's `running` event, and its ending -- unless HOLD and
        the step produced a board, when the caller ends it with end_step
        once it is graded. PARENT names the planned row a step the plan did
        not list belongs to (a fanout rung, a re-fan)."""
        self.end_step()
        self.n += 1
        out = os.path.join(self.work, f'step{self.n:02d}_{tag}.kicad_pcb')
        argv = [sys.executable, '-u', '-X', 'utf8', TOOLS[kind]] + \
            [a.replace('{IN}', self.cur).replace('{OUT}', out) for a in args]
        log = out[:-len('.kicad_pcb')] + '.log'
        ev = {'n': self.n, 'tag': tag, 'tool': kind, 'parent': parent,
              'cmd': [os.path.basename(TOOLS[kind])] + argv[5:], 'log': log,
              'board': out, 'input': self.cur}
        env = self.child_env()
        if kind == 'bus':
            # (its progress events, at the step's own default -- which it
            # starts empty -- and never in a BUS_EVENTS this process was given)
            env.pop('BUS_EVENTS', None)
            env.pop('BUS_EVENTS_BUS', None)
            ev['events'] = bus_events_path(out)
        self.started.add(tag)
        emit('AUTOROUTE_STEP', dict(ev, state='running', t=round(time.time(), 3)))
        if tag in _fail_steps():
            argv = [sys.executable, '-c', 'import sys; print("' + FAIL_STEP_MESSAGE
                    + '", file=sys.stderr); sys.exit(3)']
        t0 = time.time()
        with open(log, 'w') as fh:
            rc = subprocess.run(argv, cwd=self.work, stdout=fh,
                                stderr=subprocess.STDOUT, env=env).returncode
        seconds = round(time.time() - t0, 1)
        text = open(log, errors='replace').read()
        summary = summary_min = None
        self.last_iterations = None
        for m in re.finditer(r'^JSON_SUMMARY: (\{.*\})$', text, re.M):
            try:
                summary = json.loads(m.group(1))
            except ValueError:
                continue
            self.last_iterations = ((self.last_iterations or 0)
                                    + int(summary.get('total_iterations') or 0))
        m = re.search(r'^JSON_SUMMARY_MIN: (\{.*\})$', text, re.M)
        if m:
            try:
                summary_min = json.loads(m.group(1))
            except ValueError:
                pass
        if kind == 'bus':
            # route_bus prints no JSON_SUMMARY: its summary is a file by OUT
            try:
                with open(bus_summary_path(out), encoding='utf-8') as fh:
                    summary = json.load(fh)
            except (OSError, ValueError):
                summary = None
        ok = rc == 0 and os.path.exists(out)
        compact, result = step_summary(kind, text, summary, summary_min)
        if not ok:
            # A failed step's numbers describe no board the chain keeps.
            compact = {}
            result = ((f"exit code {rc}" if rc else "exit code 0 but no output board")
                      + "; the chain continues from the board before it")
        self.steps.append({'tool': kind, 'tag': tag, 'rc': rc, 'ok': ok,
                           'iterations': self.last_iterations,
                           'argv': argv[4:], 'log': os.path.basename(log),
                           'seconds': seconds, 'summary': compact,
                           'result': result})
        print(f"  [{self.n:02d}] {tag}: rc={rc}{'' if ok else ' (skipped)'}",
              flush=True)
        end = dict(ev, state='done' if ok else 'failed', rc=rc, seconds=seconds,
                   summary=compact, result=result, iterations=self.last_iterations,
                   t=round(time.time(), 3))
        if not ok:
            end['board'] = None
            end['error_tail'] = _tail(text)
        if hold and ok:
            self.held = dict(end, _index=len(self.steps) - 1)
        else:
            emit('AUTOROUTE_STEP', end)
        return (out if ok else None), summary, summary_min

    def accept(self, out):
        if out:
            self.cur = out


def bus_size_args(a):
    """The sizes the bus step is given (bus_step): its clearance -- the chain's as a ceiling, or with board rules the
    bus clearance and the board's own escalation --, the chain's track for its lanes and escapes, its via."""
    bus = a.get('bus') or {}
    return ((['--clearance', str(bus.get('clearance') or a['clearance']), '--escalation', 'board']
             if a.get('board_rules') else ['--clearance-ceiling', str(a['clearance'])])
            + ['--track-width', str(a['track']), '--fanout-track-width', str(a['track']),
               '--via-size', str(bus['via']), '--via-drill', str(bus['drill'])])


def supply_test(ch, a, board, extra=()):
    """THE BUS STEP'S OWN SUPPLY TEST of BOARD (awx/plane_supply.py, in a process of its own: it installs the step's
    rules): what the step's plan, on its bare arrays, answers for every poured ball at its sizes (bus_size_args) and
    each rung of its escalation -- its JSON, or None where it could not be read. EXTRA: more arguments for it."""
    path = board[:-len('.kicad_pcb')] + '.supply.json'
    argv = [sys.executable, '-u', '-X', 'utf8', os.path.join(REPO, 'awx', 'plane_supply.py'), board,
            *bus_size_args(a), '--json-out', path, *extra]
    with open(board[:-len('.kicad_pcb')] + '.supply.log', 'w') as fh:
        rc = subprocess.run(argv, cwd=ch.work, stdout=fh, stderr=subprocess.STDOUT, env=ch.child_env()).returncode
    if rc or not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)


def _seed_fed(pcb, net, layer, xy, balls):
    """a via of NET at XY on LAYER joins its net's pour there, not an island of it: the outline of its net's pour that
    fills at XY on LAYER (the highest fill priority of the net's there) holds another pad of the net than BALLS
    ('REF.PAD') -- a pocket round the place alone holds none"""
    from check_connected import point_in_polygon
    zs = [z for z in pcb.zones or () if z.net_name == net and z.layer == layer and len(z.polygon) >= 3
          and point_in_polygon(xy[0], xy[1], z.polygon)]
    if not zs:
        return False
    z = max(zs, key=lambda z: z.priority or 0)
    nid = z.net_id
    return any(point_in_polygon(p.global_x, p.global_y, z.polygon) for p in pcb.nets[nid].pads
               if f'{p.component_ref}.{p.pad_number}' not in balls) if nid in pcb.nets else False


def pour_args(a):
    """the pour tool's own arguments in plan A: its clearance, and how far it may descend"""
    return ['--clearance', str(a['clearance']), *(['--escalation', 'board'] if a.get('board_rules') else [])]


def rail_search(ch, ask):
    """each rail's layer on the board the chain stands on (rail_search.py, in a process of its own: it pours in memory
    with the pour tool's engine), ASK its question: its answer, or None where it gave none"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(ch.cur)
    ask = dict(ask, census={r: list(c) for r, c in fanout_census(pcb).items()})
    base = os.path.join(ch.work, f'step{ch.n:02d}_rails')
    with open(base + '.ask.json', 'w', encoding='utf-8') as fh:
        json.dump(ask, fh, indent=1)
    argv = [sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'rail_search.py'), ch.cur, base + '.ask.json',
            base + '.answer.json']
    with open(base + '.log', 'w') as fh:
        rc = subprocess.run(argv, cwd=ch.work, stdout=fh, stderr=subprocess.STDOUT, env=ch.child_env()).returncode
    if rc or not os.path.exists(base + '.answer.json'):
        return None
    with open(base + '.answer.json', encoding='utf-8') as fh:
        return json.load(fh)


def spread_pours(ch, a, out, pour):
    """The planes step's board to go on from: A's 'supplies' (poured_supplies: the supplies the board is to pour besides
    the plan's own) poured too, EACH RAIL ON THE LAYER WHERE THE WHOLE COSTS LEAST (rail_layers, which has the price: the
    joins of a rail that is not one piece, and what the tracks pay for the room it takes). OUT is the board the plan's
    own layering gave: the grounds' planes and the dominant rail, which stay where they are, and the regions of its
    layer. The rail layer -- a plane's neighbour -- or a spare inner layer (spare_pour_layers) for every other rail, a
    spare layer's as LOCAL pours (route_planes --local-layers: each round its own pads and spines, the rest of the layer
    bare for the tracks, the layer priced as a signal layer's) or, where that is cheaper, the whole layer given over to
    the rails: poured as the rail layer is, and a plane to every later step.

    The layering is searched for in a process of its own (rail_search: what rail_layers proposes, then a rail at a time
    on another layer while the price of the whole falls), and the one kept poured once, from the same input as OUT was,
    by POUR (planes, tag, parent). Where none can be poured OUT is kept as it is.
    A's planes, regions, plane and power nets and local layers are set to the layering kept, since every later step reads
    them."""
    fresh = list(a.get('supplies') or ())
    if not out or not fresh or a.get('kept_pours'):
        return out
    layers = a['layers']
    at = plane_layers(len(layers))
    if len(at) < 2:
        return out
    rail = layers[at[1]]
    base = [tuple(p) for p in a['planes']]
    grounds = set(a.get('grounds') or ())
    own = [n for n, l in base if l == rail and n not in grounds]
    dominant = own[0] if own else None
    # (a stack with three inner layers or fewer that no plane takes keeps them for the tracks: one rail layer)
    spares = spare_pour_layers(len(layers), at) if len(layers) - 2 - len(at) > 3 else []
    got = rail_search(ch, dict(
        rails=own + fresh, background=dominant, rail_layer=rail, planes=[layers[i] for i in at],
        spares=[layers[i] for i in spares], grounds=[p for p in base if p[0] in grounds],
        track=a['track'], clearance=a['clearance'], via=a['via'], drill=a['drill'],
        fixed=own, widths={n: rail_width(a, n) for n in own + fresh},
        array_vias=field_vias([], None, a['parts'], a['via'], a['fine_via']), arguments=pour_args(a)))
    whole = list(got['whole']) if got else []
    on = {n: l for n, l in got['on'].items() if l} if got else {}
    left = [n for n in fresh if got and n not in on]
    fresh = [n for n in fresh if n not in left]
    local = sorted({l for l in on.values() if l != rail and l not in whole})
    if local:
        a['local_layers'] = local
    if got and got.get('yields'):
        a['sheet_yields'] = list(got['yields'])
    planes = [(n, on[n] if l == rail and n in on else l) for n, l in base] + [(n, on[n]) for n in fresh if n in on]
    # (no rail but the plan's own poured, each where the plan has it: the board stands)
    same = bool(got) and not fresh and planes == base and not a.get('sheet_yields')
    board = out if same else pour(planes, 'planes_rails', parent='planes') if got else None
    if board is None:
        a.pop('local_layers', None)
        a.pop('sheet_yields', None)
        ch.decide('planes', False, f"the supplies {', '.join(fresh + left)} left unpoured: "
                  + ("no pour of them came out" if got else 'the search for their layers gave none'), board=out)
        return out
    a['planes'] = [list(p) for p in planes]
    a['regions'] = [[n, l] for n, l in planes if n not in grounds and n != dominant]
    a['plane_nets'] = list(dict.fromkeys(list(a.get('plane_nets') or ()) + fresh))
    a['power_nets'] = list(dict.fromkeys(list(a.get('power_nets') or ()) + fresh))
    if whole and a.get('layer_costs'):
        # (a layer given over is a plane to every later step, as the rail layer is)
        a['layer_costs'] = [a['layer_costs'][layers.index(rail)] if l in whole else c
                            for l, c in zip(layers, a['layer_costs'])]
    price = got['price']
    a['rails_left'] = left
    apart = [f'{n} {off} of {of} ({pays:.1f})' for n, (off, of, pays) in price['apart'].items()]
    untold = [n for n in own + fresh + left if n not in (got.get('sources') or {})]
    ch.decide('planes', True,
              f"the supplies of {(a.get('supplies_said') or {}).get('bar')} pad(s) or more poured, each rail where the "
              f"whole costs least: {rail} but for {got['named']} -- " + '; '.join(got['said'])
              + (f"; left to tracks, no pour of them being worth its price: {', '.join(left)}" if left else '')
              + (f"; pads off their rail's body (what they pay, in vias): {', '.join(apart)}" if apart else '')
              + (f"; no source to be read off the board, the largest piece taken for the body: {', '.join(untold)}"
                 if untold else ''),
              board=board, planes=[list(p) for p in a['planes']], price=round(price['total'], 1),
              **{k: round(price.get(k, 0.0), 1) for k in ('joins', 'taps', 'tracks', 'lanes', 'walls')},
              cut=price['cut'], given_over=whole, tried=got['tried'], left=left, sources=got.get('sources') or {})
    return board


#: Every layer no plane takes is poured too (pour_other_layers), and the rails' own layer is open to signals from then on
OTHER_LAYERS = True


def _pours_of(a):
    """[(net, layer)] of the pours the steps after the planes step stand on: the ones it laid, or on a board that came to
    the chain poured (A's 'poured') those"""
    return [tuple(p) for p in a['planes'] or a.get('poured') or ()]


def rails_in_pieces(pcb, rails):
    """{rail: how many of its pads are off its body} of the poured RAILS (net names) that are not ONE body: a pad of the
    rail finds no ground of the body within a tap's reach (plan_together.TAP_REACH). The fills are read as the board's
    copper leaves them. Two pieces of them are one body where a via or a plated hole of the rail stands in both, or where
    one place in reach of a pad has ground of both, since that pad's own via joins them; the body is the one most of the
    pads find"""
    import numpy as np
    from kicad_parser import pad_is_plated_through, pour_zones
    from plan_together import TAP_REACH
    from plane_fill_model import get_zone_model
    out = {}
    for net in pcb.nets.values():
        fills = [get_zone_model(pcb, z) for z in pour_zones(pcb.zones) if z.net_id == net.net_id] if net.name in rails else []
        fills = [m for m in fills if m is not None]
        pads = [p for p in net.pads if p.pad_type != 'np_thru_hole']
        if not fills or not pads:
            continue
        g = np.arange(-TAP_REACH, TAP_REACH + 1e-9, min(m.cell for m in fills))
        dx, dy = (d.reshape(-1) for d in np.meshgrid(g, g, indexing='ij'))
        near = dx * dx + dy * dy <= TAP_REACH ** 2
        dx, dy = dx[near], dy[near]

        def pieces(xs, ys):
            """the piece of each fill at each of the points: a row a fill, 0 where there is none"""
            rows = np.zeros((len(fills), len(xs)), dtype=np.int64)
            for row, m in zip(rows, fills):
                i, j = ((xs - m.x0) / m.cell).astype(int), ((ys - m.y0) / m.cell).astype(int)
                ok = (xs >= m.x0) & (ys >= m.y0) & (i < m.nx) & (j < m.ny)
                row[ok] = m.labels[i[ok], j[ok]]
            return rows
        body = {}

        def root(k):
            while body.setdefault(k, k) != k:
                k = body[k]
            return k

        def join(rows):
            """the pieces at one point are one body -> the pieces met"""
            for col in np.unique(rows[:, (rows > 0).any(axis=0)], axis=1).T:
                its = [(i, int(c)) for i, c in enumerate(col) if c]
                for k in its:
                    body[root(k)] = root(its[0])
            return {(i, int(c)) for i, row in enumerate(rows) for c in np.unique(row) if c}
        holes = [(v.x, v.y) for v in pcb.vias if v.net_id == net.net_id] \
            + [(p.global_x, p.global_y) for p in pads if pad_is_plated_through(p)]
        if holes:
            join(pieces(*(np.array(c, dtype=float) for c in zip(*holes))))
        found = [join(pieces(p.global_x + dx, p.global_y + dy)) for p in pads]
        found = [{root(k) for k in its} for its in found]
        off = len(pads) - max((sum(b in its for its in found) for b in set().union(*found)), default=0)
        if off:
            out[net.name] = off
    return out


def other_layer_pours(pcb, a):
    """[(net, layer)] for every layer of plan A that is no plane of ground, outer and inner. A pour there takes nothing
    from the signals: the fill gives way to every track, and what a track cuts off is joined through the net's vias on
    another layer. GROUND is each layer's background, the rails' own layer's too: beneath their pours it fills what the
    tracks cut off them. A rail takes ground where that joins something: on an outer layer, one the board came with a
    ground pour on too (whose own pours are named again, to be kept), where two of its pads or more
    stand on it, which the fill then joins with no via; on an inner one where its pours are in pieces, some of its pads
    off its body (A's 'rails_apart': rails_in_pieces)"""
    planes = _pours_of(a)
    taken = {l for _n, l in planes}
    grounds = list(a.get('grounds') or ())
    if not grounds or not planes:
        return []
    L = a['layers']
    from poured_supplies import Supplies
    signs, nets = Supplies(pcb), {n.name: n for n in pcb.nets.values()}
    # (a reference carries no current and is laid as tracks, whatever pour of it the board came with)
    rails = [n for n in dict.fromkeys([n for n, _l in planes if n not in grounds] + list(a.get('rails_left') or ()))
             if n in nets and not signs.reference(nets[n])]
    pads = {n: nets[n].pads for n in rails}
    out = []
    for l in L:
        here = [n for n in rails if sum(1 for p in pads.get(n, ()) if not p.drill and l in p.layers) > 1] \
            if l in (L[0], L[-1]) else [n for n in rails if n in (a.get('rails_apart') or ())]
        if l in taken:
            its = [n for n, m in planes if m == l]
            if not any(n in grounds for n in its):
                out.append((grounds[0], l))
            elif l in (L[0], L[-1]) and set(here) - set(its):
                # (the ground lies there already: the rails' patches on it, the pours there named as the split's peers)
                out += [(n, l) for n in its] + [(n, l) for n in here if n not in its]
            continue
        out += [(grounds[0], l)] + [(n, l) for n in here]
    return out


def costs_all_poured(a, costs):
    """COSTS, those the steps so far ran with, once every layer is poured (pour_other_layers): the rails' own layer is as
    open to signals as the others are, since what a track cuts off there is joined on another layer; a ground plane keeps
    the price it has -- forbidden, or after a bus step costs_after_bus's. (Kept off the rails' layer is before that, while
    the arrays are fanned out: a fan-out all in channels that loses one ball gives way whole to one of vias.)"""
    solid = {l for n, l in _pours_of(a) if n in (a.get('grounds') or ())}
    return [c if l in solid else '1.0' for l, c in zip(a['layers'], costs)]


def pour_other_layers(ch, a, pour, tag, keep_copper=False):
    """What the planes leave of the layers poured from the chain's board (other_layer_pours, POUR), on a layer of theirs
    beneath their pours. KEEP_COPPER: the copper there is another step's, none of it moved. The board, or None"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(ch.cur)
        off = rails_in_pieces(pcb, {n for n, _l in _pours_of(a) if n not in (a.get('grounds') or ())})
        a['rails_apart'] = sorted(off)
        a['other_pours'] = [list(p) for p in other_layer_pours(pcb, a)]
    if not a['other_pours']:
        return None
    has = set(_pours_of(a))
    kept = {l for n, l in a['other_pours'] if (n, l) in has}
    out = pour([tuple(p) for p in a['other_pours']], tag, parent='planes', keep_copper=keep_copper, keep_pours=bool(kept),
               beneath=list(dict.fromkeys(l for _n, l in a['other_pours'] if l not in kept and l in {m for _n, m in has})))
    by = {}
    for n, l in a['other_pours']:
        if (n, l) not in has:
            by.setdefault(l, []).append(n)
    ch.decide('planes', out is not None, 'every other layer poured: '
              + '; '.join(f"{l}: {', '.join(ns)}" for l, ns in by.items())
              + (f"; rails whose pours are in pieces, on the free inner layers too (pads off their body): "
                 + ', '.join(f'{n} {k}' for n, k in sorted(off.items())) if off else ''), board=out)
    return out


def join_pours(ch, a, ch_, best, grade):
    """7. A strip of ground for each piece of a pour that the finished copper left hanging by too little (pour_strips), on
    the layers that are no solid plane of ground. No copper moves. The routed board BEST with them, where neither its
    open nets nor its violations grow: route_passes' (chain, board, grade)"""
    if not best or not _pours_of(a):
        return ch_, best, grade
    solid = {l for n, l in _pours_of(a) if n in (a.get('grounds') or ())}
    was, ch.cur = ch.cur, best
    out, _, _ = ch.run('strips', ['{IN}', '{OUT}', '--open-layers', *[l for l in a['layers'] if l not in solid]],
                       'pour_strips', hold=True)
    laid = ((ch.held or {}).get('summary') or {}).get('strips') if out else 0
    g = ch.grade(out) if laid else None
    kept = bool(g) and g['open'] <= grade['open'] and g['drc'] <= grade['drc']
    if out:
        ch.end_step(grade=g, kept=kept)
    if kept:
        best, grade, ch.cur = out, g, out
    else:
        ch.cur = was
    return ch_, best, grade


#: The planes poured again round the bus step's ends at most this many times (repour_after_ends)
ENDS_REPOURS = 2


@contextlib.contextmanager
def _chain_from(ch, board):
    """the chain's steps run from BOARD while the block runs (ch.cur), the chain's own board after"""
    was = ch.cur
    ch.cur = board
    try:
        yield
    finally:
        ch.cur = was


def _ends_vias(pcb, keys, reach):
    """{REF.PAD: ((x, y), its net's name)} of each ball of KEYS: the via of its own net nearest it within REACH mm (the
    ends' via that serves it) -- left out where there is none"""
    import math as _m
    out = {}
    for key in keys:
        ref, _sep, num = key.partition('.')
        fp = pcb.footprints.get(ref)
        p = next((q for q in (fp.pads if fp else ()) if q.pad_number == num), None)
        if p is None:
            continue
        near = sorted((_m.hypot(v.x - p.global_x, v.y - p.global_y), (round(v.x, 4), round(v.y, 4)))
                      for v in pcb.vias if v.net_id == p.net_id)
        if near and near[0][0] <= reach:
            out[key] = (near[0][1], p.net_name)
    return out


def repour_after_ends(ch, a, pour, pre_planes):
    """2''. THE PLANES POURED AGAIN ROUND THE BUS STEP'S ENDS. The planes step poured without knowing where the bus
    step's copper will stand; the step's ENDS -- its teeth and vias at the balls, its ways out of the arrays, its
    berths, found before any lane (route_bus --ends-only) -- say where it stands at the arrays. Each round: the ends
    found on the board as poured; the board judged by them -- what the ends themselves price (what must not be, the
    balls their lanes lose and the supply balls left unserved, their cost) and the bus step's own real-fill audit of
    the ends' field (route_bus.plane_balls_grade: the balls joined to their net's pour); then the planes poured again
    ROUND THE ENDS' COPPER (POUR with --keep-copper), the candidates in turn, each judged by the same audit and kept only
    where it joins more balls than the one before it: (a) the round's own planes; (b) + a seed (--via-place) at the
    ends' via of each ball still not joined, on each layer its net shares; (c) + the nets of the balls still not
    joined poured LOCAL on a spare layer (spare_pour_layers, one their net does not pour on yet), seeded at those vias.
    No candidate better than (a): the pours stop changing. Else the kept candidate is poured on the board the planes
    step started from and the ends found again there, at most ENDS_REPOURS times; the best round is kept by (what
    must not be, balls lost + supply balls unserved, balls not joined, the ends' cost) and its ends handed to the bus
    step (A's `bus_group_from`: route_bus --group-from) -- the step lays them as found, not found again. A round after
    the first hands its ends step the round before's group (route_bus --caps-from): its captures serve where the
    round's board differs from theirs only in its pours, as it does here, and nothing a capture reads of the pours
    changed (negotiated_buses._caps_serve) -- a round's ends on a large board stood 26 s longer for them. A's planes,
    seeds, regions and local layers are the kept round's. With no bus step, no planes, or the board's own pours kept,
    nothing runs; every choice is named in the decision."""
    bus = a.get('bus') or {}
    if not bus.get('buses') or bus.get('missing') or a.get('kept_pours') or not a.get('planes'):
        return None
    t0 = time.time()
    rb = _awx()
    from kicad_parser import parse_kicad_pcb
    refs = list(bus.get('arrays') or ())
    layers = a['layers']
    at = plane_layers(len(layers))
    spare = [layers[i] for i in spare_pour_layers(len(layers), at)]
    pitch = max([p_ for _r, tool, p_ in (a.get('parts') or ()) if tool == 'bga' and p_] or [1.0])
    reach = 1.5 * pitch
    said, rounds = [], []
    cur = dict(planes=[tuple(p_) for p_ in a['planes']], seeds=[(n_, l_, tuple(xy_)) for n_, l_, xy_ in
                                                                 a.get('pour_seeds') or ()],
               local=list(a.get('local_layers') or ()), board=ch.cur)

    def poured(c, tag, src, keep):
        a['local_layers'] = list(c['local'])
        with _chain_from(ch, src):
            return pour(list(c['planes']), tag, parent='planes', seeds=c['seeds'], keep_copper=keep)

    def audit(board, before):
        g = rb.plane_balls_grade(board, refs, log=lambda *x_: None, board=before) if board else {}
        if not g or g.get('skipped'):
            return None
        g['bad'] = sorted({k_.split(' (')[0] for k_ in (g.get('off') or []) + (g.get('cut') or [])})
        return g
    for r in range(ENDS_REPOURS + 1):
        # (a round's board is the round before's but for its pours: the captures the round before made serve it
        # where nothing they read of the pours changed -- route_bus --caps-from decides, else makes them again)
        caps_ = [v_ for s_, g_ in sorted((rounds[-1]['groups'] if rounds else {}).items())
                 for v_ in ('--caps-from', f'{s_}={g_}')]
        with _chain_from(ch, cur['board']):
            field, summ, _m = ch.run('bus', ['{IN}', '{OUT}', '--rounds', str(routing_defaults.BUS_ROUNDS), '--inproc',
                                             *bus_size_args(a), '--ends-only', *caps_], f'bus_ends_{r}', parent='bus')
        ends = (summ or {}).get('ends') or []
        if not field or not ends or any(e_.get('exit') or not e_.get('group') for e_ in ends):
            said.append(f'round {r}: the ends step found no ends' + (f" ({', '.join(e_['src'] + ' exit ' + str(e_.get('exit')) for e_ in ends)})" if ends else ''))
            break
        g = audit(field, cur['board'])
        if g is None:
            said.append(f"round {r}: the ends' field could not be poured for real")
            break
        w_ = [e_.get('worth') or {} for e_ in ends]
        key = (sum(x_.get('must_not', 0.0) for x_ in w_), sum(x_.get('lost', 0) + x_.get('unserved', 0) for x_ in w_),
               g['balls'] - g['joined'], sum(x_.get('cost', 0.0) for x_ in w_))
        rounds.append(dict(r=r, key=key, cur=dict(cur), groups={e_['src']: e_['group'] for e_ in ends}))
        mn_ = ', '.join(f"{e_['src']}: what must not be {x_.get('must_not')}" for e_, x_ in zip(ends, w_))
        said.append(f"round {r}: the ends ({mn_}), crossings {sum(x_.get('crossings', 0) for x_ in w_)}, balls lost + "
                    f"supply balls unserved {key[1]}; the field joins {g['joined']} of {g['balls']} ball(s)"
                    + (f" -- not: {', '.join(g['bad'][:8])}" if g['bad'] else ''))
        if r == ENDS_REPOURS:
            break
        if not g['bad']:
            said.append(f'round {r}: every ball joined on the field -- nothing to pour again')
            break
        # (the candidates round the ends' copper, each kept only where it joins more balls)
        got = poured(cur, f'planes_round_ends_{r}', field, True)
        ga = audit(got, cur['board'])
        if ga is None:
            said.append(f'round {r}: the planes again round the ends could not be judged -- the pours stand')
            break
        best = ('a', dict(cur), ga)
        said.append(f"(a) the planes again round them: {ga['joined']} joined")
        pcb_f = None
        if best[2]['bad']:
            with contextlib.redirect_stdout(sys.stderr):
                pcb_f = parse_kicad_pcb(field)
            vias = _ends_vias(pcb_f, best[2]['bad'], reach)
            shared = {l_ for _n, l_ in cur['planes'] if sum(1 for _m2, k_ in cur['planes'] if k_ == l_) > 1} \
                | set(cur['local'])
            add = []
            for k_, (xy_, net_) in sorted(vias.items()):
                for l_ in sorted({l_ for n_, l_ in cur['planes'] if n_ == net_ and l_ in shared}):
                    if (net_, l_, xy_) not in cur['seeds'] and (net_, l_, xy_) not in add:
                        add.append((net_, l_, xy_))
            if add:
                cand = dict(cur, seeds=cur['seeds'] + add)
                gb = audit(poured(cand, f'planes_seeded_ends_{r}', field, True), cur['board'])
                kept_b = gb is not None and gb['joined'] > best[2]['joined']
                said.append(f"(b) seeded at the ends' vias ({', '.join(f'{n_} on {l_}' for n_, l_, _xy in add)}): "
                            + (f"{gb['joined']} joined" if gb else 'not judged') + ('; kept' if kept_b else '; not kept'))
                if kept_b:
                    best = ('b', cand, gb)
            if best[2]['bad'] and spare:
                vias = _ends_vias(pcb_f, best[2]['bad'], reach)
                by_net = {}
                for k_, (xy_, net_) in sorted(vias.items()):
                    by_net.setdefault(net_, []).append(xy_)
                base = best[1]
                add_p, add_s, local = [], [], list(base['local'])
                for net_, xys_ in sorted(by_net.items()):
                    l_ = next((l_ for l_ in spare if (net_, l_) not in base['planes']), None)
                    if l_ is None:
                        continue
                    add_p.append((net_, l_))
                    add_s += [(net_, l_, xy_) for xy_ in xys_]
                    if l_ not in local:
                        local.append(l_)
                if add_p:
                    cand = dict(base, planes=base['planes'] + add_p, seeds=base['seeds'] + add_s, local=local)
                    gc = audit(poured(cand, f'planes_spilled_ends_{r}', field, True), cur['board'])
                    kept_c = gc is not None and gc['joined'] > best[2]['joined']
                    said.append(f"(c) local on a spare layer ({', '.join(f'{n_} on {l_}' for n_, l_ in add_p)}): "
                                + (f"{gc['joined']} joined" if gc else 'not judged')
                                + ('; kept' if kept_c else '; not kept'))
                    if kept_c:
                        best = ('c', cand, gc)
        if best[0] == 'a':
            said.append(f'round {r}: no candidate joins more than the planes again round the ends -- the pours stop '
                        f'changing')
            break
        nb = poured(best[1], f'planes_ends_{r + 1}', pre_planes, False)
        if not nb:
            said.append(f'round {r + 1}: the pour on the bare board failed -- the round before stands')
            break
        cur = dict(best[1], board=nb)
    if not rounds:
        a['local_layers'] = list(cur['local'])
        if not a['local_layers']:
            a.pop('local_layers', None)
        ch.decide('planes_after_ends', False, "the planes after the ends: " + '; '.join(said)
                  + ' -- the planes step\'s board goes to the bus step as it is', secs=round(time.time() - t0, 1))
        return None
    keep = min(rounds, key=lambda x_: x_['key'])
    k_ = keep['cur']
    if keep['r']:
        ch.accept(k_['board'])
        added = [list(p_) for p_ in k_['planes'] if tuple(p_) not in {tuple(q_) for q_ in a['planes']}]
        a['planes'] = [list(p_) for p_ in k_['planes']]
        a['regions'] = [list(p_) for p_ in (a.get('regions') or ())] + added
        a['plane_nets'] = list(dict.fromkeys(list(a.get('plane_nets') or ()) + [n_ for n_, _l in added]))
        a['power_nets'] = list(dict.fromkeys(list(a.get('power_nets') or ()) + [n_ for n_, _l in added]))
    a['pour_seeds'] = [(n_, l_, tuple(xy_)) for n_, l_, xy_ in k_['seeds']]
    if k_['local']:
        a['local_layers'] = list(k_['local'])
    else:
        a.pop('local_layers', None)
    a['bus_group_from'] = dict(keep['groups'])
    ch.decide('planes_after_ends', bool(keep['r']),
              "the planes after the bus step's ends: " + '; '.join(said)
              + f" -- round {keep['r']} kept by (what must not be, balls lost + unserved, balls not joined, the ends' "
                f"cost) {keep['key']}; its ends handed to the bus step as found",
              board=k_['board'], rounds=[dict(r=x_['r'], key=list(x_['key'])) for x_ in rounds],
              planes=[list(p_) for p_ in k_['planes']], secs=round(time.time() - t0, 1))
    return k_['board']


def bus_plane_balls(summary):
    """THE BUS STEP'S OWN READING OF ITS PLANE BALLS on the board it hands on (route_bus's real-fill audit,
    plane_balls_grade, in each group's summary): ({'REF.PAD' on no pour}, {'REF.PAD' cut off its net's pour by the
    step's copper}, how many balls it read) -- None where its summary carries none"""
    off, cut, n, seen = set(), set(), 0, False
    for b in (summary or {}).get('buses') or ():
        try:
            with open(b.get('group') or '', encoding='utf-8') as fh:
                g = (json.load(fh).get('grade') or {}).get('plane_balls')
        except (OSError, ValueError):
            g = None
        if not g or g.get('skipped'):
            continue
        seen = True
        n += int(g.get('balls') or 0)
        off |= {k.split(' (')[0] for k in g.get('off') or ()}
        cut |= {k.split(' (')[0] for k in g.get('cut') or ()}
    return (off, cut, n) if seen else None


def repour_after_bus(ch, a, pour, pre_bus):
    """2a'. THE PLANES POURED AGAIN ROUND THE BUS STEP'S COPPER (POUR, route_planes --keep-copper: the same nets,
    layers and seeds as the planes step kept, its split now seeded by the step's vias and its spines kept off the
    step's tracks; no copper laid, bridged, cleaned or moved). Only where the bus step's own real-fill audit
    (bus_plane_balls, read from its summary) leaves a plane ball cut off its net's pour or on no pour, of a net poured
    on a layer several nets share -- a re-pour changes nothing else: one net's layer is its whole outline either way.
    Otherwise nothing is poured and one line says so. The board poured is judged by the same audit
    (route_bus.plane_balls_grade, KiCad's own fill, against the bus step's input PRE_BUS) and kept only when every
    ball joined before still is and more are joined; the decision names every ball it joined and every ball left.
    Poured once: the same board, nets, layers and seeds pour the same split again"""
    t0 = time.time()
    try:
        with open(bus_summary_path(ch.cur), encoding='utf-8') as fh:
            got = bus_plane_balls(json.load(fh))
    except (OSError, ValueError):
        got = None
    shared = {l for _n, l in a['planes'] if sum(1 for _m, k in a['planes'] if k == l) > 1}
    split_nets = {n for n, l in a['planes'] if l in shared}
    if got is None:
        ch.decide('planes_again', False, "the bus step's summary reads no plane ball: nothing poured again")
        return None
    off, cut, n_balls = got
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(ch.cur)
    net_of = {f'{r}.{p.pad_number}': p.net_name for r, fp in pcb.footprints.items() for p in fp.pads}
    want = sorted(k for k in off | cut if net_of.get(k) in split_nets)
    if not want:
        ch.decide('planes_again', False,
                  'no plane ball the bus step left cut off or on no pour' if not (off | cut) else
                  f"the plane balls the bus step left cut off or on no pour ({', '.join(sorted(off | cut))}) are of "
                  f"nets poured alone on their layer, whose pour a re-pour leaves as it is",
                  secs=round(time.time() - t0, 1))
        return None
    out = pour(a['planes'], 'planes_again', parent='planes', seeds=a.get('pour_seeds') or (), keep_copper=True)
    rb = _awx()
    refs = list((a.get('bus') or {}).get('arrays') or ())
    g = rb.plane_balls_grade(out, refs, log=lambda *x: None, board=pre_bus) if out else {}
    if not out or g.get('skipped'):
        ch.decide('planes_again', False, 'the pour again could not be ' + ('made' if not out else
                                                                           f"read ({g.get('skipped')})")
                  + ': the bus step\'s board goes on', secs=round(time.time() - t0, 1))
        return None
    off1 = {k.split(' (')[0] for k in g.get('off') or ()}
    cut1 = {k.split(' (')[0] for k in g.get('cut') or ()}
    lost = sorted((off1 | cut1) - (off | cut))
    joined = sorted((off | cut) - (off1 | cut1))
    kept = not lost and bool(joined)
    left = ({k: ('cut off' if k in cut1 else 'on no pour') for k in sorted(off1 | cut1)} if kept else
            {k: ('cut off' if k in cut else 'on no pour') for k in sorted(off | cut)})
    if kept:
        ch.accept(out)
    ch.decide('planes_again', kept,
              (f"the planes poured again round the bus step's copper: joined {', '.join(joined)}"
               if joined else "the planes poured again round the bus step's copper joined no ball")
              + (f"; it would lose {', '.join(lost)}" if lost else '')
              + ('; kept' if kept else '; not kept: the bus step\'s board goes on')
              + (f"; {len(left)} plane ball(s) still not joined: "
                 + ', '.join(f'{k} ({w})' for k, w in left.items()) if left else ''),
              board=out if kept else None, joined=joined, lost=lost, left=left,
              balls=n_balls, secs=round(time.time() - t0, 1))
    return out if kept else None


def reshape_pours(ch, pour, planes, board, cov, measure_of, ps, nets):
    """the RESHAPE of the layering PLANES poured to BOARD and measured COV (measure_of; the step's answer in it):
    (the board kept, its measure, the seeds kept [(net, layer, (x, y), the net that gave way, [REF.PAD])],
    {REF.PAD: why} of the balls left, how many pours it made)"""
    from kicad_parser import parse_kicad_pcb
    kept, tried, n = [], set(), 0
    fate = {}                       # REF.PAD -> what its last seed came to, when it was not kept

    def served(m):
        """{(rung, REF.PAD)} the step serves on measure m"""
        return {(k, key) for k in range(ps.rungs_of(m['got']))
                for key, r in ps.at_rung(m['got'], k).items() if r['how'] in ps.SERVED}

    def args(seeds):
        return [(s[0], s[1], s[2]) for s in seeds]
    while True:
        cand, left = ps.seed_places(cov['got'], nets, tried)
        trial = {}
        for ball, (net, layer, xy, giver) in sorted(cand.items()):
            trial.setdefault((net, layer, tuple(xy)), [net, layer, tuple(xy), giver, []])[4].append(ball)
        tried |= {(t[0], t[2][0], t[2][1]) for t in trial.values()}
        if not trial:
            break
        before = served(cov)
        xy_of = {key: tuple(r['xy']) for k in range(ps.rungs_of(cov['got']))
                 for key, r in ps.at_rung(cov['got'], k).items()}
        got = m = None
        while trial:
            n += 1
            got = pour(planes, f'planes_seeded_{n}', parent='planes', seeds=args(kept) + args(trial.values()))
            m = measure_of(got) if got else None
            if m is None or m['got'] is None:
                trial = {}
                break
            lost = {key for _k, key in before - served(m)}
            if not lost:
                break
            # (a ball served before and not now: the seed nearest it taken out -- each such seed once -- and the pour
            # made again)
            out_ = {}
            for key in sorted(lost):
                if key in xy_of:
                    q = xy_of[key]
                    out_.setdefault(min(trial, key=lambda t: math.hypot(t[2][0] - q[0], t[2][1] - q[1])), key)
            for t_, key in out_.items():
                t = trial.pop(t_)
                fate.update({b: f'its place ({t[2][0]:.3f}, {t[2][1]:.3f}) seeded cost {key} its pour' for b in t[4]})
            if not out_:
                trial = {}
        if not trial or m is None:
            break
        now = served(m)
        with contextlib.redirect_stdout(sys.stderr):
            pcb = parse_kicad_pcb(got)
        gain = []
        for t in trial.values():
            if not any((k, b) in now and (k, b) not in before for b in t[4] for k in range(ps.rungs_of(m['got']))):
                fate.update({b: f'its place ({t[2][0]:.3f}, {t[2][1]:.3f}) seeded did not serve it' for b in t[4]})
            elif not _seed_fed(pcb, t[0], t[1], t[2], set(t[4])):
                fate.update({b: f'its place ({t[2][0]:.3f}, {t[2][1]:.3f}) seeded is an island of its net'
                             for b in t[4]})
            else:
                gain.append(t)
        if not gain:
            break
        if len(gain) < len(trial):
            # (the seeds that served nothing taken out: the board kept is poured with the kept seeds alone)
            n += 1
            got = pour(planes, f'planes_seeded_{n}', parent='planes', seeds=args(kept) + args(gain))
            m = measure_of(got) if got else None
            if m is None or m['got'] is None or before - served(m):
                break
        if not m['key'] > cov['key']:
            break
        kept += [tuple(t) for t in gain]
        board, cov = got, m
    # (what is left, and why: a ball with a place not tried had it in a round that kept nothing)
    rest, left = ps.seed_places(cov['got'], nets, tried)
    how = {key: r['how'] for k in reversed(range(ps.rungs_of(cov['got'])))
           for key, r in ps.at_rung(cov['got'], k).items() if r['how'] not in ps.SERVED}
    left.update({b: f"{how.get(b, 'not served')}, its next place not tried: the round before kept nothing"
                 for b in rest})
    left.update({b: f"{how.get(b, 'not served')}, {fate[b]}" for b in left if b in fate and b not in rest})
    return board, cov, kept, left, n


def seed_pours(ch, a, out, pour, supply=None):
    """THE PLANES STEP'S RESHAPE, on the board OUT its pours were made to: where the consumer of the pours -- the bus
    step, when the chain has one (analyze's `bus`) -- would leave a ball of a net poured on a layer several nets share
    off its pour, though a via of its net can stand beside it under another net's pour there, that place is made
    its net's. What the bus step answers is its own supply test (SUPPLY: supply_test): for each poured ball of the
    arrays it serves, whether its plan drops it to its net's pour, at the step's sizes and at each rung of its
    escalation below them -- a board is judged by the count at the step's sizes, a tie by the count a rung down and
    so on, then by the places a via of a served ball stands on its pour. The place a ball is given
    (plane_supply.seed_places) is where its planned copper ends -- its via, its strap's or hang's, a lane of its own's
    end --, else a place of its own; it becomes a seed of its net in that layer's split, a virtual via as a deferred
    pad is (POUR's seeds: route_planes --via-place), and the net whose pour lay there gives way round it
    (reshape_pours: rounds, each kept only where its balls are served by it, none served before is lost, ball by
    ball at every rung, the count rises and the place stands in its net's pour, not an island of it). With no bus
    step, no layer several nets share, or the board's own pours kept, OUT as it is: the fan-out has no such test.
    The seeds kept are A's pour_seeds (the pour after the bus step pours with them again); the decision names each
    seed, the net that gave way and each ball left with why"""
    a['pour_seeds'] = []
    bus = a.get('bus') or {}
    served_by = set(bus.get('arrays') or ()) if bus.get('buses') and not bus.get('missing') else set()
    shared = {l for _n, l in a['planes'] if sum(1 for _m, k in a['planes'] if k == l) > 1}
    if not out or not served_by or not shared or a.get('kept_pours'):
        return out
    supply = supply or supply_test
    _awx()
    import plane_supply as ps
    nets = {n for n, l in a['planes'] if l in shared}

    def measure_of(board):
        """the board's measure by the bus step's own test: {'key', 'served' (at the step's sizes), 'balls', 'got' (its
        answer), 'said'}"""
        got = supply(ch, a, board)
        if got is None:
            return dict(key=(-1,), served=-1, balls=0, got=None, said='not read')
        t = ps.tally(got, nets)
        served = [s_ for s_, _b, _p, _u in t]
        return dict(key=tuple(served) + (t[0][2],), served=served[0], balls=t[0][1], got=got,
                    said=' / '.join(f'{s_}' for s_ in served) + f' of {t[0][1]}')
    t0 = time.time()
    cov = measure_of(out)
    if cov['got'] is None:
        ch.decide('planes_seeded', False, "the bus step's supply test could not be read: the pours as poured")
        return out
    if cov['served'] == cov['balls'] and len(set(cov['key'][:-1])) <= 1:
        return out
    said = f"{cov['said']} ball(s) served by the bus step's own supply test, at its sizes / each rung down"
    out, cov2, seeds, left, n = reshape_pours(ch, pour, a['planes'], out, cov, measure_of, ps, nets)
    a['pour_seeds'] = [(s_[0], s_[1], tuple(s_[2])) for s_ in seeds]
    ch.decide('planes_seeded', bool(seeds),
              said + (f"; seeded: {cov2['said']}; the seeds, the net that gave way in brackets: " + ', '.join(
                  f"{'/'.join(bs)} {nt} at ({x:.3f}, {y:.3f}) on {l} [{g}]" for nt, l, (x, y), g, bs in seeds)
                      if seeds else '; no seed kept')
              + (f"; {len(left)} ball(s) not served: " + ', '.join(f'{k} ({w})' for k, w in sorted(left.items()))
                 if left else ''),
              board=out, seeds=[[nt, l, list(xy), g, bs] for nt, l, xy, g, bs in seeds], left=left,
              served=cov2['served'], balls=cov2['balls'], tried=n, secs=round(time.time() - t0, 1))
    return out


def _rules_args(a, clearance=None):
    """How a routing step is told its clearance (CLEARANCE, else the chain's
    first size rung's). By default the ceiling: every net class capped at it,
    and the tool's own escalation (route.py's --fab-tier auto --escalation fab)
    narrowing a net that cannot complete there (#2021); --floor-first starts
    at the fab floor (#1522). With --board-rules the board's own Default class
    as --clearance, every other class at its own, and a net narrowed only down
    to the board's own Board Setup minimums (--escalation board)."""
    c = a['clearance'] if clearance is None else clearance
    if a.get('board_rules'):
        return ['--clearance', str(c), '--escalation', 'board']
    return ['--clearance-ceiling', str(c)]


def rung_repeats(board, prev, rung, a):
    """True when the route step's size rung RUNG would route from BOARD exactly
    as rung PREV did, so it need not run: the same track width, and every net
    class BOARD's project declares, the Default class included, at or under
    both rungs' clearance. The two rungs then differ only in the ceiling
    (_rules_args), which reaches route.py only as min(class, ceiling): each
    class's routing clearance, the run's base clearance (min(Default class,
    ceiling)) and the class clearances the project writeback lowers to the
    ceiling. With every class at or under it, both runs read the same numbers.
    A board whose Default class an earlier step already lowered to the fab
    floor routes at it under the first rung's ceiling too. Never with the
    board's own rules, which route at --clearance rather than under a
    ceiling."""
    if a.get('board_rules') or rung['track'] != prev['track']:
        return False
    from list_nets import read_design_rules, board_default_netclass_clearance
    with contextlib.redirect_stdout(sys.stderr):
        classes = [(c or {}).get('clearance')
                   for c in (read_design_rules(board).get('classes') or {}).values()]
        classes.append(board_default_netclass_clearance(board))
    lim = min(rung['clearance'], prev['clearance'])
    return all(isinstance(v, (int, float)) and v <= lim for v in classes)


def _fanout_rules_args(a, clearance=None):
    """A fanout step's clearance: --clearance and, as on the route steps, the
    ceiling by default or the board's own rules with --board-rules."""
    if a.get('board_rules'):
        return _rules_args(a, clearance)
    c = a['clearance'] if clearance is None else clearance
    return ['--clearance', str(c)] + _rules_args(a, clearance)


def plan_steps(a, finish=False, effort_factor=2.0, keep_placement=False):
    """AUTOROUTE_PLAN's payload: the design rules the chain routes at and the
    steps it means to run, in order, as {tag, tool, what, why, optional}. A
    step marked optional runs only if what comes before it calls for it;
    steps a run adds (a fanout's next rung, a re-fan, the pair re-route)
    are not listed, and appear in the events with their planned row as
    parent."""
    rows = []

    def row(tag, tool, what, why, optional=False):
        rows.append({'tag': tag, 'tool': tool, 'what': what, 'why': why,
                     'optional': optional})
    pours = ', '.join(f'{n} on {l}' for n, l in a['planes'])
    if a.get('moves') and not finish:
        row('align', 'pose', 'nudge ' + ', '.join(
                f'{ref} by ({dx:g}, {dy:g}) mm' for ref, (dx, dy, *_r) in sorted(a['moves'].items())),
            f'its pins then sit on the {GRID_COARSE:g} mm grid'
            + (' of the frame the fanouts run in' if a.get('frame') else '')
            + ', so its fanout ends every escape on the grid the board routes on')
    if finish:
        row('input', 'grade', 'grade the input board',
            'it is itself a candidate: a route pass ships only if it beats it')
    else:
        if a['planes']:
            kept = ''.join(f'; the board already pours {n} on {l}, kept as drawn'
                           for n, l in a.get('kept_pours') or ())
            row('planes', 'planes', f'pour {pours}',
                ('a GND pour on the bottom of a 2-layer board' if len(a['layers']) == 2
                 else 'the fewest inner planes that put one next to every signal '
                      'layer; GND, then the dominant rail')
                + ''.join(f'; {n} a region of {l}: a net with many balls on the ball arrays'
                          for n, l in a.get('regions') or ()) + kept)
        bus = a.get('bus') or {}
        if bus.get('buses'):
            row('bus', 'bus',
                f"route {len(bus['buses'])} bus(es) whole with route_bus: "
                + ', '.join(f"{b['src']} -> {b['dest']} ({b['nets']} nets)"
                            for b in bus['buses']),
                'EXPERIMENTAL (the awx research tree): each bus planned and laid '
                'whole -- lane order, layers, vias and both ends\' fanout -- on the '
                'poured board, and handed on protected; every ball of '
                + ', '.join(bus['arrays']) + ' leaves it served, so their fanouts run '
                'only if it hands no bus on'
                + (f"; at {bus['clearance']:g} mm, {bus['clearance_why']}"
                   if bus.get('clearance_why') else '')
                + (f"; NOT RUN: {bus['missing']}" if bus.get('missing') else ''))
        if a.get('frame'):
            fr = a['frame']
            dx, dy = frame_text(fr)
            row('frame', 'frame', f'shift the board by ({dx}, {dy}) mm for the fanouts and every step '
                'after them, and back before it ships',
                f"{fr['on']} of the {fr['of']} ball rows and columns of {', '.join(fr['arrays'])} then lie inside "
                f"their channels' spare of the {fr.get('grid', GRID_COARSE):g} mm grid: the ways between the "
                f"escape vias of their fields, which the grid passes only there")
        by_bus = set(bus.get('arrays') or ()) if bus.get('buses') and not bus.get('missing') \
            else set()
        for ref, tool, pitch in a['parts']:
            row(f'fanout_{ref}', 'bga' if tool == 'bga' else 'qfn',
                f"fan out {ref} with {'bga_fanout' if tool == 'bga' else 'qfn_fanout'}"
                + (' under the pads' if tool == 'mezz' else ''),
                a.get('fanout_why', {}).get(ref, '') + '; a rung that drops escapes '
                'or grazes is retried with the next'
                + ('; only if the bus step, which serves it, lays no copper on it'
                   + ('; else the balls of its differential pairs the step does not route, '
                      'fanned out again as pairs' if tool == 'bga' else '')
                   if ref in by_bus else ''), optional=ref in by_bus)
        if a['parts'] and keep_placement:
            row('decap', 'decap', 'not run: --keep-placement',
                'no step moves a part, so the decoupling caps stay where they are',
                optional=True)
        elif a['parts']:
            row('decap', 'decap', 'move decoupling caps off the fanout copper '
                '(place_fanout_clearance)',
                'once, after the fanouts, when one escaped a ball; a part it leaves '
                'shorted to a BGA\'s copper re-fans that BGA holding the part',
                optional=True)
        if a['pair_nets']:
            row('diffpairs', 'diff',
                f"route {len(a['pair_nets']) // 2} differential pair(s) with route_diff",
                'pairs found by name, routed before the single nets; a pair net '
                'left in a DRC violation is routed again single-ended'
                + ('; a pair the bus step hands on routed is left as it is'
                   if by_bus else ''))
    row('route', 'route', 'route every net' + (' still open' if finish else ''),
        f"grid {a['grid']:g} mm"
        + (f" ({GRID_FINE:g} if an escape of {', '.join(a['lattice_parts'])} ends off it)"
           if a.get('lattice_parts') and not finish else '')
        + (f" ({a['fine_why']})" if a.get('fine_why') and not finish else '')
        + (', power nets ' + ', '.join(
            f"{n} at {rail_width(a, n):g} mm" for n in a['power_nets'][:6])
           + (' ...' if len(a['power_nets']) > 6 else '')
           + f' (the width the board asks of each, at least {RAIL_WIDTH:g})'
           if a['power_nets'] else '')
        + ('; every non-Default net class at its own track width'
           if a.get('board_rules') else '')
        + (', deeper rip-up (congested)' if a['congested'] else '')
        + ('; signals kept off the inner planes' if any(
            float(c) < 0 for c in a['layer_costs']) else '')
        + (f"; {len(a['route_groups'])} route.py calls per pass, each group a "
           f".kicad_dru clearance rule keeps apart first, then the other nets"
           if a.get('route_groups') else ''))
    rungs = a.get('size_rungs') or [{'name': 'floor', 'clearance': a['clearance'],
                                     'track': a['track']}]
    for k, (r, tags) in enumerate(zip(rungs, route_tags(a))):
        if k:
            row(tags[0], 'route',
                f"route every net again at the {r['name']} sizes "
                f"({r['clearance']:g} mm clearance, {r['track']:g} mm track)",
                'only while nets stay open after the wider sizes; from the board '
                'the route step started on, and kept only if it ranks above the '
                'best board so far (#2021)', optional=True)
        for i, tag in enumerate(tags[1:], start=2):
            row(tag, 'route', f'route pass {i} on the best board so far',
                f'only while nets stay open, the last pass was kept, and the router '
                f'effort stays within --effort-factor {effort_factor:g} x the first '
                f"pass's at these sizes; may cross the planes at "
                f"{PLANE_FALLBACK_COST:g}", optional=True)
    if a['power_nets']:
        row('rails', 'route', 'draw the power tracks as wide as they fit on the board to ship',
            'the finishing step (route.py --rails-only): after every step that lays copper, '
            'so that no pass finds less room for it')
    rules = {k: a[k] for k in ('clearance', 'track', 'via', 'drill', 'fine_via',
                               'fine_drill', 'grid', 'pair_gap', 'pair_width')}
    rules['size_rungs'] = rungs
    src = a.get('rules_source') or "the fab defaults (the board has no .kicad_pro)"
    cf = a.get('custom_floors') or {}
    if cf:
        src += ('; the first rung held at what the board\'s .kicad_dru holds every net to ('
                + ', '.join(f"{k} {v[0]:g} mm" + (f" by '{v[1]}'" if v[1] else '')
                            for k, v in sorted(cf.items())) + ')')
    extra = {'bus': a['bus']} if 'bus' in a else {}
    return {'mode': 'finish' if finish else 'full', 'rules': rules, **extra,
            'rules_source': a.get('rules_source'),
            'board_rules': bool(a.get('board_rules')),
            'floor_first': bool(a.get('floor_first')),
            'rules_why': (('the board\'s own rules (--board-rules): its Default net '
                           'class, held at its Board Setup minimums, every other class '
                           'at its own, and a net narrowed only down to those minimums '
                           '(--escalation board); read from ' + src)
                          if a.get('board_rules') else
                          ('the fab floor for every step (--floor-first): a net class '
                           'above it is aspirational, so the route steps cap every '
                           'class at it; read from ' + src)
                          if a.get('floor_first') else
                          ('the standard fab tier first, every net class capped at '
                           'it (a class above it is aspirational); a net '
                           'that cannot complete is narrowed by the step itself '
                           '(--fab-tier auto --escalation fab), a fanout that drops '
                           'balls retries at the fab floor, and while nets stay open '
                           'the route step runs again at each narrower size rung '
                           '(' + ' -> '.join(f"{r['name']} {r['clearance']:g}/"
                                              f"{r['track']:g}" for r in rungs)
                           + '); read from ' + src)),
            'layers': a['layers'],
            'layer_costs': a['layer_costs'], 'planes': a['planes'],
            'power_nets': a['power_nets'], 'pair_nets': a['pair_nets'],
            'power_widths': {n: rail_width(a, n) for n in a['power_nets']},
            'parts': a['parts'], 'not_fanned': a.get('not_fanned', []),
            'unselectable': a.get('unselectable', []),
            'congested': a['congested'], 'n_nets': a['n_nets'],
            'effort_factor': effort_factor, 'keep_placement': bool(keep_placement),
            'steps': rows}


def bus_handoff(before, after, arrays, summary=None):
    """What the bus step handed on, read off the boards BEFORE and AFTER it:
    {'served': the ARRAYS with copper the step laid (a track end or a via, on
    the pad's own net) on a pad of them -- an array it fanned out, which no
    later fanout fans again but for its differential pairs' balls
    (refan_served_pairs) --, 'nets': the nets AFTER's records hold
    protected and BEFORE's do not (the lanes handed on, and the poured nets
    the step laid copper of), 'names': every net name of AFTER, 'balls':
    {served array: the net names of its pads}, 'teeth': {served array: the
    legs of the differential pairs the step laid a TOOTH for there} -- read
    off its SUMMARY's `pair_teeth` (awx/served_pairs.py): a pair the pair step
    goes on from as it stands, which no fanout fans again --, 'before':
    BEFORE}."""
    from kicad_parser import parse_kicad_pcb
    from protected_nets import read_protected_nets, pro_path_for_board
    with contextlib.redirect_stdout(sys.stderr):
        pa, pb = parse_kicad_pcb(before), parse_kicad_pcb(after)

    def name(p, i):
        return p.nets[i].name if i in p.nets else ''

    def seg(p, s):
        return (name(p, s.net_id), s.layer, round(s.start_x, 3), round(s.start_y, 3),
                round(s.end_x, 3), round(s.end_y, 3))

    def via(p, v):
        return (name(p, v.net_id), round(v.x, 3), round(v.y, 3))
    copper = lambda p: [s for s in p.segments if not getattr(s, 'graphic', False)]  # noqa: E731
    had = {seg(pa, s) for s in copper(pa)} | {via(pa, v) for v in pa.vias}
    laid = {}                           # net name -> [(x, y)] of new track ends and vias
    for s in copper(pb):
        if seg(pb, s) not in had:
            laid.setdefault(name(pb, s.net_id), []).extend(
                [(s.start_x, s.start_y), (s.end_x, s.end_y)])
    for v in pb.vias:
        if via(pb, v) not in had:
            laid.setdefault(name(pb, v.net_id), []).append((v.x, v.y))

    def on(p):
        return any(abs(x - p.global_x) <= p.size_x / 2 + 1e-3
                   and abs(y - p.global_y) <= p.size_y / 2 + 1e-3
                   for x, y in laid.get(p.net_name, ()) if p.net_name)
    served = [ref for ref in arrays if ref in pb.footprints
              and any(on(p) for p in pb.footprints[ref].pads)]
    nets = sorted(set(read_protected_nets(pro_path_for_board(after)))
                  - set(read_protected_nets(pro_path_for_board(before))))
    teeth = {}
    for t in (summary or {}).get('pair_teeth') or ():
        if t.get('ref') in served:
            teeth.setdefault(t['ref'], []).extend(t.get('legs') or ())
    return {'served': served, 'nets': nets,
            'names': sorted({n.name for n in pb.nets.values() if n.name}),
            'balls': {ref: sorted({p.net_name for p in pb.footprints[ref].pads if p.net_name})
                      for ref in served},
            'teeth': {ref: sorted(set(v)) for ref, v in teeth.items()},
            'before': before}


def teeth_said(h):
    """The decision's words for the pairs the bus step H laid teeth for:
    '' when none."""
    t = (h or {}).get('teeth') or {}
    n = sum(len(v) // 2 for v in t.values())
    return (f"; {n} differential pair(s) leave {', '.join(sorted(t))} by the step's teeth, "
            f"left out of the fanouts: the pair step goes on from them" if n else '')


def bus_step(ch, a):
    """2a. The buses (analyze's `bus`), routed whole by route_bus on the poured
    board at the chain's sizes, as the plan skill's bus step: one call, every
    bus it finds, at the step's default rounds (routing_defaults.BUS_ROUNDS,
    passed so the recorded command carries it), at the chain's clearance as a
    ceiling, or with --board-rules at bus_clearance's with the board's own
    escalation (no class clamped). Kept when it laid copper on an array it
    serves, nothing on the board it hands on refuses it (bus_shortfalls: every
    bus's process ended and named its nets, no violation added; its own nets
    left open are said, the route step joins them) and that board ranks no lower than the board
    before it (fewer open nets, then fewer violations); else, like a failed
    step, the chain continues from the board before it and the arrays are
    fanned out as usual -- the chain the step's switch would run off. Returns
    bus_handoff's record for a kept step, else None."""
    bus = a.get('bus') or {}
    if not bus.get('buses'):
        return None
    if bus.get('missing'):
        ch.skip('bus', bus['missing'])
        ch.decide('bus', False, f"not run: {bus['missing']}; the arrays are fanned out "
                                f"as usual")
        return None
    before = ch.cur
    out, summary, _ = ch.run('bus', [
        '{IN}', '{OUT}', '--rounds', str(routing_defaults.BUS_ROUNDS), '--inproc', *bus_size_args(a),
        *[v for s_, d_ in sorted((a.get('bus_group_from') or {}).items()) for v in ('--group-from', f'{s_}={d_}')]],
        'bus', hold=True)
    after_it = '; the chain continues from the board before it and fans the arrays out as usual'
    if not out:
        ch.decide('bus', False, 'the bus step failed' + after_it)
        return None
    base = (ch.held or {}).get('result') or ''
    h = bus_handoff(before, out, bus['arrays'], summary)
    if not h['served']:
        ch.end_step(result=base + '; laid no copper on its arrays: not kept', kept=False)
        ch.decide('bus', False, f"it laid no copper on {', '.join(bus['arrays'])}: "
                                f"every bus came through as it came" + after_it)
        return None
    g0, g1 = ch.grade(before), ch.grade(out)
    short, open_own, failed = bus_shortfalls(summary, g0, g1, out) if g1 is not None else ([], [], [])
    if short:
        said = 'refused on the board it hands on: ' + '; '.join(short)
        ch.end_step(result=f"{base}; {said}: not kept", grade=g1, kept=False)
        ch.decide('bus', False, said + after_it)
        return None
    if g1 is None or (g0 is not None and _improves(g0, g1)):
        said = 'a checker could not grade it' if g1 is None else (
            f"{g1['open']} open, {g1['drc']} DRC ranks below the board before it "
            f"({g0['open']} open, {g0['drc']} DRC)")
        ch.end_step(result=f"{base}; {said}: not kept", grade=g1, kept=False)
        ch.decide('bus', False, said + after_it)
        return None
    ch.accept(out)
    still = (f"; {len(open_own)} of its own nets left open for the route step: " + ', '.join(open_own[:6])
             + (' ...' if len(open_own) > 6 else '')) if open_own else ''
    if failed:
        still += '; ' + '; '.join(failed) + ": its nets are the chain's, the other buses kept"
    ch.end_step(result=f"{base}; {g1['open']} open, {g1['drc']} DRC{still}: kept", grade=g1,
                kept=True)
    left = [r for r in bus['arrays'] if r not in h['served']]
    ch.decide('bus', True,
              f"kept: it served {', '.join(h['served'])}, whose fanouts are skipped"
              + (f"; {', '.join(left)}, with no copper of it, fanned out as usual"
                 if left else '')
              + f"; {len(h['nets'])} net(s) handed on protected, left out of the "
                f"fanouts and the pair step" + teeth_said(h) + still, served=h['served'], protected=h['nets'],
              left_open=open_own, failed=failed, board=out)
    return h


def bus_shortfalls(summary, g0, g1, out):
    """(why the bus step's result is refused, the step's own nets left open, the buses that failed) on OUT, the board
    it hands on -- judged there, after the group's buses are merged and the step's repairs and ties are done, never on a
    bus's own grade line, which is written before them. Refused, one line per reason ([] when nothing is): a summary
    that names no bus, or a violation OUT has that the board before it (G0) had not (G1, the chain's grade of OUT) -- a
    net's length rules left out (_routing_violations: the path the chain takes without the step tunes no length
    either). FAILED, one line a bus: a bus whose process failed or wrote no summary of its nets (route_bus's summary).
    It is said, not refused: route_bus merges only the buses that ended, so OUT carries none of a failed bus's copper
    and its nets are the chain's as on a board with no bus step -- the other buses are kept, as the bus step's own
    chain keeps them (one bus with no end for two of its nets threw away the three the step had laid clean). LEFT OPEN: every net a bus of the step routed or put back (its own summary)
    that G1 reads open on OUT, by its board name. They are said, not refused: the chain's route step joins such nets
    (on the test boards it joins every one the step leaves, which a fanout of the arrays would not), so a step that
    leaves a few does better kept than thrown away. A walled ball is said in the step's result, not counted here."""
    buses = (summary or {}).get('buses') or []
    if not buses:
        return ['its summary names no bus'], [], []
    refused, failed = [], []
    names = set()
    for b in buses:
        if b.get('exit') != 0:
            failed.append(f"{b.get('src')}->{b.get('dest')} exited {b.get('exit')}")
            continue
        try:
            with open(b['summary'], encoding='utf-8') as fh:
                s_ = json.load(fh)
        except (OSError, ValueError, TypeError, KeyError):
            failed.append(f"{b.get('src')}->{b.get('dest')} wrote no summary of its nets")
            continue
        names |= set(s_.get('routed') or []) | set(s_.get('refused') or {})
    added = _routing_violations(g1) - _routing_violations(g0 or {})
    if added > 0:
        refused.append(f"{added} violation(s) more than the board before it")
    key = _bus_net_key(out) if names else (lambda n: n)
    left = sorted(n for n in (g1.get('open_nets') or ()) if n in names or key(n) in names)
    return refused, left, failed


#: check_drc's violations of a net's LENGTH rules (.kicad_dru length / skew constraints): no step of the chain tunes a
#: length, the bus step's lanes no more than the fanouts and route passes that run in its place, so the bus step's keep
#: test does not count them as a violation the step made (#2155)
LENGTH_RULE_TYPES = frozenset({'length-out-of-range', 'skew-out-of-range'})


def _routing_violations(g):
    """A chain grade's violations, less those of a net's length rules (LENGTH_RULE_TYPES); the plain count where the
    grade carries no per-type count"""
    by = g.get('drc_by_type')
    if by is None:
        return g.get('drc', 0) or 0
    return sum(n for k, n in by.items() if k not in LENGTH_RULE_TYPES)


def _bus_net_key(board):
    """A board net name -> the bus step's own name for it (coherent_nets.namer: the whole route's names, a sheet's
    path dropped), read off BOARD"""
    _awx()
    import coherent_nets
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        return coherent_nets.namer(parse_kicad_pcb(board))


def costs_after_bus(ch, h, costs):
    """The layer costs of the steps after the bus step (handoff H, None when
    it was not kept): COSTS, with every forbidden plane priced at
    PLANE_FALLBACK_COST once a bus step was kept.

    The bus step prices a plane, it does not keep off it: its lanes run on
    every layer, and its own check that it walled no ball in counts every
    layer. So it hands on balls whose only way out crosses a plane. With the
    planes forbidden, such a net has no way at all in the first route pass,
    the pass routes everything else across its ground, and a later pass has to
    rip that to reach it."""
    if not h or not any(float(c) < 0 for c in costs):
        return costs
    priced = [str(PLANE_FALLBACK_COST) if float(c) < 0 else c for c in costs]
    ch.decide('planes', True,
              f"priced at {PLANE_FALLBACK_COST:g} from the first step after the buses, "
              f"not forbidden: the bus step's lanes cross the planes, and it hands on "
              f"balls whose only way out does", layer_costs=priced)
    return priced


def _copper_block(content, uuid, kinds=('(segment', '(via', '(arc')):
    """(start, end) of the track or via block of CONTENT whose uuid is UUID,
    or None."""
    from kicad_writer import _sexpr_block_end
    k = content.find(f'(uuid "{uuid}")')
    if k < 0:
        return None
    a = max(content.rfind(kind, 0, k) for kind in kinds)
    if a < 0:
        return None
    e = _sexpr_block_end(content, a)
    return (a, e) if e > k else None


def take_up_laid(ch, before, after, names, tag, parent, said=None, within=None):
    """The board AFTER with the nets NAMES returned to the copper BEFORE gave
    them -- the copper one step laid for them taken out -- written as the
    chain's next board (siblings carried, named for TAG), its path returned;
    AFTER itself when the step laid them nothing. What the step laid is the
    tracks and vias BEFORE did not have (by uuid), and those it CHANGED: a
    track or via BEFORE has (its uuid) that stands in AFTER at another place,
    on another layer or at another size is put back as BEFORE has it. Taken
    up without it, the added half of a change went and the changed half
    stayed: a stub the step moved to another layer, with the via it added
    in the pad to reach it, kept the layer and lost the via, and stood cut
    off its pad. Said as a decision about PARENT, the step whose copper it
    takes up, so the Autorouter tab shows it on that step's row (a decision
    is matched to a row by its tag). SAID(nets, tracks, vias): the decision's
    words, when the copper is not the pair step's single-ended fallback's.
    WITHIN (x0, y0, x1, y1): only a via in the box, and a track with an end
    in it."""
    import contextlib
    import io as _io
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import remove_segments_from_content, remove_vias_from_content
    with contextlib.redirect_stdout(_io.StringIO()), contextlib.redirect_stderr(_io.StringIO()):
        pb, pa = parse_kicad_pcb(before), parse_kicad_pcb(after)
    had = {x.uuid for x in list(pb.segments) + list(pb.vias) if x.uuid}
    ids = {i for i, n in pa.nets.items() if n.name in set(names)}
    segs = [s for s in pa.segments if s.net_id in ids and s.uuid and s.uuid not in had]
    vias = [v for v in pa.vias if v.net_id in ids and v.uuid and v.uuid not in had]

    def where(x):
        if hasattr(x, 'start_x'):
            return (round(x.start_x, 6), round(x.start_y, 6), round(x.end_x, 6), round(x.end_y, 6),
                    x.layer, round(x.width, 6))
        return (round(x.x, 6), round(x.y, 6), round(x.size, 6), round(x.drill, 6), tuple(x.layers))
    was = {x.uuid: x for x in list(pb.segments) + list(pb.vias) if x.uuid}
    changed = [(x, was[x.uuid]) for x in list(pa.segments) + list(pa.vias)
               if x.net_id in ids and x.uuid and x.uuid in was
               and type(x) is type(was[x.uuid]) and where(x) != where(was[x.uuid])]
    if within:
        def inside(x, y):
            return within[0] <= x <= within[2] and within[1] <= y <= within[3]

        def in_box(x):
            return inside(x.x, x.y) if not hasattr(x, 'start_x') else \
                inside(x.start_x, x.start_y) or inside(x.end_x, x.end_y)
        segs = [s for s in segs if inside(s.start_x, s.start_y) or inside(s.end_x, s.end_y)]
        vias = [v for v in vias if inside(v.x, v.y)]
        changed = [(x, b) for x, b in changed if in_box(x) or in_box(b)]
    if not segs and not vias and not changed:
        return after
    with open(after, encoding='utf-8') as fh:
        content = fh.read()
    names_by_id = ({i: n.name for i, n in pa.nets.items()}
                   if board_uses_name_nets(content) else None)
    content, n_s = remove_segments_from_content(content, segs, names_by_id)
    content, n_v = remove_vias_from_content(content, vias, names_by_id)
    if changed:
        with open(before, encoding='utf-8') as fh:
            content_b = fh.read()
        for x, _b in changed:
            ab, bb = _copper_block(content, x.uuid), _copper_block(content_b, x.uuid)
            if ab and bb:
                content = content[:ab[0]] + content_b[bb[0]:bb[1]] + content[ab[1]:]
                if hasattr(x, 'start_x'):
                    n_s += 1
                else:
                    n_v += 1
        segs = segs + [x for x, _b in changed]
    ch.end_step()
    ch.n += 1
    out = os.path.join(ch.work, f'step{ch.n:02d}_{tag}.kicad_pcb')
    with contextlib.redirect_stdout(_io.StringIO()):
        copy_board(after, out)
    with open(out, 'w', encoding='utf-8') as fh:
        fh.write(content)
    nets = sorted({pa.nets[x.net_id].name for x in segs + vias})
    ch.decide(parent, True, said(nets, n_s, n_v) if said else
              f"took up the copper the pair step laid single-ended for {len(nets)} pair net(s) it "
              f"could not couple ({n_s} track(s), {n_v} via(s)): the route step routes them with every "
              f"other net", board=out, nets=nets, step=tag)
    return out


def fanout_track(a, r):
    """The width a fanout draws at size rung R: the rung's track, held at the
    widest per-layer floor the board's custom rules set for every net
    (custom_rule_floors 'fanout_track'), since a fanout draws one width on
    every layer it may use."""
    f = (a.get('custom_floors') or {}).get('fanout_track')
    return _num(max(r['track'], f[0])) if f else r['track']


def _bga_variants(a, ref, pitch, L, costs, r, nets, extra=(), dogbone=True):
    """REF's escape attempts with bga_fanout at size rung R, as (args, name):
    the working via, then the fine via (one rung when they are the same via),
    then (DOGBONE) the fine via with dogbone escapes. NETS: its --nets; EXTRA:
    more of its arguments."""
    fine = pitch <= FINE_VIA_PITCH
    v, d = (a['fine_via'], a['fine_drill']) if fine else (a['via'], a['drill'])
    base = ['{IN}', '--output', '{OUT}', '--component', ref,
            '--nets', *nets, '--layers', *L, '--layer-costs', *costs,
            '--track-width', str(fanout_track(a, r)), '--grid-step', str(a['grid']),
            # the ceiling too, as on the route steps: bga_fanout
            # honours and keeps the net classes without one (#1529)
            *_fanout_rules_args(a, r['clearance']), *extra]
    vias = dict.fromkeys([(v, d), (a['fine_via'], a['fine_drill'])])
    out = [(base + ['--via-size', str(sv), '--via-drill', str(sd)],
            f'{sv:g}/{sd:g} via') for sv, sd in vias]
    if dogbone:
        out.append((out[-1][0] + ['--escape-method', 'dogbone'],
                    out[-1][1] + ', dogbone'))
    return out


def _rung_ladder(variants, rungs):
    """A part's fanout ladder from VARIANTS(rung) at the chain's size RUNGS, as
    (args list, names): #2021, the part's first escape at the first rung, then
    every escape at the fab floor -- the plan skill's fanout retry, which re-runs
    a part that drops balls or grazes at the manufacturing floor."""
    if len(rungs) > 1:
        tried = [(args, f"{name}, {rungs[0]['name']} {rungs[0]['clearance']:g} mm")
                 for args, name in variants(rungs[0])[:1]]
        tried += [(args, f"{name}, {rungs[-1]['name']} {rungs[-1]['clearance']:g} mm")
                  for args, name in variants(rungs[-1])]
    else:
        tried = variants(rungs[0])
    return [t[0] for t in tried], [t[1] for t in tried]


def served_pair_legs(a, h, ref):
    """The legs (P, N in turn) of the differential pairs of a['pair_nets'] the
    bus step H did not hand on and both of whose legs have a ball on REF, an
    array it served -- but a pair the step laid a tooth for at REF (H's
    'teeth'): it leaves the array as a pair already."""
    on = set(((h or {}).get('balls') or {}).get(ref) or ())
    bus = set((h or {}).get('nets') or ())
    teeth = set(((h or {}).get('teeth') or {}).get(ref) or ())
    pn = a['pair_nets']
    return [n for i in range(0, len(pn) - 1, 2) for n in pn[i:i + 2]
            if not {pn[i], pn[i + 1]} & bus and {pn[i], pn[i + 1]} <= on
            and not {pn[i], pn[i + 1]} <= teeth]


def refan_served_pairs(ch, a, h, ref, pitch, L, costs, rungs):
    """3a. The balls of the differential pairs on REF, a ball array the bus
    step H served (served_pair_legs), fanned out again as pairs.

    The bus step serves every ball of an array it fans out, a ball of a net it
    does not route with a via beside it, from which the route step goes on.
    The pair step cannot go on from two such vias: it starts a coupled pair at
    its two legs' escapes, and inside the ball field the vias of the other
    balls leave no room for one -- every via site taken, one track between two
    rows of vias -- so such a pair went to the route step single-ended. So
    their copper is taken up and bga_fanout escapes those balls again with
    --diff-pairs, each pair's two legs together to the array's edge, as it does
    an array the chain fans out, holding every part where it stands (no later
    step moves a part by an array the bus step served) -- by its ladder but the
    dogbone escape, which is the bus step's own again (a via at the gap site
    beside each ball, a single run from it), the pair's legs apart. The other
    balls, the bus's lanes and its other copper stay as the step left them.

    A pair the fanout cannot escape whole -- a ball of it dropped, or its
    copper in a violation -- keeps the bus step's escapes: a ball is never
    left bare that had one, nor the field left with a violation it did not
    have. The fanout is run again for the pairs it escaped whole, until it
    escapes every pair it is given, or none is left. Returns the kept rung
    (fan_ladder's), or None when no pair was fanned again (the board as the
    bus step left it)."""
    legs = served_pair_legs(a, h, ref)
    if not legs or not h.get('before'):
        return None
    from kicad_parser import parse_kicad_pcb
    from bga_fanout.geometry import movable_passive
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(ch.cur)
    held = sorted({fp.reference for k, fp in pcb.footprints.items()
                   if k != ref and fp.reference and movable_passive(
                       fp, pcb, [p for p in fp.pads if any(str(l).endswith('.Cu') for l in p.layers)])})
    gap = str(a.get('pair_gap', _num(max(0.1, a['clearance']))))
    # (the escapes taken up are the step's at this array alone: a pair with balls on two arrays it served keeps its
    # copper at the other, and there the copper an earlier array's fanout laid it)
    xs = [p.global_x for p in pcb.footprints[ref].pads]
    ys = [p.global_y for p in pcb.footprints[ref].pads]
    box = (min(xs) - pitch, min(ys) - pitch, max(xs) + pitch, max(ys) + pitch)
    start, left = ch.cur, list(legs)

    def pairs_of(ns):
        return [ns[i:i + 2] for i in range(0, len(ns) - 1, 2)]

    def base(n):
        return n[:-2] if n[-2:] in ('_P', '_N') else n[:-1]
    while left:
        globs = [a['globs'].get(n, n) for n in left]
        ch.cur = take_up_laid(
            ch, h['before'], start, left, f'fanout_{ref}_pairs', f'fanout_{ref}',
            said=lambda nets, n_s, n_v: (
                f"took up the bus step's escapes of the balls of {len(nets) // 2} differential "
                f"pair(s) on {ref} ({n_s} track(s), {n_v} via(s)), to fan them out again as pairs"),
            within=box)
        extra = (['--diff-pairs', *globs, '--diff-pair-gap', gap]
                 + (['--immovable-refs', ','.join(held)] if held else []))
        ladder, names = _rung_ladder(
            lambda r: _bga_variants(a, ref, pitch, L, costs, r, globs, extra, dogbone=False), rungs)
        best = fan_ladder(ch, {'ref': ref, 'tool': 'bga', 'ladder': ladder, 'input': ch.cur,
                               'rung_names': names})
        lost = set(best['unescaped']) if best else set(left)
        if best and best['grazes']:
            # (a pair whose escape a violation names is no more escaped whole than one with a ball dropped: the
            # bus step left its field clean)
            lost |= set(ch.drc_nets(best['out']) or ()) & set(left)
        whole = [n for pr in pairs_of(left) if not set(pr) & lost for n in pr]
        if whole == left:
            ch.accept(best['out'])
            kept = [base(pr[0]) for pr in pairs_of(legs) if pr[0] not in left]
            ch.decide(f'fanout_{ref}', True,
                      f"the balls of {len(left) // 2} differential pair(s) the bus step served "
                      f"with a via beside each fanned out again as pairs (from no via in the "
                      f"ball field does a coupled pair leave it): kept rung {best['rung']} "
                      f"({names[best['rung']]}), escaped {best['escaped']}, "
                      f"{best['grazes']} graze(s)"
                      + (f"; {', '.join(kept)} keep the bus step's escapes: the fanout could not "
                         f"escape both their balls" if kept else ''), board=best['out'])
            return best
        left = whole
    ch.cur = start
    ch.decide(f'fanout_{ref}', False,
              f"the fanout escaped no differential pair on {ref} whole: every pair keeps the "
              f"bus step's escapes")
    return None


def pair_step_followups(ch, a, pair_in, out, s, before, pairs=None):
    """What the chain does after the pair step OUT (from PAIR_IN; S its
    summary, BEFORE the DRC nets of its input): returns (rip, reroute), the
    route step's rip globs and the pair nets laid again single-ended first.

    A pair it could not couple is left to the route step, with whatever stubs
    it laid; those stubs block the partner unless they may be ripped (rip).
    What its single-ended fallback laid for such a pair is taken up: the route
    step routes those members with every other net, from the copper they came
    with (an earlier step's escapes stay). Laid first, one at a time, a
    fallback member ran along an edge connector's finger row just past the
    fingers' inner ends and sealed five fingers' only exit; the route step
    routed round it and could not take it up (two such tracks, ripped one at a
    time, freed nothing), and four pair members and a ground finger shipped
    open. A pair net the step left in a DRC violation is laid again,
    single-ended (reroute) -- graded on the board AFTER the take-up, so a
    member whose violating copper was taken up is not laid alone first after
    all, and a coupled pair whose only violation was against that copper keeps
    its route. PAIRS: the pair nets the step was given (all of a['pair_nets']
    when None); a pair the bus step handed on routed is none of them, and is
    never laid again single-ended."""
    pairs = list(a['pair_nets']) if pairs is None else list(pairs)
    left = list((s or {}).get('single_ended_followup_nets') or [])
    rip = [a['globs'][n] for n in left if n in a['globs']]
    if left:
        ch.accept(take_up_laid(ch, pair_in, out, left, 'diffpairs_uncoupled', 'diffpairs'))
    after = ch.drc_nets(ch.cur)
    reroute = []
    if None not in (before, after):
        reroute = sorted((after - before) & set(pairs))
    taken = (len(a['pair_nets']) - len(pairs)) // 2
    ch.decide('diffpairs', True,
              '; '.join(x for x in (
                  f"{taken} pair(s) the bus step handed on routed left as "
                  f"they are" if taken else '',
                  f"{len(rip)} uncoupled pair net(s) the route step may rip"
                  if rip else '',
                  f"{len(reroute)} pair net(s) left in a DRC violation, "
                  f"routed again single-ended: {', '.join(reroute)}"
                  if reroute else '') if x) or 'every pair kept as routed',
              rip=rip, reroute=reroute)
    return rip, reroute


def run_plan(board, output, a, work, finish=False, effort_factor=2.0, keep_placement=False):
    ch = Chain(board, work, clearance=a['clearance'], baseline=os.path.abspath(board))
    L = a['layers']
    costs = [str(c) for c in a['layer_costs']]
    if finish:
        return route_passes(ch, a, L, costs, effort_factor, finish=True)

    # 1b. the fine-pitch parts' pins onto the coarse grid (of the frame the
    # fanouts run in), so their fanouts end every escape there; refused, the
    # board fans out and routes fine -- but for a move the frame asks for
    # (analyze's own_frame): the board then routes in its own frame, its
    # parts moved onto the grid there, as analyze plans a board whose parts
    # the frame would cost the coarse grid
    def align(moves, tag, parent=None):
        ops = []
        for ref, (dx, dy, x, y, _rot) in sorted(moves.items()):
            ops += ['set', ref, f'{x + dx:.6f}', f'{y + dy:.6f}']
        what = ', '.join(f'{ref} by ({dx:g}, {dy:g}) mm'
                         for ref, (dx, dy, *_r) in sorted(moves.items()))
        out, _, _ = ch.run('pose', ['{IN}', '{OUT}', *ops, '--allow-routed'], tag, parent=parent)
        if out:
            ch.accept(out)
        return out, what
    if a.get('moves'):
        out, what = align(a['moves'], 'align')
        own = a.get('own_frame')
        if out:
            ch.decide('align', True, f'moved {what}: its pins sit on the {GRID_COARSE:g} mm grid'
                      + (' of the frame the fanouts run in' if a.get('frame') else ''), board=out)
        elif own is None:
            a['grid'], a['lattice_parts'] = GRID_FINE, []
            ch.decide('align', False, f'place_pose refused moving {what}; the board '
                                      f'fans out and routes on {GRID_FINE:g} mm')
        else:
            said = f'place_pose refused moving {what} onto the grid of the frame'
            if own['moves']:
                out, what = align(own['moves'], 'align_own', parent='align')
            if own['moves'] is not None and (out or not own['moves']):
                a['frame'], a['moves'] = None, own['moves']
                ch.decide('align', True, said + "; the board routes in its own frame" + (
                    f", where it moved {what}: their pins sit on the {GRID_COARSE:g} mm grid" if out else
                    f", where its pins sit on the {GRID_COARSE:g} mm grid"), board=ch.cur)
            else:
                a['frame'], a['grid'], a['lattice_parts'] = own['frame'], GRID_FINE, []
                ch.decide('align', False, said + (f', and moving {what} in its own' if own['moves'] else '')
                          + f': the board fans out and routes on {GRID_FINE:g} mm')
            if not a['frame']:
                ch.skip('frame', 'the align step left the board in its own frame')

    # 2. planes, first
    def pour(planes, tag, parent=None, seeds=(), keep_copper=False, beneath=(), keep_pours=False):
        local = [l for l in a.get('local_layers') or () if l not in beneath]
        return ch.run('planes', [
            '{IN}', '{OUT}', '--nets', *[n for n, _ in planes],
            '--plane-layers', *[l for _, l in planes],
            *(['--skip-existing-zones'] if keep_pours or a.get('kept_pours') else []),
            *pour_args(a),
            *[v for n, l, (x, y) in seeds for v in ('--via-place', f'{n}:{l}:{x:.4f},{y:.4f}')],
            *(['--local-layers', *local] if local else []),
            *(['--sheet-yields', *a['sheet_yields']] if a.get('sheet_yields') else []),
            *(['--beneath', *beneath] if beneath else []),
            *(['--keep-copper'] if keep_copper else [])],
            tag, parent=parent)[0]
    poured = False
    if a['planes']:
        pre_planes = ch.cur
        out = pour(a['planes'], 'planes')
        out = spread_pours(ch, a, out, pour)
        out = seed_pours(ch, a, out, pour)
        poured = out is not None
        ch.accept(out)
        # 2''. ...and poured again round the bus step's ends, its ends handed to it as found
        repour_after_ends(ch, a, pour, pre_planes)
        # (the layers as the planes step left them: one given over to the rails is a plane from here on)
        costs = [str(c) for c in a['layer_costs']]

    # 2a. the buses, whole, before any other fanout -- and the planes poured again round their copper
    pre_bus = ch.cur
    h = bus_step(ch, a)
    if h and a['planes']:
        repour_after_bus(ch, a, pour, pre_bus)
    if h:
        # (...and the steps after a kept bus step run with the bus chain's settings -- the ones the bus step's own
        # chain is developed and judged under (awx_settings.CHAIN_ENV); the bus step itself ran without them)
        ch.env = bus_chain_env()
        said = {k: v for k, v in ch.env.items() if k not in os.environ}
        ch.decide('bus_chain', True, "the steps after the bus step run with the bus chain's settings: "
                  + (' '.join(f'{k}={v}' for k, v in said.items()) or 'every one already set in the environment'),
                  env=said)
    # 2b. the frame of the ball arrays (analyze's field_frame) the fanouts and every step after them route in
    if a.get('frame'):
        enter_frame(ch, a['frame'])
    served = h['served'] if h else []
    costs = costs_after_bus(ch, h, costs)

    # 3. fanout, each part the bus step did not serve, with a retry ladder
    # keeping the best escape; the nets it handed on protected left out
    excl = [f"!{a['globs'][n]}" for n in a['plane_nets'] if n in a['globs']]
    for n in (h['nets'] if h else ()):
        g = _glob(n)
        # a net no pattern isolates is excluded with the nets it also selects
        excl.append(f'!{g}' if _selects_exactly(g, n, h['names']) else f'!{n}')
    excl = list(dict.fromkeys(excl))
    fanned = False
    fans = []
    rungs = a.get('size_rungs') or [dict(name='floor', clearance=a['clearance'],
                                         track=a['track'])]
    # (a differential pair's pins on a part the bus step served: the pair
    # step's, which leaves them side by side -- the four-sided fanout splays
    # each pin's stub its own way, and a pair escaped so did not couple)
    names_ = h['names'] if h else []
    pair_excl = [f'!{g}' if _selects_exactly(g, n, names_) else f'!{n}'
                 for n in a['pair_nets'] for g in (_glob(n),)]
    # 3a. a ball array the bus step served: its differential pairs' balls
    # fanned out again as pairs, before every other fanout (refan_served_pairs)
    refanned = {ref for ref, tool, _p in a['parts'] if ref in served and tool == 'bga'
                and served_pair_legs(a, h, ref)}
    for ref, tool, pitch in a['parts']:
        if ref in refanned:
            refan_served_pairs(ch, a, h, ref, pitch, L, costs, rungs)
    for ref, tool, pitch in a['parts']:
        # (a ball array the bus step served is its field's: every ball fanned
        # out, the bus's on their lanes and the others' beside them -- its
        # differential pairs' fanned out again above. A
        # four-sided package it served carries only its bus's lanes, to the
        # bus's pins: its other pins are fanned out here, the nets the step
        # handed on and the pairs' left out. Left bare, a supply pin whose
        # cap sits just beyond it had a pair's run laid across its end by the
        # pair step, and shipped open)
        if ref in served and tool != 'qfn':
            if ref not in refanned:
                ch.skip(f'fanout_{ref}', 'the bus step served every ball of it')
            continue
        excl_ = list(dict.fromkeys(excl + pair_excl)) if ref in served else excl

        def variants(r):
            """The part's escape attempts at size rung R, as (args, name)."""
            if tool == 'bga':
                return _bga_variants(a, ref, pitch, L, costs, r, ['*', *excl])
            tw = str(fanout_track(a, r))
            base = ['{IN}', '--output', '{OUT}', '--component', ref,
                    '--nets', '*', *excl_, '--width', tw,
                    '--grid-step', str(a['grid']),
                    # the ceiling too, as on the route steps: qfn_fanout
                    # honours and keeps the net classes without one (#1529)
                    *_fanout_rules_args(a, r['clearance'])]
            out = [(base, 'stub escape'),
                   (base + ['--escape-method', 'underpad',
                            '--via-size', str(a['fine_via']), '--via-drill', str(a['fine_drill']),
                            '--allow-via-in-pad'],
                    f"under-pad escape, {a['fine_via']:g}/{a['fine_drill']:g} via in pad")]
            return out[1:] if tool == 'mezz' else out
        ladder, names = _rung_ladder(variants, rungs)
        fan = {'ref': ref, 'tool': tool, 'ladder': ladder, 'input': ch.cur,
               'rung_names': names}
        best = fan_ladder(ch, fan)
        fan['best'] = best if best and best['escaped'] > 0 else None
        fans.append(fan)
        if fan['best']:
            ch.accept(best['out'])
            fanned = True
            ch.decide(f'fanout_{ref}', True,
                      f"kept rung {best['rung']} ({names[best['rung']]}): escaped "
                      f"{best['escaped']}, {best['failed']} dropped, "
                      f"{best['grazes']} graze(s)", board=best['out'])
        else:
            ch.decide(f'fanout_{ref}', False,
                      'no rung escaped a ball; the route step routes the part '
                      'from its pads' if best else
                      'no rung produced a board; the route step routes the part '
                      'from its pads')

    # 3b. the grid the board routes on: the coarse one when every fine-pitch
    # part's escapes end on it, else the fine one -- read off the board each
    # fanout wrote (fanout_tips_off_grid), whatever its method, and off what
    # its summary says besides
    if a.get('lattice_parts'):
        off, unsaid = [], []
        for f in fans:
            if f['ref'] in a['lattice_parts']:
                og = (f['best'] or {}).get('off_grid')
                seen = fanout_tips_off_grid(f['input'], f['best']['out'], [f['ref']], GRID_COARSE) \
                    if f['best'] else None
                if seen is None:
                    seen = og           # (a board not read: what the step said, where it said it)
                if seen is None:
                    unsaid.append(f['ref'])
                else:
                    off += [k for k in dict.fromkeys(list(seen) + list(og or ())) if k not in off]
        parts_ = ', '.join(a['lattice_parts'])
        if off or unsaid:
            a['grid'] = GRID_FINE
            ch.decide('route', False, (f"{len(off)} escape(s) end off the {GRID_COARSE:g} mm "
                                      f"grid ({', '.join(off[:6])})" if off else
                                      f"no fanout of {', '.join(unsaid)} left a board to read "
                                      f"where its escapes end off") + f": the board routes on {GRID_FINE:g} mm")
        else:
            ch.decide('route', True, f"every escape of {parts_} ends on the "
                                    f"{GRID_COARSE:g} mm grid: the board routes on it")

    # 4. decaps, once, after the fanouts -- and again after a re-fan that
    # holds the parts it left shorted. After a kept bus step, the parts by the
    # ball arrays it served are not this step's: it fanned those arrays out and
    # cleared the caps beneath them itself, and its escapes run out into the
    # channel beside them, every ball's way out judged with the parts there
    # (route_bus.walled_grade). Moved, such a part stood in an escape's mouth: a
    # resistor beside an array pulled 0.7 mm toward its own net's ball, its pad
    # 0.4 mm ahead of the end of another net's escape between two more at the
    # ball pitch -- no via site at the end, no track's room past the pad -- and
    # that net shipped open. So the step moves the parts near the arrays the
    # chain fanned out (--near), and none where the bus step served them all.
    near = [r for r, tool, _p in a['parts'] if tool == 'bga' and r not in served] if served else None
    if fanned and keep_placement:
        ch.skip('decap', '--keep-placement: no step moves a part')
    elif fanned and near == []:
        ch.skip('decap', 'the bus step served every ball array and cleared the caps beneath them '
                         'itself; the chain fanned out no array of balls'
                         + (', only the pairs\' balls of one it served, every part held'
                            if refanned else ''))
    elif fanned:
        decap = ['{IN}', '{OUT}', '--clearance', str(a['clearance'])] + (['--near', *near] if near else [])
        out, _, _ = ch.run('decap', decap, 'decap')
        ch.accept(out)
        if out:
            refan(ch, fans, decap)
    elif a['parts']:
        ch.skip('decap', 'no fanout after the bus step escaped a ball, and the bus '
                         'step cleared the caps beneath the arrays it fanned out itself'
                if served else 'no fanout escaped a ball, so there is no fanout '
                               'copper to clear the caps off')

    # 4'. every other layer poured, once the arrays' balls have their vias -- round the bus step's copper, where there was
    # one -- and before anything else is routed: the pairs and the route step find the rails' and the ground's pads joined
    # where they stand
    if OTHER_LAYERS and (poured or a.get('poured')):
        out = pour_other_layers(ch, a, pour, 'planes_others', keep_copper=bool(h))
        if out:
            ch.accept(out)
            costs = costs_all_poured(a, costs)

    # 5. diff pairs first, but for a pair the bus step handed on routed
    rip, reroute = [], []
    bus_nets = set(h['nets']) if h else set()
    pairs = [n for i in range(0, len(a['pair_nets']) - 1, 2) for n in a['pair_nets'][i:i + 2]
             if not {a['pair_nets'][i], a['pair_nets'][i + 1]} & bus_nets]
    if a['pair_nets'] and not pairs:
        ch.skip('diffpairs', 'the bus step handed on every pair routed')
    if pairs:
        before = ch.drc_nets(ch.cur)
        out, s, _ = ch.run('diff', [
            '{IN}', '{OUT}', '--nets', *[a['globs'][n] for n in pairs],
            '--track-width', str(a.get('pair_width', _num(max(0.1, a['track'])))),
            '--diff-pair-gap', str(a.get('pair_gap', _num(max(0.1, a['clearance'])))),
            *_rules_args(a),
            '--via-size', str(a['via']), '--via-drill', str(a['drill']),
            '--layers', *L, '--layer-costs', *costs,
            '--grid-step', str(a['grid'])], 'diffpairs')
        pair_in = ch.cur
        ch.accept(out)
        if out:
            rip, reroute = pair_step_followups(ch, a, pair_in, out, s, before, pairs=pairs)

    return join_pours(ch, a, *route_passes(ch, a, L, costs, effort_factor, rip=rip, reroute=reroute))


def fanout_tips_off_grid(before, after, refs, grid):
    """THE TIPS A FANOUT LEFT OFF THE GRID, read off the board it wrote: each
    end of a track the step laid on AFTER (its copper less BEFORE's) that no
    other copper of its net meets -- the ends the route step takes the nets
    on from (qfn_fanout.copper_tips) -- off GRID, named 'REF.PAD' by the pad
    of its net on a part of REFS nearest it (qfn_fanout.tip_names). The
    board, not the step's summary: a fanout that ends its escapes off the
    grid and does not say so (a method with no such report) routes the
    board on the grid all the same, every tip reached by a connector the
    route step cannot know is clear. None where a board cannot be read."""
    import collections
    import qfn_fanout as QF
    from kicad_parser import parse_kicad_pcb
    try:
        with contextlib.redirect_stdout(sys.stderr):
            pa, pb = parse_kicad_pcb(before), parse_kicad_pcb(after)
    except Exception as e:                                          # noqa: BLE001
        print(f"AUTOROUTE: the escapes' ends of {', '.join(refs)} not read ({type(e).__name__}: {e})",
              file=sys.stderr)
        return None

    def key(p, s):
        a_ = (round(s.start_x, 4), round(s.start_y, 4))
        b_ = (round(s.end_x, 4), round(s.end_y, 4))
        return (p.nets[s.net_id].name if s.net_id in p.nets else '', s.layer, min(a_, b_), max(a_, b_))
    had = collections.Counter(key(pa, s) for s in pa.segments if not getattr(s, 'graphic', False))
    new = []
    for s in pb.segments:
        if getattr(s, 'graphic', False):
            continue
        k = key(pb, s)
        if had[k] > 0:
            had[k] -= 1
        else:
            new.append(s)
    tips = [t for t in QF.copper_tips(pb, new) if not QF.on_grid(t[1], grid)]
    return QF.tip_names(pb, tips, refs)


def rung_grazes(summary):
    """The clearance rows a fanout rung's own copper left that no later step
    clears: its JSON_SUMMARY drc_grazes, less those on a part the decap step
    moves. A grade that errored or never ran counts none: it measured nothing."""
    g = (summary or {}).get('drc_grazes') or {}
    return int(g.get('total') or 0) - int(g.get('deferred_to_decap') or 0)


def fan_ladder(ch, fan, rungs=None, hold=(), tag=''):
    """Run FAN's fanout ladder (or the RUNGS of it named) until a rung escapes
    every ball and leaves no graze; returns the rung that escaped most, then
    grazed least (#1685), the earliest of equals, as {'escaped', 'failed',
    'grazes', 'out', 'rung', 'unescaped' (the nets of its balls it did not
    escape)}, or None when no rung produced a board. HOLD names
    the parts the fanout keeps off as if locked (bga_fanout --immovable-refs)."""
    ref = fan['ref']
    best = None
    for i in (range(len(fan['ladder'])) if rungs is None else rungs):
        args = fan['ladder'][i] + (['--immovable-refs', *hold] if hold else [])
        step = f'fanout_{ref}' + (f'_r{i}' if i else '') + tag
        out, s, _ = ch.run('bga' if fan['tool'] == 'bga' else 'qfn', args, step,
                           parent='refan' if tag else (f'fanout_{ref}' if i else None))
        if not out:
            continue
        escaped = int((s or {}).get('escaped', 0))
        failed = int((s or {}).get('failed', 0) or 0)
        grazes = rung_grazes(s)
        if best is None or (escaped, -grazes) > (best['escaped'], -best['grazes']):
            best = {'escaped': escaped, 'failed': failed, 'grazes': grazes,
                    'out': out, 'rung': i,
                    'unescaped': list((s or {}).get('unescaped_nets') or ()),
                    # the escapes off --grid-step, or None when the run did
                    # not say (a via-drop, a grid array)
                    'off_grid': (s or {}).get('off_grid_ends')}
        if s is not None and failed == 0 and grazes == 0:
            break
    return best


def _named_items(d, cap=20):
    """check_drc report D's real items, one short line each, so the run's last
    line says WHAT is left and not only how many (#1681): a part the clearance
    step could not clear ships as `R6.2 pad-via GND 0.07`."""
    names = []
    for it in d.get('items') or []:
        if it.get('accepted'):
            continue
        over = it.get('overlap_mm')
        names.append(' '.join(str(x) for x in (
            it.get('pad_ref') or it.get('net1'), it.get('type'), it.get('net2'),
            round(over, 3) if isinstance(over, (int, float)) else None,
            'SHORT' if it.get('short') else None) if x is not None))
    if len(names) > cap:
        return names[:cap] + [f'+{len(names) - cap} more']
    return names


def ungraded_rule_names(d):
    """The `.kicad_dru` rules check_drc report D names NOT GRADED (#2060),
    from its --json `not_graded` rows (#1831), each name once. While any is
    listed, `violations` is a partial grade: KiCad still grades those rules."""
    return sorted({r['rule'] for r in d.get('not_graded') or () if r.get('rule')})


def _project(board):
    try:
        with open(board[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def declared_min_clearance(board):
    """BOARD's Board Setup minimum clearance as the board declares it (where
    the writeback capped the rule at a pad override, the board's own value,
    #1369), or None when the project leaves it unset."""
    from fab_tiers import board_declared_min_clearance
    import tool_records
    mc = (((_project(board).get('board') or {}).get('design_settings') or {})
          .get('rules') or {}).get('min_clearance')
    try:
        mc = board_declared_min_clearance(mc, tool_records.effective_namespace(board))
    except Exception:                                        # noqa: BLE001
        pass
    return float(mc) if isinstance(mc, (int, float)) and mc > 0 else None


def relaxed_rules(board, board_min=None):
    """The net classes BOARD's project carries below the clearance a step
    asked for, because an automatic descent lowered them (#1160's Default
    record, #1492's per class): [{class, from, to, nets}], the Default class
    first. check_drc grades the board at the classes it carries, so its count
    is a count at these relaxed rules (#2060). A class raised back to its
    `from` since is not listed. With BOARD_MIN (the chain input's declared
    minimum clearance), a row below it carries `below_board_min`."""
    from fix_kicad_drc_settings import (CLASS_CLEARANCE_RELAXED_KEY,
                                        CLASS_CLEARANCE_RELAXED_CLASSES_KEY)
    import tool_records
    try:
        ns = tool_records.effective_namespace(board)
    except Exception:                                        # noqa: BLE001
        return []
    now = {c.get('name'): c.get('clearance')
           for c in (_project(board).get('net_settings') or {}).get('classes') or ()}
    recs = [('Default', ns.get(CLASS_CLEARANCE_RELAXED_KEY))]
    recs += sorted((ns.get(CLASS_CLEARANCE_RELAXED_CLASSES_KEY) or {}).items())
    out = []
    for cls, rec in recs:
        if not isinstance(rec, dict):
            continue
        try:
            frm, to = float(rec['from']), float(rec['to'])
        except (KeyError, TypeError, ValueError):
            continue
        cur = now.get(cls)
        if isinstance(cur, (int, float)) and cur >= frm - 1e-9:
            continue                # raised back since: graded at `from` again
        row = {'class': cls, 'from': frm, 'to': to, 'nets': list(rec.get('nets') or [])}
        if board_min is not None and to < board_min - 1e-9:
            row['below_board_min'] = board_min
        out.append(row)
    return out


def drc_phrase(g):
    """GRADE's DRC count as a reader must take it (#2060): `N DRC`, `at
    relaxed rules (...)` when the board ships a class an automatic descent
    lowered (the count is at the lowered class), and the `.kicad_dru` rules
    check_drc did not grade. Shared by the run's console lines and the
    plugin's Autorouter tab, which reads the same AUTOROUTE_SUMMARY keys."""
    s = f"{g.get('drc')} DRC"
    rel = g.get('relaxed_rules') or []
    if rel:
        s += ' at relaxed rules (' + ', '.join(
            f"{r['class']} {r['from']:g} -> {r['to']:g}"
            + (f", below the board's {r['below_board_min']:g} minimum"
               if r.get('below_board_min') is not None else '')
            for r in rel) + ')'
    names = g.get('ungraded_rule_names') or []
    if g.get('ungraded_rules'):
        s += (f"; {g['ungraded_rules']} .kicad_dru rule(s) NOT GRADED"
              + (f" ({', '.join(names)})" if names else ''))
    return s


def _shorts(d):
    """check_drc report D's shorts: the items it does not accept that put
    copper of two nets in contact (check_drc sets `short` on copper pairs
    only, never on a hole, edge or size item, #1558)."""
    return [it for it in d.get('items') or []
            if it.get('short') and not it.get('accepted')]


def held_parts(board, d, fans):
    """{BGA ref: [part refs]}: the parts BOARD's check_drc report D still
    shorts to a fanned BGA's copper, where the fanout laid its copper on the
    part because the clearance step moves such a part (an unlocked 2-pad
    C/R/FB, bga_fanout's movable passive) and that step could not.

    A short is the BGA's when the copper's net is on one of its balls (its
    escapes and plane drops alike); of two such BGAs, the one with a ball of
    that net nearest the copper."""
    from kicad_parser import parse_kicad_pcb
    from bga_fanout.geometry import movable_passive
    bgas = [f['ref'] for f in fans if f['tool'] == 'bga' and f['best']]
    items = [it for it in _shorts(d)
             if it.get('type') in ('pad-via', 'pad-segment') and it.get('pad_ref')]
    if not bgas or not items:
        return {}
    pcb = parse_kicad_pcb(board)
    balls = {}                          # net name -> [(BGA ref, x, y)]
    for ref in bgas:
        fp = pcb.footprints.get(ref)
        for p in (fp.pads if fp else ()):
            if p.net_name:
                balls.setdefault(p.net_name, []).append((ref, p.global_x, p.global_y))
    held = {}
    for it in items:
        part = it['pad_ref'].rsplit('.', 1)[0]
        fp = pcb.footprints.get(part)
        if fp is None or part in bgas:
            continue
        copper = [p for p in fp.pads if any(str(l).endswith('.Cu') for l in p.layers)]
        if not movable_passive(fp, pcb, copper):
            continue
        at = it.get('via_loc') or it.get('seg_loc') or it.get('pad_loc')
        x = sum(at[0::2]) / len(at[0::2])
        y = sum(at[1::2]) / len(at[1::2])
        near = min(balls.get(it.get('net2'), ()), default=None,
                   key=lambda b: math.hypot(b[1] - x, b[2] - y))
        if near:
            held.setdefault(near[0], set()).add(part)
    return {ref: sorted(parts) for ref, parts in held.items()}


def refan(ch, fans, decap):
    """The clearance step moves a part off the fanout's copper, so a fanout
    lays vias and escapes on such parts. A part it could not clear is still
    shorted to that copper, so the BGA is fanned out again from the board it
    started on, holding those parts (dropping a ball it cannot escape, which
    the route step routes from the bare ball), every later fanout replayed
    with the rung it was accepted at, and the clearance step run again. The
    board with fewer shorts, then fewer dropped escapes, is kept."""
    d = ch.check_drc(ch.cur)
    if d is None:
        return
    held = held_parts(ch.cur, d, fans)
    if not held:
        return
    before = (len(_shorts(d)), sum(f['best']['failed'] for f in fans if f['best']))
    print(f"  decap left {before[0]} short(s); re-fanning "
          + '; '.join(f"{r} holding {' '.join(p)}" for r, p in held.items()), flush=True)
    first = min(i for i, f in enumerate(fans) if f['ref'] in held)
    kept, ch.cur = ch.cur, fans[first]['input']
    failed = sum(f['best']['failed'] for f in fans[:first] if f['best'])
    for f in fans[first:]:
        if not f['best']:
            continue
        if f['ref'] in held:
            best = fan_ladder(ch, f, hold=held[f['ref']], tag='_held')
        else:
            best = fan_ladder(ch, f, rungs=[f['best']['rung']], tag='_refan')
        if not best or best['escaped'] == 0:
            ch.cur = kept
            ch.decide('refan', False, f"the re-fan of {f['ref']} escaped no ball; "
                                      f"the board before the re-fan is kept",
                      held=held)
            return
        ch.accept(best['out'])
        failed += best['failed']
    out, _, _ = ch.run('decap', decap, 'decap_refan', parent='refan')
    d2 = ch.check_drc(out) if out else None
    after = None if d2 is None else (len(_shorts(d2)), failed)
    ch.steps.append({'tool': 'refan', 'tag': 'refan', 'held': held,
                     'before': {'shorts': before[0], 'dropped': before[1]},
                     'after': after and {'shorts': after[0], 'dropped': after[1]},
                     'kept': bool(after and after < before)})
    if after and after < before:
        ch.accept(out)
        print(f"  re-fan kept: {after[0]} short(s), {after[1]} dropped escape(s) "
              f"(was {before[0]}, {before[1]})", flush=True)
    else:
        ch.cur = kept
        print(f"  re-fan not kept: "
              + (f"{after[0]} short(s), {after[1]} dropped escape(s)" if after else 'ungraded')
              + f" (was {before[0]}, {before[1]})", flush=True)
    ch.decide('refan', bool(after and after < before),
              (f"{after[0]} short(s), {after[1]} dropped escape(s)" if after
               else 'ungraded') + f" against {before[0]} short(s), {before[1]} "
              f"dropped before the re-fan; kept the "
              + ('re-fanned board' if after and after < before else 'board before it'),
              held=held, board=out if after and after < before else kept)


def _improves(g, best):
    """G ranks above BEST completion first: fewer open nets, then, at the same
    open count, fewer DRC violations. A pass that closes nets at the cost of
    new violations is kept, and its violations are disclosed by the grade."""
    return (g['open'], g['drc']) < (best['open'], best['drc'])


def route_tags(a):
    """The route passes' step tags, one list per size rung: 'route',
    'route_p2', ... for the first rung, 'route_<rung>', 'route_<rung>_p2', ...
    for each narrower one (#2021)."""
    rungs = a.get('size_rungs') or [{'name': 'floor'}]
    out = []
    for k, r in enumerate(rungs):
        head = 'route' if k == 0 else f"route_{r['name']}"
        out.append([head + (f'_p{i + 1}' if i else '') for i in range(ROUTE_PASSES)])
    return out


def _later_args(args, given=None):
    """A route pass after a rung's first, as the environment has it, else as
    the chain's own settings (GIVEN: Chain.env, read only for a name the
    environment does not set, and as env_knobs reads it):
    KICAD_AUTOROUTE_LATER_RIP=1 lets it rip any copper the earlier passes
    laid (--rip-existing-nets '*': the glob never selects a protected net nor
    locked copper, and a ripped net's copper comes back if its reroute
    fails); KICAD_AUTOROUTE_LATER_ITERATIONS=N has it search from a budget of
    N iterations (--max-iterations N). Neither set: ARGS as given."""
    args = list(args)
    given = {k: v for k, v in (given or {}).items() if k not in os.environ}
    rip = env_knobs.AUTOROUTE_LATER_RIP or given.get('KICAD_AUTOROUTE_LATER_RIP', '') in env_knobs._ON
    try:
        its = env_knobs.AUTOROUTE_LATER_ITERATIONS or int(given.get('KICAD_AUTOROUTE_LATER_ITERATIONS') or 0)
    except ValueError:
        its = 0
    if rip:
        if '--rip-existing-nets' in args:
            args.insert(args.index('--rip-existing-nets') + 1, '*')
        else:
            args += ['--rip-existing-nets', '*']
    if its:
        args += ['--max-iterations', str(its)]
    return args


def route_passes(ch, a, L, costs, effort_factor=2.0, finish=False, rip=(), reroute=()):
    """6. route every net at the chain's first size rung; up to two more
    passes while nets are open, each pass improves on the best board so far,
    and the effort stays within budget. Only the first pass keeps signals off
    the solid planes; the later ones may cross them at PLANE_FALLBACK_COST, so
    a plane carries only what could not route without it.

    While nets stay open, the whole step is routed again from the board it
    started on at each narrower size rung (#2021: the plan skill's congestion
    escalation on aspirational rules, standard tier -> fab floor), with passes of its own,
    and a board ships only when it ranks above the best so far: a narrower
    rung that does not complete more ships nothing. A rung that would route
    exactly as the one before it (rung_repeats, and the same arguments but
    the ceiling) is not run. The REROUTE nets are first
    ripped and routed again on their own. Returns (chain, best board or None,
    its grade or None)."""
    rungs = a.get('size_rungs') or [dict(name='floor', clearance=a['clearance'],
                                         track=a['track'])]
    tags = route_tags(a)

    def base_for(r):
        b = ['{IN}', '{OUT}', '--nets', '*', '--no-bga-zones',
             *_rules_args(a, r['clearance']),
             '--track-width', str(r['track']),
             '--via-size', str(a['via']), '--via-drill', str(a['drill']),
             '--grid-step', str(a['grid'])]
        if a.get('board_rules'):
            # the board's own rules: --track-width sizes the Default class,
            # every other class routes at its own width, and a power net of
            # such a class at its rail width (rail_width, which counts the
            # class width already)
            b.append('--class-track-widths')
        if a['power_nets']:
            b += ['--power-nets', *[a['globs'][n] for n in a['power_nets']],
                  '--power-nets-widths',
                  *[f"{rail_width(a, n):g}" for n in a['power_nets']]]
        if a.get('net_priority'):
            # --net-priority: the nets it names route earlier and are ripped
            # later, in every route pass, rip-up on for all
            b += ['--net-priority', *a['net_priority']]
        if a['congested']:
            b += ['--max-ripup', '5']
        if rip:
            b += ['--rip-existing-nets', *rip]
        return b

    groups = a.get('route_groups') or []

    def route_pass(args, tag):
        """One route pass from the current board: one call, or -- when a
        .kicad_dru clearance rule keeps groups of nets apart -- one call per
        route group, each from the board the one before laid (one call would
        price every net at the widest clearance any of them needs, walling in
        nets the rule does not bind). The first call keeps the planned TAG, the
        others are added under it. Every call but the pass's last passes
        --defer-audits: the last runs the end-of-run audits once, over what
        all of them laid. Returns the pass's board or None, with
        ch.last_iterations summed over its calls and the current board back
        where the pass started, as for one call."""
        if not groups:
            out, _, _ = ch.run('route', args, tag, hold=True)
            return out
        start, out, its = ch.cur, None, None
        for j, nets in enumerate(groups):
            last = j == len(groups) - 1
            o, _, _ = ch.run('route', args[:2] + ['--nets', *nets] + args[4:]
                             + ([] if last else ['--defer-audits']),
                             tag if j == 0 else f'{tag}_g{j + 1}',
                             parent=None if j == 0 else tag,
                             hold=j == len(groups) - 1)
            if ch.last_iterations is not None:
                its = (its or 0) + ch.last_iterations
            if o:
                out = ch.cur = o
        ch.cur, ch.last_iterations = start, its
        return out

    def skip_from(k, i, why):
        """Skip rung K's passes from I on, and every later rung's."""
        for j in range(k, len(tags)):
            for tag in tags[j][i if j == k else 0:]:
                ch.skip(tag, why)
    best = None                        # (grade, board)
    if finish:
        ev = {'n': 0, 'tag': 'input', 'tool': 'grade', 'parent': None,
              'board': ch.cur, 'input': ch.cur, 'cmd': [], 'log': None}
        ch.started.add('input')
        emit('AUTOROUTE_STEP', dict(ev, state='running', t=round(time.time(), 3)))
        t0 = time.time()
        g = ch.grade(ch.cur)
        end = dict(ev, seconds=round(time.time() - t0, 1), t=round(time.time(), 3),
                   rc=0, summary={}, iterations=None)
        if g is None:
            emit('AUTOROUTE_STEP', dict(end, state='failed', board=None,
                                        result='a checker could not grade the input',
                                        error_tail=[]))
            print("  the input could not be graded: no route pass runs", flush=True)
            skip_from(0, 0, 'the input could not be graded')
            return ch, None, None
        emit('AUTOROUTE_STEP', dict(end, state='done', grade=g,
                                    result=f"{g['open']} open, {g['drc']} DRC"))
        ch.steps.append({'tool': 'grade', 'tag': 'input', 'grade': g})
        best = (g, ch.cur)
        print(f"  input: {g['open']} open, {drc_phrase(g)}", flush=True)
        if g['open'] == 0:
            skip_from(0, 0, 'the input has no open net')
            return ch, ch.cur, g
    if reroute:
        # A net whose new route lays no copper gets its old copper back, and
        # the passes below route whatever is left open.
        out, _, _ = ch.run('route', ['{IN}', '{OUT}', '--nets', *[a['globs'][n] for n in reroute],
                                     '--force-reroute', *base_for(rungs[0])[4:], '--layers', *L,
                                     '--layer-costs', *costs], 'reroute_pairs',
                           parent='diffpairs')
        ch.accept(out)
    start = ch.cur
    crossing = [str(PLANE_FALLBACK_COST) if float(c) < 0 else c for c in costs]

    def runs_as(k):
        """rung K's passes' arguments, but the clearance ceiling's value
        (rung_repeats reads that)"""
        b = list(base_for(rungs[k]))
        if '--clearance-ceiling' in b:
            b[b.index('--clearance-ceiling') + 1] = None
        return b
    done = False
    for k, r in enumerate(rungs):
        if k and runs_as(k) == runs_as(k - 1) and rung_repeats(start, rungs[k - 1], r, a):
            why = (f"it routes as the {rungs[k - 1]['name']} sizes did: every net "
                   f"class is at or under {r['clearance']:g} mm already")
            print(f"  {r['name']} sizes not routed: {why}", flush=True)
            for tag in tags[k]:
                ch.skip(tag, why)
            continue
        if k:
            # the narrower rung routes the whole step again, from its start
            print(f"  {len(best[0]['open_nets']) if best and best[0] else '?'} net(s) "
                  f"open: routing every net again at the {r['name']} sizes "
                  f"({r['clearance']:g} mm clearance, {r['track']:g} mm track)",
                  flush=True)
            ch.cur = start
        base = base_for(r)
        passes = tags[k]
        first = spent = rung_best = None
        for i in range(ROUTE_PASSES):
            if i:
                if ch.last_iterations is None:
                    print(f"  route pass {passes[i]} not started: the last pass "
                          f"reported no iterations to budget from", flush=True)
                    skip_from(k, i, 'the last pass reported no router iterations '
                                    'to budget the next from')
                    break
                if spent + ch.last_iterations > effort_factor * first:
                    print(f"  route pass {passes[i]} not started: {spent} iterations "
                          f"spent, the last pass took {ch.last_iterations}, budget "
                          f"{effort_factor:g} x {first}", flush=True)
                    for tag in passes[i:]:
                        ch.skip(tag, f"effort budget: {spent} router iterations spent "
                                     f"and the last pass took {ch.last_iterations}, over "
                                     f"--effort-factor {effort_factor:g} x the rung's "
                                     f"first pass's {first}")
                    break
            args = base + ['--layers', *L, '--layer-costs', *(crossing if i else costs)]
            if i:
                args = _later_args(args, getattr(ch, 'env', None))
            out = route_pass(args, passes[i])
            if ch.last_iterations is not None:
                spent = (spent or 0) + ch.last_iterations
                if first is None:
                    first = ch.last_iterations
            if not out:
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'{passes[i]} failed')
                break
            g = ch.grade(out)
            ch.steps[-1]['grade'] = g
            if g is None:
                if best is None:       # still the routed board, just ungraded
                    best = (None, out)
                    ch.accept(out)
                ch.end_step(result='routed, but a checker could not grade it',
                            grade=None, kept=best[1] == out)
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'{passes[i]} could not be graded')
                break
            print(f"  {os.path.basename(out)}: {g['open']} open, {drc_phrase(g)}",
                  flush=True)
            # A narrower rung is judged on its own passes: its first pass starts
            # from the step's start again, so it is compared with the best of
            # THESE sizes, and the board ships only if it ranks above the best
            # of every rung.
            ref = rung_best if k else best
            if ref is not None and ref[0] is not None and not _improves(g, ref[0]):
                print(f"  not kept: no better than {os.path.basename(ref[1])} "
                      f"({ref[0]['open']} open, {ref[0]['drc']} DRC)", flush=True)
                ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: not kept",
                            grade=g, kept=False)
                ch.decide(passes[i], False,
                          f"{g['open']} open, {g['drc']} DRC is no better than "
                          f"{os.path.basename(ref[1])} ({ref[0]['open']} open, "
                          f"{ref[0]['drc']} DRC)")
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'{passes[i]} was not kept, which ends the passes '
                                 f'at these sizes')
                break
            rung_best = (g, out)
            ch.cur = out                   # the rung's next pass starts here
            if best is None or best[0] is None or _improves(g, best[0]):
                best = (g, out)
                ch.accept(out)
                ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: best so far",
                            grade=g, kept=True)
            else:
                ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: best at these "
                                   f"sizes, not above {os.path.basename(best[1])}",
                            grade=g, kept=False)
            if g['open'] == 0:
                skip_from(k, i + 1, 'no open net left')
                done = True
                break
        if done:
            break
        if best is None or best[0] is None:
            skip_from(k + 1, 0, 'no route pass at these sizes produced a graded board')
            break
    ch.end_step()
    if best:
        ch.accept(best[1])
    return ch, (best[1] if best else None), (best[0] if best else None)


def _effort_factor(text):
    v = float(text)
    if not math.isfinite(v) or v < 0:
        raise argparse.ArgumentTypeError(f'must be a finite number >= 0, not {text}')
    return v


def _plane_layer_cost(text):
    v = float(text)
    if not math.isfinite(v) or v == 0:
        raise argparse.ArgumentTypeError(f'must be a finite nonzero number, not {text}')
    return v


def _write_fill(out, input_board):
    """--write-fill: KiCad fills the shipped board's zones in place (#910), the
    route step's own delivery fill. Its project is the shipped one, the input's
    the fallback and the via-protection baseline. -> True when the board was
    filled, else the reason it ships unfilled."""
    try:
        from kicad_exact_fill import write_filled_board
        st = write_filled_board(out, out, verbose=True, project_from=input_board,
                                baseline_file=input_board)
    except Exception as e:                      # the board ships either way
        print(f"AUTOROUTE: --write-fill skipped: {e}", flush=True)
        return f'skipped: {e}'
    if st.ok:
        with open(out, encoding='utf-8', errors='replace') as fh:
            n = fh.read().count('(filled_polygon')
        print(f"AUTOROUTE: --write-fill: {n} filled_polygon block(s) written", flush=True)
        return True
    why = st.reason + (f' ({st.detail})' if st.detail else '')
    print(f"AUTOROUTE: --write-fill did not run: {why}; the board ships unfilled -- "
          f"grade it with `kicad-cli pcb drc --refill-zones`", flush=True)
    return why


def _ship(src, dst):
    """Copy board SRC and its siblings to DST, removing any sibling DST has
    that SRC does not, so the shipped set is exactly SRC's."""
    from copy_board import copy_board, SIBLING_EXTS
    sb, db = src[:-len('.kicad_pcb')], dst[:-len('.kicad_pcb')]
    for ext in SIBLING_EXTS:
        if os.path.exists(db + ext) and not os.path.exists(sb + ext):
            os.remove(db + ext)
    copy_board(src, dst)


def main():
    from redo_record import record_invocation
    record_invocation()  # stress-test redo manifest (#132); no-op unless REDO_MANIFEST set
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('input_file')
    ap.add_argument('output_file')
    ap.add_argument('--dry-run', action='store_true',
                    help='print the analysis and exit')
    ap.add_argument('--finish', action='store_true',
                    help='only the final route passes, on a board already '
                         'prepared and routed by another chain')
    ap.add_argument('--effort-factor', type=_effort_factor, default=EFFORT_FACTOR,
                    help='a route pass after the first starts only while the '
                         'router iterations spent, plus the last pass\'s '
                         'again, stay within this many times the first '
                         'pass\'s (default 2). A forecast, not a cap: a pass '
                         'that starts runs to its end')
    ap.add_argument('--plane-layer-cost', type=_plane_layer_cost, default=PLANE_LAYER_COST,
                    help='the --layer-costs entry of every inner plane layer in the '
                         'fanout, diff pair and first route steps. Negative (default -1) '
                         'keeps signals off the planes, so each stays a solid '
                         'reference, and only the later route passes may cross them '
                         'at 3.0; a positive price lets every step cross them '
                         '(the skill\'s route step uses 3.0), trading reference '
                         'integrity for routability. After a kept bus step, whose '
                         'lanes cross the planes, a negative price is 3.0 in every '
                         'step that follows')
    ap.add_argument('--board-rules', action='store_true',
                    help='route to the board\'s own declared rules: its Default net '
                         'class\'s clearance, track width, via and diff-pair gap/width, '
                         'held at its Board Setup minimums, every other class at its '
                         'own clearance and track width, and a net that cannot complete there narrowed only down '
                         'to those minimums (--escalation board); such a net lowers '
                         'its class in the output project, and the grade says it is '
                         'at relaxed rules')
    ap.add_argument('--net-priority', nargs='+', default=None, metavar='GLOB:N',
                    help="every route step's route.py --net-priority: NET_GLOB:N "
                         "specs, a higher N routed earlier and ripped later "
                         "(default 0); rip-up stays on for every net")
    ap.add_argument('--floor-first', action='store_true',
                    help='start every step at the fab floor (the deepest tier: 0.09 mm '
                         'clearance on 4+ layers, 0.10 on 2) instead of the standard '
                         'tier with the floor below it as a size rung (#1522, #2021)')
    ap.add_argument('--keep-placement', action='store_true',
                    help='no step moves a part: the decap step, which moves '
                         'decoupling caps off the fanout copper, is not run, nor '
                         'the bus step (--bus-step), which moves the parts by its arrays')
    ap.add_argument('--bus-step', action=argparse.BooleanOptionalAction,
                    default=routing_defaults.BUS_STEP,
                    help='EXPERIMENTAL: on a board with a ball array, route the buses '
                         'the bus step (awx/route_bus.py) finds whole, after the planes '
                         'and before every fanout (step 2a), the steps after a kept bus step '
                         'running with the bus chain\'s settings (awx_settings.CHAIN_ENV); '
                         '--no-bus-step leaves every array to the fanouts (default: '
                         + ('on' if routing_defaults.BUS_STEP else 'off')
                         + ', routing_defaults.BUS_STEP)')
    ap.add_argument('--write-fill', action='store_true',
                    help='write the shipped board with its zones FILLED (KiCad\'s own '
                         'ZONE_FILLER, needs KiCad\'s python), so it reads no phantom '
                         'plane opens when opened or graded before a refill (#910)')
    args = ap.parse_args()

    t_start = time.time()
    if args.board_rules and args.floor_first:
        ap.error('--board-rules and --floor-first pick different starting sizes; '
                 'pass one')
    if args.net_priority:
        from net_ordering import parse_net_priorities
        try:
            parse_net_priorities(args.net_priority)
        except ValueError as e:
            ap.error(f"--net-priority: {e}")
    a = analyze(args.input_file, finish=args.finish, plane_cost=args.plane_layer_cost,
                board_rules=args.board_rules, floor_first=args.floor_first,
                keep_placement=args.keep_placement, bus_step=args.bus_step)
    if args.net_priority:
        a['net_priority'] = list(args.net_priority)
    print("AUTOROUTE_ANALYSIS: " + json.dumps(a, sort_keys=True), flush=True)
    plan = plan_steps(a, finish=args.finish, effort_factor=args.effort_factor,
                      keep_placement=args.keep_placement)
    emit('AUTOROUTE_PLAN', plan)
    if args.dry_run:
        return 0
    out = os.path.abspath(args.output_file)
    work = out + '.autoroute'
    from copy_board import copy_board
    # Stage the input before clearing the work directory: it may live there
    # (a previous run's step board).
    stage = tempfile.mkdtemp(prefix='.autoroute_input_', dir=os.path.dirname(out))
    try:
        staged = os.path.join(stage, 'input.kicad_pcb')
        copy_board(os.path.abspath(args.input_file), staged)
        if os.path.isdir(work):
            shutil.rmtree(work)
        os.makedirs(work)
        src = os.path.join(work, 'input.kicad_pcb')
        copy_board(staged, src)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    ch, final, grade = run_plan(src, out, a, work, finish=args.finish,
                                effort_factor=args.effort_factor,
                                keep_placement=args.keep_placement)
    ch.end_step()
    note = None
    if not final and (args.finish or ch.cur != src):
        # No route pass finished: ship the best board the chain has -- the
        # input itself for --finish, else the last step that succeeded.
        final = ch.cur
        note = 'no route pass finished; shipping the last board a step produced'
        print(f"AUTOROUTE: no route pass finished; shipping "
              f"{os.path.basename(final)}", flush=True)
    # Every planned step that never started, with why.
    for r in plan['steps']:
        # (the finishing step comes below, on the board to ship)
        if r['tag'] not in ch.started and not (r['tag'] == 'rails' and final):
            emit('AUTOROUTE_STEP', {'tag': r['tag'], 'tool': r['tool'], 'parent': None,
                                    'state': 'skipped', 't': round(time.time(), 3),
                                    'reason': ch.skipped.get(r['tag'], 'not reached')})
    if final and a['power_nets']:
        # (before the plan and the summary are written: they name the board that ships)
        final, grade = finish_rails(ch, final, grade)
    with open(os.path.join(work, 'plan.json'), 'w') as fh:
        json.dump({'analysis': a, 'plan': plan, 'steps': ch.steps,
                   'decisions': ch.decisions, 'final': final,
                   'grade': grade}, fh, indent=1)
    final_tag = None
    if final:
        final_tag = next((s['tag'] for s in ch.steps
                          if s.get('log') and final.endswith(
                              s['log'][:-len('.log')] + '.kicad_pcb')),
                         'input' if final == src else None)
    summary = {'final_step': os.path.basename(final) if final else None,
               'final_tag': final_tag, 'output': out if final else None,
               'work': work, 'note': note,
               'open': grade['open'] if grade else None,
               'open_nets': grade['open_nets'] if grade else None,
               'drc': grade['drc'] if grade else None,
               'drc_items': grade['drc_items'] if grade else None,
               # #2060: `drc` is check_drc's count at the classes the board
               # ships (relaxed_rules: those an automatic descent lowered),
               # over the .kicad_dru rules it graded (ungraded_rules: the
               # ones it named NOT GRADED, which KiCad still grades)
               'relaxed_rules': grade.get('relaxed_rules', []) if grade else None,
               'ungraded_rules': grade.get('ungraded_rules', 0) if grade else None,
               'ungraded_rule_names': grade.get('ungraded_rule_names', []) if grade else None,
               'steps': len(ch.steps),
               'seconds': round(time.time() - t_start, 1),
               'skipped': [s['tag'] for s in ch.steps if not s.get('ok', True)]}
    if not final:
        print("AUTOROUTE: no route pass produced a board", flush=True)
        summary['error'] = 'no route pass produced a board'
        print("AUTOROUTE_SUMMARY: " + json.dumps(summary), flush=True)
        return 1
    if getattr(ch, 'frame', None):
        # (the chain routed in the frame of its ball arrays: the board ships in its own)
        summary['frame'] = [ch.frame['dx'], ch.frame['dy']]
        final = leave_frame(ch, final)
        ch.end_step()
        if not final:
            print("AUTOROUTE: the routed board could not be shifted back out of the chain's frame", flush=True)
            summary['error'] = "the routed board could not be shifted back out of the chain's frame"
            print("AUTOROUTE_SUMMARY: " + json.dumps(summary), flush=True)
            return 1
    _ship(final, out)
    if args.write_fill:
        summary['filled'] = _write_fill(out, os.path.abspath(args.input_file))
    if grade:
        print(f"AUTOROUTE: shipped {summary['final_step']}: {grade['open']} open, "
              f"{drc_phrase(grade)}", flush=True)
    print("AUTOROUTE_SUMMARY: " + json.dumps(summary), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
