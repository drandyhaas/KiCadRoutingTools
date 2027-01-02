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
                   it but those that ask more than the board's ordinary nets,
                   with each step's own escalation narrowing a net that
                   cannot complete; the working via (fine via for fine-pitch
                   escapes); then the fab floor below it, which the fanouts
                   and the route step step down to as the plan skill does
                   on aspirational rules (#2021); all from
                   list_nets.read_design_rules. --floor-first starts every
                   step at the fab floor (#1522). Every rung, a pair's
                   width and gap, the via and the fine via are held at what
                   the board's own .kicad_dru holds every net to
                   (custom_rule_floors)
  1b. align        each part that needs a line of the routing grid is shifted
                   onto one (place_pose), by half a step at the most, before
                   anything is laid: a fine-pitch QFN/QFP, so its escapes end
                   on the grid; a ball array, for the channels between its
                   escape vias (channel_rooms); a part whose pins have less
                   room beside their way straight out than the grid's step
                   (pin_ways). On the 0.1 mm grid, or on the 0.05 mm one where
                   a fine-pitch part or an array cannot come onto that. Where
                   the tracks lie closer on the finer one, the route passes
                   after the first take it. Not under --keep-placement, nor a
                   locked part or one with copper on its pads
  2. planes        on 4+ layer boards the fewest inner layers that put a
                   plane next to every signal layer (In1+In2 on 4 layers,
                   In1+In4 on 6, In1+In3+In6 on 8): GND, then the dominant
                   rail, then GND again; a rail with balls on two ball arrays
                   a region of the dominant rail's layer (shared_rails);
                   GND on B.Cu on 2-layer boards; another ground of many
                   pads its part of the ground's layers;
                   poured first, and signals kept off the ground planes
                   until the route step's later passes. A pour the board
                   already has of that net on that layer, covering half the
                   board or more, is kept as drawn (its holes, its setback
                   from the edge); a smaller one is redrawn to the full pour
  2a. buses        EXPERIMENTAL and only where it is asked for: with
                   --bus-step, and in the second chain of --bus-step-too
                   (below), on a board with a ball array: the buses
                   awx/route_bus.py finds at the chain's sizes (bus_plan, what
                   its --find prints) routed whole in one call on the poured
                   board, as the plan skill's bus step -- lane order, layers,
                   vias and both ends' fanout planned together, every ball of
                   each bus's arrays served, the lanes handed on protected
                   and locked. Kept when it laid copper on an array it serves,
                   nothing on the board it hands on refuses it (its summary
                   names its buses, no violation added; a bus that failed and
                   its own nets left open are said: the route step has
                   them) and that board ranks
                   no lower than the board before it; else
                   the chain goes on from that board. With --board-rules it
                   routes at the widest net class with a net on the ball
                   arrays (one clearance for every lane), so no class is
                   clamped. Needs ortools: without
                   it the plan says so, with how to install it, and the chain
                   runs without the step
  3. fanout        every grid array with interior depth or fine pitch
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
                   balls of a differential pair the step neither routes nor
                   leads out side by side, fanned out again as pairs first
                   (refan_served_pairs), and
                   every fanout leaves out the nets it handed on protected;
                   on a board with differential pairs a chip that needs none
                   is asked for the lines of its crystal alone, which a pair
                   else goes between (fan_out_lines)
  4. decaps        place_fanout_clearance once, after the fanouts, not under --keep-placement (after a
                   kept bus step only by the ball arrays the chain fanned out:
                   the parts by an array the bus step served stand where its
                   escapes were judged), each decoupling cap kept within 2 mm
                   of its supply pin, or no farther than it stood; a part it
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
  6. route         route.py over every net, all of them PLANNED TOGETHER
                   before one is laid (plan_together: net by net
                   each takes the way best for itself, and the last quarter
                   of them has to change layer at every one that lies across
                   theirs), with the poured nets, the grounds
                   and every supply (list_nets.net_roles) as
                   power nets, and as such at its class's width a net
                   of a net class wider than the Default class
                   (wide_class_nets), a first pass that keeps signals off the ground
                   planes, an inner layer of supplies alone open to them at
                   SUPPLY_LAYER_COST,
                   on the 0.1 mm grid when every fine-pitch part's escapes
                   end on it (read off the board each fanout wrote, whatever
                   its method: fanout_tips_off_grid), else on 0.05 mm,
                   deeper rip-up on
                   congested boards, and leave to rip the stubs of any pair
                   route_diff could not couple; one more pass on the result
                   while nets are left open, the tracks that shut one in taken
                   up round its pads and planned together with it
                   (route_passes), which may cross the planes at
                   PLANE_FALLBACK_COST (after a kept bus step every step
                   prices them so, the first pass too, and these passes the
                   ground's at GROUND_AFTER_BUS_COST: the bus step's lanes
                   cross the planes); then, while nets stay open, at each
                   narrower size rung one pass from the best board so far, where
                   a net still open has a way there, and the same two passes from
                   the step's start, shipping the best pass; a pair gives way so
                   only where nothing else helps, and two more passes follow
                   once every other is done (route_passes); where the board to
                   ship has a net open after
                   the supplies are poured as well, the best of another start,
                   whose open nets that step may join (ship_by_supplies)

On the board to ship come the steps that need every net laid: the supplies
poured (lay_supplies), the holes that were laid small drilled as a fab's
standard class drills them (grow_small_vias), the stairs taken out of the signal tracks
(pull_straight), the nets of a length rule of the board drawn equally long,
those of a DDR memory to arrive with their strobe or clock, and the two lines of
each fast differential pair to one length (match_lengths, not with
--no-match-lengths), the switch nodes patched, the power tracks drawn wide
(finish_rails), the small vias' copper as wide as there is room (grow_rings),
ground on the other layers (pour_ground); the ground, with all copper laid, tied
from layer to layer and set as far off the other nets as leaves it whole, its
soldered pins joined by spokes (finish_ground); the nets that KiCad's own
check then finds unconnected and ours does not, routed once more
(join_by_kicad); and the locks the bus step set on its lanes come off
(unlock_lanes).

WITH --bus-step-too THE RUN MAKES A SECOND CHAIN (WithTheBuses): where the bus
step finds a bus and has what it needs, the whole chain runs once more from the
board as it came, now with step 2a, once the first one is done; where the passes
at the first sizes leave a net open that has a way on that board, before a finer
size is tried. A board of it with every net joined and no violation ships; else
the first chain goes on with the finer sizes, and the better of the two boards
ships. Not with --keep-placement. Without --bus-step and --bus-step-too no bus
is routed by the bus step.

--finish runs step 6 and these last steps on a board another chain has already
prepared and routed (an agent's chain, say): the poured planes are read from the
board's pours, and the input board is itself a candidate, so a pass runs only
while it has a net open and ships only if it beats it. route.py works on the nets
still open, but like any route step it may rip and reroute existing copper and
runs its plane finalize. Every track of the input stays as it is drawn, unless
--given BOARD names the board that chain started from: then only that one's do.

Every step runs as its own process in <output>.autoroute/, so a step that
fails is skipped and the chain continues from the last good board. Each route
pass is graded: open nets as check_connected reports them (the KiCad
cross-check off, so the grade is deterministic) and real violations as
check_drc reports them. A pass is kept when it ranks above the best board so
far, completion first: fewer open nets, then fewer violations at the same open
count, then fewer joins lacking at the same of both (_improves). The first pass
that is not kept ends the passes. A further pass
starts only while the router iterations spent, plus the last pass's again,
stay within --effort-factor times the first pass's -- a forecast from counts
the router reproduces exactly, not a cap on the pass itself -- and not at all
when a pass reported no iterations. If no route pass succeeds, the best board
the chain has ships (with --finish, the input board itself). The chain and
every grade are written to <output>.autoroute/plan.json.

While the run goes on the best board so far stands at the output path, from the
first route pass that is kept on, with its project and its rules (Output): a run
that is stopped, by hand or by a time limit, leaves that.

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
                             with the planned row they belong to as `parent`.
                             A second chain is one row, `with_bus`: it starts
                             with the `steps` that chain means to run, and
                             theirs are named with_bus:<step>
  AUTOROUTE_DECISION: {...}  a choice the chain made about a step (`tag`), kept
                             or not, and why: a fanout's rung, the bus step, a
                             route pass, the grid the board routes on
  AUTOROUTE_OUTPUT: {...}    the best board so far now stands at the output
                             path: the step that made it (`tag`), its open nets
                             and violations, `finished` once the last steps have
                             begun
  AUTOROUTE_SUMMARY: {...}   the shipped board and its grade, last; its
                             supplies with no pour in tracks narrower than
                             asked of them, and where (`thin_supplies`), its vias
                             with a hole finer than a fab's standard class
                             drills (`fine_vias`), the nets out of
                             their group's length limits (`lengths_left`), how
                             far from its strobe or clock the farthest net of
                             each DDR group arrives (`memory_timing`), whether
                             each byte runs on one layer with its strobe and
                             every net of a DDR arrives in time (`memory`), the
                             fast pairs whose two lines are still apart
                             (`pairs_left`), the lines that took a long way
                             round (`round_ways`), the pairs whose lines hardly
                             run side by side (`not_side_by_side`), and of a run
                             that asked for the buses what became of it (`chains`)
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import argparse
import collections
import contextlib
import fnmatch
import hashlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import env_knobs  # noqa: E402
import routing_defaults  # noqa: E402
from freed_memory import spare  # noqa: E402

TOOLS = {
    'planes': os.path.join(HERE, 'route_planes.py'),
    'bus': os.path.join(REPO, 'awx', 'route_bus.py'),
    'bga': os.path.join(HERE, 'bga_fanout.py'),
    'qfn': os.path.join(HERE, 'qfn_fanout.py'),
    'decap': os.path.join(REPO, 'py_placer', 'place_fanout_clearance.py'),
    'pose': os.path.join(REPO, 'py_placer', 'place_pose.py'),
    'diff': os.path.join(HERE, 'route_diff.py'),
    'route': os.path.join(HERE, 'route.py'),
    'supply_blocks': os.path.join(HERE, 'supply_blocks.py'),
    'switch_patches': os.path.join(HERE, 'switch_patches.py'),
    'pour_last': os.path.join(HERE, 'pour_last.py'),
    'ground_finish': os.path.join(HERE, 'ground_finish.py'),
    'pull_straight': os.path.join(HERE, 'pull_straight.py'),
    'match_lengths': os.path.join(HERE, 'match_lengths.py'),
    'grow_vias': os.path.join(HERE, 'grow_vias.py'),
}

GRID_FINE_PITCH = 0.5        # a part at or under this pitch routes on 0.05
GRID_COARSE = 0.1            # the grid a board routes on
GRID_FINE = 0.05             # ... with a fine-pitch part whose escapes cannot end on GRID_COARSE
CONGESTED_NETS = 150         # skill: CONGESTED = fine BGA or > 150 nets
MANY_NETS = 300              # a board of more nets routes every net anew on GRID_COARSE, whatever its pins ask (first_grid), and its bus step lays no group again from another start
RAIL_WIDTH = 0.3
PLANE_LAYER_COST = -1.0      # inner planes stay solid; a positive price lets signals cross
# a later pass's price on a solid plane, and the route step's on an inner layer whose pours are supplies' alone
# (route_rungs): shut, it left the signals of a four-layer board the two faces
PLANE_FALLBACK_COST = routing_defaults.GROUND_LAYER_COST
SUPPLY_LAYER_COST = routing_defaults.SUPPLY_LAYER_COST
# ...and on a ground plane after a kept bus step, the plan skill's too (#2043). The bus step's lanes cross the planes, so
# the steps after it may (costs_after_bus). At PLANE_FALLBACK_COST they laid 3.1 m of signals of their own on the ground
# planes of 24 bus boards, 2.2 m once the supplies' layer had its price, and 0.9 m at this one, with as many vias as
# before and no net more open.
GROUND_AFTER_BUS_COST = 6.0
ROUTE_PASSES = 2             # the first pass of a rung and one on its result
EFFORT_FACTOR = 2.0          # --effort-factor's default
FINE_VIA_PITCH = 0.65        # an array at or under this pitch escapes on the fine via first


def _num(x):
    return round(float(x), 4)


_DASH_DIGIT = re.compile(r'^-\d')


def _exact_ok(name):
    """A net name the tools' argparse accepts as an exact value: it may start
    with '-' only before a digit (cli_nets.pin_dash_digit_values)."""
    return not name.startswith('-') or bool(_DASH_DIGIT.match(name))


def _exact_args(flag, names):
    """FLAG and the exact NAMES it takes, as argparse reads them: one name
    alone that it would take for an option goes in one word with the flag."""
    if len(names) == 1 and not _exact_ok(names[0]):
        return [f'{flag}={names[0]}']
    return [flag, *names]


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


def fills_its_board(pcb, fp, pitch):
    """Whether the outline of the board ends less than two rows past the pads of FP on every side. An array like that is the board's own set of
    contacts, by which a module is soldered onto another board. An escape leads a ball out of its array, to where its net can go on: here there is no
    such ground, and what is laid runs to the edge of the board and ends there"""
    at = getattr(getattr(pcb, 'board_info', None), 'board_bounds', None)
    on = [(p.global_x, p.global_y) for p in fp.pads if p.pad_type != 'np_thru_hole'] if at else ()
    if not on:
        return False
    xs, ys = zip(*on)
    return max(min(xs) - at[0], min(ys) - at[1], at[2] - max(xs), at[3] - max(ys)) < 2 * pitch


def fanout_census(pcb):
    """{ref: (tool or None, pitch or None, why)} for every footprint: the
    decision fanout_parts takes on it and the reason, in words."""
    from qfn_fanout.layout import single_line_reason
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
        if single_line_reason(fp):
            # (qfn_fanout's own question, which refuses it: a card edge's fingers, on both sides of the board, lie on one another)
            out[ref] = (None, None, 'one line of pads: routed from its pads')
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
            if out[ref][0] and fills_its_board(pcb, fp, pitch):
                out[ref] = (None, pitch, f'a grid array at {pitch:g} mm pitch that fills the board to its edge, its contacts to '
                                         f'another one: no ground to escape to, routed from its pads')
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


def _onto_lines(its, grid):
    """(the shift in mm, half a step of GRID at the most and to the nanometre, how many it serves): the one that puts the most of ITS,
    [(where it stands on an axis, how far off a line of GRID it may stand)] in mm, within their room of a line; of those the one that
    leaves the tightest of them the most, then the smaller, back at half a step. 0.0 where all of them have a line already."""
    import numpy as np
    if not its:
        return 0.0, 0
    g = int(round(grid * 1e6))
    # (those that stand alike to the grid count as one: a large array has thousands of balls)
    from collections import Counter
    alike = sorted(Counter((int(round(at * 1e6)) % g, int(math.floor(room * 1e6 + 1e-6))) for at, room in its).items())
    at, room, n = (np.array(v, dtype=np.int64)[:, None] for v in zip(*((a, r, c) for (a, r), c in alike)))
    cand = np.unique(np.concatenate([(-at[:, 0]) % g, np.arange(0, g, 10)]))
    cand = np.where(2 * cand >= g, cand - g, cand)
    off = (at + cand[None, :]) % g
    off = np.minimum(off, g - off)
    served = ((off <= room) * n).sum(axis=0)
    if int(served[np.flatnonzero(cand == 0)[0]]) == len(its):
        return 0.0, len(its)
    left = np.where(off <= room, room - off, g).min(axis=0)
    best = int(np.lexsort((cand, np.abs(cand), -left, -served))[0])
    return int(cand[best]) / 1e6, int(served[best])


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


def pin_rows(fp, ref, tool):
    """Where the pins of the fine-pitch part FP (REF, fanned out by TOOL) stand along their rows: ([x of a pin of a row along x,
    which leaves it along y], [y of a pin of a row along y], '') -- or (None, None, why): no four-sided part, or one at an angle."""
    from qfn_fanout.layout import analyze_qfn_layout, analyze_pad
    if tool != 'qfn':
        return None, None, f"{ref} is fanned out by {'bga_fanout' if tool == 'bga' else 'a via-drop'}"
    lay = analyze_qfn_layout(fp)
    if lay is None:
        return None, None, f"{ref}'s pin rows could not be read"
    xs, ys = [], []
    for pad in fp.pads:
        if pad.pad_type == 'np_thru_hole':
            continue
        info = analyze_pad(pad, lay)
        if info.side == 'center':
            continue
        ex, ey = info.escape_direction
        if abs(ex) < 1e-6:
            xs.append(pad.global_x)        # a row along x, escaping along y
        elif abs(ey) < 1e-6:
            ys.append(pad.global_y)
        else:
            return None, None, f"{ref} sits at an angle to the grid"
    return xs, ys, ''


def stays(pcb, fp, may_move=True):
    """Why the part FP stays where it is, or None: MAY_MOVE False (--keep-placement), it is locked, or copper ends on its pads"""
    if not may_move:
        return '--keep-placement holds it'
    if getattr(fp, 'locked', False):
        return 'it is locked'
    if getattr(fp, 'owns_board_outline', False):
        return "it carries the board's outline"
    return 'copper already ends on its pads' if _pads_carry_copper(pcb, fp) else None


def beneath(pcb, shifts, arrays):
    """{part: the array} THE PARTS THAT STAND BENEATH one of the ball ARRAYS that SHIFTS moves, on the other side of the board, in whole or in part: they go along with it. A designer
    sets an array's capacitors between its vias, a few hundredths of a millimetre from them, and a shift of the array alone takes that room: on a board with 48 parts beneath one array the
    bus step then found no room at sizes it had room at before, and a net stayed open"""
    out = {}
    for ref in sorted(set(shifts) & set(arrays)):
        balls = [p for p in pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole']
        (x0, x1), (y0, y1) = ((min(v), max(v)) for v in ([p.global_x for p in balls], [p.global_y for p in balls]))
        for q, fp in pcb.footprints.items():
            if q not in shifts and q not in out and fp.layer != pcb.footprints[ref].layer and any(x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1 for p in fp.pads) \
                    and not stays(pcb, fp):
                out[q] = ref
    return out


def moved_in_words(moves, along=None):
    """MOVES {part: [dx, dy, ..]} in words, each part with how many of those ALONG {part: the one it goes with} go with it"""
    along = along or {}
    n = collections.Counter(along[q] for q in moves if q in along)
    return [f'{ref} by ({dx:g}, {dy:g}) mm' + (f" and with it the {n[ref]} part(s) beneath it or beside it" if n[ref] else '')
            for ref, (dx, dy, *_r) in sorted(moves.items()) if ref not in along]


def lattice_plan(pcb, fine_parts, grid, may_move=True, ways=()):
    """How every fine-pitch part to fan out (FINE_PARTS, [(ref, tool)]) gets
    its pins onto GRID, so its fanout can end every escape there:
    ({ref: [dx, dy]} for the parts to move -- empty when all are on it
    already -- , '') or (None, why) when one cannot: a grid array (its
    escapes are vias between balls, not stubs), a part whose pin rows are not
    along the grid or not one move off it, or one off it that is locked, has
    copper on its pads, or may not move (MAY_MOVE False, --keep-placement).
    Only the pin rows' positions ALONG each row matter: a stub runs out
    from its pin and can stop at any grid line. On it: within
    qfn_fanout.ON_GRID_MM, for the pins of a part drawn in inches, or turned,
    stand a micrometre or two off their pitch -- or within what WAYS
    (pin_ways) gives the pin, where that is less."""
    from qfn_fanout import ON_GRID_MM
    moves = {}
    for ref, tool in fine_parts:
        fp = pcb.footprints[ref]
        xs, ys, why = pin_rows(fp, ref, tool)
        if why:
            return None, why
        room = {(ax, round(at, 6)): r for of, ax, at, r in ways if of == ref}
        d = []
        for ax, vals in (('x', xs), ('y', ys)):
            shift, n = _onto_lines([(v, min(ON_GRID_MM, room.get((ax, round(v, 6)), ON_GRID_MM))) for v in vals], grid)
            if n < len(vals):
                return None, f"{ref}'s pin pitch is not a whole number of {grid:g} mm steps"
            d.append(round(shift, 6) + 0.0)                     # no -0.0
        if not any(d):
            continue
        why = stays(pcb, fp, may_move)
        if why:
            return None, f"{ref}'s pins are {max(map(abs, d)):g} mm off the {grid:g} mm grid and {why}"
        moves[ref] = d
    return moves, ''


def room_moves(pcb, arrays, ways, grid, may_move=True):
    """({ref: [dx, dy]}, {ref: why}): the shift, by half a step of GRID at the most, that gives the most rows of a part a line of GRID
    where a track finds its room: of each of ARRAYS (channel_rooms) the channels between the escape vias of its balls, of each part of
    WAYS (pin_ways) the ways straight out of its pins. And the parts of ARRAYS with channels that stay off it, with why: one that may
    not be moved, or whose rows no one shift brings all onto it (at 0.65 mm every second one, on the 0.1 mm grid)."""
    its = {ref: {ax: [(getattr(p, 'global_' + ax), room) for p in pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole']
                 for ax in ('x', 'y')} for ref, room in arrays.items()}
    for ref, ax, at, room in ways:
        if room < grid / 2 - 1e-6:                              # (one with half a step to either side always has a line)
            its.setdefault(ref, {'x': [], 'y': []})[ax].append((at, room))
    moves, held = {}, {}
    for ref, rows in sorted(its.items()):
        on = [_onto_lines(rows[ax], grid) for ax in ('x', 'y')]
        d, why = [round(shift, 6) + 0.0 for shift, _n in on], ''
        if any(d):
            why = stays(pcb, pcb.footprints[ref], may_move)
            if not why:
                moves[ref] = d
        if ref in arrays and not why and any(n < len(rows[ax]) for ax, (_s, n) in zip(('x', 'y'), on)):
            why = 'no one shift brings all its rows onto it'
        if ref in arrays and why:
            held[ref] = why
    return moves, held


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


def switch_node_nets(pcb):
    """(the nets between a converter and its coil (converters.nodes: on record, else those the board proves to be such), the
    nets on the coils' other side and those the converters take their current from (converters.inputs), but ground): they
    carry a supply's current, and no pattern finds them, the first by any name, the others where a filter stands between
    them and the net with the supply's."""
    import converters
    from list_nets import board_grounds
    nodes, grounds = converters.nodes(pcb), board_grounds(pcb)
    near = [n['net'] for n in nodes]
    far = dict.fromkeys([pcb.nets[p.net_id].name for n in nodes for p in pcb.footprints[n['inductor']].pads if p.net_id]
                        + [pcb.nets[i[0]].name for i in converters.inputs(pcb, nodes)])
    return near, [n for n in far if n and n not in near and n not in grounds]


def rail_width(a, name):
    """The width the route steps ask of power net NAME in plan A: the board's
    (analyze's power_widths), else RAIL_WIDTH (a plan read back from an
    older JSON carries none)."""
    return (a.get('power_widths') or {}).get(name, RAIL_WIDTH)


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
    kept bus step run with."""
    _awx()
    import awx_settings
    return dict(awx_settings.CHAIN_ENV)


#: Why the bus step is not run under --keep-placement: route_bus moves the
#: passives by its arrays (place_fanout_clearance) and has no way to hold them.
BUS_KEEP_PLACEMENT = ('--keep-placement: no step moves a part, and the bus step '
                      'moves the parts by its arrays')


def bus_census(board, pcb, census, clearance, track, via, drill, fine_via, fine_drill, floor=None,
               keep_placement=False, board_rules=False):
    """The buses the bus step (awx/route_bus.py) finds on PCB at the chain's
    sizes, or None when the board has no ball array (route_bus.is_array):
    {buses: [{src, dest, nets, why}], not_taken: [{src, dest, nets, why}],
    arrays: the ball arrays the step serves (each bus's source and its
    ball-array destinations: every ball of them leaves the step escaped,
    dropped to its plane or strapped), via/drill, clearance, track: the sizes
    it routes at, missing: why it cannot run here (ortools absent, with how to
    install it; KEEP_PLACEMENT, since it moves the parts by its arrays),
    error: why the buses could not be found, clearance_why (with BOARD_RULES:
    bus_clearance; else where the lanes' own class asks more: lanes_ask)}.
    ONE FAB'S SIZES: where one of those arrays is at FINE_VIA_PITCH or finer
    the step takes the fine via, as the fanout's first rung does, and the
    clearance and track that a fab which drills it holds as well (FLOOR, the
    last rung's {'clearance', 'track'}). At the chain's wider ones its lanes
    found no room beside those vias, and it routed the group again a rung
    down, up to twice. WITH BOARD_RULES it takes the least track and via the
    board allows from the start (route_bus.finest_rules, the last size the step
    would come down to), at the clearance of its class. So do designers in an
    array, whatever the class says: of 46 boards with buses 40 kept the rules
    they declare, and nearly all of those drew their arrays at the least sizes,
    or within a hundredth or two of them. At the class's, often a 0.6 or 0.8 mm
    via, a group was laid up to four times, and its hour was over; at a
    hundredth of a millimetre over the board's least track the lanes of one
    were laid for half an hour and left two nets open, at it for ten minutes
    and none.
    Read-only, in this process: route_bus.bus_plan, as `route_bus.py --find`
    prints it."""
    def pitch(ref):
        p = census.get(ref, (None, None))[1]
        if p is None:
            shape = pad_shape(pcb.footprints[ref])
            p = shape[1] if shape and shape[0] == 'grid' else None
        return p

    def found(clearance, track, own=board_rules):
        """(the plan at these sizes, the ball arrays it serves, whether one of them is fine)"""
        with contextlib.redirect_stdout(sys.stderr):
            rules = rb.resolve_rules(board, log=lambda *a, **k: None, track_width=track,
                                     fanout_track_width=track, via_size=via, via_drill=drill,
                                     **{'clearance' if own else 'clearance_ceiling': clearance})
            # (the policy the step gets: bus_step)
            plan = rb.bus_plan(pcb, rules, escalation='board' if board_rules else None)
        served = [ref for ref in dict.fromkeys(r for b in plan['buses'] for r in [b['src']] + b['dest'].split('+'))
                  if ref in pcb.footprints and rb.is_array(pcb.footprints[ref])]
        return plan, served, any((pitch(r) or 1e9) <= FINE_VIA_PITCH for r in served)
    try:
        rb = _awx()
        arrays = [ref for ref, fp in pcb.footprints.items() if rb.is_array(fp)]
        if not arrays:
            return None
        bc, bc_why = bus_clearance(board, pcb, clearance, board_rules, arrays)
        if board_rules:
            with contextlib.redirect_stdout(sys.stderr):
                least = rb.finest_rules(rb.resolve_rules(board, log=lambda *a, **k: None, track_width=track, fanout_track_width=track, via_size=via, via_drill=drill, clearance=bc), board, 'board')
            track, via, drill = _num(least.track), _num(least.via_size), _num(least.via_drill)
        plan, served, fine = found(bc, track)
        if fine and floor and not board_rules:
            bc, track = floor['clearance'], floor['track']
            plan, served, fine = found(bc, track)
        asks = 0.0 if board_rules or not plan['buses'] else lanes_ask(board, pcb, plan['buses'])
        if asks > bc + 1e-9:
            bc, bc_why = _num(asks), f"a net class of its lanes asks {asks:g} mm, more than the board's ordinary nets"
            plan, served, fine = found(bc, track, own=True)
    except Exception as e:                                  # noqa: BLE001
        why = f'the buses could not be found: {type(e).__name__}: {e}'
        print(f"AUTOROUTE: {why}; the chain runs without the bus step", flush=True)
        return {'buses': [], 'not_taken': [], 'arrays': [], 'via': via, 'drill': drill,
                'missing': None, 'error': why}
    v, d = (fine_via, fine_drill) if fine and not board_rules else (via, drill)
    missing = bus_missing() if plan['buses'] else None
    if plan['buses'] and not missing and keep_placement:
        missing = BUS_KEEP_PLACEMENT
    if missing:
        print("AUTOROUTE: the board has buses, but the chain runs without the bus "
              "step: " + missing, flush=True)
    return {'buses': [dict(b) for b in plan['buses']],
            'not_taken': [dict(b) for b in plan['left']],
            'arrays': served, 'via': v, 'drill': d, 'missing': missing, 'error': None,
            'clearance': bc, 'clearance_why': bc_why, 'track': track}


def pin_ways(pcb, track, clearance, least=None):
    """The ways straight out of the pins of PCB that stand in a row between two others, [(part, 'x' or 'y': the axis the row runs
    along, the middle of the way on it, how far off that middle a track may run)] in mm: a track of TRACK (or LEAST, the narrowest
    the run may neck to, where TRACK does not fit) runs on the pin and CLEARANCE off its neighbours, or what they ask for themselves.
    No way where not even LEAST fits; pins with no net, square ones and those wider along their row than across it are left out."""
    from mask_openings import pad_asks
    out = []
    for ref, fp in pcb.footprints.items():
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole' and abs(p.rect_rotation) < 1e-6]
        for ax in ('x', 'y'):
            rows = {}
            for p in pads:
                at, off, along, across = (p.global_x, p.global_y, p.size_x, p.size_y) if ax == 'x' else (p.global_y, p.global_x, p.size_y, p.size_x)
                if along < across - 1e-6:
                    rows.setdefault(round(off, 3), []).append((at, along / 2, p))
            for row in rows.values():
                row.sort(key=lambda q: q[0])
                for (a, ha, pa), (b, hb, pb), (c, hc, pc) in zip(row, row[1:], row[2:]):
                    if not pb.net_id:
                        continue
                    lo = b - hb if pa.net_id == pb.net_id else max(b - hb, a + ha + max(clearance, pad_asks(pa, fp.layer)) + track / 2)
                    hi = b + hb if pc.net_id == pb.net_id else min(b + hb, c - hc - max(clearance, pad_asks(pc, fp.layer)) - track / 2)
                    if hi < lo - 1e-6 and least and least < track:
                        lo, hi = lo - (track - least) / 2, hi + (track - least) / 2
                    if hi >= lo - 1e-6:
                        out.append((ref, ax, (lo + hi) / 2, max(0.0, (hi - lo) / 2)))
    return out


def channel_rooms(pcb, arrays, track, clearance):
    """{ref: how far (mm) a track may run off the middle of the channels of the ball array REF}, of ARRAYS ({ref: the via its field is
    laid with}: those the bus step serves and every other the chain fans out), one whose channels no track passes left out.

    The bus step (and a fanout) escapes every ball of an array to a via beside it, a half pitch off on each axis, so
    the field's channels -- the way between two neighbouring vias -- run along the ball rows and columns, each with a
    spare of (pitch - via - track - 2 x clearance) / 2 either side of its middle: the via the field's own (the
    commonest size inside the array, else the one ARRAYS gives), the track and clearance the chain's. A grid passes
    such a channel only where a line of it lies inside that spare, and every channel of one array lies as far off the
    grid as its balls: an array a few hundredths of a millimetre off the coarse grid closes its whole field to it. So
    it is shifted onto the grid before anything is laid (room_moves), as the fine-pitch parts are."""
    from collections import Counter
    from bga_fanout.grid import analyze_bga_grid
    out = {}
    for ref in arrays:
        fp = pcb.footprints.get(ref)
        g = analyze_bga_grid(fp) if fp is not None else None
        if g is None:
            continue
        sizes = Counter(round(v.size, 4) for v in pcb.vias
                        if g.min_x <= v.x <= g.max_x and g.min_y <= v.y <= g.max_y)
        v = sizes.most_common(1)[0][0] if sizes else arrays[ref]
        spare = (min(g.pitch_x, g.pitch_y) - v - track - 2 * clearance) / 2
        if spare > 1e-6:
            out[ref] = spare
    return out


def field_vias(served, served_via, parts, via, fine_via):
    """channel_rooms' ARRAYS: each ball array the bus step serves (SERVED) with the via it lays (SERVED_VIA), and each
    other the chain fans out (PARTS' grid arrays) with the via its fanout's first rung takes -- the fine via at
    FINE_VIA_PITCH or finer, else VIA"""
    out = {r: served_via for r in served}
    for ref, tool, pitch in parts:
        if tool == 'bga' and ref not in out:
            out[ref] = fine_via if pitch <= FINE_VIA_PITCH else via
    return out


def finish_rails(ch, a, board, grade):
    """THE FINISHING STEP (route.py --rails-only): the power nets' tracks of BOARD, the board to ship, as wide as they
    fit, and those of the switch nodes and of the nets behind their coils and at their inputs, which no step before it knows as power nets. Once, after every route pass: what it draws wide is room a later pass would not have, and no pass knows that it
    is the last. The bus step's own lock comes off its lanes first: it is for the steps that move tracks, and neither this one
    nor one after it does. (the board to ship, its grade): the finished one, graded again -- or BOARD as it was, where the step
    failed or its board grades worse"""
    ch.unlocked += unlock_lanes(board, (_given_args(ch) or [None, None])[1])
    ch.cur = board
    nodes = [*(a.get('switch_nodes') or ()), *(a.get('coil_outputs') or ())]
    if ch.finish:
        # (the supplies no route step of the chain was told a width for: this chain tells its own every one)
        from protected_nets import pro_path_for_board, read_power_widths
        told = {*read_power_widths(pro_path_for_board(board)), *nodes}
        nodes += [n for n in a.get('power_nets') or () if n not in told and n in a['globs']]
    elif supplies_give_way(a):
        # (and those that a pass at the supplies' narrow width laid, asked for their full one again)
        from protected_nets import pro_path_for_board, read_power_widths
        told = read_power_widths(pro_path_for_board(board))
        nodes += [n for n in a['power_nets'] if n in a['globs'] and n not in nodes and told.get(n, RAIL_WIDTH) < rail_width(a, n) - 1e-9]
    out, _, _ = ch.run('route', ['{IN}', '{OUT}', '--rails-only', *(_rules_args(a) if a.get('board_rules') else []), *(
        ['--power-nets', *[a['globs'][n] for n in nodes], '--power-nets-widths', *[f'{rail_width(a, n):g}' for n in nodes]] if nodes else [])],
        'rails', hold=True)
    if not out:
        ch.end_step()
        return board, grade
    got = ch.grade(out, before=grade)
    said = f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it'
    if grade and (not got or got['open'] > grade['open'] or got['drc'] > grade['drc']):
        ch.end_step(result=said + ': not kept', grade=got, kept=False)
        print(f"AUTOROUTE: the finished board grades worse than the routed one "
              f"({said}): the routed one ships", flush=True)
        return board, grade
    ch.end_step(result=said + ': kept', grade=got, kept=True)
    return out, got


def lay_supplies(ch, a, board, grade, nth='', leave=()):
    """THE SUPPLIES THAT LIE IN TRACKS, POURED (supply_blocks.py): each gets a block of an inner layer of BOARD, the
    finished one, where its signals leave room, and route.py lays those supplies alone again, a pad into its pour by a via
    of its own; no other net's copper is touched (--max-ripup 0). The nets poured before go with them: a new via can part
    a pad of theirs from its pour, and only a net in the step's scope is joined again. (the board to go on with, its grade): that one, or
    BOARD where no supply finds a place, a step failed, or it grades worse. A supply that ends open with its pour, and was
    whole in its tracks, stays in them (LEAVE), and the step is done again for the others. One that is open on the board kept is asked for
    once more (_join_supplies). NTH: what the steps' tags end in on a board tried after the first (ship_by_supplies)"""
    ch.cur = board
    planned = (lambda tag: tag) if nth or leave else (lambda tag: None)
    nth, first = nth + '_again' * bool(leave), not nth and not leave
    out, said, _ = ch.run('supply_blocks', ['{IN}', '{OUT}', '--track', str(a['track']), *(['--leave', *leave] if leave else [])],
                          f'supplies{nth}', parent=planned('supplies'), hold=True)
    rails, poured = ((said or {}).get(k) or [] for k in ('rails', 'poured'))
    ch.end_step(result=(f"poured: {', '.join(rails)}" if rails else 'no supply to pour') if out else None)
    if out:
        ch.decide('supplies', bool(rails), '; '.join((said or {}).get('said') or ()) or 'every supply designers pour has a pour')
    if not out or not rails:
        if first:
            ch.started.add('route_supplies')
            emit('AUTOROUTE_STEP', under(ch, {'tag': 'route_supplies', 'tool': 'route', 'parent': None, 'state': 'skipped',
                                              't': round(time.time(), 3), 'reason': 'no supply was poured'}))
        return board, grade
    ch.cur = out
    out = _route_supplies(ch, dict(a, classes_cut=None), rails + poured, 0, f'route_supplies{nth}', planned('route_supplies'))
    got = ch.grade(out, before=grade) if out else None
    left = [n for n in rails + poured if n in got['open_nets']] if got and a.get('classes_cut') else []
    if left:
        # (a net that one gap of the board let nearer than its class asks keeps the distance at every pad that has a way at it: laid nearer at once,
        # a supply of 36 V came nearer in 26 places, and in none but one had it no other way)
        ch.end_step(result=f"{', '.join(left)} finds no way at the distance its net class asks", grade=got, kept=True)
        ch.cur = out
        out = _route_supplies(ch, a, left, 0, f'route_supplies{nth}_nearer', 'route_supplies')
        got = ch.grade(out, before=grade) if out else None
    if not out:
        ch.end_step()
        return board, grade
    said = f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it'
    kept = bool(got) and (not grade or got['open'] <= grade['open'] and got['drc'] <= grade['drc'])
    lost = [n for n in rails if n in got['open_nets'] and n not in grade['open_nets']] if got and grade and not kept else []
    ch.end_step(result=said + (': kept' if kept else f": not kept, {', '.join(lost)} finds no way" if lost and len(lost) < len(rails)
                               else ': not kept, the supplies stay in tracks'), grade=got, kept=kept)
    if lost and len(lost) < len(rails):
        return lay_supplies(ch, a, board, grade, nth, [*leave, *lost])
    return _join_supplies(ch, a, out, got, rails + poured, nth) if kept else (board, grade)


def _route_supplies(ch, a, names, ripup, tag, parent):
    """route.py on the poured nets NAMES of the board alone, each at its rail's width, a signal in the way of a pad taken up for it and laid
    again only with a RIPUP above 0: its board, or None"""
    nets = [_glob(n) for n in names]
    return ch.run('route', [
        '{IN}', '{OUT}', '--nets', *nets, '--no-bga-zones', *_rules_args(a), '--track-width', str(a['track']),
        '--via-size', str(a['via']), '--via-drill', str(a['drill']), '--grid-step', str(a['grid']),
        *(['--class-track-widths'] if a.get('board_rules') else []),
        '--power-nets', *nets, '--power-nets-widths', *[f'{rail_width(a, n):g}' for n in names], '--max-ripup', str(ripup),
        '--layers', *a['layers'], '--layer-costs', *[str(PLANE_FALLBACK_COST if float(c) < 0 else c) for c in a['layer_costs']]],
        tag, parent=parent, hold=True)[0]


def _join_supplies(ch, a, board, grade, names, nth):
    """A SUPPLY THAT IS OPEN STILL, on BOARD with the supplies laid (lay_supplies): a pad in a ball array has a single place left for a via as a
    rule, and a signal lies across it. Those of NAMES that GRADE names open are asked for once more, alone, and now such a signal may be taken
    up: the plane finalize gives the pad its via and lays the signal again round it, or leaves both as they were. Of 36 pads of a core supply
    one was left so by four route passes, with a signal straight between it and the next ball of its net. (the board to go on with, its grade):
    that one where fewer nets are open and there is no violation more, else BOARD"""
    left = [n for n in names if n in grade['open_nets']]
    shut = [n for n in left if (getattr(ch, 'asked_ways', None) or {}).get(n)]
    more = ch.still_apart(board, shut, finest_sizes(a)) if shut else {}
    left = [n for n in left if n not in shut or more.get(n, 1) > 1]         # (none of which only pads are apart that nothing reaches)
    if not left:
        return board, grade
    ch.cur = board
    out = _route_supplies(ch, a, left, 5, f'route_supplies{nth}_open', 'route_supplies')
    got = ch.grade(out, before=grade) if out else None
    if not out:
        ch.end_step()
        return board, grade
    kept = bool(got) and got['open'] < grade['open'] and got['drc'] <= grade['drc']
    ch.end_step(result=(f"{', '.join(left)} with what lies in the way: {got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it')
                + (': kept' if kept else ': not kept'), grade=got, kept=kept)
    return (out, got) if kept else (board, grade)


def supplies_reach(board, track):
    """The nets of BOARD the supplies' step lays again, so that one left open may still be joined: the supplies it may pour
    and the nets that have a pour (supply_blocks.may_pour)"""
    import contextlib
    import io as _io
    from kicad_parser import parse_kicad_pcb
    from supply_blocks import may_pour
    with contextlib.redirect_stdout(_io.StringIO()), contextlib.redirect_stderr(_io.StringIO()):
        names, _why, poured = may_pour(parse_kicad_pcb(board), track)
    return {*names, *poured}


def ship_by_supplies(ch, a, board, grade):
    """(the board to go on with, its grade): BOARD, the best of the route passes, with its supplies laid (lay_supplies), or
    another start's.

    THE STARTS ARE RANKED BY WHAT IS OPEN AFTER THE SUPPLIES' STEP. It joins a supply the passes left open where its pour
    finds room, and never a signal: of two starts that end with one net open the one with the supply may ship whole. So
    where BOARD still has a net open after it, the best board of every other start (`ch.starts`) goes through the step too,
    the one with the fewest nets open that the step does not lay (supplies_reach) first, as long as these are fewer than
    what is open by then. The fewest open ships, and of as many the first."""
    out, got = lay_supplies(ch, a, board, grade)
    others, shut = [(g, b) for g, b in getattr(ch, 'starts', None) or () if g and b != board], getattr(ch, 'asked_ways', None) or {}
    if not got or all(shut.get(n) for n in got['open_nets']) or not others:
        return out, got
    reach = supplies_reach(board, a['track'])
    left = [(sum(n not in reach for n in g['open_nets']), g['open'], g['drc'], g.get('joins', 0), i) for i, (g, _b) in enumerate(others)]
    for nth, (beyond, _open, _drc, _joins, i) in enumerate(sorted(left), 2):
        if beyond >= got['open']:
            break
        g, b = others[i]
        print(f"  {got['open']} net(s) open after the supplies' step: {os.path.basename(b)} through it too, with "
              f"{', '.join(g['open_nets'])} open", flush=True)
        o, its = lay_supplies(ch, a, b, g, f'_{nth}')
        better = bool(its) and _improves(its, got)
        ch.decide('supplies', better, f"{os.path.basename(b)}, another start's best board, had {', '.join(g['open_nets'])} open and has "
                  f"{its['open'] if its else '?'} net(s) open after this step, {got['open']} on the one before it: "
                  + ('it ships' if better else 'it does not ship'))
        if better:
            out, got, ch.ships_from = o, its, b
            if not got['open']:
                break
    return out, got


def patch_switch_nodes(ch, a, board):
    """A PATCH AT A CONVERTER'S INPUT AND ON EACH SIDE OF ITS COIL on BOARD, the finished one (switch_patches.py): between
    the converter and the capacitor at its input, between it and the coil, and from the coil to the capacitors by it, as short
    and as wide as the pads, where the other nets leave room for as much as a power track, with vias on into the pour the
    output has elsewhere. The board with them, not graded (the finishing step's grade is on both), or BOARD where there is
    none"""
    ch.cur = board
    out, said, _ = ch.run('switch_patches', ['{IN}', '{OUT}', '--at-least', f'{RAIL_WIDTH:g}', '--via-size', str(a['via']), '--via-drill', str(a['drill']),
                                             *_finish_clearance(a)], 'switch_nodes', hold=True)
    laid, near, far, left = ((said or {}).get(k) or () for k in ('patches', 'inputs', 'outputs', 'left'))
    ch.end_step(result=f'{len(laid)} patch(es) on the switch nodes, {len(near)} at the inputs, {len(far)} behind the coils, '
                       f'{len(left)} left to their tracks' if out else None)
    if out:
        ch.decide('switch_nodes', bool(laid or near or far), '; '.join(
            [f"{p['net']}: {p['mm2']:g} mm2 on {p['layer']}, {p['was_mm']:g} -> {p['neck_mm']:g} mm wide" for p in laid]
            + [f"{p['net']}: {p['mm2']:g} mm2 on {p['layer']} joining {p['pads']} of {p['of']} pad(s) at the input of {p['chip']}" for p in near]
            + [f"{p['net']}: {p['mm2']:g} mm2 on {p['layer']} joining {p['pads']} of {p['of']} pad(s) at {p['coil']}, {p['vias']} via(s) in it, {p['laid']} added" for p in far]
            + [f'{n}: left to its tracks, {left[n]}' for n in left]))
    return out if out and (laid or near or far) else board


def finish_with_patches(ch, a, board, grade):
    """The finishing step (finish_rails) on BOARD with a patch on each switch node; without them where the board with both
    is not the one it ships"""
    patched = patch_switch_nodes(ch, a, board) if a.get('switch_nodes') else board
    out, got = finish_rails(ch, a, patched, grade)
    if patched != board and out == patched:
        ch.decide('switch_nodes', False, 'the board with the patches did not come out of the finishing step graded as well as '
                  'the one before them: they are left out')
        out, got = finish_rails(ch, a, board, grade)
    return out, got


def _given_args(ch):
    """--given BOARD, the board as the run was given it; [] where there is none"""
    return ['--given', ch.given] if ch.given else []


def _finish_clearance(a):
    """The clearance a step is told that changes the tracks of the finished board: under --board-rules the chain's own, and with it that
    the board keeps its own rules (pull_straight.CLEARANCE_HELP). Else none: the project's, which may say no more than one narrowed net
    has left of it."""
    return ['--clearance', str(a['clearance'])] if a.get('board_rules') else []


def grow_small_vias(ch, a, board, grade, rings=False):
    """THE SMALL VIAS (grow_vias.py) of BOARD, the board to ship, those that a step laid under the size asked for, for want of room. First their HOLES: at least the one
    that a fab's standard class drills, for which a via may step aside by a few hundredths of a millimetre, for one finer hole puts the whole board into the dearer
    class; and each hole that the edge of a pad cuts steps into the pad or clear of it. Once every net is laid, and before the stairs are taken out, which leads the
    tracks to the middles of their vias and draws them close round the others. Last, once the power tracks are wide, the RINGS (`grow_rings`), as large as there is
    room by then. (the board to ship, its grade): with them, or BOARD as it was where no via changed, the step failed or its board grades worse"""
    ch.cur = board
    out, said, _ = ch.run('grow_vias', ['{IN}', '{OUT}', *_given_args(ch), '--via-size', str(a['via']), '--via-drill', str(a['drill']), *([] if rings else ['--holes-only']),
                                        *_finish_clearance(a)], 'rings' if rings else 'vias', hold=True)
    if not out or not said or not said['grown'] and not said['aside']:
        ch.end_step(result=None if not said else 'every via as large as asked for' if not said['small'] else f"{said['small']} small via(s), no room round any of them")
        return board, grade
    got = ch.grade(out, before=grade)
    kept = bool(got) and (not grade or got['open'] <= grade['open'] and got['drc'] <= grade['drc'])
    ch.end_step(result=f"{said['grown']} of {said['small']} small via(s) larger" + (f", {said['aside']} a step aside" if said['aside'] else '')
                       + f", {said['fine'][0]} -> {said['fine'][1]} finer than a fab's standard class, {said['cut'][0]} -> {said['cut'][1]} cut by a pad's edge; "
                       + (f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it') + (': kept' if kept else ': not kept'), grade=got, kept=kept)
    return (out, got) if kept else (board, grade)


def grow_rings(ch, a, board, grade):
    """`grow_small_vias`' second time, for the copper round the holes"""
    return grow_small_vias(ch, a, board, grade, rings=True)


def pull_straight(ch, a, board, grade):
    """THE STAIRS TAKEN OUT (pull_straight.py) of the tracks of BOARD, the board to ship, and each track ended in the middle of its pad or via: every net is laid
    and none needs the room any more. Before the power tracks are drawn wide, which find more room beside straight ones. (the board to
    ship, its grade): with the straight tracks, or BOARD as it was where the step failed or its board grades worse"""
    ch.cur = board
    out, said, _ = ch.run('pull_straight', ['{IN}', '{OUT}', *_given_args(ch), *_finish_clearance(a)], 'straight', hold=True)
    got = ch.grade(out, before=grade) if out else None
    if not out:
        ch.end_step()
        return board, grade
    pulled = '{} -> {} corners, {} ends taken to the middle of their pads and vias, {:g} mm {} track; '.format(
        *said['corners'], said['ends'], abs(said['saved_mm']), 'less' if said['saved_mm'] >= 0 else 'more') if said else ''
    pulled = pulled[:-2] + f", {said['off_pins'][0]} lines moved off soldered pins; " if said and said.get('off_pins', [0])[0] else pulled
    pulled = pulled[:-2] + f", {said['short_side'][0]} led out over the end of their pin; " if said and said.get('short_side', [0])[0] else pulled
    graded = f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it'
    kept = bool(got) and (not grade or got['open'] <= grade['open'] and got['drc'] <= grade['drc'])
    ch.end_step(result=pulled + graded + (': kept' if kept else ': not kept'), grade=got, kept=kept)
    return (out, got) if kept else (board, grade)


def match_lengths(ch, a, board, grade):
    """THE LENGTHS MATCHED (match_lengths.py) on BOARD, the board to ship: the nets of the board's length rules drawn equally long, those of
    its DDR memories to arrive with their strobe or clock, and the two lines of each fast pair to one length, by meanders in the ground left
    beside them. Once their stairs are out, which make a net longer than it need be, and before the power tracks are drawn wide and the ground
    is poured, which take what is left. (the board to ship, its grade): with the meanders where no net more is open and no KIND of violation
    has one more, else BOARD as it was"""
    ch.cur, ch.lengths, ch.timing, ch.pairs = board, None, None, None
    out, said, _ = ch.run('match_lengths', ['{IN}', '{OUT}', *_given_args(ch), *_finish_clearance(a)], 'lengths', hold=True)
    if not out or not said:
        ch.end_step()
        return board, grade
    was, now = (sum(g['apart'][k] for g in said['groups']) for k in (0, 1))
    timing, twos = memory_timing(said), said.get('pairs') or []
    apart = [sum(q['apart'][k] is not None and q['apart'][k] > q['limit'] + 1e-6 for q in twos) for k in (0, 1)]
    if not said['tuned']:
        ch.lengths, ch.timing, ch.pairs = lengths_left(said), timing, twos
        out = [f"{was} net(s) out of their group's limits"] * bool(was) + [f'{apart[0]} pair(s) of unequal lines'] * bool(apart[0])
        good = ["every net within its group's limits"] * bool(said['groups']) + ['the two lines of every pair equally long'] * bool(twos)
        ch.end_step(result=' and '.join(out) + (', and every track of theirs is the given board\'s: they stay as they are' if said.get('held') else ', and no room beside them')
                    if out else ' and '.join(good) or 'nothing to match')
        return board, grade
    got = ch.grade(out, before=grade)
    more = [t for t, k in ((got or {}).get('drc_by_type') or {}).items() if k > ((grade or {}).get('drc_by_type') or {}).get(t, 0)]
    kept = bool(got) and (not grade or got['open'] <= grade['open'] and not more)
    far = [max(t['farthest_ps'][k] for t in timing) for k in (0, 1)] if timing else None
    ch.end_step(result=(f"{was} -> {now} net(s) out of their group's limits, " if said['groups'] else '')
                       + (f"{apart[0]} -> {apart[1]} pair(s) of unequal lines, " if twos else '')
                       + (f"the farthest of a memory's {far[0]:.0f} -> {far[1]:.0f} ps from its strobe or clock, " if far else '') + f"{said['added_mm']:g} mm more track; "
                       + (f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it') + (': kept' if kept else ': not kept'),
                grade=got, kept=kept)
    if kept:
        ch.lengths, ch.timing, ch.pairs = lengths_left(said), timing, twos
    return (out, got) if kept else (board, grade)


AGAIN = 'route_again'                          # the pass for what is still open once the tracks are straight and the lengths matched (ask_again)


def ask_again(ch, a, board, grade):
    """THE NETS STILL OPEN ON BOARD, the board to ship, ASKED ONCE MORE, now that the steps after the route passes have pulled tracks straight and drawn lines out: a ground pin between
    two pairs had no place for its via till their lengths were matched, and that via stood in the way of one line on another layer. By themselves, at the finest sizes of the route step, and
    what stands in their way may be laid again as in a route pass; before the supplies are drawn wide and the ground is poured. Only where one of them has a way on the board as it lies
    (Chain.ways_from), which takes seconds to ask. (the board to ship, its grade): what the pass laid with fewer nets open and no more violations, else BOARD as it was"""
    nets = sorted(set(grade['open_nets'] if grade else ()) - set(_as_drawn(grade).get('nets', ())))
    why, way = '' if nets else 'no open net left', []
    if nets:
        way = ch.ways_from(board, nets, [], finest_sizes(a))['way']
        why = '' if way else 'no net left open has a way on the board as it lies now'
    if why:
        _not_run(ch, AGAIN, why)
        return board, grade
    r = route_rungs(a)[-1]
    ch.cur = board
    out, _, _ = ch.run('route', [
        '{IN}', '{OUT}', '--nets', *[_glob(n) for n in nets], '--no-bga-zones', *_rules_args(a, r['clearance']), '--track-width', str(r['track']),
        '--via-size', str(r.get('via', a['via'])), '--via-drill', str(r.get('drill', a['drill'])), '--grid-step', str(later_grid(a)),
        *(['--class-track-widths'] if a.get('board_rules') else []),
        *(['--power-nets', *[_glob(n) for n in a['power_nets']], '--power-nets-widths', *[f'{rail_width(a, n):g}' for n in a['power_nets']]] if a.get('power_nets') else []),
        '--rip-existing-nets', '*', '--layers', *a['layers'],
        '--layer-costs', *[str(PLANE_FALLBACK_COST if float(c) < 0 else c) for c in a['layer_costs']]], AGAIN, hold=True)
    got = ch.grade(out, before=grade) if out else None
    kept = bool(got) and got['open'] < grade['open'] and got['drc'] <= grade['drc']
    ch.end_step(**({'result': (f"{grade['open']} -> {got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it') + (': kept' if kept else ': not kept'),
                    'grade': got, 'kept': kept} if out else {}))
    ch.in_vain = frozenset(way) & {*((got if kept else grade)['open_nets'])}
    return (out, got) if kept else (board, grade)


def _on_top(ch, tool, args, tag, board, grade, nothing=lambda did: None, parent=None):
    """A last step that moves no track or via of BOARD, the board to ship: TOOL with ARGS, as the step TAG (PARENT: of that row of the plan). (whether it was kept, what it said, the board
    to ship, its grade): BOARD as it was where the step failed, laid NOTHING (why, of what it said) or its board grades worse"""
    ch.cur = board
    out, did, _ = ch.run(tool, ['{IN}', '{OUT}', *args], tag, parent=parent, hold=True)
    why = nothing(did) if out and did else None
    if not out or why:
        ch.end_step(**({'result': why} if why else {}))
        return False, did or {}, board, grade
    got = ch.grade(out, before=grade)
    said = f"{got['open']} open, {got['drc']} DRC" if got else 'a checker could not grade it'
    kept = bool(got) and (not grade or got['open'] <= grade['open'] and got['drc'] <= grade['drc'])
    ch.end_step(result=said + (': kept' if kept else ': not kept'), grade=got, kept=kept)
    return (True, did or {}, out, got) if kept else (False, did or {}, board, grade)


def pour_ground(ch, a, board, grade):
    """GROUND ON THE OTHER LAYERS (pour_last.py): on every copper layer of BOARD, the board to ship, that has none, beneath the pours there, each ground on its own
    side of the board's barriers (domains); no track, via or pour of the board changes. Above it a patch round each tab that leads heat out and lies on another
    net (tab_patches.py), and, with every pour there, more vias in the pads that lead heat or a strong supply into one (pad_vias.py). (the board to ship, its
    grade), as _on_top has them"""
    kept, did, board, grade = _on_top(ch, 'pour_last', [*_exact_args('--net', a['grounds'][:1]), '--via-size', str(a['via']), '--via-drill', str(a['drill'])], 'ground', board, grade)
    if did.get('sides'):
        ch.decide('ground', kept, '; '.join(did['sides']))
    return board, grade


def finish_ground(ch, a, board, grade, nth=''):
    """THE GROUND AS IT SHIPS (ground_finish.py): its layers tied with vias where that gains something, the run's pours of it as far off the other nets as leaves it whole, and its soldered
    pins joined by spokes; a pour of the board the run was given stays as it is. After every step that lays copper, for each of them may lie in the ground's way. (the board to ship, its
    grade), as _on_top has them, and how many links KiCad misses on it, all nets together, None where it was not asked. NTH: what the step's tag ends in, once more after a net was routed"""
    size, links = ['--via-size', str(a['via']), '--via-drill', str(a['drill'])], None
    # (a board that grades worse with a tie of its ground gets the rest without one)
    for tag, ties in ((nth, size), (nth + '_untied', [])):
        kept, did, board, grade = _on_top(ch, 'ground_finish', [*_given_args(ch), *ties], 'ground_finish' + tag, board, grade, parent='ground_finish' if tag else None,
                                          nothing=lambda did: did['left'] if not did.get('ties') else None)
        if did.get('said'):
            ch.decide('ground_finish', kept, did['said'])
        if kept or not did.get('ties'):
            break
    return board, grade, did['open'][1] if kept and did.get('open') else None


def _as_drawn(grade):
    """{'nets': {net: why, where}, 'said': [in words]} of the nets no route can join as the board of GRADE is drawn (check_connected's as_drawn)"""
    return (grade or {}).get('as_drawn') or {}


def _no_links(ch, links):
    """says why there is nothing for `join_by_kicad` to route, of the LINKS that KiCad misses"""
    _not_run(ch, 'kicad_links', 'KiCad gave no answer: none here, or its check failed' if links is None else
             'no track can join what KiCad finds unconnected, as the board is drawn' if links else 'KiCad finds nothing unconnected')


def _not_run(ch, tag, why):
    """says why the route pass TAG, one of the last steps, does not run"""
    ch.end_step()
    ch.started.add(tag)
    emit('AUTOROUTE_STEP', under(ch, {'tag': tag, 'tool': 'route', 'parent': None, 'state': 'skipped', 't': round(time.time(), 3), 'reason': why}))


def join_by_kicad(ch, a, board, grade):
    """KICAD HAS THE LAST WORD on what is joined on BOARD, the board to ship. Our grade reads a pour off a model of its fill,
    and a net can be whole there and open in KiCad: a thermal pad's ring cuts the pour in two, two pours of one rank lie over
    one another, a neck is a hair too thin. The nets KiCad's own check finds unconnected go through route.py once more, alone and
    with nothing ripped; it asks KiCad for their links and lays them.
    THOSE THE ROUTE PASSES LEFT OPEN AS WELL, where they have a way as the board lies now (Chain.ways_from, seconds to ask) and were not asked for with one before (ask_again): the steps
    after that draw lines wide and lay patches, and a pin may have a way then that it had not. (All of them asked for once more, those that every pass had given up took two to ten
    minutes: 78 such runs joined five nets.)
    Not those that no track can join as the board is drawn (`_as_drawn`): a pad on another net's, beside the board, on another board.
    With no KiCad the nets the grade names, by the grade. (the board to ship, its grade, what KiCad finds unconnected on it
    {net: links}, None where there is no KiCad): with them joined, or BOARD as it was where the step failed, KiCad finds no fewer or
    the board grades worse"""
    ch.end_step()
    links = ch.kicad_links(board)
    left = set(grade['open_nets'] if grade else ())
    nets = sorted(set(links if links is not None else left) - set(_as_drawn(grade).get('nets', ())))
    given_up = [n for n in nets if n in left]
    if given_up:
        way = ch.ways_from(board, given_up, [], finest_sizes(a))['way']
        nets = [n for n in nets if n not in left or n in way and n not in ch.in_vain]
    if not nets:
        if given_up:
            _not_run(ch, 'kicad_links', 'no net left open has a way on the board as it lies now' + ' but those asked for before' * bool(way))
        else:
            _no_links(ch, links)
        return board, grade, links
    ch.cur = board
    names, wide = [_glob(n) for n in nets], [n for n in nets if n in (a.get('power_nets') or ())]
    out, _, _ = ch.run('route', [
        '{IN}', '{OUT}', '--nets', *names, '--no-bga-zones', *_rules_args(a), '--track-width', str(a['track']),
        '--via-size', str(a['via']), '--via-drill', str(a['drill']), '--grid-step', str(later_grid(a)),
        *(['--class-track-widths'] if a.get('board_rules') else []),
        *(['--power-nets', *[_glob(n) for n in wide], '--power-nets-widths', *[f'{rail_width(a, n):g}' for n in wide]] if wide else []),
        '--max-ripup', '0', '--layers', *a['layers'],
        '--layer-costs', *[str(PLANE_FALLBACK_COST if float(c) < 0 else c) for c in a['layer_costs']]], 'kicad_links', hold=True)
    got = ch.grade(out, before=grade) if out else None
    after = ch.kicad_links(out) if got and links is not None else None
    if not out:
        ch.end_step()
        return board, grade, links
    if links is None:
        was, now = grade['open'], got and got['open']
    else:
        was, now = sum(links.values()), sum(after.values()) if after is not None else None
    kept = bool(got) and now is not None and now < was and (not grade or got['open'] <= grade['open'] and got['drc'] <= grade['drc'])
    ch.end_step(result=((f"KiCad finds {was} link(s) open on {', '.join(nets)}, then {now}; " if links is not None else '') + f"{got['open']} open, {got['drc']} DRC"
                        if got else 'a checker could not grade it') + (': kept' if kept else ': not kept'), grade=got, kept=kept)
    return (out, got, after) if kept else (board, grade, links)


def lanes_ask(board, pcb, buses):
    """The most clearance (mm) that a net class asks of the nets of BUSES, those with a pad on both ends of one, where it asks more than the board
    does of its ordinary nets (fab_tiers.asks_more); 0.0 for none. The step lays every lane at one clearance, so it is laid at that: laid at the
    chain's, a memory's lanes stood nearer than their class, each a violation, and the step was refused."""
    from list_nets import classes_that_ask_more
    on = lambda ref: {p.net_id for p in getattr(pcb.footprints.get(ref), 'pads', ()) if p.net_id}          # noqa: E731
    theirs = {pcb.nets[n].name for b in buses for n in on(b['src']) & set().union(*(on(r) for r in b['dest'].split('+')))}
    apart = classes_that_ask_more(board, {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1})
    return max((r['clearance'] for r in apart.values() if theirs & set(r['nets'])), default=0.0)


def bus_clearance(board, pcb, clearance, board_rules, parts):
    """(the clearance the bus step routes at, why) -- the chain's CLEARANCE,
    a ceiling the net classes are clamped to in the project the step ships;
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
    REGIONS: a rail poured as a region of a layer, shared_rails) is a local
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


def _board_rule_sizes(rules, floor, n_layers=4):
    """The sizes a --board-rules run routes at: the board's Default net class
    (clearance, track width, via, diff-pair gap and width), each held at what
    KiCad grades the board at, as --escalation board holds its steps
    (fab_tiers.own_rule_floors: Board Setup's minimums, KiCad's factory value
    where the project leaves one out), the via grown to the minimum annular
    ring. A size the class does not declare falls back to the fab-floor one in
    `floor`, held the same way. -> dict(clearance, track, via, drill, pair_gap,
    pair_width)."""
    from fab_tiers import (graded_board_floors, graded_default_clearance, own_rule_floor,
                           own_rule_floors, resolve_via_pair)
    d = (rules.get('classes') or {}).get('Default') or {}
    c = rules.get('constraints') or {}
    floors = own_rule_floors(graded_board_floors(c), graded_default_clearance(
        c.get('min_clearance'), d.get('clearance')), d.get('diff_pair_gap'))

    def held(name, declared, fallback):
        return max(float(declared or fallback), own_rule_floor(name, floors) or 0.0)
    pair = resolve_via_pair(float(d.get('via_diameter') or floor['via']), float(d.get('via_drill') or floor['drill']),
                            n_layers, own=floors)
    return {k: _num(v) for k, v in dict(
        clearance=held('clearance', d.get('clearance'), floor['clearance']),
        track=held('track_width', d.get('track_width'), floor['track']), via=pair.size, drill=pair.drill,
        pair_gap=held('diff_pair_gap', d.get('diff_pair_gap'), floor['pair_gap']),
        pair_width=held('track_width', d.get('diff_pair_width'), floor['pair_width'])).items()}


def custom_rule_floors(board, pcb, layers, signal_layers=None):
    """What the board's own rules file (its sibling .kicad_dru) holds every
    copper the chain lays to: {'track': (mm, rule) -- the narrowest track_width
    minimum a custom rule sets for a net of two or more pads on a layer the
    signals take (SIGNAL_LAYERS; None: every one of LAYERS, the copper layers;
    design_rules.DesignRules, KiCad's precedence), when such a rule binds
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
        taken = [per_layer[l] for l in layers if signal_layers is None or l in signal_layers]
        if taken and all(taken):
            out['track'] = min(taken)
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


def _signal_layers(pcb):
    """The copper layers `analyze` leaves to the signals: all but the inner
    planes of a board of four layers or more that has a ground."""
    from list_nets import net_roles
    layers, roles = list(pcb.board_info.copper_layers), net_roles(pcb)
    planes = plane_layers(len(layers)) if len(layers) >= 4 and any(
        roles.get(n.name, (None,))[0] == 'ground' and len(n.pads) >= 3 for n in pcb.nets.values()) else ()
    return [l for i, l in enumerate(layers) if i not in planes]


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
                                           via=0.0, drill=0.0, pair_gap=gap, pair_width=width), n_layers)
        gap, width = br['pair_gap'], br['pair_width']
    up = _raise_to_rules(dict(pair_gap=gap, pair_width=width),
                         custom_rule_floors(board, pcb, list(pcb.board_info.copper_layers), _signal_layers(pcb)))
    return up['pair_width'], up['pair_gap']


def second_grounds(pcb, grounds, n_layers):
    """The GROUNDS [(name, pads)] of PCB beside the first that get their part of its layers: an analog or a power ground beside the circuit's, the ground of an
    isolated side, of a second board in the file. Those with as many pads as designers pour a supply from (poured_supplies; on two layers, for which that has
    no number, as on four). Not a ground with no other net beside it, a mounting hole's: designers pour the first one up to it"""
    from domains import domains
    from poured_supplies import pour_bar
    bar = pour_bar(max(n_layers, 4))
    more = [g for g, pads in grounds[1:] if pads >= bar]
    ids = {n.name: i for i, n in pcb.nets.items()}
    sides = domains(pcb) if more else None
    return [g for g in more if ids[g] in sides.at]


def analyze(board, finish=False, plane_cost=PLANE_LAYER_COST, board_rules=False,
            floor_first=False, keep_placement=False, bus_step=None, lengths=True):
    """The board read for the chain. BUS_STEP (None: routing_defaults.BUS_STEP,
    the --bus-step default) asks the bus step for the board's buses (step 2a);
    off, the analysis carries no bus record and the plan no bus step. LENGTHS
    asks for the groups of nets and the pairs the last step 'lengths' is to match,
    and where there are none the analysis and the plan have no word of it either."""
    if bus_step is None:
        bus_step = routing_defaults.BUS_STEP
    from kicad_parser import parse_kicad_pcb, pour_zones
    from pour_last import before
    from power_paths import recorded_widths
    from list_nets import (read_design_rules, effective_floors, wide_class_nets,
                           find_differential_pairs, net_roles, power_name_kind, NetSigns,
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
        # floor. The class says what the board is drawn with, the Board Setup
        # minimums what is still allowed: a part whose pins stand closer than
        # a class via leaves room for is escaped again, and while nets stay
        # open the route step runs again, at the least track and via, at the
        # same clearance.
        least = _board_rule_sizes(dict(rules, classes={'Default': {k: v for k, v in (
            (rules.get('classes') or {}).get('Default') or {}).items() if k == 'clearance'}}),
            dict(clearance=clearance, track=track, via=fine_via, drill=fine_drill, pair_gap=pair_gap,
                 pair_width=pair_width), n_layers)
        br = _board_rule_sizes(rules, dict(clearance=clearance, track=track,
                                           via=via, drill=drill, pair_gap=pair_gap,
                                           pair_width=pair_width), n_layers)
        clearance, track, via, drill = br['clearance'], br['track'], br['via'], br['drill']
        fine_via, fine_drill = via, drill
        pair_gap, pair_width = br['pair_gap'], br['pair_width']
        rungs = [dict(name='board', clearance=clearance, track=track)]
        small = least['via'] < via and least['drill'] <= drill
        if small or least['track'] < track:
            rungs.append(dict(name='least', clearance=clearance, track=min(least['track'], track),
                              via=least['via'] if small else via, drill=least['drill'] if small else drill))

    pairs = []
    for pr in find_differential_pairs(pcb) or []:
        p, n = (pr[0], pr[1]) if isinstance(pr, (tuple, list)) else (pr.p, pr.n)
        pairs += [getattr(p, 'name', p), getattr(n, 'name', n)]
    # (the pair step is given the pairs above, so it never sees these)
    from board_pairs import board_pairs
    for q in board_pairs(pcb).none if not finish else ():
        print(f"AUTOROUTE: {q.p} and {q.n} are no pair, for all their names: {q.why}. Each is routed as a single line", flush=True)

    # What each net is, by the one rule every step asks (list_nets.net_roles).
    # No reference is a power net: it carries no current, and designers draw
    # it as wide as a signal.
    signs = NetSigns(pcb)
    roles = net_roles(pcb, signs)
    real = lambda t: (t[1] >= 3 or t[0] in signs.carried) and not t[0].lower().startswith('unconnected-')
    if signs.unsure:
        unsure = sorted(signs.unsure.items())
        print(f"AUTOROUTE: {len(unsure)} net(s) that may feed a supply and may be a signal stay at a signal's width: "
              + '; '.join(f'{n} ({why})' for n, why in unsure[:4]) + (' ..' if len(unsure) > 4 else ''), flush=True)
    # ties by name, never by board file order (#1755)
    gnd, supplies = (
        sorted(filter(real, ((n.name, len(n.pads)) for n in pcb.nets.values()
                             if roles.get(n.name, (None,))[0] == role)),
               key=power_net_order) for role in ('ground', 'supply'))
    # The rail poured BEFORE the routing is one the board file declares, by its
    # name or by power pins on two parts; a supply only its parts tell gets its
    # pour on the finished board (supply_blocks).
    declared = {n.name for n in pcb.nets.values() if n.name
                and (power_name_kind(n.name) == 'vcc' or len(power_pin_parts(n)) >= 2)}
    rails = [t for t in supplies if t[0] in declared]
    census = fanout_census(pcb)
    planes = []                         # [(net, layer)]
    regions = []                        # the rails poured as regions of the rail layer
    if gnd:
        if n_layers >= 4:
            at = plane_layers(n_layers)
            nets = [gnd[0][0]] * len(at)
            if rails and rails[0][1] >= RAIL_PLANE_PADS and len(nets) > 1:
                nets[1] = rails[0][0]
                regions = shared_rails(pcb, rails[1:], census)
            planes = [(n, layers[i]) for n, i in zip(nets, at)]
            planes += [(n, layers[at[1]]) for n in regions]
        else:
            planes.append((gnd[0][0], layers[-1]))
        planes += [(g, l) for g in second_grounds(pcb, gnd, n_layers) for n, l in planes if n == gnd[0][0]]
    # route_planes takes EXACT names: a name argparse cannot carry stays a
    # power net (passed as a pattern) instead of a plane, but where it is the
    # one name passed ('--nets=-BATT').
    planes = [(n, l) for n, l in planes if _exact_ok(n) or len(planes) == 1]
    regions = [(n, l) for n, l in planes if n in regions]
    keep = kept_pours(planes, [z for z in pour_zones(pcb.zones)
                               if not z.in_footprint and z.net_name],
                      _board_area(pcb.board_info), regions=regions)
    plane_nets = list(dict.fromkeys(n for n, _ in planes))
    power_nets = plane_nets + [n for n, _ in supplies if n not in plane_nets]
    power_nets += [n for n, _ in gnd if n not in power_nets]

    if finish:
        # The board's own pours: their nets are power nets, and an INNER
        # layer carrying one is a plane the signals should keep off. Teardrops
        # are zones too, but routing output on a signal net, not a pour; and
        # what an earlier --finish poured last was no plane to its last steps.
        zones = [z for z in pour_zones(before(pcb.zones)) if not z.in_footprint and z.net_name]
        planes = sorted({(z.net_name, z.layer) for z in zones})
        plane_nets = sorted({n for n, _ in planes})
        power_nets = plane_nets + [n for n, _ in supplies if n not in plane_nets]
        power_nets += [n for n, _ in gnd if n not in power_nets]
    # (no power nets of the route steps: a search that knows such a net is wide does not know that it has to be short, and
    # leads it round other pads to keep it so)
    switch_nodes, coil_outputs = ([n for n in nets if n not in power_nets] for nets in switch_node_nets(pcb))
    solid = {l for _, l in planes if l not in (layers[0], layers[-1])}
    if n_layers == 2:
        layer_costs = [1.0, 1.5]
    else:
        layer_costs = [plane_cost if l in solid else 1.0 for l in layers]
    # the inner layers whose pours are supplies' alone (route_rungs)
    grounded = {l for n, l in planes if n in {g for g, _ in gnd}}
    supply_layers = [l for l in layers if l in solid - grounded]

    # The board's own rules file binds every copper the chain lays: every size
    # rung -- the first, which every step starts at, and the narrower ones it
    # descends to -- the via, the fine via and a pair's sizes meet what its
    # custom rules hold all the nets to. A rung held to the one above it goes.
    rule_floors = custom_rule_floors(board, pcb, layers, [l for l, c in zip(layers, layer_costs) if float(c) >= 0])
    up = _raise_to_rules(dict(clearance=clearance, track=track, via=via, drill=drill,
                              pair_gap=pair_gap, pair_width=pair_width), rule_floors)
    held = []
    def sizes(r):
        return {x: r[x] for x in ('clearance', 'track', 'via', 'drill') if x in r}
    for k, r in enumerate(rungs):
        nr = dict(r, **_raise_to_rules(sizes(r), rule_floors))
        if not k and sizes(nr) != sizes(r):
            nr['name'] = 'rules'
        if not held or sizes(nr) != sizes(held[-1]):
            held.append(nr)
    rungs = held
    fv = _raise_to_rules(dict(via=fine_via, drill=fine_drill), rule_floors)
    fine_via, fine_drill = fv['via'], fv['drill']
    clearance, track, via, drill = up['clearance'], up['track'], up['via'], up['drill']
    pair_gap, pair_width = up['pair_gap'], up['pair_width']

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
    if lengths:
        from match_lengths import groups_on, pairs_on
        groups, twos = [g for wave in groups_on(pcb, board) for g in wave], pairs_on(pcb, board)
        if groups:
            extra['lengths'] = [{'name': g.name, 'nets': len(g.nets), 'declared': g.declared, 'told': g.told} for g in groups]
        if twos:
            extra['equal_pairs'] = [{'name': q.name(pcb), 'why': q.why, 'asked': q.asked} for q in twos]
    by_bus = False
    if not finish and bus_step:
        bus = bus_census(board, pcb, census, clearance, track, via, drill,
                         fine_via, fine_drill, rungs[-1], keep_placement=keep_placement,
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
    # The chain routes through ball arrays too, those the bus step serves and
    # every other it fans out: the channels between their escape vias want a
    # line of the grid (channel_rooms), and so do the ways straight out of pins
    # with less room beside them than the grid's step (pin_ways). Each part is
    # shifted onto the grid by itself, by half a step at the most, before
    # anything is laid: on the coarse grid where that serves every fine-pitch
    # part and every array, else on the fine one
    may = not keep_placement
    arrays = {} if finish else channel_rooms(pcb, field_vias(extra['bus']['arrays'] if by_bus else [],
                                                             extra['bus']['via'] if by_bus else None, parts, via, fine_via), track, clearance)
    ways = [] if finish else pin_ways(pcb, track, clearance, rungs[-1]['track'])
    if not fine_parts or finish:
        moves, fine_why = {}, ''
    else:
        moves, fine_why = lattice_plan(pcb, fine_parts, GRID_COARSE, may, ways)
    fine = {ref for ref, _t in fine_parts}
    more, held = room_moves(pcb, arrays, [q for q in ways if q[0] not in fine], GRID_COARSE, may)
    if moves is not None and held:
        moves, fine_why = None, '; '.join(f"the channels of {ref} are off the {GRID_COARSE:g} mm grid and {why}" for ref, why in held.items())
    shifts = {**more, **moves} if moves is not None else room_moves(pcb, arrays, ways, GRID_FINE, may)[0]
    along = beneath(pcb, shifts, {ref for ref, t, _p in parts if t == 'bga'})
    shifts = {**shifts, **{q: list(shifts[ref]) for q, ref in along.items()}}

    def posed(mv):
        """MV ({ref: [dx, dy]}) with each part's pose: {ref: [dx, dy, x, y, rot]}"""
        return {ref: d + [pcb.footprints[ref].x, pcb.footprints[ref].y, pcb.footprints[ref].rotation]
                for ref, d in (mv or {}).items()}
    grid = GRID_FINE if moves is None else GRID_COARSE
    # (0.25 mm at 0.2 mm of clearance is a track every 0.45 mm on the fine grid
    # and every 0.5 on the coarse one. The first pass, with every net to route,
    # takes the coarse one all the same, in a fraction of the time; what it
    # leaves open has the fine one, for the tenth may be what it lacked)
    apart, apart_ = (math.ceil((track + clearance) / g - 1e-6) * g for g in (GRID_COARSE, GRID_FINE))
    if grid == GRID_COARSE and apart > apart_ + 1e-9:
        extra['later_grid'] = GRID_FINE
    lattice_parts = [ref for ref, _t in fine_parts] if moves is not None else []
    n_nets = sum(1 for n in pcb.nets.values() if n.name and len(n.pads) >= 2)
    congested = n_nets > CONGESTED_NETS or any(t == 'bga' and p <= 0.8 for _, t, p in parts)
    if not finish and n_nets > MANY_NETS:
        extra['first_grid'] = GRID_COARSE

    # Every net the chain names by pattern, with the pattern that selects it
    # alone on this board. A net no pattern isolates is left out of the
    # lists that name it (a diff pair goes as a pair) and reported.
    names = sorted({n.name for n in pcb.nets.values() if n.name})
    # (a net its class asks to be wide, below: under --board-rules every one is as wide as its class, a pair has a width of its own)
    by_class = {} if board_rules else {n: q for n, q in sorted(wide_class_nets(pcb, board).items())
                                       if n not in {*power_nets, *pairs, *switch_nodes, *coil_outputs}}
    # THE OUTPUTS OF POWER STAGES, a motor's, a heater's, a relay's contacts, and what the recorded power analysis traced a current
    # through: no supplies, and routed as wide as one
    outputs = {n: why for n, why in {**dict.fromkeys(recorded_widths(pcb, board), 'its current is on record'), **signs.outputs}.items()
               if n not in {*power_nets, *pairs, *switch_nodes, *coil_outputs, *by_class, *(n for n, r in roles.items() if r[0] == 'ground')}}
    globs, unnamed = {}, []
    for n in dict.fromkeys(plane_nets + power_nets + pairs + switch_nodes + coil_outputs + [*by_class] + [*outputs]):
        g = _glob(n)
        if _selects_exactly(g, n, names):
            globs[n] = g
        else:
            unnamed.append(n)
    if unnamed:
        print(f"AUTOROUTE: no pattern selects only {', '.join(unnamed)} on this "
              f"board; left out of the power, exclusion and pair lists", flush=True)
    power_nets = [n for n in power_nets if n in globs]
    switch_nodes, coil_outputs = ([n for n in nets if n in globs] for nets in (switch_nodes, coil_outputs))
    # the width each route step asks of a power net: what the board asks of it
    widths = rail_widths(pcb, power_nets + switch_nodes + coil_outputs, board)
    if power_nets:
        # (#2222: the steps say it in their logs, the chain on its own console)
        from plane_resistance import warn_assumed_inner_copper
        warn_assumed_inner_copper(pcb, layers)
    # (#1936: and the nets the board sizes by a tuning profile, which every step
    # draws so whatever width the chain gives it)
    from tuning_profiles import names_a_profile
    profiled = set()
    if names_a_profile(board):
        from collections import Counter
        from design_rules import DesignRules
        with contextlib.redirect_stdout(sys.stderr):
            dr = DesignRules.from_project(pcb, board)
        profiled = {i for i, n in pcb.nets.items() if i and len(n.pads) > 1 and dr.profile_widths(i, layers)}
        by = Counter(dr.tuning_profile(i).name for i in profiled)
        if by:
            print(f"AUTOROUTE: {sum(by.values())} net(s) follow a tuning profile of the project "
                  f"({', '.join(f'{k}: {v}' for k, v in sorted(by.items()))}): each step draws "
                  f"them at its widths and pair gaps", flush=True)
    pairs = [n for i in range(0, len(pairs) - 1, 2) for n in pairs[i:i + 2]
             if pairs[i] in globs and pairs[i + 1] in globs]
    # A NET ITS CLASS ASKS TO BE WIDE is routed as wide as that says, as a rail is at its own width: narrower where there is no
    # room, and drawn up to it at the end. (Not one whose width is its impedance: by a tuning profile, or on record; nor the line of
    # an antenna, which the route step gives its class's width by itself, and that up to its pads)
    from crystals_and_antennas import antenna_lines, told
    from lines_first import with_no_fanout
    from protected_nets import pro_path_for_board, read_impedance_specs
    ohms = {*(pcb.nets[i].name for i in profiled), *read_impedance_specs(pro_path_for_board(board)), *antenna_lines(pcb)}
    by_class, outputs = ({n: q for n, q in nets.items() if n in globs and n not in ohms} for nets in (by_class, outputs))
    if by_class:
        from collections import Counter
        said = Counter(by_class.values())
        print(f"AUTOROUTE: {len(by_class)} net(s) of a net class wider than the Default class are routed at its width: "
              + ', '.join(f'{c} {w:g} mm ({k})' for (c, w), k in sorted(said.items())), flush=True)
        power_nets += [*by_class]
        widths.update({n: w for n, (_c, w) in by_class.items()})
    power_nets += [*outputs]
    widths.update(rail_widths(pcb, [*outputs], board))
    # THE LINE IN FRONT OF A SUPPLY, AND A LOAD'S, IS PLANNED HALF AS WIDE AS ITS PADS TAKE (line_widths), where the board asks no
    # width of it: the plan of all nets keeps that room from the signals and necks where it must. They are few and lie at the
    # rim; the other half, and all of the rails', is what room is left at the end
    from rail_widths import line_widths
    lines = [n for n in sorted(signs.lines) if n in widths]
    said = rail_width_sources(pcb, lines, board)
    widths.update({n: max(widths[n], w) for n, w in line_widths(pcb, [n for n in lines if n not in said], board).items()})
    # (what the passes after the first sizes ask, supplies_give_way: a net that nothing makes wide but RAIL_WIDTH is then as wide as they draw any)
    said = rail_width_sources(pcb, [*widths], board)
    narrow = {n: rungs[-1]['track'] if w == RAIL_WIDTH and n not in said else w for n, w in widths.items()}
    # (what is told by the circuit alone, where no agent has put it on record)
    guessed = {**({} if 'supply_line' in signs.recorded else {**signs.sources, **signs.feeds}), **({} if 'power_output' in signs.recorded else signs.outputs)}
    guessed = sorted((n, why) for n, why in guessed.items() if n in power_nets)
    if guessed:
        print(f"AUTOROUTE: {len(guessed)} net(s) carry a supply's or a load's current by what stands on them, nothing on record: "
              + '; '.join(f'{n} ({why})' for n, why in guessed[:4]) + (' ..' if len(guessed) > 4 else ''), flush=True)
    for line in told(pcb):
        print(f'AUTOROUTE: {line}', flush=True)
    # (only a pair is laid before the route step, which holds the ground of such a line first of all by itself: held_first)
    lines = with_no_fanout(pcb, [ref for ref, _t, _p in parts]) if pairs and not finish else {}
    lines = {ref: nets for ref, nets in lines.items() if all(_selects_exactly(_glob(n), n, names) for n in nets)}

    # A NET CLASS THAT ASKS MORE CLEARANCE THAN THE ORDINARY NETS KEEPS IT, as every step reads it (fab_tiers.asks_more), and only what
    # does not close so is routed without it at last (route_rungs' `classes`)
    from list_nets import classes_that_ask_more
    apart = {} if board_rules else {c: r for c, r in classes_that_ask_more(
        board, {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1}).items() if r['clearance'] > clearance + 1e-9}
    if apart:
        print("AUTOROUTE: net classes that ask more clearance than the board's ordinary nets keep it: "
              + ', '.join(f"{c} {r['clearance']:g} mm ({len(r['nets'])} net(s))" for c, r in apart.items()), flush=True)
    # ...and a net at a high voltage of which the board's classes do not say so gets one, in the chain's own project (main)
    import high_voltage
    volts, unsaid = ({}, []) if board_rules else high_voltage.classes(pcb, board, clearance)
    for line in high_voltage.said(volts, unsaid):
        print('AUTOROUTE: ' + line, flush=True)
    apart.update({c: {'clearance': r['clearance'], 'nets': r['nets']} for c, r in volts.items()})
    return dict(layers=layers, clearance=clearance, track=track, via=via, classes_apart=apart, high_voltage=volts,
                drill=drill, fine_via=fine_via, fine_drill=fine_drill,
                pair_gap=pair_gap, pair_width=pair_width, board_rules=bool(board_rules),
                floor_first=bool(floor_first), bus_step=bool(bus_step), size_rungs=rungs,
                planes=planes, kept_pours=[] if finish else keep,
                regions=[] if finish else regions,
                plane_nets=plane_nets, power_nets=power_nets, power_widths=widths, power_narrow=narrow, class_nets={n: c for n, (c, _w) in by_class.items()}, outputs=outputs,
                switch_nodes=switch_nodes, coil_outputs=coil_outputs, layer_costs=layer_costs, supply_layers=supply_layers,
                parts=parts, grid=grid,
                # the fine-pitch parts whose fanout must end every escape on
                # the grid for the board to route there, the moves that put
                # their pins on it ({ref: [dx, dy, x, y, rot]}), and why a
                # board routes on the fine grid from the start
                lattice_parts=lattice_parts,
                moves=posed(shifts), along=along,
                fine_why=fine_why,
                congested=congested, n_nets=n_nets, pair_nets=pairs, lines=lines,
                globs=globs,
                # a .kicad_dru rule keeping groups of nets apart: each route
                # pass routes them in these steps, in this order ([] = one call)
                route_groups=route_group_steps(pcb, board),
                # Why, for a reader (AUTOROUTE_PLAN, the plugin's tab): where
                # the rules came from, why each part is fanned out or not,
                # the grounds, and each supply with what tells it.
                rules_source=(os.path.basename(rules['source']) if rules.get('source')
                              else None),
                # the floors the board's .kicad_dru holds every net to, which
                # the sizes above were raised to (custom_rule_floors)
                custom_floors={k: list(v) for k, v in rule_floors.items()
                               if k in ('track', 'clearance', 'fanout_track')},
                fanout_why=fanout_why, not_fanned=not_fanned,
                grounds=[n for n, _ in gnd], supplies={n: roles[n][1] for n, _ in supplies},
                unselectable=unnamed, **extra)


# --------------------------------------------------------------------------
# Running steps


#: Prints the nets check_connected leaves incomplete (unrouted or broken),
#: one JSON list on its own line; run in a child so its output and state stay
#: out of this process.
_CONN_PROBE = (
    "import contextlib, io, json, sys\n"
    "sys.path.insert(0, sys.argv[1])\n"
    "from check_connected import as_drawn_said, run_connectivity_check\n"
    "drawn = {}\n"
    "with contextlib.redirect_stdout(io.StringIO()):\n"
    "    issues = run_connectivity_check(sys.argv[2], quiet=True, as_drawn=drawn)\n"
    "print('AUTOROUTE_OPEN: ' + json.dumps(sorted({i['net_name'] for i in issues"
    " if i.get('net_name')})))\n"
    "print('AUTOROUTE_JOINS: %d' % sum(max(1, (i.get('num_components') or 2) - 1) for i in issues"
    " if i.get('net_name')))\n"
    "print('AUTOROUTE_UNJUDGED: ' + json.dumps({i['net_name']: ', '.join(sorted({'%s (%s)' % tuple(p) for p in i['unread_pours']}))"
    " for i in issues if i.get('unjudged_pads')}))\n"
    "print('AUTOROUTE_AS_DRAWN: ' + json.dumps({'nets': drawn, 'said': as_drawn_said(drawn)}))\n")


#: Prints what KiCad's own check finds unconnected on a board (kicad_oracle.links_on_the_board), {net: links} as one JSON
#: object on its own line, null where no KiCad could say; run in a child for the same reason.
_KICAD_PROBE = (
    "import contextlib, io, json, sys\n"
    "sys.path.insert(0, sys.argv[1])\n"
    "from kicad_oracle import links_on_the_board\n"
    "with contextlib.redirect_stdout(io.StringIO()):\n"
    "    out = links_on_the_board(sys.argv[2])\n"
    "print('AUTOROUTE_KICAD_LINKS: ' + json.dumps(out))\n")


#: Prints the answer of ways_on.no_way, {net: why no order of routing closes it}, or of its ways_from, one JSON object
#: on its own line; run in a child for the same reason.
_WAY_PROBE = (
    "import contextlib, io, json, os, sys\n"
    "sys.path[:0] = [sys.argv[1], os.path.join(os.path.dirname(sys.argv[1]), 'rust_router')]\n"
    "import ways_on\n"
    "with contextlib.redirect_stdout(io.StringIO()):\n"
    "    out = getattr(ways_on, sys.argv[2])(sys.argv[3], *json.loads(sys.argv[4]), **json.loads(sys.argv[5]))\n"
    "print('AUTOROUTE_WAYS: ' + json.dumps(out))\n")


def of_the_shipped(board, a, given, timing=(), given_up=()):
    """What the board the run ships says of itself, for the last lines: {'odd_angle_tracks': how many of its tracks run at
    no multiple of 45 degrees, however short, those of the board GIVEN to the run left out;
    'thin_supplies': its supplies with no pour, and the nets their class asks to be wide, in tracks narrower than asked of
    them (rail_widths.thin_supplies);
    'narrow_feeds': its radio lines in tracks narrower than their ohms ask (crystals_and_antennas.narrow_feeds);
    'fine_vias': [{'net', 'at', 'size', 'drill'}], its vias, those of GIVEN left out, with a hole finer than the finest a fab's standard class
    drills, where the run was not asked for such ones (grow_vias.fine_vias);
    'memory', where it has a DDR: {'good': whether each byte runs on one layer with its strobe and every net arrives in time,
    'said': that in words, 'groups': net by net} (memory_report);
    'given_up', where pairs were (GIVEN_UP, [(P, N)]: route_passes, unpaired): [{'pair': [P, N], 'mm', 'side_by_side_mm'}]}.
    TIMING: memory_timing's, before and after the lengths were matched"""
    from crystals_and_antennas import narrow_feeds
    from geometry_utils import odd_angle_tracks
    from grow_vias import fine_vias
    from kicad_parser import parse_kicad_pcb
    from memory_report import read, verdict
    from net_queries import diff_pair_coupling
    from rail_widths import thin_supplies
    with contextlib.redirect_stdout(io.StringIO()):
        pcb, before = parse_kicad_pcb(board), parse_kicad_pcb(given)
        ids = {n.name: i for i, n in pcb.nets.items()}
        rows = [(p, diff_pair_coupling(pcb, ids[p[0]], ids[p[1]])) for p in given_up if p[0] in ids and p[1] in ids]
        groups = read(pcb, board, before={t['group']: t['farthest_ps'][0] for t in timing or ()})
        good, said = verdict(groups)
        return {'odd_angle_tracks': len(odd_angle_tracks(pcb, 0.0, before=before)),
                'thin_supplies': thin_supplies(pcb, lambda name: rail_width(a, name), board, {*(a.get('class_nets') or ()), *(a.get('outputs') or ())}), 'narrow_feeds': narrow_feeds(pcb),
                'fine_vias': fine_vias(pcb, before, a.get('drill')),
                **({'memory': {'good': good, 'said': said, 'groups': groups}} if groups else {}),
                **({'given_up': [{'pair': list(p), 'mm': round(max(c['length_p_mm'], c['length_n_mm']), 1),
                                  'side_by_side_mm': round(c['coupled_mm'], 1)} for p, c in rows]} if rows else {})}


def given_up_said(rows):
    """[a line for each pair that was given up whole (of_the_shipped's 'given_up')]"""
    return [f"the differential pair {' / '.join(r['pair'])} stood in the way of a net that would have stayed open: it was taken up and its two "
            f"nets were laid anew as single tracks, {r['side_by_side_mm']:g} of {r['mm']:g} mm side by side" for r in rows]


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
    # ...and takes the last look at the tracks, once, for the whole board
    # (pull_straight). It says to route.py what --defer-audits says to a route
    # step of a chain run by hand: a later step does what is done once at the end.
    env['KICAD_CHAIN_STEP'] = '1'
    from kicad_exact_fill import python_for_the_steps
    env.update(python_for_the_steps())
    return env


def emit(token, payload):
    """One machine-readable line: TOKEN, a colon, PAYLOAD as JSON."""
    print(f"{token}: " + json.dumps(payload, sort_keys=True, default=str), flush=True)


def under(ch, ev):
    """An event EV of chain CH as its readers get it: a second chain's steps (`Chain.under`, the row they stand under) carry its name before their
    own, so that none is taken for the step of the first one that is called alike"""
    row = getattr(ch, 'under', None)
    if not row:
        return ev
    ev = dict(ev, tag=f"{row}:{ev['tag']}")
    return dict(ev, parent=f"{row}:{ev['parent']}" if ev['parent'] else row) if 'parent' in ev else ev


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
                          r'violations(?: \(\d+ freed by via-nudge\))?; (\d+) unresolved', re.M)
#: ...and the caps it could not keep near the supply pin they serve
_DECAP_FAR = re.compile(r'^  Farther than .*? from the supply pin it serves.*?: (.*)$', re.M)


def _tail(text, n=ERROR_TAIL_LINES):
    lines = [ln for ln in (text or '').splitlines() if ln.strip()]
    return lines[-n:]


#: The lines of a step's log that are its echo of the run (cli_banner.py) or a program's, not what it has to say.
_NOT_SAID = ('CMD:', 'EXIT=', 'ENV KNOBS:', 'Wall time:', 'JSON_', 'PROJECT_WRITES_JSON:')


def last_word(text):
    """The line of a step's log TEXT that says why it ended: the last that names an error, else the last that says anything"""
    lines = [ln.strip() for ln in (text or '').splitlines() if ln.strip() and not ln.strip().startswith(_NOT_SAID)]
    return next((ln for ln in reversed(lines) if re.search(r'\b(\w+(Error|Exception)|ERROR|Error)\b', ln)), lines[-1] if lines else 'nothing in its log')


def failed_steps(steps):
    """{tag: why} of the STEPS of a chain that ended with an error, so that the board which ships has nothing of them. Not one whose like was
    done after it (the next rung of a fan-out), nor a move of parts place_pose found worse for the board (its exit code 4): that is an answer,
    and the chain goes by it ('align')"""
    out = {}
    for k, s in enumerate(steps):
        root = s.get('parent') or s['tag']
        if not (s.get('ok', True) or s['tool'] == 'pose' and s['rc'] == 4
                or any(o.get('ok', True) and not o.get('rc') and root in (o['tag'], o.get('parent')) for o in steps[k + 1:])):
            out.setdefault(root, s.get('why') or f"exit code {s['rc']}")
    return out


def said_of_failed(failed):
    """The closing line of FAILED (failed_steps); '' for none"""
    return (f"{len(failed)} step(s) ended with an error, and the board has nothing of them: "
            + '; '.join(f'{tag} ({why})' for tag, why in failed.items())) if failed else ''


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
    """{lanes, vias, copper, connected, open, drc} from a bus's BUS grade
    line (`BUS U1->U2 ... lanes=34/34 ... open=0 | on the board: vias=..
    copper=..mm connected=1 drc=0 ...`): the lanes laid, the bus's
    own nets left open, and the rest as graded on the board the step handed on."""
    if not line:
        return {}
    head, _, board = line.partition('| on the board:')
    got = dict(re.findall(r'(\w+)=(\S+)', head))
    got.update(re.findall(r'(\w+)=(\S+)', board))
    return {k: got[k] for k in ('lanes', 'vias', 'copper', 'connected', 'open', 'drc') if k in got}


def bus_walled(summary):
    """['PART.PAD'] the bus step leaves walled in, from its SUMMARY: each group of buses is graded for them on the board
    its buses make together (route_bus.walled_grade), so the group's own summary names them and no bus's line does"""
    out = set()
    for f in {b.get('group') for b in (summary or {}).get('buses') or ()} - {None}:
        try:
            with open(f, encoding='utf-8') as fh:
                out.update((((json.load(fh).get('grade') or {}).get('walled')) or {}).get('walled') or ())
        except (OSError, ValueError):
            pass                        # (its folder is gone: nothing to say)
    return sorted(map(str, out))


def _had_their_way(d):
    """What to say after a fanout's count of escaped nets D of those it laid
    nothing for: their pins had their way on the board already."""
    n = int(d.get('had_their_way') or 0)
    return f" ({n} of them had their way already)" if n else ''


#: what route_bus says of each start of its ends' search that fell over (lattice_group's `START .. ENDED BY AN ERROR`): the error's own words
_START_FELL_OVER = re.compile(r'^\s*group ends: START \d+ .*?ENDED BY AN ERROR \([^)]*\), the best of the others is taken: (.*?)(?: -- \S+/\d+\.log)?$', re.M)


def step_summary(kind, text, summary, summary_min):
    """(summary dict, one-line result) for a finished step of tool KIND, from
    its log TEXT and the JSON_SUMMARY / JSON_SUMMARY_MIN it printed: the
    numbers a reader needs to judge the step, not the whole summary."""
    s = summary or {}
    if kind in ('bga', 'qfn'):
        d = {k: s[k] for k in ('requested', 'escaped', 'had_their_way', 'failed',
                               'escape_method', 'via_size', 'via_drill') if k in s}
        d['grazes'] = rung_grazes(s)
        d['unescaped_nets'] = len(s.get('unescaped_nets') or ())
        if not s:
            return d, 'no fanout summary printed'
        return d, (f"escaped {d.get('escaped', 0)}/{d.get('requested', 0)}{_had_their_way(d)}, "
                   f"{d.get('failed', 0)} dropped, {d['grazes']} graze(s)")
    if kind == 'bus':
        buses = [dict(bus=f"{b.get('src')}->{b.get('dest')}", exit=b.get('exit'),
                      **bus_grade_fields(b.get('grade')))
                 for b in s.get('buses') or ()]
        d = {'exit': s.get('exit'), 'buses': buses}
        # (a start of the ends' search that fell over: the best of the others is laid, or nothing where all did, and the step ends well either way)
        fell = _START_FELL_OVER.findall(text or '')
        d['starts_fell_over'] = len(fell)
        fell = f"; {len(fell)} START(S) ENDED BY AN ERROR: {fell[0].strip()}" if fell else ''
        if not s:
            return d, 'no bus summary written' + fell
        if not buses:
            return d, 'no bus routed: the board handed on as it came' + fell
        walled = bus_walled(s)
        d['walled'] = walled
        return d, (f"{sum(b['exit'] == 0 for b in buses)}/{len(buses)} bus(es) handed on "
                   f"routed, " + ', '.join(f"{b['bus']} lanes {b.get('lanes', '?')}"
                                           for b in buses)
                   + (f", {len(walled)} ball(s) walled in: {', '.join(walled[:6])}{', ..' if len(walled) > 6 else ''}"
                      if walled else '') + fell)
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
        # (place_pose writes no placement worse than it was given; 'legal' says whether the whole of it is clean)
        return d, (f"moved {', '.join(refs) or 'nothing'}"
                   + {True: ', the placement clean', False: ', the placement no worse than it was'}.get(d['legal'], ''))
    if kind == 'decap':
        m = _DECAP_MOVED.search(text or '')
        if not m:
            if 'No caps moved' in (text or ''):
                # its early exit: no fanout via on the board to clear caps off
                return {'moved': 0}, 'moved 0 caps: no fanout via to clear them off'
            return {}, 'no summary line'
        d = dict(zip(('moved', 'resolved', 'initial', 'unresolved'),
                     map(int, m.groups())))
        far = _DECAP_FAR.search(text or '')
        return d, (f"moved {d['moved']} cap(s), resolved {d['resolved']}/"
                   f"{d['initial']}, {d['unresolved']} unresolved"
                   + (f"; far from their supply pins: {far[1]}" if far else ''))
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
    if kind == 'match_lengths':
        return {**{k: s[k] for k in ('tuned', 'bumps', 'added_mm') if k in s}, 'left': lengths_left(s), 'pairs_left': pairs_left(s.get('pairs'))}, ''
    return {}, ''


def lengths_left(said):
    """{net: {'mm': how much it is too long, or (below 0) too short; of a net of a memory also 'ps': too late, or too early}} of what match_lengths.py SAID
    in its summary; of a net in several groups, on its way to several memories, the one that is most"""
    out = {}
    for g in (said or {}).get('groups') or ():
        for n, d in g['left'].items():
            if abs(d['mm']) > abs(out.get(n, {}).get('mm', 0.0)):
                out[n] = {k: d[k] for k in ('mm', 'ps') if k in d}
    return out


def pairs_left(twos):
    """{the two lines of a pair: how many mm the one is still longer than the other} of those of the pairs TWOS, as match_lengths.py said them, that are
    farther apart than they may be"""
    return {q['name']: q['apart'][1] for q in twos or () if 'left' in q}


def pairs_badly_laid(twos):
    """({a line: [the mm it runs, the mm of its partner]} of those of the pairs TWOS, as match_lengths.py said them, whose one line took a long way round,
    {the two lines: [mm that they run beside each other, mm of the shorter]} of those that hardly run side by side)"""
    return {q['round']['net']: [q['round']['mm'], q['round']['partner_mm']] for q in twos or () if 'round' in q}, {q['name']: q['beside'] for q in twos or () if q.get('alone')}


def memory_timing(said):
    """[{'group', 'from': 'strobe' or 'clock', 'farthest_ps': [before, now], 'good_for': in words, by published limits}] of the groups in ps in what
    match_lengths.py SAID: a DDR's, and with 'told' for 'good_for' those that a datasheet asks to be together, which need be no memory"""
    from match_lengths import good_for_words
    return [{'group': g['name'], 'from': g['lead']['is'], 'farthest_ps': g['worst'], **({'told': True} if g.get('told') else {'good_for': good_for_words(g)})}
            for g in (said or {}).get('groups') or () if g.get('lead', {}).get('nets') and g['nets'] - g['open'] > len(g['lead']['nets'])]


def lines_of_lengths(lengths, timing, memory):
    """[line] on the length groups that are no DDR's, for the last lines: how far off the farthest net of each group in ps is that a datasheet asks to be together (TIMING, memory_timing's),
    and the nets out of their group's limits (LENGTHS, lengths_left's). Those of a DDR stand in its own lines (MEMORY, of_the_shipped's)"""
    out = [f"{t['group']}: the net farthest from its {t['from']} arrives {t['farthest_ps'][1]:.0f} ps from it (was {t['farthest_ps'][0]:.0f})" for t in timing or () if t.get('told')]
    named = {n for g in (memory or {}).get('groups', ()) for n in g['left']}
    its = {n: d for n, d in sorted((lengths or {}).items()) if n not in named}
    return out + (["out of their group's length limits: " + ', '.join(f"{n} {abs(d['mm']):.2f} mm too {'long' if d['mm'] > 0 else 'short'}" for n, d in its.items())] if its else [])


class ChainEvents:
    """A chain's event side: the steps that started, the planned steps that
    will not and why, the decisions it made, and a step whose ending waits on
    its grade. Its state is made on first use, so a scripted chain in a test
    gets it by inheriting this class alone."""

    under = None                    # the row of the run that the steps of a second chain stand under (WITH_BUS)
    stands = None                   # what stands at the output path meanwhile (Output)
    no_buses = None                 # why a second chain ended at its bus step
    over = None                     # why a chain ended before its last steps: every row of its plan that never ran says so
    buses = None                    # what makes the second chain, with the bus step (--bus-step-too, WithTheBuses), in the first one
    held = None                     # a step whose ending waits on its grade
    ended = False                   # whether the last step was a route pass that ended by its own plan (Chain.run's FEWER)
    in_vain = frozenset()           # the nets that had a way when ask_again asked for them, and were not joined
    finer_follows, left_to_finer = None, 0      # the route pass that one at finer sizes follows, and how many nets the plan of the last step left to it (PLAN_LEAVES)

    @property
    def asked_ways(self):           # {net: why no order of routing closes it, None where one may} (Chain.no_way)
        return self.__dict__.setdefault('_asked_ways', {})

    @property
    def started(self):              # tags with a `running` event
        return self.__dict__.setdefault('_started', set())

    @property
    def skipped(self):              # planned tag -> why it did not run
        return self.__dict__.setdefault('_skipped', {})

    @property
    def decisions(self):            # AUTOROUTE_DECISION payloads, in order
        return self.__dict__.setdefault('_decisions', [])

    def no_way(self, board, nets, sizes):
        """Chain.no_way; a scripted chain has no board to ask."""
        return {}

    no_way_on = no_way

    def still_apart(self, board, nets, sizes):
        """Chain.still_apart, likewise"""
        return {}

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        """Chain.ways_from, likewise"""
        return {'way': [], 'without': [], 'ground': {}}

    def whose_distance(self, board, nets, sizes):
        """Chain.whose_distance, likewise"""
        return {}

    def plan_leaves(self, board, args, short=False):
        """Chain.plan_leaves, likewise"""

    def pairs_to_give_up(self, board, pairs, since):
        """Chain.pairs_to_give_up, likewise"""
        return []

    def skip(self, tag, reason):
        """A planned step that will not run, and why (emitted by main)."""
        self.skipped.setdefault(tag, reason)

    def decide(self, tag, kept, why, **extra):
        """A choice the chain made about step TAG -- the fanout rung it kept,
        a re-fan or route pass kept or not -- and why: AUTOROUTE_DECISION."""
        self.end_step()
        d = dict(extra, tag=tag, kept=kept, why=why)
        self.decisions.append(d)
        emit('AUTOROUTE_DECISION', under(self, d))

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
        emit('AUTOROUTE_STEP', under(self, ev))


class Chain(ChainEvents):
    def __init__(self, board, work, clearance=None, baseline=None):
        self.work = work
        self.cur = os.path.abspath(board)
        self.n = 0
        self.steps = []
        self.last_iterations = None
        self.clearance = clearance
        self.baseline = baseline
        # the board as the user has it: a track on it stays as it is drawn (pull_straight), a lock on it locked
        # (unlock_lanes). The chain's input, but where a step of the run's own laid copper on that (chain_after_bus)
        self.given = baseline
        self.unlocked = 0           # (how many tracks and vias of the bus step's lanes lost its lock already: finish_rails)
        self.finish = False         # (--finish: the last steps on a board that another chain has routed)
        self.lengths = None         # ({net: what it is out of its length group's limits} on the board to ship, once match_lengths has run on it)
        self.pairs = None           # (the pairs whose two lines are to be equally long, as it left them, likewise)
        self.ships_from, self.given_up = None, {}   # (the passes' board that the steps after them go on from; {such a board: the pairs given up whole for it})
        self.timing = None          # (how far from its strobe or clock the farthest net of each DDR group arrives there, memory_timing)
        self.rules_held = {}        # ({net: {(rule, kind): the row}} of the rules of the board a step left it open at: design_rules.held_open_rows)
        self.unjudged = {}          # ({net: its pour, and why no model of it could be made} of the last grade's open nets nobody could judge)
        self.as_drawn = {}          # ('nets': {net: why and where} that no route can join as the board is drawn, 'said': in words, of the last grade)
        # the chain input's declared minimum clearance, which a relaxed
        # class is measured against (#2060)
        self.board_min = declared_min_clearance(baseline) if baseline else None
        # settings of the shared router the steps from here on run with (the bus chain's, once a bus step is kept:
        # run_plan); one the environment already sets is kept as it is (child_env)
        self.env = {}
        # what the run does between its steps, for the front that runs it as a child (the steps' own come from their logs)
        from progress_stages import line_callback
        say = line_callback()
        self.say = lambda what: say and say(0, 0, what)

    def open_nets(self, board, kicad=False):
        """(the nets check_connected reports open on BOARD, the joins they still lack: a net in three pieces lacks two), or
        None when it could not say. Its KiCad cross-check, which takes KiCad's own fill for a pour where our model of one is
        too coarse to see a pad in it, is asked with KICAD only -- and where a net hangs on a pour the check could make no
        model of: "not known" is neither open nor joined. `self.unjudged` {net: the pour, and why}: those not even KiCad
        could be asked about, counted open"""
        self.say('Grading: which nets are open' + (', by KiCad\'s own fill...' if kicad else '...'))
        env = _child_env()
        if not kicad:
            env['KICAD_NO_GRADE_RECONCILE'] = '1'
        r = subprocess.run([sys.executable, '-X', 'utf8', '-c', _CONN_PROBE, HERE, board],
                           capture_output=True, text=True, env=env)
        m = re.search(r'^AUTOROUTE_OPEN: (\[.*\])$', r.stdout, re.M)
        if r.returncode or not m:
            return None
        nets, j = json.loads(m.group(1)), re.search(r'^AUTOROUTE_JOINS: (\d+)$', r.stdout, re.M)
        u = re.search(r'^AUTOROUTE_UNJUDGED: (\{.*\})$', r.stdout, re.M)
        blind = json.loads(u.group(1)) if u else {}
        if blind and not kicad:
            print("  grade: no fill model of a pour " + ', '.join(f"{n} hangs on: {w}" for n, w in sorted(blind.items())) + "; asking KiCad",
                  flush=True)
            asked = self.open_nets(board, kicad=True)
            if asked is not None:
                return asked
        self.unjudged = blind
        w = re.search(r'^AUTOROUTE_AS_DRAWN: (\{.*\})$', r.stdout, re.M)
        self.as_drawn = json.loads(w.group(1)) if w else {}
        return nets, int(j.group(1)) if j else len(nets)

    def kicad_links(self, board):
        """{net: how many links KiCad's own check finds unconnected on BOARD}, or None where there is no KiCad to ask"""
        self.say('What KiCad itself finds unconnected...')
        r = subprocess.run([sys.executable, '-X', 'utf8', '-c', _KICAD_PROBE, HERE, board],
                           capture_output=True, text=True, env=_child_env())
        m = re.search(r'^AUTOROUTE_KICAD_LINKS: (.*)$', r.stdout, re.M)
        return json.loads(m.group(1)) if m else None

    def grade(self, board, before=None):
        """{'open': n, 'open_nets': [...], 'joins': n, 'drc': n} for BOARD, or
        None when a checker could not grade it.

        open: the nets check_connected reports unrouted or broken, every one
        (no capped name list, no pad counts), with its KiCad cross-check off
        so the same board always grades the same. joins: what they lack
        together (open_nets), the last word between two boards (_improves).
        drc: check_drc's real
        violations at the board's recorded floors (else the chain's
        clearance), the chain's input as baseline.

        BEFORE: the grade of the board this one was made of, by a step on the
        finished board (its supplies poured, its tracks pulled straight, its
        power tracks drawn wide, the ground poured). A net open here and not
        there is then asked of KiCad's fill, where there is a KiCad: a step is
        not refused for what only our coarser model of a pour sees, and none
        after it for what the one before it was already asked."""
        said = self.open_nets(board)
        if said is None:
            print(f"  grade: check_connected failed on {os.path.basename(board)}",
                  flush=True)
            return None
        open_nets, joins = said
        if before and set(open_nets) - set(before['open_nets']):
            asked = self.open_nets(board, kicad=True)
            if asked is not None and len(asked[0]) < len(open_nets):
                print(f"  grade: {', '.join(sorted(set(open_nets) - set(asked[0])))} open by our model of a pour, joined by KiCad's fill",
                      flush=True)
                open_nets, joins = asked
        d = self.check_drc(board)
        if d is None:
            return None
        ungraded = ungraded_rule_names(d)
        return {'open': len(open_nets), 'open_nets': open_nets, 'joins': joins, 'drc': int(d['violations']),
                'unjudged': dict(self.unjudged),
                'as_drawn': dict(self.as_drawn),
                'drc_by_type': dict(d.get('by_type') or {}),
                'drc_items': _named_items(d),
                # #2060: what the count is not -- the .kicad_dru rules it
                # left ungraded, and the classes it graded relaxed
                'ungraded_rules': len(ungraded), 'ungraded_rule_names': ungraded,
                'relaxed_rules': relaxed_rules(board, self.board_min)}

    def no_way(self, board, nets, sizes):
        """{net: why, in words}: of NETS, left open by a pass of the step that started from BOARD, those no order of routing
        closes: a piece of the net stands in a pocket whose walls no pass moves (ways_on.no_way). Asked at SIZES, the finest any
        pass of the step runs at: {track, via, drill, clearance, grid}, and own_rules where they keep the board's own rules, which
        the words then name. Each net is asked once; {} where the question fails,
        and the passes go on as without it."""
        new = [n for n in nets if n not in self.asked_ways]
        if new:
            self.say('Which of the open nets have a way at all...')
            why = self.no_way_on(board, new, sizes)
            if sizes.get('own_rules'):
                why = {n: f"{w}, at the least the board's own rules allow ({rung_text(sizes)})" for n, w in why.items()}
            self.asked_ways.update({**dict.fromkeys(new), **why})
        return {n: self.asked_ways[n] for n in nets if self.asked_ways.get(n)}

    def no_way_on(self, board, nets, sizes):
        """...of BOARD as it stands, whatever was asked of another"""
        return nets and self._ways('no_way', board, [list(nets)], sizes) or {}

    def still_apart(self, board, nets, sizes):
        """{net: in how many pieces it lies on BOARD, those no order of routing joins at SIZES not counted} (ways_on.still_apart), of NETS; {} where the question fails"""
        return nets and self._ways('still_apart', board, [list(nets)], sizes) or {}

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        """{'way': [those of NETS, open on BOARD, that have a way on it at SIZES], 'without': [[P, N, [[x, y]]], ..]: the PAIRS whose
        stretch round that pad is taken up for it, 'ground': {net: [[x, y], ..]}: the other nets whose tracks round those pads are, but for
        those of the board SINCE} (ways_on.ways_from; TRIED: every pass left them open, LAST: no other is left), and 'none': whether that is
        nothing at all. No way where the question fails, and no 'none'"""
        self.say('Which of the open nets have a way on the best board...')
        got = self._ways('ways_from', board, [list(nets), [list(p) for p in pairs], bool(pairs and last), since, tried], sizes)
        return dict(got, none=not (got['way'] or got['without'] or got['ground'])) if got else {'way': [], 'without': [], 'ground': {}}

    def whose_distance(self, board, nets, sizes):
        """{one of NETS, open on BOARD: the nets of the net classes that ask more whose distance closes its way at SIZES} (ways_on.whose_distance); {} where the
        question fails"""
        self.say('Whose distance keeps the open nets from their way...')
        return nets and self._ways('whose_distance', board, [list(nets)], sizes) or {}

    def pairs_to_give_up(self, board, pairs, since):
        """[(P, N)]: of the PAIRS those that may be taken up whole on BOARD: laid by the pair step alone -- no track of theirs on the board SINCE,
        the one the chain began with, none locked or held on this one -- recorded as a pair and nothing more: not as matched in length, not
        with an impedance -- and none that is fast (fast_nets.fast_pairs; those are in `held_pairs`): a memory's clock laid as two single tracks,
        one of them with twelve vias, is worse than the one net that was open. The shortest first"""
        from fast_nets import fast_pairs
        from kicad_parser import parse_kicad_pcb
        from protected_nets import protection_map, read_impedance_for_pcb_data
        with contextlib.redirect_stdout(io.StringIO()):
            pcb, first = parse_kicad_pcb(board), parse_kicad_pcb(since)
            why, ohms = protection_map(pcb, board), read_impedance_for_pcb_data(pcb, board)
            self.held_pairs = fast_pairs(pcb, board, pairs)
        pairs = [p for p in pairs if tuple(p) not in self.held_pairs]
        drawn = {first.nets[o.net_id].name for o in [*first.segments, *first.vias] if o.net_id}
        mm = collections.Counter()
        for s in pcb.segments:
            mm[pcb.nets[s.net_id].name if s.net_id else ''] += math.dist((s.start_x, s.start_y), (s.end_x, s.end_y))
        return sorted((p for p in pairs if all(why.get(n, 'diff-pair') == 'diff-pair' and n not in ohms and n not in drawn for n in p)), key=lambda p: sum(mm[n] for n in p))

    def _ways(self, what, board, args, sizes):
        """the answer of that question of ways_on about BOARD, asked in a child (_WAY_PROBE); None where it fails, which is said. Asked the same again -- before each of
        three passes whether a net has a way on the best board, which is the same one while none comes to a better -- it is the answer of the first time (kicad_parser.kept)"""
        from kicad_parser import board_key, kept

        def asked():
            r = subprocess.run([sys.executable, '-X', 'utf8', '-c', _WAY_PROBE, HERE, what, board, json.dumps(args), json.dumps(sizes)],
                               capture_output=True, text=True, env=_child_env())
            m = re.search(r'^AUTOROUTE_WAYS: (\{.*\})$', r.stdout, re.M)
            if not m:
                print(f"  whether the open nets have a way at all could not be asked: {(r.stderr.strip() or 'no answer').splitlines()[-1][:200]}",
                      flush=True)
            return json.loads(m.group(1)) if m else None
        return kept(lambda: ('ways_on', what, board_key(board), json.dumps([args, sizes])), asked, lambda got: got is not None)

    def check_drc(self, board):
        """check_drc's JSON report for BOARD at the board's recorded floors
        (else the chain's clearance), the chain's input as baseline; None when
        it could not grade."""
        self.say('Grading: clearances...')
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

    def closing_grade(self, board):
        """BOARD, the one that ships, by the rules the run's board came with, KiCad's word where there is one
        (closing_grade.py, in a child: it asks for the same reasons as the other checks)"""
        self.say('What KiCad says by the rules the board came with...')
        fd, jpath = tempfile.mkstemp(suffix='.json', dir=self.work)
        os.close(fd)
        try:
            subprocess.run([sys.executable, '-X', 'utf8', os.path.join(HERE, 'closing_grade.py'), board, '--given', self.given,
                            '--json-out', jpath], capture_output=True, text=True, env=_child_env())
            with open(jpath, encoding='utf-8') as fh:
                return json.load(fh)
        except (OSError, ValueError):
            from closing_grade import lowered
            return {'by': None, 'errors': {}, 'worst': {}, 'lowered': lowered(self.given, board)}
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

    def plan_leaves(self, board, args, short=False):
        """WHAT THE PLAN OF A ROUTE PASS FROM BOARD WITH ARGS LEAVES OUT, asked without the pass, in seconds: {'nets': those the plan is made for,
        'left': those without a whole route in it} (route.py, KICAD_PLAN_FEWER below 0: plan_together); None where it makes none. SHORT: to compare two of
        them, whose rounds need not go on where a net is left in others' way: on a dense board that took three quarters of an hour"""
        if not env_knobs.PLAN_TOGETHER:
            return None
        self.say('Asking the plan which nets the next pass would leave open...')
        with tempfile.TemporaryDirectory(dir=self.work) as tmp:
            r = subprocess.run([sys.executable, '-u', '-X', 'utf8', TOOLS['route']] + [{'{IN}': board, '{OUT}': os.path.join(tmp, 'o.kicad_pcb')}.get(x, x) for x in args],
                               cwd=self.work, capture_output=True, text=True, encoding='utf-8', errors='replace', env=dict(self.child_env(), KICAD_PLAN_FEWER='-2' if short else '-1'))
        m = re.search(r'^JSON_PLAN: (\{.*\})$', r.stdout, re.M)
        return json.loads(m.group(1)) if m else None

    def child_env(self):
        """A step's environment: this process's, with the chain's own settings (`env`) where it sets none"""
        env = _child_env()
        env.update({k: v for k, v in self.env.items() if k not in os.environ})
        return env

    def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
        """Run one tool from the current board to a fresh output; returns
        (output path or None, JSON_SUMMARY dict or None, JSON_SUMMARY_MIN).
        ``last_iterations`` is the router iterations its JSON_SUMMARY lines
        report, summed -- the same effort count the replay harness uses --
        or None when the run printed no JSON_SUMMARY at all.

        Emits the step's `running` event, and its ending -- unless HOLD and
        the step produced a board, when the caller ends it with end_step
        once it is graded. PARENT names the planned row a step the plan did
        not list belongs to (a fanout rung, a re-fan).

        FEWER (a route pass): its board counts only with fewer nets open than
        that, and the step ends by its own plan where this leaves more without
        ground (KICAD_PLAN_FEWER), and ANEW, one that lays every net again, where it
        leaves out too many for whatever reason (KICAD_PLAN_ANEW). `ended` then says so, and None is returned."""
        self.end_step()
        self.n += 1
        out = os.path.join(self.work, f'step{self.n:02d}_{tag}.kicad_pcb')
        argv = [sys.executable, '-u', '-X', 'utf8', TOOLS[kind]] + \
            [{'{IN}': self.cur, '{OUT}': out}.get(a, a) for a in args]     # (whole: a net may be called V_{IN})
        log = out[:-len('.kicad_pcb')] + '.log'
        ev = {'n': self.n, 'tag': tag, 'tool': kind, 'parent': parent,
              'cmd': [os.path.basename(TOOLS[kind])] + argv[5:], 'log': log,
              'board': out, 'input': self.cur}
        spare()                 # (a step before may have shown this board to be a large one)
        env = self.child_env()
        if kind == 'bus':
            # (its progress events, at the step's own default -- which it
            # starts empty -- and never in a BUS_EVENTS this process was given)
            env.pop('BUS_EVENTS', None)
            env.pop('BUS_EVENTS_BUS', None)
            # (a stage of this process's run: it ends with it, awx/step_processes)
            env['BUS_STEP_PID'] = str(os.getpid())
            ev['events'] = bus_events_path(out)
        if kind == 'route' and self.finer_follows == tag:
            env.setdefault('KICAD_PLAN_LEAVES', str(PLAN_LEAVES))
        if fewer is not None:
            env.setdefault('KICAD_PLAN_FEWER', str(fewer))
            if anew:
                env.setdefault('KICAD_PLAN_ANEW', '1')
        self.started.add(tag)
        emit('AUTOROUTE_STEP', under(self, dict(ev, state='running', t=round(time.time(), 3))))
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
        self.last_iterations, self.left_to_finer = None, 0
        for m in re.finditer(r'^JSON_SUMMARY: (\{.*\})$', text, re.M):
            try:
                summary = json.loads(m.group(1))
            except ValueError:
                continue
            self.last_iterations = ((self.last_iterations or 0)
                                    + int(summary.get('total_iterations') or 0))
            self.left_to_finer = self.left_to_finer or summary.get('left_to_finer') or 0
            for row in (summary.get('design_rules') or {}).get('held_open') or ():
                for n in row.get('nets') or ():
                    self.rules_held.setdefault(n, {})[row['rule'], row['kind']] = {k: v for k, v in row.items() if k != 'nets'}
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
        self.ended = rc == routing_defaults.PLAN_ENDED and kind == 'route'
        compact, result = step_summary(kind, text, summary, summary_min)
        if self.ended:
            compact, result = {}, 'ended by its own plan: ' + (re.findall(r'^Plan: (.*it ends here)', text, re.M) or ['it leaves too many nets open'])[-1]
            print(f"  {tag}: {result}", flush=True)
        elif not ok:
            # A failed step's numbers describe no board the chain keeps.
            compact = {}
            result = ((f"exit code {rc}" if rc else "exit code 0 but no output board")
                      + "; the chain continues from the board before it")
        self.steps.append({'tool': kind, 'tag': tag, 'parent': parent, 'rc': rc, 'ok': ok or self.ended,
                           **({} if ok or self.ended else {'why': last_word(text)}),
                           'iterations': self.last_iterations,
                           'argv': argv[4:], 'log': os.path.basename(log),
                           'seconds': seconds, 'summary': compact,
                           'result': result})
        print(f"  [{self.n:02d}] {tag}: rc={rc}{'' if ok or self.ended else ' (skipped)'}",
              flush=True)
        end = dict(ev, state='done' if ok or self.ended else 'failed', rc=rc, seconds=seconds,
                   summary=compact, result=result, iterations=self.last_iterations,
                   t=round(time.time(), 3))
        if not ok:
            end['board'] = None
        if not ok and not self.ended:
            end['error_tail'] = _tail(text)
        if hold and ok:
            self.held = dict(end, _index=len(self.steps) - 1)
        else:
            emit('AUTOROUTE_STEP', under(self, end))
        return (out if ok else None), summary, summary_min

    def accept(self, out):
        if out:
            self.cur = out


def _rules_args(a, clearance=None):
    """How a routing step is told its clearance (CLEARANCE, else the chain's
    first size rung's). By default the ceiling: every net class capped at it
    but those that ask more than the board's ordinary nets (fab_tiers.asks_more),
    and the tool's own escalation (route.py's --fab-tier auto --escalation fab)
    narrowing a net that cannot complete there (#2021); --floor-first starts
    at the fab floor (#1522). With --board-rules the board's own Default class
    as --clearance, every other class at its own, a net narrowed only down to
    the board's own Board Setup minimums, and the project left as it came
    (--escalation board with no ceiling, fab_tiers.keeps_board_rules)."""
    c = a['clearance'] if clearance is None else clearance
    if a.get('board_rules'):
        return ['--clearance', str(c), '--escalation', 'board']
    return ['--clearance-ceiling', str(c)] + (a.get('classes_cut') or [])


def cut_classes(a, clearance, work, nets=True):
    """What has a route step lay NETS (True: every one) of A's 'classes_apart' at CLEARANCE, no farther off than any other, and the rest of them at their
    class's, for what would not close at the distance their classes ask: the file (--net-clearances), and with it the class's distance as a price
    (--keep-away). Without the price the step came nearer all along: one net's one gap brought it, and the tracks of 47 others that were only drawn
    straighter, to a quarter of what a 36 V net asks, in 42 places; with it in 15, each at that gap. The project keeps the classes, so KiCad shows each place"""
    at = {n: clearance if nets is True or n in nets else r['clearance'] for r in a['classes_apart'].values() for n in r['nets']}
    near = [(r['clearance'], [n for n in r['nets'] if at[n] < r['clearance'] - 1e-9]) for r in a['classes_apart'].values()]
    named = '' if nets is True else '_' + hashlib.sha1('\n'.join(sorted(nets)).encode()).hexdigest()[:8]
    path = os.path.join(work, f'classes_at_{clearance:g}{named}.json')
    with open(path, 'w', encoding='utf-8') as fh:
        json.dump(at, fh, indent=1)
    # (a rule's names stand between commas and colons: `?` for one that is in a name)
    price = [f"{','.join(re.sub('[ ,:;]', '?', _glob(n)) for n in its)}:*:{mm:g}" for mm, its in near if its]
    return ['--net-clearances', path] + (['--keep-away', *price] if price else [])


def nearer_than_class(d, apart):
    """[{'class', 'asks_mm', 'net', 'nearest_mm', 'beside', 'at', 'places'}], the nearest first: the nets of the classes APART (A's
    'classes_apart') whose tracks and vias stand nearer to others, or others' to theirs, than the class asks, off check_drc's report D
    of the board that ships. (Two pads are the parts' own.)"""
    of, out = {n: (c, r['clearance']) for c, r in (apart or {}).items() for n in r['nets']}, {}
    for it in (d or {}).get('items') or ():
        asked, over = it.get('required_mm'), it.get('overlap_mm')
        if it.get('accepted') or it.get('type') == 'pad-pad' or not isinstance(asked, (int, float)) or not isinstance(over, (int, float)):
            continue
        for n, beside in ((it.get('net1'), it.get('net2')), (it.get('net2'), it.get('net1'))):
            if n in of and abs(of[n][1] - asked) < 1e-6:
                row = out.setdefault(n, {'class': of[n][0], 'asks_mm': asked, 'net': n, 'nearest_mm': math.inf, 'places': 0})
                row['places'] += 1
                if asked - over < row['nearest_mm']:
                    row.update(nearest_mm=round(asked - over, 3), beside=beside,
                               at=[round(v, 2) for v in it.get('closest_pt') or it.get('closest_pt1') or it.get('pad_loc') or it.get('via_loc') or ()][:2])
                break
    return sorted(out.values(), key=lambda r: (r['nearest_mm'] / r['asks_mm'], r['net']))


def said_of_classes(apart, near, most=6):
    """[a line for each class of APART: that its nets keep what it asks, or which do not (NEAR: nearer_than_class) and how near they come]"""
    out = []
    for c, r in (apart or {}).items():
        its, k = [q for q in near or () if q['class'] == c], len(r['nets'])
        head = f"net class {c} asks {r['clearance']:g} mm: "
        out.append(head + (f"its {k} net(s) keep it" if not its else (
            f"{len(its)} of its {k} net(s) did not close at that and stand nearer, " + ', '.join(
                f"{q['net']} {q['nearest_mm']:g} mm beside {q['beside'] or 'a pad of no net'}" + (f" at ({q['at'][0]:g}, {q['at'][1]:g})" if q.get('at') else '')
                for q in its[:most]) + (f', {len(its) - most} more' if len(its) > most else '') + '; the project keeps the class, so KiCad shows each place')))
    return out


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


def _decap_rules_args(a):
    """The decap step's clearance. Its --clearance is a ceiling (#768): every
    net class of the project is written down to it. So --board-rules gives none,
    each pair keeps its own classes', and the project is left as it is -- as the
    skill has it for the user's own rules."""
    return ['--no-fix-drc-settings'] if a.get('board_rules') else ['--clearance', str(a['clearance'])]


def plan_steps(a, finish=False, effort_factor=2.0, keep_placement=False, bus_step_too=False):
    """AUTOROUTE_PLAN's payload: the design rules the chain routes at and the
    steps it means to run, in order, as {tag, tool, what, why, optional}. A
    step marked optional runs only if what comes before it calls for it;
    steps a run adds (a fanout's next rung, a re-fan, the pair re-route)
    are not listed, and appear in the events with their planned row as
    parent. BUS_STEP_TOO: the run may make a second chain with the bus step (WithTheBuses)."""
    rows = []

    def row(tag, tool, what, why, optional=False):
        rows.append({'tag': tag, 'tool': tool, 'what': what, 'why': why,
                     'optional': optional})
    pours = ', '.join(f'{n} on {l}' for n, l in a['planes'])
    if a.get('moves') and not finish:
        row('align', 'pose', 'nudge ' + ', '.join(moved_in_words(a['moves'], a.get('along'))),
            f"its pins, or the channels between the vias of its balls, then have a line of the {a['grid']:g} mm grid the board routes on")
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
                + ''.join(f'; {n} a region of {l}: a rail with balls on two ball arrays'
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
        for ref, nets in (a.get('lines') or {}).items():
            row(f'fanout_{ref}', 'qfn', f"lay the lines of the crystal at {ref} whole: its fan-out for those nets alone, {', '.join(nets)}",
                'it needs no fan-out, but a differential pair, laid before the other nets, went between the crystal and its chip, and the crystal\'s lines dived under it', optional=True)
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
    row('route', 'route', 'route every net' + (' still open' if finish else '') + ', all planned together before one is laid',
        f"grid {a['grid']:g} mm"
        + (f" ({GRID_FINE:g} if an escape of {', '.join(a['lattice_parts'])} ends off it)"
           if a.get('lattice_parts') and not finish else '')
        + (f" ({a['fine_why']})" if a.get('fine_why') and not finish else '')
        + (f", {later_grid(a):g} in the passes after the first: its tracks lie closer there" if later_grid(a) < a['grid'] - 1e-9 else '')
        + (f", {first_grid(a):g} in a pass that routes every net anew: {a['n_nets']} nets are planned there in a third of the time" if not finish and first_grid(a) != a['grid'] else '')
        + (', power nets ' + ', '.join(
            f"{n} at {rail_width(a, n):g} mm" for n in a['power_nets'][:6])
           + (' ...' if len(a['power_nets']) > 6 else '')
           + f' (the width the board asks of each, at least {RAIL_WIDTH:g})'
           if a['power_nets'] else '')
        + ('; every non-Default net class at its own track width'
           if a.get('board_rules') else '')
        + (', deeper rip-up (congested)' if a['congested'] else '')
        + ('; signals kept off the ground planes' if any(
            float(c) < 0 for c in a['layer_costs']) else '')
        + (f"; {', '.join(a['supply_layers'])}, the supplies' own, open to them at {SUPPLY_LAYER_COST:g}"
           if a.get('supply_layers') else '')
        + (f"; {len(a['route_groups'])} route.py calls per pass, each group a "
           f".kicad_dru clearance rule keeps apart first, then the other nets"
           if a.get('route_groups') else ''))
    rungs = size_rungs(a)
    def nearer_row():
        row(NEARER, 'route', "route the nets still open from the best board, the nets of a net class nearer whose distance closes their way",
            "only where an open net has a way without that distance (ways_on.whose_distance): those nets alone come as near as any other, every other net of such a "
            'class keeps its distance and all keep their sizes; the last lines name them', optional=True)
    for k, (r, tags) in enumerate(zip(route_rungs(a), route_tags(a))):
        if k == 1 and r.get('cut'):
            nearer_row()
        if k:
            size = rung_text(dict(r, cut=None)) + ', those nets of a net class nearer whose distance closes their way' * bool(r.get('cut'))
            row(on_tag(r), 'route', f"route the nets still open at the {r['name']} sizes ({size}), from the best board so far",
                'only where one of them has a way there, as it stands or with the tracks that shut it in taken up round its pad and '
                'planned together with it (ways_on.ways_from); every other net keeps the wider sizes', optional=True)
            if k == 1 and a.get('classes_apart') and not r.get('cut'):
                nearer_row()
            if r.get('only_on'):
                continue
            row(tags[0], 'route',
                f"route every net again at the {r['name']} sizes ({rung_text(r)})",
                'only while nets stay open after the wider sizes; from the board '
                'the route step started on, and kept only if it ranks above the '
                'best board so far (#2021)', optional=True)
        for i, tag in enumerate(tags[1:], start=2):
            row(tag, 'route', f'route pass {i} on the best board so far',
                f'the tracks that shut an open net in are taken up round its pads and planned together with it; '
                f'only while nets stay open, the last pass was kept, and the router '
                f'effort stays within --effort-factor {effort_factor:g} x the first '
                f"pass's at these sizes; may cross the planes at "
                f"{PLANE_FALLBACK_COST:g}", optional=True)
        if not k and bus_step_too and not keep_placement and any(tool == 'bga' for _ref, tool, _pitch in a['parts']):
            row(WITH_BUS, 'chain', 'the whole chain once more from the board as it came, its buses routed whole first (awx/route_bus.py, EXPERIMENTAL)',
                'where the bus step finds a bus and has what it needs: here with a net open that another chain may join, and the rows below follow only where that '
                "chain's board is not whole; else after the last step. The better board of the two ships", optional=True)
    if not finish or 'pairs_routed' in a:
        row(LAST_PASSES[0], 'route', 'route the nets still open from the best board, with the ground round their pads cleared',
            'only where every pass before it left a net open that has a way then; what is taken up is planned together with it',
            optional=True)
        row(LAST_PASSES[1], 'route', 'the same once more, from the best board then'
            + (', a differential pair giving way with the stretch that is in the way' if (a['pairs_routed'] if finish else a['pair_nets']) else ''),
            'only while a net is open that has a way so; it ships only with fewer nets open', optional=True)
    if a.get('pairs_routed') if finish else a['pair_nets']:
        row(UNPAIRED, 'route', 'route the nets still open from the best board without the differential pair in their way, its two nets as single ones',
            'only where every pass before it left a net open, and the plan of this one leaves fewer without one of the pairs; it ships only with fewer nets open',
            optional=True)
    if len(a['layers']) > 2:
        row('supplies', 'supply_blocks', 'pour the supplies that lie in tracks, each on an inner layer where the finished '
            'copper leaves it room', 'as designers do (poured_supplies); poured before the routing every step would fill '
            'them again and the arrays would lose the room')
        row('route_supplies', 'route', 'route those supplies alone again, into their pours',
            'nothing else is touched, and the board ships only where it grades no worse; one of them that is open still is asked for '
            'once more, with the signal in its way moved; with a net still open then the best board '
            'of another start goes through both steps too, where fewer of its open nets are none of theirs', optional=True)
    row('vias', 'grow_vias', "give each via with a finer hole the one that a fab's standard class drills, where there is room by now, and move the holes that a pad's edge cuts off it",
        'a step that found no room for the normal via laid the smallest, and what was in the way is often gone since; a fab prices the whole '
        'board by its finest hole, and solder runs down a hole at the edge of its pad')
    row('straight', 'pull_straight', 'take the stairs out of the tracks, and end each in the middle of its pad or via',
        'each lane was laid in the room there was and stepped where its neighbour stepped; now that every net is laid, a '
        'straight run and a diagonal take the place of the steps wherever they are clear')
    if a.get('lengths') or a.get('equal_pairs'):
        its, twos = a.get('lengths') or [], a.get('equal_pairs') or []
        why = ["the board's own length and skew rules ask for it"] if any(g['declared'] and not g.get('told') for g in its) else []
        why += ['the datasheets of their parts ask for it, as recorded on the board'] if any(g.get('told') for g in its) else []
        why += ["the bits of a DDR memory's byte have to arrive with their strobe, and its addresses with the clock"] * (not all(g['declared'] or g.get('told') for g in its))
        why += ['the two halves of a fast signal have to arrive together'] if twos else []
        links = ', '.join(dict.fromkeys(q['why'] for q in twos))
        row('lengths', 'match_lengths', ', and '.join(
            [f"draw the nets of {len(its)} group(s) equally long: {'; '.join(g['name'] for g in its[:6])}" + ('; ...' if len(its) > 6 else '')] * bool(its)
            + [f'draw the two lines of {len(twos)} pair(s) equally long ({links})'] * bool(twos)),
            ', and '.join(why) + '; by meanders in the ground left beside their tracks, now that every net is laid')
    row(AGAIN, 'route', 'route the nets still open once more, by themselves, on the board as its tracks lie now',
        'only while a net is open that has a way there: the steps above have moved tracks, and a pin with no way then may have one now', optional=True)
    if a.get('switch_nodes'):
        row('switch_nodes', 'switch_patches', f"lay a patch on each switch node, {', '.join(a['switch_nodes'])}, on the coil's "
            "other side and at the converter's input", 'the whole current of a converter runs there; as short and as wide as '
            'the pads, and only where that is as wide as the next step makes a track at best')
    if a['power_nets'] or a.get('switch_nodes'):
        row('rails', 'route', 'draw the power tracks as wide as they fit on the board to ship',
            'the finishing step (route.py --rails-only): after every step that lays copper, '
            'so that no pass finds less room for it')
    row('rings', 'grow_vias', f"draw the copper round the small vias as wide as there is room, up to {a['via']:g}/{a['drill']:g} mm",
        'after the power tracks, which need the room more')
    if a.get('grounds'):
        row('ground', 'pour_last', f"pour {a['grounds'][0]} on every copper layer it is not poured on",
            'beneath the pours there, on the board to ship: a pour that stands while the board is routed is filled '
            'again by every step, and what the tracks leave is known now')
        row('ground_finish', 'ground_finish', 'tie the ground of the layers with vias, set it as far off the other nets as leaves it whole, and join its soldered pins by spokes',
            'a field of it that holds no pad the fill would drop, a signal that changes its layer or crosses a cut has a long way back for its current; beside a pour as near as the '
            'tracks lie to one another every millimetre is a place for a short when the board is etched, and a pin that sits solid in the ground of every layer cannot be soldered by '
            'hand; last, for only now all copper is laid')
    row('kicad_links', 'route', 'route the nets KiCad itself finds unconnected on the finished board, alone, nothing ripped',
        'only where it finds one: our own check reads a pour off a model of its fill, and the steps after the route passes have moved tracks, '
        'so that a pin with no way then may have one now', optional=True)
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
                           'at its own, a net narrowed only down to those minimums or '
                           'left open, and the project as it came (--escalation '
                           'board)' + (f"; while nets stay open the route step runs again at the least "
                                       f"those rules allow ({rung_text(rungs[-1])})" if len(rungs) > 1 else '')
                           + '; read from ' + src)
                          if a.get('board_rules') else
                          ('the fab floor for every step (--floor-first): a net class '
                           'above it is aspirational, so the route steps cap every '
                           "class at it but one that asks more than the board's ordinary nets; read from " + src)
                          if a.get('floor_first') else
                          ('the standard fab tier first, every net class capped at '
                           'it (a class above it is aspirational, but for one that '
                           "asks more than the board's ordinary nets, which keeps its clearance); a net "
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
    legs of the differential pairs that leave it side by side, by the step's
    doing} -- read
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
    """The decision's words for the pairs the bus step H led out as pairs:
    '' when none."""
    t = (h or {}).get('teeth') or {}
    n = sum(len(v) // 2 for v in t.values())
    return (f"; {n} differential pair(s) leave {', '.join(sorted(t))} side by side already, "
            f"left out of the fanouts: the pair step goes on from them" if n else '')


BUS_NOT_KEPT = '; the chain continues from the board before it and fans the arrays out as usual'


def bus_step(ch, a):
    """2a. The buses (analyze's `bus`), routed whole by route_bus on the poured
    board at bus_census' sizes, as the plan skill's bus step: one call, every
    bus it finds, its clearance as a ceiling (itself, where a class of the lanes asks it), or with --board-rules the
    clearance itself with the board's own escalation (no class clamped). Kept when it laid copper on an array it
    serves, nothing on the board it hands on refuses it (bus_shortfalls: its
    summary names its buses, no violation added; a bus that failed and its own nets
    left open are said, the route step has them) and that board ranks no lower than the board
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
    clearance, track = str(bus.get('clearance') or a['clearance']), str(bus.get('track') or a['track'])
    rules_ = (['--clearance', clearance, '--escalation', 'board'] if a.get('board_rules') else
              ['--clearance' if bus.get('clearance_why') else '--clearance-ceiling', clearance])
    out, summary, _ = ch.run('bus', [
        '{IN}', '{OUT}', '--inproc', *rules_,
        '--track-width', track, '--fanout-track-width', track,
        '--via-size', str(bus['via']), '--via-drill', str(bus['drill'])], 'bus', hold=True)
    after_it = BUS_NOT_KEPT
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
    net's length rules left out (_routing_violations: the lengths are matched on the finished board, whichever path the
    chain takes to it). FAILED, one line a bus: a bus whose process failed or wrote no summary of its nets (route_bus's summary).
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


#: check_drc's violations of a net's LENGTH rules (.kicad_dru length / skew constraints): no step tunes a length before
#: the last ones (match_lengths, on the finished board), the bus step no more than the fanouts and route passes that run
#: in its place, so the bus step's keep test does not count them as a violation the step made (#2155)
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
    a = -1
    for kind in kinds:              # (each no farther back than the last: a board without an arc was gone through for one, end to end, for each item)
        a = max(a, content.rfind(kind, max(a, 0), k))
    if a < 0:
        return None
    e = _sexpr_block_end(content, a)
    return (a, e) if e > k else None


def take_up_laid(ch, before, after, names, tag, parent, said=None, within=None, near=None):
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
    in it. NEAR {net: [(x, y), ..]}: only the stretch of a net's copper round
    those points (geometry_utils.stretch), the rest of a track it is cut out of left;
    what the step changed stays as it is."""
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
    kept = []
    if near is not None:
        from geometry_utils import stretch
        its = [stretch(at, [s for s in segs if pa.nets[s.net_id].name == n], [v for v in vias if pa.nets[v.net_id].name == n])
               for n, at in near.items()]
        segs, vias, kept = ([x for q in its for x in q[k]] for k in range(3))
        kept = sum(kept, [])
        changed = []
    if not segs and not vias and not changed:
        return after
    with open(after, encoding='utf-8') as fh:
        content = fh.read()
    names_by_id = ({i: n.name for i, n in pa.nets.items()}
                   if board_uses_name_nets(content) else None)
    content, n_s = remove_segments_from_content(content, segs, names_by_id)
    content, n_v = remove_vias_from_content(content, vias, names_by_id)
    if kept:
        from kicad_writer import generate_segment_sexpr
        at = content.rstrip().rfind(')')
        content = content[:at] + '\n'.join(generate_segment_sexpr(
            (s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, s.net_id, (names_by_id or {}).get(s.net_id)) for s in kept) + '\n' + content[at:]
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
    the working via, then the fine via (one rung when they are the same via, or
    the rung brings its own), then (DOGBONE) the fine via with dogbone escapes. NETS: its --nets; EXTRA:
    more of its arguments."""
    fine_via, fine_drill = r.get('via', a['fine_via']), r.get('drill', a['fine_drill'])
    v, d = (a['via'], a['drill']) if pitch > FINE_VIA_PITCH and not r.get('via') else (fine_via, fine_drill)
    # (the array's pairs leave it side by side, as far apart, middle to middle, as the pair step lays them, whatever the
    # rung's own width and clearance: its tracks go on from their ends)
    track, gap = fanout_track(a, r), max(a.get('pair_gap') or 0.1, a['clearance'])
    gap = _num(max(gap, max(a.get('pair_width') or 0.1, a['track']) + gap - track))
    base = ['{IN}', '--output', '{OUT}', '--component', ref,
            '--nets', *nets, '--layers', *L, '--layer-costs', *costs,
            '--track-width', str(track), '--grid-step', str(a['grid']),
            '--diff-pair-gap', str(gap),
            # the ceiling too, as on the route steps: bga_fanout
            # honours and keeps the net classes without one (#1529)
            *_fanout_rules_args(a, r['clearance']), *extra]
    vias = dict.fromkeys([(v, d), (fine_via, fine_drill)])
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
    So does a pair both of whose legs the bus step joined from end to end:
    nothing of it is left to couple, and taken up it was laid again nearly
    twice as long, across another ball's only way out.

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
    from check_connected import check_net_connectivity
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(ch.cur)
        ids = {n.name: i for i, n in pcb.nets.items()}

        def joined(n):
            i = ids[n]
            return check_net_connectivity(i, [s for s in pcb.segments if s.net_id == i],
                                          [v for v in pcb.vias if v.net_id == i],
                                          pcb.pads_by_net.get(i, []), pcb_data=pcb)['connected']
        legs = [n for i in range(0, len(legs) - 1, 2) if not all(map(joined, legs[i:i + 2])) for n in legs[i:i + 2]]
    if not legs:
        return None
    held = sorted({fp.reference for k, fp in pcb.footprints.items()
                   if k != ref and fp.reference and movable_passive(
                       fp, pcb, [p for p in fp.pads if any(str(l).endswith('.Cu') for l in p.layers)])})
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
        extra = ['--diff-pairs', *globs] + (['--immovable-refs', ','.join(held)] if held else [])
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
    with (an earlier step's escapes stay). The step lists the nets of a pair
    it laid COUPLED as well, where pads beyond the trunk are still to join: that
    pair keeps its copper and is no net to rip
    (diff_pair_custody.laid_coupled_followups); taken up with the others, it
    was laid again one leg at a time. Laid first, one at a time, a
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
    from diff_pair_custody import laid_coupled_followups
    pairs = list(a['pair_nets']) if pairs is None else list(pairs)
    coupled = laid_coupled_followups(s)
    left = [n for n in (s or {}).get('single_ended_followup_nets') or [] if n not in coupled]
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
                  f"{len(coupled)} net(s) of pairs laid coupled keep their copper, "
                  f"pads beyond it left to the route step" if coupled else '',
                  f"{len(reroute)} pair net(s) left in a DRC violation, "
                  f"routed again single-ended: {', '.join(reroute)}"
                  if reroute else '') if x) or 'every pair kept as routed',
              rip=rip, reroute=reroute)
    return rip, reroute


def pairs_routed(board):
    """[(P, N)]: the differential pairs that the steps before this one laid coupled on BOARD, as they put them down in its project
    (protected_nets), each with its mate"""
    from kicad_parser import parse_kicad_pcb
    from list_nets import find_differential_pairs
    from protected_nets import pro_path_for_board, read_protected_nets
    held = {n for n, why in read_protected_nets(pro_path_for_board(board)).items() if why == 'diff-pair'}
    if not held:
        return []
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    return [pr for pr in find_differential_pairs(pcb) if held >= set(pr)]


ALONG_LAPS = 3      # how often the small parts that a shifted one would touch are added to those that go along with it (shift_parts)


def shift_parts(ch, a):
    """THE PARTS OF A['moves'] SHIFTED onto their lines of the grid, before anything is laid, all at once, each with what goes along with it: what stands beneath it
    (A['along'], `beneath`), and the small parts beside it whose courtyards it would touch there, which stand as near as the board has them. Where that is refused all the same
    (a locked neighbour, the edge, a pad too near), the others at once and each that is in the way of something by itself, to the line on its other side where it has to. A['moves']
    and A['along'] are then those that went, and the board routes on the fine grid where a part that needs the coarse one's lines stayed"""
    from kicad_parser import parse_kicad_pcb
    g, along, stay = a['grid'], a.get('along') or {}, []
    shift = {ref: tuple(m[:2]) for ref, m in a['moves'].items() if ref not in along}
    goes = {ref: {q: list(a['moves'][q][2:]) for q in a['moves'] if along.get(q, q) == ref} for ref in shift}          # {part: {who goes: its pose}}

    def align(by, tag, parent=None):
        """(the board with the parts of BY {part: its shift} moved, None where that is refused, the pairs of parts that would touch then and do not now)"""
        ops = []
        for q, (dx, dy, x, y) in sorted((q, (*by[ref], *pose[:2])) for ref in by for q, pose in goes[ref].items()):
            ops += ['set', q, f'{x + dx:.6f}', f'{y + dy:.6f}']
        out, did, _ = ch.run('pose', ['{IN}', '{OUT}', *ops, '--allow-routed'], tag, parent=parent)
        if out:
            ch.accept(out)
        was, now = ({tuple(p) for p in (did or {}).get(f'courtyard_error_pairs_{k}') or ()} for k in ('before', 'after'))
        return out, now - was
    out, touch = align(shift, 'align')
    for lap in range(ALONG_LAPS):
        if out or not touch:
            break
        with contextlib.redirect_stdout(io.StringIO()):
            parts = parse_kicad_pcb(ch.cur)
        of = {q: ref for ref in goes for q in goes[ref]}
        more = {q: of[p] for pair in sorted(touch) for p, q in (pair, pair[::-1]) if p in of and q not in of and q in parts.footprints and not stays(parts, parts.footprints[q])}
        if not more:
            break
        for q, ref in more.items():
            goes[ref][q] = [parts.footprints[q].x, parts.footprints[q].y, parts.footprints[q].rotation]
        out, touch = align(shift, f'align_{lap + 2}', 'align')
    went = dict(shift) if out else {}
    if not out:
        of = {q: ref for ref in goes for q in goes[ref]}
        bad = {of[q] for pair in touch for q in pair if q in of} or set(shift)
        rest = {ref: d for ref, d in shift.items() if ref not in bad}
        if rest and align(rest, 'align_rest', 'align')[0]:
            went = rest
        for ref in sorted(set(shift) - set(went)):
            dx, dy = shift[ref]
            sides = sorted(((x, y) for x in {dx, dx - math.copysign(g, dx) if dx else 0.0}
                            for y in {dy, dy - math.copysign(g, dy) if dy else 0.0}), key=lambda d: math.hypot(*d))
            d = next((d for d in sides if align({ref: d}, f'align_{ref}', 'align')[0]), None)
            if d is None:
                stay.append(ref)
            else:
                went[ref] = (round(d[0], 6), round(d[1], 6))
    a['moves'] = {q: [*went[ref], *pose] for ref in went for q, pose in goes[ref].items()}
    a['along'] = {q: ref for ref in went for q in goes[ref] if q != ref}
    fine = [ref for ref in stay if ref in a['lattice_parts'] or ref in {r for r, t, _p in a['parts'] or () if t == 'bga'}]
    if fine and a['grid'] == GRID_COARSE:
        a['grid'], a['lattice_parts'] = GRID_FINE, []
    ch.decide('align', bool(went), '; '.join([f'moved {q}' for q in moved_in_words(a['moves'], a['along'])]
                                             + [f'{ref} stays: no line of the {g:g} mm grid beside it clears its neighbours' for ref in stay])
              + (f": their pins, or the channels between the vias of their balls, have a line of the {g:g} mm grid" if went else '')
              + (f"; the board fans out and routes on {GRID_FINE:g} mm" if fine and g == GRID_COARSE else ''), board=ch.cur)


def run_plan(board, output, a, work, finish=False, effort_factor=2.0, keep_placement=False, given=None, row=None, stands=None, buses=None):
    """The chain on BOARD. GIVEN, with FINISH: the board the chain before this one started from. ROW: it is a second chain, for the bus step's sake
    (WithTheBuses), and its steps stand under that row; without a kept bus step it would be the first one over again, and ends there. STANDS: what is at the
    output path meanwhile (Output); BUSES: what turns the run to the bus step"""
    ch = Chain(board, work, clearance=a['clearance'], baseline=os.path.abspath(board))
    ch.finish, ch.under, ch.stands, ch.buses = finish, row, stands, buses
    if given:
        ch.given = given
    L = a['layers']
    costs = [str(c) for c in a['layer_costs']]
    if finish:
        return route_passes(ch, a, L, costs, effort_factor, finish=True,
                            pairs=dict(before=given, laid=a['pairs_routed']) if given and a.get('pairs_routed') else None)

    # 1b. the parts that want one onto a line of the grid, each by itself
    # (analyze's moves), before anything is laid
    if a.get('moves'):
        shift_parts(ch, a)

    # 2. planes, first
    if a['planes']:
        out, _, _ = ch.run('planes', [
            '{IN}', '{OUT}', *_exact_args('--nets', [n for n, _ in a['planes']]),
            '--plane-layers', *[l for _, l in a['planes']],
            *(['--skip-existing-zones'] if a.get('kept_pours') else []),
            '--clearance', str(a['clearance']),
            *(['--escalation', 'board'] if a.get('board_rules') else [])], 'planes')
        ch.accept(out)

    # 2a. the buses, whole, before any other fanout
    h = bus_step(ch, a)
    if row and not h:
        ch.no_buses = next((d['why'].split(BUS_NOT_KEPT)[0] for d in reversed(ch.decisions) if d['tag'] == 'bus'), 'the bus step was not kept')
        ch.over = 'its bus step was not kept'
        return ch, None, None
    if h:
        ch.env = bus_chain_env()
        # (...and the steps after a kept bus step run with the bus chain's settings, the ones the bus step's own
        # chain is developed and judged under: awx_settings.CHAIN_ENV)
        said = {k: v for k, v in ch.env.items() if k not in os.environ}
        ch.decide('bus_chain', True, "the steps after the bus step run with the bus chain's settings: "
                  + (' '.join(f'{k}={v}' for k, v in said.items()) or 'every one already set in the environment'),
                  env=said)
    served = h['served'] if h else []
    crossed = costs_after_bus(ch, h, costs)
    a['after_bus'], costs = crossed != costs, crossed

    # 3. fanout, each part the bus step did not serve, with a retry ladder
    # keeping the best escape; the nets it handed on protected left out
    excl = poured = [f"!{a['globs'][n]}" for n in a['plane_nets'] if n in a['globs']]
    for n in (h['nets'] if h else ()):
        g = _glob(n)
        # a net no pattern isolates is excluded with the nets it also selects
        excl = [*excl, f'!{g}' if _selects_exactly(g, n, h['names']) else f'!{n}']
    excl = list(dict.fromkeys(excl))
    fanned = False
    fans = []
    rungs = size_rungs(a)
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
        if tool == 'mezz' and a.get('board_rules'):
            # (every pin of a mezzanine connector escapes by a via of its own, and a poured net's gets it from a later step, which has finer
            # vias to fall back on where fast pairs have taken the room -- but not where the board's own rules are kept: there ground pins
            # stayed open between two pairs. So they get theirs here, with the others)
            excl_ = [x for x in excl_ if x not in poured]

        def variants(r):
            """The part's escape attempts at size rung R, as (args, name)."""
            if tool == 'bga':
                return _bga_variants(a, ref, pitch, L, costs, r, ['*', *excl])
            tw = str(fanout_track(a, r))
            fv, fd = r.get('via', a['fine_via']), r.get('drill', a['fine_drill'])
            base = ['{IN}', '--output', '{OUT}', '--component', ref,
                    '--nets', '*', *excl_, '--width', tw,
                    '--grid-step', str(a['grid']),
                    # the ceiling too, as on the route steps: qfn_fanout
                    # honours and keeps the net classes without one (#1529)
                    *_fanout_rules_args(a, r['clearance'])]
            # (--board-rules: the chain's via. Told none, the step takes the Default class's, whose hole may be
            # smaller than the Board Setup minimum the chain's is held at)
            own_via = ['--via-size', str(r.get('via', a['via'])), '--via-drill', str(r.get('drill', a['drill']))] if a.get('board_rules') else []
            out = [(base + own_via, 'stub escape'),
                   (base + ['--escape-method', 'underpad',
                            '--via-size', str(fv), '--via-drill', str(fd),
                            '--allow-via-in-pad'],
                    f"under-pad escape, {fv:g}/{fd:g} via in pad")]
            return out[1:] if tool == 'mezz' else out
        ladder, names = _rung_ladder(variants, rungs)
        fan = {'ref': ref, 'tool': tool, 'ladder': ladder, 'input': ch.cur,
               'rung_names': names}
        best = fan_ladder(ch, fan)
        fan['best'] = best if best and best['escaped'] > 0 else None
        # (a part nothing was wanted of -- every net on it a plane's or the
        # bus step's -- is done, not failed)
        fan['idle'] = bool(best) and not best['escaped'] and not best['failed']
        fans.append(fan)
        if fan['best']:
            ch.accept(best['out'])
            fanned = True
            ch.decide(f'fanout_{ref}', True,
                      f"kept rung {best['rung']} ({names[best['rung']]}): escaped "
                      f"{best['escaped']}{_had_their_way(best)}, {best['failed']} dropped, "
                      f"{best['grazes']} graze(s)", board=best['out'])
        else:
            ch.decide(f'fanout_{ref}', False,
                      "no pin of it wanted a fanout: every net on it is a plane's or "
                      "the bus step's" if fan['idle'] else
                      'no rung escaped a ball; the route step routes the part '
                      'from its pads' if best else
                      'no rung produced a board; the route step routes the part '
                      'from its pads')

    # 3a2. the lines of the crystals at the chips that need no fanout, before the pairs of step 5 can shut them in
    fan_out_lines(ch, a, fans)

    # 3b. the grid the board routes on: the coarse one when every fine-pitch
    # part's escapes end on it, else the fine one -- read off the board each
    # fanout wrote (fanout_tips_off_grid), whatever its method, and off what
    # its summary says besides. A part nothing was wanted of has no escape to
    # end anywhere; only one whose fanout failed leaves the question open
    if a.get('lattice_parts'):
        off, unsaid = [], []
        for f in fans:
            if f['ref'] in a['lattice_parts'] and not f['idle']:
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
        decap = ['{IN}', '{OUT}', *_decap_rules_args(a)] + (['--near', *near] if near else [])
        out, _, _ = ch.run('decap', decap, 'decap')
        ch.accept(out)
        if out:
            refan(ch, fans, decap)
    elif a['parts']:
        ch.skip('decap', 'no fanout after the bus step escaped a ball, and the bus '
                         'step cleared the caps beneath the arrays it fanned out itself'
                if served else 'no fanout escaped a ball, so there is no fanout '
                               'copper to clear the caps off')

    # 5. diff pairs first, but for a pair the bus step handed on routed
    rip, reroute, laid = [], [], None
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
            singles = {n for n in pairs if a['globs'].get(n) in rip}
            laid = dict(before=pair_in, laid=[p for p in zip(pairs[::2], pairs[1::2]) if not singles & {*p}])

    return route_passes(ch, a, L, costs, effort_factor, rip=rip, reroute=reroute, pairs=laid)


def fan_out_lines(ch, a, fans):
    """The lines of the crystals at the chips that need no fan-out (a['lines']: lines_first.with_no_fanout), each chip's laid by its fan-out asked for those nets alone, before the
    pairs. Kept with the lines it laid whole and nothing else: where one has no way on its own side it is run again without that one"""
    for ref, nets in (a.get('lines') or {}).items():
        def asked(nets):
            return ['{IN}', '--output', '{OUT}', '--component', ref, '--nets', *map(_glob, nets), '--width', str(a['track']), '--grid-step', str(a['grid']), *_fanout_rules_args(a)]
        fan = {'ref': ref, 'tool': 'qfn', 'ladder': [asked(nets)], 'input': ch.cur, 'rung_names': ['its lines alone']}
        best = fan_ladder(ch, fan)
        whole = [n for n in nets if n in best['whole_lines']] if best else []
        if 0 < len(whole) < len(nets):
            fan['ladder'].append(asked(whole))
            fan['rung_names'].append('those of them that have a way')
            best = fan_ladder(ch, fan, rungs=[1])
            whole = whole if best and set(whole) <= set(best['whole_lines']) else []
        if whole:
            fan['best'] = best
            fans.append(fan)
            ch.accept(best['out'])
        ch.decide(f'fanout_{ref}', bool(whole), f"{len(whole)} of {len(nets)} line(s) laid whole on {ref}'s own side with no via" if whole else
                  'no line of it has a way on its own side: the route step lays them', board=best['out'] if whole else ch.cur)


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
    tips = [t for t in QF.copper_tips(pb, new) if not QF.on_grid(t[1], grid, mm=QF.ON_GRID_MM)]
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
    'grazes', 'out', 'rung', 'had_their_way' (the escaped nets it laid nothing
    for), 'unescaped' (the nets of its balls it did not escape), 'whole_lines'
    (the lines of a crystal or a radio it laid whole, lines_first), 'laid' (the
    rungs run)}, or None when no rung produced a board. HOLD names the parts
    the fanout keeps off as if locked (bga_fanout --immovable-refs)."""
    ref = fan['ref']
    best, laid = None, []
    for i in (range(len(fan['ladder'])) if rungs is None else rungs):
        laid.append(i)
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
                    'had_their_way': int((s or {}).get('had_their_way') or 0),
                    'unescaped': list((s or {}).get('unescaped_nets') or ()),
                    'whole_lines': list((s or {}).get('whole_lines') or ()),
                    # the escapes off --grid-step, or None when the run did
                    # not say (a via-drop, a grid array)
                    'off_grid': (s or {}).get('off_grid_ends')}
        if s is not None and failed == 0 and grazes == 0:
            break
    if best:
        best['laid'] = laid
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
    plugin's Autorouter tab, which reads the same AUTOROUTE_SUMMARY keys. With
    `lowered` (closing_grade.lowered) the board ships a project written down to
    what was routed, and the count is by that one."""
    s = f"{g.get('drc')} DRC" + ' by the project it ships with' * bool(g.get('lowered'))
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
    board with fewer shorts, then fewer dropped escapes, is kept.

    A rung the first round laid and beat is not laid again: it won none of the
    second rounds on record, and on a large array each takes minutes. One the
    first round never came to stays in the ladder: where the first size had
    escaped every ball, a finer one won once parts were held."""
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
            won, laid = f['best']['rung'], f['best']['laid']
            best = fan_ladder(ch, f, rungs=[i for i in range(len(f['ladder'])) if i == won or i not in laid],
                              hold=held[f['ref']], tag='_held')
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
    new violations is kept, and its violations are disclosed by the grade.

    At the same nets and the same violations, the board whose open nets lack
    fewer joins: one pass left a supply in three pieces, ten of its pads on
    the second, the pass after it joined those and left one pad off, and
    both read "1 open". Counted by nets alone, the first one shipped."""
    return tuple(g.get(k, 0) for k in ('open', 'drc', 'joins')) < tuple(best.get(k, 0) for k in ('open', 'drc', 'joins'))


def size_rungs(a):
    """A's size rungs, those of the board's own rules without a last one that has only its via smaller than the class's, by
    less than a step of the grid the board routes on: between two such vias stands no track that had no place before."""
    its = a.get('size_rungs') or [dict(name='floor', clearance=a.get('clearance'), track=a.get('track'))]
    return [r for r in its if 'via' not in r or r['track'] < a['track'] - 1e-9 or a['via'] - r['via'] >= a.get('grid', GRID_COARSE) - 1e-9]


def route_rungs(a):
    """The rungs of the route step, each run from the board the step started on
    and only while nets stay open after the one before, the best board of all
    shipped: A's size rungs.

    Where an inner layer's pours are supplies' alone (A's 'supply_layers') the
    first is `priced`: that layer open to every pass at SUPPLY_LAYER_COST. A
    track cuts such a pour, and the pads it parts from it are joined again by
    the pass that laid it. The signals then fill the layer, and a net left
    open may need it empty: at the narrower sizes it is a plane as the
    ground's is, unless the plan says otherwise (route_passes.by_the_plan).
    Not for the fanouts, nor for the pairs: a pair
    keeps to layers with whole planes beside them.

    After a kept bus step ('after_bus') the first rung is `priced` too, and has the ground
    planes at GROUND_AFTER_BUS_COST in every pass, on a board with no layer of
    supplies as well; the rungs after it cross them at PLANE_FALLBACK_COST."""
    sizes = size_rungs(a)
    # (the plan is written before the bus step runs: it takes a step it means to run as kept)
    bus = a.get('bus') or {}
    after = a.get('after_bus', bool(bus.get('buses') and not bus.get('missing')) and any(float(c) < 0 for c in a.get('layer_costs') or ()))
    rungs = [dict(sizes[0], priced=True), *sizes[1:]] if after or a.get('supply_layers') else sizes
    if supplies_give_way(a):
        rungs = [rungs[0], *(dict(r, narrow=True) for r in rungs[1:] or [dict(rungs[0], name='narrow', only_on=True)])]
    last = {k: v for k, v in rungs[-1].items() if k != 'only_on'}
    return [*rungs, dict(last, name='classes', cut=True)] if a.get('classes_apart') else rungs


def supplies_give_way(a):
    """Whether A has a supply that nothing but RAIL_WIDTH makes wider than the board's other nets: each rung after the first asks for it at their width
    (`narrow`), and where the board has no narrower sizes there is a rung for that alone, which goes on from the best board and lays
    nothing anew (`only_on`). A tenth of a millimetre more on each of six supplies cost a dense
    two-layer board two of its last nets; but no supply loses it on a board that closes without. The finishing step asks for the full width again (finish_rails)"""
    least = a.get('power_narrow') or {}
    return any(least.get(n, math.inf) < rail_width(a, n) - 1e-9 for n in a.get('power_nets') or ())


def rung_costs(a, rung, layers, costs):
    """What LAYERS cost RUNG's first pass: COSTS, but for a `priced` rung's supplies' layers and ground planes (route_rungs)"""
    if not rung.get('priced'):
        return costs
    return [f'{SUPPLY_LAYER_COST:g}' if l in a.get('supply_layers', ()) else
            f'{GROUND_AFTER_BUS_COST:g}' if a.get('after_bus') and float(c) == PLANE_FALLBACK_COST else c for l, c in zip(layers, costs)]


def rung_text(r):
    """A rung's sizes as the plan and the log say them"""
    return f"{r['clearance']:g} mm clearance, {r['track']:g} mm track" + (f", via {r['via']:g}/{r['drill']:g}" if r.get('via') else '') + (
        ', the supplies as narrow as the other nets' if r.get('narrow') else '') + (
        ", the net classes that ask more than the board's ordinary nets at that clearance too" if r.get('cut') is True else
        f", {len(r['cut'])} net(s) of such net classes at that clearance too" if r.get('cut') else '')


def route_tags(a):
    """The route passes' step tags, one list per rung (route_rungs): 'route',
    'route_p2', ... for the first, 'route_<rung>', 'route_<rung>_p2', ... for
    each one after it (#2021); none for one that only goes on from the best board (on_tag)."""
    out = []
    for k, r in enumerate(route_rungs(a)):
        head = 'route' if k == 0 else f"route_{r['name']}"
        out.append([head + (f'_p{i + 1}' if i else '') for i in range(0 if r.get('only_on') else ROUTE_PASSES)])
    return out


NEARER = 'route_nearer'                        # the pass with the nets alone whose class's distance closes an open net's way no farther off than any other (route_passes)
PLAN_LEAVES = 0.1            # the first pass on the board's own rules, where they allow finer sizes: with more than this share of the nets, or twelve, left without a route by its plan the rest is the finer
#                              sizes' at once (route.py's KICAD_PLAN_LEAVES; route_passes)
LAST_PASSES = ('route_on', 'route_last')       # the passes from the best board once every other is done (route_passes; a second of a kind: '.._n2')
UNPAIRED = 'route_unpaired'                    # ...and the one after them, a pair given up whole


def on_tag(r):
    """The tag of the pass the narrower rung R begins with, from the best board so far"""
    return f"route_{r['name']}_on"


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


def finest_sizes(a):
    """The finest sizes any pass of the route step draws, as ways_on's questions take them"""
    rungs = route_rungs(a)
    return dict(track=min(r['track'] for r in rungs), clearance=min(r['clearance'] for r in rungs),
                via=rungs[-1].get('via', a['via']), drill=rungs[-1].get('drill', a['drill']), grid=later_grid(a),
                **({'own_rules': True} if a.get('board_rules') else {}))


def first_grid(a):
    """The grid of a route pass that routes every net anew, the first at each size: the coarse one on a board of many nets, whatever its pins ask. A single row of pins whose pitch is no whole number of its steps put every net of the
    board on the fine one, where the plan of 300 to 800 nets together took five to twenty minutes of the hour; on the coarse one it takes a third. It leaves a few nets more out, and those have
    the fine grid in the passes after it: 17 boards ended with as many nets joined, as many vias, in 0.6 of the time."""
    return a.get('first_grid') or a['grid']


def chain_grids(board, board_rules=False):
    """(the grid of the chain's first route pass, that of its later ones) on BOARD as it stands, every part where it is: what the bus step plans on, and what it asks a pad's way out on"""
    a = analyze(board, board_rules=board_rules, keep_placement=True, bus_step=False, lengths=False)
    return first_grid(a), later_grid(a)


def later_grid(a):
    """The grid of the passes after a first one: the fine one where the tracks lie farther apart on the coarse (analyze)"""
    return min(a['grid'], a.get('later_grid') or a['grid'])


def route_passes(ch, a, L, costs, effort_factor=2.0, finish=False, rip=(), reroute=(), pairs=None):
    """6. route every net at the chain's first size rung, and once more on the
    result while nets are open and the effort stays within budget
    (ROUTE_PASSES). Only the first pass keeps signals off
    the ground planes; the second may cross them at PLANE_FALLBACK_COST, so
    a plane carries only what could not route without it. A supply's own layer
    is open to every pass of the first rung at SUPPLY_LAYER_COST, and a plane
    to the others (route_rungs).

    While nets stay open, the whole step is routed again from the board it
    started on at each narrower size rung (#2021: the plan skill's congestion
    escalation on aspirational rules, standard tier -> fab floor), with passes of its own,
    and a board ships only when it ranks above the best so far: a narrower
    rung that does not complete more ships nothing. A rung that would route
    exactly as the one before it (rung_repeats, and the same arguments but
    the ceiling) is not run. The REROUTE nets are first
    ripped and routed again on their own. Returns (chain, best board or None,
    its grade or None).

    FROM THE BEST BOARD, AS LONG AS THAT JOINS HALF. A narrower rung begins with
    a pass that goes on from the best board so far, where one of the nets open on
    it has a way there at the rung's sizes, as it stands (Chain.ways_from): such
    a pass joins it in the time of a second pass, and leaves every other net at
    the wider sizes. After one that joined half of the open nets or more the next
    goes on from what it laid; after one that joined fewer the step is routed
    anew: that came to fewer on four of ten such boards, and on one of seven
    after the others. Where one joined none though a net had its way, the ground
    round that net's pads is cleared as well (below) before the step is routed
    anew: laid anew first, it took 210 s for nothing on one board, 246 on
    another, and a pass of 20 s from the best board then closed each. Where no
    net has a way no pass from there joined any, and the step is routed anew at
    once. The number of open nets tells nothing: one of nine was as soon joined
    as one alone, and seven could be none.

    SEVERAL HAVE TO MOVE AT ONCE. A net that other tracks shut in has no way on
    that board, and the router, which lifts one net at a time for another, finds
    none: with one of two tracks round a pad gone the other still stands there.
    So what the chain has laid within 2 mm of such pads is taken up, where that
    gives the net its way (never what no pass moves, nor a track of the board the
    chain began with), and the pass plans it all together with the shut-in net.
    So begins every pass that goes on from a board with nets open: the second of
    each rung (at the sizes of the first it closed 12 of 29 boards so, and one
    without), the one a narrower rung begins with, the first of --finish. Where
    there is nothing to take up the second pass goes on from the board as it
    stands. With every pass done two more go on from the best board so
    (LAST_PASSES), and UNPAIRED after them; and all three once more where they
    have joined half of the open nets or more.

    THE FIRST PASS IS LIGHT WHERE ITS PLAN LEAVES MANY NETS OUT and finer sizes
    follow, on the board's own rules (A's `board_rules`; PLAN_LEAVES): what its
    plan has is laid, each other net asked once, and the finer sizes go on from
    that board at once. Its rescues took three to ten times as long as the plan
    there, and what they left was asked for again at the finer sizes anyway.

    A PASS THAT CANNOT COME TO FEWER OPEN NETS ENDS BY ITS OWN PLAN. Every pass
    but the first counts only with fewer than the best board has, and begins
    with a plan of all its nets together, made in seconds. Where that leaves
    more of them than were open with a way only over ground another route keeps,
    it ends there (Chain.run's FEWER, plan_together.plan_run): the search after
    it has no ground to add. Of 27 such passes two came to fewer, each with
    nine nets open or more. What the plan leaves for another reason (no way on
    its grid, a route laid as far as it reaches, a supply pad without a via) is
    often joined after it and does not count -- but for a pass that routes the
    step anew: that one joins as many nets after its plan as it cuts elsewhere,
    and ends where the plan leaves out PLAN_OVER nets more than are open. A rung
    whose first pass ends so has no second.
    THE NETS ONE AFTER THE OTHER. Where a pass with the ground round the pads of
    several shut-in nets cleared ends so, they ask for more room together than
    there is. So they are taken one by one, the one with the least to take up
    first: the plan is asked, in seconds, with the ground of that one alone
    cleared (plan_leaves), and the first with which it leaves fewer nets open
    than are has the pass. Three nets open, all at once left five of forty
    without ground; with that of one of them alone the pass came to one open.
    Where none does, the second pass at the first sizes goes on from the board
    as it stands.

    A PAIR IS NOT WORTH A NET, BUT ONLY THE STRETCH OF IT THAT IS IN THE WAY.
    PAIRS: {'laid': the nets (P, N) of each pair the pair step laid coupled,
    'before': the board that step was given}; with --finish the pairs of the
    chain before this one, and the board it started from, where --given names
    it. No pass moves a routed pair.
    Where a net has a way from the best board only without the stretch of a pair
    round one of its pads (geometry_utils.stretch), that stretch is taken up, and the
    pass joins the pair's two lines there with every other net. Such a board
    ships only with fewer open nets; as many, and the pair stays whole. Before a
    rung is routed anew that is done only for a net that no order of routing
    joins with the pair in place: of the others the step laid anew joined one in
    two with the pair whole. When every pass is done, from the best board of
    all, for any.
    WHOLE ONLY WHEN THAT DID NOT DO EITHER (UNPAIRED). A pair takes the room of more
    than one net along its whole way, and where many are open the stretch round
    one pad is not what lacks. With a net open after every pass, one is taken up
    whole, its two nets routed as single ones, and a pass goes on from the best
    board, or from the best of another size with as many nets open: the pair
    without which the plan of that pass leaves the fewest nets open, and fewer
    than are (plan_leaves). On the three boards where one was named so the pass
    came to what the plan had said or to less. It ships only with fewer nets
    open. Never a pair with a track of the given board or a locked one, nor one
    recorded as matched in length or with an impedance, nor a fast one: a
    memory's strobe or clock, PCIe, USB, MIPI, Ethernet and the like do no work
    as two single tracks (Chain.pairs_to_give_up). A net may stay open for that."""
    rungs = route_rungs(a)
    tags = route_tags(a)

    def base_for(r, alone=()):
        """...of a pass at R's sizes that routes every net anew: it goes by the first grid"""
        b = ['{IN}', '{OUT}', '--nets', '*', '--no-bga-zones',
             *_rules_args({**a, 'classes_cut': r.get('cut') and cut_classes(a, r['clearance'], ch.work, r['cut'])}, r['clearance']),
             '--track-width', str(r['track']),
             '--via-size', str(r.get('via', a['via'])), '--via-drill', str(r.get('drill', a['drill'])),
             '--grid-step', str(first_grid(a))]
        if a.get('board_rules'):
            # the board's own rules: --track-width sizes the Default class,
            # every other class routes at its own width, and a power net of
            # such a class at its rail width (rail_width, which counts the
            # class width already)
            b.append('--class-track-widths')
        if a['power_nets']:
            b += ['--power-nets', *[a['globs'][n] for n in a['power_nets']],
                  '--power-nets-widths',
                  *[f"{(a['power_narrow'] if r.get('narrow') else {}).get(n) or rail_width(a, n):g}" for n in a['power_nets']]]
        if a.get('net_priority'):
            # --net-priority: the nets it names route earlier and are ripped
            # later, in every route pass, rip-up on for all
            b += ['--net-priority', *a['net_priority']]
        if a['congested']:
            b += ['--max-ripup', '5']
        if rip or alone:                # (ALONE: the nets of the pairs taken up whole)
            b += ['--rip-existing-nets', *rip, *alone]
        return b

    def later(r, alone=()):
        """The arguments of every pass at R's sizes but the first: it may cross the planes, and goes by the later grid"""
        b = base_for(r, alone)
        b[b.index('--grid-step') + 1] = str(later_grid(a))
        return _later_args(b + ['--layers', *L, '--layer-costs', *[
            str(PLANE_FALLBACK_COST) if float(c) < 0 else c for c in rung_costs(a, r, L, costs)]], getattr(ch, 'env', None))

    groups = a.get('route_groups') or []

    def route_pass(args, tag, fewer=None, parent=None, anew=False):
        """One route pass from the current board: one call, or -- when a
        .kicad_dru clearance rule keeps groups of nets apart -- one call per
        route group, each from the board the one before laid (one call would
        price every net at the widest clearance any of them needs, walling in
        nets the rule does not bind). The first call keeps the planned TAG, the
        others are added under it. Every call but the pass's last passes
        --defer-audits: the last runs the end-of-run audits once, over what
        all of them laid. FEWER: the pass counts only with fewer nets open than
        that, and ends by its own plan where this leaves more without ground
        (Chain.run). Returns the pass's board or None, with
        ch.last_iterations summed over its calls and the current board back
        where the pass started, as for one call."""
        if not groups:
            return ch.run('route', args, tag, parent=parent, hold=True, fewer=fewer, anew=anew)[0]
        start, out, its = ch.cur, None, None
        for j, nets in enumerate(groups):
            last = j == len(groups) - 1
            o, _, _ = ch.run('route', args[:2] + ['--nets', *nets] + args[4:]
                             + ([] if last else ['--defer-audits']),
                             tag if j == 0 else f'{tag}_g{j + 1}',
                             parent=parent if j == 0 else tag,
                             hold=j == len(groups) - 1, fewer=fewer, anew=anew)
            if ch.ended:
                out = None
                break
            if ch.last_iterations is not None:
                its = (its or 0) + ch.last_iterations
            if o:
                out = ch.cur = o
        ch.cur, ch.last_iterations = start, its
        return out

    def skip_from(k, i, why):
        """Skip rung K's passes from I on, and every later one."""
        if a.get('classes_apart'):
            ch.skip(NEARER, why)
        for j in range(k, len(tags)):
            for tag in ([on_tag(rungs[j])] if j > max(k, 0) else []) + tags[j][i if j == k else 0:]:
                ch.skip(tag, why)
        for tag in (*LAST_PASSES, UNPAIRED):
            ch.skip(tag, why)
    finest = finest_sizes(a)
    told = set()

    def nothing_to_close(board, g, now):
        """Why no pass from BOARD, the one the step starts from, can better the open nets of grade G, that of the board NOW: none has a way past what no
        pass moves, whatever is routed first (Chain.no_way), and what else is apart of them is joined. '' while one has -- one that the pair step's own
        pairs alone wall in has: a later pass takes up the stretch round its pad (goes_on)."""
        shut = ch.no_way(board, g['open_nets'], finest)
        laid = [p for p in (pairs or {}).get('laid') or () if not finish]
        if shut and laid:
            free = ch.ways_from(board, sorted(shut), laid, finest, True, since)['way']
            shut = {n: why for n, why in shut.items() if n not in free}
        for n in sorted(set(shut) - told):
            print(f"  no order of routing closes {n}: {shut[n]}", flush=True)
        told.update(shut)
        if len(shut) != g['open'] or any(k > 1 for k in ch.still_apart(now, sorted(shut), finest).values()):
            return ''
        return f"no order of routing closes what is open: {', '.join(sorted(shut))}"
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
        why = 'the input has no open net' if g['open'] == 0 else nothing_to_close(ch.cur, g, ch.cur)
        if why:
            skip_from(0, 0, why)
            return ch, ch.cur, g
    if reroute:
        # A net whose new route lays no copper gets its old copper back, and
        # the passes below route whatever is left open.
        its = base_for(rungs[0])[4:]
        its[its.index('--grid-step') + 1] = str(a['grid'])
        out, _, _ = ch.run('route', ['{IN}', '{OUT}', '--nets', *[a['globs'][n] for n in reroute],
                                     '--force-reroute', *its, '--layers', *L,
                                     '--layer-costs', *costs], 'reroute_pairs',
                           parent='diffpairs')
        ch.accept(out)
    start = ch.cur

    def runs_as(k):
        """rung K's passes' arguments, but the clearance ceiling's value
        (rung_repeats reads that)"""
        b = list(base_for(rungs[k]))
        if '--clearance-ceiling' in b:
            b[b.index('--clearance-ceiling') + 1] = None
        return b

    def repeats(k):
        """whether rung K would route exactly as the one before it"""
        return k and rungs[k - 1].get('priced') == rungs[k].get('priced') and runs_as(k) == runs_as(k - 1) and rung_repeats(
            start, rungs[k - 1], rungs[k], a)

    def by_the_plan(k, r):
        """R, the narrower rung K: `priced` as the first is where its plan leaves fewer nets out with the supplies' own layer open to signals. Shut,
        that ground is free for a net the first sizes left open; but where the signals have no room without it, they shut in more than it
        lets out. The plan of the first pass is asked both ways, and the pass lays the one taken (plan_together._asked_for); of two alike the layer stays shut.
        None WHERE THAT PASS WOULD END BY ITS PLAN: with the layer open it leaves out more than are open on the best board and PLAN_OVER, and PLAN_SHORT of them, which its rounds may still join
        when they go on. (Of 55 such passes 32 ended so, after both questions and the plan once more: five minutes a board)"""
        its = [l for l, c in zip(L, costs) if float(c) < 0 and l in a.get('supply_layers', ())]
        if not its or runs_as(k) == runs_as(k - 1):
            return r
        asks = lambda q: ch.plan_leaves(start, base_for(q) + ['--layers', *L, '--layer-costs', *rung_costs(a, q, L, costs)], short=True)         # noqa: E731
        free = asks(dict(r, priced=True))
        if free is None:
            return r
        free, was = len(free['left']), best[0]['open'] if best and best[0] else None
        if was is not None and free > was + routing_defaults.PLAN_OVER + routing_defaults.PLAN_SHORT:
            why = f"the plan of every net at the {r['name']} sizes leaves {free} net(s) out, and {was} are open: it would end by that plan"
            print(f"  {why}", flush=True)
            for tag in tags[k]:
                ch.skip(tag, why)
            return None
        shut = asks(r)
        if shut is None:
            return r
        shut = len(shut['left'])
        ch.decide(tags[k][0], True, f"{', '.join(its)}, the supplies' own, {f'open to signals at {SUPPLY_LAYER_COST:g}' if free < shut else 'kept for them'} at the {r['name']} sizes: the plan leaves "
                                    + (f"{free} net(s) out with it open and {shut} without" if shut else 'no net out so'), nets_out={'open': free, 'shut': shut} if shut else {'shut': 0})
        print(f"  {ch.decisions[-1]['why']}", flush=True)
        return dict(r, priced=True) if free < shut else r

    def graded(out):
        """The grade of the board a pass laid; None where a checker could not grade it, which ships only where there is no other"""
        nonlocal best
        g = ch.grade(out)
        ch.steps[-1]['grade'] = g
        if g is None:
            if best is None:           # still the routed board, just ungraded
                best = (None, out)
                ch.accept(out)
            ch.end_step(result='routed, but a checker could not grade it',
                        grade=None, kept=best[1] == out)
        else:
            print(f"  {os.path.basename(out)}: {g['open']} open, {drc_phrase(g)}",
                  flush=True)
        return g

    def kept(g, out, tag, ref, fewer=False):
        """Whether pass TAG's board OUT, graded G, ranks above REF, the best board it is measured by (FEWER: only with fewer nets
        open); said, and the best of all where it ranks above that"""
        nonlocal best
        if ref is not None and ref[0] is not None and not (g['open'] < ref[0]['open'] if fewer else _improves(g, ref[0])):
            print(f"  not kept: no better than {os.path.basename(ref[1])} "
                  f"({ref[0]['open']} open, {ref[0]['drc']} DRC)", flush=True)
            ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: not kept",
                        grade=g, kept=False)
            ch.decide(tag, False,
                      f"{g['open']} open, {g['drc']} DRC is no better than "
                      f"{os.path.basename(ref[1])} ({ref[0]['open']} open, "
                      f"{ref[0]['drc']} DRC)")
            return False
        if best is None or best[0] is None or _improves(g, best[0]):
            best = (g, out)
            if a.get('classes_apart'):           # (every step after it too: the board has copper inside)
                r = made.get(out) or {}
                a['classes_cut'] = r.get('cut') and cut_classes(a, r['clearance'], ch.work, r['cut'])
            ch.accept(out)
            ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: best so far",
                        grade=g, kept=True)
            if ch.stands:
                ch.stands.takes(ch, g, out)
        else:
            ch.end_step(result=f"{g['open']} open, {g['drc']} DRC: best at these "
                               f"sizes, not above {os.path.basename(best[1])}",
                        grade=g, kept=False)
        return True
    made = {}                          # ({a board: the sizes of the pass that laid it, with the nets of a net class that came nearer for it, or for one it goes on from})
    tried = {}                         # ({a board a pass went on from, the sizes, what was taken up for it (laid_from's KEY): whether it ended by its own plan})
    given_up = ch.given_up = {}        # ({a board: the pairs (P, N) taken up whole for it, or for one it goes on from})
    # (the board that has no track of the chain's: what it has as well is not taken up)
    since = getattr(ch, 'given' if finish else 'baseline', None)

    def whole(board):
        """The pairs (P, N) the pair step laid that stand as pairs on BOARD"""
        return [p for p in (pairs or {}).get('laid') or () if tuple(p) not in given_up.get(board, ())]

    asked = {}                         # (what the plan leaves open on a board without some copper: plan_leaves)

    def plan_leaves(board, args, nets, before, take, near=None):
        """THE NETS THE PLAN OF A PASS WITH ARGS LEAVES OPEN from BOARD without the copper of TAKE that BEFORE does not have (NEAR: take_up_laid's), those of the
        open NETS it is not made for among them (Chain.plan_leaves: seconds, where the pass takes minutes); None where it cannot be asked"""
        key = json.dumps([board, args, sorted(take), near and sorted(near.items())])
        if key not in asked:
            with tempfile.TemporaryDirectory(dir=getattr(ch, 'work', None)) as tmp:
                quiet = types.SimpleNamespace(work=tmp, n=0, end_step=lambda: None, decide=lambda *_a, **_k: None)
                at = take_up_laid(quiet, before, board, sorted(take), 'asked', '', near=near, said=lambda *_a: '')
                got = ch.plan_leaves(at, args) if at != board else None              # (nothing of theirs to take up)
            asked[key] = None if got is None else {*got['left']} | ({*nets} - {*got['nets']})
        return asked[key]

    def ways(r, g0, board, laid=(), last=False, left=False):
        """What ch.ways_from says of the nets open on BOARD, graded G0, at R's sizes"""
        cut = r.get('cut')
        return ch.ways_from(board, g0['open_nets'], laid, dict(asked_at(r), **({'nearer': list(cut or ())} if a.get('classes_apart') and cut is not True else {})), last, since, left)

    def asked_at(r):
        """R's sizes as the questions of ways_on take them"""
        return dict(track=r['track'], clearance=r['clearance'], via=r.get('via', a['via']), drill=r.get('drill', a['drill']), grid=later_grid(a),
                    **({'own_rules': True} if a.get('board_rules') else {}))

    waits = {}                         # ({a board and sizes: what whose_distance says of it})

    def nearer_for(r, g0, board):
        """The nets without whose net class's distance the nets open on BOARD, graded G0, have their way at R's sizes (Chain.whose_distance), by name; [] where the question names none"""
        key = board, json.dumps(asked_at(r), sort_keys=True)
        if key not in waits:
            waits[key] = its = ch.whose_distance(board, g0['open_nets'], asked_at(r))
            for n, theirs in its.items():
                print(f"  {n}: a way where {', '.join('it' if m == n else m for m in theirs)} come(s) nearer than the net class asks", flush=True)
        return sorted({m for theirs in waits[key].values() for m in theirs})

    def grounds(g0, board, got, args, alone, key):
        """THE GROUND TO CLEAR on BOARD, graded G0, for a pass with ARGS, {net: [(x, y)]} (GOT: ways' answer): that of all the shut-in nets at once, and where that pass has
        ended by its own plan and ALONE, that of one of them, the nets taken one after the other, the one with the least to take up first: the first with whose
        ground the plan leaves fewer nets open than are (plan_leaves; PLAN_ASKED of them). Side by side in one place several ask for more room than there is.
        None that a pass had before. (..., the one net)"""
        if key(got['ground']) not in tried:
            yield got['ground'], None
        of = (got.get('of') or {}) if alone else {}
        for n in sorted(of, key=lambda n: (len(of[n]), n))[:routing_defaults.PLAN_ASKED]:
            left = plan_leaves(board, args, g0['open_nets'], since, of[n], of[n]) if key(of[n]) not in tried else None
            if left is not None and len(left) < g0['open']:
                yield of[n], n
                return

    def cleared(board, ground, tag, of=None):
        """The board pass TAG starts from: BOARD without that GROUND (OF: the one net it is cleared for)"""
        near = {n: [tuple(q) for q in at] for n, at in ground.items()}
        pads = len({q for at in near.values() for q in at})
        return take_up_laid(ch, since, board, list(near), 'ground_cleared', tag, near=near, said=lambda nets, n_s, n_v: (
            f"the tracks within {routing_defaults.GIVE_WAY_REACH:g} mm of {pads} pad(s) of {of or 'the nets left open'} taken up "
            f"({n_s} track(s), {n_v} via(s) of {len(nets)} net(s)): they shut {'it' if of else 'them'} in, and one net at a time gives no way; "
            f"this pass plans them all together" + (', and its plan leaves fewer nets open so than are' if of else ''))) if near else board

    def laid_from(g0, board, got, args, row, fewer, alone, key):
        """The board of a pass with ARGS from BOARD without the ground to clear there (GROUNDS; KEY: a ground's place in TRIED), None where each ended by its own
        plan or it failed; its tag, None where there was none to run"""
        out = tag = None
        for ground, of in grounds(g0, board, got, args, alone, key):
            tag, parent = row_tag(row)
            ch.cur = cleared(board, ground, tag, of)
            out = route_pass(args, tag, fewer, parent)
            tried[key(ground)] = ch.ended
            if not ch.ended:
                break
        return out, tag

    def key_of(r, board, without=()):
        """... for a pass from BOARD at R's sizes, those stretches of pairs taken up as well"""
        return lambda ground: (board, r['track'], r['clearance'], r.get('via'), json.dumps([r.get('cut'), r.get('narrow'), list(without), ground]))

    def row_tag(row):
        """(the tag of the next pass under the planned ROW, the row it is shown under where that is not its own)"""
        n_ = sum(q == row or q.startswith(row + '_n') for q in ch.started)
        return (f'{row}_n{n_ + 1}', row) if n_ else (row, None)

    def goes_on(r, row, left=False, last=False, alone=False):
        """ONE PASS FROM THE BEST BOARD OF ALL at R's sizes, under the planned ROW, where that gives a net open on it a way: as it stands,
        with the ground round its pads cleared, or without the stretches of pairs that keep it from one. LEFT: a pass has left the nets
        open that have a way as it stands, so only where something is taken up for them; LAST: a pair for any net; ALONE: grounds'. The
        grade of what it laid where that is the best board now, else None"""
        if best is None or best[0] is None:
            ch.skip(row, 'there is no graded board to go on from')
            return None
        g0, board = best
        if r.get('cut') is True:                             # (those alone that an open net waits for, where the question names them)
            r = dict(r, cut=nearer_for(r, g0, board) or True)
        nearer = (made.get(board) or {}).get('cut')          # (what came nearer on that board stays so)
        if nearer and r.get('cut') is not True:
            r = dict(r, cut=True if nearer is True else sorted({*nearer, *(r.get('cut') or ())}))
        got = ways(r, g0, board, whole(board), last, left)
        gives, key, before = bool(got['without'] or got['ground']), key_of(r, board, got['without']), 'a pass at these sizes went on from there before'
        had = tried.get(key(got['ground']))
        why = ('no net left open has a way on the best board' if not got['way'] else
               'nothing to take up on the best board gives a net left open a way' if left and not gives else
               before if had is False or had and not (alone and got.get('of')) else
               'the next pass starts from that board' if board == start and not gives else '')
        if why:
            ch.skip(row, why)
            return None
        print(f"  {', '.join(got['way'][:6])}{', ..' * (len(got['way']) > 6)}: a way on {os.path.basename(board)} at these sizes "
              f"({rung_text(r)})" + ('' if had else ': a pass goes on from there'), flush=True)
        on = board
        if got['without']:
            near = {}
            for p, n, at in got['without']:
                for x in (p, n):
                    near.setdefault(x, []).extend(map(tuple, at))
            words = ', '.join(dict.fromkeys(f"{p}/{n}" for p, n, _at in got['without']))
            on = take_up_laid(ch, pairs['before'], board, list(near), 'pair_stretches', 'diffpairs', near=near, said=lambda _nets, n_s, n_v: (
                f"{words}: the stretch round a pad of a net left open taken up ({n_s} track(s), {n_v} via(s)), which has a way only without "
                f"it; the pass from the best board joins the two lines there again"))
        out, tag = laid_from(g0, on, got, later(r), row, g0['open'], alone, key)
        if not tag:
            ch.skip(row, before)
        made[out] = r
        g = graded(out) if out else None
        if g is None or not kept(g, out, tag, (g0, board), fewer=bool(got['without'])):
            return None
        ch.starts.append((g, out))
        if board in given_up:
            given_up[out] = given_up[board]
        return g

    def come_nearer():
        """A FEW PLACES DO NOT COST A WHOLE RUNG. A net class that asks more clearance than the board's ordinary nets keeps it, and a net may stay open for it: its own
        distance, or that of a net beside its way. Before the whole step is routed again at a finer size, those nets alone come as near as any other (ways_on.whose_distance:
        without whose distance the open nets have their way), at the sizes of the best board, in one pass from there. On two boards that took one net and two nets nearer and
        12 and 36 s; every finer size and then every net of every such class came to 6 and 4 nets nearer and some 400 and 650 s. What stays open has the finer sizes, and then
        those nets near that it waits for there (goes_on); every net of such a class only where the question names none, or the whole board is routed anew"""
        if best is None or best[0] is None:
            return ch.skip(NEARER, 'there is no graded board to go on from')
        r = made.get(best[1]) or rungs[0]
        its = nearer_for(r, *best)
        if not its:
            return ch.skip(NEARER, "no open net waits for a net class's distance alone")
        goes_on(dict(r, name='nearer', cut=its), NEARER)

    def unpaired(r):
        """THE LAST OF ALL, from a board without one of the pairs the pair step laid, whole, its two nets routed as single ones. Which, the plan of the pass says
        (plan_leaves): the one without which it leaves the fewest nets open, and fewer than are; of two alike the shorter. The board is the best one or, where
        no pair helps there, another start's with as many nets open: which nets are open differs, and one start's have a pair in their way where the other's
        have none. One such pass from a board: where it does not keep the plan's word, what stays open does so for a reason the plan does not see, and its word for the next pair is worth no more (44
        passes after a first in vain, two minutes each, joined nothing)"""

        def args(own):
            return later(r, [a['globs'][n] for n in own if n in a['globs']])

        def left(g0, board, its):
            own = [n for p in its for n in p]
            return plan_leaves(board, args(own), g0['open_nets'], pairs['before'], own)

        def seen(g0, board):
            """The open nets that the plan leaves open while every pair stands. One that it takes for joined, though the passes have left it open, is open for a reason it does not see: that it is
            joined without a pair is no promise (two pads of a ground no pour reaches: seven passes of four minutes on one board, none with fewer open)"""
            key = json.dumps([board, 'as it stands'])
            if key not in asked:
                got = ch.plan_leaves(board, args(()))
                asked[key] = {*g0['open_nets']} if got is None else {*g0['open_nets']} & {*got['left']} | {*g0['open_nets']} - {*got['nets']}
            return asked[key]

        def few(g0, board, may):
            """Of the pairs MAY those to ask for one by one: none where every open net stays open without the lot of them; as long as they are more than PLAN_ASKED, the
            half without which the plan leaves the fewer of the open nets open, none where all stay open without either"""
            def stay(its):
                got = left(g0, board, its)
                return g0['open'] if got is None else len({*g0['open_nets']} & got)
            if len(may) > 2 and stay(may) == g0['open']:
                return []
            while len(may) > routing_defaults.PLAN_ASKED:
                n_, may = min(((stay(half), half) for half in (may[::2], may[1::2])), key=lambda q: q[0])
                if n_ == g0['open']:
                    return []
            return may
        first, blind, p = best, False, None
        n_ = first[0]['open'] if first and first[0] else 0
        for g0, board in [first, *(s for s in ch.starts if s[0]['open'] == n_ and s[1] != first[1])] if n_ else []:
            may = list(map(tuple, ch.pairs_to_give_up(board, whole(board), since))) if whole(board) else []
            if may and not seen(g0, board):
                blind = True
                continue
            for q in few(g0, board, may):
                got = left(g0, board, [q])
                if got is not None and len(got) < n_:
                    n_, p = len(got), q
            if p:
                break
        if p:
            on = g0, board
            tag, parent = row_tag(UNPAIRED)
            ch.cur = take_up_laid(ch, pairs['before'], board, list(p), 'pairs_as_singles', 'diffpairs', said=lambda _nets, _t, _v: (
                f"{'/'.join(p)}: a net is open after every pass, and without this pair the plan leaves {n_} open for {g0['open']}; the last pass goes on from "
                f"{os.path.basename(board)} without it, its nets routed as singles"))
            out = route_pass(args(p), tag, g0['open'], parent)
            made[out] = r
            g = graded(out) if out else None
            if g is not None and kept(g, out, tag, on, fewer=True):
                ch.starts.append((g, out))
                given_up[out] = [*given_up.get(board, []), p]
        why, held = 'the plan leaves no fewer nets open without any one of the pairs that may be given up', getattr(ch, 'held_pairs', None) or {}
        if blind:
            why = 'the plan takes what is open for joined with every pair in place: what keeps it open is none of them'
        if held and best is first and first and first[0]:
            its = [f"{'/'.join(p)}, {what}" for p, what in sorted(held.items())]
            why += (f"; {', '.join(first[0]['open_nets'][:3])}{', ..' * (len(first[0]['open_nets']) > 3)} stay(s) open rather than one of the fast ones: "
                    f"{'; '.join(its[:3])}" + (f'; and {len(its) - 3} more' if len(its) > 3 else ''))
            print(f'  no pair given up: {why}', flush=True)
        ch.skip(UNPAIRED, why)

    def turned():
        """THE PASSES AT THE FIRST SIZES ARE DONE. With a net open the second chain, the one with the bus step, runs here, before a finer size is tried, where the run
        was asked for one (--bus-step-too) and the board has a bus (WithTheBuses.turn): whether that chain's board is whole, so that this one ends"""
        w = ch.buses
        return bool(w and best and best[0] and best[0]['open'] and w.turn(Routed(ch, w.a, w.plan, w.work, best[1], best[0]), finer=True))
    done, ch.starts = False, []        # (STARTS: the best board of every rung and its grade: ship_by_supplies)
    ch.finer_follows = tags[0][0] if a.get('board_rules') and not finish and any(not repeats(k) for k in range(1, len(rungs))) else None
    for k, r in enumerate(rungs):
        if repeats(k):
            why = (f"it routes as the {rungs[k - 1]['name']} sizes did: every net "
                   f"class is at or under {r['clearance']:g} mm already")
            print(f"  {r['name']} sizes not routed: {why}", flush=True)
            for tag in [on_tag(r), *tags[k]]:
                ch.skip(tag, why)
            continue
        if k and turned():
            done = True
            break
        if k:
            if k == 1 and r.get('cut'):
                come_nearer()
            # first from the best board: one that joins half of the open nets or more is followed by another
            row = on_tag(r)
            while not (best and best[0]) or best[0]['open']:
                was = best[0]['open'] if best and best[0] else 0
                if not (goes_on(r, row) or goes_on(r, row, left=True)) or 2 * best[0]['open'] > was or not best[0]['open']:
                    break
            if k == 1 and a.get('classes_apart') and not r.get('cut') and best and best[0] and best[0]['open']:
                come_nearer()
            if best and best[0] and not best[0]['open']:
                skip_from(k, 0, 'no open net left')
                done = True
                break
            if r.get('only_on'):
                continue
            why = best and best[0] and nothing_to_close(start, *best)
            if why:
                skip_from(k, 0, why)
                done = True
                break
            # the narrower rung routes the whole step again, from its start
            print(f"  {len(best[0]['open_nets']) if best and best[0] else '?'} net(s) "
                  f"open: routing every net again at the {r['name']} sizes ({rung_text(r)})", flush=True)
            ch.cur = start
            r = by_the_plan(k, r)
            if r is None:
                continue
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
            args = later(r) if i else base_for(r) + ['--layers', *L, '--layer-costs', *rung_costs(a, r, L, costs)]
            fewer = min((b[0]['open'] for b in (best, rung_best) if b and b[0]), default=None)
            # (a pass that goes on from a board with nets open: with the ground round their pads cleared, where that gives one its way)
            on = rung_best if i else best if finish and not k else None
            got = ways(r, *on) if on else None
            if i and got.get('none'):
                for tag in passes[i:]:
                    ch.skip(tag, f'no net left open has a way on the board of {passes[i - 1]}, nor one with the ground round its pads cleared')
                break
            tag, out = passes[i], None
            if got and got['ground']:
                out, tag = laid_from(*on, got, args, tag, fewer, not k, key_of(r, on[1]))
            if not (got and got['ground']) or ch.ended and not k:     # (none to clear; at the first sizes, no room with any cleared: from the board as it stands)
                ch.cur = on[1] if on else ch.cur
                tag, parent = row_tag(passes[i])
                out = route_pass(args, tag, fewer, parent, anew=bool(k and not i))
            made[out] = r
            if ch.last_iterations is not None:
                spent = (spent or 0) + ch.last_iterations
                if first is None:
                    first = ch.last_iterations
            if not out:
                for tag in passes[i + 1:]:
                    ch.skip(tag, f"{passes[i]} {'ended by its own plan' if ch.ended else 'failed'}")
                break
            g = graded(out)
            if g is None:
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'{passes[i]} could not be graded')
                break
            # A narrower rung is judged on its own passes: its first pass starts
            # from the step's start again, so it is compared with the best of
            # THESE sizes, and the board ships only if it ranks above the best
            # of every rung.
            if not kept(g, out, tag, rung_best if k else best):
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'{passes[i]} was not kept, which ends the passes '
                                 f'at these sizes')
                break
            rung_best = (g, out)
            ch.cur = out                   # the rung's next pass starts here
            if g['open'] == 0:
                skip_from(k, i + 1, 'no open net left')
                done = True
                break
            why = nothing_to_close(start, g, out)
            if why:
                skip_from(k, i + 1, why)
                done = True
                break
            if ch.left_to_finer and passes[i] == ch.finer_follows:
                for tag in passes[i + 1:]:
                    ch.skip(tag, f'the plan of {passes[i]} left {ch.left_to_finer} nets without a route at these sizes: the finer ones go on from its board')
                break
        if rung_best:
            ch.starts.append(rung_best)
        if done:
            break
        if (best is None or best[0] is None) and not r.get('priced'):
            skip_from(k + 1, 0, 'no route pass at these sizes produced a graded board')
            break
    else:
        # every pass is done: these from the best board then, and all of them again where together they joined half of the open nets or more
        while best and best[0] and best[0]['open'] and not turned():
            was = best[0]['open']
            goes_on(rungs[-1], LAST_PASSES[0], left=True, alone=True)
            if best[0]['open']:
                goes_on(rungs[-1], LAST_PASSES[1], left=True, last=True, alone=True)
            if best[0]['open']:
                unpaired(dict(rungs[-1], cut=(made.get(best[1]) or {}).get('cut')))              # (it is a pair that goes, and no net class's distance)
            if 2 * best[0]['open'] > was:
                break
        for tag in (*LAST_PASSES, UNPAIRED):
            ch.skip(tag, ch.over or ('no open net left' if best and best[0] else 'there is no graded board to go on from'))
    ch.end_step()
    if best:
        ch.accept(best[1])
    return ch, (best[1] if best else None), (best[0] if best else None)


def route_deaths(ch):
    """{tag: the last line of its log} of the route passes of the chain so far where not one of them finished; {} where one did, or none was run"""
    its, out = [s for s in ch.steps if s['tool'] == 'route'], {}
    if any(s['ok'] for s in its):
        return out
    for s in its:
        with open(os.path.join(ch.work, s['log']), errors='replace') as fh:
            out[s['tag']] = last_word(fh.read())
    return out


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


def _ship(src, dst, given=None):
    """Copy board SRC and its siblings to DST, removing any sibling DST has
    that SRC does not, so the shipped set is exactly SRC's; the bus step's own locks off it (unlock_lanes, GIVEN: how many). Each file is written
    beside its place and moved there when it is whole, the board last: a run that is cut off here leaves no half one"""
    from copy_board import copy_board, SIBLING_EXTS
    db = dst[:-len('.kicad_pcb')]
    beside = next(d for d in (dst + '.autoroute', os.path.dirname(os.path.abspath(dst))) if os.path.isdir(d))        # (the run's own folder: nothing of ours is left elsewhere)
    with tempfile.TemporaryDirectory(prefix='.output_', dir=beside) as tmp:
        whole = os.path.join(tmp, os.path.basename(dst))
        copy_board(src, whole)
        off = unlock_lanes(whole, given)
        for ext in (*SIBLING_EXTS, '.kicad_pcb'):
            it = whole[:-len('.kicad_pcb')] + ext
            if os.path.exists(it):
                os.replace(it, db + ext)
            elif os.path.exists(db + ext):
                os.remove(db + ext)
    return off


def unlock_lanes(board, given):
    """The bus step's own locks off the finished BOARD (how many tracks and vias): it locks its lanes so that no step after it
    moves them, and that is over. A lock is its own on a net the project's records hold as one of its lanes, but where the
    board as the user has it (GIVEN) has the same track or via locked"""
    from kicad_parser import find_matching_paren, parse_kicad_pcb
    from protected_nets import MATCHED_LANE, pro_path_for_board, read_protected_nets
    from pull_straight import LANES
    lanes = {n for n, why in read_protected_nets(pro_path_for_board(board)).items() if why in (*LANES, MATCHED_LANE)}
    if not lanes:
        return 0
    with open(board, encoding='utf-8', newline='') as fh:
        text = fh.read()
    if '(locked yes)' not in text:
        return 0
    with contextlib.redirect_stdout(sys.stderr):
        pcb, users = parse_kicad_pcb(board), parse_kicad_pcb(given) if given else None

    def key(b, it):
        at = sorted(((round(it.start_x, 4), round(it.start_y, 4)), (round(it.end_x, 4), round(it.end_y, 4)))) if hasattr(it, 'start_x') \
            else (round(it.x, 4), round(it.y, 4))
        return b.nets[it.net_id].name if it.net_id in b.nets else '', getattr(it, 'layer', ''), str(at)
    kept = {key(users, it) for it in [*users.segments, *users.vias] if it.locked} if users else set()
    ours = {it.uuid for it in [*pcb.segments, *pcb.vias] if it.locked and it.uuid and it.net_id in pcb.nets
            and pcb.nets[it.net_id].name in lanes and key(pcb, it) not in kept}
    out, i, n = [], 0, 0
    for m in re.finditer(r'\((?:segment|arc|via)\b', text):
        if m.start() < i:
            continue
        end = find_matching_paren(text, m.start())
        block = text[m.start():end]
        its = re.search(r'\((?:uuid|tstamp)\s+"?([^\s")]+)', block)
        if its and its.group(1) in ours:
            block, k = re.subn(r'\(locked yes\)\s*', '', block, count=1)
            out += [text[i:m.start()], block]
            i, n = end, n + k
    if n:
        with open(board, 'w', encoding='utf-8', newline='') as fh:
            fh.write(''.join(out) + text[i:])
    return n


class Output:
    """WHAT STANDS AT THE OUTPUT PATH while the run goes on: the best board so far, of whichever chain, from the first route pass that is kept on, as the
    finished one will: whole, with its project and its rules, the bus step's locks off. So a run that is stopped, by hand or by a
    time limit, leaves that and not nothing"""

    def __init__(self, path):
        self.path, self.grade, self.tag = path, None, None

    def takes(self, ch, grade, board, finished=False):
        """BOARD of chain CH, graded GRADE, where none better stands there; where one as good does, only a FINISHED one, through the last steps or some of them"""
        if not grade or self.grade and not _improves(grade, self.grade) and not (finished and not _improves(self.grade, grade)):
            return
        try:
            _ship(board, self.path, ch.given)
        except (OSError, ValueError) as e:                  # (the run goes on; what it cannot write in the end it says itself)
            print(f"  {os.path.basename(board)} does not stand at the output: {e}", flush=True)
            return
        self.grade, self.tag = grade, under(ch, {'tag': ch.steps[-1]['tag'] if ch.steps else 'input'})['tag']
        emit('AUTOROUTE_OUTPUT', {'tag': self.tag, 'output': self.path, 'finished': finished, **{k: grade.get(k) for k in ('open', 'open_nets', 'drc')}})

    def said(self):
        """what a run that is stopped leaves, in words"""
        return f"the best board so far stands at {self.path}: {self.grade['open']} open, {drc_phrase(self.grade)} ({self.tag})" if self.grade else (
            'no route pass had ended, and nothing stands at the output')


#: The row the steps of a second chain stand under, and the folder in the run's own that holds them (WithTheBuses)
WITH_BUS = 'with_bus'
NO_BUS = 'the bus step finds no bus on the board'
BUS_SECONDS = 8                 # (what the bus step is said to take for each net of its buses, on a Mac mini: 60 recorded steps took 1.4 to 13 but for a few, half of them under 5)


class Routed:
    """A FINISHED CHAIN: `ch` and what it was run by (`a`, `plan`), the folder of its steps (`work`), the board it would ship (`final`, None: none) with its
    `grade`, what KiCad finds unconnected on it (`links`, None: no KiCad to ask), `note` where no route pass finished, `died` what stopped its passes, and
    its `seconds`"""

    def __init__(self, ch, a, plan, work, final=None, grade=None):
        self.ch, self.a, self.plan, self.work, self.final, self.grade = ch, a, plan, work, final, grade
        self.links, self.note, self.died, self.seconds, self.turned = None, None, '', 0.0, None

    def record(self, **more):
        """its plan.json"""
        with open(os.path.join(self.work, 'plan.json'), 'w') as fh:
            json.dump({'analysis': self.a, 'plan': self.plan, 'steps': self.ch.steps, 'decisions': self.ch.decisions, 'final': self.final,
                       'grade': self.grade, **more}, fh, indent=1)

    def left_open(self):
        """the nets open on its board, by our check or by KiCad's, but for those no route can join as the board is drawn"""
        return sorted((set(self.grade['open_nets']) | set(self.links or ())) - set(_as_drawn(self.grade).get('nets', ())))

    def to_be_routed(self, board):
        """...of them those another chain from BOARD, the one it started from, may join. Where no order of routing closes a net here (Chain.no_way), what shuts
        it in may be this chain's own: a pair it protects, the vias of its pours. So that is asked once more of the board as it came; not of a net on a ball
        array, whose balls get their ways out from a fan-out, and have none before it"""
        left = self.left_open()
        shut = [n for n in left if self.ch.asked_ways.get(n)]
        if shut:
            from kicad_parser import parse_kicad_pcb
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(board)
            arrays = {ref for ref, tool, _pitch in self.a['parts'] if tool == 'bga'}
            on = {n.name for n in pcb.nets.values() if any(p.component_ref in arrays for p in n.pads)}
            shut = self.ch.no_way_on(board, [n for n in shut if n not in on], finest_sizes(self.a))
        return [n for n in left if n not in shut]

    def rank(self):
        """what _improves ranks it by, with KiCad's word on what is joined"""
        left = self.left_open()
        return {'open': len(left), 'drc': self.grade['drc'],
                'joins': self.grade.get('joins', 0) + sum(k for n, k in (self.links or {}).items() if n in left and n not in self.grade['open_nets'])}

    def copper(self):
        """(vias, mm of track) on its board"""
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(self.final)
        return len(pcb.vias), math.fsum(math.dist((t.start_x, t.start_y), (t.end_x, t.end_y)) for t in pcb.segments if not getattr(t, 'graphic', False))

    def said(self):
        """what the run says of it, for the summary"""
        vias, mm = self.copper()
        return {**self.rank(), 'open_nets': self.left_open(), 'vias': vias, 'mm': round(mm), 'seconds': round(self.seconds, 1)}


def record_same_net_pad_clearance(board, value):
    """--same-net-pad-clearance VALUE recorded with the working copy BOARD, where every step reads it (#581): in its project, or in the board
    file where the project takes none (there is no .kicad_pro, or VALUE is -1, which a project cannot say). True where the steps will read VALUE"""
    import tool_records
    from protected_nets import SNPC_KEY, persist_same_net_pad_clearance, pro_path_for_board, read_same_net_pad_clearance
    pro = pro_path_for_board(board)
    persist_same_net_pad_clearance(pro, value)
    if read_same_net_pad_clearance(pro) != value:
        ns = tool_records.effective_namespace(board)
        ns.update({SNPC_KEY: value, tool_records.REV_KEY: tool_records.revision(ns) + 1})
        tool_records.write_board_namespace(board, ns)
    return read_same_net_pad_clearance(pro) == value


def read_board(args, board, bus_step):
    """BOARD read for the chain (analyze) as the run is asked for, with the bus step or without"""
    a = analyze(board, finish=args.finish, plane_cost=args.plane_layer_cost, board_rules=args.board_rules, floor_first=args.floor_first,
                keep_placement=args.keep_placement, bus_step=bus_step, lengths=args.match_lengths)
    if args.net_priority:
        a['net_priority'] = list(args.net_priority)
    return a


def whole_chain(args, a, plan, src, out, work, row=None, stands=None, buses=None):
    """THE CHAIN of PLAN from the board SRC to the one it would ship, its steps in the folder WORK (Routed). ROW, STANDS, BUSES: run_plan's"""
    ch, final, grade = run_plan(src, out, a, work, finish=args.finish,
                                effort_factor=args.effort_factor,
                                keep_placement=args.keep_placement,
                                given=args.given and os.path.abspath(args.given), row=row, stands=stands, buses=buses)
    ch.end_step()
    r = Routed(ch, a, plan, work)
    r.died = '; '.join(f'{tag}: {why}' for tag, why in route_deaths(ch).items())
    routed = bool(final)
    if not final and not ch.over and (args.finish or ch.cur != src):
        # No route pass finished: ship the best board the chain has -- the
        # input itself for --finish, else the last step that succeeded.
        final = ch.cur
        r.note = 'no route pass finished; shipping the last board a step produced'
        print(f"AUTOROUTE: no route pass finished; shipping "
              f"{os.path.basename(final)}", flush=True)
    # Every planned step that never started, with why.
    for p in plan['steps']:
        # (the last steps come below, on the board to ship; what became of the second chain, WithTheBuses says)
        if p['tag'] not in ch.started and p['tag'] != WITH_BUS and not (p['tag'] in ('supplies', 'route_supplies', 'vias', 'straight', 'lengths', AGAIN, 'switch_nodes',
                                                                                    'rails', 'rings', 'ground', 'ground_finish', 'kicad_links')
                                                                       and final and not ch.over):
            emit('AUTOROUTE_STEP', under(ch, {'tag': p['tag'], 'tool': p['tool'], 'parent': None,
                                              'state': 'skipped', 't': round(time.time(), 3),
                                              'reason': ch.skipped.get(p['tag'], ch.over or 'not reached')}))
    if ch.over:
        r.final, r.grade = final, grade
        r.record()
        return r
    ch.ships_from = final
    # (before the plan and the summary are written: they name the board that ships)
    for last, called_for in ((ship_by_supplies, len(a['layers']) > 2), (grow_small_vias, True), (pull_straight, True), (match_lengths, a.get('lengths') or a.get('equal_pairs')), (ask_again, routed),
                             (finish_with_patches, a['power_nets'] or a['switch_nodes']), (grow_rings, True), (pour_ground, a.get('grounds'))):
        if final and called_for:
            final, grade = last(ch, a, final, grade)
            if stands:
                stands.takes(ch, grade, final, finished=True)
    if final:
        before, its, links = final, grade, None
        if a.get('grounds'):
            final, grade, links = finish_ground(ch, a, final, grade)
        # (the ground's step has asked KiCad about the board as it ships: where it misses no link, nobody has to ask again)
        if links == 0:
            r.links = {}
            _no_links(ch, r.links)
        elif links and not ch.kicad_links(before):
            # (it came with the ground's own step)
            final, grade, r.links = join_by_kicad(ch, a, final, grade)
        else:
            routed, its, r.links = join_by_kicad(ch, a, before, its)
            if routed != before:
                final, grade, _links = finish_ground(ch, a, routed, its, '_2') if a.get('grounds') else (routed, its, None)
        if stands:
            stands.takes(ch, grade, final, finished=True)
    r.final, r.grade = final, grade
    r.record()
    return r


class WithTheBuses:
    """A SECOND CHAIN WITH THE BUS STEP (--bus-step-too). Where the step's own finder names a bus on the board and what it needs is installed (bus_census), the whole chain
    runs once more from the same board SRC, the buses routed whole before every fan-out, and the better board of the two ships: of 25 boards with a bus that
    both joined, the bus step's took 9 % fewer vias and 5 % less track, and was the better on all but two, which were level. None of the first one's steps is
    used again: the parts' places on the grid, the sizes and the fan-outs are others then, and the planes take seconds. It ends at its bus step where that is not kept, and an error
    of it costs the run nothing but its time: the best board so far stands at the output (STANDS).

    WHEN: with a net open that another chain may join (Routed.to_be_routed), as soon as the passes at the first sizes are done (route_passes), before a finer one
    is tried. Where its board is whole the first chain ends there: of the recorded boards with a bus that were open then the finer sizes closed none, and on one
    they took 1900 of the 2570 s of that chain. Else the first one goes on with them. With none open, once the first chain is done: its board stands at the
    output then, finished, and no board of the second takes its place before the two are weighed, so a run stopped meanwhile has lost nothing.

    `turned` (the summary's `chains`) says what came of it, None on a board without a bus"""

    def __init__(self, args, a, plan, src, stands, work, began):
        self.args, self.a, self.plan, self.src, self.stands, self.work, self.began = args, a, plan, src, stands, work, began
        self.second = self.turned = self.first_sizes = None     # (FIRST_SIZES: the seconds until the passes at the first sizes were done)
        self.took, self.told = 0.0, False                       # (the seconds of the second chain; its row has its ending)

    def row(self, state, **more):
        """an event of the second chain's own row"""
        self.told = state != 'running'
        emit('AUTOROUTE_STEP', {'tag': WITH_BUS, 'tool': 'chain', 'parent': None, 'state': state, 't': round(time.time(), 3), **more})

    def no_board(self, left, why, state='skipped', **more):
        """there is no board of a second chain for the nets LEFT open, and WHY"""
        self.turned = {'ships': 'without', 'open': left, 'not_run': why, **{k: v for k, v in more.items() if k == 'seconds'}}
        self.row(state, **({'reason': why} if state == 'skipped' else {'result': why}), **more)
        return False

    def turn(self, first, finer=False):
        """Whether the second chain has a whole board: no net open, by KiCad's word too, and no violation. It runs here, once a run, where FIRST, the first one as
        it stands, has a net open that another may join, and else where first is done. FINER: first has finer sizes to try yet"""
        over = time.time() - self.began
        self.first_sizes = self.first_sizes or over
        left = first.to_be_routed(self.src) if not self.turned else None
        if self.turned or not left and (finer or not any(p['tag'] == WITH_BUS for p in self.plan['steps'])):
            return False
        work = os.path.join(self.work, WITH_BUS)
        os.makedirs(work)
        from copy_board import copy_board
        src = os.path.join(work, 'input.kicad_pcb')
        copy_board(self.src, src)
        few = ', '.join(left[:6]) + (' ...' if len(left) > 6 else '')
        print('AUTOROUTE: ' + (f"{len(left)} net(s) are open that another chain may join ({few})" if left else 'the first chain is done')
              + ": asking for the board's buses", flush=True)
        a = read_board(self.args, src, True)
        bus = a.get('bus') or {}
        why = bus.get('error') or bus.get('missing') or (None if bus.get('buses') else NO_BUS)
        if why == NO_BUS and not left:
            self.row('skipped', reason=why)
            return False
        if why:
            return self.no_board(left, why)
        plan = plan_steps(a, effort_factor=self.args.effort_factor, keep_placement=self.args.keep_placement)
        # (said before it begins, so that a person can stop it: the run goes on for as long again)
        minutes = lambda s: f"{max(1, round(s / 60))} minute{'s' * (round(s / 60) > 1)}"                                         # noqa: E731
        begins = (f"the whole chain begins once more, now with the bus step ({', '.join(b['src'] + ' -> ' + b['dest'] for b in bus['buses'])}). The first one has taken "
                  f"{minutes(over)}{' and waits, its finer sizes not tried yet' if finer else '' if left else ', and its board stands at the output, finished'}; this one may "
                  f"take some {minutes(self.first_sizes + BUS_SECONDS * sum(b['nets'] for b in bus['buses']))}. Stopped before it ends, the run leaves "
                  f"{'the best board so far at the output' if left else 'that board'}")
        print('AUTOROUTE: ' + begins, flush=True)
        self.stands.takes(first.ch, first.rank(), first.final, finished=not finer)
        self.row('running', n=first.ch.n + 1, result=begins, first_seconds=round(over, 1), steps=[dict(p, tag=f"{WITH_BUS}:{p['tag']}") for p in plan['steps']])
        began = time.time()
        try:
            second = whole_chain(self.args, a, plan, src, self.stands.path, work, row=WITH_BUS, stands=self.stands if left else None)
        except Exception as e:                              # noqa: BLE001  (the first one's board stands, and that chain goes on)
            traceback.print_exc()
            self.took = time.time() - began
            return self.no_board(left, f'it ended with an error, {type(e).__name__}: {e}', 'failed', seconds=round(self.took, 1),
                                 error_tail=traceback.format_exc().splitlines()[-ERROR_TAIL_LINES:])
        self.took = second.seconds = time.time() - began
        if not (second.final and second.grade) or second.note:
            return self.no_board(left, f'its bus step was not kept: {second.ch.no_buses}' if second.ch.no_buses else 'no route pass of it finished' + (
                f' ({second.died})' if second.died else ''), 'done', seconds=round(self.took, 1))
        self.second, self.turned = second, {'open': left, 'with': second.said()}
        if left:
            self.stands.takes(second.ch, second.rank(), second.final, finished=True)
        whole = not second.left_open() and not second.grade['drc']
        self.row('done', seconds=round(self.took, 1), grade=second.grade, result=f"{len(second.left_open())} open, {second.grade['drc']} DRC" + (
            '' if whole or not finer else ': the first chain goes on with its finer sizes'))
        if whole and finer:
            first.ch.over, first.seconds = 'the chain with the bus step has joined every net', over
            self.weigh(first, so_far=True)
        return whole

    def weigh(self, first, **more):
        """which of the two boards ships, FIRST's or the second chain's, and why, into `turned`: the one with fewer nets open, then fewer violations, then fewer joins
        lacking, as every pass of a chain is ranked (_improves); on a level the one with less copper, a via as dear as the router has it; on a level still the first"""
        t, one, two = self.turned, first.rank(), self.second.rank()
        t['without'] = {**first.said(), **more}
        dear = [routing_defaults.VIA_COST * routing_defaults.GRID_STEP * t[k]['vias'] + t[k]['mm'] for k in ('without', 'with')]
        by = next((what for k, what in (('open', 'nets open'), ('drc', 'violations'), ('joins', 'joins lacking')) if one[k] != two[k]), None)
        t['ships'] = 'with' if (_improves(two, one) if by else dear[1] < dear[0]) else 'without'
        t['why'] = f'fewer {by}' if by else 'as good, with less copper' if dear[0] != dear[1] else 'the other is no better'
        emit('AUTOROUTE_DECISION', {'tag': WITH_BUS, 'kept': t['ships'] == 'with', 'why': said_of_two(t)[-1]})

    def ships(self, first):
        """the chain whose board ships, FIRST being done"""
        done = first.final and first.grade and not first.note
        first.seconds = time.time() - self.began - self.took
        if done:
            self.turn(first)                                # (KiCad's own check has had its word on this board since)
        if self.second and 'ships' not in self.turned:
            self.weigh(first)
        if not self.told and any(p['tag'] == WITH_BUS for p in self.plan['steps']):
            self.row('skipped', reason='no route pass of the first chain finished' if first.note else 'the board of the first chain could not be graded')
        better = bool(self.turned) and self.turned['ships'] == 'with'
        if better:
            first.record(ships=WITH_BUS)                    # (in which folder of the run the steps of the board that ships stand)
        its = self.second if better else first
        its.turned = self.turned
        return its


def said_of_two(t):
    """[the closing lines] of a run that asked for the buses (WithTheBuses' record T)"""
    names = ', '.join(t['open'][:6]) + (' ...' if len(t['open']) > 6 else '')
    if 'with' not in t:
        return [] if t['not_run'] == NO_BUS else [(f"{len(t['open'])} net(s) had stayed open that another chain may join ({names}), and the one" if t['open'] else
                                                   'the board has a bus, and the chain') + ' with the bus step gave no board'
                                                  + (f" in {t['seconds']:.0f} s" if 'seconds' in t else '') + f": {t['not_run']}"]
    row = lambda d: f"{d['open']} open, {d['drc']} DRC, {d['vias']} vias, {d['mm']} mm in {d['seconds']:.0f} s"                       # noqa: E731
    why = f"the first had {len(t['open'])} net(s) open that another may join ({names})" if t['open'] else 'the board has a bus'
    return [f"two chains were run, for {why}. Without the bus step"
            f"{', before any finer size' if t['without'].get('so_far') else ''}: {row(t['without'])}. With it: {row(t['with'])}",
            f"the board of the chain {t['ships']} the bus step ships: {t['why']}"]


@contextlib.contextmanager
def _shares_its_parses():
    """A run's steps, and the checks between them, read one another's boards: each text is parsed once, by whoever reads it
    first, and kept for the others in a folder that goes with the run (one the environment names is kept as it is)"""
    from kicad_parser import PARSE_STORE, shared_parses
    if os.environ.get(PARSE_STORE):
        yield
        return
    folder = tempfile.mkdtemp(prefix='krt_parses_')
    os.environ[PARSE_STORE] = folder
    try:
        with shared_parses(folder):
            yield
    finally:
        os.environ.pop(PARSE_STORE, None)
        shutil.rmtree(folder, ignore_errors=True)


@_shares_its_parses()
def main():
    from redo_record import record_invocation
    record_invocation()  # stress-test redo manifest (#132); no-op unless REDO_MANIFEST set
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('input_file')
    ap.add_argument('output_file')
    ap.add_argument('--dry-run', action='store_true',
                    help='print what it read off the board and the steps it would run '
                         '(AUTOROUTE_ANALYSIS, AUTOROUTE_PLAN), and exit')
    ap.add_argument('--finish', action='store_true',
                    help='only the final route passes and the last steps (supplies '
                         'poured, small vias drawn larger, tracks straightened, lengths '
                         'matched, switch nodes patched, power tracks widened, ground on '
                         'every layer), on a '
                         'board already prepared and routed by another chain')
    ap.add_argument('--given', metavar='BOARD',
                    help='with --finish: the board that chain started from. Its own '
                         'tracks stay as they are drawn, every other may be '
                         'straightened, a lock the bus step set comes off, and a pair '
                         'the chain laid may give way to a net it shuts in; without '
                         'it every track of the input is taken for one of its own')
    ap.add_argument('--effort-factor', type=_effort_factor, default=EFFORT_FACTOR,
                    help='a route pass after the first starts only while the '
                         'router iterations spent, plus the last pass\'s '
                         'again, stay within this many times the first '
                         'pass\'s (default 2). A forecast, not a cap: a pass '
                         'that starts runs to its end')
    ap.add_argument('--plane-layer-cost', type=_plane_layer_cost, default=PLANE_LAYER_COST,
                    help='the --layer-costs entry of every inner plane layer in the '
                         'fanout and diff pair steps, and of the ground planes in the '
                         'first route pass (a layer of supplies alone is open to it at '
                         f'{SUPPLY_LAYER_COST:g}). Negative (default -1) '
                         'keeps signals off the planes, so each stays a solid '
                         'reference, and only the later route passes may cross them '
                         'at 3.0; a positive price lets every step cross them, '
                         'trading reference '
                         'integrity for routability. After a kept bus step, whose '
                         'lanes cross the planes, a negative price is 3.0 in every '
                         f'step that follows, and {GROUND_AFTER_BUS_COST:g} on the ground planes in the '
                         'route passes')
    ap.add_argument('--board-rules', action='store_true',
                    help='keep the board\'s own declared rules: its Default net '
                         'class\'s clearance, track width, via and diff-pair gap/width, '
                         'held at its Board Setup minimums, every other class at its '
                         'own clearance and track width, and a net that cannot complete there narrowed only down '
                         'to those minimums (--escalation board); one that needs less '
                         'stays open and is named with the rule, and the output keeps '
                         'the project as it came')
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
                         'the align step, which nudges a fine-pitch part onto the 0.1 mm '
                         'grid (the board then routes on 0.05 mm), nor '
                         'the bus step (--bus-step), which moves the parts by its arrays')
    ap.add_argument('--bus-step', action=argparse.BooleanOptionalAction, default=None,
                    help='EXPERIMENTAL: on a board with a ball array, route the buses '
                         'the bus step (awx/route_bus.py) finds whole, after the planes '
                         'and before every fanout (step 2a): a minute to an hour more; needs '
                         'ortools (requirements.txt); docs/bus-routing.md. The steps after a kept bus step '
                         'run with the bus chain\'s settings (awx_settings.CHAIN_ENV); '
                         '--no-bus-step (the default) leaves every array to the fanouts')
    ap.add_argument('--bus-step-too', action='store_true',
                    help='EXPERIMENTAL: the chain runs without the bus step, and on a board with a bus once more whole with '
                         'it (--bus-step), and the better board ships: about three times as long. The second chain begins '
                         'when the first board is finished, or before finer sizes are tried where a net is open that can '
                         'be routed')
    ap.add_argument('--no-match-lengths', action='store_false', dest='match_lengths',
                    help='leave out the step that draws the nets of a length group '
                         'equally long on the finished board (docs/matched-lengths.md): '
                         'those of the board\'s own length and skew rules, the byte '
                         'lanes and addresses of its DDR memories, which are matched by '
                         'the time a signal takes, and the two lines of each fast '
                         'differential pair. A board with none of them has no such step')
    ap.add_argument('--same-net-pad-clearance', type=float, default=None, metavar='MM',
                    help='edge-to-edge clearance (mm) the steps keep between their '
                         'vias and same-net SMD pads and paste openings (#581): > 0 '
                         'is no via-in-pad, -1 allows it whatever the board has '
                         'recorded. Thermal arrays under an exposed pad are exempt '
                         '(#2063). A QFN or BGA fan-out can set a via under a nearby '
                         'part\'s paste and does not guarantee the gap. Recorded in '
                         'the output (default: the recorded value, else -1)')
    ap.add_argument('--write-fill', action='store_true',
                    help='write the shipped board with its zones FILLED (KiCad\'s own '
                         'ZONE_FILLER, needs KiCad\'s python), so it reads no phantom '
                         'plane opens when opened or graded before a refill (#910)')
    args = ap.parse_args()

    if not args.dry_run:
        # (every step asks this of itself: asked here, a router not built, or built of another version, ends the run with
        # the reason and the command, not a chain of which no step could start)
        from startup_checks import StartupCheckError, run_all_checks
        try:
            run_all_checks()
        except StartupCheckError as e:
            print(e)
            return 1

    t_start = time.time()
    if args.given and not args.finish:
        ap.error('--given goes with --finish: a full chain knows the board it starts from')
    if args.given and not os.path.isfile(args.given):
        ap.error(f'--given: no board at {args.given}')
    if args.board_rules and args.floor_first:
        ap.error('--board-rules and --floor-first pick different starting sizes; '
                 'pass one')
    snpc = args.same_net_pad_clearance
    if snpc is not None and snpc != -1 and not 0 < snpc < float('inf'):
        ap.error('--same-net-pad-clearance: a clearance above 0 mm, or -1 to allow via-in-pad')
    if args.net_priority:
        from net_ordering import parse_net_priorities
        try:
            parse_net_priorities(args.net_priority)
        except ValueError as e:
            ap.error(f"--net-priority: {e}")
    if args.bus_step_too and (args.bus_step is not None or args.finish):
        ap.error('--bus-step-too runs a chain without the bus step and one with it: not with --bus-step, --no-bus-step or --finish')
    a = read_board(args, args.input_file, False if args.bus_step_too else args.bus_step)
    if args.given:
        # (what the chain before this one laid, and so no track of the user's: it may give way, route_passes)
        a['pairs_routed'] = pairs_routed(args.input_file)
    print("AUTOROUTE_ANALYSIS: " + json.dumps(a, sort_keys=True), flush=True)
    plan = plan_steps(a, finish=args.finish, effort_factor=args.effort_factor,
                      keep_placement=args.keep_placement, bus_step_too=args.bus_step_too)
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
        if a['high_voltage']:
            import high_voltage
            high_voltage.declare(src, a['high_voltage'])
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    if snpc is not None and not record_same_net_pad_clearance(src, snpc):
        print(f'AUTOROUTE: --same-net-pad-clearance {snpc:g} could not be recorded with {src}: nothing was routed', flush=True)
        return 1
    stands = Output(out)
    buses = WithTheBuses(args, a, plan, src, stands, work, t_start) if args.bus_step_too else None
    try:
        first = whole_chain(args, a, plan, src, out, work, stands=stands, buses=buses)
        ships = buses.ships(first) if buses else first
    except KeyboardInterrupt:
        print(f"AUTOROUTE: stopped; {stands.said()}", flush=True)
        return 130
    ch, a, final, grade, links, note, died = ships.ch, ships.a, ships.final, ships.grade, ships.links, ships.note, ships.died
    final_tag = None
    if final:
        final_tag = next((s['tag'] for s in ch.steps
                          if s.get('log') and final.endswith(
                              s['log'][:-len('.log')] + '.kicad_pcb')),
                         'input' if final == src else None)
    if final_tag and ch.under:
        final_tag = f'{ch.under}:{final_tag}'
    summary = {'final_step': os.path.relpath(final, work).replace(os.sep, '/') if final else None,
               'final_tag': final_tag, 'output': out if final else None,
               'work': work, 'note': note,
               'open': grade['open'] if grade else None,
               'open_nets': grade['open_nets'] if grade else None,
               # what KiCad's own check finds unconnected, {net: links}; None: no KiCad was there to ask
               'kicad_links': links,
               # the open nets nobody could judge, {net: its pour, and why no model of it could be made}
               'unjudged': grade.get('unjudged', {}) if grade else None,
               # the nets that count as joined though KiCad links them, for no route can join them as the board is drawn
               'as_drawn': _as_drawn(grade) if grade else None,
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
               'skipped': [s['tag'] for s in ch.steps if not s.get('ok', True)], 'failed': failed_steps(ch.steps)}
    if not final:
        print("AUTOROUTE: no route pass produced a board", flush=True)
        summary['error'] = 'no route pass produced a board' + (f' ({died})' if died else '')
        print("AUTOROUTE_SUMMARY: " + json.dumps(summary), flush=True)
        return 1
    summary['unlocked'] = ch.unlocked + _ship(final, out, ch.given)
    if summary['unlocked']:
        print(f"AUTOROUTE: {summary['unlocked']} track(s) and via(s) of the bus step's lanes unlocked: no step is left that has to keep off them",
              flush=True)
    summary.update(of_the_shipped(out, a, ch.given, ch.timing, ch.given_up.get(ch.ships_from, ())))
    if a.get('classes_apart'):
        summary['classes_apart'] = a['classes_apart']
        summary['nearer_than_class'] = nearer_than_class(ch.check_drc(out), a['classes_apart'])
    if args.write_fill:
        summary['filled'] = _write_fill(out, os.path.abspath(args.input_file))
    summary['closing'] = ch.closing_grade(out)
    if grade:
        summary['no_way'] = {n: w for n, w in sorted(ch.asked_ways.items()) if w and n in grade['open_nets']}
        print(f"AUTOROUTE: shipped {summary['final_step']}: {grade['open']} open, "
              f"{drc_phrase(dict(grade, lowered=summary['closing']['lowered']))}"
              + (f", {summary['odd_angle_tracks']} track(s) at no multiple of 45 degrees "
                 f"(py_tools/check_orthonormal.py --grid-step 0 lists them)" if summary['odd_angle_tracks'] else ''),
              flush=True)
    for line in [*said_of_classes(a.get('classes_apart'), summary.get('nearer_than_class')), *given_up_said(summary.get('given_up', ()))]:
        print('AUTOROUTE: ' + line, flush=True)
    from closing_grade import said as closing_said
    for line in closing_said(summary['closing'], "routed to a fab's limits, not to the board's own stricter rules "
                             "(--board-rules keeps those)"):
        print('AUTOROUTE: ' + line, flush=True)
    if grade:
        from design_rules import held_words
        summary['held_open'] = {n: list(ch.rules_held[n].values()) for n in grade['open_nets'] if ch.rules_held.get(n)}
        for words in sorted({held_words(rows) for rows in summary['held_open'].values()}):
            print(f"AUTOROUTE: left open, no way found within the board's rules ({words}): "
                  + ', '.join(n for n, rows in summary['held_open'].items() if held_words(rows) == words), flush=True)
        for line in _as_drawn(grade).get('said', ()):
            print('AUTOROUTE: ' + line, flush=True)
        unseen = {n: k for n, k in (links or {}).items() if n not in grade['open_nets'] and n not in _as_drawn(grade).get('nets', ())}
        if unseen:
            print("AUTOROUTE: KiCad finds unconnected what our check calls whole: "
                  + ', '.join(f"{n} ({k} link(s))" for n, k in sorted(unseen.items())), flush=True)
        for n, why in summary['no_way'].items():
            print(f"AUTOROUTE: no order of routing closes {n}: {why}", flush=True)
        for n, why in summary['unjudged'].items():
            print(f"AUTOROUTE: whether {n} is joined could not be judged: no fill model of its pour on {why}, and no KiCad to ask",
                  flush=True)
    if summary['thin_supplies']:
        print("AUTOROUTE: supplies and nets of a wide class, with no pour, in tracks narrower than asked of them: " + ', '.join(
            f"{n} {r['under_mm']:g} of {r['length_mm']:g} mm under {r['asked_mm']:g} mm"
            for n, r in summary['thin_supplies'].items()), flush=True)
        places = [(n, r['asked_mm'], p) for n, r in summary['thin_supplies'].items() for p in r['places']]
        if places:
            from rail_widths import said_places
            print("AUTOROUTE: ...for longer than a pad's neck, the worst first: " + said_places(places), flush=True)
    if summary['narrow_feeds']:
        print("AUTOROUTE: radio lines narrower than their ohms ask, no room there: " + ', '.join(
            f"{n} {r['under_mm']:g} of {r['length_mm']:g} mm under {r['asked_mm']:g} mm, {r['narrowest_mm']:g} the narrowest"
            for n, r in summary['narrow_feeds'].items()), flush=True)
    if summary['fine_vias']:
        fine = summary['fine_vias']
        print(f"AUTOROUTE: {len(fine)} via(s) with a hole finer than a fab's standard class drills, which prices the whole board: "
              + ', '.join(f"{q['net']} {q['size']:g}/{q['drill']:g} mm at {q['at'][0]:g}, {q['at'][1]:g}" for q in fine[:5])
              + (f' and {len(fine) - 5} more (fine_vias in the summary)' if len(fine) > 5 else ''), flush=True)
    if a.get('lengths') or a.get('equal_pairs'):
        # (None: the step did not end, or its board graded worse and is not the one that ships)
        summary['lengths_left'], summary['memory_timing'] = ch.lengths, ch.timing
        summary['pairs_left'], summary['round_ways'], summary['not_side_by_side'] = (None,) * 3 if ch.pairs is None else (pairs_left(ch.pairs), *pairs_badly_laid(ch.pairs))
        if ch.lengths is None:
            print("AUTOROUTE: the nets of the length groups and pairs are not matched (see the step 'lengths')", flush=True)
        if summary['pairs_left']:
            left = sorted(summary['pairs_left'].items(), key=lambda t: -t[1])
            print('AUTOROUTE: fast pairs whose two lines are still apart: ' + ', '.join(f'{n} by {mm:.2f} mm' for n, mm in left), flush=True)
        if summary['round_ways']:
            print('AUTOROUTE: one line of a fast pair took a long way round: '
                  + ', '.join(f'{n} {mm:g} mm for {partner:g}' for n, (mm, partner) in summary['round_ways'].items()), flush=True)
        if summary['not_side_by_side']:
            print('AUTOROUTE: fast pairs whose two lines hardly run side by side: '
                  + ', '.join(f'{n} for {near:g} of {mm:g} mm' for n, (near, mm) in summary['not_side_by_side'].items()), flush=True)
        for line in lines_of_lengths(ch.lengths, ch.timing, summary.get('memory')):
            print('AUTOROUTE: ' + line, flush=True)
    for line in summary.get('memory', {}).get('said', ()):
        print('AUTOROUTE: ' + line, flush=True)
    if ships.turned:
        summary['chains'] = ships.turned
        for line in said_of_two(ships.turned):
            print('AUTOROUTE: ' + line, flush=True)
    if summary['failed'] and not died:
        # (what ships can be connected and clean all the same: a board whose pair step died has its pairs as single tracks)
        print('AUTOROUTE: ' + said_of_failed(summary['failed']), flush=True)
    if note or died:
        # (said last of all, and by the exit code: what ships looks like any other board)
        summary['error'] = 'no route pass finished' + (f' ({died})' if died else '')
        print(f"AUTOROUTE: {summary['error']}: the board written has no track of theirs", flush=True)
    print("AUTOROUTE_SUMMARY: " + json.dumps(summary), flush=True)
    return 1 if note or died else 0


if __name__ == '__main__':
    sys.exit(main())
