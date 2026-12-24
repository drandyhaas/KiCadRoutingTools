#!/usr/bin/env python3
"""ONE definition of the topo chain's design constants.

Until this module the chain's geometry was written out five times:
``topo_strings.TRACK = 0.127``, ``braid.CLEAR = 0.105`` /
``SPEC_CLEARANCE = 0.1`` / ``VIA_SIZE = 0.25`` / ``VIA_DRILL = 0.15``,
``NEST_IN =
0.232``, ``source_realize.FAN_TRACK`` / ``FAN_CLEAR = 0.1``, plus
``track_width=0.1, clearance=0.1`` hardcoded at six production-engine call
sites and a literal ``--clearance 0.1`` in the chain's grading scripts.
Nine of those were derived from another one by a formula that lived only in
a comment.

This module is where they live now. It does NOT read the board.

WHY IT DOES NOT READ THE BOARD (Andy, 2026-09-15)
-------------------------------------------------
An earlier version of this file resolved the numbers from the board --
sibling ``.kicad_pro`` Default net class, ``.kicad_dru`` layer rules,
``list_nets.board_constraint``, the ``fab_tiers`` floor. That was REMOVED,
and the reason is worth keeping: **py_router already does that resolution**,
properly and in one place, and the topo chain is not a second front for it.
The chain will be DRIVEN by the main router, and when it is, the geometry
will be SUPPLIED -- see `Rules.from_router_config`, which is the whole of
the handover. Two resolvers reading the same board would be two chances to
disagree about what a board asks for; this way there is one.

So the values below are the chain's own constants, not a policy about
boards. What the board asks for is the main router's business.

THE QUANTITIES, and the formula that produced each literal
-----------------------------------------------------------
    clearance  0.1     the spec clearance: what the fanout lays at, what
                       the bus's checks grade at, and what the
                       output project records.
    hug        0.105   = clearance + 5 um  (``braid.CLEAR``) -- the spec
                       plus a hair, so a hug does not sit exactly on it.
    track      0.127   the braid's lane track (5 mil).
    fan_track  0.1     the production engine's fanout stub width. The board
                       carries TWO track widths ON PURPOSE (README, "One
                       source for every routing number"): the fanout's
                       stubs at this, the braid's lanes wider.
    fan_clear  = clearance. The fanout lays at the spec; there is no second
                       clearance.
    via_size / via_drill  0.25 / 0.15
    grid       0.025   the routing grid the chain plans and routes on (``braid.GRID``, the
                       config's ``grid_step``).
    pair_gap   = hug + a grid diagonal  (``pairs.GAP``) -- a pair's P-to-N edge
                       gap. The pose router's short test (``gap < clearance``)
                       runs on the legs it GENERATES on the grid, and at a
                       corner the inner leg lands up to a grid diagonal closer.
    lane_slice 0.232   = track + hug -- one
                       lane's centre-to-centre slice: two parallel tracks of
                       width w at clearance c sit at pitch w + c.
    lane_pitch 0.35    (``braid.LPITCH``) the chain's pitch at its own lane,
                       TRACK at SPEC_CLEARANCE; at other sizes scaled as
                       the lane's slice over that lane's (``pitches``).
                       The FLOOR is that a comb can never pack tighter
                       than one lane's slice.
    exit_pitch 0.38    (``braid.MINP``), the same reading at the exits.
    hole_to_hole / edge_clearance   None by default. The braid reads these
                       two off the board itself (``list_nets.board_constraint``)
                       and applies them tighten-only; that is left exactly
                       where it was. They are fields here only so a supplied
                       router config can carry them.

    and three expressions the modules already spelled, re-evaluated here so
    the formula has one home: ``half_sep`` (= (track + clearance) / 2), ``via_need`` (= via_size/2 +
    hug + track/2 + 0.03), ``end_keep`` (= track + hug + 0.05),
    ``margin_out`` (= clearance + track/2).

FLOAT BITS ARE PART OF THE CONTRACT
-----------------------------------
``0.1 + 0.005`` is NOT the double ``0.105`` -- it is one ULP above it --
and ``0.127 + 0.105`` is one ULP BELOW ``0.232``. A 1-ULP difference in a
clearance is a different board: it moves a grid cell, which moves a lane,
which changes the via count. So every DERIVED quantity is rounded to 6
decimals (the same normalization `fix_kicad_drc_settings` uses on its
writeback), which lands exactly on the literal it replaces. The four
expressions that the modules already spelled as arithmetic are
re-evaluated in their ORIGINAL order and are NOT rounded, so they too come
out bit-identical. `tests/test_622_rules_of.py` asserts every one of these
with ``==`` on the float AND on ``.hex()``, never ``approx``.

USING IT
--------
Each chain stage is its own process, so each stage's entry point does,
once, near the top of ``main()``::

    import rules as _rules
    _rules.install_defaults()

`install` writes the values into the module-level constants the chain
already reads (``topo_strings.TRACK``, ``braid.CLEAR``, ...) and
re-evaluates the constants derived from them -- every one another module
derives at import, too, so an install leaves each module exactly as a
fresh import under the same rules does (test_622_rules_supplied). A module
initializes its constants from `active()`: with nothing installed or
supplied that is DEFAULT, the literals, so a module behaves exactly as it
did before this file existed -- which is what makes the chain
byte-identical BY CONSTRUCTION rather than by measurement. (Measured too;
see the README section.)

A RUN'S RULES are supplied by its driver through one setting (SETTING,
`as_setting` / `supplied`): route_bus.py resolves the chain's sizes as
route.py resolves its own and builds them with
``Rules.from_router_config(cfg, fan_track=...)``. A stage in a process of
its own imports its modules under the setting; `install_defaults()`
installs the supplied rules when there are some, else DEFAULT (inert).

Why install-into-constants rather than making each constant a function: the
chain's consumers read these through module ATTRIBUTES at call time
(``te.VIA_SIZE``, ``br.TRACK``, ``br.CLEAR``) in ~30 places, so one install
reaches all of them, and no hot loop grows a function call.

DEBT THIS FILE DOES NOT PAY (recorded, not fixed)
-------------------------------------------------
  * the 0.025 routing grid in ``braid.setup`` is sized against the fanout's
    0.25 stub packing ("the legal minimum, track + clearance = 0.227, plus
    23 um"). That sentence is a rule computation and the grid is still a
    literal -- so a supplied geometry would not move it.
  * per-NET-CLASS clearance: the braid prices ONE scalar for the whole bus.
    Whatever the main router supplies will be one number too, so a board
    whose bus class differs from its Default class needs a decision that
    does not exist yet on either side.
"""

KRT_TOOL = {'scope': [], 'kind': 'utility'}   # #937: a research tool (awx), catalogued, shown at no door
import math
import os
import awx_settings
import sys
from dataclasses import dataclass

# ----------------------------------------------------------- the constants
# These are the literals this module replaces, and this is their one home.
SPEC_CLEARANCE = 0.1      # the spec clearance the chain plans and grades at
TRACK = 0.127             # the braid's lane track (5 mil)
HUG_OVER = 0.005          # ...and the hug's 5 um over the spec
VIA_SIZE = 0.25
VIA_DRILL = 0.15
GRID = 0.025              # the routing grid the chain plans and routes on (braid.setup)
FAN_TRACK = 0.1           # the production engine's fanout stub width
LANE_PITCH = 0.35         # braid.LPITCH
EXIT_PITCH = 0.38         # braid.MINP
# the pair step's reaches and widenings in the rules' units -- LANE pitches (braid.LANE_MIN) and PAIR pitches (a
# pair's track + gap, braid.PP): braid derives its constants from them at import, install() at install
PAIR_FANIN_LANES = 10.0         # braid.PAIR_FANIN, lane pitches round either of a pair's ends
PAIR_APPROACH_PITCHES = 4.5     # braid.PAIR_APPROACH, pair pitches

_ROUND = 6                # decimals every derived quantity lands on


def _r(x):
    """The 6-decimal normalization. See "FLOAT BITS" above -- without it
    ``clearance + HUG_OVER`` is one ULP off the 0.105 it replaces."""
    return round(float(x), _ROUND)


def pitches(track, clearance):
    """(the lanes' pitch, the exits' pitch) of lanes `track` wide at `clearance`. The chain plans its rings, its
    handoffs and a group's mouths a LANE PITCH apart and its teeth an EXIT PITCH apart; the two (LANE_PITCH,
    EXIT_PITCH) were chosen for the chain's own lane, TRACK at SPEC_CLEARANCE. A run at other sizes has them scaled
    as its lane's slice (its track and its hug) over that lane's, never under its own slice: read as fixed
    millimetres they left a narrower lane every ring and mouth as wide as before -- it held no lane more -- and a
    wider lane less room, part for part, than the chain's own. The chain's own sizes give its own two pitches, to
    the bit"""
    sl = _r(_r(track) + _r(_r(clearance) + HUG_OVER))
    k = sl / _r(TRACK + _r(SPEC_CLEARANCE + HUG_OVER))
    return max(sl, _r(LANE_PITCH * k)), max(sl, _r(EXIT_PITCH * k))


@dataclass(frozen=True)
class Rules:
    """The topo chain's design constants. Millimetres.

    ``hole_to_hole`` and ``edge_clearance`` may be None (nothing supplied);
    every other field is always a number.
    """
    clearance: float = SPEC_CLEARANCE
    track: float = TRACK
    via_size: float = VIA_SIZE
    via_drill: float = VIA_DRILL
    grid: float = GRID
    hole_to_hole: float = None
    edge_clearance: float = None
    fan_track: float = FAN_TRACK
    lane_pitch: float = LANE_PITCH
    exit_pitch: float = EXIT_PITCH
    #: the track-width minimum of a rule region the run's parts stand in (route_bus.region_sizes, read off the
    #: board's rules file by py_router): no stage draws a track below it of its own accord -- a rung of the fab
    #: escalation, a lane's necked end stretch, an array's escape a rung down. 0: none
    track_floor: float = 0.0
    #: the via minimums the board's rules file sets on a via the run lays -- its diameter, its drill and its ring
    #: (route_bus.region_sizes, read off the board by py_router's DesignRules.via_floors): no stage steps a via below
    #: them of its own accord -- a rung of the fab escalation, a via in a pad, an array's escape a rung down
    #: (rung_floors). 0: none
    via_floor: float = 0.0
    drill_floor: float = 0.0
    ring_floor: float = 0.0
    #: THE PAIR TABLE's file (pair_rules.PairTable as JSON: route_bus.region_sizes writes it), where the board's rules
    #: ask a pair of kinds of nets' copper more than `clearance` -- pair_rules.pair_view reads it. None: every pair of
    #: nets at `clearance`, the chain as it was
    pairs: str = None
    #: centre to centre of a pair's two legs where the project's net class of the run's pairs asks more than the run's own gap (pairs.space_of): a
    #: bus has one, its pairs' widest. 0: the run's own
    pair_space: float = 0.0
    source: str = 'awx/rules.py constants'
    notes: tuple = ()

    # -- derived -----------------------------------------------------------
    @property
    def hug(self):
        """``braid.CLEAR``: the spec plus 5 um so a hug does not sit exactly
        on it. 0.1 -> 0.105."""
        return _r(self.clearance + HUG_OVER)

    @property
    def fan_clear(self):
        """``source_realize.FAN_CLEAR``: the fanout lays at the spec."""
        return self.clearance

    @property
    def pair_gap(self):
        """A pair's P-to-N edge gap: the hug and a grid diagonal (the inner leg of a turn the pose router
        generates on the grid lands up to that much closer) -- or what the pairs' net class asks (`pair_space`). ``pairs.GAP``."""
        return max(_r(self.hug + math.sqrt(2) * self.grid), _r(self.pair_space - self.track))

    @property
    def lane_slice(self):
        """One lane's slice, track + hug. 0.232."""
        return _r(self.track + self.hug)

    # The five below are braid's / topo_strings' OWN expressions, in their
    # own order, unrounded -- see "FLOAT BITS". install() writes them back
    # over the module constants, all but half_sep, which no module holds.
    @property
    def half_sep(self):
        return (self.track + self.clearance) / 2

    @property
    def via_need(self):
        return self.via_size / 2 + self.hug + self.track / 2 + 0.03  # braid.VIA_NEED

    @property
    def lane_min(self):
        return self.track + self.hug + 0.02          # braid.LANE_MIN

    @property
    def end_keep(self):
        return self.track + self.hug + 0.05          # braid.END_KEEP

    @property
    def margin_out(self):
        return self.clearance + self.track / 2       # topo_strings.MARGIN_OUT

    # -- the handover ------------------------------------------------------
    @classmethod
    def from_router_config(cls, cfg, fan_track=None):
        """Build the chain's rules from a py_router routing config.

        THIS IS THE SEAM, and it is deliberately the only one. When the main
        router drives the topo chain, the geometry comes from the router --
        which has already resolved it from the board's net classes, its
        ``.kicad_dru`` rules and the fab tier -- and the chain derives its
        own quantities from that by the formulas above. Nothing here reads a
        board.

        ``cfg`` is anything carrying the four names a `GridRouteConfig` has:
        ``clearance``, ``track_width``, ``via_size``, ``via_drill`` (a
        ``via_diameter`` spelling is accepted for the writer-side name).
        ``hole_to_hole_clearance`` and ``board_edge_clearance`` are carried
        across when present.

        TWO THINGS A ROUTER CONFIG CANNOT SAY, and they are not invented:

        * **the two track widths.** The chain lays the fanout's stubs
          narrower than the braid's lanes on purpose, and a router config
          has ONE ``track_width``. So the supplied width becomes BOTH unless
          the caller passes ``fan_track`` -- the split is a chain decision
          and stays an explicit argument rather than a silent ratio.

        The pitches are the supplied lane's (``pitches``): the chain's own
        0.35 / 0.38 scaled as its slice, never below one lane's slice.
        """
        def get(*names):
            for n in names:
                v = getattr(cfg, n, None)
                if v is not None:
                    try:
                        return float(v)
                    except (TypeError, ValueError):
                        pass
            return None

        clearance = get('clearance')
        track = get('track_width')
        if clearance is None or track is None:
            raise ValueError(
                'from_router_config needs at least clearance and track_width; '
                f'got clearance={clearance!r} track_width={track!r}')
        clearance, track = _r(clearance), _r(track)
        via_size = get('via_size', 'via_diameter')
        via_drill = get('via_drill')
        lane_p, exit_p = pitches(track, clearance)
        return cls(
            clearance=clearance,
            track=track,
            via_size=_r(via_size) if via_size is not None else VIA_SIZE,
            via_drill=_r(via_drill) if via_drill is not None else VIA_DRILL,
            grid=_r(get('grid_step')) if get('grid_step') is not None else GRID,
            hole_to_hole=get('hole_to_hole_clearance'),
            edge_clearance=get('board_edge_clearance'),
            fan_track=_r(fan_track) if fan_track is not None else track,
            lane_pitch=lane_p,
            exit_pitch=exit_p,
            source=f'router config ({type(cfg).__name__})',
            notes=(() if fan_track is not None else
                   ('fan_track = the supplied track_width (the caller did '
                    'not split the chain\'s two track widths)',)))

    def describe(self):
        """One line per quantity -- what a stage prints, so the numbers it
        is using are visible rather than assumed."""
        out = [f'rules ({self.source}):']
        for k in ('clearance', 'track', 'via_size', 'via_drill', 'grid',
                  'hole_to_hole', 'edge_clearance', 'fan_track',
                  'lane_pitch', 'exit_pitch'):
            v = getattr(self, k)
            out.append(f'  {k:16s} {"-" if v is None else v}')
        out.append(f'  {"hug (derived)":16s} {self.hug}   clearance + {HUG_OVER}')
        out.append(f'  {"lane_slice":16s} {self.lane_slice}   track + hug')
        out.append(f'  {"pair_gap":16s} {self.pair_gap}   hug + a grid diagonal')
        for n in self.notes:
            out.append(f'  note: {n}')
        return '\n'.join(out)


DEFAULT = Rules()
"""The chain's constants.

Every module's constant is initialized from `active()`, which is this when
nothing is supplied, so a module used without an install or a supply
behaves exactly as it did when the numbers were literals.
"""


# ------------------------------------------------------- supplying a run's rules

SETTING = 'AWX_RULES'
"""The setting a driver supplies a run's rules through (awx_settings: given
for a stage in the driver's own process, the environment for a stage in a
process of its own): `as_setting(rules)`, the numeric fields as
``name=value`` pairs (a float's repr reads back to the same float; ``none``
for an unset floor). route_bus.py resolves the chain's sizes as route.py
resolves its own and supplies them to every stage; without it every stage
has the constants."""

_NUMBERS = ('clearance', 'track', 'via_size', 'via_drill', 'grid', 'hole_to_hole', 'edge_clearance', 'fan_track',
            'lane_pitch', 'exit_pitch', 'track_floor', 'via_floor', 'drill_floor', 'ring_floor', 'pair_space')


def rung_floors(rules=None):
    """The floors a step-down of the fab ladder keeps a via of the run at (`rules`, else the active): {FLOOR_KEYS
    name: mm} of the rules' via minimums that are set -- passed as fab_tiers.escalation_rungs' `extra_floors`, which
    raises every rung to them under every policy. {} where the board's rules file sets none: the ladder as it is"""
    r = rules or active()
    return {k: v for k, v in (('via_diameter', r.via_floor), ('via_drill', r.drill_floor),
                              ('annular', r.ring_floor)) if v}


def as_setting(rules):
    """``rules`` as the value of SETTING (and the pair table's file, where there is one: `pairs`)."""
    from urllib.parse import quote
    return ' '.join(f'{k}={"none" if getattr(rules, k) is None else repr(float(getattr(rules, k)))}'
                    for k in _NUMBERS) + (f' pairs={quote(rules.pairs)}' if getattr(rules, 'pairs', None) else '')


def supplied():
    """The rules SETTING supplies, or None."""
    raw = awx_settings.get(SETTING)
    if not raw:
        return None
    d = {}
    for tok in raw.split():
        k, v = tok.split('=', 1)
        if k == 'pairs':
            from urllib.parse import unquote
            d[k] = unquote(v)
            continue
        if k not in _NUMBERS:
            raise ValueError(f'{SETTING}: no rule {k!r}')
        d[k] = None if v == 'none' else float(v)
    return Rules(source=f'supplied ({SETTING})', **d)


# --------------------------------------------------------------- installing

ACTIVE = None
"""The Rules the last `install` put in place (None = the modules carry what
they were initialized with). `active()` reads it."""


def fan_via_reach(rules):
    """How far a via keeps another net's ESCAPE run (a fanout track) off it, as the router keeps a track's grid cells
    off a via: its RING (pairs.via_ring) -- the via-to-track clearance rounded up to whole grid cells, plus a quarter
    cell for a track passing between grid points diagonally -- for a fanout track. 0.28125 at the defaults, 0.38125 at
    the zynq LVDS's 0.45 mm via, 0.09 clearance and 0.12 escapes. (select_moves._VIA_REACH, the ends model's and the
    fanout's site-against-run conflicts: a fixed 0.30 let the LVDS's vias stand 0.30 to 0.38 off another net's run;
    rounded up to two grid steps it was 0.40, exactly where a 0.8 mm array's dog-bone stands off the next ball line --
    every dog-bone met every neighbouring row's run, and the ends had no plan)"""
    return (math.ceil((rules.via_size / 2 + rules.fan_track / 2 + rules.clearance) / rules.grid - 1e-9) + 0.25) \
        * rules.grid


def fan_via_clear(rules):
    """How far a via keeps another net's escape run off it where the run is laid EXACTLY as planned, not routed on a
    grid: the escape fanout (escape_plan) lays its moves as they are, and joint_escape plans the shared array's runs at
    exactly this -- the via's radius, the run's half width and the clearance. fan_via_reach's grid ring is 0.40625 at
    0.45 mm vias, 0.12 escapes and 0.1 clearance: past the 0.4 a 0.8 mm array's dog-bone stands off the next ball line,
    so every dog-bone met every neighbouring line's run on every layer, and the ends model found no plan with no
    conflict for sdi_mipi_conv's SDI bus on four routing layers or on eight (11 of 15 teeth at most), where the joint
    escape laid them"""
    return rules.via_size / 2 + rules.fan_track / 2 + rules.clearance


def active():
    """The rules in force in this process: the last installed, else the
    supplied (SETTING), else DEFAULT. A module initializes its constants
    from it, so a stage that never installs -- run in a process of its own,
    the run's rules supplied -- still reads the run's."""
    if ACTIVE is not None:
        return ACTIVE
    return supplied() or DEFAULT


def install(rules, verbose=False):
    """Write ``rules`` into the module constants the chain reads.

    Only touches modules ALREADY IMPORTED, so this file never imports the
    chain and can never make an import cycle; a stage installs after its own
    imports, which is where the constants live. Idempotent. Returns the list
    of ``module.NAME`` it set.
    """
    global ACTIVE
    ACTIVE = rules
    done = []

    def _modules(mod):
        """Every live module object for the logical name ``mod``.

        THE `__main__` TRAP, and it is not theoretical -- it shipped in the
        first version of this file and a control run caught it. A stage was
        run as ``python3 braid.py``, so the router's own module was named
        ``__main__``: ``sys.modules['braid']`` is absent and a plain
        ``sys.modules.get('braid')`` writes NOTHING, silently, while the
        stage prints the rules it is not using.

        Both can also be live at once (a stage run as a script that ALSO
        imports the module under its own name gets two distinct module
        objects), so this returns a list and every one is written.
        """
        out = []
        m = sys.modules.get(mod)
        if m is not None:
            out.append(m)
        main = sys.modules.get('__main__')
        if main is not None and main not in out:
            f = getattr(main, '__file__', '') or ''
            if os.path.splitext(os.path.basename(f))[0] == mod:
                out.append(main)
        return out

    def put(mod, name, value):
        for m in _modules(mod):
            if not hasattr(m, name):
                continue
            setattr(m, name, value)
            if f'{mod}.{name}' not in done:
                done.append(f'{mod}.{name}')

    # topo_strings: the spec, the lane track, and the margin derived from them
    put('topo_strings', 'TRACK', rules.track)
    put('topo_strings', 'SPEC_CLEAR', rules.clearance)
    put('topo_strings', 'MARGIN_OUT', rules.margin_out)

    # braid: the five numbers and the constants derived from them
    put('braid', 'TRACK', rules.track)
    put('braid', 'CLEAR', rules.hug)
    put('braid', 'SPEC_CLEARANCE', rules.clearance)
    put('braid', 'VIA_SIZE', rules.via_size)
    put('braid', 'VIA_DRILL', rules.via_drill)
    put('braid', 'VIA_NEED', rules.via_need)
    put('braid', 'LANE_MIN', rules.lane_min)
    put('braid', 'END_KEEP', rules.end_keep)
    put('braid', 'LPITCH', rules.lane_pitch)
    put('braid', 'MINP', rules.exit_pitch)
    put('braid', 'GRID', rules.grid)

    # pairs: the pair gap
    put('pairs', 'GAP', rules.pair_gap)

    # source_realize: the production engine's fanout geometry
    put('source_realize', 'FAN_TRACK', rules.fan_track)
    put('source_realize', 'FAN_CLEAR', rules.fan_clear)

    # the constants other modules DERIVE from these at import, each in its module's own expression and order, so an
    # install leaves every module exactly as a fresh import under the same rules does (test_622_rules_supplied): a
    # module imported before the install -- a GUI's process, an earlier stage in the driver's -- is not re-imported
    put('braid', 'PAIR_FANIN', PAIR_FANIN_LANES * rules.lane_min)
    for m in _modules('pairs'):
        pp = rules.track + m.GAP                                  # pairs.pitch(TRACK), after GAP above
        put('pairs', 'MAX_SEP', max(2.0 * rules.lane_pitch, pp + rules.lane_pitch))
        put('braid', 'PP', pp)
        put('braid', 'PAIR_APPROACH', PAIR_APPROACH_PITCHES * pp)
    stack = rules.track + rules.clearance + HUG_OVER
    put('select_moves', '_STACK_PITCH', stack)
    put('select_moves', '_VIA_REACH', fan_via_reach(rules))
    # whole_solve, which the ends model's solve check imports into the driver: its sizes as it derives them
    put('whole_solve', 'TRK', rules.track)
    put('whole_solve', 'CLR', rules.hug)
    put('whole_solve', 'VIA', rules.via_size)
    put('whole_solve', 'VNEED', rules.via_need)
    put('whole_solve', 'PITCH', rules.lane_min)
    put('whole_solve', 'LEGROOM', rules.lane_min)
    put('whole_solve', 'GRID', rules.lane_min / 5)
    put('whole_solve', 'MARG', rules.hug)
    put('whole_solve', 'FACE_ROOM', 2 * rules.via_need)
    put('whole_ends', 'DUP_TOL', stack / 2)
    put('whole_ends', '_LANE_PITCH', rules.lane_min)
    put('whole_ends', '_CHG_ROOM', 2 * 1.1 * rules.via_need)
    put('plan_audit', 'TINY', rules.track / 25)
    put('whole_feedback', 'FRONT', 2 * rules.via_need + rules.lane_min)

    if verbose:
        print(rules.describe(), flush=True)
    return done


def install_defaults(verbose=False):
    """What a stage's ``main()`` calls: put the run's rules in place -- the
    ones the driver supplied (SETTING: route_bus.py's, the router's sizes
    through `Rules.from_router_config`), else the chain's constants, which
    is what the modules already hold (inert)."""
    r = supplied() or DEFAULT
    install(r, verbose=verbose)
    return r


def main(argv=None):
    """``rules.py [--key clearance]`` -- the chain's constants.
    ``--key`` prints one bare number, for `chain_k.sh`."""
    import argparse
    ap = argparse.ArgumentParser(description='the topo chain design constants')
    ap.add_argument('--key', default=None,
                    help='print just this field, bare (for chain_k.sh)')
    a = ap.parse_args(argv)
    if a.key:
        v = getattr(DEFAULT, a.key, None)
        print('' if v is None else v)
        return 0
    print(DEFAULT.describe())
    return 0


if __name__ == '__main__':
    sys.exit(main())
