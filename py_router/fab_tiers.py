"""JLCPCB fab-capability floors, modelled as selectable cost tiers (issue #237),
and the ESCALATION POLICY that says how far below a requested size a routing
step may go (#857 / #842, docs/design-rules-proposal.md).

A *fab tier* is the manufacturing floor the router may shrink tracks/vias/
clearances DOWN toward when a route needs it and the policy allows it:

  - ``standard``  (no extra fab cost): a HARD floor. Nothing on the board
                  goes below it. Opt-in.
  - ``advanced``  (JLC "more costly" tier): the tight floor (0.25/0.15 via,
                  0.09 mm track/clearance, ...). A hard floor too. Opt-in.
  - ``auto``      (default, ``routing_defaults.FAB_TIER``): the standard floor
                  first, escalating to ``advanced`` (with a warning, counted
                  in the run summary) when a fine-pitch fan-out, a plane tap
                  or a last-resort via genuinely cannot fit at the standard
                  floor. Completion first (#857/#530): every escalation is
                  disclosed -- it used to happen silently, 149 times on one
                  board.

An optional ``--fab-overrides FILE`` (a plain ``key = value`` text file) overlays
the selected tier, replacing **only** the floor values listed in the file (the rest
come from the base tier). Supplying overrides pins the floor to a single **hard**
rung -- escalation is disabled, because the file states the user's exact fab limits.

The **escalation policy** (``--escalation``, one shared control in the GUI) is
orthogonal to the tier and bounds every descent site in the engine:

  - ``off``    sizes and clearances are exact. A net that cannot complete at
               them fails and is reported; nothing is narrowed or shrunk,
               with one bounded exception: a wide (power / impedance) net may
               neck below its width for at most
               ``routing_defaults.PAD_ENTRY_NECK_MM`` (2 mm) of routed path
               at a pad entry -- the stretch a wide rail cannot keep into a
               narrow pin: a whole edge that short, the last stretch into the
               pin of a longer edge whose rest keeps the net's width (#1452),
               or one via-to-pad tap. A longer neck fails the edge, and the
               failure names the allowance and the edge's span. A power net's under-width copper is in the ledger
               (route.py's ``power copper shipped under width`` row), so
               ``--strict-sizes`` still sees it.
  - ``board``  THE BOARD'S OWN RULES ARE KEPT (:func:`keeps_board_rules`): of
               two values the stricter one holds, and what KiCad grades the
               INPUT project at is never gone below.
                 * Every size the run is given is raised to it
                   (:func:`enforce_fab_floors`): clearance to the Default class
                   floored at ``rules.min_clearance``, the other sizes to Board
                   Setup's ``rules.min_*``. A rule the project leaves out counts
                   at KiCad's factory value (``KICAD_FACTORY_RULES``: track 0.2,
                   via 0.5 / drill 0.3, hole-to-hole 0.25, copper-to-edge 0.5;
                   :func:`graded_board_floors`).
                 * A failing net may be retried narrower / with a smaller via
                   down to those values and no further, and at no smaller
                   clearance. One that cannot complete stays open and is named
                   with the rule (``design_rules.held_open_rows``).
                 * Copper keeps Board Setup's distance from another net's holes
                   (``DesignRules._keep_board_holes``; under ``off`` too).
                 * The project is not written down to what was routed, as with
                   ``--no-fix-drc-settings``: the output keeps the input's.
               With a ``--clearance-ceiling`` the classes do not count, by the
               operator's word, and the policy only bounds the descents: down to
               the declared ``rules.min_*`` (a key the board leaves unset falls
               back to the fab tier floor, clearance to the Default class,
               #1160; a minimum the run's own request is below is stale), and
               the writeback lowers the project to what was routed. With
               ``--no-fix-drc-settings`` beside the ceiling every floor is what
               KiCad grades the input project at (#1262, #1287), and a request
               already below one keeps the request as that key's floor.
               ``.kicad_dru`` layer rules and pad clearance overrides keep their
               usual precedence either way: they replace the base clearance
               where they apply.
  - ``fab``    (default) additionally may go below the board's floors down to
               the fab tier floor (the pre-#857 reach), disclosed.

Every descent is recorded in a per-run LEDGER (``note_narrowing`` /
``escalation_summary``) that the routing mains put in JSON_SUMMARY and print
once at the end of the run; ``--strict-sizes`` turns a non-empty ledger into a
non-zero exit.

Values are sourced from jlcpcb.com/capabilities (saved at ~/Downloads/pcb_specs.mhtml,
2026-06): standard via 0.20 drill / 0.45 dia, advanced 0.15 / 0.25 ("more costly");
min drill 0.20 vs 0.15; track/clearance 0.10/0.10 (1-2 layer) vs 0.09/0.09 multilayer
(3 mil OK in BGA fan-outs); PTH annular recommended 0.25 (2L) / 0.20 (ML) vs absolute
minimum 0.18 / 0.15; Via hole-to-hole 0.20, Pad hole-to-hole 0.45.

This module is intentionally **stdlib-only** so the lightweight DRC-settings script can
import it without pulling in the PCB parser. ``list_nets`` re-exports the public names,
so ``from list_nets import fab_floors`` keeps working.
"""

import collections
import os

import routing_defaults as defaults
import re

# Flat floor keys every tier dict carries. Also the set an override file may set.
FLOOR_KEYS = ('clearance', 'track_width', 'via_diameter', 'via_drill',
              'hole_to_hole', 'pad_hole_to_hole', 'annular', 'board_edge')

# Which layer BUCKET a floor came from -- see fab_floor_bucket. Deliberately a
# separate object from the floor dict: a floor and its provenance must not be
# confusable, and FLOOR_KEYS is a written-out public contract.
FabBucket = collections.namedtuple(
    'FabBucket',
    ('bucket', 'requested', 'bucketed', 'saturated', 'buckets',
     'fine_via_rung'))

# _FAB_FLOORS[layer_count][tier] -> flat floor dict. Layer count is bucketed to
# 2 (1-2 layer) vs 4 (multilayer). 'standard' preserves the historical floors so a
# bare default run is unchanged; 'advanced' is the JLC tighter/more-costly tier and
# is also the rung 'auto' escalates to. 'pad_hole_to_hole' and the annular
# recommended/abs-min split are per the JLC spec; 'annular' is informational (the
# fan-out via clamp derives its own min annular from the via dia/drill). A BOARD's
# declared ring is not: under --escalation board it raises each rung's via to
# hold it round the rung's drill (_apply_board_floors, #1579).
_FAB_FLOORS = {
    2: {
        'standard': {'clearance': 0.127, 'track_width': 0.127,
                     'via_diameter': 0.45, 'via_drill': 0.20,
                     'hole_to_hole': 0.20, 'pad_hole_to_hole': 0.45,
                     'annular': 0.25, 'board_edge': 0.20},
        'advanced': {'clearance': 0.10, 'track_width': 0.10,
                     'via_diameter': 0.25, 'via_drill': 0.15,
                     'hole_to_hole': 0.20, 'pad_hole_to_hole': 0.45,
                     'annular': 0.18, 'board_edge': 0.20},
    },
    4: {
        'standard': {'clearance': 0.10, 'track_width': 0.0889,
                     'via_diameter': 0.45, 'via_drill': 0.20,
                     'hole_to_hole': 0.20, 'pad_hole_to_hole': 0.45,
                     'annular': 0.20, 'board_edge': 0.20},
        'advanced': {'clearance': 0.09, 'track_width': 0.0762,
                     'via_diameter': 0.25, 'via_drill': 0.15,
                     'hole_to_hole': 0.20, 'pad_hole_to_hole': 0.45,
                     'annular': 0.15, 'board_edge': 0.20},
    },
}

#: #502: the drill aspect ratio (board thickness / finished hole) each tier's
#: through via is plated at: the tier's own floor drill at the 1.6 mm board a
#: fab quotes its minimum drill for (1.6 / 0.20, 1.6 / 0.15). It raises
#: nothing on a board up to 1.6 mm thick; on a thicker one a rung's smallest
#: hole is thickness / ratio (:func:`min_drill_for_thickness`).
ASPECT_REFERENCE_THICKNESS = 1.6
MAX_ASPECT_RATIO = {'standard': 8.0, 'advanced': 10.67}
#: A fab holds a board's finished thickness to +-10%, so a board is drilled as
#: the nominal it is within 10% of: a drill legal at a thickness T stays legal
#: up to T * 1.1 (a 1.6 mm board whose stackup sums to 1.63 is a 1.6 mm board,
#: and its 0.15 drill is the one a fab quotes for it). Past that the drill is
#: raised to the full thickness / ratio.
ASPECT_THICKNESS_TOLERANCE = 0.10
#: The thickest standard fab board (mm). A declared thickness past it is taken
#: for a stackup that was never set (KiCad gives every dielectric a layer adds
#: 1.51 mm, so a 4-layer board left at its 2-layer stackup reads 4.67 mm), not
#: for the board the fab drills: the aspect floor stays inert and the run warns.
MAX_STANDARD_THICKNESS = 3.2

TIERS = ('standard', 'advanced', 'auto')
ESCALATION_POLICIES = ('off', 'board', 'fab')
# The defaults live in routing_defaults (ONE place, read by the CLIs and the
# GUI alike); these names are the module's view of them.
DEFAULT_TIER = defaults.FAB_TIER
DEFAULT_ESCALATION = defaults.ESCALATION

# .kicad_pro board.design_settings.rules key -> FLOOR_KEYS entry, for the
# 'board' policy. min_clearance is included: KiCad enforces it as the one
# absolute clearance floor, so a descent may not cross it either.
BOARD_RULE_TO_FLOOR_KEY = {
    'min_clearance': 'clearance',
    'min_track_width': 'track_width',
    'min_via_diameter': 'via_diameter',
    'min_through_hole_diameter': 'via_drill',
    'min_hole_to_hole': 'hole_to_hole',
    'min_via_annular_width': 'annular',
    'min_copper_edge_clearance': 'board_edge',
}

#: KiCad's factory value (mm) for each rule BOARD_RULE_TO_FLOOR_KEY reads: what
#: KiCad loads, and grades the board at, for a rule the .kicad_pro leaves out
#: (#1287). These are the DEFAULT_* constants BOARD_DESIGN_SETTINGS initialises
#: from, read off pcbnew 10.0 (fix_kicad_drc_settings.pcbnew_rule_defaults reads
#: the same names live); the annular ring has no constant of its own and KiCad
#: derives it, (0.5 - 0.3) / 2. A fixed table, not a pcbnew probe, so a CLI
#: run's copper does not depend on which KiCad its interpreter carries. pcbnew
#: 9.0 differs in one key, min_track_width 0.0; 0.2 is the stricter of the two.
KICAD_FACTORY_RULES = {
    'min_clearance': 0.0,
    'min_track_width': 0.2,
    'min_via_diameter': 0.5,
    'min_through_hole_diameter': 0.3,
    'min_hole_to_hole': 0.25,
    'min_via_annular_width': 0.1,
    'min_copper_edge_clearance': 0.5,
}


# --- Process-wide selected tier + policy ------------------------------------
# The active tier is a module-global so the dozens of deep ``fab_floors(n)`` call
# sites need not each thread a tier param. It is set once per run, near the start:
# each CLI calls ``set_default_fab_tier`` after arg parsing, and each in-process GUI
# routing action calls ``set_fab_tier_from_config`` at entry. There is no
# save/restore around an engine body -- the global simply holds the last value set,
# so a caller that routes without first setting the tier inherits the previous run's
# value. The in-process GUI avoids one tab's custom file leaking into the next by
# re-setting the tier from its own config at the start of every routing action.
# NOTE: process-wide, not thread-local -- engines run serially.
_DEFAULT_TIER = DEFAULT_TIER
_DEFAULT_OVERRIDES = {}
_escalation_warned = set()

# The escalation policy and the board's own declared floors (FLOOR_KEYS
# vocabulary, only the keys the board declares > 0), set per run the same way.
_ESCALATION = DEFAULT_ESCALATION
_BOARD_FLOORS = {}
#: whether the policy was set with the board's floors read (an empty dict: the
#: board declares none, or the run's own request is below each)
_BOARD_FLOORS_READ = False
# #1630: the clearance floor of a RULE- or CLASS-set clearance when #1262
# raised the base floor to the Default class (``--escalation board`` with the
# writeback off): the board minimum KiCad grades such a clearance at, which
# the Default class does not bind. None = no such raise this run.
_BOARD_RULE_CLEARANCE = None
# #1914: the copper-to-hole floor the descent ladder PREFERS a via's ring to
# hold, as a (hole_clearance, clearance) pair in mm, set per run the same way
# and cleared at the start of each run (set_escalation_policy). None = not
# installed: the ladder is the tier's, unchanged.
_VIA_HOLE_CLEARANCE = None
# #1775: whether this run's DRC-floor writeback will run (--no-fix-drc-settings
# / the GUI's "Fix DRC settings" box unticked = False): a via below a Board
# Setup minimum the writeback will not lower ships graded against it.
_WRITEBACK = True

# #502: the board's thickness in mm (``BoardInfo.board_thickness``), set per
# run the same way; None = unknown, and the aspect-ratio floor is inert.
_BOARD_THICKNESS = None
# "the installed thickness", for the functions that also take one explicitly
_INSTALLED = object()

#: The key :func:`floor_board_clearance_at_class` carries that floor under in
#: the floors dict it returns; :func:`set_escalation_policy` reads it off.
RULE_CLEARANCE_KEY = 'rule_clearance'

#: None, or for a run that keeps the board's own rules
#: (:func:`keeps_board_rules`) its floors that are no FLOOR_KEYS key
#: (:func:`own_rule_floors`), and the key the floors dict carries them under,
#: read off the same way.
_OWN_RULES = None
OWN_RULES_KEY = 'own_rules'

# The per-run LEDGER: what went below a requested size, where, and by how much.
_LEDGER = {'narrowed': [], 'fab_tier': [], 'ceiling_lowered': {}, 'classes_kept': set(), 'not_the_edge': set()}


def set_default_fab_tier(tier, overrides=None):
    """Set the process-wide active fab tier (and custom overrides). Resets the
    per-run escalation-warning dedupe so a new run warns afresh."""
    global _DEFAULT_TIER, _DEFAULT_OVERRIDES
    _DEFAULT_TIER = tier or DEFAULT_TIER
    _DEFAULT_OVERRIDES = dict(overrides or {})
    _escalation_warned.clear()


def get_default_fab_tier():
    """Return the active ``(tier, overrides_dict)`` -- pass back to
    ``set_default_fab_tier(*prev)`` to restore."""
    return (_DEFAULT_TIER, dict(_DEFAULT_OVERRIDES))


def set_escalation_policy(policy, board_floors=None, writeback=True):
    """Set the process-wide escalation policy and the board's declared floors
    (a FLOOR_KEYS dict, e.g. from ``design_rules.board_floor_dict``). Resets
    the per-run ledger: this marks the start of a run. A
    :data:`RULE_CLEARANCE_KEY` entry is the floor of rule- and class-set
    clearances (:func:`rule_fab_floors`, #1630), an :data:`OWN_RULES_KEY`
    entry says the run keeps the board's own rules. ``writeback`` is whether
    the run's DRC-floor writeback will run (:func:`project_writeback`,
    #1775)."""
    global _ESCALATION, _BOARD_FLOORS, _BOARD_RULE_CLEARANCE, _WRITEBACK
    global _VIA_HOLE_CLEARANCE, _BOARD_FLOORS_READ, _OWN_RULES
    _OWN_RULES = (board_floors or {}).get(OWN_RULES_KEY) or None
    _WRITEBACK = bool(writeback) and not _OWN_RULES
    # #1914: a run installs its own copper-to-hole pair after this call (the
    # two fronts' setters do); one run's pair never carries into the next.
    _VIA_HOLE_CLEARANCE = None
    policy = policy or DEFAULT_ESCALATION
    if policy not in ESCALATION_POLICIES:
        raise ValueError(f"unknown escalation policy {policy!r} "
                         f"(expected one of {ESCALATION_POLICIES})")
    _ESCALATION = policy
    _BOARD_FLOORS_READ = board_floors is not None
    _BOARD_FLOORS = {k: float(v) for k, v in (board_floors or {}).items()
                     if k in FLOOR_KEYS and v is not None and float(v) > 0}
    rc = (board_floors or {}).get(RULE_CLEARANCE_KEY)
    _BOARD_RULE_CLEARANCE = float(rc) if rc is not None else None
    reset_ledger()


def set_board_thickness(thickness):
    """Install this run's board thickness in mm (#502), or None for unknown.
    A thickness past :data:`MAX_STANDARD_THICKNESS` is installed (it is what
    the board declares) but raises nothing, and is warned about here."""
    global _BOARD_THICKNESS
    _BOARD_THICKNESS = float(thickness) if thickness and float(thickness) > 0 else None
    warning = aspect_inert_warning(_BOARD_THICKNESS)
    if warning:
        print(f"WARNING: {warning}")


def aspect_inert_warning(thickness):
    """#502: why the drill aspect-ratio floor is not applied to a board
    ``thickness`` mm thick, or None when it is (or the thickness is unknown)."""
    if not thickness or thickness <= MAX_STANDARD_THICKNESS + 1e-9:
        return None
    return (f"the board declares a {thickness:g} mm thickness, past the "
            f"{MAX_STANDARD_THICKNESS:g} mm thickest standard board: the drill "
            f"aspect-ratio floor is not applied. Check the Board Setup stackup "
            f"(a dielectric left at KiCad's 1.51 mm default reads this way) and "
            f"set the thickness the board is made at (#502).")


def get_board_thickness():
    return _BOARD_THICKNESS


def get_escalation_policy():
    """``(policy, board_floors_dict)`` -- pass back to
    ``set_escalation_policy(*prev)`` to restore."""
    floors = dict(_BOARD_FLOORS)
    if _BOARD_RULE_CLEARANCE is not None:
        floors[RULE_CLEARANCE_KEY] = _BOARD_RULE_CLEARANCE
    if _OWN_RULES:
        floors[OWN_RULES_KEY] = dict(_OWN_RULES)
    return (_ESCALATION, floors)


def board_minimum_held(key, declared):
    """The Board Setup minimum ``declared`` of ``key`` (a FLOOR_KEYS name) as
    it holds a DESCENT of this run, None where it holds none. Under ``fab`` it
    is soft. Under ``board`` it holds, but for one the run's own request is
    already below (:func:`drop_stale_board_floors`: the writeback lowers it to
    the request, so a neck to the request is legal copper). Under ``off``, and
    where the policy was set without the board's floors, it is ``declared``."""
    if _ESCALATION == 'fab':
        return None
    if _ESCALATION == 'board' and _BOARD_FLOORS_READ:
        return _BOARD_FLOORS.get(key)
    return declared


def own_rules_asked(policy, clearance_ceiling=None):
    """Does a run at this policy keep the board's own rules: ``board``, unless
    a ``--clearance-ceiling`` says that the net classes do not count. The one
    reading of it, for both fronts."""
    return policy == 'board' and clearance_ceiling is None


def keeps_board_rules():
    """True when this run keeps the board's own rules
    (:func:`own_rules_asked`): of two values the stricter one holds, the
    project ships as it came, and what KiCad grades it at is gone below by
    nothing the run lays."""
    return bool(_OWN_RULES)


def rules_are_promised():
    """True when the run promised the input board's declared rules: under
    ``--escalation off``, and where it keeps the board's own rules
    (:func:`keeps_board_rules`). Under ``off`` the DRC writeback still records
    what the RUN asked for (an explicit ``--clearance``,
    ``--clearance-ceiling``, ``--track-width``, via size) and the copper it
    added, but never lowers a floor to an object the input already held below
    it (``fix_kicad_drc_settings.RunMinima``)."""
    return _ESCALATION == 'off' or keeps_board_rules()


def routes_to_graded_rules():
    """True when the router must route to the rules KiCad grades the INPUT
    board at -- the declared rule, else KiCad's factory value -- because no
    writeback will lower them to what was routed (``--no-fix-drc-settings``)
    or the run promised them (:func:`rules_are_promised`)."""
    return (not project_writeback()) or rules_are_promised()


def project_writeback():
    """True when this run's DRC-floor writeback will run (the default), False
    under ``--no-fix-drc-settings`` or the GUI's box unticked (#1775), and
    where the run keeps the board's own rules."""
    return _WRITEBACK


def may_narrow():
    """False under ``--escalation off``: no descent site may shrink anything."""
    return _ESCALATION != 'off'


#: The ``kicad_routing_tools`` record that says ``rules.min_clearance`` holds a
#: PAD clearance override, not a board minimum (#1369):
#: ``{"rule": <the min_clearance the #530 cap wrote, mm>,
#:    "board": <what the board's own min_clearance reads without it, mm>}``.
#: Written by the DRC-floor writebacks (fix_kicad_drc_settings
#: ``record_pad_override_floor`` / ``record_live_pad_override_floor``, through
#: tool_records); read by :func:`board_declared_min_clearance`.
PAD_OVERRIDE_FLOOR_KEY = "pad_override_min_clearance"


def board_declared_min_clearance(min_clearance, records):
    """``rules.min_clearance`` as the BOARD declares it, for
    ``--escalation board`` (#1369).

    The writeback caps ``rules.min_clearance`` at the smallest pad clearance
    override the router honoured (#530), because KiCad floors an override
    there. That number is a property of one part, not a minimum the board
    declares, yet the escalation resolver read it as "the board's own
    minimum" and rescued nets that carry no override down to it. When the
    project's ``records`` (the ``kicad_routing_tools`` namespace, read through
    tool_records) carry :data:`PAD_OVERRIDE_FLOOR_KEY` and the rule still
    holds the value that record says the cap wrote, the board's own minimum is
    the record's ``board`` value. Any other rule value -- one a later step or
    the user changed -- is the board's, and is returned as it is."""
    rec = (records or {}).get(PAD_OVERRIDE_FLOOR_KEY)
    if not isinstance(rec, dict) or not isinstance(min_clearance, (int, float)):
        return min_clearance
    try:
        rule, board = float(rec.get("rule")), float(rec.get("board"))
    except (TypeError, ValueError):
        return min_clearance
    if board > 0 and abs(float(min_clearance) - rule) <= 5e-6:
        return board
    return min_clearance


def board_floors_from_rules(rules, default_class_clearance=None):
    """Translate a ``rules.min_*`` dict (.kicad_pro) into FLOOR_KEYS vocabulary.
    Zero / absent keys are UNSET (KiCad writes 0 for 'not configured').

    ``default_class_clearance`` (#1160) is the Default net class's clearance:
    the clearance floor when ``min_clearance`` is unset. A board that leaves
    Board Setup's minimum at 0 still grades every Default net at its class,
    so ``--escalation board`` must not descend below it. interf_u
    (min_clearance 0, class 0.254) rescued 9 gaps down to 0.127 under board.
    A DECLARED min_clearance below the class still wins here; when the
    project writeback will not run, :func:`board_policy_floors` raises the
    clearance floor to the class as well (#1262)."""
    out = {}
    for rk, fk in BOARD_RULE_TO_FLOOR_KEY.items():
        v = (rules or {}).get(rk)
        if isinstance(v, (int, float)) and v > 0:
            out[fk] = float(v)
    if 'clearance' not in out and isinstance(default_class_clearance, (int, float)) \
            and default_class_clearance > 0:
        out['clearance'] = float(default_class_clearance)
    return out


def graded_board_floors(rules, announce=False):
    """What KiCad grades an UNCHANGED project's ``rules.min_*`` at, in
    FLOOR_KEYS vocabulary (#1287): a rule the project declares at its value,
    and one it leaves out at KiCad's factory value
    (:data:`KICAD_FACTORY_RULES`), which is what KiCad loads for it. A
    declared 0 is KiCad's "no check" and gives no floor. ``rules`` empty (a
    board with no project) leaves every rule out.

    :func:`board_floors_from_rules` reads the same dict for when the project
    writeback WILL run. There an unset rule bounds nothing, because the
    writeback sets it to the routed floor. Without the writeback the input
    project ships as it is, and an unset ``min_track_width`` is graded at 0.2
    on KiCad 10: a 4-layer board rescued nets at the 0.0889 fab floor under
    ``--escalation board`` and kicad-cli flagged them all (#1287)."""
    out, factory = {}, []
    rules = rules or {}
    for rk, fk in BOARD_RULE_TO_FLOOR_KEY.items():
        v = rules.get(rk)
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            v = KICAD_FACTORY_RULES.get(rk) or 0.0
            if v > 0:
                factory.append(f"{rk} at {v:g} mm")
        if v > 0:
            out[fk] = float(v)
    if announce and factory:
        print(f"  --escalation board, project writeback off: the project leaves "
              f"{len(factory)} rule(s) unset, which KiCad grades at its factory "
              f"value ({', '.join(factory)}); nothing goes below it (#1287)")
    return out


def _default_class_value(proj, key):
    """``key`` of the Default net class in a .kicad_pro dict, or None."""
    for cls in ((proj or {}).get('net_settings') or {}).get('classes') or ():
        if cls.get('name') == 'Default':
            v = cls.get(key)
            return float(v) if isinstance(v, (int, float)) and v > 0 else None
    return None


def project_default_class_clearance(proj):
    """The Default net class's clearance in a .kicad_pro dict, or None."""
    return _default_class_value(proj, 'clearance')


#: What the board asks of its ordinary nets (mm), under ``kicad_routing_tools``:
#: noted by the first writer that lowers a net class.
ORDINARY_KEY = 'ordinary_clearance'


def noted_ordinary_clearance(records):
    """The `ORDINARY_KEY` of a board's records (a project's
    ``kicad_routing_tools``, the live board's namespace), or None"""
    v = (records or {}).get(ORDINARY_KEY)
    return float(v) if isinstance(v, (int, float)) and v > 0 else None


def ordinary_clearance(proj, asked=()):
    """The clearance (mm) a board asks of its ordinary nets: the one noted before
    a step lowered it, else its Default net class's, or, where that is more, what
    more than half of its nets to be routed are ``asked`` (mm each, by their
    classes): a board with nearly every net in one class has its ordinary
    clearance there. None where the Default class declares none.
    `list_nets.board_ordinary_clearance` reads it off a board file."""
    noted = noted_ordinary_clearance((proj or {}).get('kicad_routing_tools'))
    own = project_default_class_clearance(proj)
    if noted is not None or own is None:
        return noted
    asked = sorted(asked, reverse=True)
    return max(own, asked[len(asked) // 2]) if asked else own


#: A net class asks more where it asks over a tenth more. What is less is mils
#: rounded (0.1524 for 0.15, 0.127 for 0.125) or a hair finer than a gap is etched
#: to, and holding 64 lanes to it cost a board a third more vias.
MORE = 1.1
#: How the name of a class begins that is a statement whatever its number: the
#: one a net's voltage asks (high_voltage.py).
STATED = 'high voltage '


def asks_more(value, ordinary, name=''):
    """Whether a net class of that ``value``, a clearance or a width, asks MORE
    (`MORE`) than the board does of its ordinary nets: the one place that says
    which net classes count, a width beside the Default class's, a clearance
    beside `ordinary_clearance`. That is a wish, and boards are routed
    below it, their designers' own too. A class that asks more is a statement about
    its nets, a high voltage, a power input, an antenna feed:
    ``--clearance-ceiling`` does not cap it, and no writeback lowers it. (Counted
    over designers' own routed boards: they keep 83 of 114 classes that hold less
    than a quarter of a board's nets, and of the four boards that ask it of most
    of their nets one does, a sparse one.) A class whose ``name`` says a high
    voltage is one too where it asks less than the ordinary nets do: 0.13 mm are
    asked of 45 V, whatever the wish."""
    return value is not None and (str(name).startswith(STATED) or ordinary is not None and float(value) > MORE * float(ordinary) + 1e-6)


def graded_default_clearance(min_clearance, default_class_clearance):
    """The clearance KiCad grades a Default-class net at: the Default class
    floored at ``rules.min_clearance`` (design_rules.resolve step 4). Either
    may be unset (None / 0); None when both are."""
    vals = [float(v) for v in (min_clearance, default_class_clearance)
            if isinstance(v, (int, float)) and v > 0]
    return max(vals) if vals else None


def floor_board_clearance_at_class(floors, graded_clearance,
                                   requested_clearance=None, announce=True):
    """``--escalation board`` when the project writeback will NOT run (#1262).

    With the writeback, a clearance descent below the Default class is
    recorded and the output project's Default class is lowered to it
    (#1160's ratchet), so the board grades clean against the project it ships
    with. Without it (``--no-fix-drc-settings``, the GUI's "Fix DRC settings
    after routing" unticked) the input project ships unchanged and KiCad
    grades every Default net at ``graded_clearance``
    (:func:`graded_default_clearance`), so a descent below it is a KiCad
    violation the run's own ledger called legal. Measured on a SOT-23-6 strip
    board (min_clearance 0.2, Default class 0.25): the rescue laid FB at its
    0.2125 rung, check_drc at the input class found 42 violations and
    kicad-cli flagged the same copper at 0.215-0.240 mm.

    Raises the clearance floor in ``floors`` to ``graded_clearance``. A run
    whose own clearance ``requested_clearance`` is already below it (an
    explicit ``--clearance`` or ``--clearance-ceiling``) keeps the REQUEST as
    its floor -- no automatic clearance descent at all, since every step below
    the request would be graded a violation too. Callers handle the clearance
    key here INSTEAD of in :func:`drop_stale_board_floors`, which would drop
    it and send descents to the fab floor.

    Only the clearance BASE moves: non-Default nets are floored at their own
    class under every policy (``GridRouteConfig.rule_floors``), and a
    ``.kicad_dru`` layer rule or a pad clearance override replaces the base
    where it applies, at its usual precedence. So the floor those are raised
    to stays the one before the raise -- the board minimum KiCad grades
    them at -- carried as ``floors[RULE_CLEARANCE_KEY]`` for
    :func:`rule_fab_floors` (#1630: a pair rule at 0.11 under a 0.15 Default
    class was built at 0.15). Returns the new floors dict."""
    out = dict(floors or {})
    if not isinstance(graded_clearance, (int, float)) or graded_clearance <= 0:
        return out
    target = float(graded_clearance)
    below = False
    try:
        if requested_clearance is not None and \
                float(requested_clearance) < target - 1e-9:
            target, below = float(requested_clearance), True
    except (TypeError, ValueError):
        pass
    prev = out.get('clearance')
    if prev is not None and abs(prev - target) <= 1e-9:
        return out
    out['clearance'] = target
    out[RULE_CLEARANCE_KEY] = float(prev) if prev is not None else 0.0
    if announce:
        if below:
            print(f"  --escalation board, project writeback off: the run's "
                  f"clearance {target:g} mm is already below the "
                  f"{float(graded_clearance):g} mm KiCad grades the unchanged "
                  f"project's Default nets at; no clearance descent this run "
                  f"(#1262)")
        else:
            print(f"  --escalation board, project writeback off: clearance "
                  f"descents stop at {target:g} mm, the clearance KiCad grades "
                  f"the unchanged project's Default nets at (was "
                  f"{'unset' if prev is None else f'{prev:g} mm'}; #1262)")
    return out


#: KiCad's factory clearance of the Default net class (mm): what it grades a
#: Default net at where the project declares none (a board with no project).
KICAD_FACTORY_CLASS_CLEARANCE = 0.2


def own_rule_floors(graded_floors, graded_clearance, pair_gap=None):
    """The floors of a run that keeps the board's own rules
    (:func:`keeps_board_rules`): what KiCad grades the input project at,
    whatever the run is asked for. ``graded_floors`` are the Board Setup
    minimums (:func:`graded_board_floors`; the GUI's live ones),
    ``graded_clearance`` the clearance of a Default net
    (:func:`graded_default_clearance`), ``pair_gap`` the Default class's
    diff-pair gap: a pair's own gap below its clearance is the clearance KiCad
    grades its two sides at. Under :data:`OWN_RULES_KEY` the dict carries the
    floors that are no FLOOR_KEYS key."""
    clearance = graded_clearance or max(KICAD_FACTORY_CLASS_CLEARANCE,
                                        (graded_floors or {}).get('clearance') or 0.0)
    out = floor_board_clearance_at_class(graded_floors, clearance, announce=False)
    least = out.get(RULE_CLEARANCE_KEY, out['clearance'])
    out[OWN_RULES_KEY] = {'least_clearance': least, 'annular': out.get('annular', 0.0),
                          'diff_pair_gap': max(least, min(float(pair_gap or clearance),
                                                          clearance))}
    return out


def own_rule_floor(name, floors=None):
    """The least a run that keeps the board's own rules may be given for the
    routing parameter ``name`` (``_PARAM_FLOOR_KEY``'s names), or None: the
    run keeps none, or the board states none. ``floors`` is an
    :func:`own_rule_floors` dict, else this run's installed one."""
    own = floors.get(OWN_RULES_KEY) if floors is not None else _OWN_RULES
    if not own:
        return None
    if name in own:
        return own[name]
    return (_BOARD_FLOORS if floors is None else floors).get(_PARAM_FLOOR_KEY.get(name))


def own_rule_raise_line(name, val, floor):
    """The line saying ``name`` was raised to the board's own rule, on both
    fronts."""
    return (f"  --escalation board: --{name.replace('_', '-')} {val:g} is below the "
            f"{floor:g} mm the board's own rules ask; routing at {floor:g}")


def own_rules_line(floors, hole_clearance=None):
    """The one line that says what a run that keeps the board's own rules
    holds everything to (:func:`own_rule_floors`), beside the copper-to-hole
    distance ``hole_clearance``."""
    said = [f"{word} {floors[key]:g}" for key, word in (
        ('clearance', 'clearance'), ('track_width', 'track'), ('via_diameter', 'via'),
        ('via_drill', 'hole'), ('annular', 'ring'), ('hole_to_hole', 'hole to hole'),
        ('board_edge', 'copper to edge')) if floors.get(key)]
    if hole_clearance:
        said.append(f"copper to hole {hole_clearance:g}")
    return ("  --escalation board: the board's own rules are kept ("
            + ', '.join(said) + " mm at the least): nothing is laid below them, and the "
            "project is not written down to what was routed")


def floor_board_rules_at_graded(floors, requested, announce=True):
    """``--escalation board`` when the project writeback will NOT run, for
    every floor except clearance (#1287; :func:`floor_board_clearance_at_class`
    does clearance, #1262).

    ``floors`` are what KiCad grades the unchanged project at: on the CLI
    :func:`graded_board_floors`, in the GUI the live board's design settings,
    which hold KiCad's factory value for a rule the project leaves out. A run
    whose own request is already below one of them keeps the REQUEST as that
    key's floor. That means no automatic descent for the key, because every
    step below the request is graded a violation too.
    :func:`drop_stale_board_floors`, which the writeback-on path uses, drops
    such a key instead and sends its descents to the fab floor. A request
    of 0 or less is not a size and changes nothing (the edge clearance's 0 means
    "no edge rule, use the copper clearance"). Returns the new floors dict."""
    out = dict(floors or {})
    for name, val in (requested or {}).items():
        key = _REQUEST_FLOOR_KEY.get(name)
        if key is None or key == 'clearance' or key not in out:
            continue
        try:
            val = float(val)
        except (TypeError, ValueError):
            continue
        if val <= 0 or val >= out[key] - 1e-9:
            continue
        if announce:
            print(f"  --escalation board, project writeback off: the run's "
                  f"{name.replace('_', ' ')} {val:g} mm is already below the "
                  f"{out[key]:g} mm KiCad grades the unchanged project's "
                  f"{key} at; no {key} descent this run (#1287)")
        out[key] = val
    return out


# Routing request name -> FLOOR_KEYS entry, for drop_stale_board_floors.
_REQUEST_FLOOR_KEY = {
    'track_width': 'track_width', 'clearance': 'clearance',
    'via_size': 'via_diameter', 'via_diameter': 'via_diameter',
    'via_drill': 'via_drill', 'hole_to_hole_clearance': 'hole_to_hole',
    'board_edge_clearance': 'board_edge',
}


def drop_stale_board_floors(floors, requested, announce=True):
    """A board minimum bounds automatic DESCENTS only when the run's own
    REQUEST respects it. A request already below the declared minimum (the
    stock 0.5 mm via on a project nobody edited, routed with --via-size 0.3)
    is the operator saying that minimum is stale: keeping it would let the
    board forbid descents below a size the run is already using everywhere,
    while pinning the request up would silently reroute the board at the
    stock minimum. Such keys are dropped for the run, and said so."""
    kept = dict(floors or {})
    for name, val in (requested or {}).items():
        key = _REQUEST_FLOOR_KEY.get(name)
        if key is None or val is None or key not in kept:
            continue
        try:
            if float(val) < kept[key] - 1e-9:
                if announce:
                    print(f"  --escalation board: the board's declared minimum "
                          f"{key} {kept[key]:g} mm is above the requested "
                          f"{name.replace('_', ' ')} {float(val):g} mm; treating "
                          f"that minimum as stale for this run (descents bound "
                          f"at the fab floor for it)")
                kept.pop(key)
        except (TypeError, ValueError):
            continue
    return kept


def _layer_bucket(copper_layer_count):
    """The ``_FAB_FLOORS`` key a copper-layer count resolves to.

    THE ONE statement of the bucketing rule, so the bucket
    ``fab_floor_bucket`` reports can never disagree with the floor
    ``_layer_floors`` returns. Derived from the table's own keys rather than
    restating 2/4, so adding a rung to ``_FAB_FLOORS`` re-buckets by itself
    instead of needing a second edit somebody has to remember.

    Byte-identical to the ``(n or 2) <= 2`` rule it replaces for the keys the
    table actually has: 1->2, 2->2, 3->4, 4->4, 6->4, 8->4. Pinned by
    ``tests/test_768_cap_clearance_ceiling.py:580-591``, which must keep
    passing unmodified.
    """
    n = copper_layer_count or 2
    keys = sorted(_FAB_FLOORS)
    return next((k for k in keys if n <= k), keys[-1])


def _layer_floors(copper_layer_count):
    return _FAB_FLOORS[_layer_bucket(copper_layer_count)]


def fab_floor_bucket(copper_layer_count):
    """WHICH layer bucket a count lands in -- the provenance the floor dict
    deliberately does not carry.

    ``fab_floor_min(4)``, ``(6)`` and ``(8)`` return byte-identical dicts,
    because ``_FAB_FLOORS`` has exactly two rungs. That is a MODELLING LIMIT,
    not a fab fact: JLC publishes one multilayer capability column (see the
    module docstring's source line) and this module does not invent the rest.

    A consumer that COMPARES two layer counts cannot otherwise tell "the floor
    genuinely does not move" from "this table cannot see the difference"; one
    such consumer printed the first while meaning the second on every board
    above 2 copper layers. On a 6-layer board 121 escape lanes short it said
    "more layers buy NO extra lanes on a face" (issue #700).

    A SEPARATE FUNCTION, not a key on the floor dict: the floor dicts contain
    exactly ``FLOOR_KEYS`` and are written out as-is --
    ``list_nets.effective_floors`` returns one under ``'fab'`` and
    ``read_design_rules`` embeds that whole structure as a documented public
    return -- so a key added there silently joins that contract. Several
    consumers also index the dict directly.

    TAKES ONE ARGUMENT ON PURPOSE. No ``tier``, no ``overrides``: an override
    file must not be able to forge provenance, and giving it no channel is the
    only way to guarantee that rather than promise it. (``fab_floor_ladder``
    can today only REPLACE keys already present, but "cannot today" and
    "cannot by construction" are different guarantees.)

    Returns a ``FabBucket`` -- a NamedTuple rather than a dict so a mistyped
    field raises instead of returning ``None``, which is the silent-default
    failure this whole function exists to end (see ``options.deficit_totals``
    for the one that cost "38 faces are short" -> "0").

        bucket        int    the ``_FAB_FLOORS`` key used (2 or 4 today)
        requested     int    the count asked for, after the ``or 2`` default
        bucketed      bool   requested != bucket: the floor is a PROXY
        saturated     bool   bucket is the table's LAST, so every higher layer
                             count returns this identical floor
        buckets       tuple  every bucket the table models, ascending
        fine_via_rung bool   whether the AUTO ladder carries its 0.30/0.15
                             intermediate via rung at this count -- the one
                             other layer-count branch in this module. Derived
                             by asking ``fab_floor_ladder`` rather than
                             restating its condition, and pinned to the
                             auto tier with no overrides, which is what the
                             one-argument signature buys. Read
                             ``len(fab_floor_ladder(n))`` for the ACTIVE ladder.
    """
    n = copper_layer_count or 2
    keys = tuple(sorted(_FAB_FLOORS))
    bucket = _layer_bucket(n)
    return FabBucket(bucket=bucket, requested=n, bucketed=(n != bucket),
                     saturated=(bucket == keys[-1]), buckets=keys,
                     fine_via_rung=len(fab_floor_ladder(n, 'auto', {})) > 2)


def aspect_ratio_for_drill(drill, copper_layer_count):
    """The aspect ratio a rung of via ``drill`` is held to (#502): the
    advanced tier's for a drill at or below the advanced floor drill, else the
    standard's -- or, for a smaller drill a ``--fab-overrides`` file declares,
    the ratio that drill makes at the reference thickness, so an override
    never raises a drill on a board up to 1.6 mm thick either."""
    import math
    adv = _layer_floors(copper_layer_count)['advanced']['via_drill']
    tier = MAX_ASPECT_RATIO['advanced' if drill <= adv + 1e-9 else 'standard']
    return max(tier, math.ceil(ASPECT_REFERENCE_THICKNESS / drill * 100 - 1e-6) / 100)


def min_drill_for_thickness(thickness, ratio):
    """The smallest through hole (mm) a board ``thickness`` mm thick can be
    plated at ``ratio``:1, rounded UP to the micron (#502)."""
    import math
    return math.ceil(round(thickness / ratio, 6) * 1000.0 - 1e-6) / 1000.0


def aspect_raised_drill(drill, copper_layer_count, thickness):
    """The drill (mm) a rung of ``drill`` is raised to on a board
    ``thickness`` mm thick (#502), or None when it stays: the thickness is
    unknown, past :data:`MAX_STANDARD_THICKNESS`, or within
    :data:`ASPECT_THICKNESS_TOLERANCE` of the thickness ``drill`` is legal at."""
    if (not drill or not thickness
            or thickness > MAX_STANDARD_THICKNESS + 1e-9):
        return None
    ratio = aspect_ratio_for_drill(drill, copper_layer_count)
    if thickness <= drill * ratio * (1.0 + ASPECT_THICKNESS_TOLERANCE) + 1e-9:
        return None
    need = min_drill_for_thickness(thickness, ratio)
    return need if need > drill + 1e-9 else None


def _aspect_raised(rungs, copper_layer_count, thickness):
    """``rungs`` with each via drill raised to the board thickness's aspect
    floor (#502, :func:`aspect_raised_drill`), the diameter grown to keep the
    rung's own annular ring (:func:`_via_holding_ring`). Unchanged when no
    rung's drill is raised."""
    if not thickness:
        return rungs
    out = []
    for r in rungs:
        d = r.get('via_drill')
        if d:
            need = aspect_raised_drill(d, copper_layer_count, thickness)
            if need:
                r = dict(r, via_drill=need, via_diameter=_via_holding_ring(
                    r['via_diameter'], need, (r['via_diameter'] - d) / 2.0))
        out.append(r)
    return out


def _tier_rungs(copper_layer_count, tier, overrides, thickness=_INSTALLED):
    """The tier's rungs BEFORE the escalation policy is applied, each via
    drill raised to the board thickness's aspect floor (#502; ``thickness``
    in mm, else the installed one, :func:`set_board_thickness`)."""
    return _aspect_raised(_table_rungs(copper_layer_count, tier, overrides),
                          copper_layer_count,
                          _BOARD_THICKNESS if thickness is _INSTALLED else thickness)


def _table_rungs(copper_layer_count, tier, overrides):
    """The tier's rungs as the floor table states them."""
    base = _layer_floors(copper_layer_count)
    if tier not in TIERS:
        raise ValueError(f"unknown fab tier {tier!r} (expected one of {TIERS})")
    if overrides:
        floor = dict(base[tier if tier != 'auto' else 'standard'])
        floor.update({k: v for k, v in overrides.items() if k in floor})
        return [floor]
    if tier == 'standard':
        return [dict(base['standard'])]
    if tier == 'advanced':
        return [dict(base['advanced'])]
    std = dict(base['standard'])
    adv = dict(base['advanced'])
    rungs = [std]
    # Intermediate fan-out / via-in-pad escape rung: the 0.30/0.15 "fine" via
    # the router used pre-#237. Multilayer boards try it before escalating to
    # the advanced 0.25/0.15, so fine-pitch escapes that fit a 0.30 via keep
    # their previous result instead of jumping straight to the smaller (more
    # costly) advanced via. (2-layer had no smaller-than-standard fine via, and
    # the rung is only added when 0.30 sits strictly between the two floors.)
    if (copper_layer_count or 2) > 2 and adv['via_diameter'] < 0.30 < std['via_diameter']:
        fine = dict(std)
        fine.update({'via_diameter': 0.30, 'via_drill': 0.15,
                     'annular': round((0.30 - 0.15) / 2.0, 4)})
        rungs.append(fine)
    rungs.append(adv)
    return rungs


def _via_holding_ring(diameter, drill, ring):
    """The via diameter that holds an annular ring of ``ring`` mm round
    ``drill``: ``diameter`` itself when its own ring already does, else
    ``drill + 2 * ring``, rounded UP to the micron the descent sites round a
    via to (``round(.., 3)``), so the ring it ships is never a rounding
    under the floor."""
    import math
    need = drill + 2.0 * ring
    if diameter >= need - 1e-9:
        return diameter
    return math.ceil(round(need, 6) * 1000.0 - 1e-6) / 1000.0


def set_via_hole_clearance(hole_clearance, clearance):
    """Install this run's copper-to-hole pair (#1914): ``hole_clearance`` is
    the board's min_hole_clearance in mm (:func:`board_hole_clearance`) and
    ``clearance`` the run's copper clearance. Either may be None (a front
    that has no value to install), which clears the pair."""
    global _VIA_HOLE_CLEARANCE
    if hole_clearance is None or clearance is None:
        _VIA_HOLE_CLEARANCE = None
    else:
        _VIA_HOLE_CLEARANCE = (float(hole_clearance), float(clearance))


def get_via_hole_clearance():
    """The installed ``(hole_clearance, clearance)`` pair, or None."""
    return _VIA_HOLE_CLEARANCE


def via_hole_ring():
    """The annular ring a via must hold so another net's copper, kept at the
    run's clearance off the via's copper, sits at the hole clearance off its
    hole: ``max(0, hole_clearance - clearance)``. 0.0 when nothing is
    installed, or the pair asks for no ring (a board declaring hole clearance
    0, KiCad's "no check")."""
    if not _VIA_HOLE_CLEARANCE:
        return 0.0
    hole_clearance, clearance = _VIA_HOLE_CLEARANCE
    return max(0.0, hole_clearance - clearance)


#: The ``kicad_routing_tools`` record that says ``rules.min_hole_clearance``
#: holds a value a DRC-floor writeback wrote under the hole clearance the
#: descent ladder preferred a ring for:
#: ``{"rule": <the min_hole_clearance the writeback left, mm>,
#:    "hole_clearance": <what the ladder resolved before it, mm>}``.
#: Written by the writebacks (fix_kicad_drc_settings
#: ``apply_targets_to_project`` / ``apply_targets_to_board``, through
#: tool_records); read by :func:`board_hole_clearance` only, so what KiCad
#: and check_drc grade the board at is untouched.
HOLE_RING_RECORD_KEY = "via_ring_hole_clearance"


def ring_hole_clearance(rule, origin=None, records=None):
    """The hole clearance (mm) the descent ladder prefers a via's ring for,
    from what the board holds: ``rule`` its ``min_hole_clearance`` (None when
    it declares none), ``origin`` the chain's ``fab_floor_origin`` value
    (None when absent), ``records`` its ``kicad_routing_tools`` namespace.

    While ``rule`` still holds the value :data:`HOLE_RING_RECORD_KEY` says a
    writeback left, the rule is the writeback's, not the author's, and the
    record's ``hole_clearance`` stands. Any other rule value -- one the user
    set, or a board no writeback touched -- is read as declared: a declared 0
    is KiCad's "no check" (0, no ring), and nothing declared reads as KiCad's
    factory 0.25 (``plane_fill_model.KICAD_FACTORY_HOLE_CLEARANCE``), which
    KiCad grades such a board at. Raised to ``origin`` when that is larger."""
    from plane_fill_model import KICAD_FACTORY_HOLE_CLEARANCE
    v = None
    rec = (records or {}).get(HOLE_RING_RECORD_KEY)
    if isinstance(rec, dict) and isinstance(rule, (int, float)) \
            and not isinstance(rule, bool):
        try:
            r, hc = float(rec.get("rule")), float(rec.get("hole_clearance"))
        except (TypeError, ValueError):
            r = hc = None
        # 5 nm: a live rule is held in whole nm (as
        # board_declared_min_clearance matches its record)
        if r is not None and hc >= 0 and abs(float(rule) - r) <= 5e-6:
            v = hc
    if v is None:
        v = (float(KICAD_FACTORY_HOLE_CLEARANCE) if rule is None
             else max(0.0, float(rule)))
    if origin and origin > v:
        v = float(origin)
    return v


def board_hole_clearance(pcb_data=None, pcb_file=None):
    """The copper-to-hole clearance (mm) KiCad grades this board's vias at,
    which the descent ladder prefers a via's ring to hold (#1914). One
    resolver for both fronts, :func:`ring_hole_clearance` over:

    * the rule the board declares: the LIVE board's ``m_HoleClearance`` when
      ``pcb_data`` was built from pcbnew and the board declares it, else the
      sibling project's ``rules.min_hole_clearance`` (``pcb_file``, else
      ``pcb_data.source_path``);
    * the chain's ``fab_floor_origin`` -- the declaration before a writeback
      lowered it (:func:`fix_kicad_drc_settings.declared_fab_floor`);
    * the board's records (the live board's, else the file's, through
      tool_records), whose :data:`HOLE_RING_RECORD_KEY` says when the rule is
      a value a writeback wrote. A board whose input declared nothing has no
      origin, and a step's writeback writes ``min_hole_clearance`` at the
      clearance it routed: without the record a later step read that value
      as the author's and preferred no ring (#1914 follow-up)."""
    try:
        from obstacle_map import _file_hole_floor, _live_hole_rule
        path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
        rule, origin = _file_hole_floor(path) if path else (None, None)
        records = getattr(pcb_data, 'live_records_provider', None)
        if callable(records):
            ns = records() or {}
            _o = (ns.get('fab_floor_origin') or {}).get('min_hole_clearance')
            origin = (float(_o) if isinstance(_o, (int, float))
                      and not isinstance(_o, bool) and _o > 0 else None)
        else:
            import tool_records
            ns = tool_records.effective_namespace(path) if path else {}
        live = _live_hole_rule(pcb_data) if pcb_data is not None else None
    except Exception:                                           # noqa: BLE001
        rule = origin = live = None
        ns = {}
    return ring_hole_clearance(live if live is not None else rule, origin, ns)


def hole_ring_of(clearance, pcb_data=None, pcb_file=None):
    """The ring a via needs where the board's own rules are kept: other nets'
    copper keeps ``clearance`` from a via's copper, and KiCad measures Board
    Setup's copper-to-hole distance (:func:`board_hole_clearance`) from its
    hole, so the ring makes up what the clearance lacks of it. 0 where the
    project ignores that check. One answer for the pour step's vias and the
    bus step's."""
    from check_drc import rule_severity
    path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
    if path and rule_severity(path, 'hole_clearance') == 'ignore':
        return 0.0
    return max(0.0, board_hole_clearance(pcb_data, path) - clearance)


def _apply_hole_ring(rungs, ring):
    """Raise every rung's via diameter to hold ``ring`` round its drill
    (#1914) and collapse the duplicates that raising makes -- the same
    shape as :func:`_apply_board_floors`' ring raise, without a floor
    dict: the hole clearance is a KiCad DRC floor, not a fab floor."""
    out = []
    for r in rungs:
        rr = dict(r)
        if rr.get('via_diameter') and rr.get('via_drill'):
            rr['via_diameter'] = _via_holding_ring(rr['via_diameter'],
                                                   rr['via_drill'], ring)
            if rr.get('annular') is not None and rr['annular'] < ring:
                rr['annular'] = ring
        if not out or rr != out[-1]:
            out.append(rr)
    return out


#: The key each rung of a hole-ring ladder carries (#1914): the index of the
#: tier rung it was made from, 0 = the nominal. See :func:`rung_tier`.
TIER_RUNG_KEY = 'tier_rung'


def _prefer_hole_ring(rungs, ring):
    """#1914: the ladder ``rungs`` with the copper-to-hole ring PREFERRED
    under ``fab`` and REQUIRED under ``board`` (#2018).

    Under ``fab`` each tier rung raised to hold ``ring`` round its drill
    comes immediately before the rung itself (duplicates dropped, so a rung
    that already holds the ring appears once). The ring is preferred WITHIN a
    tier rung and never causes a fab-tier escalation by itself: a smaller
    tier is tried only after the rung above it, raised and as it is, did not
    fit. Completion first: a via only an unraised rung fits still ships, and
    the run's census of its shipped vias names it
    (:func:`replace_hole_ring_rows`).

    Under ``board`` only the raised rung is offered: the board's hole
    clearance is one of its own rules, like its via and drill minimums. It is
    the clearance :func:`board_hole_clearance` resolves -- the author's
    declaration, kept through a writeback that lowered the rule by the
    chain's ``fab_floor_origin`` and :data:`HOLE_RING_RECORD_KEY`, as the
    router's own hole walls keep it (``obstacle_map.resolve_hole_clearance``).

    Each rung carries :data:`TIER_RUNG_KEY`, its index in ``rungs``, so a
    site that tells a fab-tier escalation by the rung (:func:`rung_tier`,
    :func:`ladder_escalates`) reads the nominal rung's raised and unraised
    vias as the nominal, not as an escalation."""
    def _key(r):
        return {k: v for k, v in r.items() if k != TIER_RUNG_KEY}
    out, seen = [], []
    for i, r in enumerate(rungs):
        tagged = dict(r, **{TIER_RUNG_KEY: i})
        # Under ``board`` the board's own hole clearance is a rule the run
        # may not go below, like its via and drill minimums (#1676): the ring
        # is REQUIRED, so only the raised rung is offered. Against OTHER-NET
        # COPPER a ring-short via is clean only where its raised twin is
        # (copper held at the clearance off the raised copper is exactly the
        # hole clearance off the hole). The larger copper can still miss a
        # site the short via took against the board edge or another net's
        # bare (NPTH) hole, which only the copper is graded against.
        cands = ((_apply_hole_ring([tagged], ring)[0],)
                 if _ESCALATION == 'board' else
                 (_apply_hole_ring([tagged], ring)[0], tagged))
        for cand in cands:
            if _key(cand) not in seen:
                seen.append(_key(cand))
                out.append(cand)
    return out


def rung_tier(ladder, i):
    """The tier rung ``ladder[i]`` was made from: its :data:`TIER_RUNG_KEY`,
    else ``i`` (a ladder with no hole ring is the tier's own). >0 is a
    fab-tier escalation."""
    return ladder[i].get(TIER_RUNG_KEY, i)


def ladder_escalates(ladder, diameter, drill=None):
    """True when a via of ``diameter`` (and ``drill``) taken off ``ladder``
    went below the ladder's nominal rung -- a fab-tier escalation. Without a
    hole ring this is ``diameter < ladder[0]['via_diameter']``, as every
    descent site read it; with one (:func:`_prefer_hole_ring`) the nominal
    is the smaller of the nominal rung's raised and unraised vias, and a
    drill below the nominal's is an escalation too (a raised fine rung keeps
    the advanced drill at the nominal diameter)."""
    if not ladder:
        return False
    nominal = [r for i, r in enumerate(ladder) if rung_tier(ladder, i) == 0] or ladder[:1]
    if diameter < min(r['via_diameter'] for r in nominal) - 1e-9:
        return True
    if drill is not None and any(TIER_RUNG_KEY in r for r in ladder):
        return drill < min(r['via_drill'] for r in nominal) - 1e-9
    return False


def _apply_board_floors(rungs, floors=None):
    """'board' policy: no rung may sit below a floor the board declares
    (``floors`` defaults to the process-wide board floors; a caller may pass
    the per-net .kicad_dru floors on top). Raising a rung can make two rungs
    identical; collapse those.

    The annular ring is a property of the via, not a key a rung can be
    raised on alone (#1579): each key used to be raised by itself, so on a
    board declaring ring 0.12 / via 0.25 / hole 0.15 the fine rung read
    ``annular`` 0.12 beside a 0.3/0.15 via (ring 0.075), the advanced one
    beside 0.25/0.15 (ring 0.05), and every descent site -- they read the
    diameter and the drill -- shipped those vias. The rung's diameter is now
    raised to hold the board's ring round its drill, as list_nets sizes the
    working via (#1349, ``via_held = drill + 2 * ring``). The ring is the
    BOARD's: ``floors['annular']``, else, under ``--escalation board``, the
    process-wide floor (a per-net call raising a drill must keep it too). A
    tier's own ``annular`` key is informational and never enforced (the
    standard 0.45/0.20 via rings 0.125 under its 0.20 key), so ``--escalation
    fab`` -- which passes no ring -- is unchanged."""
    floors = _BOARD_FLOORS if floors is None else floors
    if not floors:
        return rungs
    ring = floors.get('annular')
    if ring is None and _ESCALATION == 'board':
        ring = _BOARD_FLOORS.get('annular')
    out = []
    for r in rungs:
        rr = dict(r)
        for k, v in floors.items():
            if k in rr and v is not None and rr[k] < v:
                rr[k] = v
        if ring and rr.get('via_diameter') and rr.get('via_drill'):
            rr['via_diameter'] = _via_holding_ring(rr['via_diameter'],
                                                   rr['via_drill'], ring)
            if rr.get('annular') is not None and rr['annular'] < ring:
                rr['annular'] = ring
        if not out or rr != out[-1]:
            out.append(rr)
    return out


#: #1676: the `.kicad_dru` via minimums that bind a via of no particular net
#: (`DesignRules.via_floors(0)`), set per board at the chokepoint every engine
#: passes through (design_rules._install_rule_floors), for the descent sites
#: with no net in hand.
_RULE_VIA_FLOORS = {}


def set_rule_via_floors(floors):
    """Install this board's `_RULE_VIA_FLOORS` ({} when it has none)."""
    _RULE_VIA_FLOORS.clear()
    _RULE_VIA_FLOORS.update(floors or {})


def get_rule_via_floors():
    return dict(_RULE_VIA_FLOORS)


def rule_via_floors(extra_floors=None):
    """The via rules every descent is held to: this board's
    `_RULE_VIA_FLOORS`, and the ``rule_*`` keys of a net's ``extra_floors``
    (``GridRouteConfig.rule_floors``: its own .kicad_dru via minimums) on
    top. :func:`escalation_rungs` raises every rung of the ladder to them;
    :func:`drill_meeting_rules` answers for a via a descent site sizes itself
    (#1727)."""
    want = dict(_RULE_VIA_FLOORS)
    for k, v in (extra_floors or {}).items():
        if k.startswith('rule_'):
            want[k[len('rule_'):]] = max(want.get(k[len('rule_'):], 0.0), v)
    return want


def drill_meeting_rules(diameter, drill, drill_floor, ring_floor, floors):
    """#1727: the drill a via of ``diameter`` takes to meet the via rules
    ``floors`` (:func:`rule_via_floors`), or None when no drill does.

    The drill is ``drill`` where that holds the rules, else the largest that
    leaves the ring each side (``ring_floor``, the fab rung's, or the rule's
    where larger) round it, never below ``drill_floor`` (the rung's) nor the
    hole minimum. None when the diameter is under the diameter minimum, or
    cannot hold the ring round the smallest drill allowed (the smallest via
    meeting the rules at that drill, :func:`_via_holding_ring`, is larger)."""
    if not floors:
        return None
    import math
    lo = max(drill_floor, floors.get('via_drill', 0.0))
    ring = max(ring_floor, floors.get('annular') or 0.0)
    if diameter < floors.get('via_diameter', 0.0) - 1e-9:
        return None
    if _via_holding_ring(diameter, lo, ring) > diameter + 1e-9:
        return None
    # Rounded DOWN to 0.1 um, so the ring it leaves is never a rounding under.
    hi = math.floor(round(diameter - 2.0 * ring, 6) * 1e4 + 1e-6) / 1e4
    return max(lo, min(drill, hi))


def fab_floor_ladder(copper_layer_count, tier=None, overrides=None):
    """Ordered list of floor dicts for the tier under the active escalation
    policy: the nominal (preferred) floor first, then any escalation rungs
    (smaller). Routing tries them in order.

      standard           -> [standard]                     (hard)
      advanced           -> [advanced]                     (hard)
      auto               -> [standard, (fine), advanced]   (escalates, warned + counted)
      <tier> + overrides -> [<tier> with the file's keys overlaid]  (hard)

    Under ``--escalation board`` every rung is raised to the board's own
    declared floors (a rung the board forbids is dropped by collapsing into
    the rung above it). Under ``off`` and ``fab`` the rungs are the tier's.
    ``tier=None`` uses the process-wide default set by ``set_default_fab_tier``.
    """
    if tier is None:
        tier = _DEFAULT_TIER
        if overrides is None:
            overrides = _DEFAULT_OVERRIDES
    rungs = _tier_rungs(copper_layer_count, tier, overrides)
    if _ESCALATION == 'board':
        rungs = _apply_board_floors(rungs)
    return rungs


def escalation_rungs(copper_layer_count, tier=None, overrides=None,
                     extra_floors=None):
    """The rungs a DESCENT site may step down through: ``fab_floor_ladder``
    under ``board`` / ``fab``, and NOTHING under ``off`` (an empty list --
    every site that walks it then keeps the requested geometry and reports).
    Every site that shrinks a via or narrows a track walks this, never the
    ladder directly, so the policy is one decision in one place.

    ``extra_floors`` (a FLOOR_KEYS dict, e.g. ``GridRouteConfig.rule_floors``
    for the net being descended) raises the rungs further: the minimums that
    bind THIS net, which the process-wide board floors cannot carry because
    they are per net and per layer."""
    if not may_narrow():
        return []
    rungs = fab_floor_ladder(copper_layer_count, tier, overrides)
    # Per-net floors apply under EVERY policy; GridRouteConfig.rule_floors is
    # the policy-aware side (under ``fab`` it carries the .kicad_dru minimums
    # only, Board Setup's staying soft, and always a non-Default net's own
    # class clearance -- a grading floor the writeback never lowers, #530).
    if extra_floors:
        rungs = _apply_board_floors(rungs, extra_floors)
    # #1676: the board's own via rules. No rung goes below them under any
    # policy: a net that cannot complete above them is left open, and the
    # step names the rule (design_rules.held_open_rows).
    want = rule_via_floors(extra_floors)
    if want and rungs:
        rungs = _apply_board_floors(rungs, want)
    # #1914: a descended via holds a ring round its drill so another net's
    # copper, kept at the run's clearance off the via's copper, sits at the
    # hole clearance off its hole. Under ``fab`` the ring is PREFERRED: each
    # tier rung's ring-holding version comes just before the rung itself, so
    # the ring never forces a fab-tier step (completion first; what ships
    # below the ring is disclosed by the run's via census,
    # replace_hole_ring_rows). Under ``board`` it is REQUIRED (#2018): only
    # the ring-holding version is offered (_prefer_hole_ring). ``off``
    # returned [] above. It is a KiCad DRC floor, not a board minimum the
    # writeback lowers, so it is not a FLOOR_KEYS floor and not in
    # _BOARD_FLOORS.
    ring = via_hole_ring()
    if ring and rungs:
        rungs = _prefer_hole_ring(rungs, ring)
    return rungs


def fab_floors(copper_layer_count, tier=None, overrides=None):
    """The NOMINAL (preferred) fab floor for the tier -- what routing targets and
    necks down to first. Flat dict of FLOOR_KEYS (raised to the board's own
    floors under ``--escalation board``)."""
    return fab_floor_ladder(copper_layer_count, tier, overrides)[0]


def rule_fab_floors(copper_layer_count, tier=None, overrides=None):
    """:func:`fab_floors` for a clearance a RULE or a non-Default CLASS sets
    -- the fab floor ``DesignRules`` (step 5) and the scoped channel raise
    such a value to (#1630).

    The same dict, except under ``--escalation board`` with the writeback off,
    where #1262 raises the clearance floor to the Default class: that floor is
    the clearance BASE's, and KiCad grades a rule or another class at the
    board minimum instead. A pair rule at 0.11 under a 0.15 Default class was
    built and logged at 0.15 while KiCad grades 0.11 clean."""
    if _ESCALATION != 'board' or _BOARD_RULE_CLEARANCE is None:
        return fab_floors(copper_layer_count, tier, overrides)
    if tier is None:
        tier = _DEFAULT_TIER
        if overrides is None:
            overrides = _DEFAULT_OVERRIDES
    floors = dict(_BOARD_FLOORS)
    floors.pop('clearance', None)
    if _BOARD_RULE_CLEARANCE > 0:
        floors['clearance'] = _BOARD_RULE_CLEARANCE
    return _apply_board_floors(
        _tier_rungs(copper_layer_count, tier, overrides), floors)[0]


def fab_floor_min(copper_layer_count, tier=None, overrides=None):
    """The DEEPEST fab floor the tier can reach (the escalation rung for
    ``auto``; the hard floor for ``standard``/``advanced``/overrides). Use this
    to grade DRC, so legitimately-escalated fine geometry isn't false-flagged."""
    return fab_floor_ladder(copper_layer_count, tier, overrides)[-1]


# Routing-parameter name (CLI flag / GUI control) -> fab floor dict key. Used to
# stop a track/clearance/via/drill/hole param being set below the fab can make.
_PARAM_FLOOR_KEY = {
    'track_width': 'track_width',
    # The plane-repair strap NECK floor (--min-track-width) is still copper the
    # fab must etch, so it floors at the same track minimum (#513 item 9:
    # allwinner_h3_ddr3 shipped 217 GND straps necked to 0.0889 on a 2-layer
    # board because only --track-width was enforced).
    'min_track_width': 'track_width',
    'clearance': 'clearance',
    # What it caps the net classes at, in the map and in the writeback (#1691),
    # so it holds the floor the Default class holds.
    'clearance_ceiling': 'clearance',
    'via_size': 'via_diameter',
    'via_diameter': 'via_diameter',
    'via_drill': 'via_drill',
    'hole_to_hole_clearance': 'hole_to_hole',
    'hole_to_hole': 'hole_to_hole',
    # Copper-to-board-edge: JLC routed-outline min 0.2 mm. Routed copper keeps it
    # on a board declaring a smaller (or 0.0) min_copper_edge_clearance too, so it
    # does not run to the milled edge (#439 follow-up).
    'board_edge_clearance': 'board_edge',
    'board_edge': 'board_edge',
    # The diff-pair P/N gap is copper-to-copper spacing, so it floors at the same
    # copper-clearance minimum (parity with the GUI, which floors it at 'clearance').
    'diff_pair_gap': 'clearance',
}


def physical_fab_floor(copper_layer_count, overrides=None, thickness=_INSTALLED):
    """The smallest geometry the fab can PHYSICALLY make, whatever tier is
    selected: the override file when one is given (it states the user's exact
    limits), else the advanced rung. The TIER bounds what the router may
    descend to on its own (escalation_rungs); an EXPLICIT request is checked
    against this physical floor, so `--via-size 0.3` under the hard standard
    tier is accepted as asked (and announced as below the tier), not pinned up
    to 0.45 -- the request is the operator declaring their fab can do it, the
    same reading the stale-board-minimum rule gives a request below a stock
    Board Setup minimum. Grading (check_drc) uses the same floor. Its via
    drill is held to the board thickness's aspect floor (#502)."""
    if overrides is None:
        overrides = _DEFAULT_OVERRIDES
    if overrides:
        return _tier_rungs(copper_layer_count, 'standard', overrides, thickness)[0]
    return _tier_rungs(copper_layer_count, 'advanced', None, thickness)[0]


def fab_floor_for_param(param_name, copper_layer_count, tier=None, overrides=None,
                        thickness=_INSTALLED):
    """The PHYSICAL fab floor for a routing parameter (physical_fab_floor), or
    None if the parameter has no fab floor. Deliberately neither the tier's
    nor the board-raised floor: a board's declared minimum bounds automatic
    DESCENTS (see set_policy_from_args) and the tier bounds them too; neither
    pins an explicit request up."""
    key = _PARAM_FLOOR_KEY.get(param_name)
    if key is None:
        return None
    if overrides is None and tier is None:
        overrides = _DEFAULT_OVERRIDES
    return physical_fab_floor(copper_layer_count, overrides, thickness).get(key)


def count_copper_layers_in_file(pcb_path):
    """Count copper layers in a .kicad_pcb (matches `(0 "F.Cu" signal)`-style layer
    defs, not pad layer lists). Returns 0 on any read error. Stdlib-only."""
    # `None` is the in-memory case, and it is the one this counter exists to
    # hand over to `count_copper_layers_in_data` -- a live GUI board has
    # `source_path is None`, not `''`. Without this it raised TypeError out of
    # `open`, which a caller reports as an internal error.
    if not pcb_path:
        return 0
    try:
        with open(pcb_path, encoding='utf-8') as f:
            return len(re.findall(r'\(\d+\s+"[^"]*\.Cu"', f.read())) or 0
    except (OSError, TypeError, ValueError):
        return 0


def count_copper_layers_in_data(pcb_data):
    """Copper layers on an IN-MEMORY board -- the twin of
    ``count_copper_layers_in_file``.

    The file twin returns 0 for a live GUI board whose ``board_info.copper_layers``
    is perfectly good, which is why ``fanout_clearance.resolve_drill_floors``
    says so in its own docstring.

    Returns 0 when the list is missing or empty -- the SAME "I could not look"
    value its file twin returns, and deliberately NOT a 2-or-4 guess. The
    ~25 sites that open-code this expression each spell their own fallback and
    they DISAGREE (``or 2`` in check_drc and fanout_clearance, ``or 4`` and
    ``else 2`` in the fanouts), so folding them into one helper would silently
    re-bucket boards through ``_layer_bucket`` and change routed output. The
    fallback stays at the call site, where it is visible.

    Filters on ``.Cu``, matching ``fanout_clearance``. ``check_drc`` does not
    filter; the two can only disagree on a layer list mixing copper and
    non-copper names, which neither parse path produces (the text one requires
    '.Cu' in the name, the pcbnew one maps copper ids through a canonical
    table).
    """
    cu = getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None)
    return len([l for l in (cu or ()) if str(l).endswith('.Cu')])


def min_via_center_distance(via_diameter, clearance, via_drill,
                            hole_to_hole=0.0):
    """Minimum centre-to-centre distance between two via drills (#491).

    Two INDEPENDENT rules bind and using only the first ships legal copper with
    unmanufacturable holes:

      copper: via_diameter + clearance
      drill : drill/2 + drill/2 + hole_to_hole  ==  via_drill + hole_to_hole

    On lvds_rx1_10 (0.3 via / 0.2 drill / 0.09 clearance, board
    min_hole_to_hole 0.3) the copper rule asks 0.39mm and the drill rule 0.5mm,
    so a pair placed to the copper rule sits 0.088mm inside the fab's drill
    spacing. The router READ the board constraint correctly and then never
    applied it to via placement.

    Lifted here from ``diff_pair_routing._min_via_center_distance`` so a
    stdlib-only, parser-free consumer can reach it. The placement escape ledger
    needs exactly this arithmetic, and importing ``diff_pair_routing`` from
    ``placement/escape.py`` costs a measured **+126 modules** -- including the
    Rust ``grid_router``, numpy, ``kicad_parser`` and ``obstacle_map`` -- into
    a module whose own docstring says "numpy only; no networkx in the placement
    stack" and which ``board_brief`` and ``routability.health`` import on every
    run. (Roughly half a second, but the module count is the
    machine-independent half, so that is the number quoted.) From here it is
    +1 module / ~4ms from a bare ``placement.escape`` import, and +0 once
    ``list_nets`` is loaded -- which the ledger's own ``lane_pitch`` does.

    VALUES IN, not a config object: ``py_placer`` has no ``GridRouteConfig`` to
    hand it, and a values-in signature is what lets both fronts share one rule
    rather than one of them re-deriving it.

    ``hole_to_hole`` of ``None`` means NO DRILL RULE DECLARED and yields the
    copper rule alone -- inherited verbatim from the adapter's long-standing
    ``getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0``. Worth naming
    because it is the permissive direction on the constraint this function
    exists to enforce: every caller in the tree resolves the value through
    ``list_nets.resolve_cli_floor`` or the GUI's floored spin control, and
    ``GridRouteConfig.hole_to_hole_clearance`` defaults to 0.20, so no reachable
    path passes None today. A future caller that can must pass a real floor.
    """
    return max(float(via_diameter) + float(clearance),
               float(via_drill) + float(hole_to_hole or 0.0))


def fab_floor_pin_warning(name, val, floor):
    """The line saying ``name`` was pinned up to the physical fab floor, on
    both fronts."""
    return (f"  WARNING: --{name.replace('_', '-')} {val} is below the physical fab "
            f"floor {floor} (the advanced rung, or your --fab-overrides); "
            f"pinning up to {floor}. Pass --fab-overrides "
            f"to declare a smaller fab capability, or raise the value to silence this.")


def enforce_fab_floors(copper_layer_count, tier=None, overrides=None,
                       board_ring=_INSTALLED, thickness=_INSTALLED,
                       announce=True, via_explicit=False, own=_INSTALLED,
                       **params):
    """CLI guard: pin any routing parameter that is below the PHYSICAL fab
    floor (``fab_floor_for_param`` -> ``physical_fab_floor``: the advanced rung,
    or the ``--fab-overrides`` file) UP to that floor, warn, and keep running
    (issue #237). The fab physically can't make sub-floor geometry, so rather
    than abort the run we clamp each out-of-range value to the floor and print
    a warning. Neither the selected tier nor a board minimum pins an explicit
    request: those bound automatic descents only. The one exception is the
    via ring: once the floor pins one value of a via pair, the pair is no
    longer the one asked for, so its size also grows to hold the board's
    declared ``min_via_annular_width`` (#2113; :func:`resolve_via_pair`,
    which the GUI calls too) -- capped, for an EXPLICIT pair
    (``via_explicit``: both --via-size and --via-drill given), at the ring
    the pair itself asked for.

    A run that keeps the board's own rules (:func:`keeps_board_rules`) is the
    other one: each size is raised to them as well, and said.

    Each CLI passes the params it accepts (track_width, clearance,
    clearance_ceiling, via_size, via_drill, hole_to_hole_clearance); None values
    skip. Returns a
    ``{param_name: pinned_floor}`` dict of the clamps applied (empty if all in
    range) so the caller can write the pinned values back onto its parsed args.

    ``board_ring``, ``thickness`` and ``own`` (the floors dict of a run that
    keeps the board's own rules, None for one that does not) default to this
    run's installed ones; a planner predicting a step passes its own (the
    floors from :func:`policy_floors_from_args`) with ``announce`` False, so
    the prediction runs this same code and changes no process state."""
    if board_ring is _INSTALLED:
        board_ring = _BOARD_FLOORS.get('annular')
    if own is _INSTALLED:
        own = get_escalation_policy()[1] if keeps_board_rules() else None
    say = print if announce else (lambda *a, **k: None)
    pinned = {}
    for name, val in params.items():
        if val is None:
            continue
        floor = fab_floor_for_param(name, copper_layer_count, tier, overrides,
                                    thickness=thickness)
        if floor is not None and val < floor - 1e-9:
            say(fab_floor_pin_warning(name, val, floor))
            pinned[name] = floor
        least = own_rule_floor(name, own) if own else None
        if least and pinned.get(name, val) < least - 1e-9:
            say(own_rule_raise_line(name, val, least))
            pinned[name] = least
    # #1433 + #2113: the via pair as both fronts draw it, through the one
    # rule (resolve_via_pair): each value floored, the size grown to keep a
    # ring round the drill, and the board's ring held once a value is pinned.
    if 'via_size' in params and 'via_drill' in params:
        vs = pinned.get('via_size', params.get('via_size'))
        vd = pinned.get('via_drill', params.get('via_drill'))
        pair = resolve_via_pair(params.get('via_size'), params.get('via_drill'),
                                copper_layer_count, tier, overrides,
                                board_ring=board_ring, thickness=thickness,
                                explicit=via_explicit, own=own)
        line = via_ring_pin_warning(vs, vd, pair, board_ring, own=bool(own))
        if line:
            say(line)
            pinned['via_size'] = pair.size
    if announce and 'clearance' in pinned and _VIA_HOLE_CLEARANCE:
        # (what a hole asks of its ring goes by the clearance the run keeps, the raised one: a prediction changes nothing)
        set_via_hole_clearance(_VIA_HOLE_CLEARANCE[0], pinned['clearance'])
    return pinned


def via_ring_pin_warning(vs, vd, pair, board_ring, own=False):
    """The line saying a via pair's SIZE grew to hold an annular ring (#1433,
    #2113), or None when it did not: ``vs``/``vd`` the pair after each value's
    own floor, ``pair`` what :func:`resolve_via_pair` drew, ``board_ring`` the
    board ring the run holds, ``own`` whether it keeps the board's own rules.
    Both fronts say it in these words (enforce_fab_floors, the GUI's
    ``_effective_via_size``)."""
    if pair.size is None or vs is None or not pair.size > vs + 1e-12:
        return None
    if own:
        return (f"  --escalation board: --via-size {vs:g} round a {vd:g} hole leaves a ring "
                f"of {(vs - vd) / 2.0:.4g} mm, below the {pair.ring:.4g} mm the board's own "
                f"rules ask; routing at {pair.size:g}")
    if pair.board_ring is not None and pair.board_ring > (pair.fab_ring or 0.0):
        why = (f"{pair.ring:.4g} mm the board's min_via_annular_width "
               f"declares" if pair.board_ring >= (board_ring or 0.0) - 1e-9 else
               f"{pair.ring:.4g} mm the pair itself asked for (the "
               f"board's min_via_annular_width {board_ring:g} mm is "
               f"above it, so an explicit pair holds its own)")
    else:
        why = (f"{pair.ring:.4g} mm the physical fab floor's via implies "
               f"(a drill wider than its pad has no ring at all)")
    return (f"  WARNING: --via-size {vs} with --via-drill {vd} leaves an "
            f"annular ring of {(vs - vd) / 2.0:.4g} mm, below the "
            f"{why}; pinning --via-size up to {pair.size}. Pass "
            f"--fab-overrides to declare a smaller fab capability, or "
            f"give a via that holds its drill to silence this.")


#: What :func:`resolve_via_pair` draws for one asked via pair: ``size`` and
#: ``drill`` as drawn, ``pinned`` the ``{name: value}`` it moved, ``ring`` the
#: annular ring the size was made to hold, ``fab_ring`` the physical floor's
#: (None when the floor declares no via), and ``board_ring`` the board ring
#: held (None when none is).
ViaPair = collections.namedtuple(
    'ViaPair', ('size', 'drill', 'pinned', 'ring', 'fab_ring', 'board_ring'))


def resolve_via_pair(via_size, via_drill, copper_layer_count, tier=None,
                     overrides=None, board_ring=None, thickness=_INSTALLED,
                     explicit=False, own=None):
    """The via a run draws for an ASKED pair -- the one rule both fronts call
    (``enforce_fab_floors`` on the CLIs, ``_effective_via_size`` in the GUI),
    whether the pair was given explicitly or read off the board's Default
    net class.

    1. Each value is pinned up to the PHYSICAL fab floor
       (``fab_floor_for_param``), as for every other parameter.
    2. The size grows to keep the floor's annular ring round the drill
       (``via_size_for_annular_ring``, #1433).
    3. Once step 1 pinned either value, the pair is no longer the one asked
       for, so the size also holds ``board_ring``, the board's declared
       ``min_via_annular_width`` (#2113). A pair that needs no pin is drawn
       as asked.
    4. For an ``explicit`` pair -- the operator's own (both --via-size and
       --via-drill, or both GUI override boxes), not one filled from the
       net class or sized by a step -- the board ring held is capped at the
       ring the pair asked for, ``(via_size - via_drill) / 2``: a request
       below a Board Setup minimum marks it stale for the run, as for the
       other sizes. So the ring held is max(fab ring, min(board ring, asked
       ring)). A class or self-sized pair holds the board ring as declared
       (#1775 raises such a via to it under ``board``).
    5. A run that keeps the board's own rules (``own``, its
       :func:`own_rule_floors`) raises each value to the board's minimum too,
       and every pair holds the board ring, asked for or not.

    ``board_ring`` is the ring as the run's floors hold it (the CLIs'
    installed board floors; the GUI reads the same off the live board).
    Returns a :data:`ViaPair`."""
    def _floored(name, val):
        if val is None:
            return None
        floor = max(fab_floor_for_param(name, copper_layer_count, tier, overrides,
                                        thickness=thickness) or 0.0,
                    (own_rule_floor(name, own) or 0.0) if own else 0.0)
        return floor if val < floor - 1e-9 else val

    size = _floored('via_size', via_size)
    drill = _floored('via_drill', via_drill)
    pinned = {n: v for n, v, asked in (('via_size', size, via_size),
                                       ('via_drill', drill, via_drill))
              if v != asked}
    fab_ring = min_via_annular_ring(copper_layer_count, tier, overrides,
                                    thickness=thickness)
    if own:
        board_ring = own.get('annular')
    held = float(board_ring) if (pinned or own) and board_ring else None
    if held is not None and explicit and not own:
        held = min(held, (float(via_size) - float(via_drill)) / 2.0)
        if held <= 0:
            held = None   # the pair asked for no ring: the fab's alone
    # Nothing to hold beyond the floor's own ring: pass None, so a floor that
    # declares no via leaves the pair alone (a 0.0 ring would still grow a
    # drill wider than its pad to drill + 0).
    min_ring = None if held is None else max(fab_ring or 0.0, held)
    grown = via_size_for_annular_ring(size, drill, copper_layer_count, tier,
                                      overrides, min_ring=min_ring,
                                      thickness=thickness)
    if grown is not None and size is not None and grown > size + 1e-12:
        size = pinned['via_size'] = grown
    ring = min_ring if min_ring is not None else fab_ring
    return ViaPair(size, drill, pinned, ring, fab_ring, held)


def min_via_annular_ring(copper_layer_count, tier=None, overrides=None,
                         thickness=_INSTALLED):
    """The smallest via annular ring (mm) the PHYSICAL fab floor implies (#1433).

    The ring is (diameter - drill) / 2. The floor's smallest via -- the
    advanced rung's 0.25/0.15, or the --fab-overrides file's -- fixes it at
    0.05, which is also the smallest ring on any corpus board. Deliberately
    NOT the floor's `annular` key: that is the PTH-pad recommendation
    (0.15-0.25), which every via the router lays would fail. None when the
    floor declares no via.
    """
    dia = fab_floor_for_param('via_size', copper_layer_count, tier, overrides,
                              thickness=thickness)
    drill = fab_floor_for_param('via_drill', copper_layer_count, tier, overrides,
                                thickness=thickness)
    if dia is None or drill is None:
        return None
    return max(0.0, round((dia - drill) / 2.0, 6))


def via_size_for_annular_ring(via_size, via_drill, copper_layer_count,
                              tier=None, overrides=None, min_ring=None,
                              thickness=_INSTALLED):
    """`via_size`, pinned UP so the via keeps the floor's annular ring (#1433).

    The size/drill floors are checked one value at a time, so a via could pass
    both and have no copper ring at all: `--via-size 0.45 --via-drill 0.508`
    laid 138 vias whose drill is wider than their pad. The DRILL is the hole
    the caller asked for, so the pad grows to drill + 2 x ring. Returns the
    value unchanged when either is None or the ring already holds. Called
    through :func:`resolve_via_pair`, which both fronts share.

    ``min_ring`` raises the ring the size must hold above the physical
    floor's (the board's own `min_via_annular_width`).
    """
    if via_size is None or via_drill is None:
        return via_size
    ring = min_via_annular_ring(copper_layer_count, tier, overrides,
                                thickness=thickness)
    if min_ring is not None:
        ring = max(ring or 0.0, float(min_ring))
    if ring is None or (via_size - via_drill) / 2.0 >= ring - 1e-9:
        return via_size
    # Rounded UP to the 0.1 um grid, never to nearest: an imperial drill
    # (0.35052 = 13.8 mil) plus 2 x 0.05 is 0.45052, which round() made
    # 0.4505 -- a ring of 0.04999, 10 nm under the floor the pin exists to
    # meet, and every pinned via graded short.
    import math
    return math.ceil((via_drill + 2.0 * ring) * 1e4 - 1e-6) / 1e4


def check_param_floors(copper_layer_count, tier=None, overrides=None, **params):
    """Return a list of (name, value, floor) for any param below its fab floor.
    Params whose value is None or which have no fab floor are skipped."""
    viols = []
    for name, val in params.items():
        if val is None:
            continue
        floor = fab_floor_for_param(name, copper_layer_count, tier, overrides)
        if floor is not None and val < floor - 1e-9:
            viols.append((name, val, floor))
    return viols


# --- The ledger --------------------------------------------------------------

def reset_ledger():
    _LEDGER['narrowed'] = []
    _LEDGER['fab_tier'] = []
    _LEDGER['ceiling_lowered'] = {}
    _LEDGER['classes_kept'] = set()
    _LEDGER['not_the_edge'] = set()
    _escalation_warned.clear()
    _escalation_lever_said.clear()


#: `--clearance-ceiling` lowering a net class to under 1/this of its declared
#: clearance is named on the console and in JSON_SUMMARY.design_rules (#1561)
CEILING_LOWER_RATIO = 2.0


def _class_names_for(net_ids, net_names, board_path):
    """{net_id: the NON-Default class that set its clearance, or 'Default'
    for a net in no other class} read off the board's project (list_nets'
    shared membership resolver); {} when there is no readable project."""
    if not board_path or not net_names:
        return {}
    try:
        from list_nets import read_design_rules, net_class_memberships
        dr = read_design_rules(board_path)
        classes = dr.get('classes') or {}
        mem = net_class_memberships(board_path, {n: net_names.get(n) for n in net_ids
                                                 if net_names.get(n)},
                                    design_rules=dr)
    except Exception:                                            # noqa: BLE001
        return {}
    out = {nid: 'Default' for nid in net_ids if net_names.get(nid)}
    for nid, cand in mem.items():
        best = None
        for cn in cand:
            if cn == 'Default':
                continue
            v = (classes.get(cn) or {}).get('clearance')
            if isinstance(v, (int, float)) and (best is None or v > best[0]):
                best = (float(v), cn)
        if best is not None:
            out[nid] = best[1]
    return out


def cap_net_clearances(net_clearances, ceiling, *, net_names=None, class_of=None,
                       board_path=None, tool='', ordinary=None):
    """``{net_id: min(class clearance, ceiling)}`` -- what `--clearance-ceiling`
    (the GUI's Clearance ceiling box) does to the net-class map, the #530
    contract, but for the classes that ask more than the board does of its ordinary
    nets (`asks_more`; ``ordinary``: that clearance, else read from
    ``board_path``), which keep theirs and are named -- and DISCLOSE
    it (#1561): every class the cap lowers by more
    than ``CEILING_LOWER_RATIO`` is named once per run on the console and in
    ``escalation_summary()['ceiling_lowered_classes']`` (JSON_SUMMARY
    ``design_rules``): the class, its clearance, the capped value and the nets
    it covers. Disclosure only: the map is capped exactly as before.

    ``ceiling`` is the value the front pinned at the physical fab floor
    (``enforce_fab_floors``, the GUI's ``_class_ceiling``, #1691), so the cap
    never lowers a class below that floor; a class the board declares below it
    stays as declared, as the Default class does in the writeback.

    ``net_names`` is {net_id: name}; the class of each net is ``class_of``
    ({net_id or net name: class}) when given (a front that read the classes
    off the live board), else read from ``board_path``'s project. A net whose
    class cannot be named is grouped by its clearance."""
    if not net_clearances or ceiling is None:
        return net_clearances
    if ordinary is None and board_path:
        from list_nets import board_ordinary_clearance
        ordinary = board_ordinary_clearance(board_path)
    names = _classes_of(net_clearances, dict(net_names or {}), class_of, board_path) if _any_stated(class_of, board_path) else {}
    kept = {nid for nid, c in net_clearances.items() if c > ceiling + 1e-9 and asks_more(c, ordinary, names.get(nid) or '')}
    capped = {nid: c if nid in kept else min(c, ceiling) for nid, c in net_clearances.items()}
    low = [nid for nid, c in net_clearances.items()
           if ceiling > 0 and nid not in kept and c / ceiling > CEILING_LOWER_RATIO + 1e-9]
    if kept:
        _say_kept({nid: net_clearances[nid] for nid in kept}, ordinary, ceiling, dict(net_names or {}), class_of, board_path, tool)
    if not low:
        return capped
    names = dict(net_names or {})
    cls = {}
    if class_of:
        for nid in low:
            c = class_of.get(nid)
            if c is None and names.get(nid) is not None:
                c = class_of.get(names[nid])
            if c is not None:
                cls[nid] = c
    missing = [nid for nid in low if nid not in cls]
    if missing:
        cls.update(_class_names_for(missing, names, board_path))
    groups = {}
    for nid in low:
        if cls.get(nid) == 'Default':
            # the Default class IS the run's clearance, which the caller
            # asked for; the disclosure names the classes it did not name
            continue
        key = (cls.get(nid), round(float(net_clearances[nid]), 6))
        groups.setdefault(key, []).append(names.get(nid) or str(nid))
    label = f"{tool}: " if tool else ""
    for (cname, value), nets in sorted(groups.items(), key=lambda kv: (str(kv[0][0]), kv[0][1])):
        key = (cname, value, round(float(ceiling), 6))
        row = _LEDGER['ceiling_lowered'].get(key)
        if row is None:
            row = _LEDGER['ceiling_lowered'][key] = {
                'class': cname, 'clearance': value, 'capped': round(float(ceiling), 6),
                'ratio': round(value / ceiling, 3), 'nets': []}
            fresh = True
        else:
            fresh = False
        row['nets'] = sorted(set(row['nets']) | set(nets))
        row['net_count'] = len(row['nets'])
        if fresh:
            who = ", ".join(row['nets'][:6]) + (
                f" (+{len(row['nets']) - 6} more)" if len(row['nets']) > 6 else "")
            what = f"NET CLASS {cname}" if cname else f"A NET CLASS AT {value:g} mm"
            print(f"  {label}WARNING: --clearance-ceiling {ceiling:g} LOWERS {what} "
                  f"{value / ceiling:.1f}x -- {value:g} -> {ceiling:g} mm on "
                  f"{len(row['nets'])} net(s): {who}. It routes at {ceiling:g} and "
                  f"the output project grades it there; a clearance that must "
                  f"hold belongs in a .kicad_dru rule, which the ceiling never "
                  f"lowers (#1561)")
    return capped


def _classes_of(net_ids, names, class_of, board_path):
    """{net_id: its net class} by CLASS_OF (net_id or name -> class), else by the board's project"""
    cls = {nid: (class_of or {}).get(nid, (class_of or {}).get(names.get(nid))) for nid in net_ids}
    cls.update(_class_names_for([nid for nid, c in cls.items() if c is None], names, board_path))
    return cls


def _any_stated(class_of, board_path):
    """Is there a net class whose name says a high voltage (`STATED`)?"""
    if any(str(c).startswith(STATED) for c in (class_of or {}).values()):
        return True
    if not board_path:
        return False
    try:
        from list_nets import read_design_rules
        return any(str(c).startswith(STATED) for c in read_design_rules(board_path).get('classes') or ())
    except Exception:                                            # noqa: BLE001
        return False


def _say_kept(kept, ordinary, ceiling, names, class_of, board_path, tool):
    """Name each class that keeps its clearance under a ceiling (`asks_more`), once a run."""
    cls = _classes_of(kept, names, class_of, board_path)
    groups = {}
    for nid, c in kept.items():
        groups.setdefault((cls.get(nid) or '?', round(float(c), 6)), []).append(names.get(nid) or str(nid))
    for (cname, value), nets in sorted(groups.items()):
        if (cname, value) not in _LEDGER['classes_kept']:
            _LEDGER['classes_kept'].add((cname, value))
            print(f"  {tool + ': ' if tool else ''}NET CLASS {cname} " + (f"asks more than the board does of its ordinary nets ({value:g} mm for {ordinary:g})"
                  if asks_more(value, ordinary) else f"asks {value:g} mm") + f": its {len(nets)} net(s) keep it under the ceiling of {ceiling:g} mm")


def ceiling_lowered_classes():
    """This run's `cap_net_clearances` disclosures, one row per class."""
    return [dict(r) for _k, r in sorted(_LEDGER['ceiling_lowered'].items(),
                                        key=lambda kv: (str(kv[0][0]), kv[0][1]))]


def note_narrowing(net_id, kind, requested, delivered, site, count=1, net_name=None):
    """Record that ``site`` delivered ``kind`` (track_width / via_diameter /
    hole_size / clearance) at ``delivered`` where ``requested`` was asked, on
    net ``net_id``. No-op when nothing actually shrank. The same once more, a
    few rows after the first, counts there: a search that asks for a via at
    each place in a row of pads said the same of each, 40,000 rows and 5 MB in
    every summary of the run."""
    try:
        if requested is None or delivered is None or delivered >= requested - 1e-9:
            return
    except TypeError:
        return
    row = {
        'net': int(net_id) if net_id is not None else None,
        'net_name': net_name,
        'kind': kind, 'requested': round(float(requested), 4),
        'delivered': round(float(delivered), 4), 'site': site,
        'count': int(count),
    }
    for at, r in enumerate(reversed(_LEDGER['narrowed'][-8:])):
        if r.keys() == row.keys() and all(r[k] == row[k] for k in row if k != 'count'):
            r['count'] += row['count']
            # (the last one said: annotate_narrowing's)
            _LEDGER['narrowed'].append(_LEDGER['narrowed'].pop(-1 - at))
            return
    _LEDGER['narrowed'].append(row)


def annotate_narrowing(**said):
    """Say more of the narrowing just recorded, as keys of its row."""
    if _LEDGER['narrowed']:
        _LEDGER['narrowed'][-1].update(said)


def not_the_edge():
    """The open nets, by name, that this run found no nearer way along the board's edge would join (edge_descent). Pads and edges
    wall a net in and no lap of a run moves those, so none asks again; the next run starts with none."""
    return _LEDGER['not_the_edge']


def closed_nearer():
    """{net id: the least clearance a descent of this run laid copper of it at},
    the nets that no way at the clearance they were asked for would close."""
    out = {}
    for r in _LEDGER['narrowed']:
        if r['kind'] == 'clearance' and r['net'] is not None:
            out[r['net']] = min(r['delivered'], out.get(r['net'], r['delivered']))
    return out


def replace_power_track_rows(power_net_ids, shipped):
    """#1033: make the ledger describe the power-net copper that SHIPS.

    Width rows for power nets are recorded per routing ATTEMPT (terminal
    necks, rescue rungs, fine-pitch taps, oracle reconnects) -- retries and
    rescues included, so they count attempts, not copper. Drop every
    ``track_width`` row of a power net and add ONE
    row per power net that still ships copper under its requested width,
    from the same measurement as JSON_SUMMARY power_widths. ``shipped`` is
    [(net_id, net_name, requested, min_delivered, under_mm), ...]. Other
    kinds (vias, clearance) and other nets are untouched."""
    replace_track_rows(power_net_ids, shipped,
                       'power copper shipped under width')


def replace_track_rows(net_ids, shipped, site):
    """:func:`replace_power_track_rows` for any set of nets: drop every
    ``track_width`` row of ``net_ids`` (recorded per routing ATTEMPT) and add
    one row, labelled ``site``, per net in ``shipped`` that ships copper under
    its requested width. Found reviewing #1282: an impedance- or class-width
    net necks through the same ladder as a power net, and its rows were per
    attempt (a `plane tap` row for a tap that never shipped still failed
    --strict-sizes) or absent altogether (the neck-down ladder records none)."""
    ids = set(net_ids or ())
    _LEDGER['narrowed'] = [r for r in _LEDGER['narrowed']
                           if not (r.get('kind') == 'track_width'
                                   and r.get('net') in ids)]
    for nid, name, req, dlv, under in shipped or ():
        if dlv is None or under <= 0 or dlv >= req - 1e-9:
            continue
        _LEDGER['narrowed'].append({
            'net': int(nid), 'net_name': name, 'kind': 'track_width',
            'requested': round(float(req), 4),
            'delivered': round(float(dlv), 4),
            'site': site,
            'count': 1, 'length_mm': round(float(under), 2),
        })


def replace_via_rows(shipped, site):
    """#1371: make the ledger's via rows describe the vias that SHIP.

    ``via_diameter`` rows are recorded per placement ATTEMPT (the last-resort
    via-in-pad ladder, rescues, the plane-tap ladder, layer-swap pad vias), so
    they name vias that never shipped (a tap the weld then rejected) and count
    one placement several times, while the rung-1 via search ships small vias
    and records nothing. Drop every ``via_diameter`` row and add one row per
    (net, diameter) from the census of this run's shipped vias.
    ``shipped`` is [(net_id, net_name, requested, {diameter: count}), ...],
    from ``routing_common.new_via_shortfall``. Other kinds are untouched."""
    _LEDGER['narrowed'] = [r for r in _LEDGER['narrowed']
                           if r.get('kind') != 'via_diameter']
    for nid, name, req, sizes in shipped or ():
        for dia, n in sorted(sizes.items()):
            if dia >= req - 1e-9:
                continue
            _LEDGER['narrowed'].append({
                'net': int(nid), 'net_name': name, 'kind': 'via_diameter',
                'requested': round(float(req), 4),
                'delivered': round(float(dia), 4),
                'site': site, 'count': int(n),
            })


#: The ledger kind of a via that ships below the copper-to-hole ring (#1914).
HOLE_RING_KIND = 'hole_clearance'


def hole_ring_short(diameter, drill):
    """True when a via of ``diameter``/``drill`` rings less than
    :func:`via_hole_ring` (0.1 um tolerance): other-net copper kept at the
    run's clearance off its copper can sit under the hole clearance off its
    hole."""
    ring = via_hole_ring()
    if not ring or not diameter or not drill:
        return False
    return (float(diameter) - float(drill)) / 2.0 < ring - 1e-4


def replace_hole_ring_rows(shipped, site):
    """#1914: name the vias a step SHIPS below the copper-to-hole ring, from
    the step's census of its own vias (like :func:`replace_via_rows`).

    ``shipped`` is [(net_id, net_name, {(diameter, drill): count}), ...] --
    the vias the step laid smaller than the size its net asked for (a via
    drawn as asked is the caller's choice, not a descent). Each pair ringing
    less than :func:`via_hole_ring` -- a via only the ladder's last-resort
    rungs fitted -- is one ledger row of kind :data:`HOLE_RING_KIND`:
    ``requested`` the hole clearance, ``delivered`` the copper-to-hole
    distance at the run's clearance (``clearance + ring``), ``via`` the pair.
    Rows of this ``site`` are replaced, so a census run twice counts once.
    Prints one line when there is any. Returns the rows added."""
    _LEDGER['narrowed'] = [r for r in _LEDGER['narrowed']
                           if not (r.get('kind') == HOLE_RING_KIND
                                   and r.get('site') == site)]
    if not via_hole_ring():
        return []
    hc, clr = _VIA_HOLE_CLEARANCE
    rows = []
    for nid, name, pairs in shipped or ():
        for (dia, drill), n in sorted((pairs or {}).items()):
            if not hole_ring_short(dia, drill):
                continue
            ring = (float(dia) - float(drill)) / 2.0
            rows.append({
                'net': int(nid) if nid is not None else None, 'net_name': name,
                'kind': HOLE_RING_KIND, 'requested': round(hc, 4),
                'delivered': round(clr + ring, 4), 'site': site,
                'count': int(n), 'via': [round(float(dia), 4), round(float(drill), 4)],
            })
    _LEDGER['narrowed'].extend(rows)
    if rows:
        n = sum(r['count'] for r in rows)
        worst = min(rows, key=lambda r: r['delivered'])
        print(f"  WARNING: {site}: {n} via(s) on "
              f"{len({r['net'] for r in rows})} net(s) fitted only below the "
              f"{via_hole_ring():g} mm ring the board's {hc:g} mm hole clearance "
              f"needs at the {clr:g} mm clearance (smallest "
              f"{worst['via'][0]:g}/{worst['via'][1]:g} mm: copper at the "
              f"clearance sits {worst['delivered']:g} mm from its hole); the "
              f"ring-holding vias did not fit there (#1914)")
    return rows


def disclose_hole_ring_vias(pcb_data, vias, requested, site):
    """:func:`replace_hole_ring_rows` for a step whose own vias are in hand
    (the fan-outs: dicts with ``size``/``drill``/``net_id``, or Via objects)
    and whose request is one via diameter ``requested``."""
    if not via_hole_ring() or requested is None:
        return []
    per = {}
    for v in vias or ():
        get = v.get if isinstance(v, dict) else (lambda k, _v=v: getattr(_v, k, None))
        size, drill, nid = get('size'), get('drill'), get('net_id')
        if not size or not drill or size >= float(requested) - 1e-3:
            continue
        pair = (round(float(size), 4), round(float(drill), 4))
        per.setdefault(nid, {})
        per[nid][pair] = per[nid].get(pair, 0) + 1
    nets = getattr(pcb_data, 'nets', None) or {}
    return replace_hole_ring_rows(
        [(nid, getattr(nets.get(nid), 'name', None), pairs)
         for nid, pairs in per.items()], site)


def escalation_summary():
    """The per-run ledger as JSON-ready data (the JSON_SUMMARY ``design_rules``
    block). ``count`` is the number of recorded narrowings; ``fab_tier_escalations``
    the number of standard->advanced descents (only possible under tier auto)."""
    rows = list(_LEDGER['narrowed'])
    by_kind = {}
    for r in rows:
        k = r['kind']
        v = r['delivered']
        by_kind[k] = v if k not in by_kind else min(by_kind[k], v)
    return {
        'escalation_policy': _ESCALATION,
        'fab_tier': _DEFAULT_TIER,
        'board_floors': dict(_BOARD_FLOORS),
        'count': sum(r['count'] for r in rows),
        'nets': sorted({r['net'] for r in rows if r['net'] is not None}),
        'narrowed': rows,
        'min_delivered': by_kind,
        'fab_tier_escalations': len(_LEDGER['fab_tier']),
        'fab_tier_contexts': list(_LEDGER['fab_tier']),
        # WHERE those escalations landed: 'advanced', or 'board_floors' when
        # --escalation board bounded them at the board's own declaration. A
        # consumer counting fab_tier_escalations needs this to know whether the
        # run left the board's declared envelope -- see escalation_target.
        'fab_tier_target': escalation_target(),
        **({'ceiling_lowered_classes': ceiling_lowered_classes()}
           if _LEDGER['ceiling_lowered'] else {}),
        **({'aspect_floor': aspect_floor_summary()}
           if aspect_floor_summary() else {}),
    }


def aspect_floor_summary():
    """#502: what this run's board thickness raised, or None: the thickness
    and, per raised rung of the active tier, its aspect ratio, the via drill
    floor it makes and the table's drill it replaced. A thickness past the
    standard range raises nothing and says so (``not_applied``)."""
    if not _BOARD_THICKNESS:
        return None
    if aspect_inert_warning(_BOARD_THICKNESS):
        return {'board_thickness_mm': _BOARD_THICKNESS, 'rungs': [],
                'not_applied': 'thicker_than_standard',
                'max_standard_thickness_mm': MAX_STANDARD_THICKNESS}
    rows = []
    # The multilayer bucket carries every rung; both buckets' drills agree.
    for r in _table_rungs(4, _DEFAULT_TIER, _DEFAULT_OVERRIDES):
        d = r.get('via_drill')
        if not d or any(x['table_via_drill'] == d for x in rows):
            continue
        need = aspect_raised_drill(d, 4, _BOARD_THICKNESS)
        if need:
            rows.append({'max_aspect_ratio': aspect_ratio_for_drill(d, 4),
                         'via_drill': need, 'table_via_drill': d})
    return ({'board_thickness_mm': _BOARD_THICKNESS, 'rungs': rows}
            if rows else None)


def escalation_report_line():
    """The ONE end-of-run line a reader can act on, or '' when nothing moved."""
    s = escalation_summary()
    if not s['count'] and not s['fab_tier_escalations'] and not s.get('aspect_floor'):
        return ''
    parts = []
    # A row with no net is run-wide (#1210: the run's clearance below the
    # board's minimum clearance), not a feature on a net.
    run_wide = [r for r in s['narrowed'] if r['net'] is None
                and r['kind'] != HOLE_RING_KIND]
    per_net = [r for r in s['narrowed'] if r['net'] is not None
               and r['kind'] != HOLE_RING_KIND]
    hole_ring = [r for r in s['narrowed'] if r['kind'] == HOLE_RING_KIND]
    for r in run_wide:
        parts.append(f"{r['kind'].replace('_', ' ')} {r['delivered']:g} mm, below the "
                     f"{r['site']} {r['requested']:g} mm")
    if per_net:
        mins = {}
        reqs = {}
        for r in per_net:
            k = r['kind']
            mins[k] = r['delivered'] if k not in mins else min(mins[k], r['delivered'])
            reqs.setdefault(k, set()).add(round(float(r['requested']), 4))

        def _requested(vals):
            """The request(s) this kind was measured against. More than one is
            kept explicit: a single number would misread as THE run's request
            (a net measured against its input track's 0.2 mm while the run
            asked --track-width 0.1)."""
            u = sorted(vals)
            if len(u) == 1:
                return f"{u[0]:g}"
            if len(u) <= 3:
                return ', '.join(f"{x:g}" for x in u)
            return f"{u[0]:g}-{u[-1]:g}"

        kinds = ', '.join(
            f"smallest {k.replace('_', ' ')} {v:g} mm vs "
            f"{_requested(reqs[k])} mm requested"
            for k, v in sorted(mins.items()))
        parts.append(f"{sum(r['count'] for r in per_net)} feature(s) on "
                     f"{len({r['net'] for r in per_net})} net(s) delivered below "
                     f"the requested size ({kinds})")
    if hole_ring:
        parts.append(f"{sum(r['count'] for r in hole_ring)} via(s) below the "
                     f"copper-to-hole ring (hole clearance "
                     f"{max(r['requested'] for r in hole_ring):g} mm, held only to "
                     f"{min(r['delivered'] for r in hole_ring):g} mm at the clearance)")
    if s['fab_tier_escalations']:
        _where = ("the board's own declared floors"
                  if s['fab_tier_target'] == 'board_floors' else 'advanced')
        parts.append(f"{s['fab_tier_escalations']} fab-tier escalation(s) to {_where}")
    if s.get('aspect_floor', {}).get('not_applied'):
        a = s['aspect_floor']
        parts.append(f"drill aspect ratio not applied: the declared "
                     f"{a['board_thickness_mm']:g} mm thickness is past the "
                     f"{a['max_standard_thickness_mm']:g} mm thickest standard "
                     f"board (check the stackup)")
    elif s.get('aspect_floor'):
        a = s['aspect_floor']
        raised = ', '.join(f"{r['via_drill']:g} mm at {r['max_aspect_ratio']:g}:1"
                           for r in a['rungs'])
        table = ', '.join(f"{r['table_via_drill']:g}" for r in a['rungs'])
        parts.append(f"via drill floor {raised} drill aspect ratio on this "
                     f"{a['board_thickness_mm']:g} mm thick board (was {table} mm)")
    return (f"Design rules [--escalation {s['escalation_policy']}, --fab-tier "
            f"{s['fab_tier']}]: " + '; '.join(parts) +
            ". Details: JSON_SUMMARY design_rules.")


def narrowed_summary():
    """:func:`escalation_summary` when this run delivered anything below a
    requested size or escalated a fab tier, else None -- the JSON_SUMMARY
    ``design_rules`` block the non-route CLIs add only when there is something
    in it, so a run that narrowed nothing prints what it always printed."""
    s = escalation_summary()
    return (s if (s['count'] or s['fab_tier_escalations']
                  or s.get('ceiling_lowered_classes') or s.get('aspect_floor'))
            else None)


def finish_design_rules(args, rc=0, *, print_line=True):
    """The end-of-run disclosure every routing CLI that registers
    ``--strict-sizes`` makes: the ONE ``Design rules [...]`` line when this
    run delivered anything below a requested size or escalated a fab tier,
    and, under ``--strict-sizes``, exit code 3 for it.

    Returns the exit code the main should finish with. ``rc`` is the code it
    would finish with otherwise; a non-zero ``rc`` wins over 3, because a run
    that already failed for its own reason says more than "narrowed". route.py
    prints the line from inside batch_route (both fronts see it there), so its
    main passes ``print_line=False``.

    Found reviewing #1282: route_planes, repair_planes, route_diff and the two
    fanouts accepted ``--strict-sizes`` and never acted on it, nor printed the
    line, so a harness relying on exit 3 read a narrowed run as exact."""
    line = escalation_report_line()
    if line and print_line:
        print(f"  {line}")
    s = escalation_summary()
    # #502: an aspect-ratio floor raises sizes; it narrows nothing
    narrowed = s['count'] or s['fab_tier_escalations']
    if narrowed and not rc and getattr(args, 'strict_sizes', False):
        print(f"  --strict-sizes: {line}")
        return 3
    return rc


_escalation_lever_said = []


def escalation_target():
    """Where a standard->advanced rung change actually LANDS under the active
    policy: ``'advanced'``, or ``'board_floors'`` under ``--escalation board``.

    Under ``board`` every rung is raised to the board's own declared minimums
    (:func:`_apply_board_floors`), so a descent off rung 0 stops at what the
    BOARD declared and never reaches the advanced floor for any key the board
    declares. Reporting it as "escalated to advanced (0.25/0.15 via)" is then
    simply false: measured on a 6-layer board declaring ``min_via_diameter``
    0.4, a ``--escalation board`` run reported "645 fab-tier escalation(s) to
    advanced" while the smallest via it delivered was 0.4 -- the board's own
    number. The descent is real and still worth counting (0.4 is below the
    standard tier's 0.45), but it is bounded by the declaration, which is the
    whole point of the policy.
    """
    return 'board_floors' if _ESCALATION == 'board' else 'advanced'


def delivered_via_phrase(vias):
    """``'smallest via delivered 0.39/0.15 mm, ring 0.12 mm'`` for the
    ``(diameter, drill)`` pairs a descent shipped, or '' for none: the via a
    warning states (#1579), rather than one the policy is assumed to reach."""
    pairs = [(float(d), float(h)) for d, h in (vias or ()) if d and h]
    if not pairs:
        return ''
    d, h = min(pairs)
    return f"smallest via delivered {d:g}/{h:g} mm, ring {round((d - h) / 2.0, 4):g} mm"


def warn_fab_escalation(context, vias=None):
    """Emit a one-line warning (deduped per run, per context) that a routing step
    dropped below the standard floor -- to the more-costly advanced floor, or,
    under ``--escalation board``, to the board's own declared minimums (see
    :func:`escalation_target`) -- and count it in the ledger (every call counts,
    deduped or not).

    ``vias``: the ``(diameter, drill)`` pairs the descent delivered, when the
    caller has them; under ``--escalation board`` the warning states the
    smallest (#1579). It used to say the policy "never reaches the advanced
    0.25/0.15 via", which a board declaring a 0.25 via and a 0.15 hole
    reaches, while qfn_fanout shipped exactly that via under it."""
    if not context:
        return
    _LEDGER['fab_tier'].append(context)
    if context in _escalation_warned:
        return
    _escalation_warned.add(context)
    if escalation_target() == 'board_floors':
        # Bounded by the declaration: do NOT claim the advanced floor, and do
        # not offer --fab-overrides as the lever -- the board already states
        # the limit and the policy is already honouring it.
        _what = delivered_via_phrase(vias)
        print(f"  WARNING: {context}: dropped below the standard fab floor to "
              f"the BOARD's own declared minimums; --escalation board bounds it "
              f"there{f' ({_what})' if _what else ''}. Pass "
              f"--fab-tier standard for a hard floor, or --escalation off to "
              f"forbid the descent entirely")
        return
    print(f"  WARNING: {context}: escalated standard->advanced fab floor "
          f"(0.25/0.15 via etc., more costly to fab); --fab-tier auto permitted "
          f"it. Pass --fab-tier standard for a hard floor, or "
          f"--fab-overrides to pin your own floor")
    if not _escalation_lever_said:
        _escalation_lever_said.append(True)
        print("           NOTE: --via-size cannot prevent this. The via is "
              "re-derived from min(pad.size_x, pad.size_y) floored at the fab "
              "ladder, so RAISING --via-size makes the clamp fire more "
              "readily, never less. A hard tier or --fab-overrides is what "
              "forbids the escalation.")


# --- Override file + argparse helpers ----------------------------------------

def parse_fab_overrides(path):
    """Parse a human-editable fab-floor override file into a {key: float} dict.

    Lines are ``key = value`` / ``key: value`` / ``key value``; ``#`` starts a
    comment; blank lines ignored. Unknown keys, non-numeric or non-positive values
    are warned and skipped.
    """
    overrides = {}
    with open(path, encoding='utf-8') as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.split('#', 1)[0].strip()
            if not line:
                continue
            parts = re.split(r'\s*[=:]\s*|\s+', line, maxsplit=1)
            if len(parts) != 2:
                print(f"WARNING: fab-overrides {path}:{lineno}: cannot parse "
                      f"{raw.strip()!r}")
                continue
            key, val = parts[0], parts[1]
            if key not in FLOOR_KEYS:
                print(f"WARNING: fab-overrides {path}:{lineno}: unknown key {key!r} "
                      f"(known: {', '.join(FLOOR_KEYS)})")
                continue
            try:
                fval = float(val)
            except ValueError:
                print(f"WARNING: fab-overrides {path}:{lineno}: {val!r} is not a number")
                continue
            if fval <= 0:
                print(f"WARNING: fab-overrides {path}:{lineno}: {key} must be > 0 "
                      f"(got {fval})")
                continue
            overrides[key] = fval
    return overrides


def add_fab_tier_args(parser, *, include_escalation=True):
    """Add ``--fab-tier`` / ``--fab-overrides`` (and, for the routing CLIs,
    ``--escalation`` / ``--strict-sizes``) to an argparse parser. Shared by
    every routing/DRC CLI so the flags are identical everywhere."""
    # Replay knobs (#530 corpus A/B): KICAD_FAB_TIER_DEFAULT / KICAD_ESCALATION_DEFAULT
    # set the DEFAULT of the two flags when a command omits them, so a
    # cloud_replay_sets --env arm can replay pre-#857 manifests under the old
    # ladder ('auto' + 'fab') like-for-like. An explicit flag still wins; an
    # unknown value is ignored. Disclosed by the ENV KNOBS line like every
    # KICAD_* variable. Never for a real run -- pass the flags.
    _tier_dflt = os.environ.get('KICAD_FAB_TIER_DEFAULT', DEFAULT_TIER)
    if _tier_dflt not in TIERS:
        _tier_dflt = DEFAULT_TIER
    _esc_dflt = os.environ.get('KICAD_ESCALATION_DEFAULT', DEFAULT_ESCALATION)
    if _esc_dflt not in ESCALATION_POLICIES:
        _esc_dflt = DEFAULT_ESCALATION
    parser.add_argument(
        '--fab-tier', choices=list(TIERS), default=_tier_dflt,
        help=f"JLC fab capability floor (default {DEFAULT_TIER}). 'auto' = the cheap standard "
             "floor, escalating to advanced (0.25/0.15 via etc., more costly; warned "
             "and counted in the run summary) when a fine-pitch fan-out, plane tap or "
             "last-resort via cannot fit at the standard floor; 'standard' and "
             "'advanced' are HARD floors that never escalate.")
    parser.add_argument(
        '--fab-overrides', metavar='FILE', default=None,
        help="Path to a fab-floor override file (key=value lines, e.g. "
             "'via_drill = 0.15') overlaying the selected --fab-tier; only the "
             "listed values are replaced. Supplying it disables escalation (the "
             "floor becomes exactly the file + base tier). See the template "
             "fab_overrides.example.txt for the format and every key.")
    if include_escalation:
        parser.add_argument(
            '--escalation', choices=list(ESCALATION_POLICIES), default=_esc_dflt,
            help=f"How far below a REQUESTED size a failing net may be retried "
                 f"(default {DEFAULT_ESCALATION}). 'off': never -- sizes and clearances are exact, "
                 "a net that cannot complete at them fails and is reported (a wide "
                 "power/impedance net may still neck for at most "
                 f"{defaults.PAD_ENTRY_NECK_MM:g} mm of path at a pad entry), and the "
                 "DRC writeback never lowers a declared rule to an object the "
                 "input already held below it. 'board': the board's own rules are "
                 "kept: every size is raised to what KiCad grades the input at (the "
                 "net class's clearance, Board Setup's rules.min_* for the rest, "
                 "KiCad's factory value for one the project leaves out), copper "
                 "keeps Board Setup's distance from holes, a net may be narrowed "
                 "down to those minimums and no further, one that cannot complete "
                 "stays open and is named with the rule, and the output keeps the "
                 "input's project as it is. With --clearance-ceiling the net classes "
                 "do not count, and 'board' only bounds how far a net may be "
                 "narrowed: at the board's own minimums. 'fab': down to "
                 "the fab tier floor, below the board's own minimums. Every "
                 "descent is counted in JSON_SUMMARY design_rules.")
        parser.add_argument(
            '--clearance-ceiling', type=float, default=None, metavar='MM',
            help="Cap the Default net class, and every class that asks no more than the board's ordinary nets, "
                 "at this copper clearance for the run and clamp the output project's "
                 "classes down to it -- the 'stock net classes are aspirational' "
                 "workflow. A class that asks MORE than the board does of its ordinary "
                 "nets (a high voltage, a power input) keeps its clearance. This is what "
                 "--clearance used to do implicitly (#439); --clearance now sets only "
                 "the Default class for the run and honours the other classes, as "
                 "KiCad does.")
        parser.add_argument(
            '--strict-sizes', action='store_true',
            help="Exit non-zero (3) when any feature was delivered below its requested "
                 "size or a fab-tier escalation fired, so a harness needs no grep.")
    return parser


def set_fab_tier_from_config(config):
    """GUI helper: set the process-wide fab tier, custom overrides AND the
    escalation policy from a config / shared-params dict carrying 'fab_tier',
    'fab_overrides_path', 'escalation' and 'board_floors' (a FLOOR_KEYS dict
    the GUI reads off the live board). Tolerates a missing or unreadable
    override file (warns, falls back to the bare tier).

    'fix_drc_settings' False (the "Fix DRC settings after routing" box
    unticked) means no tab writes the live board's DRC settings, so under
    board the clearance floor is what KiCad grades the unchanged board's
    Default nets at -- 'default_class_clearance' floored at the board's
    min_clearance (#1262, :func:`board_policy_floors`, shared with the CLI).
    The other 'board_floors' are already what KiCad grades: the live design
    settings hold KiCad's factory value for a rule the project leaves out,
    which the CLI reads from :data:`KICAD_FACTORY_RULES` (#1287)."""
    tier = (config.get('fab_tier') or DEFAULT_TIER)
    path = (config.get('fab_overrides_path') or '').strip()
    overrides = {}
    if path:
        try:
            overrides = parse_fab_overrides(path)
        except OSError as exc:
            print(f"WARNING: could not read fab overrides {path}: {exc}")
    set_default_fab_tier(tier, overrides)
    # #502: the live board's thickness (BoardInfo.board_thickness)
    set_board_thickness(config.get('board_thickness'))
    policy = config.get('escalation') or DEFAULT_ESCALATION
    declared = config.get('board_floors') or {}
    requested = {k: config.get(k) for k in ('track_width', 'clearance', 'via_size',
                                            'via_drill', 'hole_to_hole_clearance',
                                            'board_edge_clearance')}
    own = own_rules_asked(policy, config.get('clearance_ceiling'))
    if policy == 'board':
        floors = board_policy_floors(
            policy, declared, requested,
            # board_floors' clearance is min_clearance, else (unset) the
            # Default class already (swig_gui._board_floor_dict, #1160).
            graded_default_clearance(declared.get('clearance'),
                                     config.get('default_class_clearance')),
            writeback=bool(config.get('fix_drc_settings', True)),
            own_rules=own, pair_gap=config.get('default_class_pair_gap'))
        if own:
            print(own_rules_line(floors, config.get('hole_clearance')))
    else:
        floors = drop_stale_board_floors(declared, requested)
    set_escalation_policy(policy, floors,
                          writeback=bool(config.get('fix_drc_settings', True)))
    # #1914: the board's copper-to-hole clearance, which the GUI resolves off
    # its PCBData with the CLI's resolver (board_hole_clearance) into the
    # derived 'hole_clearance' key -- not a FLOOR_KEYS floor: the ladder
    # prefers it as a ring. set_escalation_policy cleared the last run's
    # pair, so a config without the key installs none.
    set_via_hole_clearance(config.get('hole_clearance'), config.get('clearance'))


def fab_tier_from_args(args):
    """Resolve ``(tier, overrides_dict)`` from parsed args; load the override file
    once. The override file (if any) overlays whichever tier was selected."""
    tier = getattr(args, 'fab_tier', DEFAULT_TIER) or DEFAULT_TIER
    path = getattr(args, 'fab_overrides', None)
    if path and not os.path.isfile(path):
        raise SystemExit(f"error: --fab-overrides file not found: {path}")
    overrides = parse_fab_overrides(path) if path else {}
    return tier, overrides


def apply_clearance_ceiling(args, tool=''):
    """Cap this run's scalar ``--clearance`` at ``--clearance-ceiling``, and SAY SO.

    ``add_fab_tier_args`` registers ``--clearance-ceiling`` on every tool that
    takes ``--escalation``, which is the fanout fronts too -- but only the
    ROUTING mains ever read it, so ``bga_fanout`` and ``qfn_fanout`` ACCEPTED
    the flag and ignored it. Nothing warned, and the chain doctrine in
    CLAUDE.md says to pass the ceiling rather than a bare ``--clearance``, so
    the recommended spelling was the one that silently did nothing.

    MEASURED on butterstick (a 381-ball 0.8mm BGA): passing only
    ``--clearance-ceiling`` left the escape field at the tool's own generic
    default instead of the intended floor -- 3232 grazes, 2 dropped balls, 112
    failed plane drops and 3 of 85 GND balls pour-served, against 19 grazes, 0
    dropped and 85/85 with the same number spelled ``--clearance``.

    The run clearance is ``min(requested, ceiling)`` -- tighten-only, exactly
    as it is for the Default class on the routing mains. The classes: both
    fanouts price each class at ``min(class, ceiling)`` and write it there,
    as route.py does (#1529, ``fanout_fix_kwargs``). The caller's
    ``enforce_fab_floors`` then pins both values at the physical fab floor.

    Call it AFTER ``parse_args`` and BEFORE anything reads ``args.clearance``
    (on bga_fanout that means before ``enforce_fab_floors``, which would
    otherwise pin the UNCAPPED value up to a tier floor). Returns the ceiling,
    or None when the flag was omitted.
    """
    ceiling = getattr(args, 'clearance_ceiling', None)
    if ceiling is None:
        return None
    label = f"{tool}: " if tool else ""
    cur = getattr(args, 'clearance', None)
    # #1529: both fanouts space their escape at the classes and write each at
    # min(class, ceiling), as route.py does.
    classes = ("each net class that asks no more than the board's ordinary nets is capped at "
               "min(class, ceiling) in the run and the output project")
    if cur is None or ceiling < cur:
        args.clearance = ceiling
        print(f"  {label}--clearance-ceiling {ceiling}: clearance capped at it "
              f"for this run (was {cur}); {classes}.")
    else:
        print(f"  {label}--clearance-ceiling {ceiling}: no cap applied -- "
              f"--clearance {cur} is already at or below it; {classes}.")
    return ceiling


def set_policy_from_args(args, pcb_path=None):
    """CLI helper: ``set_escalation_policy`` from ``--escalation`` plus the
    board's own ``rules.min_*`` read from the sibling .kicad_pro of
    ``pcb_path`` (stdlib JSON read; no parser). ``--no-fix-drc-settings``
    (``args.no_fix_drc_settings``) means the project writeback will not run:
    see :func:`board_policy_floors`. Call it after ``args.clearance`` is
    resolved (the run's clearance is the request the floor is capped at).
    A run that keeps the board's own rules (:func:`own_rules_asked`) writes
    none either: ``args.no_fix_drc_settings`` is set for the main's own
    writeback to read, and :func:`enforce_fab_floors`, which every main calls
    next, raises its sizes."""
    floors = policy_floors_from_args(args, pcb_path)
    policy = getattr(args, 'escalation', None) or DEFAULT_ESCALATION
    if floors.get(OWN_RULES_KEY):
        args.no_fix_drc_settings = True
        print(own_rules_line(floors, board_hole_clearance(pcb_file=pcb_path)))
    writeback = not getattr(args, 'no_fix_drc_settings', False)
    set_escalation_policy(policy, floors, writeback=writeback)
    set_board_thickness(board_thickness_of_file(pcb_path))      # #502
    # #1914: the copper-to-hole clearance the descent ladder prefers a via's
    # ring to hold (board_hole_clearance, the resolver the GUI uses too),
    # paired with the run's clearance, resolved by the caller before this.
    _hc = board_hole_clearance(pcb_file=pcb_path)
    set_via_hole_clearance(_hc, getattr(args, 'clearance', None))
    return floors


def keep_board_rules(pcb_path, clearance):
    """For a step on the finished board that is told the ``clearance`` of a
    board that keeps its own rules (the --clearance of pull_straight.py,
    match_lengths.py, switch_patches.py): installs that policy
    (:func:`keeps_board_rules`), as a routing step's --escalation board does,
    and returns the clearance held at the board's own."""
    from types import SimpleNamespace
    set_policy_from_args(SimpleNamespace(escalation='board', clearance=clearance), pcb_path)
    kept = max(float(clearance), own_rule_floor('clearance'))
    if _VIA_HOLE_CLEARANCE:
        set_via_hole_clearance(_VIA_HOLE_CLEARANCE[0], kept)      # (as enforce_fab_floors does)
    return kept


def policy_floors_from_args(args, pcb_path=None, announce=True):
    """The board floors :func:`set_policy_from_args` installs, computed
    without installing them: ``args`` is anything carrying the CLI's
    attribute names (``escalation``, ``no_fix_drc_settings`` and the
    requested sizes), so a planner can predict the floors a step will run
    at through the same code. ``announce`` False says nothing."""
    import json
    floors = {}
    graded = gap = None
    rules = {}
    if pcb_path:
        pro = os.path.splitext(pcb_path)[0] + '.kicad_pro'
        try:
            with open(pro, encoding='utf-8') as f:
                proj = json.load(f)
            rules = ((proj.get('board') or {}).get('design_settings') or {}).get('rules') or {}
            dflt = project_default_class_clearance(proj)
            # #1369: a min_clearance the #530 cap lowered to a pad override
            # is not the board's minimum; the records say what is.
            _declared = dict(rules)
            try:
                import tool_records
                _mc = board_declared_min_clearance(
                    rules.get('min_clearance'),
                    tool_records.effective_namespace(pcb_path))
            except Exception:                                   # noqa: BLE001
                _mc = rules.get('min_clearance')
            if _mc != rules.get('min_clearance'):
                _declared['min_clearance'] = _mc
                if announce and getattr(args, 'escalation', None) == 'board':
                    print(f"  --escalation board: rules.min_clearance "
                          f"{rules.get('min_clearance'):g} mm is a pad clearance "
                          f"override the writeback capped the rule at, not a "
                          f"board minimum; the board's own is {_mc:g} mm (#1369)")
            floors = board_floors_from_rules(_declared, dflt)
            graded = graded_default_clearance(rules.get('min_clearance'), dflt)
            gap = _default_class_value(proj, 'diff_pair_gap')
        except (OSError, ValueError, AttributeError):
            # No readable project: KiCad grades such a board at its factory
            # values, which is what graded_board_floors({}) answers.
            floors = {}
            graded = None
            rules = {}
    policy = getattr(args, 'escalation', None) or DEFAULT_ESCALATION
    own = own_rules_asked(policy, getattr(args, 'clearance_ceiling', None))
    writeback = not getattr(args, 'no_fix_drc_settings', False) and not own
    return board_policy_floors(
        policy, floors, {k: getattr(args, k, None) for k in _REQUEST_FLOOR_KEY},
        graded, writeback=writeback,
        graded_floors=(graded_board_floors(rules, announce=announce)
                       if pcb_path and policy == 'board' and not writeback
                       else None),
        announce=announce, own_rules=own, pair_gap=gap)


def board_thickness_of_file(pcb_path):
    """#502: ``BoardInfo.board_thickness`` of the board at ``pcb_path``,
    read with the parser's own helpers (imported here: this module stays
    stdlib-only at import), or None when it cannot be read."""
    if not pcb_path:
        return None
    try:
        from kicad_parser import board_thickness_mm, extract_stackup, general_thickness
        with open(pcb_path, encoding='utf-8') as f:
            content = f.read()
        return board_thickness_mm(extract_stackup(content), general_thickness(content))
    except Exception:                                           # noqa: BLE001
        return None


def board_policy_floors(policy, floors, requested, graded_clearance,
                        writeback=True, graded_floors=None, announce=True,
                        own_rules=False, pair_gap=None):
    """The floors ``--escalation board`` bounds descents at, for ONE run --
    shared by the CLI (:func:`set_policy_from_args`) and the GUI
    (:func:`set_fab_tier_from_config`) so the two fronts cannot disagree.

    Under any other policy the floors pass through. A run that keeps the
    board's own rules (``own_rules``, :func:`own_rules_asked`) has what KiCad
    grades the input project at for its floors, whatever it is asked for
    (:func:`own_rule_floors`, with the Default class's ``pair_gap``). The rest
    is ``board`` under a clearance ceiling. With the
    project ``writeback``, a declared minimum the run's own request is
    already below is stale (:func:`drop_stale_board_floors`). When the
    writeback will not run, every floor is what KiCad grades the unchanged
    project at, ``graded_floors`` (:func:`graded_board_floors`, which floors a
    rule the project leaves out at KiCad's factory value, #1287), or
    ``floors`` when the caller's floors already are that (the GUI's live
    design settings). A request below one of them is that key's floor
    (:func:`floor_board_rules_at_graded`). The clearance floor is the
    clearance KiCad grades the project's Default nets at,
    ``graded_clearance`` (:func:`floor_board_clearance_at_class`, #1262)."""
    if policy != 'board':
        return dict(floors or {})
    if own_rules:
        return own_rule_floors(floors if graded_floors is None else graded_floors,
                               graded_clearance, pair_gap)
    if writeback:
        return drop_stale_board_floors(floors, requested, announce=announce)
    out = floor_board_rules_at_graded(
        floors if graded_floors is None else graded_floors, requested,
        announce=announce)
    return floor_board_clearance_at_class(
        out, graded_clearance, (requested or {}).get('clearance'),
        announce=announce)
