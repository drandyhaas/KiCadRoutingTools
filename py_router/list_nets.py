#!/usr/bin/env python3
"""
List and analyze nets in a KiCad PCB file.

Examples:
    # List nets on a component
    python3 list_nets.py board.kicad_pcb --component U1

    # Show pad-to-net assignments
    python3 list_nets.py board.kicad_pcb --component U1 --pads

    # Detect differential pairs in the board
    python3 list_nets.py board.kicad_pcb --diff-pairs

    # Show power/ground nets with pad counts
    python3 list_nets.py board.kicad_pcb --power

    # Full board analysis
    python3 list_nets.py board.kicad_pcb --diff-pairs --power
"""

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['placement', 'routing'], 'kind': 'instrument'}

import argparse
import json
import math
import os
import re
import textwrap
from collections import Counter, defaultdict
from fnmatch import fnmatchcase
from typing import List
from kicad_parser import parse_kicad_pcb, find_components_by_type


# Board Constraints (KiCad: Board Setup -> Constraints) live in the .kicad_pro
# under board.design_settings.rules. Unlike the net-class *defaults*, THESE are
# what DRC actually enforces for the geometric rules: a net-class track_width /
# via_diameter is only the size new objects are drawn at, never a DRC minimum --
# only these min_* values are. So the router may emit a via/track SMALLER than
# the net-class nominal (down to these) and the board still passes DRC. (#111/#115)
_CONSTRAINT_FIELDS = ('min_clearance', 'min_track_width', 'min_via_diameter',
                      'min_via_annular_width', 'min_hole_to_hole',
                      'min_through_hole_diameter', 'min_hole_clearance',
                      'min_copper_edge_clearance')

# JLCPCB manufacturing floors are modelled as selectable cost TIERS (issue #237)
# in fab_tiers.py. Re-exported here so existing `from list_nets import fab_floors`
# call sites keep working. `fab_floors(n)` is the NOMINAL (preferred) floor of the
# active tier; `fab_floor_min(n)` is the DEEPEST floor it can reach (the advanced
# rung that 'standard' escalates to, or the hard floor of 'advanced'/overrides) --
# used to grade DRC so legitimately-escalated fine geometry isn't false-flagged.
# The retired 'fine_via_*' keys are now just the advanced tier's via (fab_floor_min).
from fab_tiers import (  # noqa: E402  (re-export)
    fab_floors, fab_floor_min, fab_floor_ladder, escalation_rungs,
    set_default_fab_tier, get_default_fab_tier,
    add_fab_tier_args, fab_tier_from_args, warn_fab_escalation,
    note_narrowing, may_narrow,
)


def _count_copper_layers(content):
    """Count copper layers from a .kicad_pcb's (layers ...) definitions.

    Matches layer-def lines like `(0 "F.Cu" signal)` / `(4 "In1(GND).Cu" ...)`
    but not pad `(layers "F.Cu" ...)` lists (those have no leading layer index).
    """
    return len(re.findall(r'\(\d+\s+"[^"]*\.Cu"', content)) or 0


def copper_layer_count(pcb_path):
    """`_count_copper_layers` of the board file, read as far as its first part: the list stands before them, and every step
    asks several times of a file that may hold 75 MB of parts"""
    with open(pcb_path, encoding='utf-8') as f:
        head = ''
        for piece in iter(lambda: f.read(1 << 16), ''):
            head += piece
            if '(footprint ' in head or '(module ' in head:
                break
        return _count_copper_layers(head) or _count_copper_layers(head + f.read())


def effective_floors(constraints, copper_layers, via_rule_floors=None):
    """Combine the board's own Constraints with the JLC fab floor.

    Returns the values the tools should actually use:
      - working_via_diameter / working_via_drill: the SMALL escape/working via to
        emit for fanout & routing, instead of the (larger) net-class nominal (#115).
        These are GEOMETRY constraints (the board's min via, reliably the size the
        human's vias actually are), floored at the fab minimum.
      - drc_clearance / drc_hole_to_hole: the manufacturability floor to grade DRC
        and connectivity against, instead of the inflated net-class clearance (#111).
        These are the fab SPACING floor directly: fine-pitch escapes are routed down
        to it, so DRC must check at it to pass them; and the board's own
        `min_clearance` is an unreliable edit-floor (often 0, sometimes a stale large
        value that would re-flood the DRC), so it is deliberately NOT used here.
    """
    fab = fab_floors(copper_layers)        # nominal (preferred) floor of the active tier
    fmin = fab_floor_min(copper_layers)    # deepest reachable floor (escalation/hard)

    def floor(constraint_val, fab_val):
        return max(constraint_val or 0.0, fab_val)

    # #1349: the diameter and the drill are floored separately, so a board
    # whose hole minimum is large and whose via minimum is small got a via
    # whose drill is wider than the via (One-Air-Max: min_via_diameter 0.3,
    # min_through_hole_diameter 0.508 -> "0.45/0.508"). The diameter must hold
    # the drill plus a ring each side: the board's min_via_annular_width (KiCad
    # grades it), and never less than the ring of the smallest via the active
    # tier can make (the fab table's 'annular' is the PTH-pad ring, which no
    # tier's via meets). That changes nothing on a board whose working via
    # already met both: over the corpus, the 58 of 437 projects it moves are
    # exactly those whose old suggestion failed their own annular rule.
    # #1676: a .kicad_dru rule on a via (``via_rule_floors``,
    # DesignRules.via_floors) REPLACES the Board Setup minimum of its kind, as
    # KiCad resolves it, so the working via is the smallest one that board's
    # rule file accepts.
    _vr = via_rule_floors or {}
    via_drill = floor(_vr.get('via_drill', constraints.get('min_through_hole_diameter')),
                      fab['via_drill'])
    via_ring = max(_vr.get('annular', constraints.get('min_via_annular_width')) or 0.0,
                   (fmin['via_diameter'] - fmin['via_drill']) / 2.0)
    via_dia = floor(_vr.get('via_diameter', constraints.get('min_via_diameter')),
                    fab['via_diameter'])
    via_held = round(via_drill + 2.0 * via_ring, 4)

    return {
        'working_via_diameter': max(via_dia, via_held),
        'working_via_drill':    via_drill,
        # The ring the working via was sized with, and whether the drill (not
        # a diameter minimum) set its diameter -- print_design_rules says so.
        'working_via_ring':     round(via_ring, 4),
        'working_via_from_drill': via_held > via_dia + 1e-9,
        # Advanced small via for fine-pitch escape only. The fab's smallest reachable
        # via (the rung 'standard' escalates to), not floored by the board's nominal.
        'fine_via_diameter':    fmin['via_diameter'],
        'fine_via_drill':       fmin['via_drill'],
        # DRC-enforced track floor: the board's own min_track_width if set, else the
        # fab minimum. min_track_width IS a DRC rule, so this is what DRC checks.
        'min_track_width':      floor(constraints.get('min_track_width'), fab['track_width']),
        # Fab PHYSICAL track minimum, NOT clamped to the board constraint. Dense/
        # congested signals route down to this (below the board's min_track_width,
        # like the human originals); it's the routing-capability floor, distinct
        # from the DRC floor above. The deepest reachable, so DRC grades pass it.
        'fab_track_width':      fmin['track_width'],
        # min_clearance is deliberately NOT pinned up here (see the docstring):
        # routing does not raise its clearance to it. KiCad's DRC does, and so
        # does check_drc's default grade since #1210; a run below it lowers it
        # in the output project and records that in design_rules.narrowed.
        'drc_clearance':        fmin['clearance'],
        # #603: hole-to-hole and board-edge ARE pinned up by the board's own
        # DRC-enforced constraint everywhere else in the toolchain -- check_drc
        # raises both from the project (#439) and route.py adopts the constraint
        # when the flag is omitted -- so printing the bare fab minimum advertised
        # a floor nothing will honour. muzy_zynq2 declares min_hole_to_hole 0.25
        # and this line printed 0.2; the RUNBOOK tells the worker to take its
        # flags from here, so --hole-to-hole-clearance 0.2 went into every
        # command and was then silently graded at 0.25 anyway.
        'drc_hole_to_hole':     floor(constraints.get('min_hole_to_hole'), fmin['hole_to_hole']),
        # Pad-drill/pad-drill: the same board rule applies to any two holes, so
        # it floors at the constraint too (usually the JLC pad minimum is larger).
        'pad_hole_to_hole':     floor(constraints.get('min_hole_to_hole'), fmin['pad_hole_to_hole']),
        'drc_edge_clearance':   floor(constraints.get('min_copper_edge_clearance'), fmin['board_edge']),
        'fab': fab,
    }


_VIA_FLOORS_READING = set()


def _board_via_rule_floors(pcb_path):
    """`DesignRules.via_floors` of the board's `.kicad_dru`, {} without one.
    DesignRules itself reads a project with no classes through
    read_design_rules, whose own answer then needs no floors."""
    if pcb_path in _VIA_FLOORS_READING \
            or not os.path.isfile(os.path.splitext(pcb_path)[0] + '.kicad_dru'):
        return {}
    _VIA_FLOORS_READING.add(pcb_path)
    try:
        from design_rules import DesignRules
        return DesignRules.from_project(None, pcb_path).via_floors(0)
    except (OSError, ValueError):
        return {}
    finally:
        _VIA_FLOORS_READING.discard(pcb_path)


def read_design_rules(pcb_path):
    """Read net-class design rules so a skill can pass them to the routing CLIs.

    Net classes live in the sibling .kicad_pro (KiCad 6+, JSON under
    net_settings.classes; membership through
    design_rules.project_class_membership, KiCad 6's classes[].nets included)
    or, failing that, in (net_class ...) blocks inside the .kicad_pcb. The
    router itself does not read these - it defaults to
    routing_defaults.CLEARANCE etc. - so the analysis step should read them
    here and pass --clearance/--track-width/--via-size/--via-drill (and the
    diff-pair gap) explicitly, instead of over-/under-clearancing the board.

    Returns {'classes': {name: {clearance, track_width, via_diameter,
    via_drill, diff_pair_gap, diff_pair_width}}, 'assignments': {net: class},
    'constraints': {min_clearance, min_track_width, min_via_diameter, ...} (at the board's edge what it asks of copper we lay,
    by our own rule beside it too: fix_kicad_drc_settings.edge_asked_of_us),
    'copper_layers': int, 'effective': {...}, 'source': str}. Missing values
    are omitted per class. 'constraints' are the DRC-enforced Board Setup minima;
    'effective' combines them with the JLC fab floor (see effective_floors()).
    """
    classes = {}
    assignments = {}
    patterns = []       # list of (pattern, class_name) from netclass_patterns
    constraints = {}
    source = None

    pro_path = os.path.splitext(pcb_path)[0] + '.kicad_pro'
    if os.path.exists(pro_path):
        try:
            with open(pro_path, encoding='utf-8') as f:
                pro = json.load(f)
            ns = pro.get('net_settings', {}) or {}
            for c in ns.get('classes', []) or []:
                name = c.get('name', 'Default')
                classes[name] = {k: c[k] for k in
                                 ('clearance', 'track_width', 'via_diameter',
                                  'via_drill', 'diff_pair_gap', 'diff_pair_width')
                                 if k in c}
            # Membership, every form KiCad reads, through the ONE parser
            # DesignRules.from_project uses too: explicit netclass_assignments,
            # KiCad 6's classes[].nets (#1304), and the netclass_patterns
            # (the primary mechanism on many boards; consumers match net names
            # against them with design_rules.netclass_pattern_matches, explicit
            # assignment wins). A net may belong
            # to several classes (KiCad 9 lists); normalize to a single class
            # name (prefer the first non-Default) so downstream consumers see
            # {net: classname}.
            from design_rules import project_class_membership
            _members, patterns = project_class_membership(ns)
            for _net, _cls in _members.items():
                _nd = [c for c in _cls if c and c != 'Default']
                assignments[_net] = _nd[0] if _nd else (_cls[0] if _cls else 'Default')
            # DRC-enforced Board Constraints (what humans actually route against).
            rules = ((pro.get('board', {}) or {}).get('design_settings', {}) or {}).get('rules', {}) or {}
            constraints = {k: rules[k] for k in _CONSTRAINT_FIELDS if k in rules}
            if classes or constraints:
                source = pro_path
        except (json.JSONDecodeError, OSError):
            pass
    from fix_kicad_drc_settings import edge_asked_of_us, edge_rule_beside
    if edge_rule_beside(pcb_path) is not None:
        constraints['min_copper_edge_clearance'] = edge_asked_of_us(pcb_path, constraints.get('min_copper_edge_clearance'))

    if not classes:
        # KiCad 6/7 fallback: (net_class "Name" (clearance X) (trace_width Y) ...)
        try:
            with open(pcb_path, encoding='utf-8') as f:
                content = f.read()
        except OSError:
            content = ''
        # KiCad 6/7: (net_class <name|"name"> "description" (clearance ..)
        # (trace_width ..) (via_dia ..) (via_drill ..) (add_net <name>) ...)
        for m in re.finditer(r'\(net_class\s+(?:"([^"]+)"|([^\s"]+))(.*?)\n\s*\)',
                             content, re.DOTALL):
            name = m.group(1) or m.group(2)
            body = m.group(3)
            cls = {}
            for src_key, key in (('clearance', 'clearance'), ('trace_width', 'track_width'),
                                 ('via_dia', 'via_diameter'), ('via_drill', 'via_drill'),
                                 ('diff_pair_gap', 'diff_pair_gap'),
                                 ('diff_pair_width', 'diff_pair_width')):
                vm = re.search(r'\(' + src_key + r'\s+([\d.]+)\)', body)
                if vm:
                    cls[key] = float(vm.group(1))
            classes[name] = cls
            for am in re.finditer(r'\(add_net\s+(?:"([^"]+)"|([^\s")]+))\)', body):
                assignments[am.group(1) or am.group(2)] = name
            source = pcb_path

    # Copper-layer count (for the fab-floor backstop) from the .kicad_pcb.
    copper_layers = 0
    try:
        copper_layers = copper_layer_count(pcb_path)
    except OSError:
        pass

    return {'classes': classes, 'assignments': assignments, 'patterns': patterns,
            'constraints': constraints, 'copper_layers': copper_layers,
            'effective': effective_floors(constraints, copper_layers,
                                          _board_via_rule_floors(pcb_path)),
            'source': source}


def board_default_netclass_param(pcb_path, key, design_rules=None):
    """Return the board's **Default** net-class value for ``key`` -- one of
    ``clearance``, ``track_width``, ``via_diameter``, ``via_drill`` -- from the
    sibling .kicad_pro (mm), or ``None`` when there is no project / no Default
    class / that value is unset. The routing CLIs and GUI use these as the default
    clearance/track/via when the corresponding flag/override is omitted (#439
    follow-up), so a board routes to its OWN Default class instead of the generic
    ``routing_defaults`` constants. Pass a cached ``read_design_rules`` result as
    ``design_rules`` to avoid re-reading."""
    try:
        dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    except Exception:
        return None
    v = ((dr.get('classes') or {}).get('Default') or {}).get(key)
    try:
        return float(v) if v is not None else None
    except (TypeError, ValueError):
        return None


def positive_mm(v):
    """``v`` as mm when it is a positive number, else None (unset)."""
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return v if v > 0 else None


def class_diff_pair_geometry(cls, default=None):
    """``(width, gap)`` a coupled pair of net class ``cls`` is drawn at, from
    its class fields (mm), each None when nothing declares one. ``default`` is
    the board's Default class, whose value a class that leaves a field unset
    inherits (KiCad's aggregate net class).

    A ``diff_pair_width`` / ``diff_pair_gap`` of 0 is UNSET, the same as an
    absent one. Projects do store 0 (routed_output, usb_fm_radio). KiCad 7
    then makes no diff-pair rule (``if( nc->GetDiffPairWidth() )`` in
    drc_engine.cpp); KiCad 10 reads it as set to 0 and its router draws
    ``max(board minimum, 0)``. Nobody means a 0 mm pair, and read as a width
    it routed every pair at the fab floor (found reviewing #1276).

    An unset width falls back to the class ``track_width``: with no diff-pair
    rule, KiCad's netclass track-width rule sizes the pair. An unset gap falls
    back to the class ``clearance``, which KiCad grades P against N at when no
    pair gap is declared. The routing CLI, the GUI's Differential tab and
    route_diff's per-pair class geometry (#435) all resolve through this."""
    chain = [c for c in (cls, default) if c]

    def first(key):
        for c in chain:
            v = positive_mm(c.get(key))
            if v is not None:
                return v
        return None
    width = first('diff_pair_width')
    gap = first('diff_pair_gap')
    return (width if width is not None else first('track_width'),
            gap if gap is not None else first('clearance'))


def board_default_netclass_clearance(pcb_path, design_rules=None):
    """The board's Default net-class **clearance** (mm), or ``None``. Thin wrapper
    over :func:`board_default_netclass_param` kept for existing callers."""
    return board_default_netclass_param(pcb_path, 'clearance', design_rules)


def board_constraint(pcb_path, key, design_rules=None):
    """Return a DRC-enforced Board Constraint (mm) from the sibling .kicad_pro's
    ``design_settings.rules`` -- e.g. ``min_hole_to_hole``,
    ``min_copper_edge_clearance``, ``min_clearance`` -- or ``None`` when there is
    no project / that constraint is unset. The routing CLIs use this so an omitted
    ``--hole-to-hole-clearance`` / ``--board-edge-clearance`` defaults to the
    board's OWN minimum (#439 follow-up) instead of a generic constant. Pass a
    cached ``read_design_rules`` result as ``design_rules`` to avoid re-reading."""
    try:
        dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    except Exception:
        return None
    v = (dr.get('constraints') or {}).get(key)
    try:
        return float(v) if v is not None else None
    except (TypeError, ValueError):
        return None


def board_floor_declaration(pcb_path, design_rules=None):
    """What this board DECLARES about its own DRC floors -- and whether that is
    nothing at all.

    Returns ``{'classes': int, 'constraints': int, 'source': str|None,
    'declares_nothing': bool}``. ``declares_nothing`` is True when the board
    carries NO net class and NO board constraint from any source -- no sibling
    ``.kicad_pro``, and no KiCad 6/7 ``(net_class ...)`` block in the board
    file either.

    Why the graders need this rather than just a value (run-12 Tier 1.3): every
    floor accessor here answers ``None`` on such a board, and each grader then
    quietly substitutes its own constant (``routing_defaults.CLEARANCE`` 0.25,
    check_drc's 0.2). Measured on tigard, which ships no project: a whole
    placement baseline was graded against a fallback with nothing in the
    transcript recording that the number was a fallback rather than the board's
    own. That is the "grade at a floor the board was not routed to" failure
    CLAUDE.md warns about, reached from the other direction -- and unlike a
    board that declares 0.25, there is no value to compare against to notice it.

    Report-only. Nothing here changes a floor or an exit code; it exists so a
    grader can NAME its fallback.

    A board whose rules could not be READ answers ``declares_nothing: False``
    plus an ``error``, never True: "I could not look" is not "there is nothing
    there", and a disclosure that fires on a read failure is the kind of line
    readers learn to skip.
    """
    try:
        dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    except Exception as exc:                                   # noqa: BLE001
        return {'classes': 0, 'constraints': 0, 'source': None,
                'declares_nothing': False,
                'error': f'{type(exc).__name__}: {exc}'}
    classes = dr.get('classes') or {}
    constraints = dr.get('constraints') or {}
    return {'classes': len(classes), 'constraints': len(constraints),
            'source': dr.get('source'),
            'declares_nothing': not classes and not constraints}


#: The source an UNSET edge clearance names (#1301). It is not a "fixed
#: default": it is the floor every routing step holds its copper to, and writes a rule for.
UNSET_EDGE_SOURCE = 'fab edge floor (what routing writes)'


def unset_board_edge_clearance(pcb_path=None):
    """``(mm, source)`` for a board whose ``min_copper_edge_clearance`` is
    unset (0 or absent): the fab copper-to-edge floor
    (`fix_kicad_drc_settings.fab_edge_floor`, 0.20 on every fab tier), which
    is exactly what every routing step asks of its own copper there and writes a
    rule for beside the board (`write_edge_rule`), and `board_constraint` reads
    it off that rule from then on.

    #1301: placement used to read an unset rule as a fixed 0.55, and routing
    then said 0.20 of the same board, so one placed pose was graded at an
    edge margin of 0.55 before routing and 0.20 after it -- daplink passed
    placed and failed routed with nothing moved. Reading the floor routing
    writes makes the placed board and the routed board the same board to
    every placement grade. ``pcb_path`` may be None (no board file): the
    floor of a 2-layer board, which is the same 0.20 on every tier."""
    from fix_kicad_drc_settings import fab_edge_floor
    return float(fab_edge_floor(pcb_path or None)), UNSET_EDGE_SOURCE


def board_floor_knobs(pcb_path, clearance=None, board_edge_clearance=None,
                      clearance_default=0.25, edge_default=None,
                      design_rules=None):
    """Resolve grading/legality knobs BOARD-first (run-7 S1/S4).

    An explicit value wins; an unset one resolves from the board's own
    Default netclass clearance / min_copper_edge_clearance constraint. An
    unset clearance falls back to ``clearance_default``. An unset edge
    clearance resolves to the fab edge floor routing writes back
    (`unset_board_edge_clearance`, #1301), unless the caller passes its own
    ``edge_default`` (then labelled ``'fixed default'``). A declared or
    explicit edge clearance under that floor is raised to it, as routing
    raises it (`fix_kicad_drc_settings.effective_board_edge_clearance`); its
    knob keeps the source and adds ``declared`` (the value raised) and
    ``raised_to``. Grading a board at
    a fixed constant tighter than its own floor manufactures phantom
    violations (S1: check_floorplan oob), and one LOOSER lets real ones
    pass; the same mistake vetoed legal poses in converge (S4).

    An unset clearance resolves the way KiCad GRADES the board: the Default
    class floored at Board Setup ``min_clearance`` (`board_grading_clearance`,
    #1338). Every caller is a placement grade or a placer, and a part seated
    at the class alone on multichannel_mixer (class 0.2, min_clearance 0.3)
    is one KiCad reports pad clearance errors on, so the placers obey the
    floor too. A tool that PREDICTS routability reads `board_floor` instead.

    Returns ``(clearance, board_edge_clearance, knobs)`` where ``knobs``
    records each value's source (``'cli'`` | ``'board netclass'`` |
    ``'board minimum clearance'`` | ``'board constraint'`` |
    ``UNSET_EDGE_SOURCE`` | ``'fixed default'``) for JSON disclosure.
    """
    # A non-positive declared value is UNSET, not a floor of zero -- KiCad
    # writes 0 into these fields for "not configured", and reading it as a real
    # floor collapses every consumer to no clearance at all. `board_floor`
    # below encodes the same rule; this helper predates it and did NOT, so a
    # project declaring `min_copper_edge_clearance: 0.0` silently gave
    # render_placement a 0.0 edge floor (every edge-halo and oob term
    # vanishing). Unset now reads the floor routing writes (#1301).
    knobs = {}
    if clearance is None:
        clearance, src = board_grading_clearance(
            pcb_path, None, clearance_default, design_rules)
    else:
        src = 'cli'
    knobs['clearance'] = {'value': clearance, 'source': src}
    if board_edge_clearance is None:
        v = board_constraint(pcb_path, 'min_copper_edge_clearance',
                             design_rules)
        if v is not None and v > 0:
            board_edge_clearance, src = v, 'board constraint'
        elif edge_default is not None:
            board_edge_clearance, src = float(edge_default), 'fixed default'
        else:
            board_edge_clearance, src = unset_board_edge_clearance(pcb_path)
    else:
        src = 'cli'
    knobs['board_edge_clearance'] = {'value': board_edge_clearance,
                                     'source': src}
    if src in ('board constraint', 'cli'):
        # Routing pins a declared or requested edge clearance UP to the fab
        # floor (`effective_board_edge_clearance`) and writes that floor
        # back, so a value under it is read as the floor here too: sonde
        # declares 0.01 and its J2 was seated with pads 0.01 mm from the
        # edge, which every routed copy then graded at 0.20.
        # Only a real distance: a non-finite or negative request is left for
        # the caller's own refusal (place_pose exits 2 on `-inf`).
        floor, _ = unset_board_edge_clearance(pcb_path)
        if (isinstance(board_edge_clearance, (int, float))
                and 0.0 <= board_edge_clearance < floor):
            knobs['board_edge_clearance'].update(
                value=floor, declared=board_edge_clearance,
                raised_to=UNSET_EDGE_SOURCE)
            board_edge_clearance = floor
    return clearance, board_edge_clearance, knobs


# Where each floor legitimately comes from: (Default-netclass key, board
# constraint key). None means "this floor is not expressed there".
#
# `clearance` deliberately has NO constraint fallback. `min_clearance` is an
# unreliable edit-floor -- it is 0.0 on the measured board and stale-large on
# others (see effective_floors' note at :86) -- so falling back to it would
# resolve a board declaring a 0.2 netclass to 0.0 and relax every consumer to
# nothing. The netclass is the honest source for clearance; the constraints are
# the honest source for the hole/edge floors, which no netclass expresses.
_FLOOR_SOURCES = {
    'clearance':            ('clearance',    None),
    'track_width':          ('track_width',  'min_track_width'),
    'via_diameter':         ('via_diameter', 'min_via_diameter'),
    'via_drill':            ('via_drill',    None),
    'board_edge_clearance': (None,           'min_copper_edge_clearance'),
    'hole_clearance':       (None,           'min_hole_clearance'),
    'hole_to_hole':         (None,           'min_hole_to_hole'),
}


def board_floor(pcb_path, name, explicit=None, fallback=None,
                design_rules=None):
    """ONE floor, resolved BOARD-FIRST. Returns ``(value, source)``.

    Precedence, the same one `board_floor_knobs` uses and with the same source
    vocabulary (``'cli'`` | ``'board netclass'`` | ``'board constraint'`` |
    ``'fixed default'``): an explicit value wins, then the board's own Default
    netclass, then its board constraint, then the caller's fallback.

    This exists because instruments kept substituting their own constant for a
    value the board declares, each in its own way, and each wrong in a
    different direction. Measured here: `check_channels` at its old 0.25/0.3
    constants reported 334 escape lanes where the board's own 0.2/0.254 floor
    gives 399 -- 65 lanes understated. (The originating report measured 304 vs
    378 on the same board at 0.2/0.2; same direction and scale, different track
    width.) It also invented a deficit on a face that had none -- a phantom
    that would have steered a placement search. `obstacle_map` priced NPTH at
    a hardcoded max(clearance, 0.20) while the board declared
    ``min_hole_clearance`` 0.25, and a route came within 0.2263 mm of an NPTH:
    a real 0.0237 mm violation, routing-introduced.

    A non-positive constraint is treated as UNSET rather than as a floor of
    zero. KiCad writes 0 for "not configured" in these fields, and reading it
    as a genuine 0 relaxes the consumer to nothing -- the same trap that keeps
    `min_clearance` out of the table above.

    IT IS NOT RAISE-ONLY, and nothing here pretends otherwise. Once a declared
    value is positive it is returned as-is, with NO max() against `fallback`,
    so a board can resolve a floor DOWNWARDS. That is the point for a tool
    that GRADES EXISTING COPPER: `check_assembly` must measure at the board's
    own clearance even when it sits below the packaged default, or it
    manufactures phantom violations on copper placed correctly (CLAUDE.md,
    "Grade DRC at the clearance the board was actually routed to").

    THE DISTINCTION IS GRADE-vs-PREDICT, not tool-by-tool. `check_channels`
    was listed here as another such consumer and that was wrong: it does not
    grade copper, it PREDICTS routability, so a declared lane pitch finer than
    the fab can etch makes it promise capacity nobody can build. Measured on
    tigard --refs U3 (fab floors 0.09 / 0.0762): a declared 0.05/0.05 took its
    deficit faces from 3 to 1 and U3's supply from 29 to 120, hiding two real
    deficits. It now wraps at the fab floor (check_channels.py, `_fab`). A
    predictive consumer needs the wrap; a grading one must not have it.

    A consumer for which downward is a FAB question must therefore wrap this
    in its own max(), exactly as `resolve_hole_clearance`'s consumers do
    (obstacle_map.py:1580, plane_obstacle_builder.py:1208) -- that helper is
    called "raise-only" only because of those wraps, never on its own.
    Measured: a project declaring ``min_hole_to_hole: 0.10`` resolves here to
    ``(0.1, 'board constraint')``, and the qfn underpad escape spaced this
    run's drills at 0.10 -- below the 0.20 JLC fab floor -- until it grew the
    wrap (qfn_fanout/__init__.py, ``_h2h_fab``). The routing CLIs get the same
    protection from `enforce_fab_floors`, which runs on args right after
    `resolve_cli_floor`; an engine-internal read like the qfn one does not,
    because that pins a value it never reads.
    """
    if name not in _FLOOR_SOURCES:
        raise KeyError(f"unknown floor {name!r}; "
                       f"known: {', '.join(sorted(_FLOOR_SOURCES))}")
    if explicit is not None:
        return float(explicit), 'cli'
    cls_key, con_key = _FLOOR_SOURCES[name]
    # The guard wraps the ACCESSORS too, not just read_design_rules: a caller
    # may hand in its own `design_rules`, and a malformed one raises inside
    # board_default_netclass_param / board_constraint rather than here.
    try:
        dr = (design_rules if design_rules is not None
              else read_design_rules(pcb_path))
        if cls_key:
            v = board_default_netclass_param(pcb_path, cls_key, dr)
            if v is not None and v > 0:
                return float(v), 'board netclass'
        if con_key:
            v = board_constraint(pcb_path, con_key, dr)
            if v is not None and v > 0:
                return float(v), 'board constraint'
    except Exception:                                          # noqa: BLE001
        # "I could not look" is NOT "there is nothing there" -- the same
        # distinction board_floor_declaration exists to preserve. The VALUE is
        # the fallback either way, but the source must not claim the board was
        # read and found silent, or a corrupt .kicad_pro reads in a table
        # exactly like a board that genuinely declares nothing.
        return _num(fallback), 'unreadable project'
    return _num(fallback), 'fixed default'


def board_grading_clearance(pcb_path, explicit=None, fallback=None,
                            design_rules=None):
    """The clearance KiCad GRADES this board's pads at, ``(value, source)``
    (#1338): the Default net class floored at Board Setup ``min_clearance``
    -- `fix_kicad_drc_settings.grading_clearance`, the rule check_drc has
    graded by since #1210.

    `board_floor('clearance')` is the class alone, and stays so: it is what a
    placement or routing step WORKS at, and the route writeback lowers
    ``min_clearance`` to what it routed. A tool that grades existing copper
    against what KiCad will report must read this instead. Measured on
    multichannel_mixer (class 0.2, min_clearance 0.3): kicad-cli and check_drc
    report 2 pad pairs at 0.24 / 0.25 mm while check_assembly and place_pose,
    reading the class, called the board buildable and legal.

    Sources: ``'cli'`` | ``'board netclass'`` | ``'board minimum clearance'``
    | ``'fixed default'`` | ``'unreadable project'`` -- `board_floor`'s
    vocabulary plus the one this adds."""
    if explicit is not None:
        return float(explicit), 'cli'
    try:
        dr = (design_rules if design_rules is not None
              else read_design_rules(pcb_path))
        from fix_kicad_drc_settings import grading_clearance
        value, src = grading_clearance(
            board_default_netclass_param(pcb_path, 'clearance', dr),
            board_constraint(pcb_path, 'min_clearance', dr))
    except Exception:                                          # noqa: BLE001
        return _num(fallback), 'unreadable project'
    if value is None:
        return _num(fallback), 'fixed default'
    return value, ('board netclass' if src == 'Default net class' else src)


def _num(v):
    """Fallbacks are returned in the same type the board paths return."""
    return None if v is None else float(v)


def resolve_cli_floor(pcb_path, name, explicit, fallback, flag):
    """One routing-CLI geometry floor, resolved board-first and ANNOUNCED with
    its real source. Returns the value.

    THE SPLIT THIS CLOSES. `board_floor` / `board_floor_knobs` /
    `resolve_hole_clearance` -- and the GUI's own
    `_effective_plane_edge_clearance` -- all treat a declared 0 as UNSET,
    because that is what KiCad writes into these fields for "not configured".
    The four routing mains did not: each carried its own copy of
    ``board_constraint(...) if ... is not None else <default>``, an
    ``is not None`` test with no positivity guard, eight sites in all
    (two each in route.py, route_diff.py, route_planes.py and repair_planes.py,
    then named route_disconnected_planes.py).

    So on a board declaring ``min_copper_edge_clearance: 0.0`` the two halves
    of the place/route loop read one declared floor two ways: the placement
    half (render_placement, check_floorplan, converge -- all via
    board_floor_knobs) resolved 0.55 ``[fixed default]`` (since #1301 the
    fab edge floor routing writes back, 0.20), while the routing
    half took a REAL floor of 0.0 and printed *"using the board
    min_copper_edge_clearance 0.0mm"* -- claiming the board had declared what
    it had in fact left unset. The plane engines were worse than misleading:
    a declared 0.0 dropped their zone inset from PLANE_EDGE_CLEARANCE 0.5 to
    0.0, while the GUI's plane tab held 0.5 because it already had the guard.

    The FALLBACKS legitimately differ between callers and are NOT unified
    here: the signal mains fall back to BOARD_EDGE_CLEARANCE 0.0, which is a
    deliberate sentinel meaning "no edge rule declared, use the copper-copper
    clearance instead" (obstacle_map's ``board_edge_clearance > 0`` tests), while the plane
    mains fall back to PLANE_EDGE_CLEARANCE 0.5 and the placement model to
    the fab edge floor (`unset_board_edge_clearance`). What must agree -- and now does -- is whether the board declared
    anything at all, and what the tool SAYS about where its number came from.

    The source tag is printed in the same ``[board constraint]`` /
    ``[fixed default]`` / ``[unreadable project]`` vocabulary the placement
    instruments use, because "fixed default" means the board declared nothing,
    not that it agreed.
    """
    value, src = board_floor(pcb_path, name, explicit, fallback)
    if src != 'cli':
        print(f"{flag} not given; using {value}mm [{src}].")
    return value


_HOLE_FLOOR_WHERE = {
    'cli': "as given",
    'board constraint': "from the board's own min_hole_to_hole",
    'fixed default': "the board declares no min_hole_to_hole",
    'unreadable project': "the board's project could not be read",
}


def resolve_fanout_hole_to_hole(pcb_data, explicit, copper_layer_count,
                                said=None):
    """The hole-to-hole floor a fan-out engine spaces its new drills at,
    ``(floor, declared, source)`` (#2106).

    The caller's value (bga_fanout.py / qfn_fanout.py --hole-to-hole-clearance,
    the GUI fanout tab's, the route step's rescue, #1070) wins, else the board's
    own ``min_hole_to_hole``, else ``routing_defaults.HOLE_TO_HOLE_CLEARANCE``:
    `board_floor`'s precedence and source words. It is a DRILL floor, so it is
    raised to the fab hole-to-hole floor (`board_floor` is not raise-only). A
    board with no file path (``build_pcb_data_from_board`` on an unsaved board)
    is not read: ``board_floor("")`` would read a project beside the process
    CWD as this board's.

    ``said`` is the engine's per-run record (its ``LAST_HOLE_TO_HOLE``). A
    floor not yet in it is printed once, with its source in the
    ``[board constraint]`` / ``[fixed default]`` words `resolve_cli_floor`
    uses, and appended -- so the step's writeback records the floor its drills
    were spaced at (:func:`hole_floor_used`, ``fanout_fix_kwargs``) rather
    than deriving it again. ``None``: resolve only.

    What the engine is told to keep is that floor raised to the board's
    `hole_to_hole` rules (`design_rules.board_hole_spacings`, #865); what it
    records is not: a rule is the rules file's, not the project's minimum."""
    from fab_tiers import fab_floor_min
    from routing_defaults import HOLE_TO_HOLE_CLEARANCE
    fab = fab_floor_min(copper_layer_count).get('hole_to_hole',
                                                HOLE_TO_HOLE_CLEARANCE)
    path = getattr(pcb_data, 'source_path', "") or ""
    if explicit is None and (not path or os.path.isdir(path)):
        declared, src = float(HOLE_TO_HOLE_CLEARANCE), 'fixed default'
    else:
        declared, src = board_floor(path, 'hole_to_hole', explicit,
                                    HOLE_TO_HOLE_CLEARANCE)
    floor = max(declared, fab)
    from design_rules import board_hole_spacings
    kept = board_hole_spacings(pcb_data, floor)[0]
    entry = (floor, declared, src)
    if said is not None and entry not in said:
        said.append(entry)
        if declared < fab - 1e-9:
            what = ("Board min_hole_to_hole" if src == 'board constraint'
                    else "Hole-to-hole")
            print(f"  {what} {declared:g}mm [{src}] is below the {fab:g}mm "
                  f"fab hole-to-hole floor; using {floor:g}mm.")
        else:
            print(f"  Hole-to-hole {floor:g}mm "
                  f"({_HOLE_FLOOR_WHERE.get(src, src)}) [{src}]")
        if kept > floor:
            print(f"  The board's hole_to_hole rules ask more: the vias of this fan-out keep {kept:g}mm")
    return kept, declared, src


def hole_floor_used(said):
    """The smallest hole-to-hole floor in an engine's per-run record
    (:func:`resolve_fanout_hole_to_hole`), or None when no via site was
    resolved -- the value a fan-out step's writeback records (#2106)."""
    return min((e[0] for e in said or ()), default=None)


def net_clearance_map_by_id(pcb_path, nets, design_rules=None):
    """Resolve each net to its net-class clearance (mm) from the sibling
    .kicad_pro netclasses, for the routing CLIs' cross-class clearance map.

    KiCad's required spacing between two nets of different classes is
    max(classA, classB). The router carries a {net_id: class_clearance} map and
    prices every foreign/in-run obstacle at max(routing-side floor, that net's
    class clearance). This helper builds that map so route.py / route_diff.py can
    auto-honor the board's netclasses without a hand-written --net-clearances JSON.

    `nets` is {net_id: net_name} (e.g. {nid: n.name for nid, n in pcb.nets.items()}).
    A net's classes come from BOTH the explicit ``netclass_assignments`` and every
    matching ``netclass_patterns`` entry (KiCad merges memberships); its effective
    clearance is the MAX over those classes' clearances (KiCad enforces the strictest).

    A net is returned iff it belongs to at least one NON-Default net class -- with
    that class's clearance, EVEN WHEN it equals or is below the Default class
    clearance (#439). This is the fix for the old "eff > Default" gate, which
    dropped a net whose class equalled Default: on an all-0.2-classes board (zynq
    -- Default/ADDRES/DQ* all 0.2) the map came back EMPTY, so those nets routed
    at the smaller ``--clearance`` instead of their 0.2 class and shipped
    DRC-violating. Nets that resolve ONLY to Default are still omitted (they use
    the router's config.clearance = ``--clearance``, which IS the Default/routing
    clearance). The map value is a FLOOR the caller max()es with config.clearance,
    so a non-Default class BELOW ``--clearance`` is inert -- correct: ``--clearance``
    is the routing floor for those too. Returns {net_id: clearance_mm}.

    Patterns are matched as KiCad matches them, as a regular expression or a
    ``*``/``?`` wildcard (``design_rules.netclass_pattern_matches``, #2102); a
    pattern that misses a net KiCad puts in the class is NOT inert -- that net
    routes at config.clearance beside copper KiCad grades at the class value.
    """
    dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    classes = dr.get('classes') or {}

    def _class_clr(cname):
        c = classes.get(cname) or {}
        v = c.get('clearance')
        return float(v) if isinstance(v, (int, float)) else None

    out = {}
    for nid, cand in net_class_memberships(pcb_path, nets,
                                           design_rules=dr).items():
        # Only NON-Default class memberships matter: a Default-only net routes at
        # config.clearance. Take the strictest (max) NON-Default class clearance.
        clrs = [c for c in (_class_clr(cn) for cn in cand if cn != 'Default')
                if c is not None]
        if not clrs:
            continue
        out[nid] = max(clrs)
    return out


def load_net_clearances(path):
    """{net name: clearance mm} from a ``--net-clearances`` JSON file.

    route.py / route_diff.py / route_planes.py take the file as an explicit
    override of the class-derived map above, and the Route, Differential and
    Planes tabs read the same file through this function (their "Net
    Clearances File" field), so both
    fronts accept and refuse exactly the same files. Raises OSError when the
    file cannot be read and ValueError when it is not a JSON object of numbers.
    """
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: --net-clearances wants a JSON object of net "
                         f"name -> clearance mm, got a {type(data).__name__}")
    try:
        return {str(k): float(v) for k, v in data.items()}
    except (TypeError, ValueError) as e:
        raise ValueError(f"{path}: a --net-clearances value is not a number "
                         f"({e})") from None


def net_clearance_map_by_name(nets, name_to_clr):
    """{net_id: clearance} for the nets named in ``name_to_clr`` -- the
    explicit ``--net-clearances`` map, used as-is: no net class and no ceiling
    applies to it, and a net it does not name routes at the run's clearance.
    ``nets`` is a PCBData ``nets`` dict ({net_id: Net})."""
    return {nid: float(name_to_clr[net.name]) for nid, net in nets.items()
            if net.name in name_to_clr}


_ORDINARY = {}      # board_ordinary_clearance of a file whose nets were read for it


def board_ordinary_clearance(pcb_path, nets=None):
    """`fab_tiers.ordinary_clearance` of a board file (mm), None where its project
    declares none. ``nets``: {net_id: net name} of its nets to be routed, two pads
    and more; else read from the file, once, and only where a class asks more than
    the Default class and no step has noted the value yet."""
    from fab_tiers import noted_ordinary_clearance, ordinary_clearance
    from fix_kicad_drc_settings import find_project
    import tool_records
    pro = find_project(pcb_path)
    try:
        proj = tool_records.load_project(pro)
    except (OSError, ValueError):
        return None
    own = ordinary_clearance(proj)
    more = [c for c in (proj.get('net_settings') or {}).get('classes') or () if isinstance(c, dict)
            and isinstance(c.get('clearance'), (int, float)) and c['clearance'] > (own or 0) + 1e-6]
    if own is None or not more or noted_ordinary_clearance(proj.get('kicad_routing_tools')) is not None:
        return own
    key = None
    if nets is None:
        try:
            key = tuple((f, os.path.getmtime(f)) for f in (os.path.abspath(pcb_path), pro))
            if key not in _ORDINARY:
                import contextlib
                import io
                from kicad_parser import parse_kicad_pcb
                with contextlib.redirect_stdout(io.StringIO()):     # (the step says of the board what there is to say)
                    pcb = parse_kicad_pcb(pcb_path)
                _ORDINARY[key] = {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1}
        except (OSError, ValueError):
            return own
        nets = _ORDINARY[key]
    by = net_clearance_map_by_id(pcb_path, nets)
    return ordinary_clearance(proj, [by.get(i, own) for i in nets])


def classes_that_ask_more(pcb_path, nets, of='clearance'):
    """{class: {OF: mm, 'nets': [names]}}: of ``nets`` ({net_id: net name}, those
    to be routed) the ones whose net class asks more than the board does of its
    ordinary nets (``fab_tiers.asks_more``), each with the class that sets it. OF:
    what the class sets, its 'clearance', or its 'track_width' or another of its
    sizes, which are those of the one class a net is assigned to. A size is held
    against the Default class's alone: designers draw a wider class at its width
    where most of a board's nets are in it as well, and do not so keep a
    clearance (`board_ordinary_clearance`). For 'diff_pair' it is the (width, gap)
    of its pairs where those are its own (`own_pair_size`): they are the pairs'
    impedance, and less counts there as much as more."""
    from fab_tiers import _class_names_for, asks_more
    if of == 'clearance':
        least = board_ordinary_clearance(pcb_path, nets)
        asked = net_clearance_map_by_id(pcb_path, nets)
        named = {i: c for i, c in _class_names_for(list(asked), nets, pcb_path).items() if asks_more(asked[i], least, c)}
    else:
        rules = read_design_rules(pcb_path)
        classes = rules.get('classes') or {}
        if of == 'diff_pair':
            sets = {c: size for c, size in ((c, own_pair_size(c, classes)) for c in classes) if size}
            wide = set(sets)
        else:
            sets = {c: float(v[of]) for c, v in classes.items() if isinstance(v.get(of), (int, float))}
            wide = {c for c, v in sets.items() if c != 'Default' and sets.get('Default') and asks_more(v, sets['Default'])}
        named = {i: c for i, c in ((i, resolve_net_class(n, rules)) for i, n in nets.items()) if c in wide} if wide else {}
        asked = {i: sets[c] for i, c in named.items()}
    out = {}
    for i, name in named.items():
        row = out.setdefault(name, {of: asked[i], 'nets': []})
        row[of] = max(row[of], asked[i])
        row['nets'].append(nets[i])
    return {c: {**r, 'nets': sorted(r['nets'])} for c, r in sorted(out.items())}


def net_class_memberships(pcb_path, nets, design_rules=None):
    """{net_id: set of net-class names} from the sibling .kicad_pro: the
    explicit ``netclass_assignments`` entry UNION every matching
    ``netclass_patterns`` entry (KiCad merges memberships). The SHARED membership
    resolver -- net_clearance_map_by_id and the .kicad_dru track-clearance
    channel both resolve through this, so router and grader cannot drift on who
    is in a class. Nets with no membership are omitted (not mapped to set()).

    Patterns are matched as KiCad matches them, as a regular expression or a
    ``*``/``?`` wildcard (``design_rules.netclass_pattern_matches``, #2102); a
    pattern whose regular-expression reading cannot be evaluated here is named
    on the console."""
    from design_rules import patterns_read, warn_netclass_pattern
    dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    assignments = dr.get('assignments') or {}
    read = patterns_read(dr.get('patterns') or ())
    for pat in read.doubtful:
        warn_netclass_pattern(pat)
    out = {}
    for nid, name in nets.items():
        if not name:
            continue
        cand = set(read.classes(name))      # (an empty pattern, the Default catch-all, takes none)
        a = assignments.get(name)
        if a:
            cand.add(a)
        if cand:
            out[nid] = cand
    return out


def net_track_width_map_by_id(pcb_path, nets, design_rules=None):
    """Resolve each net to its net-class TRACK WIDTH (mm) -- the single-ended
    companion to net_clearance_map_by_id, so route.py can route each net at its OWN
    class width when --track-width is omitted (a controlled-impedance signal class or
    a power class, each with a different width). Unlike clearance (KiCad enforces the
    strictest max), a net's width is the width of its ASSIGNED class, so this uses
    resolve_net_class (explicit assignment, else the first matching pattern).

    `nets` is {net_id: net_name}. Returns {net_id: width_mm} for nets whose resolved
    class is NON-Default AND defines a track_width (Default-only nets use
    config.track_width = the board Default class width already). Empty when the board
    has no netclass widths. The caller floors each value at the fab minimum."""
    dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    classes = dr.get('classes') or {}
    if not classes:
        return {}
    out = {}
    for nid, name in nets.items():
        if not name:
            continue
        cname = resolve_net_class(name, dr)
        if cname == 'Default':
            continue
        w = (classes.get(cname) or {}).get('track_width')
        if isinstance(w, (int, float)):
            out[nid] = float(w)
    return out


def own_pair_size(name, classes):
    """``(width, gap)`` in mm that the net class NAME of CLASSES (read_design_rules()['classes'])
    states for its pairs; None where it states none of its own: the Default class,
    a class that leaves one of the two unset, and one that has the Default's, or
    the 0.2 / 0.25 mm that KiCad fills into every new class.

    A class of its own is a statement, the Default class a wish. Of 1069 pairs in
    such a class that people drew side by side, on 88 boards, 945 have its width on
    most of their track, where it is narrower than the Default's as well as where it
    is wider; in a class with the Default's sizes one in three, in one with KiCad's
    one in a hundred."""
    cls, default = classes.get(name) or {}, classes.get('Default') or {}
    of = lambda c: (positive_mm(c.get('diff_pair_width')), positive_mm(c.get('diff_pair_gap')))      # noqa: E731
    size = of(cls)
    return size if name != 'Default' and None not in size and size not in ((0.2, 0.25), of(default)) else None


def resolve_net_class(net_name, rules):
    """Class name for a net under `rules` (a read_design_rules() result):
    explicit assignment wins, else the first matching pattern (KiCad 8+
    netclass_patterns, matched as KiCad matches them: a regular expression or
    a wildcard, #2102), else 'Default'."""
    from design_rules import patterns_read, warn_netclass_pattern
    cls = rules.get('assignments', {}).get(net_name)
    if cls:
        return cls
    read = patterns_read(rules.get('patterns', ()))
    for pattern in read.doubtful:
        warn_netclass_pattern(pattern)
    return next(iter(read.classes(net_name)), 'Default')


def wide_class_nets(pcb, board):
    """{net name: (its class, mm)} of the nets the board itself asks to be wider than a signal: those of a net class whose
    track is wider than the Default class's (classes_that_ask_more). A class only as wide as that says nothing of the net, and
    what a class asks is otherwise more than the chain lays (its first rung is narrower than most Default classes), so only
    this one reads."""
    nets = {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1}
    return {n: (c, r['track_width']) for c, r in classes_that_ask_more(board, nets, 'track_width').items() for n in r['nets']}


def net_clearance_map(pcb_path, net_names, rules=None):
    """Per-net netclass clearance for #326 grading/routing parity.

    Returns {net_name: clearance_mm} for every net in `net_names` whose
    resolved class defines a clearance -- including Default, so the caller
    can max() it with its own global value. Empty dict when the board has
    no netclass data. Pass a read_design_rules() result via `rules` to
    avoid re-reading."""
    if rules is None:
        rules = read_design_rules(pcb_path)
    classes = rules.get('classes', {})
    if not classes:
        return {}
    out = {}
    for name in net_names:
        if not name:
            continue
        cl = classes.get(resolve_net_class(name, rules), {}).get('clearance')
        if cl:
            out[name] = float(cl)
    return out


def _print_relaxing_dru_rules(pcb_path, constraints):
    """#1649: the sibling `.kicad_dru` rules that relax a Board Constraint
    printed above, for the nets (or items) their condition names. A size
    below the board minimum is legal only there, so it belongs on a step of
    its own whose --nets are those nets."""
    dru = os.path.splitext(pcb_path)[0] + '.kicad_dru'
    if not os.path.isfile(dru):
        return
    try:
        from design_rules import parse_dru, relaxing_rules
        with open(dru, encoding='utf-8') as fh:
            rows = relaxing_rules(parse_dru(fh.read())[0], constraints)
    except Exception as e:                                     # noqa: BLE001
        print(f"  (.kicad_dru rules not read: {e})")
        return
    if not rows:
        return
    print(f"Rules in {os.path.basename(dru)} that RELAX a Board Constraint above, for "
          f"the items their condition names only:")
    for r in rows:
        where = (f" if {r['condition']}" if r['condition'] else ' (no condition: every item)')
        layer = f" on {r['layer']}" if r['layer'] else ''
        how = ''
        if r['courtyard']:
            how = (f" -- bound by POSITION: inside the courtyard of "
                   f"{', '.join(r['courtyard'])} only")
        elif r['unresolved']:
            how = f" -- condition not read ({r['unresolved']}): it MAY relax"
        print(f"  - '{r['rule']}': {r['kind']} min {r['min']:g} "
              f"(board {r['board_key']} {r['board']:g}){layer}{where}{how}")
    print("  A size below the board minimum is legal only on those items: request it on a "
          "step of its own whose --nets are the nets the rule names; on any other net it "
          "ships below the board minimum (check_drc grades it).")
    _print_relaxed_via_nets(pcb_path, rows)


def _print_relaxed_via_nets(pcb_path, rows):
    """#1805: the nets each relaxing via-size rule binds, so a plan can give
    them the smaller via where the project allows it (an under-pad escape)."""
    from design_rules import VIA_SIZE_KINDS
    if not any(r['kind'] in VIA_SIZE_KINDS for r in rows):
        return
    try:
        import rules_said
        from design_rules import DesignRules, relaxed_via_nets
        with rules_said.quietly():
            pcb = parse_kicad_pcb(pcb_path)
            nets = relaxed_via_nets(DesignRules.from_project(pcb, pcb_path), pcb, rows)
    except Exception as e:                                     # noqa: BLE001
        print(f"  (nets of the via rules not resolved: {e})")
        return
    union = set()
    lines = []
    for r in rows:
        got = nets.get(r['rule'])
        if got is None or r['kind'] not in VIA_SIZE_KINDS:
            continue
        nets.pop(r['rule'])
        kinds = ', '.join(x['kind'] for x in rows if x['rule'] == r['rule'])
        if got['how'] == 'every':
            lines.append(f"  - '{r['rule']}' ({kinds}): every via of the board")
            continue
        names = got['nets']
        union |= set(names)
        note = {'courtyard': (f"; its via inside the courtyard of "
                              f"{', '.join(r['courtyard'])} only (the nets with a pad "
                              f"there), held to the board minimum elsewhere"),
                'may': "; the condition is not read, so these are the nets it MAY bind",
                'condition': ''}[got['how']]
        shown = ', '.join(names[:20]) + (f", ... ({len(names) - 20} more)"
                                         if len(names) > 20 else '')
        lines.append(f"  - '{r['rule']}' ({kinds}): {len(names)} net(s){note}: "
                     f"{shown or '(none)'}")
    print(f"Nets with a relaxed via rule ({len(union)}): candidates for a smaller via, "
          f"such as an under-pad escape:")
    for line in lines:
        print(line)


def print_design_rules(pcb_path):
    """Human + skill-friendly dump of the board's net-class design rules."""
    dr = read_design_rules(pcb_path)
    eff = dr['effective']
    if not dr['classes'] and not dr['constraints']:
        print("No net classes or Board Constraints found (no sibling .kicad_pro "
              "and no (net_class) in the PCB).")
        print(f"Falling back to JLCPCB fab floors for {dr['copper_layers'] or '?'}-"
              "layer board — route/DRC at these:")
        print(f"  working via {eff['working_via_diameter']}/{eff['working_via_drill']}  "
              f"clearance {eff['drc_clearance']}  hole-to-hole {eff['drc_hole_to_hole']}")
        return
    src = os.path.basename(dr['source']) if dr['source'] else '?'
    print(f"\nNet-class design rules (from {src}):")
    for name, c in sorted(dr['classes'].items()):
        fields = "  ".join(f"{k}={c[k]}" for k in
                           ('clearance', 'track_width', 'via_diameter', 'via_drill',
                            'diff_pair_gap', 'diff_pair_width') if k in c)
        print(f"  [{name}] {fields}")
    from tuning_profiles import read_tuning_profiles
    profiles, named = read_tuning_profiles(pcb_path)
    for _prio, name, prof in named:
        p = profiles.get(prof)
        if p is not None and p.layer_width_mm:
            sizes = {l: p.geometry(l, True) for l in p.layer_width_mm}
            print(f"  [{name}] follows KiCad's tuning profile '{prof}' "
                  f"({'pairs' if p.differential else 'single-ended'}): "
                  + ", ".join(f"{l} {w:g}" + (f" gap {g:g}" if g else '')
                              for l, (w, g) in sizes.items() if w)
                  + " mm. The routers draw its nets so: pass no --impedance for them")
    non_default = {n: c for n, c in dr['assignments'].items() if c != 'Default'}
    if non_default:
        print(f"  ({len(non_default)} net(s) assigned to non-default classes — "
              f"the routers honour their class clearance in the same call; omit "
              f"--track-width / --via-size and they keep their class width and via too)")

    # The DRC-enforced Board Constraints. Net-class track_width/via_diameter are
    # only drawing DEFAULTS; ONLY these min_* are DRC floors (#111/#115).
    if dr['constraints']:
        cons = "  ".join(f"{k}={v}" for k, v in dr['constraints'].items())
        print(f"\nBoard Constraints (DRC-enforced minima, {dr['copper_layers']}-layer): {cons}")
        _print_relaxing_dru_rules(pcb_path, dr['constraints'])
    _tier, _ovr = get_default_fab_tier()
    _tier_desc = f"{_tier}" + (f" + overrides({','.join(sorted(_ovr))})" if _ovr else "")
    print(f"Manufacturing floor (active fab tier: {_tier_desc}; Constraint or JLC fab "
          f"min, whichever is larger): "
          f"via {eff['working_via_diameter']}/{eff['working_via_drill']}  "
          f"clearance {eff['drc_clearance']}  hole-to-hole {eff['drc_hole_to_hole']}  "
          f"edge {eff['drc_edge_clearance']}  "
          f"track {eff['min_track_width']} (DRC track floor = board min_track_width)")
    # #603: name the constraint when it -- not the fab -- set the hole-to-hole
    # floor. The RUNBOOK tells the worker to route and grade from this line, and
    # a board minimum ABOVE the JLC figure is exactly the case where the two
    # disagreed: the printed 0.2 went into every command and check_drc graded at
    # the board's 0.25 anyway.
    if eff.get('working_via_from_drill'):
        print(f"  - working via {eff['working_via_diameter']}/{eff['working_via_drill']}: "
              f"the drill {eff['working_via_drill']} is the board's "
              f"min_through_hole_diameter (or the fab drill), so the diameter is that "
              f"drill plus a {eff['working_via_ring']} ring each side (the board's "
              f"min_via_annular_width, at least the ring of the fab tier's smallest "
              f"via), not the smaller via minimum (#1349).")
    _h2h_con = float((dr['constraints'] or {}).get('min_hole_to_hole') or 0.0)
    if _h2h_con > eff['fab']['hole_to_hole']:
        print(f"  - hole-to-hole {eff['drc_hole_to_hole']} comes from the BOARD's "
              f"min_hole_to_hole ({_h2h_con}), above the JLC fab min "
              f"{eff['fab']['hole_to_hole']}: it is DRC-enforced, so route AND grade "
              "at it (check_drc raises a lower --hole-to-hole-clearance to it anyway).")
    # Copper clearance is the one floor routing does NOT pin up to the board's
    # constraint -- min_clearance is an unreliable edit-floor (often 0, sometimes
    # stale-large). KiCad's DRC and check_drc (#1210) DO grade at it, so a run
    # below it lowers it in the output project and discloses that.
    _clr_con = float((dr['constraints'] or {}).get('min_clearance') or 0.0)
    if _clr_con > eff['drc_clearance']:
        print(f"  - clearance {eff['drc_clearance']} is the FAB floor; the board's "
              f"min_clearance ({_clr_con}) is NOT applied to routing (it is often an "
              "aspirational edit-floor -- #439), but KiCad's DRC enforces it on the "
              "board as it stands: a route below it lowers it in the output project and "
              "says so (#1210). Fine-pitch escapes route down to the fab floor.")
    # The router must honour these as DISTINCT rules (issue #125):
    print(f"  - via hole-to-hole {eff['drc_hole_to_hole']} = drill-to-drill minimum, "
          "net-INDEPENDENT (via/via and via/pad-drill, all nets incl. same-net); "
          f"pad-drill/pad-drill is the larger {eff['pad_hole_to_hole']} (JLC pad "
          "hole-to-hole, fixed by placement).")
    print(f"  - copper clearance {eff['drc_clearance']} = via/pad and via/via copper, "
          "between DIFFERENT nets. Same-net via-pad copper clearance is 0 "
          "(via-in-pad) where the fab allows it; hole-to-hole still applies.")
    # Advanced small via for fine-pitch escape (4+ layer). Standard via can't
    # dog-bone / via-in-pad sub-0.5mm BGA/QFN balls (issues #99/#122).
    if eff['fine_via_diameter'] < eff['fab']['via_diameter']:
        print(f"  - fine-pitch escape via {eff['fine_via_diameter']}/{eff['fine_via_drill']} "
              "(JLC advanced, small extra cost): use ONLY for sub-~0.5mm-pitch "
              "BGA/QFN escape (bga_fanout/qfn_fanout/route_diff for those parts); "
              "keep the standard via for general routing.")
    # Fab PHYSICAL track floor, distinct from the DRC track floor above. Surfaced
    # only when the fab can go thinner than the board's min_track_width — that gap
    # is where dense-board completion is won (the human originals route there).
    if eff['fab_track_width'] < eff['min_track_width']:
        print(f"  - fine-pitch signal track floor {eff['fab_track_width']} "
              f"({dr['copper_layers']}-layer fab min; the board's min_track_width is "
              f"{eff['min_track_width']}): on DENSE/congested boards route ordinary "
              "signals at this width (route.py --track-width), BELOW the board's own "
              "rule, like the human originals — thinner is more complete AND faster. "
              "Keep power nets on --power-nets and impedance nets at net-class width.")

    # Routing flags: track_width is a per-class MINIMUM (keep, for current/
    # impedance); clearance is the per-class default. But the VIA uses the small
    # working floor, NOT the net-class via_diameter (which is just a max-like
    # default) -- emitting the nominal everywhere is #115.
    d = dr['classes'].get('Default') or (next(iter(dr['classes'].values())) if dr['classes'] else {})
    flags = []
    if 'clearance' in d:   flags.append(f"--clearance {d['clearance']}")
    if 'track_width' in d: flags.append(f"--track-width {d['track_width']}")
    flags.append(f"--via-size {eff['working_via_diameter']}")
    flags.append(f"--via-drill {eff['working_via_drill']}")
    print("\nSUGGESTED route.py/qfn_fanout/bga_fanout/route_planes flags "
          "(Default class; small working via):\n  " + " ".join(flags))
    print("  Fine-pitch escape may drop --clearance toward the manufacturing floor "
          f"{eff['drc_clearance']} (never below); non-Default-class nets keep their own "
          f"class clearance in the same call.")
    if eff['fab_track_width'] < eff['min_track_width']:
        print(f"  On dense/congested boards, drop --track-width to the fab floor "
              f"{eff['fab_track_width']} for ordinary signals (keep --power-nets and "
              "impedance nets wide); thinner completes more nets and routes faster.")

    if 'diff_pair_gap' in d or 'diff_pair_width' in d:
        # resolved the way route_diff.py resolves them: a 0 is unset
        dp_w, dp_g = class_diff_pair_geometry(d)
        dp = []
        if 'diff_pair_width' in d and dp_w is not None: dp.append(f"--track-width {dp_w}")
        if 'diff_pair_gap' in d and dp_g is not None:   dp.append(f"--diff-pair-gap {dp_g}")
        print("SUGGESTED route_diff.py flags (Default class):\n  " + " ".join(dp))

    # Verification: DRC/connectivity at the manufacturability floor -- the rule
    # the human original passes -- NOT the inflated net-class clearance (#111).
    print(f"\nSUGGESTED check_drc.py flags (grade at the manufacturing floor):\n  "
          f"--clearance {eff['drc_clearance']} "
          f"--hole-to-hole-clearance {eff['drc_hole_to_hole']} "
          f"--board-edge-clearance {eff['drc_edge_clearance']}")


def net_islands(pcb, net_id):
    """The net's copper as ISLANDS, as the checker joins it
    (check_connected.check_net_connectivity): copper that touches on a layer
    both have. Its pours are left out: what they join is in pieces here.

    Returns a list of components, largest first; each component is a list of
    `(kind, obj, points)` where kind is 'seg' | 'via' | 'pad'.

    Lives HERE, not in a py_tools CLI, because two front-ends need it:
    `net_forensics` (which is where it was written) and `check_reachability`'s
    auto-widen, which has to find the nearest OTHER island of a net without
    rasterising the board. The reachability tool used to reach across and
    import `net_forensics._components` -- a sibling CLI's private name, from a
    directory `_path` does not put on `sys.path`, so the ImportError would have
    escaped as exit **1**, which in that tool is the CAGED geometry verdict.
    """
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind
    segs = [s for s in pcb.segments if s.net_id == net_id]
    vias = [v for v in pcb.vias if v.net_id == net_id]
    pads = [p for fp in pcb.footprints.values() for p in fp.pads if p.net_id == net_id]
    graph = check_net_connectivity(net_id, segs, vias, pads, [], return_graph=True, pcb_data=pcb).get('graph') or {}
    joined = UnionFind()
    for a, b in graph.get('edges') or ():
        joined.union(a, b)
    # (a track is there as its first end; a pad without copper, and one alone, by itself)
    at_via, at_pad = graph.get('via_index_repr') or {}, graph.get('pad_index_repr') or {}
    comps = defaultdict(list)
    for i, s in enumerate(segs):
        comps[joined.find(2 * i)].append(('seg', s, [(s.start_x, s.start_y), (s.end_x, s.end_y)]))
    for i, v in enumerate(vias):
        comps[joined.find(at_via[i]) if i in at_via else ('via', i)].append(('via', v, [(v.x, v.y)]))
    for i, p in enumerate(pads):
        comps[joined.find(at_pad[i]) if i in at_pad else ('pad', i)].append(('pad', p, [(p.global_x, p.global_y)]))
    return sorted(comps.values(), key=len, reverse=True)


def island_gap(comp_a, comp_b):
    """Closest approach between two islands: (mm, (x, y), (x, y)).

    The unclosed MST edge between them, which is the number a rip-set decision
    needs. `(None, None, None)` when either island has no points. One
    implementation because there were two, in the same file, one printing and
    one returning a dict, and they could drift.
    """
    best = (None, None, None)
    for _k, _o, ps in comp_a:
        for p1 in ps:
            for _k2, _o2, ps2 in comp_b:
                for p2 in ps2:
                    d = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                    if best[0] is None or d < best[0]:
                        best = (d, p1, p2)
    return best


def find_differential_pairs(pcb_data):
    """[(positive net, negative net)], sorted: the differential pairs of the
    board, as every step reads them (board_pairs.board_pairs says what tells
    a pair, and which couples of nets are none for all their names)."""
    from board_pairs import board_pairs
    return sorted((q.p, q.n) for q in board_pairs(pcb_data).pairs)


def _is_two_terminal_resonator_pair(pcb_data, name2net, pos_name, neg_name):
    """True if both nets land on a single crystal/oscillator footprint - a
    2-terminal resonator, not a real differential signal (issue #145).

    Identified as a footprint that BOTH nets connect to and that something calls
    a crystal (crystals_and_antennas.called_a_clock: a word, a frequency, a
    reference Y, but not an X alone, which is a terminal's as well), with a small
    pad count (<=4, allowing a case-ground crystal). A real diff pair never
    shares a single small crystal-like part."""
    from crystals_and_antennas import called_a_clock

    def refs_of(net_name):
        net = name2net.get(net_name)
        return {p.component_ref for p in net.pads if p.component_ref} if net else set()

    for ref in refs_of(pos_name) & refs_of(neg_name):
        fp = pcb_data.footprints.get(ref)
        if not fp or len(fp.pads) > 4:
            continue
        if called_a_clock(ref, fp):
            return True
    return False


def net_outer_pad_profile(pcb_data, net_name):
    """Per-outer-layer SMD pad counts + plated-TH count for a net (#562).

    An outer-layer flood of this net connects its same-layer SMD pads by
    fill contact (pour-direct, NO via each), and its plated-TH barrels on
    every layer. Planners should weigh this when choosing which net floods
    F.Cu/B.Cu: the net with the most SMD pads on a layer saves the most
    vias when poured there. Returns ({'F.Cu': n, 'B.Cu': n}, th_count).
    """
    from kicad_parser import pad_is_plated_through
    prof = {}
    th = 0
    net = next((n for n in pcb_data.nets.values() if n.name == net_name), None)
    for p in (net.pads if net else []):
        if pad_is_plated_through(p):
            th += 1
        elif not p.drill:
            for lay in ('F.Cu', 'B.Cu'):
                if lay in p.layers:
                    prof[lay] = prof.get(lay, 0) + 1
    return prof, th


def _fmt_outer_profile(pcb_data, net_name):
    prof, th = net_outer_pad_profile(pcb_data, net_name)
    parts = [f"{lay} {n} SMD" for lay, n in sorted(prof.items()) if n]
    if th:
        parts.append(f"TH {th}")
    return f"  ({', '.join(parts)})" if parts else ""


def power_net_order(item):
    """Sort key for a (net name, pad count) of `find_power_nets` (#1755):
    pad count descending, then a canonical ground (a plain `GND` / `VSS`
    leaf) ahead of AGND, PGND and the rest, then the name -- so a tie does
    not fall to the order the board file lists its nets in."""
    name, pads = item[0], item[1]
    leaf = name.upper().rsplit('/', 1)[-1]
    return (-pads, leaf not in ('GND', 'VSS'), name)


# Supply-name rules of `power_name_kind` (#1835), read on the net's LAST
# hierarchical path part only: a sheet path (`/VBUS_SWITCH/SET`) names a
# place, not the net.
#: Ground and supply stems, matched inside one alphanumeric chunk of the leaf,
#: so the compound spellings still read: AGND, GNDA, GNDPLL, CPVSS, AVDD,
#: DVDD, VDDQ, VDDIO, VCCINT, VCCAUX, MGTAVCC, INTVCC, VBATT.
_GND_STEMS = ('GND', 'VSS')
_RAIL_STEMS = ('VCC', 'VDD', 'VBUS', 'VBAT')
#: VIN is also inside ordinary words (DRIVING, MOVING, SAVING), so it reads
#: only at the start or the end of its chunk: VIN, VIN1, VINT, AVIN, 3V3VIN.
_EDGE_RAIL_STEMS = ('VIN',)
#: Plus-signed voltages read anywhere in the leaf: HDMI_+5V, BMS.+5V.
_SIGNED_RAILS = ('+3.3', '+5', '+12', '+1.8', '+2.5')
#: Rail-shaped WHOLE leaf: +5V, -12V, 5V, 3V3, 1V8, 12V0, 3.3V ...
_RAIL_LEAF_RE = re.compile(r'^[+-]?(\d+(\.\d+)?V\d*|\d+V\d+)$')
#: Words that make a supply-named net a signal ABOUT that supply: an enable,
#: a power-good, a sense or detect line, a feedback node, a flag, a bus line.
#: Matched as a whole token of the leaf (split on every non-alphanumeric and
#: on a lower-to-upper case step), or as what follows the stem inside its
#: chunk (VBUSDET, VBUSEN, VCCOEN). SEN takes no digit: SEN1_VCC is a
#: sensor's supply, VDDQ_SEN_+ a sense line.
_SIGNAL_WORD_RE = re.compile(
    r'(?:EN|ENA|ENABLE|NEN|PEN|PG|PGOOD|PGD|PWRGD|PWRGOOD|BAD|SENSE|SNS|DET'
    r'|DETECT|MON|ALERT|OK|CTRL|FLG|FLAG|FAULT|FB|OV|UV|DISCH|SEL|ON'
    r'|OFF|OVERRIDE|SCL|SDA|IRQ)\d*|SEN')
_CHUNK_RE = re.compile(r'[A-Za-z0-9]+')
#: Words inside a mixed-case chunk (GNDDetect -> GND, Detect). An all-caps
#: chunk is one word: SEN1 is not SEN, 1.
_CAMEL_RE = re.compile(r'[A-Z]+(?=[A-Z][a-z])|[A-Z]?[a-z]+|[A-Z]+|\d+')


def _signal_word(token):
    return bool(_SIGNAL_WORD_RE.fullmatch(token))


def _leaf_words(name):
    """(the alphanumeric chunks of NAME's last path part, upper-cased; the
    same with the words inside a mixed-case chunk)"""
    chunks = _CHUNK_RE.findall(name.rsplit('/', 1)[-1])
    words = {c.upper() for c in chunks}
    for c in chunks:
        if c != c.upper():
            words.update(p.upper() for p in _CAMEL_RE.findall(c))
    return [c.upper() for c in chunks], words


def names_a_signal(name):
    """True where NAME's last path part holds a signal word: an enable, a
    power-good, a sense line (_SIGNAL_WORD_RE)."""
    return any(_signal_word(w) for w in _leaf_words(name)[1])


#: The name KiCad makes of one of two pins that are measured against each other: Net-(U12-VIN+), Net-(U20A-VINA-), Net-(U3-INP). It says
#: what the pin is called and no more: of 22 such nets on 642 boards not one is a supply, of those called after a pin VIN every second is.
_MEASURED_PIN_RE = re.compile(r'Net-\(.+-(?:[+-]V?IN\w?|V?IN[A-H1-8]?_?[+-]|V?IN_?[PN])(?:-Pad\w+)?\)', re.I)


def power_name_kind(name):
    """'gnd', 'vcc' or None: what a net NAME alone says it is (#1835).

    Read on the last path part. Ground: a chunk holding GND or VSS. Rail: a
    chunk holding VCC, VDD, VBUS or VBAT, or starting or ending with VIN; a
    plus-signed voltage (`HDMI_+5V`); a rail-shaped whole leaf (`3V3`,
    `-12V`); or a name starting with `+`/`-` that holds a digit (#91). Either
    is refused when the leaf also holds a signal word (`VBUS_EN`,
    `VBAT_SENSE`, `PG_+3.3VA`, `GND_SCL`, `VBUSDET`): such a net is a line
    about a supply, not the supply. Matching is by chunk, never across the
    whole name, so `/DRIVING_LED` holds no VIN and `/VBUS_SWITCH/SET` is
    read as `SET`. A name made of a measuring input's pin
    (`Net-(U12-VIN+)`) says nothing."""
    if not name or _MEASURED_PIN_RE.fullmatch(name):
        return None
    up = name.rsplit('/', 1)[-1].upper()
    chunks, words = _leaf_words(name)
    if any(_signal_word(w) for w in words):
        return None

    def stem_in(chunk, stems, edge=False):
        for s in stems:
            i = chunk.find(s)
            if i < 0:
                continue
            if edge and not (i == 0 or i + len(s) == len(chunk)):
                continue
            rest = chunk[i + len(s):]
            # A signal word after the stem in the same chunk (VBUSDET).
            if rest and any(_signal_word(rest[k:]) for k in range(len(rest))
                            if len(rest) - k >= 2):
                return False
            return True
        return False

    if any(stem_in(c, _GND_STEMS) for c in chunks):
        return 'gnd'
    if (any(stem_in(c, _RAIL_STEMS) or stem_in(c, _EDGE_RAIL_STEMS, edge=True)
            for c in chunks)
            or any(v in up for v in _SIGNED_RAILS)
            or (name[0] in '+-' and any(ch.isdigit() for ch in name))
            or _RAIL_LEAF_RE.match(up)):
        return 'vcc'
    return None


def find_power_nets(pcb_data):
    """Find power and ground nets by name patterns and connection count.

    The name rule is `power_name_kind` (#1835). Returns (gnd_nets, vcc_nets,
    candidate_nets) - candidates are unmatched nets whose pad count rivals
    the detected power rails (issue #91: rails like '-12V', '/5V', '/3V3',
    and bare 'VDC' defeat prefix patterns; pad count catches them).
    """
    gnd_nets = []
    vcc_nets = []
    matched = set()

    for net in pcb_data.nets.values():
        if not net.name:
            continue
        pad_count = len(net.pads)
        kind = power_name_kind(net.name)
        if kind == 'gnd':
            gnd_nets.append((net.name, pad_count))
            matched.add(net.name)
        elif kind == 'vcc':
            vcc_nets.append((net.name, pad_count))
            matched.add(net.name)

    # Pad count descending; ties by name, never by board file order (#1755)
    gnd_nets.sort(key=power_net_order)
    vcc_nets.sort(key=power_net_order)

    # High pad-count nets the patterns missed: anything rivaling the known
    # POWER rails is probably a power net with an unconventional name (e.g.
    # VDC). Threshold from the largest vcc rail, not GND - GND's pad count
    # dwarfs everything and would hide real rails.
    vcc_counts = [c for _, c in vcc_nets]
    threshold = max(10, max(vcc_counts) // 2) if vcc_counts else 10
    candidates = sorted(
        ((net.name, len(net.pads)) for net in pcb_data.nets.values()
         if net.name and net.name not in matched
         and not net.name.lower().startswith('unconnected')
         and len(net.pads) >= threshold),
        key=power_net_order)[:8]

    return gnd_nets, vcc_nets, candidates


def power_pin_parts(net):
    """The parts with a `power_in` / `power_out` pin on NET. Two or more tell a
    supply no name pattern catches: one part's power pins are its own supply
    tap, an enable or a misdeclared connector pin."""
    return {p.component_ref for p in net.pads
            if p.pintype in ('power_in', 'power_out')}


#: From this many pads a net is asked whether its capacitors and what stands
#: beside them tell it a supply (NetSigns.supply); a smaller one whether a
#: supply's current runs through it (small_supplies).
SUPPLY_PADS = 6

#: This many capacitors to a ground on one net tell a supply by themselves.
SUPPLY_CAPS = 4

#: What KiCad types a pin that drives or reads a signal.
_SIGNAL_PINTYPES = frozenset(('input', 'output', 'bidirectional', 'tri_state',
                              'open_collector', 'open_emitter'))

#: A reference pin's function: VREF, VREFDQ, REFOUT, DRAM_VREF, AREF.
_REF_FN = re.compile(r'(?:^|[^A-Z])[AV]*REF')


#: A ground pin's function: GND, AGND, VSS, AVSS, VSSQ, PGND2, EPAD_GND.
_GND_FN = re.compile(r'(?:^|[^A-Z])[A-Z]{0,2}(?:GND|VSS)')


def copper_pads(pads):
    """PADS without the unplated holes, which have no copper."""
    return [p for p in pads if p.pad_type != 'np_thru_hole']


def board_grounds(pcb_data):
    """{net name: why} of the board's grounds: every net NAMED one
    (power_name_kind). Where no net of two pads or more is -- a battery's or a
    cell's minus, 'Earth', a name KiCad made of a connector's pin -- the parts
    tell: the net the ground pins of the most parts stand on, by the function
    each part of more than two pads gives its pins, two parts at least."""
    from kicad_parser import non_aperture_pads
    named = {n.name: 'its name reads as ground' for n in pcb_data.nets.values()
             if n.name and power_name_kind(n.name) == 'gnd'}
    if any(len(n.pads) > 1 and not n.name.startswith('unconnected-')
           for n in pcb_data.nets.values() if n.name in named):
        return named
    parts = {}
    for ref, fp in pcb_data.footprints.items():
        pads = copper_pads(non_aperture_pads(fp))
        if len(pads) > 2:
            for name in {p.net_name for p in pads if p.net_name
                         and _GND_FN.search((p.pinfunction or '').upper())}:
                parts.setdefault(name, set()).add(ref)
    pads_on = {n.name: len(n.pads) for n in pcb_data.nets.values()}
    told = [n for n, refs in parts.items()
            if len(refs) > 1 and not n.startswith('unconnected-')]
    if not told:
        return named
    best = min(told, key=lambda n: (-len(parts[n]), -pads_on.get(n, 0), n))
    return {best: f"no net is named a ground, and the ground pins of "
                  f"{len(parts[best])} parts stand on it"}


class NetSigns:
    """What PCB_DATA's parts say of the nets they stand on: the capacitors to
    a ground (`caps`, {net: how many}), the nets on the far side of the
    resistors (`resistors`) and of the inductors and ferrite beads (`coils`),
    and the parts of more than two pads (`chips`). `net_roles` sets `feeds`,
    {net: why} of the supplies in series in front of another
    (small_supplies), and `unsure`, those that may be one or a signal."""

    def __init__(self, pcb_data):
        from kicad_parser import non_aperture_pads
        from small_supplies import passes_on
        self.grounds = board_grounds(pcb_data)
        self.caps, self.resistors, self.coils, self.chips = {}, {}, {}, set()
        self.sources, self.feeds, self.unsure, self.outputs, self.recorded, self.carried, self.lines = {}, {}, {}, {}, {}, set(), set()
        for ref, fp in pcb_data.footprints.items():
            pads = copper_pads(non_aperture_pads(fp))
            nets = {p.net_name for p in pads if p.net_name}
            if len(pads) > 2:
                self.chips.add(ref)
            if re.match(r'(L|FB)\d', ref):
                for a in nets:
                    self.coils.setdefault(a, set()).update(nets - {a})
            if len(pads) != 2 or len(nets) != 2:
                continue
            for a, b in (sorted(nets), sorted(nets, reverse=True)):
                if re.match(r'C\d', ref) and b in self.grounds and a not in self.grounds:
                    self.caps[a] = self.caps.get(a, 0) + 1
                # (no divider has one that a current is measured by)
                elif re.match(r'R\d', ref) and not passes_on(fp):
                    self.resistors.setdefault(a, set()).add(b)

    def reference(self, net):
        """Why NET is a reference, or None: a DIVIDER feeds it (a resistor to a
        ground and one to a net with a capacitor, no coil or bead on it, and
        no resistor to a third net: that one it would feed, as a supply its
        pull-ups), or half its pins on chips and more are reference pins by
        their FUNCTION. The net's own name is not asked. A file whose chips
        carry no pin functions leaves the divider alone to tell."""
        far = self.resistors.get(net.name, ())
        grounded = [n for n in far if n in self.grounds]
        fed = [n for n in far if n in self.caps]
        if (grounded and fed and len(grounded) + len(fed) == len(far)
                and net.name not in self.coils):
            return 'fed by a divider'
        fns = self.pin_functions(net)
        if fns and 2 * sum(bool(_REF_FN.search(f)) for f in fns) >= len(fns):
            return 'its chip pins are reference pins'
        return None

    def pin_functions(self, net):
        """The pin functions of NET's pads on chips, upper case, '' where the
        file has none; [] where it has none at all."""
        fns = [(p.pinfunction or '').upper() for p in net.pads
               if p.component_ref in self.chips]
        return fns if any(fns) else []

    def supply(self, net, pour_bar=None):
        """What tells NET a supply by its parts, or None: from SUPPLY_PADS pads
        on, a capacitor to a ground and one sign more -- a reset, a button or
        an enable has the capacitor too. POUR_BAR: from how many pads
        designers pour a supply of the board's stack (None: they do not)."""
        from power_paths import _is_supply_pad
        pads = copper_pads(net.pads)
        caps = self.caps.get(net.name, 0)
        if not caps or len(pads) < SUPPLY_PADS:
            return None
        chip = [p for p in pads if p.component_ref in self.chips]
        said = (f"{caps} capacitors to ground" if caps > 1
                else 'a capacitor to ground')
        if power_pin_parts(net) or any(_is_supply_pad(p.pinfunction, '')
                                       for p in chip):
            return said + ' and a supply pin'
        if caps >= SUPPLY_CAPS:
            return said
        if caps > 1 and not any((p.pintype or '').split('+')[0]
                                in _SIGNAL_PINTYPES for p in chip):
            return said + ' and no signal pin'
        if any(n not in self.grounds for n in self.coils.get(net.name, ())):
            return said + ' behind a coil or bead'
        # As many pads as a pour asks. Below ten, a reset with its button and
        # two connectors has as many: but it reaches a part by one pin, a
        # button by two.
        most = max(Counter(p.component_ref for p in chip).values(), default=0)
        if pour_bar and len(pads) >= pour_bar and (len(pads) >= 10 or most >= 3):
            return said + f' and {len(pads)} pads'
        return None


def net_roles(pcb_data, signs=None, legs=None):
    """{net name: (role, why)}: WHAT EACH NET IS, the one answer every step
    asks -- the plan of a chain (autoroute.analyze), the step that pours the
    finished board's supplies (poured_supplies), the bus step and the via
    checks (power_net_evidence), and the last lines of a run. ROLE is
    'ground', 'supply' or 'reference'; a net that is none is left out.

    A ground, and a supply, by NAME (power_name_kind); on a board that names no
    net a ground, the one the parts' ground pins stand on (board_grounds). Of
    the other nets:

    - a REFERENCE by its parts (NetSigns.reference): it carries no current,
      and designers draw it as wide as a signal;
    - a SUPPLY by power pins on two parts (power_pin_parts), or by its parts
      (NetSigns.supply; a small one: small_supplies), but where its given name
      says that it is a signal (names_a_signal). A name KiCad makes of a pin,
      "Net-(U1-EN)", is not the net's own. A leg of a differential pair is
      none, whatever its pins say.

    SIGNS: NetSigns(PCB_DATA), where the caller has read them already. LEGS: the names of the legs of the differential pairs,
    where find_differential_pairs itself asks (it would ask this).

    A step asks this up to forty times, and it takes a quarter of a second on a large board: the answer is kept on PCB_DATA with
    what it was read from (`_roles_read_from`), and given again as long as that is the same; and the processes of a chain share it
    (kicad_parser.kept), for no track is in that."""
    from kicad_parser import kept
    legs = {n for pair in find_differential_pairs(pcb_data) for n in pair} if legs is None else set(legs)
    had, read = pcb_data.__dict__.get('_net_roles'), _roles_read_from(pcb_data, legs)
    if had is None or had[0] != read:
        def work():
            told = signs or NetSigns(pcb_data)
            return _net_roles(pcb_data, told, legs), vars(told)
        roles, told = kept(lambda: ('net_roles', read), work)
        # (what it was read from is taken afterwards: some of those asked keep their own answers on the parts)
        had = pcb_data.__dict__['_net_roles'] = _roles_read_from(pcb_data, legs), roles, told
    if signs is not None:
        vars(signs).update(had[2])
    return dict(had[1])


def _roles_read_from(pcb_data, legs):
    """What `net_roles` is read from, in one digest: the parts with their pads as they stand, the nets and the pads on them, the
    board's layers and size, the pairs' LEGS, the net classes of radio lines, and what is on record of its parts and nets. No
    track is in it"""
    import hashlib
    import pickle
    from crystals_and_antennas import rf_classes
    from protected_nets import read_circuit_for_pcb_data, read_power_analysis_for_pcb_data
    info = pcb_data.board_info
    return hashlib.blake2b(pickle.dumps((
        pcb_data.footprints, pcb_data.nets, pcb_data.pads_by_net, info.copper_layers, info.board_bounds, sorted(legs), rf_classes(pcb_data),
        read_circuit_for_pcb_data(pcb_data), read_power_analysis_for_pcb_data(pcb_data)), -1), digest_size=16).digest()


def _net_roles(pcb_data, signs, legs):
    from poured_supplies import pour_bar
    from small_supplies import small_supplies
    bar = pour_bar(len(pcb_data.board_info.copper_layers or ()))
    out = {}
    for net in pcb_data.nets.values():
        name = net.name
        if not name:
            continue
        if name in signs.grounds:
            out[name] = ('ground', signs.grounds[name])
            continue
        if power_name_kind(name) == 'vcc':
            out[name] = ('supply', 'its name reads as a supply rail')
            continue
        why = signs.reference(net)
        if why:
            out[name] = ('reference', why)
            continue
        if name in legs:
            continue
        parts = power_pin_parts(net)
        why = f"power pins on {len(parts)} parts" if len(parts) >= 2 else None
        if not why and (name.startswith('Net-(') or not names_a_signal(name)):
            why = signs.supply(net, bar)
        if why:
            out[name] = ('supply', why)
    small = small_supplies(pcb_data, signs, out, legs)
    out.update({n: ('supply', why) for n, why in small.items()})
    return out


def power_net_evidence(pcb_data, zones=None):
    """{net_id: why} for each net that is power or ground: the grounds and the
    supplies of `net_roles`, and a net the board draws a pour for. A
    disclosure input (#1743): it decides no width. ZONES stands in for
    `pcb_data.zones` when the caller's board does not hold its pours yet
    (the Planes tab's, before they are applied)."""
    from kicad_parser import pour_zones
    roles = net_roles(pcb_data)
    why = {}
    for nid, net in pcb_data.nets.items():
        role, text = roles.get(net.name, (None, None))
        if nid and role in ('ground', 'supply'):
            why[nid] = text
    for z in pour_zones(zones if zones is not None
                        else getattr(pcb_data, 'zones', None)):
        nid = getattr(z, 'net_id', 0)
        if nid and nid not in why and not getattr(z, 'in_footprint', False):
            why[nid] = 'the board pours it'
    return why


def find_high_connection_nets(pcb_data, top_n=10):
    """Find nets with the most connections (often power/ground)."""
    nets_by_count = []
    for net in pcb_data.nets.values():
        if net.name and not net.name.startswith('unconnected'):
            nets_by_count.append((net.name, len(net.pads)))

    nets_by_count.sort(key=lambda x: -x[1])
    return nets_by_count[:top_n]


def route_group_nets_args(groups, i, but=()) -> List[str]:
    """The `--nets` patterns route.py step `i` of `groups`
    (kicad_dru.scoped_route_groups) passes: a group a rule binds by its nets'
    own names (a literal names its net alone, #2125); the nets no rule binds
    as '*' less every bound net, so the step needs no list of hundreds. BUT:
    names a step before the groups' has (switch_nodes_first)."""
    g = groups[i]
    if g['bound']:
        return [n for n in g['names'] if n not in but]
    return ['*'] + ['!' + n for h in groups for n in h['names'] if h['bound'] or n in but]


def route_group_order(groups) -> List[int]:
    """The order the route.py steps of `groups` run in: each group a rule
    binds first (fewest nets first), then the nets no rule binds. The bound
    nets are the constrained ones -- a rule keeping comparator inputs 1 mm
    from fast lines typically comes with others keeping the inputs off
    layers -- and copper laid before them takes their only corridors. The
    plan checker's net-coverage rule (R14) counts the earlier claim for a
    net nothing pours."""
    return ([i for i, g in enumerate(groups) if g['bound']]
            + [i for i, g in enumerate(groups) if not g['bound']])


def route_group_steps(pcb_data, pcb_path=None) -> List[List[str]]:
    """Every route.py step's `--nets` patterns for a board whose .kicad_dru
    keeps groups of nets apart (kicad_dru.scoped_route_groups), in the order
    they run; [] when one step serves every net. The plan skill prints them
    (--route-groups) and autoroute routes each pass this way. Before the
    groups goes a step of the `switch_nodes_first`, where there are any."""
    from kicad_dru import scoped_route_groups
    groups = scoped_route_groups(pcb_data, pcb_path)
    first = switch_nodes_first(pcb_data, groups)
    return [step for step in (first, *(route_group_nets_args(groups, i, first) for i in route_group_order(groups))) if step]


def switch_nodes_first(pcb_data, groups) -> List[str]:
    """The switch nodes of converters that are not among the nets of the first
    of GROUPS to run. A step holds the short way of such a net before any other
    route (held_first), but only of the nets it routes itself: the steps before
    it took that way, and a converter's pulses went five times round. So these
    nets go in a step of their own, before the groups'."""
    if not groups:
        return []
    import converters
    late = {n for i in route_group_order(groups)[1:] for n in groups[i]['names']}
    return [n for n in dict.fromkeys(q['net'] for q in converters.nodes(pcb_data)) if n in late]


def print_route_groups(pcb_data, pcb_path) -> None:
    """--route-groups: the separate route.py steps a pairwise scoped
    clearance rule needs (kicad_dru.scoped_route_groups)."""
    import shlex
    from kicad_dru import scoped_route_groups
    groups = scoped_route_groups(pcb_data, pcb_path)
    if not groups:
        print("\nRoute groups: none -- no .kicad_dru clearance rule prices two groups of "
              "nets apart, so one route.py step serves every net")
        return
    print(f"\nRoute groups ({len(groups)}): a .kicad_dru clearance rule keeps some nets apart, "
          f"and a route.py call stamps each obstacle at the widest clearance ANY net it "
          f"routes needs against it -- one call routing them all walls in nets the rule "
          f"does not bind. Route each group in its own route.py step, in this order "
          f"(every other flag as the plan's route step):")
    first = switch_nodes_first(pcb_data, groups)
    if first:
        print(f"  1. {len(first)} net(s), the switch nodes of converters, whose short ways the groups after would take:")
        print(f"     --nets {' '.join(map(shlex.quote, first))}")
    for k, i in enumerate((i for i in route_group_order(groups) if route_group_nets_args(groups, i, first)), 2 if first else 1):
        g = groups[i]
        what = (f"bound by {', '.join(repr(r) for r in g['rules'])}" if g['bound']
                else "no scoped rule binds them")
        print(f"  {k}. {len(g['nets'])} net(s), {what}: e.g. {', '.join(g['names'][:6])}"
              + (' ...' if len(g['names']) > 6 else ''))
        print(f"     --nets {' '.join(shlex.quote(a) for a in route_group_nets_args(groups, i, first))}")
    print()


def main():
    parser = argparse.ArgumentParser(
        description='List and analyze nets in a KiCad PCB file',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('pcb', help='Input PCB file')
    parser.add_argument('--component', '-c', help='Component reference (e.g., U1)')
    parser.add_argument('--pads', action='store_true', help='Show pad-to-net assignments')
    parser.add_argument('--diff-pairs', '-d', action='store_true', help='Detect differential pairs')
    parser.add_argument('--power', '-p', action='store_true', help='Show power/ground nets')
    parser.add_argument('--design-rules', '-r', action='store_true',
                        help="Show net-class design rules (clearance/track/via/diff-pair) "
                             "from the .kicad_pro (or .kicad_pcb net_class) and the CLI "
                             "flags to pass them to the routing tools")
    parser.add_argument('--route-groups', '-g', action='store_true',
                        help="Show the groups of nets a pairwise .kicad_dru clearance rule "
                             "needs routed in SEPARATE route.py steps, each with the --nets "
                             "that step passes (kicad_dru.scoped_route_groups)")
    parser.add_argument('--top', '-t', type=int, default=10, help='Show top N most-connected nets (default: 10)')
    parser.add_argument('--pattern', help='Filter nets by glob pattern')

    add_fab_tier_args(parser)
    args = parser.parse_args()
    set_default_fab_tier(*fab_tier_from_args(args))

    # Design rules read from project metadata, not the parsed PCB object.
    if args.design_rules:
        print_design_rules(args.pcb)
        if not (args.component or args.diff_pairs or args.power):
            return

    pcb_data = parse_kicad_pcb(args.pcb)

    if args.route_groups:
        print_route_groups(pcb_data, args.pcb)
        if not (args.component or args.diff_pairs or args.power):
            return 0

    # If no specific analysis requested and no component, show help
    if not args.component and not args.diff_pairs and not args.power:
        # Default: show board summary and top connected nets
        print(f"\nBoard: {args.pcb}")
        print(f"Total nets: {len(pcb_data.nets)}")
        print(f"Total components: {len(pcb_data.footprints)}")
        print(f"\nTop {args.top} most-connected nets:")
        for name, count in find_high_connection_nets(pcb_data, args.top):
            print(f"  {name}: {count} pads")
        print(f"\nUse --component/-c to list nets on a component")
        print(f"Use --diff-pairs/-d to detect differential pairs")
        print(f"Use --power/-p to show power/ground nets")
        return 0

    # Differential pair detection
    if args.diff_pairs:
        pairs = find_differential_pairs(pcb_data)
        print(f"\nDifferential Pairs ({len(pairs)} found):")
        if pairs:
            from fast_nets import link_of_nets
            ids = {net.name: i for i, net in pcb_data.nets.items()}
            links = [link_of_nets(pcb_data, [ids[p], ids[n]]) for p, n in pairs]
            for (p, n), link in zip(pairs, links):
                print(f"  {p}  /  {n}" + (f"    fast: {link}" if link else ''))
            if any(links):
                print("  ('fast' by the names of their nets, pins and connectors: "
                      "match_lengths.py draws the two\n  lines of such a pair "
                      "equally long at the end; a datasheet's own tolerance goes "
                      "first,\n  recorded by the skill find-high-speed-nets)")
        else:
            print("  None detected")
        from board_pairs import board_pairs
        from net_queries import kicad_only_pairs, near_miss_diff_pairs, near_miss_text
        both = board_pairs(pcb_data)
        others = [q for q in both.pairs if q.why != 'their names']
        if others:
            print(f"\nOf these, told by more than their names ({len(others)}):")
            its = {(m['p'], m['n']): near_miss_text(m) for m in near_miss_diff_pairs(pcb_data)}
            for q in sorted(others):
                print(f"  {its.get((q.p, q.n)) or f'{q.p} and {q.n}: {q.why}'}")
        if both.none:
            print(f"\nNamed as a pair, but none: each is routed as a single line ({len(both.none)}):")
            for q in sorted(both.none):
                print(f"  {q.p}  /  {q.n}: {q.why}")
        only = kicad_only_pairs(pcb_data)
        if only:
            print(f"\nKiCad's own router pairs these by their names, route_diff.py does not ({len(only)}):")
            # (no line ends between the two of a pair)
            print(textwrap.fill(', '.join(f"{p}\0/\0{n.rsplit('/', 1)[-1]}" for p, n in only), 110, break_on_hyphens=False,
                                initial_indent='  ', subsequent_indent='  ').replace('\0', ' '))
        print()

    # Power net detection
    if args.power:
        gnd_nets, vcc_nets, candidates = find_power_nets(pcb_data)
        print(f"\nGround Nets ({len(gnd_nets)} found):")
        for name, count in gnd_nets:
            print(f"  {name}: {count} pads{_fmt_outer_profile(pcb_data, name)}")
        print(f"\nPower Nets ({len(vcc_nets)} found):")
        for name, count in vcc_nets:
            print(f"  {name}: {count} pads{_fmt_outer_profile(pcb_data, name)}")
        if candidates:
            print(f"\nHigh pad-count nets NOT matched by power patterns "
                  f"(possible power rails - verify):")
            for name, count in candidates:
                print(f"  {name}: {count} pads{_fmt_outer_profile(pcb_data, name)}")
        print("\nOuter-layer flood hint: SMD counts above are pads an F.Cu/B.Cu "
              "pour of that net would reach by fill contact (no via each); "
              "TH barrels connect on every layer. When picking the net to "
              "flood an outer layer, prefer the one with the most SMD pads "
              "on that layer.")
        print()

    # Component-specific listing
    if args.component:
        # Auto-detect BGA component if 'auto' specified
        if args.component.lower() == 'auto':
            bga_components = find_components_by_type(pcb_data, 'BGA')
            if bga_components:
                args.component = bga_components[0].reference
                print(f"Auto-detected BGA component: {args.component}")
            else:
                print("Error: No BGA components found. Please specify --component")
                print(f"Available: {list(pcb_data.footprints.keys())[:20]}...")
                return 1

        if args.component not in pcb_data.footprints:
            print(f"Error: Component {args.component} not found")
            print(f"Available: {sorted(pcb_data.footprints.keys())}")
            return 1

        footprint = pcb_data.footprints[args.component]

        if args.pads:
            # Show pad-to-net assignments
            print(f"\nPads on {args.component} ({len(footprint.pads)} pads):\n")
            pads_sorted = sorted(footprint.pads, key=lambda p: (
                # Sort by pad number (handle alphanumeric like A1, B2)
                ''.join(c for c in p.pad_number if c.isalpha()),
                int(''.join(c for c in p.pad_number if c.isdigit()) or '0')
            ))
            for pad in pads_sorted:
                net_name = pad.net_name if pad.net_name else "(no net)"
                if args.pattern and not fnmatchcase(net_name, args.pattern):
                    continue
                print(f"  {pad.pad_number}: {net_name}")
        else:
            # Collect unique net names
            nets = set()
            for pad in footprint.pads:
                if pad.net_name and pad.net_id > 0:
                    if args.pattern and not fnmatchcase(pad.net_name, args.pattern):
                        continue
                    nets.add(pad.net_name)

            # Print sorted
            print(f"\nNets on {args.component} ({len(nets)} total):\n")
            for net in sorted(nets):
                print(f"  {net}")

    return 0


if __name__ == '__main__':
    from console_encoding import enable_utf8_console
    enable_utf8_console()  # cp1252-safe non-ASCII prints (issue #152)
    exit(main())
