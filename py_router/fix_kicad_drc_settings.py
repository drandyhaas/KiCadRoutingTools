#!/usr/bin/env python3
"""Make a routed board's KiCad DRC settings consistent with the clearances and
sizes it was actually routed to, so an interactive DRC in KiCad shows only the
relevant (routing) errors instead of stock-default noise (issue #160).

KiCad stores DRC *design rules* and *violation severities* in the PROJECT file
(``.kicad_pro``), NOT in the board (``.kicad_pcb``). A freshly written board gets
a project with KiCad's stock defaults, which produce noise in two ways:

  1. Constraint floors stricter than the board was routed to -- e.g. the stock
     ``min_clearance`` 0.2 mm, ``min_via_diameter`` 0.45 mm, ``min_track_width``
     0.2 mm or ``min_hole_clearance`` 0.25 mm -- fire on every track/via/drill
     the router placed below them (hundreds of spurious markers). They are not
     real problems at the manufacturing floor the board was routed to;
     ``check_drc.py`` never reports them.
  2. Placement / fabrication categories (courtyard overlaps, solder-mask bridges,
     footprint-library annular/mismatch) fire even though the router neither
     creates nor fixes them.

This script rewrites the sibling ``.kicad_pro`` so KiCad's enforced
**Board Setup -> Constraints / Net Classes** match the per-object minima the
board actually uses:

  * copper **clearance** -- TWO quantities, not one (#900). ``min_clearance``
    is an absolute floor and is capped at the smallest copper-pad clearance
    override (#530), because KiCad floors an override there; the routing
    steps' entry point ``fix_project_for_output`` (and its live-board twin)
    caps it at the smallest ``.kicad_dru`` layer rule as well (#498), which
    this module's own ``main()`` has never done. The Default net-class
    **clearance** carries the requirement the board was routed to and is
    capped by neither.
  * **hole-to-hole** clearance (``min_hole_to_hole``)
  * **hole/copper** clearance (``min_hole_clearance``)
  * **copper-to-edge** clearance (``min_copper_edge_clearance``)
  * **min track width / via diameter / via drill / annular ring** -- lowered to
    the smallest such object actually placed on the board
  * Default net-class **clearance** only. The class ``track_width`` /
    ``via_diameter`` / ``via_drill`` / ``diff_pair_*`` are DRAW DEFAULTS (KiCad
    loads them with SetOpt, never SetMin) and are NEVER written: lowering them
    to the board's smallest object was the #842 ratchet -- one 0.127 mm neck
    made the Default class 0.127 and every later run routed at it.
  * non-routing severities (courtyard shapes, solder-mask, footprint/library
    -> ignore; ``starved_thermal`` and ``courtyards_overlap`` -> warning)
    **only with ``--relax-severities``** (#856). A routing step never changes
    what the project counts as a violation unless asked; when it does, the
    previous values are kept under ``kicad_routing_tools.saved_severities``.

**Only loosen, never tighten.** Every constraint is set to ``min(current, target)``
-- it is only *lowered* toward the real fab floor, never raised. So this can
never introduce a NEW violation or silently strengthen a rule; it only stops
KiCad flagging copper the router legitimately placed. A constraint the user
already set looser than the routed floor is left as-is.

Targets come from the routing parameters when you pass them (``--clearance``,
``--hole-to-hole``, ``--edge-clearance``, ``--track-width``, ``--via-size``,
``--via-drill`` -- match what you gave ``route.py``); track/via/drill/annular also
fall back to the smallest object found on the board, and clearance falls back to
the project's Default net-class clearance.

With ``--enable-used-layers`` (OFF by default), it also (``enable_used_layers``)
adds any layer the board actually *uses* -- a footprint, graphic, pad, track, via
or zone draws on it -- but that is missing from the board's ``(layers)`` table,
back into that table in the ``.kicad_pcb``, so KiCad shows the layer as selectable
and stops flagging ``item_on_disabled_layer``. This is the one place the module
edits the ``.kicad_pcb`` (a format-preserving text insert), which is why it is
opt-in; everything else edits only the ``.kicad_pro``.

IMPORTANT: close the board in KiCad before running this. KiCad keeps the project
in memory and will overwrite an externally-edited ``.kicad_pro`` on save/close.

Usage:
    python3 fix_kicad_drc_settings.py board.kicad_pcb [options]
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import argparse
import json
import os
import re
import sys

# Severity categories treated as non-routing noise by default.
COURTYARD_CATS = ["courtyards_overlap", "malformed_courtyard",
                  "npth_inside_courtyard", "pth_inside_courtyard"]
MASK_CATS = ["solder_mask_bridge"]
# Footprint / library-geometry issues inherited from the source board's
# footprints (annular rings, pad/footprint library mismatches). The router does
# not create or fix these, so they are pure noise when reviewing a routed board
# -- on the stress boards they dominate the report (e.g. 199 annular_width + 149
# lib_footprint markers on orangecrab). Ignored by default; --keep-footprint
# restores them.
FOOTPRINT_CATS = ["annular_width", "lib_footprint_issues", "lib_footprint_mismatch"]
# Thermal-relief spoke shortfalls (a zone connects a pad with fewer spokes than
# the zone's min). It is a real-but-minor fab detail, not a routing short, so
# demote it from error to a WARNING (still visible, not blocking) rather than
# hiding it. --keep-thermal leaves it an error.
WARNING_CATS = ["starved_thermal"]

# Severity rank for "only loosen" comparisons (higher = stricter).
_SEV_RANK = {"error": 2, "warning": 1, "ignore": 0}

# The change strings the most recent fix_project_for_output wrote. Kept for a
# run summary to publish; nothing reads it today (no JSON_SUMMARY carries a
# project_writes key).
LAST_PROJECT_WRITES = []

# What a routing engine's in-run floor sync (apply_routed_floors) wrote into a
# project, by the project's absolute path, until that output's
# fix_project_for_output takes it into its PROJECT_WRITES_JSON line (#2105):
# by then the project already holds those values, so the writeback itself
# sees nothing to change and the line used to omit them. It holds ONE
# project at most: a sync recording another project drops the rest, so a
# process running many steps (a GUI session, a library caller that never
# calls the writeback) never accumulates entries nobody reads.
_INRUN_PROJECT_WRITES = {}

# Net-class fields a writeback may lower, for EVERY class including Default.
# KiCad enforces exactly ONE net-class field as a DRC minimum: ``clearance``
# (drc_engine.cpp loads it with SetMin). ``track_width`` / ``via_diameter`` /
# ``via_drill`` / ``diff_pair_width`` / ``diff_pair_gap`` are loaded with SetOpt:
# they are the size KiCad DRAWS a new object at, the designer's intent, never a
# floor. Lowering them prevents no violation and destroys the spec. Measured
# twice: a QFN fanout laying 0.15mm escape stubs rewrote USB_FS_DIFF's
# track_width from 0.8 to 0.15 (HW-TB-PCB13); and #842 -- one terminal segment
# necked to the 0.127 fab floor lowered the DEFAULT class's track_width to
# 0.127, the next run read the Default class back as "the board's own width",
# and every track on the board came out at 0.127 from then on. Nothing ever
# raised it again. The Default class used to be exempt from this set on the
# theory that it "is the writeback's own floor record"; the floor record is
# ``rules.min_*``, and a draw default is not a floor.
_NETCLASS_WRITABLE_FIELDS = frozenset({"clearance"})
_NONDEFAULT_CLAMP_FIELDS = _NETCLASS_WRITABLE_FIELDS  # historical name, same set

# The KiCad rule names `compute_targets` may emit (#900). The project writeback
# loops over `targets` and used to write EVERY key straight into
# `board.design_settings.rules`, so the moment the dict carries anything that is
# not a rule -- `class_clearance` -- it lands in the shipped project as a rule
# KiCad has never heard of, invisibly: `list_nets.read_design_rules` reads a
# fixed field tuple, `FAB_FLOOR_KEYS` is another, and no test enumerates the
# rules key set. An ALLOW-list rather than a skip-list, because that is what
# makes the next non-rule key inert BY CONSTRUCTION instead of by someone
# remembering -- and it is the shape `apply_targets_to_board` already has by
# accident (it looks each key up in its rule->attribute map and skips a miss).
# The cost is the other direction: a newly added rule must be registered here
# or it is silently not written. `tests/test_900_class_clearance_not_capped.py`
# re-derives this set from `compute_targets` -- BY SOURCE, walking every
# `targets["..."] =` assignment, not only the keys one call happens to emit. An
# earlier draft derived it from a single CALL, which is blind to any key gated
# on a `minima` entry that call does not supply -- the shape
# `min_via_annular_width` already has. (That draft's call did pass that
# particular entry; the point is that the next key of the same shape would have
# depended on somebody remembering to.)
_RULE_KEYS = frozenset({
    "min_clearance", "min_hole_clearance", "min_hole_to_hole",
    "min_copper_edge_clearance", "min_track_width", "min_connection",
    "min_via_diameter", "min_through_hole_diameter", "min_via_drill",
    "min_via_annular_width",
})


def _class_clearance(targets):
    """The NET-CLASS clearance from a ``compute_targets`` result (mm or None).

    The routed value, never the capped rule floor. ``rules.min_clearance`` is
    capped at the smallest pad clearance override (#530) and at the smallest
    ``.kicad_dru`` layer rule (#498) because KiCad floors those there; the net
    classes carry the requirement the board was actually routed to and must not
    inherit either cap (#900).

    Falls back to ``min_clearance`` so a hand-built target dict still works --
    ``gui_utils.update_live_drc_floors`` and the GUI fanout tab both call
    ``clamp_nondefault_netclasses_on_board`` with ``{'min_clearance': ceiling}``,
    which is already the uncapped value they mean.
    """
    t = targets or {}
    return t.get("class_clearance", t.get("min_clearance"))

# A complete KiCad "Default" net class. KiCad only honours a net class it
# considers well-formed; a sparse {name, clearance, ...} stub is silently
# dropped and the board falls back to the stock 0.2 mm default (issue #160
# v9 demo): every key KiCad writes is here (10.0.0 drops a class without
# tuning_profile). Used only when the project has NO Default class (a bare/stub
# project); a real KiCad-written project already has a complete one we just edit.
_DEFAULT_NETCLASS = {
    "bus_width": 12, "clearance": 0.2, "diff_pair_gap": 0.25,
    "diff_pair_via_gap": 0.25, "diff_pair_width": 0.2, "line_style": 0,
    "microvia_diameter": 0.3, "microvia_drill": 0.2, "name": "Default",
    "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647,
    "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": 0.2,
    "tuning_profile": "", "via_diameter": 0.6, "via_drill": 0.3, "wire_width": 6,
}


def live_min_clearance(board):
    """#2244: the live ``m_MinClearance`` in mm -- the rule
    ``DesignRules.from_pcbnew`` floors pad/class overrides at, so the
    ``override_floor`` every live writer hands :func:`compute_targets`.
    None when it cannot be read or is not positive."""
    try:
        v = board.GetDesignSettings().m_MinClearance / 1e6
    except Exception:                                           # noqa: BLE001
        return None
    return float(v) if v > 0 else None


def _routed_min_clearance(input_pcb, proj):
    """#2244: ``rules.min_clearance`` as the step that wrote ``proj`` read it
    -- its INPUT's project, the one its rule resolver loaded (a routing
    engine's in-run floor sync may already have lowered the output's copy) --
    or ``proj``'s own when the input has none. None when undeclared."""
    src = proj
    if input_pcb:
        try:
            ip = find_project(input_pcb)
            if os.path.isfile(ip):
                with open(ip, encoding="utf-8") as f:
                    src = json.load(f)
        except (OSError, ValueError):
            src = proj
    v = (((src or {}).get("board") or {}).get("design_settings") or {}) \
        .get("rules", {}).get("min_clearance")
    return float(v) if isinstance(v, (int, float)) and v > 0 else None


def find_project(path: str) -> str:
    """Return the .kicad_pro path for a .kicad_pcb / .kicad_pro / base path."""
    base, ext = os.path.splitext(path)
    pro = path if ext == ".kicad_pro" else base + ".kicad_pro"
    return pro


# Canonical KiCad file-format layer ids (stable across KiCad 6-9). The id and
# type are needed to write a well-formed (layers) table entry. Copper layers are
# 'signal'; technical/user layers are 'user'. Returns None for a name we don't
# have a canonical id for (User.10+, exotic layers) so we skip rather than guess.
_TECH_LAYER_IDS = {
    'F.Mask': 1, 'B.Mask': 3, 'F.SilkS': 5, 'B.SilkS': 7,
    'F.Adhes': 9, 'B.Adhes': 11, 'F.Paste': 13, 'B.Paste': 15,
    'Dwgs.User': 17, 'Cmts.User': 19, 'Eco1.User': 21, 'Eco2.User': 23,
    'Edge.Cuts': 25, 'Margin': 27, 'B.CrtYd': 29, 'F.CrtYd': 31,
    'B.Fab': 33, 'F.Fab': 35,
}


def _canonical_layer(name: str):
    """(id, type) for a canonical KiCad layer name, or None if unknown."""
    if name == 'F.Cu':
        return (0, 'signal')
    if name == 'B.Cu':
        return (2, 'signal')
    m = re.fullmatch(r'In(\d+)\.Cu', name)        # In1.Cu=4, In2.Cu=6, ... In30.Cu=62
    if m:
        n = int(m.group(1))
        return (2 + 2 * n, 'signal') if 1 <= n <= 30 else None
    if name in _TECH_LAYER_IDS:
        return (_TECH_LAYER_IDS[name], 'user')
    m = re.fullmatch(r'User\.(\d+)', name)         # User.1=39, User.2=41, ... User.9=55
    if m:
        n = int(m.group(1))
        return (37 + 2 * n, 'user') if 1 <= n <= 9 else None
    return None


def enable_used_layers(pcb_path: str, verbose: bool = True):
    """Add any layer the board actually *uses* (a footprint, graphic, pad, track,
    via or zone draws on it) but that is missing from its ``(layers)`` table, so
    KiCad shows the layer as selectable and stops flagging ``item_on_disabled_layer``.

    This makes the layer **enabled / selectable** -- the layer SET in the
    ``.kicad_pcb`` ``(layers)`` table (KiCad's ``board.GetEnabledLayers()``). It
    does NOT touch layer **visibility** (which enabled layers are shown in the
    canvas) -- that is appearance state in the sibling ``.kicad_prl`` local-settings
    file, a separate concept this function deliberately leaves alone.

    CLI-ONLY AND OPT-IN. ``fix_project_for_output`` calls this only when its
    ``enable_layers`` flag is set -- the CLI ``--enable-used-layers`` option, which
    is OFF by default -- so by default it never runs and the ``.kicad_pcb`` is left
    untouched. It is opt-in because it mutates board structure (the layer table),
    not just DRC settings. The GUI plugin does NOT offer it at all: the GUI applies
    its DRC settings to a *live* pcbnew board the user is editing (via
    ``apply_targets_to_board``), and silently restructuring that board's
    enabled-layer set as a side effect of routing would be intrusive (the user
    manages layers in Board Setup). So the CLI/GUI asymmetry exists only when a CLI
    user explicitly opts in, and is intentional -- not a parity gap to close (see
    CLAUDE.md's parity rule).

    Format-preserving text edit of the ``.kicad_pcb`` (unlike the rest of this
    module, which only touches the ``.kicad_pro``). Returns the list of layer
    names added (empty if none / on any problem). Best-effort and conservative:
    a layer whose canonical id we don't know, or whose id would collide with an
    existing entry, is left alone."""
    try:
        with open(pcb_path, encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return []

    tbl = re.search(r'\(layers\b', text)
    if not tbl:
        return []
    start = tbl.start()
    depth, end = 0, start
    for i in range(start, len(text)):
        if text[i] == '(':
            depth += 1
        elif text[i] == ')':
            depth -= 1
            if depth == 0:
                end = i
                break
    block = text[start:end + 1]

    enabled = set(re.findall(r'\(\d+\s+"([^"]+)"', block))
    used_ids = {int(x) for x in re.findall(r'\((\d+)\s+"', block)}

    # Layer names referenced anywhere EXCEPT inside the (layers) table itself:
    # (layer "X") on graphics/text/zones, and (layers "A" "B" ...) on pads/vias.
    # Also drop the (setup (stackup ...)) block, whose (layer "dielectric N"...)
    # entries describe the physical stack, not the logical layer set.
    outside = text[:start] + text[end + 1:]
    stk = re.search(r'\(stackup\b', outside)
    if stk:
        d, k = 0, stk.start()
        for k in range(stk.start(), len(outside)):
            if outside[k] == '(':
                d += 1
            elif outside[k] == ')':
                d -= 1
                if d == 0:
                    break
        outside = outside[:stk.start()] + outside[k + 1:]
    from kicad_parser import layer_list_tokens  # quoted, or KiCad 6's bare pad lists
    refs = set(re.findall(r'\(layer\s+"([^"]+)"', outside))
    for grp in re.findall(r'\(layers\s+([^()]*)\)', outside):
        refs.update(layer_list_tokens(grp))

    indent_m = re.search(r'\n([ \t]+)\(\d+\s+"', block)
    indent = indent_m.group(1) if indent_m else '\t\t'

    additions = []
    for name in sorted(refs):
        if name in enabled or '*' in name or '&' in name or name == '':
            continue  # already enabled, or a wildcard/layer-set token (e.g. *.Cu, F&B.Cu)
        canon = _canonical_layer(name)
        if canon is None:
            if verbose:
                print(f"  layer enable: skipping {name!r} (no canonical id)")
            continue
        lid, ltype = canon
        if lid in used_ids:
            if verbose:
                print(f"  layer enable: skipping {name!r} (id {lid} already in use)")
            continue
        used_ids.add(lid)
        additions.append((lid, name, ltype))

    if not additions:
        return []

    additions.sort()
    new_entries = ''.join(f'\n{indent}({lid} "{name}" {ltype})'
                          for lid, name, ltype in additions)
    # Insert right after the last existing entry (before the block's closing paren).
    j = end - 1
    while j > start and text[j] in ' \t\r\n':
        j -= 1
    new_text = text[:j + 1] + new_entries + text[j + 1:]
    with open(pcb_path, 'w', encoding='utf-8') as f:
        f.write(new_text)
    if verbose:
        print(f"  layer enable: added {len(additions)} used layer(s) to {pcb_path}: "
              + ", ".join(n for _, n, _ in additions))
    return [n for _, n, _ in additions]


def project_copper_clearance(proj: dict):
    """The board's copper clearance: the Default netclass clearance, else
    rules.min_clearance. Returns None if neither is set (>0)."""
    for cls in proj.get("net_settings", {}).get("classes", []):
        if cls.get("name") == "Default" and cls.get("clearance"):
            return cls["clearance"]
    classes = proj.get("net_settings", {}).get("classes", [])
    if classes and classes[0].get("clearance"):
        return classes[0]["clearance"]
    mc = proj.get("board", {}).get("design_settings", {}).get("rules", {}).get("min_clearance")
    return mc if mc else None


def project_grading_clearance(proj: dict):
    """``(clearance, source)`` KiCad's DRC grades a Default-class pair at
    (#1210): the Default class, floored at Board Setup ``rules.min_clearance``
    -- KiCad's constraint resolution takes the larger, as
    ``design_rules.resolve`` does (measured against KiCad 10.0.0). A 0 is
    unset. ``source`` is 'Default net class' or 'board minimum clearance';
    ``(None, None)`` when neither is set.

    The GRADING reading only. :func:`project_copper_clearance` stays the class
    value: it is what an omitted ``--clearance`` routes at and what the
    writeback targets, and the writeback lowers ``min_clearance`` to the
    routed clearance, so a routed output grades the same either way.
    multichannel_mixer (class 0.2, min_clearance 0.3): kicad-cli reports 12
    clearance errors on the designer's own board; graded at the class alone,
    check_drc and board_score read clean."""
    mc = ((proj.get("board") or {}).get("design_settings") or {}) \
        .get("rules", {}).get("min_clearance")
    return grading_clearance(project_copper_clearance(proj), mc)


def grading_clearance(class_clearance, min_clearance):
    """``(clearance, source)``: the Default class clearance floored at Board
    Setup ``min_clearance``, KiCad's grading rule (#1210), from the two
    values however they were read. A missing or non-positive value is unset;
    ``(None, None)`` when both are. One rule for
    :func:`project_grading_clearance` and the placement graders'
    ``list_nets.board_grading_clearance`` (#1338)."""
    def _mm(v):
        return float(v) if isinstance(v, (int, float)) and v > 0 else None
    cls, mc = _mm(class_clearance), _mm(min_clearance)
    if mc is not None and (cls is None or mc > cls + 1e-9):
        return mc, "board minimum clearance"
    if cls is None:
        return None, None
    return cls, "Default net class"


def board_min_clearance_above(input_pcb, run_clearance):
    """``(declared, default_class)`` when the input board declares a Board
    Setup ``min_clearance`` above ``run_clearance`` (#1210), else None.

    KiCad grades the board at the declared value (see
    :func:`project_grading_clearance`); a run below it relaxes that rule, and
    the writeback then lowers ``min_clearance`` to what was routed. Read off
    the INPUT project, so in a chain only the step that relaxes it reports
    it. ``default_class`` (None when unset) lets the caller tell the board's
    own class from a lower clearance the run was asked for."""
    if not input_pcb or run_clearance is None:
        return None
    try:
        pro = find_project(input_pcb)
        with open(pro, encoding="utf-8") as f:
            proj = json.load(f)
    except (OSError, ValueError):
        return None
    mc = ((proj.get("board") or {}).get("design_settings") or {}) \
        .get("rules", {}).get("min_clearance")
    if not isinstance(mc, (int, float)) or mc <= 0 or run_clearance >= mc - 1e-9:
        return None
    from fab_tiers import project_default_class_clearance
    return float(mc), project_default_class_clearance(proj)


def project_edge_clearance(proj: dict):
    """The board's copper-to-Edge.Cuts constraint (Board Setup ->
    min_copper_edge_clearance). KiCad grades copper_edge_clearance from this
    value; the router and check_drc must honor it too (issue #338). Returns
    None if unset or 0."""
    ec = (proj.get("board", {}).get("design_settings", {}) or {}) \
        .get("rules", {}).get("min_copper_edge_clearance")
    return ec if ec else None


def read_project_mask_clearance(pcb_path: str) -> float:
    """The project's own solder_mask_to_copper_clearance (mm): what KiCad's solder_mask_bridge check keeps between a mask
    opening and other nets' copper. 0 where the project declares none"""
    try:
        with open(find_project(pcb_path), 'r', encoding='utf-8') as f:
            return float(json.load(f)['board']['design_settings']['rules']['solder_mask_to_copper_clearance'])
    except (OSError, ValueError, KeyError, TypeError):
        return 0.0


def read_silk_clearance(pcb_path: str) -> float:
    """The largest silk clearance (mm) a board asks for: its project's min_silk_clearance or a silk_clearance rule of its
    .kicad_dru. KiCad's solder-mask check looks as far as that round each opening. 0 where neither says"""
    from design_rules import parse_dru
    asked = [0.0]
    if not pcb_path:
        return 0.0                      # (a live board that was never saved)
    try:
        with open(find_project(pcb_path), 'r', encoding='utf-8') as f:
            asked.append(float(json.load(f)['board']['design_settings']['rules']['min_silk_clearance']))
    except (OSError, ValueError, KeyError, TypeError):
        pass
    try:
        with open(os.path.splitext(pcb_path)[0] + '.kicad_dru', 'r', encoding='utf-8') as f:
            text = f.read()
        if 'silk_clearance' in text:
            asked += [float((r.constraints.get('silk_clearance') or {}).get('min') or 0.0) for r in parse_dru(text)[0]]
    except (OSError, ValueError):
        pass
    return max(asked)


def read_project_edge_clearance(pcb_path: str):
    """What a board asks between its edge and copper we lay
    (:func:`edge_asked_of_us`): min_copper_edge_clearance from its sibling
    .kicad_pro, or our own rule beside it, or 0.0 (missing project / unset value). Convenience wrapper used by the routing
    CLIs and check_drc so both route and grade at the same effective edge
    clearance (issue #338)."""
    declared = None
    try:
        pro = find_project(pcb_path)
        if os.path.isfile(pro):
            with open(pro) as f:
                declared = project_edge_clearance(json.load(f))
    except Exception:
        pass
    return edge_asked_of_us(pcb_path, declared) or 0.0


def web_min_connection(cfg: dict):
    """The min-copper-web width (mm) a board should be graded at (#406), from
    its .kicad_pro: an author-set `min_connection` is a real design rule and
    wins; otherwise the project's `min_track_width` (the post-route ledger
    floors it at the smallest object on the board, so the graded condition is
    "a copper web narrower than the narrowest intentional track"). None when
    neither is recorded -- connection_width is then NOT graded (KiCad's
    default min_connection is 0 = checker off), and the caller reports None
    rather than a fake clean 0. kicad_drc_compare stages KiCad's grade from
    this; check_weird and the repair passes read it through
    connection_width_floor (#1187)."""
    try:
        rules = cfg.get("board", {}).get("design_settings", {}).get("rules", {})
        for key in ("min_connection", "min_track_width"):
            try:
                v = float(rules.get(key))
            except (TypeError, ValueError):
                continue
            if v > 0:
                return v
    except AttributeError:
        pass
    return None


def connection_width_floor(pcb_data, track_width=None, *,
                           shipped=False) -> float:
    """THE narrow-pad-joint floor (#1187), for detection (check_weird) and
    repair (the terminal-web firming, the strict removal model) alike.

    The board's declared rules decide it, through :func:`web_min_connection`
    -- the same call kicad_drc_compare stages KiCad's connection_width grade
    from -- so copper on other nets never moves the grade of a finished board.
    It used to be the thinnest track now on the board: re-routing
    complex_hierarchy's one 0.2032 mm rescue at 0.4 mm flipped two unrelated
    pad joints to narrow-pad-joint while the project, and KiCad's grade, still
    said 0.2032. The declared rules are the sibling .kicad_pro, or on the GUI
    ``pcb_data.live_rules_provider`` (the live board's design settings, read
    now): mid-plan the file beside the live board is still the original, and
    the floors the plan lowered live in pcbnew's memory.

    ``shipped=True`` is a REPAIR pass's question, asked mid-run: the floor the
    board will be graded at once the writeback has run. The writeback lowers
    min_track_width (and an enabled min_connection) to the run's track width
    and to the thinnest track on the board, because KiCad grades connection
    width at ONE board-wide floor and that floor must admit every track. So
    the shipped floor is the declared one lowered to ``track_width`` and to
    the thinnest track. It only ever lowers: a thin track re-routed wider
    cannot raise it above the declared floor. A repair priced at the declared
    floor alone would skip this run's own thinner tracks (no floor-width web
    exists through them) and ship their sub-floor joints, which the lowered
    grade flags. Detection (``shipped=False``) reads the declared rules as
    they stand.

    With no project recording either rule (a project-less board, a synthetic
    PCBData) the floor is the thinnest track on the board, as #416 read it,
    then ``track_width``; 0.0 when there is nothing to read."""
    floor = None
    path = getattr(pcb_data, 'source_path', '') or ''
    provider = getattr(pcb_data, 'live_rules_provider', None)
    live = provider() if callable(provider) else None
    # The rules this reader has always taken from the live board: one that
    # declares only the edge clearance (which the fill model reads from the
    # same channel) still sends it to the file.
    live = {k: v for k, v in (live or {}).items()
            if k in ('min_track_width', 'min_connection',
                     'min_hole_clearance')} or None
    if live is not None:
        floor = web_min_connection(
            {'board': {'design_settings': {'rules': dict(live)}}})
    elif path:
        try:
            pro = find_project(path)
            if os.path.isfile(pro):
                with open(pro) as f:
                    floor = web_min_connection(json.load(f))
        except (OSError, ValueError):
            floor = None
    tw = float(track_width) if track_width and track_width > 0 else None
    widths = [s.width for s in getattr(pcb_data, 'segments', ())
              if not getattr(s, 'graphic', False) and s.width and s.width > 0]
    thinnest = min(widths) if widths else None
    if floor is not None and not shipped:
        return min(floor, tw) if tw else floor
    vals = [v for v in (floor, thinnest, tw) if v is not None]
    return min(vals) if vals else 0.0


def fab_edge_floor(pcb_path=None) -> float:
    """The fab-process copper-to-Edge.Cuts minimum (JLC routed-outline 0.20 mm)
    for the active fab tier -- the hard lower bound below which routed copper
    runs into the milled board edge. Independent of what the board declares: on a
    board whose min_copper_edge_clearance is below this (or 0) what we lay is
    routed and graded at this (#441), in KiCad by a rule of its own beside the
    board (:func:`write_edge_rule`). Copper-to-edge is a hard fab defect, so
    -- unlike the aspirational copper netclasses (#439), which clamp DOWN -- the
    edge floor is only ever raised, never relaxed below the fab minimum. Returns
    0.0 only if the active fab tier explicitly sets board_edge to 0 (a custom
    tier that genuinely allows edge copper -- via ``--fab-overrides board_edge=0``,
    the way to disable the pin for a board with intentional edge copper)."""
    try:
        from fab_tiers import fab_floor_min
        ncu = 2
        if pcb_path:
            try:
                from list_nets import copper_layer_count
                ncu = copper_layer_count(pcb_path) or 2
            except Exception:
                pass
        return float(fab_floor_min(ncu).get('board_edge') or 0.0)
    except Exception:
        # fab_tiers is the single source of the copper-to-edge floor; if it cannot
        # be imported (broken install) degrade to no pin rather than duplicate the
        # magic value here.
        return 0.0


def effective_board_edge_clearance(pcb_path: str, cli_value: float,
                                   fab_floor: bool = True) -> float:
    """The copper-to-Edge.Cuts clearance a route/grade step must honor.

    An EXPLICIT ``--board-edge-clearance`` (cli_value > 0) OVERRIDES the board's
    own min_copper_edge_clearance -- a CLI value should be able to relax an
    aspirational board rule the way every other routing param does (a 0.5-declaring
    board routed at --board-edge-clearance 0.2, parity with the GUI's override +
    Obey-DRC-off path), floored ONLY at the fab copper-to-edge minimum. When
    OMITTED, the board's own rule is used (issue #338, KiCad enforces it). Either
    way what we lay is held to the fab floor at least (#441) unless ``fab_floor`` is False, so a
    board declaring a sub-fab (or 0) edge rule is never routed/graded with copper
    against the milled edge (80/184 corpus boards declare < 0.20 mm)."""
    if cli_value and cli_value > 0:
        base = cli_value
    else:
        base = read_project_edge_clearance(pcb_path)
    # A run that writes no project ships the board graded at the rule it
    # declares, else KiCad's factory value: its copper meets that rule.
    base = max(base, _graded_edge_clearance(pcb_path))
    return max(base, fab_edge_floor(pcb_path)) if fab_floor else base


def _declared_edge_rule(pcb_path: str):
    """What the board asks of copper we lay from its edge
    (:func:`edge_asked_of_us`): the project's
    ``rules.min_copper_edge_clearance`` as declared: a
    float (0.0 for a declared 0, "no check"), or None when the project
    leaves it out or there is no project; or our own rule beside the board."""
    return edge_asked_of_us(pcb_path, _project_edge_rule(pcb_path))


def _project_edge_rule(pcb_path: str):
    pro = find_project(pcb_path)
    if not os.path.isfile(pro):
        return None
    with open(pro) as f:
        rules = ((json.load(f).get('board') or {}).get('design_settings')
                 or {}).get('rules') or {}
    if 'min_copper_edge_clearance' not in rules:
        return None
    v = rules.get('min_copper_edge_clearance')
    return float(v) if isinstance(v, (int, float)) and v > 0 else 0.0


def _graded_edge_clearance(pcb_path: str) -> float:
    """What KiCad grades the INPUT board's copper-to-edge at, when the run
    must route to it (fab_tiers.routes_to_graded_rules: --no-fix-drc-settings
    writes no project, --escalation off promised the input's rules): the
    project's declared rule, else (left out, or no project) KiCad's factory
    value (fab_tiers.KICAD_FACTORY_RULES, #1287). 0.0 otherwise (the writeback
    records the routed floor) or when the project declares the rule 0 (no
    check)."""
    try:
        import fab_tiers
        if not fab_tiers.routes_to_graded_rules():
            return 0.0
        declared = _declared_edge_rule(pcb_path)
        if declared is not None:
            return declared
        return float(fab_tiers.KICAD_FACTORY_RULES.get('min_copper_edge_clearance') or 0.0)
    except Exception:                                          # noqa: BLE001
        return 0.0


def edge_clearance_source(pcb_path: str) -> str:
    """Where the copper-to-edge value that
    :func:`effective_board_edge_clearance` raised the run to comes from, for
    the console line that announces it: KiCad's factory value when the run
    routes to the graded rules (fab_tiers.routes_to_graded_rules) and the
    project declares no rule, else the project's rule."""
    try:
        import fab_tiers
        if (fab_tiers.routes_to_graded_rules()
                and _declared_edge_rule(pcb_path) is None):
            return ("KiCad's factory min_copper_edge_clearance: the project "
                    "declares none")
    except Exception:                                          # noqa: BLE001
        pass
    return "project min_copper_edge_clearance"


# Rules that describe what the FAB can make, as opposed to how the board is
# graded. Lowering a clearance is a grading decision with a measured rationale
# (stock netclass clearances are aspirational, and keeping them manufactures
# phantom violations on correctly-routed copper). Lowering one of these is a
# different claim: that the board can be manufactured at the new number.
_FLOOR_EPS = 1e-9

FAB_FLOOR_KEYS = (
    ("min_track_width", "track width"),
    ("min_via_diameter", "via diameter"),
    ("min_via_annular_width", "via annular ring"),
    ("min_via_drill", "via drill"),
    ("min_through_hole_diameter", "hole diameter"),
    # Copper-to-hole. It belongs here and not with the aspirational netclass
    # clearances: it is a drill-REGISTRATION constraint, the same family as
    # annular ring above, and relaxing it is a claim about what the fab can
    # make. Measured on neo6502: a chain lowered it 0.25 -> 0.20 and the
    # disclosure said nothing, because this tuple did not list it, so
    # `relaxed: []` was a blind pass over three NPTH holes carrying copper at
    # 0.2126/0.2263/0.2263 mm.
    #
    # NOTE it is DECLARATION-only: scan_board_minima measures object sizes and
    # no pairwise geometry, so no measured counterpart exists for this key.
    # `_fab_floor_disclosure` (declared-vs-declared) covers it; consumers that
    # compare against a measured board minimum cannot, and must say so rather
    # than skip it in silence -- see check_complete's `unmeasured` list.
    ("min_hole_clearance", "copper-to-hole clearance"),
)

#: Subset of :data:`FAB_FLOOR_KEYS` that :func:`scan_board_minima` can actually
#: measure off the copper. Anything outside this set can be compared between two
#: DECLARATIONS but never against the board itself.
FAB_FLOOR_KEYS_MEASURABLE = frozenset({
    "min_track_width", "min_via_diameter", "min_via_annular_width",
    "min_via_drill", "min_through_hole_diameter",
})

#: Rules this repo writes into ``design_settings.rules`` that are NOT KiCad
#: rules. KiCad's own project save keeps an unknown key only when it was in the
#: file when the board was loaded (probed, KiCad 10.0.0), so one written after
#: load -- by a GUI step, or by the plan executor's writeback -- is gone after
#: the user's save. Each is mirrored into the records (``kicad_routing_tools.
#: repo_rules``, the copy that survives, tool_records) and read through
#: :func:`_effective_rules`.
REPO_RULE_KEYS = ("min_via_drill",)
REPO_RULES_KEY = "repo_rules"


def _effective_rules(proj: dict) -> dict:
    """``design_settings.rules`` with each repo-private rule
    (:data:`REPO_RULE_KEYS`) taken from the records when the rules lack it --
    the lower of the two when both carry it, since every writer of these
    floors only lowers them."""
    rules = dict((((proj or {}).get("board") or {}).get("design_settings")
                  or {}).get("rules") or {})
    rec = (((proj or {}).get("kicad_routing_tools") or {})
           .get(REPO_RULES_KEY) or {})
    for k in REPO_RULE_KEYS:
        v = rec.get(k)
        if isinstance(v, (int, float)) and v > 0:
            cur = rules.get(k)
            rules[k] = (min(float(cur), float(v))
                        if isinstance(cur, (int, float)) else float(v))
    return rules


def declared_project_rule(pcb_path: str, key: str):
    """The rule ``key`` the board at ``pcb_path`` declares (mm), read the way
    the writeback reads it: the project's rules, with the records' copy of a
    repo-private rule (:func:`_effective_rules`). None when absent."""
    try:
        import tool_records
        v = _effective_rules(tool_records.load_project(find_project(pcb_path))
                             ).get(key)
    except Exception:                                           # noqa: BLE001
        return None
    return float(v) if isinstance(v, (int, float)) else None


def seed_fab_floor_origin(proj: dict, rules_before: dict):
    """``(origin, seeded_now)`` for ``proj``'s ``fab_floor_origin`` record.

    The floors the board declared BEFORE this chain touched anything, seeded
    from ``rules_before`` when the project carries no origin yet and returned
    unchanged when it does. The caller stores ``origin`` under
    ``kicad_routing_tools.fab_floor_origin`` when ``seeded_now``.

    EVERY writer that can lower a FAB_FLOOR_KEYS rule must call this BEFORE it
    lowers anything -- not just :func:`fix_project_for_output`. It used to be
    inline there and nowhere else, so :func:`apply_routed_floors` (the #650
    mid-run copper writer, which runs FIRST) lowered ``min_hole_clearance``
    with no origin recorded, and the writeback then seeded the origin from the
    ALREADY-LOWERED value and compared it against itself. Measured on a 6-layer
    board declaring 0.25: the mid-run pass took it straight to 0.127, the
    origin recorded 0.127, and ``FAB FLOOR RELAXED`` said NOTHING about a real
    0.25 -> 0.127 relaxation. On a second board the same path understated it as
    "0.2 -> 0.127" because the mid-run pass had stopped at 0.2. A silent
    disclosure is exactly the failure this record exists to prevent (see
    :func:`_fab_floor_disclosure`'s run-14 note), so the seeding lives in one
    function that both writers call.
    """
    origin = dict((proj.get("kicad_routing_tools") or {})
                  .get("fab_floor_origin") or {})
    if origin:
        return origin, False
    origin = {k: float(v) for k, v in (rules_before or {}).items()
              if k in {key for key, _ in FAB_FLOOR_KEYS}
              and isinstance(v, (int, float))}
    return origin, bool(origin)


# --- The LIVE-board twin (the GUI) -------------------------------------------
#
# The GUI lowers the same floors on the live pcbnew board -- apply_targets_to_
# board, then gui_utils.update_live_drc_floors, every step -- and recorded no
# origin, so a manual GUI run that relaxed a fab floor said nothing, and a later
# CLI step baselined on the already-lowered value (the ad7f24de defect, on the
# other front). These are the file writers' rules applied to a live board.

#: FAB_FLOOR_KEYS rule -> BOARD_DESIGN_SETTINGS attribute. `min_via_drill` has
#: no attribute of its own: KiCad grades via drills against m_MinThroughDrill,
#: which is `min_through_hole_diameter`.
FAB_FLOOR_LIVE_ATTR = {
    "min_track_width": "m_TrackMinWidth",
    "min_via_diameter": "m_ViasMinSize",
    "min_via_annular_width": "m_ViasMinAnnularWidth",
    "min_through_hole_diameter": "m_MinThroughDrill",
    "min_hole_clearance": "m_HoleClearance",
}

#: Every design-settings rule a live reader takes from pcbnew -> the
#: BOARD_DESIGN_SETTINGS attribute it lives in. The live twin of the
#: ``design_settings.rules`` keys the file readers take from the .kicad_pro.
LIVE_RULE_ATTR = {
    "min_clearance": "m_MinClearance",
    "min_track_width": "m_TrackMinWidth",
    "min_connection": "m_MinConn",
    "min_via_diameter": "m_ViasMinSize",
    "min_through_hole_diameter": "m_MinThroughDrill",
    "min_via_annular_width": "m_ViasMinAnnularWidth",
    "min_hole_clearance": "m_HoleClearance",
    "min_hole_to_hole": "m_HoleToHoleMin",
    "min_copper_edge_clearance": "m_CopperEdgeClearance",
}

#: rule key -> the pcbnew constant BOARD_DESIGN_SETTINGS initialises it from
#: (mm). The annular ring has no constant of its own; KiCad derives it from
#: the via and drill ones, (0.5 - 0.3) / 2 = 0.1 on KiCad 10.
_PCBNEW_DEFAULT_CONSTANT = {
    "min_clearance": "DEFAULT_MINCLEARANCE",
    "min_track_width": "DEFAULT_TRACKMINWIDTH",
    "min_connection": "DEFAULT_MINCONNECTION",
    "min_via_diameter": "DEFAULT_VIASMINSIZE",
    "min_through_hole_diameter": "DEFAULT_MINTHROUGHDRILL",
    "min_hole_clearance": "DEFAULT_HOLECLEARANCE",
    "min_hole_to_hole": "DEFAULT_HOLETOHOLEMIN",
    "min_copper_edge_clearance": "DEFAULT_COPPEREDGECLEARANCE",
}
_PCBNEW_FACTORY = None


def pcbnew_rule_defaults() -> dict:
    """pcbnew's factory value for each :data:`LIVE_RULE_ATTR` rule, mm: what a
    board whose project does not declare the rule -- every project-less board
    -- holds in memory. ``{}`` without pcbnew.

    Read from the constants BOARD_DESIGN_SETTINGS initialises from, NEVER off a
    throwaway ``pcbnew.BOARD()``: constructing and dropping a board in the GUI
    process made the planes tab's next ZONE_FILLER.Fill segfault
    (test_gui_engine_parity, 3 runs of 3)."""
    global _PCBNEW_FACTORY
    if _PCBNEW_FACTORY is None:
        out = {}
        try:
            import pcbnew
            for key, name in _PCBNEW_DEFAULT_CONSTANT.items():
                v = getattr(pcbnew, name, None)
                if isinstance(v, (int, float)) and not isinstance(v, bool):
                    out[key] = float(v)
            if "min_via_diameter" in out and "min_through_hole_diameter" in out:
                out["min_via_annular_width"] = round(
                    (out["min_via_diameter"] - out["min_through_hole_diameter"])
                    / 2.0, 9)
        except Exception:                                       # noqa: BLE001
            out = {}
        _PCBNEW_FACTORY = out
    return dict(_PCBNEW_FACTORY)


def file_stamp(path: str):
    """``(mtime_ns, size, inode)`` of ``path``, or None when it does not exist:
    what identifies a file's CONTENT without reading it. The inode is in it
    because every writer here replaces a project atomically (tmp +
    ``os.replace``), which gives it a new inode even inside one mtime tick."""
    try:
        st = os.stat(path)
    except (OSError, ValueError, TypeError):
        return None
    return (st.st_mtime_ns, st.st_size, st.st_ino)


_PROJECT_DOC_CACHE: dict = {}


def _project_doc(pcb_path: str) -> dict:
    """``pcb_path``'s sibling .kicad_pro as parsed JSON (``{}`` when there is
    none), re-read whenever the file changes. The live readers below ask it on
    every obstacle-map build, so it is cached by stamp. Callers must not
    mutate what it returns."""
    pro = find_project(pcb_path) if pcb_path else ""
    if not pro:
        return {}
    stamp = file_stamp(pro)
    hit = _PROJECT_DOC_CACHE.get(pro)
    if hit is not None and hit[0] == stamp:
        return hit[1]
    doc = {}
    if stamp is not None:
        try:
            with open(pro, "r", encoding="utf-8") as f:
                doc = json.load(f)
        except Exception:                                       # noqa: BLE001
            doc = {}
    _PROJECT_DOC_CACHE[pro] = (stamp, doc if isinstance(doc, dict) else {})
    return _PROJECT_DOC_CACHE[pro][1]


def project_rules(pcb_path: str) -> dict:
    """``design_settings.rules`` of ``pcb_path``'s sibling .kicad_pro (``{}``
    when there is none), re-read whenever the file changes."""
    return dict((((_project_doc(pcb_path).get("board") or {})
                  .get("design_settings") or {}).get("rules") or {}))


#: The session-declaration key for the Default net class's clearance, which a
#: project-less board holds at pcbnew's stock class: the file writer CREATES
#: the class at the routed clearance when the project has none.
DEFAULT_CLASS_CLEARANCE_KEY = "net_settings.Default.clearance"


def live_board_key(board) -> str:
    """The key a live board's session records are kept under: its file, or
    the object itself when it has never been saved (#1238)."""
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    return os.path.normcase(os.path.abspath(path)) if path else f"id:{id(board)}"


#: board key -> the LIVE_RULE_ATTR rules a live writer of this session set or
#: targeted (apply_targets_to_board, gui_utils.update_live_drc_floors). The CLI
#: writeback WRITES every rule it targets into the project, declared before or
#: not, so on a project-less board those rules are declared from step 2 on --
#: and a GUI writer that targets one at exactly pcbnew's factory value leaves
#: nothing in memory to tell that apart from "never configured". This is it.
_LIVE_DECLARED: dict = {}


def note_live_declared(board, keys) -> None:
    """Record that a live writer of this session set or targeted ``keys``."""
    try:
        _LIVE_DECLARED.setdefault(live_board_key(board), set()).update(
            k for k in keys
            if k in LIVE_RULE_ATTR or k == DEFAULT_CLASS_CLEARANCE_KEY
            or str(k).startswith("severity:"))
    except Exception:                                           # noqa: BLE001
        pass


def live_declares_default_class(board) -> bool:
    """Does the live board DECLARE its Default net class -- its project has
    one, or a live writer of this session set its clearance? A project-less
    board holds pcbnew's stock class, which no file declares; the file writer
    creates the class at the routed clearance there rather than lowering a
    stock one."""
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    if DEFAULT_CLASS_CLEARANCE_KEY in _LIVE_DECLARED.get(live_board_key(board), ()):
        return True
    classes = ((_project_doc(path).get("net_settings") or {}).get("classes")
               or []) if path else []
    return any(isinstance(c, dict) and c.get("name") == "Default" for c in classes)


def live_declared_rules(board, keys=None):
    """``{rule: mm}``: the design-settings rules the LIVE board DECLARES, or
    None when it has no design settings to read.

    pcbnew holds every rule in memory whether or not anything declared it: a
    project that does not declare a rule, and every project-less board, loads
    it at the factory value (:func:`pcbnew_rule_defaults`). The file readers
    see no rule there. So a live value counts as declared when the board's
    project declares the key, or a live writer of this session set or targeted
    it (:func:`note_live_declared`), or it differs from the factory value --
    which someone set (Board Setup, or a GUI step's writeback). Everything else
    is pcbnew's stand-in for "not configured" and is left out, so a board
    pcbnew just loaded declares exactly what its file declares, and both
    fronts read the same floors off it. A rule whose factory value cannot be
    read is declared only by the project or the session.
    """
    try:
        bds = board.GetDesignSettings()
    except Exception:                                           # noqa: BLE001
        return None
    if bds is None:
        return None
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    in_project = project_rules(path) if path else {}
    session = _LIVE_DECLARED.get(live_board_key(board), set())
    factory = pcbnew_rule_defaults()
    out = {}
    for key in (keys if keys is not None else LIVE_RULE_ATTR):
        attr = LIVE_RULE_ATTR.get(key)
        v = getattr(bds, attr, None) if attr else None
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            continue
        mm = v / 1e6                              # nm -> mm; divide (#493)
        if key in in_project or key in session \
                or (key in factory and abs(mm - factory[key]) > 1e-9):
            out[key] = mm
    return out


def live_fab_floor_rules(bds) -> dict:
    """The FAB_FLOOR_KEYS a live board's design settings HOLD now, mm, every
    one of them -- including pcbnew's factory stand-ins. What the board
    DECLARES is :func:`live_declared_fab_floor_rules`."""
    out = {}
    for key, attr in FAB_FLOOR_LIVE_ATTR.items():
        v = getattr(bds, attr, None)
        if isinstance(v, (int, float)) and v > 0:
            out[key] = v / 1e6                    # nm -> mm; divide (#493)
    return out


#: board key -> {rule: mm} for the FAB_FLOOR_KEYS a live writer of this session
#: set that pcbnew has no attribute for: `min_via_drill`, the repo's own via-
#: drill floor, which the CLI's writeback writes into the project beside the
#: KiCad rules (compute_targets) and its disclosure reports. Only-lower, like
#: the file writer.
_LIVE_SESSION_RULES: dict = {}


def note_live_session_rule(board, key: str, mm) -> None:
    """Lower the session-held ``key`` floor to ``mm`` (see
    :data:`_LIVE_SESSION_RULES`); a None ``mm`` is ignored. A repo-private
    rule (:data:`REPO_RULE_KEYS`) also goes into the board's records, the
    copy that survives KiCad's save (:func:`_effective_rules`)."""
    if mm is None:
        return
    try:
        v = round(float(mm), 6)
        rules = _LIVE_SESSION_RULES.setdefault(live_board_key(board), {})
        cur = rules.get(key)
        rules[key] = v if cur is None else min(cur, v)
        if key in REPO_RULE_KEYS:
            def _record(ns):
                rec = ns.setdefault(REPO_RULES_KEY, {})
                old = rec.get(key)
                if isinstance(old, (int, float)) and old <= v + _FLOOR_EPS:
                    return False
                rec[key] = v
                return True
            import tool_records
            tool_records.update_live_namespace(board, _record)
    except Exception:                                           # noqa: BLE001
        pass


def live_declared_fab_floor_rules(board) -> dict:
    """The FAB_FLOOR_KEYS the live board DECLARES (:func:`live_declared_rules`,
    plus the floors pcbnew has no attribute for: held for the session, or
    carried in the board's records from an earlier one), positive values
    only, mm -- what the origin records and the disclosure compares, so a
    project-less board records and says what the CLI's writeback does on the
    same file: nothing at step 1."""
    out = {k: v for k, v in (live_declared_rules(board, FAB_FLOOR_LIVE_ATTR)
                             or {}).items() if v > 0}
    extra = {}
    try:
        import tool_records
        extra = {k: v for k, v in (tool_records.live_namespace(board)
                                   .get(REPO_RULES_KEY) or {}).items()
                 if k in REPO_RULE_KEYS and isinstance(v, (int, float))}
    except Exception:                                           # noqa: BLE001
        extra = {}
    for k, v in (_LIVE_SESSION_RULES.get(live_board_key(board)) or {}).items():
        if v and v > 0:
            extra[k] = min(v, extra[k]) if k in extra else v
    for k, v in extra.items():
        if v and v > 0:
            out[k] = v
    return out


#: Board keys whose GUI step is OPEN: its first live writer
#: (apply_targets_to_board) has run and its last (gui_utils.
#: update_live_drc_floors) has not. A CLI step has ONE writer, which seeds the
#: origin from the project as the step found it; a GUI step has two, and the
#: second must not seed from what the first just lowered.
_LIVE_STEP_OPEN: set = set()

#: board key -> the floors the board declared when its current GUI step
#: STARTED -- the CLI writeback's ``rules_before``, which its disclosure falls
#: back to for a floor the origin does not carry.
_LIVE_STEP_BEFORE: dict = {}


def live_step_rules_before(board) -> dict:
    """The declared floors at the start of the board's current GUI step."""
    return dict(_LIVE_STEP_BEFORE.get(live_board_key(board)) or {})


#: board key -> the Default class clearance the board DECLARED when its current
#: GUI step started (None: a class it does not declare) -- the file
#: writeback's ``_class_before`` (#1160).
_LIVE_STEP_CLASS_BEFORE: dict = {}


def _live_default_class_clearance(board):
    """The live Default class clearance (mm) when the board declares the
    class, else None -- what ``project_default_class_clearance`` reads off a
    project."""
    try:
        if not live_declares_default_class(board):
            return None
        nc = board.GetDesignSettings().m_NetSettings.GetDefaultNetclass()
        v = nc.GetClearance() / 1e6
        return v if v > 0 else None
    except Exception:                                           # noqa: BLE001
        return None


def live_ordinary_clearance(board):
    """`fab_tiers.ordinary_clearance` for the live board: what is noted in its
    records, else what its net classes ask of its nets to be routed."""
    from fab_tiers import noted_ordinary_clearance, ordinary_clearance
    try:
        import tool_records
        noted = noted_ordinary_clearance(tool_records.live_namespace(board))
        if noted is not None:
            return noted
    except Exception:                                           # noqa: BLE001
        pass
    own, asked = _live_default_class_clearance(board), []
    try:
        ns = board.GetDesignSettings().m_NetSettings
        if own is not None and any(nc.GetClearance() / 1e6 > own + 1e-6 for _name, nc in ns.GetNetclasses().items()):
            from collections import Counter
            pads = Counter(str(p.GetNetname()) for p in board.GetPads())
            asked = [ns.GetEffectiveNetClass(n).GetClearance() / 1e6 for n, k in pads.items() if n and k > 1]
    except Exception:                                           # noqa: BLE001
        asked = []
    return ordinary_clearance({'net_settings': {'classes': [{'name': 'Default', 'clearance': own}]}}, asked)


def note_live_ordinary_clearance(board) -> None:
    """Before a live writer lowers a net class: the board's ordinary clearance
    noted in its records, as `apply_targets_to_project` notes it in the project."""
    from fab_tiers import ORDINARY_KEY
    was = live_ordinary_clearance(board)
    if was is None:
        return
    try:
        import tool_records

        def _record(n):
            if ORDINARY_KEY in n:
                return False
            n[ORDINARY_KEY] = round(was, 6)
            return True
        tool_records.update_live_namespace(board, _record)
    except Exception:                                           # noqa: BLE001
        pass


def record_live_class_clearance_descent(board) -> list:
    """At a GUI step's end: :func:`record_class_clearance_descent` for the live
    board -- the step's automatic descents lowered its Default class below what
    it asked for -- recorded in the board's records (tool_records) as the file
    writeback records it in the project. Returns the disclosure lines, as the
    writeback prints them."""
    key = live_board_key(board)
    if key not in _LIVE_STEP_CLASS_BEFORE:
        return []
    before = _LIVE_STEP_CLASS_BEFORE.pop(key)
    try:
        import tool_records
        ns = tool_records.live_namespace(board)
        after = _live_default_class_clearance(board)
        view = {"kicad_routing_tools": ns,
                "net_settings": {"classes": ([{"name": "Default",
                                               "clearance": after}]
                                             if after else [])}}
        rec, here = record_class_clearance_descent(view, before)
        if here:
            def _record(n):
                n[CLASS_CLEARANCE_RELAXED_KEY] = dict(rec)
                return True
            tool_records.update_live_namespace(board, _record)
        return class_clearance_disclosure(rec, here, after)
    except Exception:                                           # noqa: BLE001
        return []


def open_live_step(board) -> None:
    """A GUI step's first live writer has seeded the origin (see
    :data:`_LIVE_STEP_OPEN`)."""
    _LIVE_STEP_OPEN.add(live_board_key(board))


def close_live_step(board) -> None:
    """A GUI step's last live writer is done: the next seed belongs to the
    next step."""
    _LIVE_STEP_OPEN.discard(live_board_key(board))


def seed_live_fab_floor_origin(board) -> dict:
    """:func:`seed_fab_floor_origin` for a live pcbnew board. Returns the origin.

    Call BEFORE lowering anything, from every live writer, exactly as the file
    writers do. The first call of a session records the floors the board
    DECLARES (:func:`live_declared_fab_floor_rules`) under
    ``kicad_routing_tools.fab_floor_origin`` in the board's records
    (tool_records: its .kicad_pro when it has one, and the board itself, the
    copy KiCad's own save keeps) when none is recorded yet. An origin already
    recorded wins, so a GUI step after a CLI chain (or an earlier session)
    keeps the chain's original. A board that declares none (a
    project-less one at pcbnew's factory values) records none, as the CLI's
    first writeback records none on it; the next step then seeds from what the
    first one wrote, as the CLI's second does -- the next STEP, not the second
    writer of the same one (:data:`_LIVE_STEP_OPEN`). Best-effort: never
    raises.
    """
    try:
        before = live_declared_fab_floor_rules(board)
        import tool_records
        ns = tool_records.live_namespace(board)
    except Exception:                                           # noqa: BLE001
        return {}
    key = live_board_key(board)
    if key not in _LIVE_STEP_OPEN:
        _LIVE_STEP_BEFORE[key] = dict(before)    # this step's rules_before
        _LIVE_STEP_CLASS_BEFORE[key] = _live_default_class_clearance(board)
    # The records are the board's (tool_records): its project's copy and the
    # copy on the board itself, which KiCad's save keeps when it drops what
    # was written into the project after load.
    origin, seeded = seed_fab_floor_origin({"kicad_routing_tools": ns}, before)
    if origin and not seeded:
        return origin             # already recorded (a CLI chain, a session)
    if key in _LIVE_STEP_OPEN:
        # This step's first writer found nothing declared. What the board
        # declares now is what that writer lowered, which the CLI's
        # one-writer step records only at the NEXT step.
        return {}
    if seeded:
        def _record(n):
            n["fab_floor_origin"] = dict(origin)
            return True
        try:
            tool_records.update_live_namespace(board, _record)
        except Exception:                                       # noqa: BLE001
            pass
    return origin


def live_fab_floor_disclosure(origin: dict, rules_after: dict,
                              objects: dict = None,
                              rules_before: dict = None) -> list:
    """The FAB FLOOR RELAXED lines for a live board: :func:`_fab_floor_disclosure`
    against the ORIGIN, with ``objects`` (``{rule key: [object sizes mm]}``
    measured off the live board) as the census -- the live copper is not on
    disk to count. ``rules_before`` is the step's input
    (:func:`live_step_rules_before`), which the file writer falls back to for a
    floor its origin does not carry; omitted, the origin stands in for it."""
    return _fab_floor_disclosure(
        "", origin if rules_before is None else rules_before,
        {"board": {"design_settings": {"rules": rules_after}}},
        origin, objects=objects)


def declared_fab_floor(pcb_path: str, key: str):
    """The floor the board declared for ``key`` BEFORE this chain touched it, mm.

    Reads ``kicad_routing_tools.fab_floor_origin`` from the sibling
    ``.kicad_pro`` -- seeded on the FIRST writeback and carried down the chain
    with the project, the same record :func:`_fab_floor_disclosure` compares
    against. Returns ``None`` when there is no project, no origin (nothing has
    written back yet, so ``design_settings.rules`` IS the original), or the key
    is absent.

    Why an ENGINE needs this and not just the disclosure: the writeback clamps
    ``rules`` DOWN to what the step routed, so by step 2 the rules value is the
    routed clearance and the author's declaration is gone from the place every
    reader looks. Measured on tigard, a pour + route chain from a project
    declaring ``min_hole_clearance`` 0.25::

        step   rules.min_hole_clearance   fab_floor_origin.min_hole_clearance
        in     0.25                       (none yet)
        pour   0.15                       0.25
        out    0.1375                     0.25

    A consumer reading ``rules`` alone stops honouring 0.25 after step 1 --
    silently, because 0.15 is a perfectly plausible value. The origin is the
    durable record; prefer the LARGER of the two (see
    :func:`obstacle_map.resolve_hole_clearance`).

    The record is read through tool_records: the newer of the project's copy
    and the board file's, which is where a GUI session's origin survives the
    user's KiCad save.
    """
    try:
        import tool_records
        v = (tool_records.effective_namespace(pcb_path)
             .get("fab_floor_origin") or {}).get(key)
        return float(v) if isinstance(v, (int, float)) and v > 0 else None
    except Exception:                                            # noqa: BLE001
        return None


def _fab_floor_disclosure(output_pcb: str, rules_before: dict, proj: dict,
                          origin: dict = None, objects: dict = None):
    """Say out loud when the writeback relaxed a MANUFACTURING floor.

    ``origin`` is the floor the board declared BEFORE this chain touched it
    (``kicad_routing_tools.fab_floor_origin``, seeded on the first writeback
    and carried down with the project). Without it this function compares
    against its immediate input, which goes silent the moment a chain has more
    than one step: run 14's R1 announced ``via diameter 0.5 -> 0.25`` once, and
    then R4 added 7 more sub-0.5 vias and R5 added 10 with NO banner at all,
    because by then 0.25 was the input and nothing had "moved". The board that
    shipped had 10 vias under its own declared 0.5 and every instrument called
    it clean. So the comparison is against the ORIGIN, and a step that inherits
    an already-relaxed floor still says so.

    Run-7 finding: two routed boards shipped with their project's
    min_track_width rewritten 0.2 -> 0.0889 and min_via_diameter 0.5 -> 0.25,
    and on one of them 5629 of 5933 segments and 371 of 712 vias sat below the
    board's ORIGINAL declared floors -- while check_drc, board_score and
    KiCad's own DRC all read clean, because every one of them grades against
    the rewritten project.

    The relaxation is not simply a bug: both boards carried KiCad's STOCK
    defaults (0.2 / 0.5 / 0.1), which is exactly the aspirational case the
    clamp exists for, and the routed copper sat at the repo's fab track floor
    rather than below it. The defect is that the tool cannot tell a stock
    default from a deliberate fab constraint -- and when it is the latter, a
    silent rewrite ships a board the fab cannot make, with every instrument
    green. A third board whose author had set 0.127 was never ratcheted,
    because its routing stayed above it; that is luck, not protection.

    So: keep the relaxation (removing it re-manufactures phantom DRC), and
    make it impossible to miss. Counts, not adjectives.
    """
    # A repo-private rule KiCad's save dropped is read from the records.
    rules_after = _effective_rules(proj)
    origin = origin or {}
    relaxed = []
    for key, label in FAB_FLOOR_KEYS:
        was, now = rules_before.get(key), rules_after.get(key)
        # Baseline is the board's ORIGINAL declaration where we know it, and
        # the immediate input otherwise (first step of a chain, or a project
        # that predates the origin key). Once an origin is recorded, a key it
        # lacks is one the board never declared: the input's value is then
        # one an earlier step wrote, and reporting it as "the ORIGINAL" is
        # how a bare pour's invented min_via_drill 0.6 became route.py's
        # "via drill: 0.6 -> 0.5 ... ORIGINAL 0.6mm" (#1319).
        base = origin.get(key) if origin else was
        if not isinstance(now, (int, float)) or not isinstance(base, (int, float)):
            continue
        if now < base - _FLOOR_EPS:
            # `moved_here` separates "this step lowered it" from "this step
            # inherited it and is still under the original".
            moved_here = (isinstance(was, (int, float))
                          and now < was - _FLOOR_EPS)
            relaxed.append((key, label, float(base), float(now), moved_here))
    if not relaxed:
        return []

    census = {}
    try:
        if objects is None:
            # `objects` is {rule key: [object sizes, mm]}. The live-board twin
            # passes it, measured off pcbnew's own objects; the file writers
            # measure the board they just wrote.
            from kicad_parser import parse_kicad_pcb
            pcb = parse_kicad_pcb(output_pcb)
            # The objects `board_size_values` reads: graphic copper is a
            # shape, not a track (#908, #337) -- counting a filled fp_poly's
            # stroke told the reader that N tracks sit under the original
            # floor when none of them is a track; a track a rule area's
            # track_width rule binds (#1843) and a via a .kicad_dru via rule
            # binds (#1972) are graded at the rule.
            _vals = board_size_values(pcb)
            objects = {k: _vals[k] for k in ("min_track_width", "min_via_diameter",
                                             "min_via_drill", "min_via_annular_width")}
        for key, _label, was, _now, _mv in relaxed:
            objs = list(objects.get(key) or [])
            if objs:
                census[key] = (sum(1 for o in objs if o < was - _FLOOR_EPS), len(objs))
    except Exception:                                   # disclosure is best-effort
        pass

    lines = ["  FAB FLOOR RELAXED -- the output project declares a smaller "
             "minimum than the board originally did:"]
    for key, label, was, now, moved_here in relaxed:
        under, total = census.get(key, (None, None))
        tail = (f"; {under} of {total} object(s) on this board are below the "
                f"ORIGINAL {was:g}mm" if under is not None else "")
        if key == "min_hole_clearance":
            # #1217: no router setting holds copper off a via drill or a PTH
            # barrel at this floor (the router applies it at NPTH walls), so
            # "re-route at that floor" cannot restore it there.
            tail += ("; the router holds it at NPTH walls only -- plated holes "
                     "and vias sit at copper clearance, which re-routing does "
                     "not change")
        if moved_here:
            lines.append(f"    {label}: {was:g} -> {now:g} mm{tail}")
        else:
            # Inherited from an earlier step in the chain. Saying nothing here
            # is what let run 14 add 17 sub-floor vias in silence.
            lines.append(f"    {label}: {now:g} mm, unchanged by this step but "
                         f"still below the board's ORIGINAL {was:g}mm{tail}")
    lines.append("    Every checker (check_drc, board_score, KiCad's own DRC) "
                 "grades against the NEW value, so this copper will read clean. "
                 "Confirm your fab supports it; if the original number was a "
                 "real process limit, re-route at that floor rather than "
                 "shipping this project.")
    return lines


def _board_track_widths(pcb) -> list:
    """The width of every track Board Setup's ``min_track_width`` is a
    statement about: not graphic copper, and not (#1843) a track bound by a
    `.kicad_dru` track_width rule conditioned on a rule area -- KiCad grades
    that one at the rule (`area_clearance.room_width_test`). When the board
    has such a rule that cannot be read, the run says so and measures no
    track at all, so the writeback never lowers the minimum to a width it
    could not judge (the GUI's live scan does the same)."""
    from area_clearance import room_width_test
    try:
        held = room_width_test(pcb)
    except Exception as e:                                      # noqa: BLE001
        print(f"  ERROR: the board's rule-area track_width rules could not be read "
              f"({type(e).__name__}: {e}); min_track_width is not measured on this "
              f"board", file=sys.stderr)
        return []
    return [s.width for s in pcb.segments
            if s.width and s.width > 0 and not getattr(s, 'graphic', False)
            and not (held is not None and held(s.start_x, s.start_y, s.end_x,
                                               s.end_y, s.layer, s.width))]


def board_via_rule_test(pcb):
    """#1972: `design_rules.via_rule_held_test` for the board ``pcb`` (its
    own `.kicad_dru`, read beside ``pcb.source_path``), or None when no rule
    sizes a via. A rules file that cannot be read is said on the console and
    read as no rule, so every via counts against the Board Setup minimums,
    as before."""
    try:
        from design_rules import via_rule_held_test
        return via_rule_held_test(pcb)
    except Exception as e:                                      # noqa: BLE001
        print(f"  WARNING: the board's .kicad_dru via rules could not be read "
              f"({type(e).__name__}: {e}); every via is measured against the "
              f"Board Setup via minimums", file=sys.stderr)
        return None


def board_size_values(pcb) -> dict:
    """Every size a measurable fab floor is a statement about, per
    :data:`FAB_FLOOR_KEYS_MEASURABLE` key: ``{key: [mm, ...]}``, one value per
    object. :func:`scan_board_minima` is the smallest of each list, and
    :func:`count_below_floors` counts against them, so a floor's minimum and
    its count always read the same objects."""
    # Footprint / board GRAPHIC copper (#908, #337) is a shape, not a track:
    # a filled fp_poly's stroke width is an outline width and KiCad's
    # min_track_width rule never grades it. Counting it here wrote
    # `rules.min_track_width 0.15 -> 0.1` on every step of a chain whose
    # only 0.1 mm "track" was a SOT-89 tab outline, and made check_complete
    # read that board as UNSOUND (run 26, esp_prog).
    # #1842: a micro via is graded at the micro via minimums (#1844), so it
    # says nothing about the board's via diameter, via drill or smallest
    # drilled hole. KiCad does hold its ring to min_via_annular_width, but
    # a step that lays micro vias writes them a rule of their own instead
    # (`micro_via_floors`), so the through vias keep the board's minimum.
    drilled = [v for v in pcb.vias if getattr(v, 'via_type', None) != 'micro']
    via_drills = [v.drill for v in drilled if v.drill]
    # #1972: a via whose diameter, hole or ring a .kicad_dru rule sets is
    # graded at the rule, not at the Board Setup minimum of that kind, so it
    # says nothing about that minimum (`board_via_rule_test`)
    held = board_via_rule_test(pcb)
    free = ((lambda v, kind: not held(v, kind)) if held is not None
            else (lambda v, kind: True))
    # Through-hole pad / via drills set the smallest hole diameter on the board.
    hole = [v.drill for v in drilled if v.drill and free(v, 'hole_size')]
    for fp in pcb.footprints.values():
        for pad in fp.pads:
            if getattr(pad, "drill", 0):
                hole.append(pad.drill)
    values = {
        "min_track_width": [s.width for s in pcb.segments
                            if s.width and s.width > 0
                            and not getattr(s, 'graphic', False)],
        "min_via_diameter": [v.size for v in drilled
                             if v.size and free(v, 'via_diameter')],
        "min_via_drill": via_drills,
        "min_via_annular_width": [(v.size - v.drill) / 2.0 for v in drilled
                                  if v.size and v.drill and v.size > v.drill
                                  and free(v, 'annular_width')],
        "min_through_hole_diameter": hole,
    }
    # #1843: a track a rule area's track_width rule binds is graded at that
    # rule and says nothing about Board Setup's minimum
    values["min_track_width"] = _board_track_widths(pcb)
    return values


def count_below_floors(pcb_path: str, floors: dict) -> dict:
    """How many objects on the board sit below each floor in ``floors``
    (``{FAB_FLOOR_KEYS_MEASURABLE key: mm}``), over the objects
    :func:`board_size_values` reads: ``{key: count}``, a key absent when the
    board has no such object or the floor is not a measurable one (#1580: a
    relaxed floor carries a count, not only its smallest object). {} when the
    board cannot be parsed."""
    if not os.path.isfile(pcb_path):
        return {}
    try:
        from kicad_parser import parse_kicad_pcb
        values = board_size_values(parse_kicad_pcb(pcb_path))
    except Exception as e:  # pragma: no cover - parser is robust, but stay safe
        print(f"warning: could not count board sizes ({e})", file=sys.stderr)
        return {}
    return {k: sum(1 for v in values[k] if v < f - _FLOOR_EPS)
            for k, f in floors.items()
            if values.get(k) and isinstance(f, (int, float))}


#: FAB_FLOOR_KEYS_MEASURABLE key -> the .kicad_dru constraint that can set it
#: for one object (#1627)
_RULE_KIND = {"min_track_width": "track_width", "min_via_diameter": "via_diameter",
              "min_via_annular_width": "annular_width", "min_via_drill": "hole_size",
              "min_through_hole_diameter": "hole_size"}


def size_values_below_authored(pcb_path: str, floors: dict, rules_from: str) -> dict:
    """#1627: every object of the board at ``pcb_path`` below the floor that
    binds IT in the authored project beside ``rules_from``:
    ``{key: {'below': [mm, ...], 'held_by_rule': n, 'rules': [names]}}``.

    The floor of an object is the authored Board Setup value in ``floors``,
    unless a rule of the AUTHORED ``.kicad_dru`` sets its minimum -- resolved
    through ``design_rules`` exactly as check_drc resolves a size floor (the
    net's classes from the authored project, KiCad's order, last match wins),
    at KiCad's value. ``held_by_rule`` counts the objects under the Board
    Setup value that such a rule allows; ``rules`` names those rules. The
    objects are :func:`board_size_values`'. {} when the board cannot be
    parsed."""
    if not os.path.isfile(pcb_path):
        return {}
    try:
        from kicad_parser import parse_kicad_pcb
        from design_rules import DesignRules
        pcb = parse_kicad_pcb(pcb_path)
        dr = DesignRules.from_project(pcb, rules_from)
        # #1843: a track_width rule conditioned on a rule area binds a track
        # by where it stands, as check_drc resolves it
        dr.area_index(pcb)
        # #2178: rules come from the authored project, but the courtyards
        # and via discs must be those of the board being measured. A
        # track_width rule bound by a courtyard is read by position too, as
        # check_drc reads it (#1832).
        from design_rules import VIA_SIZE_KINDS
        courtyards = dr.courtyard_index(pcb, pcb_path,
                                        kinds=VIA_SIZE_KINDS + ('track_width',))
    except Exception as e:  # pragma: no cover - parser is robust, but stay safe
        print(f"warning: could not resolve authored size floors ({e})", file=sys.stderr)
        return {}
    vias = [(v, dr.via_item(v, courtyards)) for v in pcb.vias]
    objs = {
        "min_via_diameter": [(v.size, item, None) for v, item in vias if v.size],
        "min_via_drill": [(v.drill, item, None) for v, item in vias if v.drill],
        "min_via_annular_width": [((v.size - v.drill) / 2.0, item, None)
                                  for v, item in vias
                                  if v.size and v.drill and v.size > v.drill],
    }
    # #1842: a micro via has its own drill floor.
    holes = [(v.drill, item, None) for v, item in vias
             if v.drill and getattr(v, 'via_type', None) != 'micro']
    for fp in pcb.footprints.values():
        for pad in fp.pads:
            if getattr(pad, "drill", 0):
                holes.append((pad.drill, dr.item_for_pad(pad), None))
    objs["min_through_hole_diameter"] = holes
    # #1843: each track as itself, so a track_width rule conditioned on a
    # rule area binds it by where it stands, as check_drc resolves it
    objs["min_track_width"] = [(s.width, dr.track_item(s, courtyards), s.layer)
                               for s in pcb.segments if s.width and s.width > 0
                               and not getattr(s, "graphic", False)]
    out = {}
    for key, f in floors.items():
        if key not in objs or not objs[key] or not isinstance(f, (int, float)):
            continue
        below, held, names = [], 0, set()
        for val, item, layer in objs[key]:
            c = dr.resolve(_RULE_KIND[key], item, None, layer)
            floor = c.kicad_min if (c.min_rule and c.kicad_min is not None) else f
            if val < floor - _FLOOR_EPS:
                below.append(val)
            elif val < f - _FLOOR_EPS:
                held += 1
                names.add(c.min_rule)
        out[key] = {"below": below, "held_by_rule": held, "rules": sorted(names),
                    "smallest": min(v for v, _i, _l in objs[key])}
    return out


def scan_board_minima(pcb_path: str):
    """Smallest track width / via diameter / via drill / via annular ring / hole
    diameter actually present on the board. These are floors KiCad's min-size
    rules must sit at or below, or it flags the board's own copper. Returns a
    dict of floats (missing keys absent). Best-effort -- returns {} if the board
    can't be parsed."""
    if not os.path.isfile(pcb_path):
        return {}
    try:
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(pcb_path)
    except Exception as e:  # pragma: no cover - parser is robust, but stay safe
        print(f"warning: could not scan board minima ({e})", file=sys.stderr)
        return {}

    out = {k: min(v) for k, v in board_size_values(pcb).items() if v}
    ovr = pad_clearance_override_minimum(pcb)
    if ovr is not None:
        out["min_pad_clearance_override"] = ovr
    return out


class RunMinima(dict):
    """:func:`scan_board_minima`'s keys over the objects THIS run added
    (:func:`run_added_minima`). Under ``--escalation off``
    :func:`compute_targets` takes only these, so a declared rule is never
    lowered to an object the input already held below it."""


def run_added_minima(output_pcb: str, input_pcb=None) -> "RunMinima":
    """The smallest of each :func:`board_size_values` key over the objects
    on ``output_pcb`` that ``input_pcb`` did not hold: per key, the output's
    values less the input's as multisets (a kept track, a footprint's pad
    drill cancel out). The #530 pad-override cap is the output's own (the
    run routed at the override). No readable input: nothing is the run's
    but that cap."""
    from collections import Counter
    out = RunMinima()
    try:
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(output_pcb)
    except Exception:                                        # noqa: BLE001
        return out
    ovr = pad_clearance_override_minimum(pcb)
    if ovr is not None:
        out["min_pad_clearance_override"] = ovr
    if not input_pcb or not os.path.isfile(input_pcb) \
            or os.path.abspath(input_pcb) == os.path.abspath(output_pcb):
        return out
    try:
        before = board_size_values(parse_kicad_pcb(input_pcb))
    except Exception:                                        # noqa: BLE001
        return out
    for key, vals in board_size_values(pcb).items():
        added = Counter(round(v, 6) for v in vals) \
            - Counter(round(v, 6) for v in before.get(key) or ())
        if added:
            out[key] = min(added)
    return out


def pad_clearance_override_minimum(pcb):
    """#530: the smallest pad / footprint clearance OVERRIDE on the board's
    copper pads, or None. KiCad floors an override at rules.min_clearance
    (measured, KiCad 10), so a project whose min_clearance sits ABOVE an
    override the router honoured flags the copper routed at it. The writeback
    caps min_clearance here (:func:`scan_board_minima`'s
    ``min_pad_clearance_override``)."""
    ovr = [pad.local_clearance for fp in pcb.footprints.values() for pad in fp.pads
           if (getattr(pad, "local_clearance", 0) or 0) > 0
           and getattr(pad, "pad_type", "") != "np_thru_hole"
           and any(str(l).endswith(".Cu") for l in (getattr(pad, "layers", None) or []))]
    return min(ovr) if ovr else None


def copper_minima(segments=(), vias=()):
    """:func:`scan_board_minima`'s size keys over the given copper only --
    track segments and vias, parsed or the engine's dicts (``width``;
    ``size`` / ``drill``): ``min_track_width``, ``min_via_diameter``,
    ``min_via_drill``, ``min_via_annular_width`` and
    ``min_through_hole_diameter`` (the via drills). The floors of the copper a
    step laid or moved, for a writeback that must not follow copper the step
    never touched (#1578: place_fanout_clearance, which moves caps and at
    most nudges a via)."""
    def _get(o, k):
        return o.get(k) if isinstance(o, dict) else getattr(o, k, None)
    out = {}
    widths = [_get(s, 'width') for s in segments or ()
              if not _get(s, 'graphic') and (_get(s, 'width') or 0) > 0]
    if widths:
        out["min_track_width"] = min(widths)
    # #1842: a micro via is no statement about the via or hole minimums
    drilled = [(_get(v, 'size') or 0.0, _get(v, 'drill') or 0.0) for v in vias or ()
               if _get(v, 'via_type') != 'micro']
    sizes = [s for s, _d in drilled if s]
    drills = [d for _s, d in drilled if d]
    if sizes:
        out["min_via_diameter"] = min(sizes)
    if drills:
        out["min_via_drill"] = min(drills)
        out["min_through_hole_diameter"] = min(drills)
    # ... nor its ring: the micro via rule holds it (`micro_via_floors`)
    rings = [(s - d) / 2.0 for s, d in drilled if s and d and s > d]
    if rings:
        out["min_via_annular_width"] = min(rings)
    return out


#: Our own rule at the board's edge (:func:`write_edge_rule`), and the line over it in the file
EDGE_RULE = 'kicad_routing_tools copper off the edge'
EDGE_RULE_NOTE = ('Written by KiCadRoutingTools (docs/utilities.md, "The board\'s edge"): tracks, vias and pours keep what a fab mills at; '
                  "the pads keep the project's own distance.")


def edge_rule_beside(pcb_path):
    """What :data:`EDGE_RULE` beside the board asks between its edge and tracks, vias and pours (mm), None without one"""
    if not pcb_path:
        return None                     # (a live board that was never saved)
    try:
        with open(os.path.splitext(pcb_path)[0] + '.kicad_dru', encoding='utf-8') as fh:
            text = fh.read()
    except (OSError, ValueError):
        return None
    span = _rule_block(text, EDGE_RULE)
    m = span and re.search(r'\(min\s+([0-9.]+)\s*mm\)', text[span[0]:span[1]])
    return float(m[1]) if m else None


def _of_kicads_own(declared, there):
    """Is a project's edge distance none of its designer's: left out, or KiCad's factory value beside our rule? KiCad writes that one into a silent project when it saves"""
    from fab_tiers import KICAD_FACTORY_RULES
    return declared is None or there is not None and abs(declared - KICAD_FACTORY_RULES['min_copper_edge_clearance']) < _FLOOR_EPS


def edge_asked_of_us(pcb_path, declared):
    """What the board asks between its edge and what a step lays (mm): ``declared``, its project's value, None for nothing, or that of our own rule beside it, whichever is
    more (the project's may have been raised since). None where neither says anything. Every step reads it so, as it read the project's while that held the fab's minimum"""
    there = edge_rule_beside(pcb_path)
    return declared if there is None else there if _of_kicads_own(declared, there) else max(declared, there)


def put_edge_rule(pcb_path, mm):
    """:data:`EDGE_RULE` at ``mm`` in the `.kicad_dru` beside the board, before every rule of the board's own, so that each of those wins over it; out of it for None"""
    put_rule(pcb_path, EDGE_RULE, None if mm is None else "(condition \"A.Type == 'Track' || A.Type == 'Via' || A.Type == 'Zone'\")",
             {'edge_clearance': mm}, before_all=EDGE_RULE_NOTE)


def write_edge_rule(pcb_path, declared, verbose=True):
    """WHAT WE LAY KEEPS THE FAB'S MINIMUM FROM THE BOARD'S EDGE (:func:`fab_edge_floor`, 0.20 mm), whatever the project says of it, and KiCad has to
    grade and fill it so (#441). The project's own value cannot say that: KiCad grades the pads the board came with by it as well, and a designer who puts
    a card's fingers 0.1 mm from the edge declares 0.1, or 0 for no check at all. With 0.2 written there KiCad named 1021 of such pads on 37 of 234
    boards (#2319). So the project stays as it is and a rule for tracks, vias and pours stands beside the board (:func:`put_edge_rule`) where the project
    asks less, and where it says nothing: KiCad's own 0.5 would name what we lay between the two. ``declared``: the project's value, None for nothing.
    Where the project asks enough the rule is taken out again. True where the file changed"""
    fab, there = fab_edge_floor(pcb_path), edge_rule_beside(pcb_path)
    silent = _of_kicads_own(declared, there)
    mm = fab if fab > 0 and (silent or declared < fab - _FLOOR_EPS) else None
    if not pcb_path or mm == there:
        return False
    put_edge_rule(pcb_path, mm)
    if verbose:
        print(f"  Board's edge: tracks, vias and pours keep {mm:g} mm from it by the rule '{EDGE_RULE}' in "
              f"{os.path.basename(os.path.splitext(pcb_path)[0])}.kicad_dru; the project "
              + ('says nothing of it' if silent else f'keeps its {declared:g} mm') + ", which the board's own pads are graded by" if mm is not None else
              f"  Board's edge: the project asks {declared:g} mm of everything, so the rule '{EDGE_RULE}' is taken out")
    return True


# --- Shared logic (front-end-agnostic) ------------------------------------
# Both the CLI file-edit path and the GUI pcbnew-API path call these, so the two
# front-ends compute the same DRC floors and differ only in how they apply them
# (issue #160 CLI/GUI-parity rule).

def compute_targets(clearance=None, hole_clearance=None, hole_to_hole=None,
                    edge_clearance=None, track_width=None, via_diameter=None,
                    via_drill=None, minima=None, copper_holes=True,
                    override_floor=None):
    """Map KiCad rule keys -> target floor (mm) from the routing parameters.
    Each value, when given, becomes a floor; sizes fall back to the board's
    smallest such object (``minima`` from :func:`scan_board_minima`) when the
    param is None. Keys absent from the result => leave that rule alone.

    ``override_floor`` (#2244): the ``rules.min_clearance`` the step's rule
    resolver floored every pad clearance override at (KiCad floors it there
    too), or None when the board declared none. The router never laid copper
    nearer an override than that, so the #530 cap stops at it.

    ``copper_holes`` False: the step laid no track or via (a bare pour,
    :func:`plane_fix_kwargs`), so no copper of its own sits at copper
    clearance from a hole and the copper-to-hole floor does NOT follow
    ``clearance`` -- only an explicit ``hole_clearance`` is written (#1319).

    One key is NOT a rule: ``class_clearance`` (#900), the net-class clearance,
    which is the routed value and never carries the ``min_clearance`` caps.
    ``_RULE_KEYS`` is what keeps it out of the project's rule map; read it with
    :func:`_class_clearance`."""
    minima = minima or {}
    if _rules_are_promised() and not isinstance(minima, RunMinima):
        # --escalation off: a scan of the whole board holds the input's own
        # objects, which must not lower a declared rule. Only the #530
        # pad-override cap stays (the run routed at the override); the
        # floors follow the explicit sizes this run asked for.
        minima = RunMinima({k: v for k, v in minima.items()
                            if k == "min_pad_clearance_override"})
    targets = {}
    if clearance is not None:
        targets["min_clearance"] = clearance
        # The NET-CLASS clearance, deliberately a SEPARATE key from the rule
        # floor and never capped (#900). They are different quantities: the
        # rule is an absolute floor KiCad applies underneath everything, the
        # class is the clearance requirement the board was routed to. Read it
        # through _class_clearance(), never by reaching for "min_clearance".
        targets["class_clearance"] = clearance
        # #530: never above the smallest pad clearance override the router
        # honoured -- KiCad floors an override at min_clearance (measured), so
        # a higher floor would flag copper routed correctly at the override.
        # rules.min_clearance is only a floor; the class clearances carry the
        # real requirement, so this costs nothing -- TRUE ONLY BECAUSE the cap
        # stops here. Until #900 it reached the Default class as well, so one
        # part carrying a 2 mil library override turned a requested 0.15 into
        # a 0.0508 mm board (run 25, esp_prog: C1/C3/Q1/Q2/U2 from OLIMEX).
        _ovr = minima.get("min_pad_clearance_override")
        # #2244: an override below the board's own minimum was never routed
        # at -- the resolver floors it at that minimum, as KiCad does -- so it
        # is no reason to lower the board's rule beneath it
        if _ovr is not None and isinstance(override_floor, (int, float)) \
                and override_floor > _ovr:
            _ovr = float(override_floor)
        if _ovr is not None and _ovr > 0 and clearance > _ovr:
            targets["min_clearance"] = round(float(_ovr), 6)
    # Hole/copper clearance: explicit value, else the copper-clearance floor
    # when the step drew copper that sits at it (copper_holes).
    hole_clr = (hole_clearance if hole_clearance is not None
                else clearance if copper_holes else None)
    if hole_clr is not None:
        targets["min_hole_clearance"] = hole_clr
    if hole_to_hole is not None:
        targets["min_hole_to_hole"] = hole_to_hole
    # Edge: 0.0 means "no edge clearance was enforced" (the CLI default), NOT
    # "lower the rule to zero" -- writing 0.0 erased the board's own
    # min_copper_edge_clearance so neither KiCad nor check_drc could grade the
    # rule the design demands (issue #338, core1106_cam's 0.5 -> 0.0 clobber).
    # Only a declared rule is lowered to it, and none is raised, not to the
    # fab's minimum either: that one is asked of what we lay by a rule of its
    # own (write_edge_rule).
    if edge_clearance and edge_clearance > 0:
        targets["min_copper_edge_clearance"] = round(float(edge_clearance), 6)

    # Size minima: take the SMALLER of the routing param and the smallest such
    # object already on the board. A multi-step chain leaves thinner tracks /
    # smaller vias from earlier steps than the current step's param (e.g. a 0.25
    # VREF-repair pass over a board that already has 0.127 USB tracks), so a floor
    # set to just this step's param flags that earlier copper. The DRC floor must
    # sit at or below the smallest object physically present.
    def _floor(param, scanned):
        vals = [v for v in (param, scanned) if v is not None]
        return min(vals) if vals else None
    tw = _floor(track_width, minima.get("min_track_width"))
    if tw is not None:
        targets["min_track_width"] = tw
        # Min copper WEB (#505). KiCad's connection_width rule grades the
        # narrowest copper joining two areas, so a web floor left ABOVE the
        # track floor condemns copper we deliberately routed: a track IS the
        # web wherever it is the sole connection. Left unclamped this was the
        # single largest DRC number in the corpus and none of it was real --
        # ulx5m_gatemate's stock 0.127 web rule against its 0.0889 routed floor
        # flagged 4749 items (13495 of its 14515 tracks sit under 0.127);
        # clamped to the routed floor the same board grades 2, with every other
        # DRC count unchanged. Same principle as the clearance ceiling (#439):
        # grade what was actually built, not the stock aspiration.
        # ONLY-LOWER, like every floor here (apply_* enforces it), and never
        # TURNS THE CHECKER ON: a board with no min_connection (or 0) has
        # KiCad's connection_width check disabled, and enabling it would invent
        # a constraint the author never asked for. See the guard in
        # apply_targets_to_project.
        targets["min_connection"] = tw
    vd = _floor(via_diameter, minima.get("min_via_diameter"))
    if vd is not None:
        targets["min_via_diameter"] = vd
    dr = _floor(via_drill, minima.get("min_through_hole_diameter"))
    if dr is not None:
        targets["min_through_hole_diameter"] = dr
    # VIA-only drill floor, kept SEPARATE from min_through_hole_diameter above.
    # That one is KiCad's board constraint and correctly spans every hole on the
    # board, PADS INCLUDED. The net-class ``via_drill`` field is a different
    # quantity -- the size KiCad draws a NEW VIA at -- and a through-hole pad's
    # drill says nothing about it. Sourcing the class field from the pad-inclusive
    # minimum let one 0.25mm pad drill rewrite every class's via_drill from 0.3 to
    # 0.25, i.e. BELOW the board's own HARD via spec, on a board whose smallest
    # placed via drill was 0.3 (test-board, HW-TB-PCB08).
    vdr = _floor(via_drill, minima.get("min_via_drill"))
    if vdr is not None:
        targets["min_via_drill"] = vdr
    if "min_via_annular_width" in minima:
        targets["min_via_annular_width"] = minima["min_via_annular_width"]
    return targets


def severity_plan(keep_courtyards=False, keep_mask=False, keep_footprint=False,
                  keep_thermal=False, extra_ignore=()):
    """Desired severity per DRC category: {category -> 'ignore' | 'warning'}.
    Applied with only-loosen semantics by the apply_* functions.

    Run-6: `courtyards_overlap` demotes to WARNING, never ignore. The old
    ignore GAGGED KiCad on the one check that catches a stacked part (run 5
    shipped C14-on-R14 with a project file whose severities silenced
    kicad-cli's own courtyards_overlap error). Warning keeps a routed
    board's exit green (the routing checks stay the gate) while the pair
    remains VISIBLE to any reader of the report; check_assembly is the
    blocking arbiter with its class waivers. The other courtyard-shape
    categories (malformed etc.) stay ignore -- library noise, not
    placement facts."""
    plan = {}
    for cat in extra_ignore:
        plan[cat] = "ignore"
    if not keep_courtyards:
        for cat in COURTYARD_CATS:
            plan[cat] = "ignore"
        plan["courtyards_overlap"] = "warning"
    if not keep_mask:
        for cat in MASK_CATS:
            plan[cat] = "ignore"
    if not keep_footprint:
        for cat in FOOTPRINT_CATS:
            plan[cat] = "ignore"
    if not keep_thermal:
        for cat in WARNING_CATS:
            plan[cat] = "warning"
    return plan


def apply_targets_to_project(proj: dict, targets: dict, sev_plan: dict,
                             ignore_current_warnings=False,
                             diff_pair_gap=None, diff_pair_width=None,
                             clamp_nondefault_netclasses=False,
                             class_ceiling=None, class_descents=None,
                             lowered_classes=None, ordinary=None):
    """Apply the floors + severity plan to a parsed ``.kicad_pro`` dict, only
    ever loosening (lowering a constraint / lowering a severity rank), never
    tightening. Returns a list of human-readable change strings.
    ``ordinary``: `list_nets.board_ordinary_clearance` of the board, for a writer
    that has one (the project alone tells the Default class's).

    ``diff_pair_gap`` / ``diff_pair_width`` are accepted for signature
    compatibility and IGNORED (#842): they are net-class draw defaults, and a
    routing step never writes those -- lowering them was the #842 ratchet.

    ``clamp_nondefault_netclasses`` clamps the NON-Default net classes'
    clearance/track/via floors DOWN to the routed values. The real entry points
    (``fix_project_for_output`` and the CLI) default it ON (#439) because stock net
    classes are largely ASPIRATIONAL: corpus and real boards route below them (even
    the human-routed references violate their own class -- zynq has 499 clearance
    violations at its 0.2 class, routed ~0.1), so keeping the stock class in the
    output manufactures phantom sub-class DRC on copper that was routed correctly at
    the fab floor. The router honors min(class, --clearance-ceiling) in-run and the writeback
    records that same floor, so KiCad grades exactly what was routed. Passing False
    (the caller routed without --clearance-ceiling, i.e. it HONORED the classes)
    PRESERVES the original class spec. The Default-class /
    rules.min_clearance write below is UNRELATED to this flag and stays: it records
    the actual ROUTING clearance (the router's config.clearance), only-lowering so a
    board routed tighter than its stock Default class does not storm."""
    from fab_tiers import ORDINARY_KEY, asks_more, ordinary_clearance
    EPS = 1e-9
    if ordinary is None:
        ordinary = ordinary_clearance(proj)

    def note_ordinary():
        """Before a class is lowered: what the board asked of its ordinary nets,
        by which every later step tells a class that asks more"""
        if ordinary is not None:
            proj.setdefault("kicad_routing_tools", {}).setdefault(ORDINARY_KEY, round(ordinary, 6))
    ds = proj.setdefault("board", {}).setdefault("design_settings", {})
    rules = ds.setdefault("rules", {})
    sev = ds.setdefault("rule_severities", {})
    changes = []
    # The copper-to-hole rule before this writer: what the descent ladder
    # resolved from it is recorded below when the rule is left under it.
    _hole_before = rules.get("min_hole_clearance")
    _hole_before = (float(_hole_before) if isinstance(_hole_before, (int, float))
                    and not isinstance(_hole_before, bool) else None)

    for key, target in targets.items():
        if key not in _RULE_KEYS:
            continue          # #900: class_clearance is not a KiCad rule name
        if target is None:
            continue
        target = round(float(target), 6)
        cur = rules.get(key)
        if key in REPO_RULE_KEYS:
            # A repo-private rule KiCad's save may have dropped: decide on the
            # records' copy too, and keep that copy in step with the rule.
            cur = _effective_rules(proj).get(key)
            if cur is None or cur > target + EPS:
                changes.append(f"rules.{key}: {cur} -> {target} mm")
                rules[key] = target
                proj.setdefault("kicad_routing_tools", {}).setdefault(
                    REPO_RULES_KEY, {})[key] = target
            continue
        # Min copper WEB (#505): only ever LOWER an existing, ENABLED rule.
        # KiCad's connection_width checker is off at 0 (and absent means 0), so
        # writing a value where the board had none would switch on a check the
        # author never enabled -- the opposite of this function's only-loosen
        # guarantee, even though the number itself is a loosening.
        if key == "min_connection" and not cur:
            continue
        if key == "min_copper_edge_clearance" and cur is None:
            continue    # a project that says nothing of it stays silent (write_edge_rule)
        if cur is None or cur > target + EPS:        # lower only; never raise
            changes.append(f"rules.{key}: {cur} -> {target} mm")
            rules[key] = target

    # A copper-to-hole rule this writer leaves under the hole clearance the
    # descent ladder resolved is the writeback's value, not a declaration:
    # recorded, so the next step prefers the ring this one did (on a board
    # that declared nothing, the factory 0.25 -- a value no origin carries).
    if targets.get("min_hole_clearance") is not None:
        _ns = proj.setdefault("kicad_routing_tools", {})
        if _store_hole_ring_record(_ns, hole_ring_record(
                _ns, _hole_before, rules.get("min_hole_clearance"),
                _origin_hole_clearance(_ns))):
            from fab_tiers import HOLE_RING_RECORD_KEY
            changes.append(f"kicad_routing_tools.{HOLE_RING_RECORD_KEY}: "
                           + ("recorded" if HOLE_RING_RECORD_KEY in _ns
                              else "dropped (the rule is the board's own)"))
        if not _ns:
            proj.pop("kicad_routing_tools", None)

    # KiCad enforces copper clearance PER NET CLASS (rules.min_clearance alone
    # does not relax it), so keep the Default class at the floor too -- creating
    # a COMPLETE one if the project has none (a sparse class is ignored by KiCad,
    # which then falls back to the stock 0.2 mm default).
    # ONLY clearance. track_width / via_diameter / via_drill / diff_pair_* are
    # draw defaults (see _NETCLASS_WRITABLE_FIELDS) and are never written by a
    # routing step: lowering them was the #842 ratchet. ``diff_pair_gap`` /
    # ``diff_pair_width`` are still accepted for signature compatibility and
    # ignored.
    # The ROUTED clearance, not the capped rule floor (#900): see
    # _class_clearance. Reading "min_clearance" here is what turned a requested
    # 0.15 into a 0.0508 board on any part carrying a 2 mil pad override.
    nc_map = {"clearance": _class_clearance(targets)}
    net_settings = proj.setdefault("net_settings", {})
    net_settings.setdefault("meta", {"version": 0})  # KiCad needs this to read classes
    classes = net_settings.setdefault("classes", [])
    default_cls = next((c for c in classes if c.get("name") == "Default"), None)
    if default_cls is None and any(v is not None for v in nc_map.values()):
        default_cls = dict(_DEFAULT_NETCLASS)
        # Born at the ROUTED clearance, not at the template's stock 0.2 then
        # lowered (#900). Nothing is being loosened away here -- the project
        # had no class at all -- and the only-lower loop below cannot RAISE the
        # template value, so a board routed at 0.3 used to be handed a 0.2
        # class it violates everywhere.
        if nc_map.get("clearance") is not None:
            default_cls["clearance"] = round(float(nc_map["clearance"]), 6)
        classes.insert(0, default_cls)
        changes.append(f"net_class[Default]: created (project had none), "
                       f"clearance {default_cls['clearance']} mm")
    if default_cls is not None:
        for field, target in nc_map.items():
            if target is None:
                continue
            target = round(float(target), 6)
            cur = default_cls.get(field)
            # A declared 0 is UNSET, not a floor of zero: KiCad writes 0 for
            # "not configured" and then grades the class at rules.min_clearance.
            # This branch read it as "already below the target" and left it,
            # so a project whose Default class was never configured (the
            # human-routed originals the bench boards descend from) shipped
            # every chain step with clearance 0.0 -- which route.py pins up to
            # the fab floor and the GUI replaces with its Min Clearance
            # control's default, 0.25 on copper routed at 0.1. The same rule
            # every reader in this module applies (project_copper_clearance:
            # "None if unset or 0").
            if cur is not None and cur <= EPS:
                cur = None
            if cur is None or cur > target + EPS:
                changes.append(f"net_class[Default].{field}: {cur} -> {target} mm")
                if cur is not None:
                    note_ordinary()
                default_cls[field] = target
    # NON-Default classes (#295 follow-up; ON by default since #439): stock net
    # classes are largely aspirational, so copper routed at the real fab floor
    # (min(class, --clearance-ceiling)) would storm KiCad's per-net-class DRC if the
    # output kept the stock class. Clamp each non-Default class DOWN to the routed
    # values so grading matches the copper. clamp=False (the caller routed WITHOUT
    # --clearance-ceiling, honoring the classes) preserves the original class rules.
    # #1492: each class is clamped to the CEILING the step was given --
    # min(class, ceiling), the value the router priced it at -- not to the
    # Default class's routed clearance, which a descent on one Default net
    # dragged every class down to; a descent on the class's OWN net lowers it
    # further, and is returned in `lowered_classes` to be recorded.
    if clamp_nondefault_netclasses:
        for cls in classes:
            if cls is default_cls or not isinstance(cls, dict) or asks_more(cls.get("clearance"), ordinary, cls.get("name")):
                continue
            cname = cls.get("name", "?")
            for field, routed in nc_map.items():
                if field not in _NONDEFAULT_CLAMP_FIELDS:
                    continue
                target = nondefault_class_target(cname, routed, class_ceiling,
                                                 class_descents)
                if target is None:
                    continue
                target = round(float(target), 6)
                cur = cls.get(field)
                if cur is not None and cur > target + EPS:
                    changes.append(f"net_class[{cname}].{field}: {cur} -> {target} mm")
                    note_ordinary()
                    d = (class_descents or {}).get(cname)
                    if lowered_classes is not None and d is not None \
                            and target <= d[0] + EPS:
                        frm = min(float(cur), class_ceiling) \
                            if class_ceiling is not None else float(cur)
                        if target < frm - EPS:
                            lowered_classes[cname] = (frm, target, d[1])
                    cls[field] = target

    def loosen_severity(cat, level):
        cur = sev.get(cat, "error")  # KiCad's default severity is "error"
        if _SEV_RANK.get(level, 2) < _SEV_RANK.get(cur, 2):
            changes.append(f"severity[{cat}]: {sev.get(cat)} -> {level}")
            # #856: a severity change is reversible only if the previous value
            # survives. Record it once (the FIRST writer's value, so a chain of
            # steps keeps the author's setting, not an intermediate one).
            saved = proj.setdefault("kicad_routing_tools", {}) \
                        .setdefault("saved_severities", {})
            if cat not in saved:
                saved[cat] = sev.get(cat, "error")
            sev[cat] = level

    if ignore_current_warnings:
        for cat, s in list(sev.items()):
            if s == "warning":
                loosen_severity(cat, "ignore")
    for cat, level in sev_plan.items():
        loosen_severity(cat, level)
    return changes


def add_drc_fix_args(parser, *, include_no_fix=True):
    """Add the post-route DRC-settings-fix CLI options shared by the routing
    front-ends (``route.py`` / ``route_diff.py`` / ``route_planes.py`` /
    ``repair_planes.py`` / ``bga_fanout`` / ``qfn_fanout``, and this script's
    own CLI). Wiring a new shared DRC-fix flag in here
    adds it to all of them at once; pair with :func:`drc_fix_kwargs` to forward the
    parsed values into :func:`fix_project_for_output`.

    ``include_no_fix=False`` omits ``--no-fix-drc-settings`` (the standalone
    ``fix_kicad_drc_settings`` script always fixes, so the flag is meaningless there)."""
    g = parser.add_argument_group("DRC settings (post-route, issue #160)")
    if include_no_fix:
        g.add_argument("--no-fix-drc-settings", action="store_true",
                       help="Do not adjust the output's .kicad_pro DRC constraints to match the "
                            "routed clearances/sizes afterwards. By default the written project's "
                            "Board Setup floors are loosened to the routed values so KiCad's DRC "
                            "only flags genuine problems.")
    g.add_argument("--relax-drc-severities", action="store_true",
                   help="ALSO lower the project's DRC severities for the non-routing "
                        "categories (courtyard shapes, solder-mask bridges, footprint/"
                        "library issues incl. annular_width -> ignore; starved_thermal -> "
                        "warning; courtyards_overlap -> warning). OFF by default (#856): a "
                        "routing step never changes what the project counts as a "
                        "violation unless asked. Each change is logged and the previous "
                        "value is kept under kicad_routing_tools.saved_severities.")
    g.add_argument("--keep-thermal", action="store_true",
                   help="Only with --relax-drc-severities (the standalone script's "
                        "--relax-severities): leave starved_thermal at its current severity "
                        "instead of lowering it to warning. Without it a routing step does "
                        "not touch DRC severities, so this does nothing.")
    g.add_argument("--enable-used-layers", action="store_true",
                   help="Add any layer the board uses but that is missing from its (layers) table "
                        "back into the .kicad_pcb, so KiCad shows it as selectable and stops "
                        "flagging item_on_disabled_layer. OFF by default (it edits the board, not "
                        "just DRC settings).")
    return parser


def drc_fix_kwargs(args):
    """Map args parsed via :func:`add_drc_fix_args` to :func:`fix_project_for_output`
    keyword arguments (the shared DRC-fix flags only -- per-script routing floors
    like clearance/track/via are passed separately by each caller)."""
    # #439/#530: clamp NON-Default classes to the routed clearance whenever the
    # caller routed with --clearance-ceiling (args._clamp_netclasses, set by the
    # route / route_diff / plane mains); without it the classes were honored in
    # full, so the writeback preserves them. Callers that do not set the
    # attribute (fanout, standalone runs) clamp by default -- the safe choice, since
    # clamping only ever lowers the output class to the copper actually routed.
    clamp = getattr(args, "_clamp_netclasses", True)
    # #1492: the ceiling itself, so each class lands at min(class, ceiling) --
    # what the router priced it at -- not at the routed Default clearance.
    # None (a fanout front routing every net at one scalar, a standalone
    # run): the classes are clamped to the routed value, as before.
    return dict(keep_thermal=args.keep_thermal, enable_layers=args.enable_used_layers,
                relax_severities=getattr(args, "relax_drc_severities", False),
                clamp_nondefault_netclasses=clamp,
                class_ceiling=getattr(args, "_clearance_ceiling", None) if clamp else None)


#: The project record of a Default class clearance an AUTOMATIC descent
#: lowered (#1160), under ``kicad_routing_tools``: ``{from, to, nets}``.
CLASS_CLEARANCE_RELAXED_KEY = "class_clearance_relaxed"
#: #1492: the same record for the NON-Default classes, ``{class: {from, to,
#: nets}}``: a class lowered below min(class, ceiling) by a descent on one
#: of its own nets.
CLASS_CLEARANCE_RELAXED_CLASSES_KEY = "class_clearance_relaxed_classes"


def nondefault_class_descents(pcb_path):
    """``{class: (delivered, [nets])}`` for each NON-Default net class one of
    whose nets this step routed below the clearance it asked for (#1492): the
    run's ``design_rules`` ``clearance`` rows (fab_tiers.note_narrowing), each
    net mapped to its classes through the project beside ``pcb_path``
    (`list_nets.net_class_memberships`, the resolver the router prices by).
    ``delivered`` is the class's lowest. {} when nothing descended."""
    try:
        from fab_tiers import escalation_summary
        rows = [r for r in escalation_summary().get("narrowed") or ()
                if r.get("kind") == "clearance"
                and float(r["delivered"]) < float(r["requested"]) - _FLOOR_EPS]
    except Exception:                                        # noqa: BLE001
        return {}
    if not rows or not pcb_path:
        return {}
    # one key per row: its net id, or a stand-in for a row that names the
    # net only
    keyed = [(r.get("net") if r.get("net") is not None else -1 - i, r)
             for i, r in enumerate(rows)]
    names = {k: r.get("net_name") for k, r in keyed if r.get("net_name")}
    try:
        from list_nets import net_class_memberships
        member = net_class_memberships(pcb_path, names)
    except Exception:                                        # noqa: BLE001
        return {}
    out = {}
    for nid, r in keyed:
        for c in member.get(nid) or ():
            if c == "Default":
                continue
            d, nets = out.get(c, (float("inf"), []))
            out[c] = (min(d, float(r["delivered"])),
                      sorted(set(nets) | {r.get("net_name") or f"net {nid}"}))
    return out


def nondefault_class_target(cname, routed, ceiling=None, descents=None):
    """The clearance a NON-Default class is clamped DOWN to (#1492): the
    ceiling the step was given (min(class, ceiling), the router's own
    pricing), else -- a caller that knows no ceiling, a fanout front routing
    every net at one scalar -- the routed clearance, as before; either
    lowered to the class's own descent (`nondefault_class_descents`)."""
    t = ceiling if ceiling is not None else routed
    d = (descents or {}).get(cname)
    if d is not None and (t is None or d[0] < t):
        t = d[0]
    return t


def record_nondefault_class_descents(proj, lowered):
    """Store ``{class: {from, to, nets}}`` for the classes a descent lowered
    (#1492) under ``kicad_routing_tools``, carrying an earlier step's record
    forward (its ``from`` and nets kept). True when it changed."""
    if not lowered:
        return False
    ns = proj.setdefault("kicad_routing_tools", {})
    rec = dict(ns.get(CLASS_CLEARANCE_RELAXED_CLASSES_KEY) or {})
    for c, (frm, to, nets) in lowered.items():
        old = rec.get(c) or {}
        rec[c] = {"from": round(max(float(old.get("from") or 0.0), frm), 6),
                  "to": round(to, 6),
                  "nets": sorted(set(old.get("nets") or ()) | set(nets))}
    ns[CLASS_CLEARANCE_RELAXED_CLASSES_KEY] = rec
    return True


def nondefault_class_descent_disclosure(lowered):
    """The lines naming each NON-Default class a descent lowered (#1492)."""
    out = []
    for c, (frm, to, nets) in sorted((lowered or {}).items()):
        who = ", ".join(nets[:6]) + (f" (+{len(nets) - 6} more)" if len(nets) > 6 else "")
        out.append(f"  NET CLASS {c} CLEARANCE LOWERED BY A DESCENT -- {frm:g} -> "
                   f"{to:g} mm: an automatic clearance descent on {who} routed "
                   f"below the {frm:g} mm this class was routed at; KiCad grades "
                   f"the class at {to:g} from here on")
    return out


def record_class_clearance_descent(proj: dict, class_before):
    """``(record, lowered_here)``: did this step's AUTOMATIC clearance descent
    lower the project's Default class below what the step asked for?

    The writeback stores the run's smallest clearance as the Default CLASS
    (the ratchet #489 keeps), so one net a rescue reconnected at 0.2567 turns
    a 0.3 class into 0.2567, and every later step that reads the project
    routes EVERY Default net there -- complex_hierarchy's step 2 then shipped
    16 pad-segment grazes at the authored 0.3, while every checker graded the
    new class and read clean. A class lowered by the step's own request
    (``--clearance``, ``--clearance-ceiling``) is a decision, not this: the
    test is against the clearance the descent rows say the step ASKED for
    (``design_rules`` ``clearance`` rows, fab_tiers.note_narrowing), never
    against the class the project had.

    Records ``{from, to, nets}`` under ``kicad_routing_tools`` and carries an
    earlier step's record forward (its ``from`` and nets are kept), so a later
    step and ``check_complete --authored-from`` still see it."""
    from fab_tiers import escalation_summary, project_default_class_clearance
    kr = proj.get("kicad_routing_tools") or {}
    rec = dict(kr.get(CLASS_CLEARANCE_RELAXED_KEY) or {})
    after = project_default_class_clearance(proj)
    try:
        rows = [r for r in escalation_summary().get("narrowed") or ()
                if r.get("kind") == "clearance"]
    except Exception:                                        # noqa: BLE001
        rows = []
    if not rows or after is None:
        return (rec or None), False
    asked = max(float(r["requested"]) for r in rows)
    # Only a class THIS step lowered, and only below what it asked for.
    lowered = class_before is None or after < float(class_before) - _FLOOR_EPS
    if not lowered or after >= asked - _FLOOR_EPS:
        return (rec or None), False
    names = {r.get("net_name") or f"net {r.get('net')}" for r in rows
             if float(r["delivered"]) < asked - _FLOOR_EPS}
    # `from` is what the class would read without the descent: the request,
    # or the class itself when the request sat above it.
    base = asked if class_before is None else min(asked, float(class_before))
    rec = {"from": round(max(float(rec.get("from") or 0.0), base), 6),
           "to": round(after, 6),
           "nets": sorted(set(rec.get("nets") or ()) | names)}
    proj.setdefault("kicad_routing_tools", {})[CLASS_CLEARANCE_RELAXED_KEY] = rec
    return rec, True


def pad_override_floor_record(records, rule_before, rule_after, uncapped):
    """The :data:`fab_tiers.PAD_OVERRIDE_FLOOR_KEY` record a writeback leaves
    (#1369), or None when ``rules.min_clearance`` is the board's own.

    ``rule_before`` / ``rule_after``: the rule before and after this writer
    lowered it (mm; None / 0 = undeclared). ``uncapped``: what the writer
    would have written WITHOUT the #530 pad-override cap and the #498
    ``.kicad_dru`` cap -- its routed clearance. A dru rule binds only the
    items its condition names, and those route at the rule whatever the
    escalation, so its value is not a minimum the board declares for every
    other net (#2060). The board's own minimum after the write is the smaller
    of the board's minimum before it (unmasked through an earlier record) and
    ``uncapped``; a rule below that was lowered for a pad override or a dru
    rule only, and is recorded so ``--escalation board`` reads the board's
    value instead."""
    from fab_tiers import board_declared_min_clearance

    def _pos(v):
        return float(v) if isinstance(v, (int, float)) and v > 0 else None
    before = _pos(rule_before)
    if before is not None:
        before = _pos(board_declared_min_clearance(before, records))
    vals = [v for v in (before, _pos(uncapped)) if v is not None]
    after = _pos(rule_after)
    if not vals or after is None:
        return None
    board = min(vals)
    if after < board - 5e-6:      # 5 nm: a live rule is held in whole nm
        return {"rule": round(after, 6), "board": round(board, 6)}
    return None


def record_pad_override_floor(proj: dict, rule_before, uncapped) -> bool:
    """File writeback half of :func:`pad_override_floor_record`: store (or
    drop) the record in ``proj``'s ``kicad_routing_tools`` after the rules
    were applied. True when the record changed. Called only by a writer that
    wrote a ``min_clearance`` target (``uncapped`` not None)."""
    from fab_tiers import PAD_OVERRIDE_FLOOR_KEY
    ns = proj.get("kicad_routing_tools")
    ns = ns if isinstance(ns, dict) else {}
    after = (((proj.get("board") or {}).get("design_settings") or {})
             .get("rules") or {}).get("min_clearance")
    rec = pad_override_floor_record(ns, rule_before, after, uncapped)
    old = ns.get(PAD_OVERRIDE_FLOOR_KEY)
    if rec == old or (rec is None and old is None):
        return False
    if rec is None:
        ns.pop(PAD_OVERRIDE_FLOOR_KEY, None)
    else:
        proj.setdefault("kicad_routing_tools", {})[PAD_OVERRIDE_FLOOR_KEY] = rec
    return True


def hole_ring_record(records, rule_before, rule_after, origin=None):
    """The :data:`fab_tiers.HOLE_RING_RECORD_KEY` record a writeback leaves
    after writing ``min_hole_clearance``, or None when the rule it leaves
    says what the descent ladder prefers.

    ``rule_before`` / ``rule_after``: the rule before and after this writer
    (mm; None = undeclared). ``origin``: the chain's ``fab_floor_origin``
    value. The ladder's hole clearance before the write is
    :func:`fab_tiers.ring_hole_clearance` of ``rule_before`` (an earlier
    record unmasked, KiCad's factory value when nothing is declared); a rule
    left below it is the writeback's value, recorded so the next step's
    ladder prefers the same ring this one did, while KiCad, check_drc and
    every obstacle map still read the rule."""
    from fab_tiers import ring_hole_clearance
    if not isinstance(rule_after, (int, float)) or isinstance(rule_after, bool):
        return None
    want = ring_hole_clearance(rule_before, origin, records)
    if float(rule_after) < want - 5e-6:       # 5 nm: a live rule is whole nm
        return {"rule": round(float(rule_after), 6),
                "hole_clearance": round(float(want), 6)}
    return None


def _store_hole_ring_record(ns: dict, rec) -> bool:
    """Put (or drop) ``rec`` in the namespace ``ns``. True when it changed."""
    from fab_tiers import HOLE_RING_RECORD_KEY
    old = ns.get(HOLE_RING_RECORD_KEY)
    if rec == old or (rec is None and old is None):
        return False
    if rec is None:
        ns.pop(HOLE_RING_RECORD_KEY, None)
    else:
        ns[HOLE_RING_RECORD_KEY] = dict(rec)
    return True


def _origin_hole_clearance(ns):
    v = ((ns or {}).get("fab_floor_origin") or {}).get("min_hole_clearance")
    return (float(v) if isinstance(v, (int, float)) and not isinstance(v, bool)
            and v > 0 else None)


def record_live_hole_ring(board, rule_before) -> None:
    """Live-board half of :func:`hole_ring_record`: after a live writer set
    ``m_HoleClearance``, store (or drop) the record in the board's records
    (tool_records -- its project and the board itself), as the file writer
    stores it in the project. ``rule_before`` is the DECLARED rule before the
    writer (None when the board declares none). Best-effort: never raises."""
    try:
        import tool_records
        after = board.GetDesignSettings().m_HoleClearance / 1e6
        ns = tool_records.live_namespace(board)
        rec = hole_ring_record(ns, rule_before, after, _origin_hole_clearance(ns))
        tool_records.update_live_namespace(
            board, lambda n: _store_hole_ring_record(n, rec))
    except Exception:                                           # noqa: BLE001
        pass


def record_live_pad_override_floor(board, rule_before, uncapped) -> None:
    """Live-board half of :func:`pad_override_floor_record`: after a live
    writer set ``m_MinClearance``, store (or drop) the record in the board's
    records (tool_records -- its project and the board itself, the copy
    KiCad's save keeps), as the file writeback stores it in the project.
    ``rule_before`` is the DECLARED rule before the writer (None when the
    board declares none). Best-effort: never raises."""
    if uncapped is None:
        return
    try:
        from fab_tiers import PAD_OVERRIDE_FLOOR_KEY
        import tool_records
        after = board.GetDesignSettings().m_MinClearance / 1e6
        ns = tool_records.live_namespace(board)
        rec = pad_override_floor_record(ns, rule_before, after, uncapped)
        old = ns.get(PAD_OVERRIDE_FLOOR_KEY)
        if rec == old or (rec is None and old is None):
            return

        def _record(n):
            if rec is None:
                n.pop(PAD_OVERRIDE_FLOOR_KEY, None)
            else:
                n[PAD_OVERRIDE_FLOOR_KEY] = dict(rec)
            return True
        tool_records.update_live_namespace(board, _record)
    except Exception:                                           # noqa: BLE001
        pass


def class_clearance_disclosure(rec, lowered_here, class_now=None):
    """The lines that say a Default class clearance was lowered by a descent."""
    if not rec:
        return []
    nets = rec.get("nets") or []
    who = ", ".join(nets[:6]) + (f" (+{len(nets) - 6} more)" if len(nets) > 6 else "")
    frm, to = rec.get("from"), rec.get("to")
    if class_now is not None and class_now >= (frm or 0) - _FLOOR_EPS:
        return []          # the class was raised back since: nothing to say
    if lowered_here:
        head = (f"  DEFAULT CLASS CLEARANCE LOWERED BY A DESCENT -- {frm:g} -> "
                f"{to:g} mm: an automatic clearance descent on {who} routed at "
                f"{to:g} mm, and the writeback stores the run's smallest clearance "
                f"as the Default class.")
    else:
        head = (f"  Default class clearance {class_now if class_now is not None else to:g} "
                f"mm, unchanged by this step but below the {frm:g} mm an earlier "
                f"step asked for: an automatic descent on {who} lowered it.")
    return [head,
            f"    Every later step that reads this project routes EVERY Default "
            f"net at the lower value, and every checker grades against it, so "
            f"the copper reads clean. Pass --clearance {frm:g} to route the "
            f"other nets at {frm:g} again."]


def warn_if_class_clearance_relaxed(input_pcb) -> bool:
    """At the start of a routing step: say so when the input project's Default
    class carries a clearance an earlier step's descent lowered (#1160), since
    an omitted --clearance is about to route every Default net at it."""
    if not input_pcb:
        return False
    try:
        import tool_records
        proj = tool_records.load_project(os.path.splitext(input_pcb)[0] + ".kicad_pro")
        from fab_tiers import project_default_class_clearance
        rec = (proj.get("kicad_routing_tools") or {}).get(CLASS_CLEARANCE_RELAXED_KEY)
        lines = class_clearance_disclosure(rec, False,
                                           project_default_class_clearance(proj))
    except Exception:                                        # noqa: BLE001
        return False
    for line in lines:
        print(line)
    return bool(lines)


def warn_if_missing_project_floor(input_pcb) -> bool:
    """Complain LOUDLY when an input board arrives WITHOUT its sibling ``.kicad_pro`` (#441).

    The ``.kicad_pro`` carries the DRC floor -- the Default-netclass clearance/width the
    board was actually routed to. A bare ``cp board.kicad_pcb copy.kicad_pcb`` that omits
    the sibling ``.kicad_pro`` strands that floor, and the damage comes in two forms:

    1. Phantom DRC. The next routing step reads NO project, resolves its floor from the
       STOCK (looser) netclass, and its writeback stamps that looser floor over copper
       routed tighter -- so KiCad grades correct sub-floor copper as a clearance
       violation (icepi_zero: a dropped 0.09 floor became 0.10 -> 160 phantom grazes).
    2. Front divergence. With no project, the CLI seeds a minimal one pinned to the FAB
       floors while a live pcbnew board carries KiCad's stock defaults -- so the CLI and
       the GUI legitimately route DIFFERENT copper from the same board (the copper-parity
       gate measured 12/8 divergent GND segments from exactly this before its harness
       started staging a project).

    The old single-line text version of this warning scrolled away unread through an
    entire debugging session, hence the banner. It stays a WARNING, not an error: a
    pristine never-routed board legitimately has no project yet, so aborting would
    break first-step runs -- the banner is for the mid-chain copy that lost its floor.

    Returns True iff the project is missing (so callers may also record it in a summary)."""
    if not input_pcb:
        return False
    proj = os.path.splitext(input_pcb)[0] + ".kicad_pro"
    if os.path.isfile(proj):
        return False
    try:
        from terminal_colors import RED, RESET
    except Exception:
        RED = RESET = ""
    bar = "!" * 74
    print(f"{RED}{bar}\n"
          f"!! NO .kicad_pro NEXT TO '{os.path.basename(input_pcb)}' (#441)\n"
          f"!!\n"
          f"!! The sibling project carries the board's DRC floor. Without it this\n"
          f"!! step resolves clearances from the STOCK netclass, which can be LOOSER\n"
          f"!! than the copper already on the board:\n"
          f"!!   - KiCad will then report phantom sub-clearance DRC on correct copper\n"
          f"!!   - CLI and GUI runs will route DIFFERENT copper from this same board\n"
          f"!!\n"
          f"!! If this board was copied or renamed, bring its .kicad_pro along:\n"
          f"!!   python3 py_router/copy_board.py src.kicad_pcb dst.kicad_pcb\n"
          f"!! (Ignore only if this is a pristine board that has never been routed.)\n"
          f"{bar}{RESET}")
    return True


def apply_routed_floors(board_pcb: str, clearance=None, hole_clearance=None,
                        edge_clearance=None, clamp_nondefault_netclasses=False,
                        verbose=False, record=True):
    """Set ``board_pcb``'s sibling ``.kicad_pro`` to the COPPER floors this run
    routed to, MID-RUN, so anything that grades the board before ``main()``'s
    authoritative writeback sees the floors the board will actually SHIP with.

    Why (#650). The plane finalize's oracle audits ``output_file`` while its
    sibling project is still the one :func:`seed_project_for_output` copied from
    the INPUT -- so the audit fills the pours at the input's *declared* floors
    while the shipped board is graded at the *clamped* ones. Measured on
    orangecrab (``runs_set3``, identical copper, only the staged project
    varied): 57 unconnected links under the input's project vs 46 under the
    written-back one -- GND 19 vs 11 -- and ``rules.min_hole_clearance``
    (0.25 -> 0.0889) accounted for ALL of it, because the zone filler pulls
    copper back from every drill by that rule. The audit's extra links are
    phantom, and kicad-cli is the DEMAND gate of the #648 source union, so they
    become junk welds in the longest leg of the chain.

    COPPER floors only -- clearance / hole-to-copper, the net classes that
    follow them, and copper-to-edge, which is what changes zone fill. The
    rule by which our copper keeps the fab's distance from the edge goes in
    beside the board here as well (:func:`write_edge_rule`, #1449): without it
    the audit filled a pour neck beside the edge that the shipped fill drops,
    read the pour whole and strapped nothing, and the shipped pour was split.
    ``edge_clearance`` is the run's resolved one. Track / via / annular floors
    are left to the final writeback: measured inert for the fill (the same board
    graded 57 either way with only those clamped) and they want the board's
    scanned minima, which mid-run copper has not settled.

    How big the gap is depends on CHAIN POSITION, so do not read 57/46 as a
    per-step cost: the declared floors survive only until the first writeback
    (down that same chain ``min_hole_clearance`` goes 0.25 -> 0.09 at step 1 and
    stays there, leaving later steps stale by ~1 um -- inert). This earns its
    keep on the first step over a board still carrying its declared floors,
    which includes the ordinary case of a board that arrives with pours already
    drawn, and on the aspirational stock netclass (0.2 declared, routed 0.1).

    ``clamp_nondefault_netclasses`` defaults OFF, unlike the writeback's ON
    (#439): whether the non-Default classes get clamped depends on the caller
    having passed a ``--clearance`` ceiling, which is a ``main()`` fact and not
    an engine one, and lowering them here could ship a tightened class on a run
    that meant to honor them. The Default class and ``rules.min_clearance`` are
    written regardless -- that is :func:`apply_targets_to_project`'s documented
    behaviour and matches what the writeback will do either way.

    Only-loosen, via the same :func:`apply_targets_to_project` the writeback uses, so
    :func:`fix_project_for_output` stays authoritative and can never conflict
    with what this wrote. No-op when the board has no sibling project or no
    floor was given. Returns the change strings (empty = nothing done).

    ``record`` False: a scratch copy no writeback will ship (the oracle's
    staged board), so its writes are not kept for a PROJECT_WRITES_JSON."""
    if not board_pcb or (clearance is None and hole_clearance is None
                         and edge_clearance is None):
        return []
    pro = find_project(board_pcb)
    if not os.path.isfile(pro):
        return []
    try:
        import tool_records
        proj = tool_records.load_project(pro)
    except (OSError, ValueError):
        return []
    # The floors the project declares BEFORE this pass lowers them. Captured
    # here, not after, because this pass runs BEFORE the authoritative
    # writeback and is therefore the first thing in the chain that can move a
    # FAB_FLOOR_KEYS rule -- see seed_fab_floor_origin for what went silent
    # while this was the writeback's private business.
    _rules_before = _effective_rules(proj)
    targets = compute_targets(
        clearance=clearance, hole_clearance=hole_clearance,
        edge_clearance=edge_clearance)
    from list_nets import board_ordinary_clearance
    changes = apply_targets_to_project(
        proj, targets, {},
        clamp_nondefault_netclasses=clamp_nondefault_netclasses,
        ordinary=board_ordinary_clearance(board_pcb))
    if edge_clearance is not None:
        write_edge_rule(board_pcb, _effective_rules(proj).get('min_copper_edge_clearance'), verbose and record)
    if not changes:
        return []
    _origin, _origin_seeded = seed_fab_floor_origin(proj, _rules_before)
    if _origin_seeded:
        proj.setdefault("kicad_routing_tools", {})["fab_floor_origin"] = _origin
        changes = list(changes) + ["kicad_routing_tools.fab_floor_origin: recorded"]
    try:
        # Atomic replace, same discipline as the writeback (#513 item 12).
        tool_records.stamp_revision(proj)
        tmp_pro = pro + ".tmp"
        with open(tmp_pro, "w") as f:
            json.dump(proj, f, indent=2)
            f.write("\n")
        os.replace(tmp_pro, pro)
    except OSError:
        return []
    if record:
        _key = os.path.abspath(pro)
        _kept = _INRUN_PROJECT_WRITES.get(_key, []) + list(changes)
        _INRUN_PROJECT_WRITES.clear()
        _INRUN_PROJECT_WRITES[_key] = _kept
    if verbose:
        print(f"  In-run DRC floors (#650): set {len(changes)} value(s) in "
              f"{os.path.basename(pro)} to the routed floors so the in-run "
              f"audit grades what ships")
        for c in changes:
            print(f"      {c}")
    return changes


def carry_input_siblings(output_pcb: str, input_pcb=None, skip=()) -> list:
    """Copy each of the input board's siblings (``copy_board.SIBLING_EXTS``,
    less ``skip``) beside the output board, unless the output already has
    one. An existing output sibling is never overwritten. Each copy is atomic
    (tmp + ``os.replace``). Returns the paths written."""
    import shutil
    if not (output_pcb and input_pcb):
        return []
    from copy_board import SIBLING_EXTS
    in_base = os.path.splitext(input_pcb)[0]
    out_base = os.path.splitext(output_pcb)[0]
    written = []
    for ext in SIBLING_EXTS:
        if ext in skip:
            continue
        src, dst = in_base + ext, out_base + ext
        if os.path.isfile(src) and not os.path.isfile(dst) \
                and os.path.abspath(src) != os.path.abspath(dst):
            tmp = dst + '.tmp'
            shutil.copyfile(src, tmp)
            os.replace(tmp, dst)
            written.append(dst)
    return written


def seed_project_for_output(output_pcb: str, input_pcb=None):
    """Carry the input board's siblings over to the output path BEFORE the
    board file is written (#513 item 12, #1286). The full floor writeback
    (``fix_project_for_output``) must run after the board exists because it scans
    the written copper -- so a mid-run kill in that window used to leave a
    valid board with NO sibling project, and the next step silently fell back
    to stock netclass floors (the #441/#338 class; peaksat_obc_adcs, twice).
    Seeding the input's project first means the window leaves the INPUT's
    floors -- slightly stale at worst, never the stock fallback.

    Every sibling is seeded here, not only the ``.kicad_pro``, because this is
    the one carry every routing writer makes. The writeback is skipped under
    ``--no-fix-drc-settings``, and when the ``.kicad_dru`` was carried only
    there, such an output reached kicad-cli without the board's custom rules:
    a pad pair legal under its 0.16 mm rule was graded a clearance violation
    on 12 of 13 single-net re-routes (#1286). Idempotent: an existing output
    sibling is never touched. Returns the paths seeded.

    An existing output ``.kicad_pro`` whose rules differ from the input's is
    still kept, but said so on the first write of that output in this process
    (``warn_leftover_output_project``)."""
    warn_leftover_output_project(output_pcb, input_pcb)
    return carry_input_siblings(output_pcb, input_pcb)


#: Outputs this process has already seeded: the leftover warning is about the
#: project found BEFORE the step's first write, not the one its own writeback
#: lowered since.
_SEEDED_OUTPUTS = set()


def _project_rules(path):
    """A project's rule floors and net classes, or None when unreadable."""
    try:
        with open(path, encoding='utf-8') as f:
            proj = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(proj, dict):
        return None
    rules = ((proj.get('board') or {}).get('design_settings') or {}).get('rules')
    return rules, (proj.get('net_settings') or {}).get('classes')


def warn_leftover_output_project(output_pcb, input_pcb=None):
    """Warn when the output already has a ``.kicad_pro`` whose rules differ
    from the input's: one left by an earlier run to the same path. It is kept
    (an existing output sibling is never overwritten), and the floor writeback
    then lowers from ITS floors, so a rerun silently inherits an earlier
    attempt's relaxations ("unchanged by this step but still below the board's
    ORIGINAL"). A PCB-chat routing plan run twice in one folder on 2026-10-22
    kept a 0.127 mm track floor from its first attempt that way. Once per
    output per process. Returns True when it warned."""
    if not (output_pcb and input_pcb):
        return False
    key = os.path.abspath(output_pcb)
    if key == os.path.abspath(input_pcb) or key in _SEEDED_OUTPUTS:
        return False
    _SEEDED_OUTPUTS.add(key)
    in_pro, out_pro = find_project(input_pcb), find_project(output_pcb)
    if not (os.path.isfile(in_pro) and os.path.isfile(out_pro)):
        return False
    if _project_rules(in_pro) == _project_rules(out_pro):
        return False
    print(f"  WARNING: {out_pro} is left from an earlier run and is kept (an "
          f"existing output sibling is never overwritten). Its design rules "
          f"differ from the input's, and this step's floor writeback lowers "
          f"from them, not from {os.path.basename(in_pro)}. Route to a fresh "
          f"output path, or delete it first, to start from the input's rules.")
    return True


def fanout_written_floors(kind, tracks, vias):
    """Which floors a fanout step's writeback may lower: (any, vias) (#1195).

    A QFN/QFP fanout writes only the floors of copper it drew: nothing when the
    run changed no copper, and the via and hole floors only when it placed a
    via (stub mode never does). bga_fanout writes them on every run. Both
    fronts read this -- qfn_fanout's main for the file, the GUI fanout tab for
    the live board -- because the tab kept lowering the via floors on every
    stub run after the CLI stopped.
    """
    if kind != 'qfn':
        return True, True
    return bool(tracks or vias), bool(vias)


def fanout_fix_kwargs(kind, tracks, vias, *, clearance, track_width,
                      via_size, via_drill, clearance_ceiling=None,
                      hole_clearance=None, hole_to_hole=None):
    """THE fanout writeback: the :func:`fix_project_for_output` keywords a
    fanout step's floors are written with, or None when it writes none.

    One decision for both fronts and both fanouts. bga_fanout's and
    qfn_fanout's mains pass these to :func:`fix_project_for_output` for the
    file, and the GUI fanout tab passes the same to :func:`apply_fix_to_board`
    for the live board. What they write, from :func:`fanout_written_floors`
    (#1195): the routed clearance (which also sets the copper-to-hole floor),
    the track width, the via size and drill only when the step may write via
    floors, and the non-Default classes (#1529): both escapes are spaced at
    KiCad's pairwise max(clearance, class A, class B), so the classes are
    written as route.py writes them -- kept when ``clearance_ceiling`` is
    None, else each clamped to min(class, ceiling) -- and a class whose nets
    the step never touched is never lowered to the step's clearance. (Both
    used to clamp every class to the clearance, #439, which hid copper laid
    below a class by lowering the class.)

    ``hole_to_hole`` is the drill hole-to-hole floor the step spaced its vias
    at, as the engine reports it (``LAST_HOLE_TO_HOLE`` through
    ``list_nets.hole_floor_used``, #2106), written only when the step placed
    a via (``vias`` non-empty: a step writes the floors of copper it drew,
    #1195, as :func:`plane_fix_kwargs` writes it). A fanout used to write
    none, so a project that left min_hole_to_hole out shipped drills spaced
    at the 0.2 fixed default that KiCad grades at its factory 0.25. No edge
    clearance.

    ``hole_clearance`` is the copper-to-hole floor the step HELD, lowered to
    what its own copper needs (#1568: :func:`step_hole_clearance` on the CLI,
    ``gui_utils.held_hole_clearance_live`` in the tab, as route.py writes it
    since #1493); None writes the copper clearance there, as before."""
    floors, via_floors = fanout_written_floors(kind, tracks, vias)
    if not floors:
        return None
    return {"clearance": clearance, "track_width": track_width,
            "via_diameter": via_size if via_floors else None,
            "via_drill": via_drill if via_floors else None,
            "clamp_nondefault_netclasses": clearance_ceiling is not None,
            "class_ceiling": clearance_ceiling,
            "hole_clearance": hole_clearance,
            "hole_to_hole": hole_to_hole if (via_floors and vias) else None}


def plane_fix_kwargs(tracks, vias, *, clearance, hole_to_hole, track_width,
                     via_size, via_drill):
    """THE plane-step writeback: the floors a pour step writes, from the
    copper it drew (#1319, #1195's rule for a fanout applied to a pour).

    route_planes' main passes these to :func:`fix_project_for_output` for the
    file and the Planes tab to ``compute_targets`` / ``update_live_drc_floors``
    for the live board, so the two fronts write the same floors. ``tracks`` and
    ``vias`` count what the step ADDED (:func:`drawn_copper_items` on the CLI,
    the tab's applied lists in the GUI), less its soft-joint bridges
    (:func:`plane_floor_segments`, #1577):

    * the via floors (diameter, drill) and hole-to-hole only when it placed a
      via, and the track floor only when it laid a track. A bare pour passed
      the run's sizes anyway, so interf_u's GND pour wrote min_via_drill
      None -> 0.6 for vias that do not exist, and multichannel_mixer's took
      min_track_width 0.3 -> 0.2 and min_via_diameter 1.5 -> 0.6;
    * the copper-to-hole floor only when it laid either (``copper_holes``): a
      pour keeps the board's hole clearance itself (its fill and KiCad's refill
      knock out at it), so daplink's pour lowering it 0.25 -> 0.2 bought nothing;
      and then the floor it held, lowered only to what that copper needs
      (:func:`step_hole_clearance`, #1577), not the copper clearance;
    * the copper clearance always: a KiCad refill regrows the pour at
      max(zone clearance, net class), so a pour laid below its class keeps its
      corridors only if the floor drops with it (route_planes'
      ``_resolve_zone_clearance``).

    A size the step leaves out still falls back to the board's own smallest
    object in ``compute_targets``, as every writeback does."""
    drew = bool(tracks or vias)
    return {"clearance": clearance,
            "hole_to_hole": hole_to_hole if vias else None,
            "track_width": track_width if tracks else None,
            "via_diameter": via_size if vias else None,
            "via_drill": via_drill if vias else None,
            "copper_holes": drew}


def _seg_key(sx, sy, ex, ey, layer, net_id, width):
    p, q = ((round(sx, 4), round(sy, 4)), (round(ex, 4), round(ey, 4)))
    return (min(p, q), max(p, q), layer, net_id, round(width, 4))


def _segment_key(s):
    """:func:`_seg_key` of a parsed Segment or an engine segment dict
    (``start`` / ``end`` / ``layer`` / ``net_id`` / ``width``)."""
    if isinstance(s, dict):
        (sx, sy), (ex, ey) = s['start'], s['end']
        return _seg_key(sx, sy, ex, ey, s['layer'], s['net_id'], s['width'])
    return _seg_key(s.start_x, s.start_y, s.end_x, s.end_y, s.layer, s.net_id,
                    s.width)


def drawn_copper_items(input_pcb, output_pcb, exclude=()):
    """``(output PCBData, [segments], [vias])``: the track segments and vias
    ``output_pcb`` carries that ``input_pcb`` does not, matched by position,
    layer and net (graphic copper is not a track) -- what a file-writing step
    drew. ``(None, None, None)`` when either board cannot be read.

    ``exclude``: segments (parsed, or the engine's dicts) the step wrote that
    are NOT its own copper for floor purposes -- the plane step's soft-joint
    bridges (#1577), which join copper the board already carried."""
    try:
        from kicad_parser import parse_kicad_pcb
        a, b = parse_kicad_pcb(input_pcb), parse_kicad_pcb(output_pcb)
    except Exception:                                           # noqa: BLE001
        return None, None, None

    def _via(v):
        return (round(v.x, 4), round(v.y, 4), v.net_id, round(v.size, 4),
                round(v.drill, 4))

    old_s = {_segment_key(s) for s in a.segments if not getattr(s, 'graphic', False)}
    old_s.update(_segment_key(s) for s in exclude or ())
    old_v = {_via(v) for v in a.vias}
    segs = [s for s in b.segments
            if not getattr(s, 'graphic', False) and _segment_key(s) not in old_s]
    vias = [v for v in b.vias if _via(v) not in old_v]
    return b, segs, vias


def drawn_copper(input_pcb, output_pcb, exclude=()):
    """``(tracks, vias)``: how many track segments and vias ``output_pcb``
    carries that ``input_pcb`` does not (:func:`drawn_copper_items`). What a
    file-writing step drew, for :func:`plane_fix_kwargs`. ``(None, None)``
    when either board cannot be read -- the caller then keeps the sizes it
    would have written."""
    _b, segs, vias = drawn_copper_items(input_pcb, output_pcb, exclude)
    if segs is None:
        return None, None
    return len(segs), len(vias)


def plane_floor_segments(segments):
    """The plane step's segments that are its own copper for floor purposes:
    every one but a soft-joint bridge (``soft_joint``, #1577). A bridge
    (``pcb_modification.close_soft_joints``) firms a joint between copper the
    board already carried, inside or between that copper -- where it sits near
    a foreign hole, so does the copper it joins, and a floor lowered for it
    would excuse that copper too (#617's argument for the bridge's own gate).
    orangecrab_ext_pll's pour closed 14 such joints and nothing else, and the
    writeback took them for drawn copper and lowered the copper-to-hole floor
    0.2 -> 0.16. route_planes' main drops them from the file count by the
    engine's list (``consume_soft_joint_bridges``); the Planes tab filters its
    applied dicts with this."""
    return [s for s in segments or ()
            if not (s.get('soft_joint') if isinstance(s, dict)
                    else getattr(s, 'soft_joint', False))]


def step_copper_to_hole(pcb, segments, vias, limit, clearance=0.0, micro_pairs=False):
    """The smallest copper-to-HOLE distance (mm) between a step's OWN copper
    -- ``segments`` and ``vias``, what it drew -- and the board, when it is
    below ``limit``; None when every such distance is at or above it.

    KiCad's ``hole_clearance`` grades copper against every hole of another
    net: NPTH holes, plated pad barrels and via drills (#1198). So this
    measures, edge to edge, each pair one of whose items the step drew:

    * an own track against every foreign hole on its layer (a via's drill
      only where the via spans the layer; a pad drill or NPTH everywhere);
    * an own via's copper against every foreign hole, and its drill against
      every foreign track, via and copper pad it shares a layer with.

    A diff pair's P and N are different nets, so a P via's drill against the
    N track beside it counts -- the one pair the #1369 census found below a
    board's 0.2 hole floor in a recorded route_diff step. Same-net pairs are
    not KiCad violations and are skipped; an NPTH hole is foreign to every
    net. ``pcb`` supplies the rest of the board (its segments, vias and
    footprints' pads); the step's own items may or may not be on it already
    -- a duplicate pair measures the same distance.

    A pair whose two COPPER items already sit closer than ``clearance``, by
    more than KiCad's own play, is
    skipped: KiCad reports such a pair once, as a copper clearance violation
    (or a short), and not again as a hole one -- the census found exactly one
    such pair, a P via overlapping its own N track, which KiCad's
    hole_clearance grade did not list. A pad whose own clearance override is
    smaller is held to that: copper beyond it is no copper violation, and
    KiCad reports the hole.

    A pair one of whose items is a via typed micro (#1842) -- its hole or
    its copper -- is left out unless ``micro_pairs``: the board's micro vias
    are held by a `.kicad_dru` rule of their own (`micro_via_floors`, which
    passes ``micro_pairs=True``), so the board's min_hole_clearance follows
    the other copper only. On a board with no micro via nothing is left
    out, and the census is the one it always was."""
    import math
    from geometry_utils import (point_to_segment_distance,
                                segment_to_segment_distance, via_on_layer)
    from kicad_parser import pad_drill_capsule
    from check_drc import point_to_pad_distance, segment_pad_gap
    from net_queries import KICAD_DRC_EPSILON_MM
    clearance = float(clearance or 0.0)
    if not limit or limit <= 0 or (not segments and not vias):
        return None
    limit = float(limit)
    CELL = 1.0
    best = [None]

    def note(d, micro=False):
        if micro and not micro_pairs:
            return
        if d < limit - 1e-9 and (best[0] is None or d < best[0]):
            best[0] = d

    def is_micro(v):
        return v is not None and getattr(v, 'via_type', None) == 'micro'

    def pad_clearance(p):
        """the copper clearance KiCad holds a pad to, at the most `clearance`"""
        own = getattr(p, 'local_clearance', 0.0) or 0.0
        return min(clearance, own) if own > 0 else clearance

    def cells(x0, y0, x1, y1):
        for i in range(int(math.floor(x0 / CELL)), int(math.floor(x1 / CELL)) + 1):
            for j in range(int(math.floor(y0 / CELL)), int(math.floor(y1 / CELL)) + 1):
                yield (i, j)

    def index(items, box):
        grid = {}
        for it in items:
            for c in cells(*box(it)):
                grid.setdefault(c, []).append(it)
        return grid

    def near(grid, x0, y0, x1, y1):
        seen = set()
        for c in cells(x0, y0, x1, y1):
            for it in grid.get(c, ()):
                if id(it) not in seen:
                    seen.add(id(it))
                    yield it

    own_vias = list(vias or ())
    all_vias = list(getattr(pcb, 'vias', None) or ()) + own_vias
    all_segs = [s for s in list(getattr(pcb, 'segments', None) or ())
                + list(segments or ()) if not getattr(s, 'graphic', False)]
    pads = [p for fp in (getattr(pcb, 'footprints', None) or {}).values()
            for p in fp.pads]

    # Holes: (x1, y1, x2, y2, radius, net or None for an NPTH, via or None,
    # plated pad or None).
    holes = []
    for v in all_vias:
        if v.drill and v.drill > 0:
            holes.append((v.x, v.y, v.x, v.y, v.drill / 2.0, v.net_id, v, None))
    for p in pads:
        if not (getattr(p, 'drill', 0) or 0) > 0:
            continue
        (ax, ay), (bx, by), r = pad_drill_capsule(p)
        npth = (getattr(p, 'pad_type', '') == 'np_thru_hole'
                or not any(str(l).endswith('.Cu') for l in (p.layers or ())))
        holes.append((ax, ay, bx, by, r, None if npth else p.net_id, None,
                      None if npth else p))
    reach = limit + 1e-6
    hole_grid = index(holes, lambda h: (min(h[0], h[2]) - h[4], min(h[1], h[3]) - h[4],
                                         max(h[0], h[2]) + h[4], max(h[1], h[3]) + h[4]))

    def hole_dist(h, x1, y1, x2, y2):
        if h[0] == h[2] and h[1] == h[3]:
            return point_to_segment_distance(h[0], h[1], x1, y1, x2, y2)
        return segment_to_segment_distance(x1, y1, x2, y2, h[0], h[1], h[2], h[3])

    # Own tracks against foreign holes.
    for s in segments or ():
        if getattr(s, 'graphic', False):
            continue
        w = (s.width or 0.0) / 2.0
        x0, x1 = sorted((s.start_x, s.end_x))
        y0, y1 = sorted((s.start_y, s.end_y))
        for h in near(hole_grid, x0 - w - reach, y0 - w - reach,
                      x1 + w + reach, y1 + w + reach):
            if h[5] is not None and h[5] == s.net_id:
                continue
            if h[6] is not None and not via_on_layer(h[6], s.layer):
                continue
            d = hole_dist(h, s.start_x, s.start_y, s.end_x, s.end_y)
            if d - w - h[4] >= limit:
                continue
            if h[6] is not None and d - w - h[6].size / 2.0 < clearance - KICAD_DRC_EPSILON_MM:
                continue      # a copper violation, not a hole one
            if h[7] is not None and segment_pad_gap(
                    s.start_x, s.start_y, s.end_x, s.end_y, h[7]) - w < pad_clearance(h[7]) - KICAD_DRC_EPSILON_MM:
                continue
            note(d - w - h[4], is_micro(h[6]))

    if own_vias:
        seg_grid = index(all_segs, lambda s: (min(s.start_x, s.end_x) - s.width / 2,
                                              min(s.start_y, s.end_y) - s.width / 2,
                                              max(s.start_x, s.end_x) + s.width / 2,
                                              max(s.start_y, s.end_y) + s.width / 2))
        via_grid = index(all_vias, lambda v: (v.x - v.size / 2, v.y - v.size / 2,
                                              v.x + v.size / 2, v.y + v.size / 2))
        cu_pads = [p for p in pads if getattr(p, 'pad_type', '') != 'np_thru_hole'
                   and any(str(l).endswith('.Cu') for l in (p.layers or ()))]
        pad_grid = index(cu_pads, lambda p: (p.global_x - max(p.size_x, p.size_y),
                                             p.global_y - max(p.size_x, p.size_y),
                                             p.global_x + max(p.size_x, p.size_y),
                                             p.global_y + max(p.size_x, p.size_y)))
        try:
            from check_drc import pad_copper_layers
            copper = list(pcb.board_info.copper_layers or [])
        except Exception:                                       # noqa: BLE001
            pad_copper_layers, copper = None, []
        from check_drc import _point_in_poly as point_in_polygon
        _fps = getattr(pcb, 'footprints', None) or {}

        def owner_pads(s):
            fp = _fps.get(getattr(s, 'owner_ref', ''))
            return fp.pads if fp is not None else ()

        def is_tie(s):
            fp = _fps.get(getattr(s, 'owner_ref', ''))
            return bool(fp is not None and getattr(fp, 'net_tie_groups', None))
        gfx = [s for s in (getattr(pcb, 'segments', None) or ())
               if getattr(s, 'graphic', False)]
        gfx_grid = index(gfx, lambda s: (min(s.start_x, s.end_x) - s.width / 2,
                                         min(s.start_y, s.end_y) - s.width / 2,
                                         max(s.start_x, s.end_x) + s.width / 2,
                                         max(s.start_y, s.end_y) + s.width / 2))
        gfx_own = {}
        if any(getattr(s, 'owner_ref', '') for s in gfx):
            from check_drc import graphic_own_pad_nets
            gfx_own = graphic_own_pad_nets(pcb)
    for v in own_vias:
        vm = is_micro(v)
        r_cu, r_hole = v.size / 2.0, (v.drill or 0.0) / 2.0
        box = (v.x - r_cu - reach, v.y - r_cu - reach,
               v.x + r_cu + reach, v.y + r_cu + reach)
        # Its copper against foreign holes.
        for h in near(hole_grid, *box):
            if h[5] is not None and h[5] == v.net_id:
                continue
            if h[6] is not None and not any(
                    via_on_layer(h[6], l) and via_on_layer(v, l)
                    for l in (copper or ['F.Cu', 'B.Cu'])):
                continue
            d = hole_dist(h, v.x, v.y, v.x, v.y)
            if d - r_cu - h[4] >= limit:
                continue
            if h[6] is not None and d - r_cu - h[6].size / 2.0 < clearance - KICAD_DRC_EPSILON_MM:
                continue
            if h[7] is not None and point_to_pad_distance(v.x, v.y, h[7]) - r_cu \
                    < pad_clearance(h[7]) - KICAD_DRC_EPSILON_MM:
                continue
            note(d - r_cu - h[4], vm or is_micro(h[6]))
        if r_hole <= 0:
            continue
        # Its drill against foreign copper: tracks, vias, pads.
        for s in near(seg_grid, *box):
            if s.net_id == v.net_id or not via_on_layer(v, s.layer):
                continue
            d = point_to_segment_distance(v.x, v.y, s.start_x, s.start_y,
                                          s.end_x, s.end_y) - s.width / 2.0
            if d - r_cu >= clearance - KICAD_DRC_EPSILON_MM:
                note(d - r_hole, vm)
        for o in near(via_grid, *box):
            if o is v or o.net_id == v.net_id:
                continue
            d = math.hypot(o.x - v.x, o.y - v.y) - o.size / 2.0
            if d - r_cu >= clearance - KICAD_DRC_EPSILON_MM:
                note(d - r_hole, vm or is_micro(o))
        for p in near(pad_grid, *box):
            if p.net_id == v.net_id:
                continue
            if pad_copper_layers is not None and copper and not any(
                    via_on_layer(v, l) for l in pad_copper_layers(p, copper)):
                continue
            d = point_to_pad_distance(v.x, v.y, p)
            if d - r_cu >= pad_clearance(p) - KICAD_DRC_EPSILON_MM:
                note(d - r_hole, vm)
        # Its drill against a footprint's own copper, which has no net, so
        # KiCad grades the hole against it for every net. A net tie's bridge
        # the via's net is tied through: KiCad lets the via's copper touch it
        # and reports the hole alone -- and nothing for a via ON the tied
        # pad. A one-net part's own copper is the accepted #995 row, not
        # measured; elsewhere a copper conflict is reported once, as for a
        # track.
        for s in near(gfx_grid, *box):
            if s.net_id == v.net_id and s.net_id or not via_on_layer(v, s.layer):
                continue
            own = v.net_id in gfx_own.get(id(s), ())
            if own and not is_tie(s):
                continue
            if own and any(p.net_id == v.net_id and point_to_pad_distance(v.x, v.y, p) <= 0.0
                           for p in owner_pads(s)):
                continue
            dw = s.drawn_width if s.drawn_width is not None else s.width
            d = point_to_segment_distance(v.x, v.y, s.start_x, s.start_y,
                                          s.end_x, s.end_y) - (dw or 0.0) / 2.0
            ring = s.graphic_ring if s.graphic_filled else None
            if ring and point_in_polygon(v.x, v.y, ring):
                d = -d
            if d - r_cu >= clearance - KICAD_DRC_EPSILON_MM or own:
                note(d - r_hole, vm)
    return None if best[0] is None else round(max(best[0], 0.0), 6)


#: The `.kicad_dru` rule a writeback keeps for the board's MICRO vias
#: (#1842): KiCad grades a micro via's ring at min_via_annular_width and its
#: drill at min_hole_clearance, like a through via's, and a micro via laid at
#: the copper clearance sits under both on an ordinary board. Lowering the
#: board-wide minimums for it graded every through via looser too; a rule
#: conditioned on the via type binds the micro vias alone (kicad-cli 10.0.6:
#: KiCad accepts them at the rule and still grades a through via at the
#: board's own minimums).
MICRO_VIA_RULE = 'kicad_routing_tools micro vias'
MICRO_VIA_CONDITION = "A.Via_Type == 'Micro'"
#: kind -> the board minimum it stands under (the project's rule key)
MICRO_VIA_RULE_KINDS = {'annular_width': 'min_via_annular_width',
                        'hole_clearance': 'min_hole_clearance'}


def micro_via_floors(pcb, board_rules, clearance) -> dict:
    """#1842: what the micro vias of ``pcb`` (the board as the step leaves
    it: a parsed output, or the GUI's PCBData with the step's copper) need
    below the board's own minimums ``board_rules`` (the project's rules
    before this writeback, {rule key: mm}): ``{'annular_width': mm,
    'hole_clearance': mm}``, a kind absent when every micro via meets the
    board's value or the board declares none. The ring is each micro via's
    own; the hole clearance is the smallest copper-to-hole distance of a
    pair one of whose items is a micro via (`step_copper_to_hole`, every
    micro via of the board taken as the step's own), never below
    ``clearance``. {} on a board with no micro via."""
    micro = [v for v in (getattr(pcb, 'vias', None) or ())
             if getattr(v, 'via_type', None) == 'micro']
    out = {}
    if not micro:
        return out
    ann_min = board_rules.get('min_via_annular_width')
    rings = [(v.size - v.drill) / 2.0 for v in micro
             if v.size and v.drill and v.size > v.drill]
    if rings and isinstance(ann_min, (int, float)) and min(rings) < ann_min - 1e-6:
        out['annular_width'] = round(min(rings), 6)
    hole_min = board_rules.get('min_hole_clearance')
    if (isinstance(hole_min, (int, float)) and clearance is not None
            and hole_min > clearance + 1e-9):
        d = step_copper_to_hole(pcb, [], micro, hole_min, clearance, micro_pairs=True)
        if d is not None:
            out['hole_clearance'] = round(max(float(d), float(clearance)), 6)
    return out


def _rule_block(text: str, name: str):
    """(start, end) of the `(rule "name" ...)` block in a .kicad_dru text,
    paren-balanced (a quoted string may hold a paren), or None."""
    m = re.search(r'\(rule\s+"' + re.escape(name) + r'"', text)
    if not m:
        return None
    depth, i, quoted = 0, m.start(), False
    while i < len(text):
        c = text[i]
        if quoted:
            if c == '\\':
                i += 1
            elif c == '"':
                quoted = False
        elif c == '"':
            quoted = True
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                return m.start(), i + 1
        i += 1
    return None


def _floor_mm(v: float) -> float:
    """``v`` rounded DOWN to 0.1 um, so the rule never sits above a via it
    was measured from."""
    import math
    return math.floor(float(v) * 1e4 + 1e-6) / 1e4


def merge_micro_via_rule(pcb_path: str, floors: dict):
    """#1842: keep :data:`MICRO_VIA_RULE` in the `.kicad_dru` beside
    ``pcb_path`` at ``floors`` (`micro_via_floors`): the board's own rules
    file is kept and the rule merged into it -- replaced in place when it is
    there, each value the lower of the two (a writeback only lowers),
    appended otherwise, the file created with `(version 1)` when the board
    has none. A run that changes nothing writes nothing, so a re-run never
    adds a second copy. Returns the rule's values as written, or None when
    the file was left as it was."""
    if not floors or not pcb_path:
        return None
    dru = os.path.splitext(pcb_path)[0] + '.kicad_dru'
    try:
        with open(dru, encoding='utf-8', newline='') as fh:
            text = fh.read()
    except FileNotFoundError:
        text = ''
    span = _rule_block(text, MICRO_VIA_RULE)
    have = {}
    if span:
        for kind, mm in re.findall(r'\(constraint\s+(\w+)\s+\(min\s+([0-9.]+)\s*mm\s*\)',
                                   text[span[0]:span[1]]):
            if kind in MICRO_VIA_RULE_KINDS:
                have[kind] = float(mm)
    want = dict(have)
    for kind, v in floors.items():
        if kind in MICRO_VIA_RULE_KINDS:
            v = _floor_mm(v)
            want[kind] = min(want.get(kind, v), v)
    if span and want == have:
        return None
    put_rule(pcb_path, MICRO_VIA_RULE, f'(condition "{MICRO_VIA_CONDITION}")',
             {k: want[k] for k in MICRO_VIA_RULE_KINDS if k in want})
    return want


def put_rule(pcb_path: str, name: str, condition, floors: dict, before_all=None):
    """Write the rule ``name`` into the `.kicad_dru` beside ``pcb_path``, with
    a minimum for each kind of ``floors`` ({constraint kind: mm}): in the place
    of the one it replaces, else after all others, which KiCad reads last and
    so lets win; or before them, so that each of them wins over it, where
    ``before_all`` is given, the comment to put over it. The board's own rules
    file is kept, and created with `(version 1)` when the board has none.
    ``condition`` None takes the rule out, the comment over it too, and the file with it when it held
    nothing else."""
    dru = os.path.splitext(pcb_path)[0] + '.kicad_dru'
    try:
        with open(dru, encoding='utf-8', newline='') as fh:
            text = fh.read()
    except FileNotFoundError:
        text = ''
    span = _rule_block(text, name)
    nl = '\r\n' if '\r\n' in text else '\n'
    if condition is None:
        if not span:
            return
        over = text[:span[0]].rstrip()
        over = over[:-len(f'# {before_all}')].rstrip() if before_all and over.endswith(f'# {before_all}') else over
        rest = text[span[1]:]
        text = over + (rest if rest.strip() else nl)
        if text.strip() == '(version 1)':
            os.remove(dru)
            return
    else:
        block = nl.join([f'(rule "{name}"', f'\t{condition}']
                        + [f'\t(constraint {k} (min {mm:g}mm))' for k, mm in floors.items()]) + ')'
        head = re.search(r'^[ \t]*\(version\s+\d+\)', text, re.M)
        if before_all and not span:
            block = f'# {before_all}{nl}{block}'
        if span:
            text = text[:span[0]] + block + text[span[1]:]
        elif before_all and head:
            rest = text[head.end():]                # (as it stands, so that taken out again the file is what it was)
            text = text[:head.end()] + nl + nl + block + (rest if rest.strip() else nl)
        elif text.strip():
            text = text.rstrip() + nl + nl + block + nl
        else:
            text = '(version 1)' + nl + nl + block + nl
    tmp = dru + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as fh:
        fh.write(text)
    os.replace(tmp, dru)


def write_micro_via_rule(pcb, pcb_path: str, board_rules, clearance,
                         verbose=True):
    """`micro_via_floors` of ``pcb`` merged into ``pcb_path``'s `.kicad_dru`
    (`merge_micro_via_rule`), said when it changed: the ONE micro via rule
    writer of both fronts (fix_project_for_output, and the GUI tabs through
    gui_utils.held_hole_clearance_live). Returns what was written, or
    None."""
    floors = micro_via_floors(pcb, board_rules or {}, clearance)
    if not floors:
        return None
    wrote = merge_micro_via_rule(pcb_path, floors)
    if wrote and verbose:
        what = ', '.join(f"{k} {v:g} mm (board {board_rules.get(MICRO_VIA_RULE_KINDS[k])} mm)"
                         for k, v in wrote.items())
        print(f"  Micro via rule (#1842): '{MICRO_VIA_RULE}' in "
              f"{os.path.basename(os.path.splitext(pcb_path)[0] + '.kicad_dru')} "
              f"holds the micro vias at {what}; the through vias keep the board's "
              f"minimums")
    return wrote


def _micro_via_rule(output_pcb, board_rules, clearance, verbose):
    """`write_micro_via_rule` for a board file, parsed only when it carries a
    micro via. Best-effort: a board that cannot be read writes no rule."""
    try:
        with open(output_pcb, encoding='utf-8', errors='replace') as fh:
            if '(via micro' not in fh.read():
                return None
        from kicad_parser import parse_kicad_pcb
        return write_micro_via_rule(parse_kicad_pcb(output_pcb), output_pcb,
                                    board_rules, clearance, verbose)
    except Exception as e:                                      # noqa: BLE001
        print(f"  warning: micro via rule not written ({e})")
        return None


def _edge_rules(output_pcb, board_edge, verbose):
    """`edge_descent.write_rules` for a board file, parsed only when this run
    laid a net nearer to the edge than the board asks, or the file has a rule
    of an earlier one. Best-effort, as the micro via rule."""
    try:
        import edge_descent
        if board_edge and (edge_descent.laid() or edge_descent.rules_beside(output_pcb)):
            from kicad_parser import parse_kicad_pcb
            edge_descent.write_rules(parse_kicad_pcb(output_pcb), output_pcb, board_edge, verbose)
    except Exception as e:                                      # noqa: BLE001
        print(f"  warning: edge rules not written ({e})")


def held_hole_clearance(held, clearance, step_min=None):
    """The copper-to-hole floor a routing step writes back when it HELD the
    board's declared hole clearance ``held`` (#1369).

    route_diff holds NPTH walls at the board's own ``min_hole_clearance``
    (:func:`obstacle_map.resolve_hole_clearance`) and used to write the floor
    down to its copper clearance anyway, which the delivered fill then
    followed. It now writes what it held, lowered only to what its OWN copper
    needs -- ``step_min`` from :func:`step_copper_to_hole`, the smallest
    distance from the copper it drew to a foreign hole, which can sit under
    the held value (a P via's drill beside the N track: a plated hole's copper
    is held at copper clearance, not at the hole floor) -- and never below
    ``clearance``, which is what the step wrote before and the floor its
    copper was routed to.

    ``held`` 0 / None (the board declares no hole clearance): None, and the
    writer falls back to ``clearance`` as before."""
    if not held or held <= 0 or clearance is None:
        return None
    v = float(held) if step_min is None else min(float(held), float(step_min))
    return round(max(float(clearance), v), 6)


def step_hole_clearance(input_pcb, output_pcb, clearance, verbose=True, ledger=True,
                        drawn=None):
    """:func:`held_hole_clearance` for a file-writing step: the hole floor the
    step held (``obstacle_map.declared_hole_clearance`` of its INPUT, the
    value its engine resolved), lowered to what the copper it drew
    (:func:`drawn_copper_items`, or ``drawn`` -- that function's triple, when
    the caller already has it) needs. None when the board declares no hole
    clearance or a board cannot be read -- the writer then falls back to the
    copper clearance, as before."""
    try:
        from obstacle_map import declared_hole_clearance
        held, _src = declared_hole_clearance(None, input_pcb)
    except Exception:                                           # noqa: BLE001
        return None
    if not held or held <= 0 or clearance is None or held <= clearance:
        return None
    out, segs, vias = (drawn if drawn is not None
                       else drawn_copper_items(input_pcb, output_pcb))
    if out is None:
        return None
    try:
        # (#1842: a micro via's pairs are left out -- their rule's)
        step_min = step_copper_to_hole(out, segs, vias, held, clearance)
    except Exception as e:                                      # noqa: BLE001
        if verbose:
            print(f"  (copper-to-hole census skipped: {e}); hole floor follows "
                  f"the copper clearance")
        return None
    v = held_hole_clearance(held, clearance, step_min)
    # #1493: a floor written below the one the step held goes into the
    # design_rules ledger (a run-wide row), so --strict-sizes sees it. Off
    # for a mid-run sync, whose step's writeback ledgers it once.
    if ledger and v is not None and v < float(held) - _FLOOR_EPS:
        try:
            from fab_tiers import note_narrowing
            note_narrowing(None, 'hole_clearance', float(held), v,
                           "copper-to-hole floor written under the board's own: "
                           "this step's copper sits closer to a foreign hole")
        except Exception:                                    # noqa: BLE001
            pass
    if verbose and v is not None:
        # The step's TARGET, not what the project ends up declaring: the
        # writer only ever lowers a floor, so a project an earlier step left
        # lower keeps its value (the writer says so).
        why = (f"its own copper sits {step_min:g} mm from a foreign hole"
               if step_min is not None and step_min < held else
               "its own copper clears every foreign hole by it")
        print(f"  Copper-to-hole floor this step's copper holds: {v:g} mm -- it held "
              f"{held:g} mm and {why} (#1369)")
    return v


def apply_fix_to_board(board, *, minima, clearance=None, hole_clearance=None,
                       hole_to_hole=None, edge_clearance=None, track_width=None,
                       via_diameter=None, via_drill=None, diff_pair_gap=None,
                       diff_pair_width=None, clamp_nondefault_netclasses=True,
                       class_ceiling=None):
    """:func:`fix_project_for_output`'s FLOOR writeback, applied to a LIVE
    board -- the same :func:`compute_targets` call over the same keywords,
    through :func:`apply_targets_to_board`. ``minima`` is the board's own
    smallest objects (gui_utils.board_minima_from_live, the live twin of
    :func:`scan_board_minima`). Returns the change strings.

    Severities, the origin record's disclosure and the project file are not
    written here: the caller's step ends with gui_utils.update_live_drc_floors,
    which discloses, and the live board is what KiCad saves."""
    path = ""
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    # #2244: the live rule the resolver floors overrides at
    # (DesignRules.from_pcbnew reads m_MinClearance whenever it is set)
    _mc = live_min_clearance(board)
    targets = compute_targets(clearance=clearance, hole_clearance=hole_clearance,
                              hole_to_hole=hole_to_hole,
                              edge_clearance=edge_clearance,
                              track_width=track_width, via_diameter=via_diameter,
                              via_drill=via_drill, minima=minima or {},
                              override_floor=_mc)
    return apply_targets_to_board(board, targets, {},
                                  diff_pair_gap=diff_pair_gap,
                                  diff_pair_width=diff_pair_width,
                                  clamp_nondefault_netclasses=clamp_nondefault_netclasses,
                                  class_ceiling=class_ceiling)


def _rules_are_promised() -> bool:
    """True under ``--escalation off`` (fab_tiers.rules_are_promised): the
    writeback lowers no floor to an object the input already held below it."""
    try:
        from fab_tiers import rules_are_promised
        return rules_are_promised()
    except Exception:                                        # noqa: BLE001
        return False


def report_below_project_rules(pcb_path: str, verbose: bool = True) -> dict:
    """The objects of the board at ``pcb_path`` below the size floors its
    project declares (Board Setup, or the authored .kicad_dru rule that binds
    the object -- :func:`size_values_below_authored`), printed when
    ``verbose``. Under ``--escalation off`` the router's own copper is never
    below them, so these come from the input (a footprint's pad drill, a
    track the run kept): the writeback does not lower the project to hide
    them (:class:`RunMinima`), and KiCad's DRC reports each. Returns ``{key: {'count', 'smallest', 'floor'}}``."""
    try:
        import tool_records
        rules = _effective_rules(tool_records.load_project(find_project(pcb_path)))
    except Exception:                                        # noqa: BLE001
        return {}
    floors = {k: rules[k] for k in _RULE_KIND
              if isinstance(rules.get(k), (int, float)) and rules[k] > 0}
    out = {}
    for key, r in size_values_below_authored(pcb_path, floors, pcb_path).items():
        if r.get("below"):
            out[key] = {"count": len(r["below"]), "smallest": min(r["below"]),
                        "floor": floors[key]}
    if verbose:
        if out:
            print("  --escalation off: no declared rule is lowered to the input's "
                  "own objects; the board holds object(s) below them (KiCad's "
                  "DRC reports each -- fix the board or the rule):")
            for key, r in sorted(out.items()):
                print(f"      rules.{key} {r['floor']:g} mm: {r['count']} "
                      f"object(s) below, smallest {r['smallest']:g} mm")
        else:
            print("  --escalation off: no declared rule is lowered to the input's "
                  "own objects; nothing on the board is below their size floors")
    return out


def fix_project_for_output(output_pcb: str, input_pcb=None, *, clearance=None,
                           hole_clearance=None, hole_to_hole=None, edge_clearance=None,
                           track_width=None, via_diameter=None, via_drill=None,
                           diff_pair_gap=None, diff_pair_width=None,
                           keep_courtyards=False, keep_mask=False, keep_footprint=False,
                           keep_thermal=False, enable_layers=False,
                           clamp_nondefault_netclasses=True,  # #439: clamp by default
                           extra_ignore=(), verbose=True, minima=None,
                           relax_severities=False, copper_holes=True,
                           class_ceiling=None):
    """Make the DRC settings of a freshly written board consistent with the
    routing floors (issue #160 auto-invoke). Ensures ``output_pcb`` has a sibling
    ``.kicad_pro`` -- copying the input board's project if the output is a new
    file, or seeding a minimal complete one if the input has none -- then applies
    the floors and severity plan. Edits the ``.kicad_pro`` (DRC settings); the
    board's DRC-rule format is preserved.

    When ``enable_layers`` is True (the CLI ``--enable-used-layers`` flag, OFF by
    default), it also adds any layer the board uses but that is missing from its
    ``(layers)`` table back into that table in the ``.kicad_pcb``
    (``enable_used_layers``), so KiCad shows it as selectable and stops flagging
    ``item_on_disabled_layer`` -- a format-preserving text edit. It is opt-in
    because that mutates board structure (not just DRC settings); the default
    leaves the ``.kicad_pcb`` untouched. Returns the ``.kicad_pro`` path, or None
    if nothing was done."""
    import shutil
    if enable_layers:
        enable_used_layers(output_pcb, verbose=verbose)
    out_pro = find_project(output_pcb)
    if not os.path.isfile(out_pro):
        in_pro = find_project(input_pcb) if input_pcb else None
        if in_pro and os.path.isfile(in_pro) and os.path.abspath(in_pro) != os.path.abspath(out_pro):
            shutil.copyfile(in_pro, out_pro)              # carry the user's real project over
        else:
            with open(out_pro, "w") as f:                 # seed a minimal valid project
                json.dump({"board": {"design_settings": {"rules": {}, "rule_severities": {}}},
                           "meta": {"filename": os.path.basename(out_pro), "version": 1},
                           "net_settings": {"classes": [], "meta": {"version": 0}}},
                          f, indent=2)
    # Carry the input's other siblings (copy_board.SIBLING_EXTS) the same way:
    # the .kicad_dru (#498: the router routed to its per-layer clearances, and
    # every grader resolves them from the OUTPUT board's sibling), the
    # .design-brief.json (#711: the declared intent, without which the next
    # grade infers every edge from the current pose, #1190) and the .kicad_prl.
    # Never overwrite an existing output sibling. A routing writer has already
    # seeded them (seed_project_for_output); this covers a caller that did not
    # write the board through one.
    carry_input_siblings(output_pcb, input_pcb, skip=(".kicad_pro",))
    # --escalation off: the floors follow what the RUN asked for and the
    # copper it added, never an object the input already held below a
    # declared rule (an input pad drill under the hole floor): those are
    # reported at the end, and KiCad's DRC flags them.
    _promised = _rules_are_promised()
    if _promised and minima is None:
        minima = run_added_minima(output_pcb, input_pcb)

    # The records (origin, protected nets, ...) as the board holds them: the
    # newer of the project's copy and the board file's, which is where a GUI
    # session's records survive the user's KiCad save (tool_records).
    import tool_records
    proj = tool_records.load_project(out_pro)
    # The board's DECLARED manufacturing floors, before this function lowers
    # them to whatever was routed. Kept so the relaxation can be disclosed
    # (see _fab_floor_disclosure): a clearance clamp is a grading decision, a
    # track/via floor is a statement about what the fab can make.
    _rules_before = _effective_rules(proj)
    # The floors the board declared BEFORE this chain touched anything. Seeded
    # on the first writeback and carried down with the project (same mechanism
    # as protected_nets / net_impedance, #521), so step N still knows what step
    # 0 started from. Without it the disclosure below compares against its
    # immediate input and goes silent for every step after the first -- which
    # is exactly how run 14 shipped 10 vias under its declared 0.5 mm with one
    # banner at R1 and none at R4 or R5.
    _origin, _origin_seeded = seed_fab_floor_origin(proj, _rules_before)
    from fab_tiers import project_default_class_clearance as _pdcc
    _class_before = _pdcc(proj)     # #1160
    # #1493: what THIS step started from, for the banner. A routing engine's
    # in-run floor sync (route.py #650) writes the output project mid-run, so
    # by now its lowering reads as the input -- "unchanged by this step" in
    # the log that printed it. A floor the input project declared higher was
    # lowered by this step.
    _banner_before = dict(_rules_before)
    if input_pcb:
        try:
            _ip = find_project(input_pcb)
            if os.path.isfile(_ip) and os.path.abspath(_ip) != os.path.abspath(out_pro):
                for _k, _v in _effective_rules(tool_records.load_project(_ip)).items():
                    _c = _banner_before.get(_k)
                    if isinstance(_v, (int, float)) and isinstance(_c, (int, float)) \
                            and _v > _c + _FLOOR_EPS:
                        _banner_before[_k] = _v
        except Exception:                                    # noqa: BLE001
            pass
    # `minima` lets a caller that ALREADY has the board in memory supply these
    # instead of us re-parsing the file. The GUI does: scan_board_minima ->
    # parse_kicad_pcb allocates thousands of GC-tracked objects, and the GUI
    # calls this from inside a wx timer dispatch where that allocation burst
    # triggers a mid-dispatch collection that segfaults (see
    # gui_utils.board_minima_from_live). CLI callers pass nothing and scan as
    # before, so file-to-file behaviour is unchanged.
    in_the_file = minima is None
    if in_the_file:
        minima = scan_board_minima(output_pcb)
    clr = clearance if clearance is not None else project_copper_clearance(proj)
    # #1842: the board's micro vias are held by a rule of their own in the
    # .kicad_dru (carried over just above), not by lowering the board-wide
    # annular and copper-to-hole minimums the through vias are graded at
    _micro_via_rule(output_pcb, _rules_before, clr, verbose)
    # ...and so is a net that had no way as far from the edge as the board asks
    # (by the copper of the file: the plugin's open board is ahead of its own,
    # and gui_utils.live_edge_rules has read it step by step)
    if in_the_file:
        _edge_rules(output_pcb, _rules_before.get('min_copper_edge_clearance') or edge_clearance, verbose)
    targets = compute_targets(clearance=clr, hole_clearance=hole_clearance,
                              hole_to_hole=hole_to_hole, edge_clearance=edge_clearance,
                              track_width=track_width, via_diameter=via_diameter,
                              via_drill=via_drill, minima=minima,
                              copper_holes=copper_holes,
                              override_floor=_routed_min_clearance(input_pcb, proj))
    # #498: a .kicad_dru rule may legally RELAX clearance on its layer, and
    # KiCad's rules.min_clearance is an ABSOLUTE floor that outranks custom
    # rules -- cap the recorded floor at the smallest rule value, or the ruled
    # layers re-manufacture phantom violations on copper routed at the rule.
    # RULE-ONLY, deliberately: `class_clearance` is left alone (#900). A dru
    # rule REPLACES the pair clearance on ITS layer and already outranks the
    # class, so lowering the class to a B.Cu rule's value would weaken grading
    # on every layer the rule does not cover, for no DRC benefit.
    _dru_min = None
    try:
        from kicad_dru import min_rule_clearance
        _dru_min = min_rule_clearance(output_pcb)
        if _dru_min is not None and targets.get("min_clearance") \
                and _dru_min < targets["min_clearance"]:
            targets["min_clearance"] = _dru_min
    except Exception:
        pass
    # #1369: what min_clearance would be WITHOUT the #530 pad-override cap
    # and the #498 .kicad_dru cap -- the clearance the step routed the board
    # at -- and the rule before this write; the provenance record compares
    # the two. A dru rule binds only the items its condition names, so its
    # value is not a minimum the board declares for everything else (#2060).
    _mc_uncapped = None
    if targets.get("min_clearance") is not None:
        _mc_uncapped = _class_clearance(targets)
    _mc_before = (((proj.get("board") or {}).get("design_settings") or {})
                  .get("rules") or {}).get("min_clearance")
    # #856: severities are the project author's statement of what counts as a
    # violation. A routing step relaxes them ONLY when asked
    # (--relax-drc-severities / the GUI checkbox); the numeric floors above are
    # a different act and stay.
    if relax_severities or extra_ignore:
        plan = severity_plan(keep_courtyards=keep_courtyards, keep_mask=keep_mask,
                             keep_footprint=keep_footprint, keep_thermal=keep_thermal,
                             extra_ignore=extra_ignore)
        if not relax_severities:
            plan = {cat: "ignore" for cat in extra_ignore}
    else:
        plan = {}
    # #1492: non-Default classes at the step's CEILING (min(class, ceiling)),
    # each lowered further only by a descent on one of its own nets
    _lowered_classes = {}
    from list_nets import board_ordinary_clearance
    changes = apply_targets_to_project(proj, targets, plan,
                                       diff_pair_gap=diff_pair_gap,
                                       diff_pair_width=diff_pair_width,
                                       clamp_nondefault_netclasses=clamp_nondefault_netclasses,
                                       class_ceiling=class_ceiling,
                                       class_descents=(nondefault_class_descents(output_pcb)
                                                       if clamp_nondefault_netclasses
                                                       else None),
                                       lowered_classes=_lowered_classes,
                                       ordinary=board_ordinary_clearance(output_pcb))
    # (a run that promised the board's rules kept KiCad's own distance where the project says nothing)
    _edge_said = _effective_rules(proj).get("min_copper_edge_clearance")
    if _edge_said is not None or not _promised:
        write_edge_rule(output_pcb, _edge_said, verbose)
    # Machine-readable record of what this call wrote (LAST_PROJECT_WRITES:
    # nothing publishes it yet). Replaced per call, never appended.
    LAST_PROJECT_WRITES[:] = list(changes)
    if _origin_seeded:
        # Custody: the board's ORIGINAL floors are recorded on the first
        # writeback even when nothing else moved. (#856 made a no-change run
        # common -- severities used to guarantee a write -- and the origin
        # must not depend on some other key having changed.)
        proj.setdefault("kicad_routing_tools", {})["fab_floor_origin"] = _origin
        changes = list(changes) + ["kicad_routing_tools.fab_floor_origin: recorded"]
        LAST_PROJECT_WRITES[:] = list(changes)
    # #1369: a min_clearance lowered for a pad override is recorded as such,
    # so --escalation board reads the board's own minimum, not the override.
    if _mc_uncapped is not None and record_pad_override_floor(
            proj, _mc_before, _mc_uncapped):
        from fab_tiers import PAD_OVERRIDE_FLOOR_KEY
        _rec1369 = (proj.get("kicad_routing_tools") or {}).get(PAD_OVERRIDE_FLOOR_KEY)
        changes = list(changes) + [
            f"kicad_routing_tools.{PAD_OVERRIDE_FLOOR_KEY}: "
            + (f"rules.min_clearance {_rec1369['rule']} mm is capped at a pad "
               f"clearance override or a .kicad_dru clearance; the board's own "
               f"is {_rec1369['board']} mm"
               if _rec1369 else "dropped (the rule is the board's own)")]
        LAST_PROJECT_WRITES[:] = list(changes)
    # #1160: a Default class lowered by an automatic descent, not a request.
    _ccr, _ccr_here = record_class_clearance_descent(proj, _class_before)
    if _ccr_here:
        changes = list(changes) + [
            f"kicad_routing_tools.{CLASS_CLEARANCE_RELAXED_KEY}: recorded"]
        LAST_PROJECT_WRITES[:] = list(changes)
    _ccr_lines = class_clearance_disclosure(_ccr, _ccr_here, _pdcc(proj))
    if record_nondefault_class_descents(proj, _lowered_classes):
        changes = list(changes) + [
            f"kicad_routing_tools.{CLASS_CLEARANCE_RELAXED_CLASSES_KEY}: recorded"]
        LAST_PROJECT_WRITES[:] = list(changes)
    _ccr_lines = list(_ccr_lines) + nondefault_class_descent_disclosure(_lowered_classes)
    # A copper-to-hole floor this step needs ABOVE the one the project already
    # declares is not written: the writer only lowers. Say so, or the step's
    # "holds X" reads as the project's value.
    _hc_now = _rules_before.get("min_hole_clearance")
    _hc_want = targets.get("min_hole_clearance") if hole_clearance is not None else None
    if isinstance(_hc_now, (int, float)) and _hc_want is not None \
            and _hc_want > _hc_now + _FLOOR_EPS:
        _ccr_lines = list(_ccr_lines) + [
            f"  Copper-to-hole floor stays {_hc_now:g} mm, below the "
            f"{_hc_want:g} mm this step's copper holds: a routing step never "
            f"raises a floor, so the lower value an earlier step wrote stands"]
    # #2105: what this step's in-run floor sync already wrote into this
    # project belongs in the step's PROJECT_WRITES_JSON too.
    _inrun = _INRUN_PROJECT_WRITES.pop(os.path.abspath(out_pro), [])
    if not changes:
        if verbose:
            print(f"  DRC settings already consistent ({out_pro})")
            if _inrun:
                print("PROJECT_WRITES_JSON: " + json.dumps(
                    {"project": out_pro, "writes": list(_inrun),
                     "inrun_writes": _inrun}, sort_keys=True))
            # The floors did not move, but they may ALREADY be under the
            # board's original declaration from an earlier step -- and that is
            # still true of the board being shipped. Say so.
            for line in _fab_floor_disclosure(output_pcb, _banner_before, proj,
                                              _origin) + _ccr_lines:
                print(line)
        if _promised and verbose:
            report_below_project_rules(output_pcb)
        return out_pro
    # Atomic replace (#513 item 12): a kill mid-dump must not leave a
    # truncated/unparseable project stranding the DRC floor.
    tool_records.stamp_revision(proj)
    _tmp_pro = out_pro + ".tmp"
    with open(_tmp_pro, "w") as f:
        json.dump(proj, f, indent=2)
        f.write("\n")
    os.replace(_tmp_pro, out_pro)
    if verbose:
        print(f"  DRC settings: wrote {len(changes)} value(s) to {out_pro} "
              f"to match the routed floors (close+reopen in KiCad if it "
              f"is open). WRITES, not changes: a key the project never "
              f"declared counts here, and one logical value is written once "
              f"per net class:")
        # LIST them. Pointing at a summary that names three of seventeen is how
        # run 14's netclass via_diameter went 0.6 -> 0.25 and its
        # min_hole_clearance 0.25 -> 0.175 with nothing said about either.
        for c in changes:
            print(f"      {c}")
        # One machine-readable line per writeback (#856/#857): a harness that
        # grades the project must be able to see what the routing step changed
        # in it without grepping prose.
        # `writes` is every write of the step; `inrun_writes` the part of it
        # the step's in-run floor sync made before this writeback ran (#2105).
        print("PROJECT_WRITES_JSON: " + json.dumps(
            {"project": out_pro, "writes": list(_inrun) + list(changes),
             "inrun_writes": _inrun}, sort_keys=True))
    for line in _fab_floor_disclosure(output_pcb, _banner_before, proj,
                                      _origin) + _ccr_lines:
        print(line)
    if _promised and verbose:
        report_below_project_rules(output_pcb)
    return out_pro


def clamp_nondefault_netclasses_on_board(board, targets, *, class_ceiling=None,
                                         class_descents=None, diff_pair_gap=None,
                                         diff_pair_width=None, default_nc=None):
    """THE live-board NON-Default net-class clamp: lower each non-Default class's
    DRC-enforced floors to the values this run actually used. Returns a list of
    change strings (empty when nothing moved, or when the board's pcbnew shape
    is one this cannot read).

    Extracted from `apply_targets_to_board` at #782 so both GUI fronts share one
    implementation. The fanout tab is the reason: it prices its decoupling-cap
    pass at the #768 `--clearance` CEILING when the Min-Clearance override is
    ticked, but finished with `gui_utils.update_live_drc_floors`, which touches
    `m_MinClearance` and the DEFAULT class only. So it ran the pricing half of
    #768's GIVEN branch and not the writeback half -- a Wide-class pair priced at
    min(0.4, 0.2) and then graded by KiCad at the still-0.4 class.

    ``targets`` is the same dict `compute_targets` returns; only the CLASS
    clearance is read -- ``class_clearance``, falling back to ``min_clearance``
    for the hand-built ``{'min_clearance': ceiling}`` dicts `gui_utils` and the
    fanout tab pass (see :func:`_class_clearance`). It must NOT be the capped
    rule floor: a class clamped to one part's 2 mil pad override declares every
    pair in that class legal at 0.05 mm (#900). WHY ONLY CLEARANCE: parity with
    `apply_targets_to_project`'s `_NONDEFAULT_CLAMP_FIELDS` -- clearance is the
    one field KiCad enforces PER CLASS, so it is the only one whose stale value
    manufactures violations. SetTrackWidth / SetViaDiameter / SetViaDrill are
    deliberately ABSENT: they are draw defaults, and lowering them overwrote a
    board's declared per-class geometry with a local escape's stub width. Keep
    this list and the CLI one in step.

    ``default_nc`` is the caller's already-resolved Default class when it has one
    (`apply_targets_to_board` resolves it for its own half); resolved here
    otherwise, so a caller that only wants this clamp -- the fanout tab -- does
    not have to. The Default class is skipped BY IDENTITY and by name, and which
    of those does the work DEPENDS ON THE BUILD: probed on KiCad 10.0.0,
    `m_NetSettings.GetNetclasses()` returns the NON-Default classes only, so
    neither guard fires there -- the enumeration simply never offers it. They
    are for the older shape, `bds.GetNetClasses()`, which DOES include it. Stated
    as measured rather than as "the enumeration returns it too", which was my
    own first wording and is false on the build this was developed against.

    Best-effort across KiCad versions (the non-Default enumeration API varies),
    guarded so an unknown shape simply no-ops rather than raising into a step
    that has already placed its copper.
    """
    MM = 1e6  # mm -> internal nm
    EPS = 1.0  # nm
    changes = []
    try:
        bds = board.GetDesignSettings()
    except Exception:                                          # noqa: BLE001
        return changes
    if default_nc is None:
        try:
            default_nc = _default_netclass_of(bds)
        except Exception:                                      # noqa: BLE001
            default_nc = None
    # Clearance ONLY (parity with _NETCLASS_WRITABLE_FIELDS). The diff-pair
    # gap/width kwargs are accepted for signature compatibility and ignored:
    # they are draw defaults, and lowering them was the #842 ratchet.
    nd_map = {"SetClearance": _class_clearance(targets)}    # routed, not capped (#900)
    if not any(v is not None for v in nd_map.values()) and class_ceiling is None \
            and not class_descents:
        return changes
    other = {}
    ns2 = getattr(bds, "m_NetSettings", None)
    for getter in ("GetNetclasses", "GetNetClasses"):
        src = (ns2 if ns2 is not None and hasattr(ns2, getter)
               else (bds if hasattr(bds, getter) else None))
        if src is None:
            continue
        try:
            m = getattr(src, getter)()
            if hasattr(m, "items"):
                other = dict(m.items())
            elif hasattr(m, "keys"):
                other = {k: m[k] for k in m.keys()}
            if other:
                break
        except Exception:
            pass
    from fab_tiers import asks_more
    ordinary = live_ordinary_clearance(board)
    for cname, nc in (other or {}).items():
        if nc is None or (default_nc is not None and nc is default_nc) \
                or cname == "Default":
            continue
        try:
            if asks_more(nc.GetClearance() / MM, ordinary, cname):
                continue                # a statement of its own, never lowered
        except Exception:                                      # noqa: BLE001
            pass
        for setter, routed in nd_map.items():
            # #1492: the ceiling (min(class, ceiling)), not the routed Default
            # value; a descent on the class's own net lowers it further
            target = nondefault_class_target(cname, routed, class_ceiling,
                                             class_descents)
            if target is None or not hasattr(nc, setter):
                continue
            getter = "Get" + setter[3:]
            if hasattr(nc, getter):
                try:
                    cur = getattr(nc, getter)()
                    if cur is not None and cur <= round(float(target) * MM) + EPS:
                        continue  # only loosen
                except Exception:
                    pass
            try:
                note_live_ordinary_clearance(board)
                getattr(nc, setter)(round(float(target) * MM))
                changes.append(f"net_class[{cname}].{setter} -> {target:.4g} mm")
            except Exception:
                pass
    return changes


def _default_netclass_of(bds):
    """The board's Default net class from a BOARD_DESIGN_SETTINGS, or None.

    The same probe order `apply_targets_to_board` uses inline for its own half:
    KiCad 8+ exposes it on NET_SETTINGS (`m_NetSettings.GetDefaultNetclass`),
    older builds on the settings object's net-class map.
    """
    ns = getattr(bds, "m_NetSettings", None)
    for getter in ("GetDefaultNetclass",):
        src = (ns if ns is not None and hasattr(ns, getter)
               else (bds if hasattr(bds, getter) else None))
        if src is not None:
            try:
                nc = getattr(src, getter)()
                if nc is not None:
                    return nc
            except Exception:
                pass
    if hasattr(bds, "GetNetClasses"):
        try:
            return bds.GetNetClasses().GetDefault()
        except Exception:
            pass
    return None


def apply_targets_to_board(board, targets: dict, sev_plan: dict,
                           diff_pair_gap=None, diff_pair_width=None,
                           clamp_nondefault_netclasses=False,
                           class_ceiling=None):
    """GUI path: apply the same floors + severity plan to a live pcbnew BOARD
    via BOARD_DESIGN_SETTINGS (issue #160). Best-effort and defensive -- the
    pcbnew API field/severity names vary across KiCad versions, so each step is
    guarded. Returns a list of change strings. Caller should mark the board
    modified so the user's next save persists the change.

    ``clamp_nondefault_netclasses`` (parity with apply_targets_to_project) clamps
    the NON-Default net classes' floors down to the routed values. Driven by whether
    routing used --clearance-ceiling (#439/#530: stock classes are aspirational; keeping
    them manufactures phantom sub-class DRC). Pass False (routing HONORED the classes
    -- no --clearance-ceiling / GUI Clearance ceiling box unchecked) to preserve the original
    class spec, for a genuine impedance board whose classes are met."""
    import pcbnew
    MM = 1e6  # mm -> internal nm
    EPS = 1.0  # nm
    bds = board.GetDesignSettings()
    changes = []
    # BEFORE anything is lowered: this runs first in a GUI step, ahead of
    # gui_utils.update_live_drc_floors, and a writer that lowers without seeding
    # leaves the next one to record the already-lowered value (ad7f24de).
    seed_live_fab_floor_origin(board)
    open_live_step(board)
    # The repo's own via-drill floor, which pcbnew has no attribute for: the
    # file writer writes it into the project's rules, so it is held for the
    # session here (only-lower) and counted with the declared floors.
    note_live_session_rule(board, "min_via_drill", targets.get("min_via_drill"))

    # #498 parity with fix_project_for_output: cap min_clearance at the
    # smallest .kicad_dru layer rule (an absolute board floor above a relaxing
    # rule re-manufactures phantom violations on that rule's layer). RULE-ONLY:
    # `class_clearance` is untouched here too (#900).
    _dru_min = None
    try:
        from kicad_dru import min_rule_clearance
        _dru_min = min_rule_clearance(board.GetFileName() or "")
        if _dru_min is not None and targets.get("min_clearance") \
                and _dru_min < targets["min_clearance"]:
            targets = dict(targets)
            targets["min_clearance"] = _dru_min
    except Exception:
        pass
    # #1369: min_clearance without the #530 pad-override cap or the #498
    # .kicad_dru cap, for the provenance record (fix_project_for_output's
    # twin, #2060).
    _mc_uncapped = None
    if targets.get("min_clearance") is not None:
        _mc_uncapped = _class_clearance(targets)

    # rule key -> BOARD_DESIGN_SETTINGS attribute (units: nm). Only loosen.
    attr = {
        "min_clearance": "m_MinClearance",
        "min_track_width": "m_TrackMinWidth",
        "min_via_diameter": "m_ViasMinSize",
        "min_through_hole_diameter": "m_MinThroughDrill",
        "min_hole_to_hole": "m_HoleToHoleMin",
        "min_copper_edge_clearance": "m_CopperEdgeClearance",
        "min_hole_clearance": "m_HoleClearance",
        # #439 parity with apply_targets_to_project (annular is ignore-severity by
        # default, so usually moot, but the CLI lowers it -- keep the two paths
        # writing the same rule set). Guarded by hasattr below for older KiCad.
        "min_via_annular_width": "m_ViasMinAnnularWidth",
        # #505 min copper web. Name varies by KiCad version; the hasattr guard
        # below skips it where absent, and the `not cur` guard keeps a disabled
        # checker disabled (parity with apply_targets_to_project).
        "min_connection": "m_MinConn",
    }
    # What the board DECLARES before this writer touches it. A rule it does not
    # declare is what the file writer sees as a MISSING key (`cur is None`), and
    # it writes the target there outright -- not only-lower against pcbnew's
    # factory stand-in. On a project-less board that is the difference between
    # copper-to-edge 0.2 (the CLI's project) and 0.5 (pcbnew's factory value).
    _declared = live_declared_rules(board) or {}
    _class_declared = live_declares_default_class(board)
    _mc_before = (bds.m_MinClearance / MM) if "min_clearance" in _declared else None
    for key, target in targets.items():
        a = attr.get(key)
        if a is None or target is None or not hasattr(bds, a):
            continue
        if key == "min_connection" and not getattr(bds, a, 0):
            continue    # checker was OFF -- do not switch it on
        if key == "min_copper_edge_clearance" and key not in _declared:
            continue    # nothing said of it: it stays so (write_edge_rule)
        # The file writer writes every rule it targets, so the rule is
        # declared from here on even where only-lower leaves it unmoved.
        note_live_declared(board, (key,))
        tgt_nm = round(float(target) * MM)
        cur = getattr(bds, a)
        cur_declared = cur if key in _declared else None
        if cur is None or (cur_declared is None and abs(cur - tgt_nm) > EPS) \
                or cur > tgt_nm + EPS:
            try:
                setattr(bds, a, tgt_nm)
                changes.append(f"{a}: {(cur or 0)/MM:.4g} -> {target:.4g} mm")
            except Exception:
                pass
    record_live_pad_override_floor(board, _mc_before, _mc_uncapped)   # #1369
    if targets.get("min_hole_clearance") is not None:
        # The file writer's hole-ring record (apply_targets_to_project), on
        # the board's records: the rule the board DECLARED before this writer
        # (None on a project-less board at pcbnew's factory value).
        record_live_hole_ring(board, _declared.get("min_hole_clearance"))

    # Default net class CLEARANCE (the one class field KiCad's DRC enforces).
    # Track/via/drill/diff-pair class values are draw defaults and are never
    # lowered (parity with apply_targets_to_project; the #842 ratchet).
    nc_map = {"SetClearance": _class_clearance(targets)}    # routed, not capped (#900)
    default_nc = None
    for getter in ("GetDefaultNetclass",):           # KiCad 8+: NET_SETTINGS
        ns = getattr(bds, "m_NetSettings", None)
        if ns is not None and hasattr(ns, getter):
            try:
                default_nc = getattr(ns, getter)()
            except Exception:
                default_nc = None
            break
    if default_nc is None and hasattr(bds, "GetNetClasses"):  # older KiCad
        try:
            default_nc = bds.GetNetClasses().GetDefault()
        except Exception:
            default_nc = None
    if default_nc is not None:
        for setter, target in nc_map.items():
            if target is None or not hasattr(default_nc, setter):
                continue
            getter = "Get" + setter[3:]
            # A class the board does not declare (pcbnew's stock one on a
            # project-less board) is set to the routed value outright: the file
            # writer CREATES the class at it there, it does not lower a stock 0.2.
            if hasattr(default_nc, getter):
                try:
                    cur = getattr(default_nc, getter)()
                    tgt_nm = round(float(target) * MM)
                    if cur is not None and _class_declared and cur <= tgt_nm + EPS:
                        continue  # only loosen (lower); never raise
                    if cur is not None and not _class_declared \
                            and abs(cur - tgt_nm) <= EPS:
                        note_live_declared(board, (DEFAULT_CLASS_CLEARANCE_KEY,))
                        continue  # already there; now declared
                except Exception:
                    pass
            try:
                note_live_ordinary_clearance(board)
                getattr(default_nc, setter)(round(float(target) * MM))
                note_live_declared(board, (DEFAULT_CLASS_CLEARANCE_KEY,))
                changes.append(f"net_class[Default].{setter} -> {target:.4g} mm")
            except Exception:
                pass

    # NON-Default net classes (#295 parity with the CLI apply_targets_to_project).
    # ONE SPELLING (#782): the body lives in
    # `clamp_nondefault_netclasses_on_board` above, because the GUI's fanout tab
    # needs exactly this clamp and reached it through neither this function nor
    # the CLI writeback -- it finishes with gui_utils.update_live_drc_floors,
    # which writes the DEFAULT class only. A second copy over there is the
    # bug class #736/#747/#775 each fixed once in the placement engine.
    if clamp_nondefault_netclasses:
        # #1492: at the step's ceiling, each class lowered further only by a
        # descent on its own net (read through the board's project)
        _path = ""
        try:
            _path = board.GetFileName() or ""
        except Exception:                                    # noqa: BLE001
            pass
        changes.extend(clamp_nondefault_netclasses_on_board(
            board, targets, class_ceiling=class_ceiling,
            class_descents=nondefault_class_descents(_path) if _path else None,
            diff_pair_gap=diff_pair_gap,
            diff_pair_width=diff_pair_width, default_nc=default_nc))

    # Severities. Map our category strings to pcbnew DRCE_* codes (best-effort).
    sev_const = {"ignore": getattr(pcbnew, "RPT_SEVERITY_IGNORE", 0),
                 "warning": getattr(pcbnew, "RPT_SEVERITY_WARNING", 2),
                 "error": getattr(pcbnew, "RPT_SEVERITY_ERROR", 3)}
    rank = {sev_const["ignore"]: 0, sev_const["warning"]: 1, sev_const["error"]: 2}
    code = {
        "courtyards_overlap": "DRCE_OVERLAPPING_FOOTPRINTS",
        "malformed_courtyard": "DRCE_MALFORMED_COURTYARD",
        "npth_inside_courtyard": "DRCE_NPTH_IN_COURTYARD",
        "pth_inside_courtyard": "DRCE_PTH_IN_COURTYARD",
        "solder_mask_bridge": "DRCE_SOLDERMASK_BRIDGE",
        "annular_width": "DRCE_ANNULAR_WIDTH",
        "lib_footprint_issues": "DRCE_LIBRARY_FOOTPRINT_ISSUES",
        "lib_footprint_mismatch": "DRCE_LIBRARY_FOOTPRINT_MISMATCH",
        "starved_thermal": "DRCE_STARVED_THERMAL",
    }
    _sev_api = (hasattr(bds, "SetSeverity") and hasattr(bds, "GetSeverity")
                and all(hasattr(pcbnew, c) for c in code.values()))
    if sev_plan and not _sev_api:
        # KiCad 10.0.0's SWIG has no SetSeverity and no DRCE_* / RPT_SEVERITY_*
        # names, and GetSeverity returns an opaque pointer (probed): there is
        # no way to change a severity from here. Say so -- the CLI writes the
        # relaxation into its project, and silence here read as "done". Nothing
        # is changed, so nothing is recorded under saved_severities either.
        print("  (DRC severities NOT relaxed: this pcbnew's scripting API "
              "cannot change a rule severity -- set them in Board Setup > "
              "Violation Severity if you want them relaxed)")
    if _sev_api:
        name_of = {v: k for k, v in sev_const.items()}
        # What the board DECLARES for a category: its project's
        # rule_severities, or this session's own setting. One it does not
        # declare is "error" to the file writer (`sev.get(cat, "error")`), so it
        # is here too -- for the decision and for the record below.
        try:
            _path = board.GetFileName() or ""
        except Exception:
            _path = ""
        _proj_sev = ((((_project_doc(_path).get("board") or {})
                       .get("design_settings") or {}).get("rule_severities")
                      or {}) if _path else {})
        _sess = _LIVE_DECLARED.get(live_board_key(board), set())
        saved = {}
        for cat, level in sev_plan.items():
            cname = code.get(cat)
            drce = getattr(pcbnew, cname, None) if cname else None
            if drce is None:
                continue
            tgt = sev_const[level]
            try:
                cur = bds.GetSeverity(drce)
                cur_name = (name_of.get(cur, "error")
                            if cat in _proj_sev or f"severity:{cat}" in _sess
                            else "error")
                if _SEV_RANK.get(level, 2) < _SEV_RANK.get(cur_name, 2):
                    bds.SetSeverity(drce, tgt)               # only loosen
                    note_live_declared(board, (f"severity:{cat}",))
                    saved.setdefault(cat, cur_name)
                    changes.append(f"severity[{cat}] -> {level}")
            except Exception:
                pass
        if saved:
            # #856: the value a severity had before a tool lowered it, the
            # FIRST writer's, as apply_targets_to_project records it -- into
            # the board's records (tool_records), so it survives KiCad's save.
            def _record(ns):
                rec = ns.setdefault("saved_severities", {})
                added = {c: v for c, v in saved.items() if c not in rec}
                rec.update(added)
                return bool(added)
            try:
                import tool_records
                tool_records.update_live_namespace(board, _record)
            except Exception:
                pass
    return changes


def main():
    ap = argparse.ArgumentParser(
        description="Make a routed board's KiCad DRC settings consistent with the routed floors.")
    ap.add_argument("board", help="Path to the .kicad_pcb (or .kicad_pro) file")
    # Routing parameters (match what you passed route.py); each defaults to the
    # board's own minimum / the project clearance when omitted.
    ap.add_argument("--clearance", type=float, default=None,
                    help="Copper clearance floor in mm (default: project Default net-class clearance)")
    ap.add_argument("--hole-clearance", type=float, default=None,
                    help="Hole/copper clearance floor in mm (default: copper clearance)")
    ap.add_argument("--hole-to-hole", type=float, default=None,
                    help="Hole-to-hole clearance floor in mm (routing --hole-to-hole-clearance)")
    ap.add_argument("--edge-clearance", type=float, default=None,
                    help="Copper-to-edge clearance floor in mm (routing --board-edge-clearance)")
    ap.add_argument("--track-width", type=float, default=None,
                    help="Min track width in mm (default: smallest track on the board)")
    ap.add_argument("--via-size", type=float, default=None,
                    help="Min via diameter in mm (default: smallest via on the board)")
    ap.add_argument("--via-drill", type=float, default=None,
                    help="Min hole/drill diameter in mm (default: smallest drill on the board)")
    ap.add_argument("--diff-pair-gap", type=float, default=None,
                    help="Accepted for compatibility and ignored (#842): the net class's "
                         "diff-pair gap is a draw default, never written.")
    ap.add_argument("--diff-pair-width", type=float, default=None,
                    help="Accepted for compatibility and ignored (#842): the net class's "
                         "diff-pair width is a draw default, never written.")
    ap.add_argument("--relax-severities", action="store_true",
                    help="Lower the non-routing DRC severities (courtyard shapes, solder-mask "
                         "bridges, footprint/library issues -> ignore; starved_thermal and "
                         "courtyards_overlap -> warning). OFF by default (#856); the previous "
                         "values are recorded under kicad_routing_tools.saved_severities.")
    ap.add_argument("--keep-courtyards", action="store_true", help="Do not ignore courtyard categories")
    ap.add_argument("--keep-mask", action="store_true", help="Do not ignore solder-mask bridge")
    ap.add_argument("--keep-footprint", action="store_true",
                    help="Do not ignore footprint/library categories (annular_width, lib_footprint_*)")
    # Shared DRC-fix flags (--keep-thermal, --enable-used-layers; also
    # --relax-drc-severities, which this script does not read -- its own
    # --relax-severities above is the switch); the standalone script always
    # fixes, so --no-fix-drc-settings is omitted.
    add_drc_fix_args(ap, include_no_fix=False)
    ap.add_argument("--ignore", nargs="+", default=[], metavar="CAT",
                    help="Extra severity categories to set to ignore")
    ap.add_argument("--ignore-warnings", action="store_true",
                    help="Set every category currently at 'warning' severity to 'ignore' "
                         "(hides all warning markers; errors are untouched)")
    ap.add_argument("--dry-run", action="store_true", help="Show changes without writing")
    from fab_tiers import (add_fab_tier_args, fab_tier_from_args,
                           set_default_fab_tier, fab_floor_min)
    add_fab_tier_args(ap)
    args = ap.parse_args()
    set_default_fab_tier(*fab_tier_from_args(args))
    from list_nets import board_ordinary_clearance

    pro = find_project(args.board)
    if not os.path.isfile(pro):
        # Seed a minimal valid project rather than refusing (mirrors
        # fix_project_for_output): a board WITHOUT a sibling .kicad_pro is the
        # worst case this tool exists for -- KiCad auto-creates one with
        # DEFAULT constraints and a fine-pitch board storms with hundreds of
        # annular/track/hole "violations" (#295, zynq_ad9364's cp'd final).
        if args.dry_run:
            sys.exit(f"error: no project file at {pro} (would seed one; re-run without --dry-run)")
        print(f"  No project file at {pro} - seeding a minimal one")
        with open(pro, "w") as f:
            json.dump({"board": {"design_settings": {"rules": {}, "rule_severities": {}}},
                       "meta": {"filename": os.path.basename(pro), "version": 1},
                       "net_settings": {"classes": [], "meta": {"version": 0}}},
                      f, indent=2)

    import tool_records
    proj = tool_records.load_project(pro)

    # Compute the floors (routing params; sizes fall back to the board minima,
    # clearance to the project's Default net-class clearance) and the severity
    # plan, then apply with only-loosen semantics via the shared logic.
    pcb_path = args.board if args.board.endswith(".kicad_pcb") else os.path.splitext(args.board)[0] + ".kicad_pcb"
    if args.enable_used_layers and not args.dry_run:
        enable_used_layers(pcb_path)
    minima = scan_board_minima(pcb_path)
    clearance = args.clearance if args.clearance is not None else project_copper_clearance(proj)
    # When a size / hole-to-hole floor isn't given explicitly, fall back to the
    # selected fab tier's deepest floor (issue #237) so the written DRC documents
    # the chosen fab capability; compute_targets still takes the SMALLER of this and
    # any tighter object already on the board.
    try:
        from list_nets import copper_layer_count
        _ncu = copper_layer_count(pcb_path)
    except (OSError, ImportError):
        _ncu = 2
    _fab = fab_floor_min(_ncu)
    targets = compute_targets(
        clearance=clearance, hole_clearance=args.hole_clearance,
        hole_to_hole=args.hole_to_hole if args.hole_to_hole is not None else _fab['hole_to_hole'],
        edge_clearance=args.edge_clearance,
        track_width=args.track_width if args.track_width is not None else _fab['track_width'],
        via_diameter=args.via_size if args.via_size is not None else _fab['via_diameter'],
        via_drill=args.via_drill if args.via_drill is not None else _fab['via_drill'],
        minima=minima,
        override_floor=_routed_min_clearance(None, proj))
    # #856: the category plan is opt-in (--relax-severities). An explicit
    # --ignore CAT / --ignore-warnings is its own request and works without it.
    if args.relax_severities:
        plan = severity_plan(keep_courtyards=args.keep_courtyards, keep_mask=args.keep_mask,
                             keep_footprint=args.keep_footprint, keep_thermal=args.keep_thermal,
                             extra_ignore=args.ignore)
    else:
        plan = {cat: "ignore" for cat in args.ignore}
    changes = apply_targets_to_project(proj, targets, plan,
                                       ignore_current_warnings=args.ignore_warnings,
                                       diff_pair_gap=args.diff_pair_gap,
                                       diff_pair_width=args.diff_pair_width,
                                       clamp_nondefault_netclasses=True,  # #439: clamp to the routed floor
                                       ordinary=board_ordinary_clearance(pcb_path))
    if not args.dry_run:
        write_edge_rule(pcb_path, _effective_rules(proj).get("min_copper_edge_clearance"))

    if not changes:
        print(f"{pro}: already consistent, nothing to change.")
        return

    print(f"{pro}:")
    for c in changes:
        print(f"  {c}")

    if args.dry_run:
        print("(dry run -- not written)")
        return

    tool_records.stamp_revision(proj)
    with open(pro, "w") as f:
        json.dump(proj, f, indent=2)
        f.write("\n")
    print(f"\nWrote {pro}. Constraints only loosened toward the routed floor; "
          f"shorts / unconnected are unchanged.")
    print("NOTE: if the board is open in KiCad, close it first and reopen -- "
          "KiCad overwrites the project file on save.")


if __name__ == "__main__":
    main()
