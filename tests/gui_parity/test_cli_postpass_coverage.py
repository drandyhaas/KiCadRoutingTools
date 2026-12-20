#!/usr/bin/env python3
"""Class-2 coverage lint: every CLI main() post-engine finalization pass must
have a GUI counterpart.

CLI fronts and the GUI tabs call the SAME shared engine functions (batch_route,
create_plane, generate_bga_fanout, ...), so a fix INSIDE those is inherited by
both for free (Class 1). The drift happens when a CLI `main()` runs an extra
pass AFTER its engine call -- clean_plane_copper, oracle_reconnect,
fix_project_for_output, ... -- that the GUI must separately replicate (Class 2).
That is exactly how the set11 GUI board shipped 35 plane shorts the CLI board
didn't have: repair_planes.main() ran clean_plane_copper on its
output file and the planes tab never did.

This lint has no gate-able runtime; it is a STATIC guard:
  A. Every known post-pass called in a CLI main() is registered here.
  B. Every registered post-pass in active CLI use has >=1 GUI counterpart symbol
     present in kicad_routing_plugin/ (the actual regression check -- catches a
     renamed/removed GUI counterpart).
  C. DISCOVERY: any symbol from a pure-finalization module (kicad_oracle,
     fix_kicad_drc_settings) called in a CLI main() but NOT registered fails,
     so a NEW CLI-only post-pass can't be added without wiring the GUI.

Pure Python, no wx / no pcbnew.  Run: python3 tests/gui_parity/test_cli_postpass_coverage.py
"""
import ast
import glob
import os
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PLUGIN = REPO / "kicad_routing_plugin"

# CLI front mains to audit. route.py/route_diff/*_fanout put their finalization
# INSIDE the shared engine (Class 1) -- included so the discovery pass still
# guards them if that ever changes.
# #381 D8: bga_fanout.py / qfn_fanout.py are THIN WRAPPERS ('from pkg import
# main') with no main() def, so scanning them saw nothing -- the fanout
# post-passes (run_drc graze audit, fix_project_for_output) were a blind spot.
# Point at the package __init__ where main() actually lives.
# #522 layout: the CLI mains live under py_router/.
# #725: place_fanout_clearance.py was absent, so this gate never scanned the
# decoupling-cap repair CLI even though its main() runs two tracked post-passes
# (warn_if_missing_project_floor, fix_project_for_output). That matters
# specifically because the cap-repair engine now reads the sibling .kicad_pro
# and .kicad_dru for its own arithmetic: dropping the project on the way out
# does not just cost the next step its DRC floor, it silently changes what the
# NEXT cap-repair run prices at.
CLI_MAINS = ["py_router/route.py", "py_router/route_diff.py",
             "py_router/route_planes.py", "py_router/repair_planes.py",
             "py_router/bga_fanout/__init__.py",
             "py_router/qfn_fanout/__init__.py",
             "py_placer/place_fanout_clearance.py",
             # #892: the pose setter WRITES boards, so a finalization pass
             # added to its main() would be the same CLI-only drift. It has
             # none today by construction -- the sibling carry and the legality
             # grade live in `placement/pose_ops.py`, which both fronts call --
             # and scanning it is what keeps that true.
             "py_placer/place_pose.py",
             # The placement CLI writes boards too; the GUI's Place button
             # runs it through the placement skill.
             "py_placer/place_simple.py"]

# Known post-engine passes -> GUI counterpart symbol(s). A pass is "covered" if
# ANY listed symbol appears anywhere under kicad_routing_plugin/. Keep the RHS
# to symbols that genuinely evidence the GUI running the same finalization.
REGISTRY = {
    # plane dead-end / graze cleanup (this session's fix)
    'clean_plane_copper': ['_run_plane_copper_cleanup', 'compute_plane_copper_cleanup'],
    # KiCad-oracle recheck after plane repair AND route.py's plane-finalize
    # oracle leg (#562). IPC: the staged-save core is the adapter's
    # apply_oracle_reconnect (it snapshot-saves the live board, routes the
    # links kicad-cli reports missing, and applies them in one commit); the
    # signal tab consumes results_data['plane_finalize_oracle'] after apply.
    # The planes tab has no oracle hook since #562 -- after plane CREATION the
    # remaining gaps belong to the route step's finalize.
    'oracle_reconnect': ['apply_oracle_reconnect', 'oracle_reconnect',
                         'plane_finalize_oracle'],
    # Plane finalize (#562): repair_planes runs INSIDE batch_route (Class 1)
    # for both fronts -- under return_results it merges its board delta into
    # results_data and posts the oracle spec; the plugin-side evidence is
    # swig_gui's plane_finalize_oracle consumption.
    'repair_planes': ['plane_finalize_oracle'],
    # DRC-floor / project-file writeback after routing
    'fix_project_for_output': ['_write_drc_floors', 'update_live_drc_floors'],
    # #521: protected-nets record in the sibling .kicad_pro after routing.
    # Engines NOTE candidates (matched groups, routed pairs); each front's
    # writeback PERSISTS them: CLI mains here, GUI at plan end
    # (ai_plan._write_drc_floors) + per manual step (update_live_drc_floors).
    'persist_protected_nets': ['_write_drc_floors', 'update_live_drc_floors'],
    # #521 companion: per-net impedance declarations recorded the same way.
    'persist_impedance_specs': ['_write_drc_floors', 'update_live_drc_floors'],
    # #1379 companion: the power-net widths a step was asked for, recorded so
    # board_score measures the board against them (disclosed, not counted).
    'persist_power_widths': ['_write_drc_floors', 'update_live_drc_floors'],
    # #678 companion: the balls a BGA fanout promised to serve by fill contact,
    # recorded in the sibling .kicad_pro so a later route step's plane finalize
    # can audit the promise. Same shape and same two GUI writeback sites as its
    # two siblings above -- bga_fanout.main() persists on the CLI, the plan end
    # (ai_plan._write_drc_floors) and each manual step
    # (gui_utils.update_live_drc_floors) persist in the GUI.
    'persist_pour_served_pads': ['_write_drc_floors', 'update_live_drc_floors'],
    # The parts qfn_fanout's lattice method laid (the engine notes them), so a
    # later fanout step lays them no more: qfn_fanout's main persists them into
    # the output project, the GUI at the same two step boundaries as #678's.
    'persist_qfn_lattice_parts': ['_write_drc_floors', 'update_live_drc_floors'],
    # A rung the QFN lattice method kept: qfn_fanout's main declares its net
    # class in the output project after the floor writeback; the fanout tab's
    # apply declares the same plan at its writeback -- on this branch into the
    # project file with the CLI's own declare_rung_classes (kipy cannot write
    # a live net class), main's SWIG tab on the live board.
    'declare_rung_classes': ['declare_lattice_rungs_live', 'declare_rung_classes'],
    # #1807: the improvement gate's record of a step's net trade (the gate
    # notes it inside batch_route on both fronts); route.py's main persists it
    # into the output project, the Route tab's apply and the shared GUI record
    # writer onto the live board.
    'persist_lap_history': ['persist_lap_history'],
    # --defer-audits: the record of the audits a route step left to the
    # chain's last route step (batch_route notes it on both fronts); written
    # at the same step boundaries as the gate's trade record.
    'persist_deferred_audits': ['persist_deferred_audits'],
    # GND return vias near signal vias
    'add_gnd_vias_to_existing_board': ['add_gnd_vias_to_existing_board'],
    # run-6 fix 1.7: castellated-landing retract (route.py + both plane
    # mains); GUI twin applies the shared compute core to the live board.
    'retract_castellated_landings': ['apply_castellated_landing_retract',
                                     'compute_castellated_landing_retract'],
    # #962: the ship-time Type VII stamp on a WRITTEN board (repair_planes'
    # main, after its oracle reconnect). The GUI decides with the same core,
    # fab_notes.via_protection_stamps, on the vias it creates
    # (gui_utils.run_kicad_oracle_on_live_board), and applies them through
    # apply_via_protection.
    'ship_via_protection_file': ['via_protection_stamps'],
    # #962: route_planes' main stamps its --add-gnd-vias dicts with the core
    # itself; the GUI runs the core wherever it creates vias.
    'via_protection_stamps': ['via_protection_stamps'],
    'apply_stamps_in_memory': ['via_protection_stamps'],
    'print_via_protection_record': ['via_protection_stamps'],
    'via_snapshot': ['via_protection_stamps'],
    # #1195: the fanout writeback -- which floors a step may lower (none for a
    # QFN run with no copper, no via floors without a via) and the keywords
    # they are written with. bga_fanout's and qfn_fanout's mains and the fanout
    # tab's apply all decide with it before their writeback.
    'fanout_fix_kwargs': ['_apply_fanout_results'],
    # #1319: the same rule for a pour -- no size or copper-to-hole floor for
    # copper the step did not draw. route_planes' main counts its copper off
    # the files (drawn_copper_items, which also feeds its #1577 copper-to-hole
    # census, less the soft-joint bridges); the Planes tab's apply decides
    # with the same function from the copper it applied, less the same
    # bridges (plane_floor_segments).
    'plane_fix_kwargs': ['_apply_results_to_board_body'],
    'drawn_copper_items': ['plane_floor_segments'],
    # #1369: route_diff writes the copper-to-hole floor it HELD, lowered only
    # to what the copper it drew needs (off the files on the CLI). The
    # Differential tab decides with the same two cores (step_copper_to_hole,
    # held_hole_clearance) from the copper it applied.
    'step_hole_clearance': ['_held_hole_clearance'],
    # #857: the end-of-run `Design rules [...]` line (and, CLI-only, the
    # --strict-sizes exit 3). route.py's line comes from inside batch_route on
    # both fronts; route_diff / route_planes / the fanouts print it from their
    # mains, and their GUI tabs call the same helper after the engine
    # (differential_gui, planes_gui, fanout_gui), so the log says the same.
    'finish_design_rules': ['finish_design_rules'],
}
# NOTE (deliberately NOT registered): move_copper_graphics_to_silkscreen runs
# inside the shared plane WRITER (plane_io), not a main() -- so this gate, which
# discovers CLI main() post-passes, does not see it. It is NOT "inherited" by the
# GUI though: the GUI applies copper to the live board and never calls the text
# writers, so parity there comes from a HAND-WRITTEN twin -- on IPC that is the
# adapter's move_copper_graphics_to_silkscreen (kipy), called from the route and
# planes apply paths. Any new writer-level pass needs the same treatment.
#
# #908 made that twin pair carry a DECISION as well as a walk (a footprint with
# pads owns functional copper and is exempt from the move). Both fronts read the
# one predicate kicad_parser.footprint_copper_is_functional rather than each
# counting pads its own way, and tests/test_908_writer_owner_gate.py measures
# the two fronts against each other on real boards.
#
# The text twin (#2104) is the same shape: kicad_writer.
# move_copper_text_to_silkscreen in the writers (output_writer, kicad_writer,
# plane_io), gui_utils.move_copper_text_off_copper_board on EVERY GUI apply
# path (swig_gui, planes_gui, differential_gui and fanout_gui, each gated on
# the shared "Move copper text" box), one mapping
# kicad_parser.copper_text_destination, and
# tests/gui_parity/test_2104_copper_text_gui.py measuring the fronts.
#
# OPEN GAP (2026-07-28): kicad_writer.strip_zero_length_edge_cuts sits in exactly
# that position -- wired into output_writer / plane_io / kicad_writer beside the
# silkscreen movers -- and has NO GUI twin yet. Consequence: a board routed
# through the CLI comes back with its null-length Edge.Cuts primitives dropped
# (KiCad grades each as invalid_outline and slows to a crawl: 656s -> 2.7s on
# pinci), while the same board routed through the GUI keeps them, because the
# GUI mutates the user's open document rather than authoring a file. The twin
# would be gui_utils.strip_zero_length_edge_cuts_board(board), called where
# move_copper_graphics_to_silkscreen_board already is (swig_gui _apply path and
# planes_gui). Not shipped blind: removing footprint-embedded Edge.Cuts items
# through the SWIG object API killed the interpreter in every headless attempt
# here, so it needs writing and verifying against a real running KiCad.
#
# fix_kicad_drc_settings is a MODULE; the main() call is
# fix_project_for_output (above).
#
# NOTE (not registered, and out of this lint's sight): a FILE-mode pass inside
# batch_route is CLI-only exactly as a main() post-pass is, but this gate scans
# main() scopes only. #666's scoped cap move is one (route.py
# _cap_moves_to_file666: write_placed_output + the pcb_data mirror + an
# oracle_reconnect re-weld, after the write and after the plane finalize). Its
# GUI twin is in the engine too (_cap_moves_in_run666: the mirror and the
# re-weld on a staged board, at the same points) plus the applier
# (results_data['pending_cap_moves'] -> gui_utils.apply_cap_moves_to_live_board,
# and run_kicad_oracle_on_live_board only when there was no staged board), and
# tests/gui_parity/test_666_cap_move_gui.py is the gate that measures the two
# fronts against each other.

# Modules whose public functions are ALL post-route finalization passes: a
# never-before-seen symbol from these, called in a CLI main, must be reviewed.
# #381 D8: added 'check_drc' -- the fanout mains run a post-engine DRC graze
# audit (check_drc.run_drc) that the lint's module list couldn't see.
POSTPASS_MODULES = ['kicad_oracle', 'fix_kicad_drc_settings', 'check_drc',
                    # #962: fab_notes now changes the board (the Type VII
                    # stamp), so a CLI main calling it is a post-pass too.
                    'fab_notes']

# Symbols intentionally exempt from discovery (helpers/args, not passes).
# read_project_edge_clearance (#338): a pure READER (project edge rule ->
# float) feeding the fix_project_for_output edge argument and the oracle
# config; the GUI reads the same rule live from pcbnew
# (m_CopperEdgeClearance in gui_utils/planes_gui), so parity holds at the
# VALUE level, not the call level.
DISCOVERY_EXEMPT = {'add_drc_fix_args', 'drc_fix_kwargs', 'find_kicad_cli',
                    'compute_targets', 'severity_plan',
                    'read_project_edge_clearance',
                    # the `if __name__ == "__main__"` dispatcher calling main()
                    # (that block is scanned as a main scope since #521).
                    'main',
                    # #441: pre-engine helper that WARNS when an input board has no
                    # sibling .kicad_pro (dropped DRC floor). Report-only, runs before
                    # routing, no board mutation; the GUI operates on the live board and
                    # never cp's, so no GUI counterpart is needed.
                    'warn_if_missing_project_floor',
                    # #1160: its sibling. Pre-engine and report-only: SAYS when the
                    # input project's Default class carries a clearance an earlier
                    # step's descent lowered (the writeback's class_clearance_relaxed
                    # record). No board mutation; the GUI writes no project record.
                    'warn_if_class_clearance_relaxed',
                    # The fanout mains' pre-engine snapshot of the input board's
                    # copper, which fanout_drc_grazes subtracts to scope its
                    # audit to the step's own copper. A pure READER, no board
                    # mutation.
                    'copper_keys',
                    # #441: pure RESOLVER (max(cli, project edge rule, fab floor) ->
                    # float) feeding the engine's board_edge_clearance; same VALUE-level
                    # parity story as read_project_edge_clearance above -- the GUI
                    # planes tab reads the live board rule via gui_utils.
                    'effective_board_edge_clearance',
                    # #1578: pure READERS feeding fix_project_for_output's
                    # `minima` in place_fanout_clearance (the floors of the
                    # copper the pass laid or moved, and the #530 pad-override
                    # cap). The writeback itself is registered above.
                    'copper_minima', 'pad_clearance_override_minimum',
                    # #1578: place_fanout_clearance --no-fix-drc-settings carries
                    # the input's siblings to the output path and writes no
                    # floor. A file copy for a written board; the GUI writes no
                    # project file and gates its writeback on its own checkbox.
                    'seed_project_for_output'}

# #381 D8: post-engine passes that are CLI-only BY DESIGN -- report/audit ONLY,
# they do NOT mutate the output board, so the GUI producing an identical board
# without them is correct (they feed JSON_SUMMARY for the LLM planner's fanout
# retry loop). Tracked here so the lint SEES them (closing the check_drc blind
# spot) without demanding a GUI counterpart. A board-MUTATING pass must go in
# REGISTRY (with a real GUI counterpart), never here.
KNOWN_CLI_ONLY = {
    'fanout_drc_grazes': 'bga/qfn fanout post-engine DRC graze audit -> '
                         'JSON_SUMMARY drc_grazes, scoped to the copper the '
                         'step laid (report-only, no board mutation)',
    # #910. OPT-IN (--write-fill) and CLI-only ON PURPOSE: it writes
    # `filled_polygon` blocks into the DELIVERED FILE, and the GUI has no
    # delivered file -- it applies copper to the user's open board, where
    # KiCad fills live and pressing B is the same operation. A GUI twin would
    # be a button that does what the application already does.
    'write_filled_board': 'route.py --write-fill: fills the WRITTEN board for '
                          'delivery; the GUI mutates a live board KiCad fills '
                          'itself, so there is no file to fill',
    # Report-only grade of the plane nets on repair_planes' WRITTEN board,
    # after its oracle reconnect -> JSON_SUMMARY status/failed_multipoint/
    # unconnected_pads. No GUI front runs repair_planes' main (the planes tab
    # lost repair in #562); the GUI's repair is the route step's in-run
    # finalize, whose #1069 re-grade reports the same on both fronts.
    'grade_plane_completion': 'repair_planes.py: grades the plane nets on the '
                              'written board for JSON_SUMMARY (report-only, '
                              'no board mutation)',
    # Found reviewing #1282: repair_planes' main replaces its per-attempt
    # --power-nets `plane tap` ledger rows with the copper it ships. No GUI
    # front runs repair_planes' main; the route tab's in-run finalize is
    # graded by route.py's engine-side pass, on both fronts.
    'replace_track_rows': 'repair_planes.py: --power-nets ledger rows from '
                          'the copper it ships (report-only, no board '
                          'mutation)',
    # #1279, found by the 2026-10-16 parity audit (neither module is in
    # POSTPASS_MODULES, so discovery cannot see them; listed by hand as
    # replace_track_rows was). Both only fill JSON_SUMMARY.sense_branches.
    # The WARNINGs a GUI user needs -- a pour over a branch, a run tapping
    # one -- are printed by the engines on both fronts.
    'consume_sense_branches': 'route_planes.py: takes create_plane\'s '
                              'sense-branch entries (with poured_over) for '
                              'JSON_SUMMARY (report-only, no board mutation)',
    'sense_branches_shipped': 'repair_planes.py: judges the declared sense '
                              'branches on the board it wrote, for '
                              'JSON_SUMMARY (report-only, no board mutation; '
                              'no GUI front runs repair_planes\' main)',
    # #1329, listed by hand like consume_sense_branches. It only fills
    # JSON_SUMMARY.zone_replacements; the lines a GUI user reads (what each
    # replaced pour's settings become, and why) are printed by create_plane.
    'consume_zone_replacements': 'route_planes.py: takes create_plane\'s '
                                 'replaced-pour records for JSON_SUMMARY '
                                 '(report-only, no board mutation)',
    # --escalation off: no declared rule is lowered to the input's own
    # objects, and this names the objects on the written board below its
    # size floors. The GUI's floors under off follow the step's own values
    # too (update_live_drc_floors, compute_targets); KiCad's DRC on the live
    # board lists the same objects there.
    'report_below_project_rules': 'route/route_diff/route_planes/'
                                  'repair_planes --escalation off: lists the '
                                  'written board\'s objects below the '
                                  'declared size floors (report-only, no '
                                  'board mutation)',
}


def _main_calls(path):
    """Set of called function names inside the file's main() (AST). Resolves
    `from mod import name as alias` (incl. LOCAL imports inside main) so a call
    through the alias is recorded under the REAL name -- the fanout mains do
    `from check_drc import run_drc as _run_drc` (#381 D8)."""
    src = Path(path).read_text()
    try:
        tree = ast.parse(src)
    except SyntaxError:
        return set()
    def _is_dunder_main_if(node):
        # `if __name__ == "__main__":` -- route.py / route_diff.py run their
        # whole CLI there instead of a def main(), so post-passes added in
        # that block (#521 persist_protected_nets) must be scanned too.
        if not isinstance(node, ast.If):
            return False
        t = node.test
        return (isinstance(t, ast.Compare) and isinstance(t.left, ast.Name)
                and t.left.id == '__name__')

    calls = set()
    scopes = []
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == 'main':
            scopes.append(node)
    scopes.extend(n for n in tree.body if _is_dunder_main_if(n))
    for scope in scopes:
        aliases = {}  # local alias -> real imported name
        for sub in ast.walk(scope):
            if isinstance(sub, ast.ImportFrom):
                for a in sub.names:
                    if a.asname:
                        aliases[a.asname] = a.name
        for sub in ast.walk(scope):
            if isinstance(sub, ast.Call):
                f = sub.func
                if isinstance(f, ast.Name):
                    calls.add(aliases.get(f.id, f.id))
                elif isinstance(f, ast.Attribute):
                    calls.add(f.attr)
    return calls


def _module_public_funcs(mod_name):
    p = REPO / "py_router" / f"{mod_name}.py"     # #522 layout
    if not p.exists():
        p = REPO / "py_tools" / f"{mod_name}.py"
    if not p.exists():
        return set()
    tree = ast.parse(p.read_text())
    return {n.name for n in tree.body
            if isinstance(n, ast.FunctionDef) and not n.name.startswith('_')}


def _plugin_symbols():
    """All symbol tokens present anywhere under kicad_routing_plugin/."""
    toks = set()
    for f in glob.glob(str(PLUGIN / "*.py")):
        for m in re.finditer(r'[A-Za-z_][A-Za-z0-9_]*', Path(f).read_text()):
            toks.add(m.group(0))
    return toks


_TERMINAL = (ast.Return, ast.Raise, ast.Continue, ast.Break)


# Passes whose GUI twin is the SAME function called inside a bigger writeback
# (ai_plan._write_drc_floors / gui_utils.update_live_drc_floors), NOT a
# reimplementation. For these, check B is worthless on its own: it is satisfied
# by the CONTAINER's name, which exists whether or not the container still
# calls the pass. Measured 2026-09-05 -- deleting the
# `persist_pour_served_pads(...)` line from BOTH GUI writebacks left this gate
# reporting "0 failures", because `update_live_drc_floors` was still a defined
# function. Check E below asks the question B cannot: is the call still THERE?
#
# Only same-symbol twins belong here. Entries like clean_plane_copper (GUI twin
# is `_run_plane_copper_cleanup`, a different implementation) or repair_planes
# (evidenced by a results_data KEY) would fail a containment test correctly-but-
# wrongly, which is why this is an explicit set rather than a blanket rule.
SAME_SYMBOL_TWINS = {
    'persist_protected_nets',
    'persist_impedance_specs',
    'persist_power_widths',
    'persist_pour_served_pads',
    'fanout_fix_kwargs',
    'plane_fix_kwargs',
}


def _plugin_func_bodies():
    """{function name: set of symbols called/named inside it} for every
    function defined under kicad_routing_plugin/."""
    bodies = {}
    for f in sorted(glob.glob(str(PLUGIN / "*.py"))):
        try:
            tree = ast.parse(Path(f).read_text())
        except SyntaxError:
            continue
        for node in ast.walk(tree):
            if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                continue
            names = set()
            for sub in ast.walk(node):
                if isinstance(sub, ast.Call):
                    fn = sub.func
                    n = getattr(fn, 'id', None) or getattr(fn, 'attr', None)
                    if n:
                        names.add(n)
            bodies.setdefault(node.name, set()).update(names)
    return bodies


def _unreachable_calls():
    """Calls that can NEVER execute because a return/raise/continue/break
    precedes them in the same block.

    Check B only asks whether a GUI counterpart SYMBOL EXISTS anywhere under
    kicad_routing_plugin/ -- a textual presence test. That is satisfied by dead
    code, and it was: differential_gui's update_live_drc_floors call sat AFTER
    `return tracks_added, vias_added, tracks_removed`, so the diff-pair tab was
    the one routing tab that never relaxed the DRC floors. The gate stayed
    green while the GUI carried stock floors through an entire plan and every
    step after the diff-pair one resolved its geometry differently from the CLI
    (eth_tap: GUI 3581 segments vs CLI 3428 from step 11 on).

    Returns [(file, lineno, symbol)].
    """
    out = []
    for f in sorted(glob.glob(str(PLUGIN / "*.py"))):
        try:
            tree = ast.parse(Path(f).read_text())
        except SyntaxError:
            continue
        for node in ast.walk(tree):
            for field in ('body', 'orelse', 'finalbody'):
                stmts = getattr(node, field, None)
                if not isinstance(stmts, list):
                    continue
                dead = False
                for st in stmts:
                    if dead:
                        for sub in ast.walk(st):
                            if isinstance(sub, ast.Call):
                                fn = sub.func
                                name = (getattr(fn, 'id', None)
                                        or getattr(fn, 'attr', None))
                                if name:
                                    out.append((os.path.basename(f),
                                                getattr(sub, 'lineno', 0), name))
                    elif isinstance(st, _TERMINAL):
                        dead = True
    return out


def main():
    plugin_syms = _plugin_symbols()
    postpass_funcs = set()
    for m in POSTPASS_MODULES:
        postpass_funcs |= _module_public_funcs(m)

    used = {}  # symbol -> [cli files that call it in main()]
    for cli in CLI_MAINS:
        p = REPO / cli
        if not p.exists():
            continue
        for sym in _main_calls(p):
            if sym in REGISTRY or sym in postpass_funcs or sym in KNOWN_CLI_ONLY:
                used.setdefault(sym, []).append(cli)

    failures = []
    warnings = []
    acknowledged = []

    # C. Discovery: a finalization-module symbol used in a CLI main but not
    # registered = a new/unreviewed CLI-only post-pass.
    for sym, files in used.items():
        if sym in DISCOVERY_EXEMPT:
            continue
        if sym in KNOWN_CLI_ONLY:
            acknowledged.append(f"{sym} in {files}: {KNOWN_CLI_ONLY[sym]}")
            continue
        if sym not in REGISTRY:
            failures.append(
                f"UNREGISTERED post-pass '{sym}' called in {files} -- add it to "
                f"REGISTRY with its GUI counterpart, KNOWN_CLI_ONLY (report-only, "
                f"no board mutation), or DISCOVERY_EXEMPT (helper, not a pass).")

    # A/B. Every registered pass in active CLI use must have a GUI counterpart.
    for sym, guis in REGISTRY.items():
        cli_files = used.get(sym)
        if not cli_files:
            warnings.append(f"registry entry '{sym}' no longer called in any CLI "
                            f"main() -- stale? remove it or update CLI_MAINS.")
            continue
        if not any(g in plugin_syms for g in guis):
            failures.append(
                f"CLI post-pass '{sym}' (in {cli_files}) has NO GUI counterpart: "
                f"none of {guis} found under kicad_routing_plugin/. The GUI plan "
                f"run will diverge from the CLI chain (Class-2 drift).")

    # D. A registered GUI counterpart must be REACHABLE, not dead code.
    # Check B is satisfied by a symbol appearing anywhere -- including after a
    # return. Flag any unreachable call to a registered counterpart, and warn
    # on unreachable calls generally (they are almost always a mistake).
    counterparts = {g for guis in REGISTRY.values() for g in guis}
    dead = _unreachable_calls()
    for fname, lineno, sym in dead:
        if sym in counterparts:
            failures.append(
                f"GUI counterpart '{sym}' is UNREACHABLE at {fname}:{lineno} "
                f"(dead code after a return/raise). It satisfies the "
                f"presence check in B but never runs, so the GUI silently "
                f"skips a CLI post-pass.")
        else:
            warnings.append(f"unreachable call to '{sym}' at {fname}:{lineno}")

    # E. A SAME-SYMBOL twin must still be CALLED inside its registered GUI
    # writeback. B is a presence test on the container's name and cannot see
    # the call being deleted out of it; this can.
    func_bodies = _plugin_func_bodies()
    for sym in sorted(SAME_SYMBOL_TWINS):
        if sym not in REGISTRY:
            failures.append(
                f"SAME_SYMBOL_TWINS names '{sym}', which is not in REGISTRY -- "
                f"the two lists have drifted apart.")
            continue
        if not used.get(sym):
            continue                      # B already warns about a stale entry
        hosts = [g for g in REGISTRY[sym] if g in func_bodies]
        if not hosts:
            failures.append(
                f"registered GUI counterpart(s) {REGISTRY[sym]} for '{sym}' name "
                f"no function DEFINED under kicad_routing_plugin/, so check E "
                f"cannot verify the call. Register the containing function.")
            continue
        if not any(sym in func_bodies[h] for h in hosts):
            failures.append(
                f"CLI post-pass '{sym}' (in {used[sym]}) is NOT CALLED by any of "
                f"its registered GUI writebacks {hosts}: the GUI silently skips "
                f"it while the container's name keeps check B green (Class-2 "
                f"drift).")

    print(f"CLI post-pass coverage: {len(REGISTRY)} registered, "
          f"{len(used)} in active CLI use, {len(acknowledged)} CLI-only "
          f"acknowledged, {len(dead)} unreachable call(s), "
          f"{len(failures)} failure(s), {len(warnings)} warning(s).")
    for a in acknowledged:
        print(f"  CLI-ONLY: {a}")
    for w in warnings:
        print(f"  WARN: {w}")
    for f in failures:
        print(f"  FAIL: {f}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
