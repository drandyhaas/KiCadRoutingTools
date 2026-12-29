"""
Fanout-clearance placement repair (issue #130).

Run this AFTER bga_fanout.py. It moves the decoupling caps near a BGA whose
pads do not clear every foreign-net fanout via by `clearance`, each to the clear
place that serves it best: the least way, near the pins its nets lead to, a pad
on a via of its net or beneath a ball of it (a GND/power via dropped there later
also lands on the cap pad). What stands clear stays where it is. Caps move as
little as possible (any quarter turn) and never overlap each other; a cap that
can't clear foreign copper -- a via (#130), a track (#278) or a component pad
(#275) -- grows its displacement budget until it fits or is reported unresolved.

The summary counts both mechanisms from ONE board state, at the end of the
pass (#746): `resolved R/V initial violations` means "was grazing at the seed
and is clean now", with `(F freed by via-nudge)` naming the share the #313
last resort freed by moving a via rather than the cap. A `Re-grazed by this
pass's own connector copper:` line means those caps were CLEAN before the
nudge and are grazing after it -- whether or not the pass had fixed them
first, since copper this pass draws can also break a cap that arrived clean.
They are in the unresolved list too; this line names the cause, which is us.

A decoupling cap stays by the supply pin it serves: it ends within 2 mm of
one, pad edge to pin edge, or, where it stood farther off, no farther. Where
no pose there is clear, another part makes room if one can; else the cap is
cleared all the same, at the place that is the least too far, and named on
the `Farther than 2 mm` line. An intent that declares a decap limit of its
own (`--intent`) is held to that in place of the 2 mm.

A graze is a clearance shortfall; a SHORT is a pad in contact with another
net's copper. A cap no pose clears, shorted where it stands, is moved to the
pose apart from every foreign copper that grazes least (#1563), named on the
`Moved off a short` line; one with no such pose within the displacement cap
is named on the `SHORTED` line (result key `shorted`).

Usage:
  python3 py_placer/place_fanout_clearance.py fanned.kicad_pcb [output.kicad_pcb] [options]

Run it ONCE after ALL fanouts, not after each: the pass is board-global (it
reads every via and every BGA footprint), so one late run sees every constraint
at once. Per-BGA runs compound displacement -- each cap's seed is wherever it
sits on the board it is handed, so a second run re-seeds at the already-moved
position -- and they change what later fanouts route around, since cap pads are
in the escape router's obstacle map.

Pipeline: bga_fanout.py (all of them) -> place_fanout_clearance.py -> (gnd/power
vias, route)
"""

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['placement', 'routing'], 'kind': 'actor'}

import _path  # noqa: F401  (py_placer -> py_router/py_tools on sys.path)

import math
import os
import sys

from kicad_parser import parse_kicad_pcb
import routing_defaults as defaults
from bga_fanout.constants import DEFAULT_VIA_SIZE
from placement.fanout_clearance import repair_fanout_clearance
from placement.writer import write_placed_output


def main():
    import argparse

    parser = argparse.ArgumentParser(
        description="Tidy near-BGA decoupling caps around fanout vias (#130).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python3 py_placer/place_fanout_clearance.py fanned.kicad_pcb
  python3 py_placer/place_fanout_clearance.py fanned.kicad_pcb cleared.kicad_pcb \\
      --clearance 0.1 --max-displacement 2
  python3 py_placer/place_fanout_clearance.py fanned.kicad_pcb cleared.kicad_pcb \\
      --clearance 0.1 --intent floorplan.json
"""
    )
    parser.add_argument("input_file", help="Input KiCad PCB file (post-fanout)")
    parser.add_argument("output_file", nargs="?",
                        help="Output file (default: input_capcleared.kicad_pcb)")
    parser.add_argument("--clearance", type=float, default=None,
                        help="Copper clearance CEILING in mm (#768). GIVEN: every "
                             "net class (Default included) is priced at "
                             "min(class, this), AND the output project is clamped "
                             "down to it. OMITTED: each pair is priced at its own "
                             "net-class clearance (base = the board's Default "
                             "class from the sibling .kicad_pro, else "
                             f"{defaults.CLEARANCE}) and the net CLASSES are "
                             "preserved. The PRESENCE of the flag is the clamp "
                             "switch: this CLI's own ceiling contract "
                             "(#768/#769), the one route.py spells "
                             "--clearance-ceiling (route.py's --clearance sets "
                             "the Default class, #530). Note OMITTED "
                             "preserves the clearance family specifically, not "
                             "the whole project: the size minima, the "
                             "severities and the fab-floor provenance are "
                             "written either way (#441 chain of custody). A "
                             "value below the physical fab floor for the board's "
                             "layer count is pinned up to it, with a warning, as "
                             "the routing CLIs pin theirs (#1699); the cap stops "
                             "at the netclass tier, so a class, a .kicad_dru rule "
                             "or a pad override the board declares below the "
                             "floor stays as declared.")
    parser.add_argument("--fab-overrides", metavar="FILE", default=None,
                        help="Path to a fab-floor override file (key=value lines), "
                             "the routing CLIs' flag: it states the fab's own "
                             "limits, so --clearance may go down to its floor. "
                             "See fab_overrides.example.txt.")
    parser.add_argument("--grid-step", type=float, default=defaults.GRID_STEP,
                        help=f"Position snap in mm (default: {defaults.GRID_STEP})")
    parser.add_argument("--board-edge-clearance", type=float, default=None,
                        help="Hard clearance from board edge in mm (default: the "
                             "board's own min_copper_edge_clearance when it asks "
                             "for MORE than 0.55, else 0.55). #733: resolved by "
                             "the shared engine, so the GUI plugin gets the "
                             "same answer.")
    parser.add_argument("--capture-radius", type=float, default=2.0,
                        help="What it is worth to a decoupling cap that a pad "
                             "stands on a via of its net, or under a ball of it, "
                             "and needs no via of its own: so many mm farther "
                             "from the pin it serves (default: 2.0)")
    parser.add_argument("--default-via-size", type=float, default=DEFAULT_VIA_SIZE,
                        help=f"Fallback via outer diameter in mm for vias whose "
                             f"size can't be read (default: {DEFAULT_VIA_SIZE})")
    parser.add_argument("--near-margin", type=float, default=1.0,
                        help="A cap counts as 'near' a BGA if its courtyard is "
                             "within this many mm of the ball field (default: 1.0)")
    parser.add_argument("--step", type=float, default=0.2,
                        help="Candidate nudge grid step in mm (default: 0.2); "
                             "the last-resort search for a stuck cap steps at "
                             "min(this, 0.1)")
    parser.add_argument("--max-displacement", type=float, default=2.0,
                        help="Initial max move from seed in mm (default: 2.0); "
                             "grown automatically if a cap can't clear")
    parser.add_argument("--max-displacement-cap", type=float, default=3.0,
                        help="Hard ceiling on displacement after growth in mm "
                             "(default: 3.0, decap-sane); a cap that can't clear "
                             "within this is reported unresolved for manual fixing")
    parser.add_argument("--displacement-growth", type=float, default=1.5,
                        help="Budget growth factor when a cap is stuck "
                             "(default: 1.5)")
    parser.add_argument("--no-rotate", action="store_true",
                        help="Disable 90-degree rotation moves")
    parser.add_argument("--beneath-only", action="store_true",
                        help="Move only the passives BENEATH a BGA's package, and only to poses "
                             "that keep them beneath it (a part beside the package, in the channel "
                             "the escapes run out into, stays where it is)")
    parser.add_argument("--near", nargs="+", default=None, metavar="REF",
                        help="Move the passives near these parts instead of those near a BGA: each "
                             "part's own box the region a cap is near, --beneath-only not applied "
                             "(the bus step's QFN, a decoupling cap across a pad's only escape)")
    parser.add_argument("--cap-prefix", default="C,R,FB",
                        help="Comma-separated reference prefix(es) treated as "
                             "movable passives near a BGA (default: C,R,FB = caps, "
                             "resistors and ferrite beads (#252); multi-pad parts "
                             "like RN arrays are excluded by the 2-copper-pad test)")
    parser.add_argument("--lock", nargs="+", default=None, metavar="REF",
                        help="Additional reference patterns to lock in place")
    parser.add_argument("--max-passes", type=int, default=30,
                        help="Max repair passes (default: 30)")
    parser.add_argument("--verbose", "-v", action="store_true",
                        help="Print each accepted move")
    parser.add_argument("--no-fix-drc-settings", action="store_true",
                        help="Do not write the output's .kicad_pro DRC settings: "
                             "the input's project (and its other siblings) is "
                             "carried through as it was, the --clearance "
                             "ceiling included (#1578), as every routing CLI "
                             "and the GUI's 'Fix DRC settings after routing' "
                             "box do. By default the ceiling, when given, is "
                             "written, and a via this pass nudged writes its "
                             "own floors; a run that moved no copper writes no "
                             "size floor.")
    from placement.cli_gates import add_intent_arg, load_intent_or_exit
    add_intent_arg(parser, summary=(
        "Its decap limits -- decaps.max_distance_mm and "
        "decaps.max_pin_distance_mm, each graded at error -- are held: no cap "
        "move may take a claim past its limit and further than the board as "
        "it stands, unless no clear pose keeps it; then the cap clears the "
        "foreign copper anyway and the claim it broke is NAMED (#1067). "
        "Its declared rotations are held as well: a cap a block declares at "
        "one angle is never turned away from it, one with "
        "rotation_candidates turns only within them, on its own "
        "quarter-turn lattice; two blocks declaring one part (any part, as "
        "every intent gate refuses) at different angles exit 2 before "
        "anything is written or recorded (#1122). A held cap can leave a "
        "graze the free pass would clear; it stays on the Unresolved "
        "line and in the unresolved key. "
        "Nothing else in the intent is read. The run prints the decap grade "
        "before and after, and a JSON_SUMMARY line. Without such a limit "
        "each decoupling cap is held to a supply pin it serves: within 2 mm "
        "of it, or no farther from it than it stood."))

    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()
    # #768: `type=float` accepts nan and inf. `min(v, nan)` is `v`, so a nan
    # ceiling silently disables the cap while the writeback still clamps -- the
    # #768 defect reproduced through the code that fixes it. Refused rather than
    # guarded downstream, so the message names the argument.
    if args.clearance is not None and not math.isfinite(args.clearance):
        parser.error("--clearance must be a finite number, got %r"
                     % (args.clearance,))
    # #1067: an unreadable intent exits 2 BEFORE the run is recorded, and
    # writes nothing (cli_gates' contract).
    intent, _rc = load_intent_or_exit(args)
    if _rc:
        return _rc
    if intent is not None:
        # A file that loads can still declare a limit the gate cannot read
        # ("2.5mm"): refuse it here, before anything is recorded or written.
        from placement import floorplan as _fp1067
        try:
            _fp1067.tether_gate_spec(intent)
        except (TypeError, ValueError) as exc:
            print(f"cannot load intent {args.intent}: its decap limits do "
                  f"not read as numbers: {exc}", file=sys.stderr)
            return 2
    # #1122: a contradiction between the rotations two blocks declare needs
    # the board to resolve, so the board is parsed here -- once, and reused
    # below -- and only when the intent declares a rotation at all.
    _pcb1122 = None
    if intent is not None and any(
            b.rotation is not None or b.rotation_candidates
            for b in intent.blocks):
        from placement import floorplan as _fp1122
        from placement.fanout_clearance import declared_cap_rotations
        _pcb1122 = parse_kicad_pcb(args.input_file)
        try:
            declared_cap_rotations(intent, _pcb1122)
        except _fp1122.IntentError as exc:
            print(f"cannot use intent {args.intent}: {exc}", file=sys.stderr)
            return 2
    # #1699: the routing CLIs' pin, and for their reason: this value is written
    # into the project every later step reads. The floor is the physical one for
    # the board's layer count, or the overrides file's; no tier moves it.
    from fab_tiers import (count_copper_layers_in_file, enforce_fab_floors,
                           fab_tier_from_args, set_default_fab_tier, set_policy_from_args)
    set_default_fab_tier(*fab_tier_from_args(args))
    if args.no_fix_drc_settings and args.clearance is None:
        # No class capped and the project left as it came: the board's own
        # rules are kept, as by a route step's --escalation board.
        from types import SimpleNamespace
        set_policy_from_args(SimpleNamespace(escalation='board'), args.input_file)
    args.clearance = enforce_fab_floors(
        count_copper_layers_in_file(args.input_file),
        clearance=args.clearance).get('clearance', args.clearance)
    # This step mutates the board mid-pipeline (moves caps), so it must appear in
    # the stress-test redo manifest -- otherwise a pure redo_stress_test.py replay
    # breaks at the next step that reads the *_capopt board. No-op unless
    # REDO_MANIFEST is set (#132).
    from redo_record import record_invocation
    record_invocation()
    from fix_kicad_drc_settings import warn_if_missing_project_floor
    warn_if_missing_project_floor(args.input_file)  # #441: a dropped sibling .kicad_pro strands the DRC floor

    if args.output_file is None:
        base, ext = os.path.splitext(args.input_file)
        args.output_file = base + '_capcleared' + ext
        print(f"Output file: {args.output_file}")

    print(f"Loading {args.input_file}...")
    pcb_data = (_pcb1122 if _pcb1122 is not None
                else parse_kicad_pcb(args.input_file))
    # #962: which vias are under solder BEFORE any cap moves. The engine pulls
    # cap pads onto same-net vias by design, and a via that lands under a pad
    # that way needs Type VII declared like any other via-in-pad.
    from fab_notes import via_snapshot as _via_snapshot962
    _input_vias962 = _via_snapshot962(pcb_data.vias, pcb_data)

    from progress_stages import line_callback
    result = repair_fanout_clearance(
        pcb_data,
        pcb_file=args.input_file,
        # (KRT_PROGRESS lines for a front-end running this as a child)
        progress_callback=line_callback(),
        # Both unresolved: None means "the flag was omitted" and the engine
        # resolves the base from the board, the same contract
        # board_edge_clearance has had since #733.
        clearance=args.clearance,
        netclass_ceiling=args.clearance,
        grid_step=args.grid_step,
        board_edge_clearance=args.board_edge_clearance,
        near_margin=args.near_margin,
        capture_radius=args.capture_radius,
        default_via_size=args.default_via_size,
        step=args.step,
        max_displacement=args.max_displacement,
        max_displacement_cap=args.max_displacement_cap,
        displacement_growth=args.displacement_growth,
        allow_rotations=not args.no_rotate,
        cap_prefix=args.cap_prefix,
        lock_refs=args.lock,
        max_passes=args.max_passes,
        verbose=args.verbose,
        beneath_only=args.beneath_only,
        near_refs=args.near or (),
        intent=intent,
    )
    if intent is not None:
        # #1067: machine-readable only with an intent, so a run without one
        # prints exactly what it printed before.
        import json
        print("JSON_SUMMARY: " + json.dumps({
            'moved': len(result.get('placements') or ()),
            'resolved': list(result.get('resolved') or ()),
            'unresolved': list(result.get('unresolved') or ()),
            'via_resolved': list(result.get('via_resolved') or ()),
            'regrazed': list(result.get('regrazed') or ()),
            # #1563: unresolved caps still in contact, and caps moved off a
            # short to a pose that only grazes
            'shorted': list(result.get('shorted') or ()),
            'parted': list(result.get('parted') or ()),
            # #1681: {cap: the movers moved to make room for it, 'C1, C2'}
            'made_room': dict(result.get('made_room') or {}),
            # #1686: vias landed below the board's min_hole_to_hole
            'below_hole_floor': list(result.get('below_hole_floor') or ()),
            # #1122: only when a cap's rotation is declared, so a run whose
            # intent declares none prints what it printed before.
            **({'declared_rotations': result['declared_rotations']}
               if result.get('declared_rotations') else {}),
            # #1561: the classes the ceiling lowered more than 2x
            **({'design_rules': {'ceiling_lowered_classes':
                                 __import__('fab_tiers').ceiling_lowered_classes()}}
               if __import__('fab_tiers').ceiling_lowered_classes() else {}),
            'decap': result.get('decap')}, sort_keys=True, default=str))

    def _write_drc_floors():
        """Write back WHAT THIS PASS PRICED AT -- per key (#768/#769).

        Not "write or don't write". Measured at cd623938, this call does two
        jobs: it clamps the clearance family, and it writes the board's own size
        minima / severities / fab_floor_origin -- 16 values on glasgow_revC with
        no --clearance given at all. The custody half must keep happening in
        every exit path; it is only the clearance family that was dishonest.

        Three keys, three rules, each one "the number the run actually used":

        * `clearance` -- the resolved pair floor. GIVEN, that is the ceiling,
          and the netclass map was capped at it, so clamping the classes down to
          it is exactly what was priced. OMITTED, it is the board's own Default
          class, which is already what the project says, so the lower-only
          writeback is a no-op on it. Before #768 this step priced at
          max(base, netclass) and clamped to `--clearance` regardless: measured,
          glasgow_revC at `--clearance 0.1` disclosed 19 pairs priced at 0.2mm
          (netclass) and then shipped a project declaring 0.1; ottercast_audio,
          79 pairs, same two numbers.

        * `clamp_nondefault_netclasses` -- follows the same switch, and must.
          It defaults True, so before #768 a bare run with NO flag at all
          clamped every non-Default class down to the argparse default 0.25.
          A class was only capped if a ceiling was given; clamping one that was
          honoured writes a number this pass never priced at.

        * `hole_clearance` -- the board's own `min_hole_clearance`, passed
          explicitly because `compute_targets` otherwise defaults it to the
          copper clearance. `--clearance` is a copper-clearance ceiling and says
          nothing about copper-to-hole, and the pass does NOT price that from it
          -- it resolves it board-first and prints it. Measured, the same
          glasgow run that printed "Copper-to-hole clearance 0.25mm (from the
          board's own min_hole_clearance)" then wrote 0.25 -> 0.1 into the
          project. Same defect as #768, one key over.

        Called from EVERY exit, which is #769. The clamp used to run only when a
        cap actually moved, so a run asked for a ceiling that legitimately moved
        nothing took the unchanged-copy path and shipped the INPUT's spec for the
        next step to grade against (5754 violations on a board forced to a
        declared 0.80). A zero-move run is a perfectly legitimate outcome and is
        exactly the case where the shipped spec and the work done diverge
        silently.

        No edge_clearance is passed: --board-edge-clearance here is a placement
        margin, not a routing-enforced floor, and must not tighten the rule.

        * the SIZE floors (track, via, drill, ring, hole) -- those of the copper
          this pass laid or moved, and no other (#1578): a nudged via (#313) and
          its connector segments. They used to be the whole board's smallest
          objects, so a run that moved NOTHING and left the board byte-identical
          lowered routed_output's min_via_annular_width 0.13 -> 0.05 and
          min_via_diameter 0.35 -> 0.3 for vias the input already carried, and
          KiCad's 199 annular_width / 199 via_diameter errors on that copper
          went to 0. A cap move lays no copper, so it writes none; #1195's rule
          for qfn_fanout. The custody half above -- the project carried, the
          severities, `fab_floor_origin` -- is untouched.

        `--no-fix-drc-settings` writes none of it: the input's siblings are
        carried through as they were (#1578), as a routing CLI's are.
        """
        if args.no_fix_drc_settings:
            try:
                from fix_kicad_drc_settings import seed_project_for_output
                seed_project_for_output(args.output_file, args.input_file)
            except Exception as e:                             # noqa: BLE001
                print(f"  (could not carry the project through: {e})")
            print("  DRC settings: not written (--no-fix-drc-settings); the "
                  "input's project is carried through as it was")
            return
        try:
            from fix_kicad_drc_settings import (fix_project_for_output,
                                                copper_minima,
                                                pad_clearance_override_minimum)
            from placement.fanout_clearance import resolve_pair_clearance
            _priced, _ = resolve_pair_clearance(args.input_file, args.clearance)
            # GIVEN, the value to clamp to is the CEILING, not the base. The
            # writeback is lower-only, so passing the ceiling leaves every class
            # at min(its own, ceiling) -- which IS what was priced, per class.
            # Passing the base instead ships a class that sits BETWEEN the
            # board's Default and the ceiling below the value it was priced at:
            # measured, Default 0.2 / Wide 0.4 / --clearance 0.3 prices 10 pairs
            # at 0.3 and shipped 0.2. That is #768's own shape in the safe
            # direction, and it is still #768's shape.
            # OMITTED, there is no ceiling and `_priced` is the board's own
            # class, which the lower-only write then leaves alone.
            _target = args.clearance if args.clearance is not None else _priced
            # And the copper-to-hole floor is the one the pass USED. The board's
            # own declaration when it has one; otherwise the NPTH floor the
            # keep-outs were actually priced at, because `compute_targets`
            # defaults this key to the copper clearance and `apply_targets`
            # CREATES the rule when the project has none -- so a board that
            # declared nothing got `--clearance` written in as its copper-to-hole
            # rule while the pass had priced that geometry at 0.2. It is also
            # the value the pass held cap pads off via DRILLS at -- the engine
            # resolves both from this one function, so the project never
            # declares a copper-to-hole clearance the moved caps break.
            from placement.fanout_clearance import resolve_via_hole_clearance
            _hc, _ = resolve_via_hole_clearance(pcb_data, args.input_file)
            # #1578: the size floors of the copper this pass laid or moved
            # only, and the #530 pad-override cap on the clearance family.
            _minima = copper_minima(
                result.get('new_segments') or (),
                [vd for _ox, _oy, vd in (result.get('via_moves') or ())])
            _ovr = pad_clearance_override_minimum(pcb_data)
            if _ovr is not None:
                _minima['min_pad_clearance_override'] = _ovr
            fix_project_for_output(
                args.output_file, input_pcb=args.input_file,
                clearance=_target,
                minima=_minima,
                hole_clearance=_hc,
                clamp_nondefault_netclasses=args.clearance is not None)
        except Exception as e:
            print(f"  (skipped DRC-settings fix: {e})")

    if result['placements'] or result.get('via_moves') or result.get('new_segments'):
        write_placed_output(args.input_file, args.output_file,
                            result['placements'],
                            via_moves=result.get('via_moves'),
                            new_segments=result.get('new_segments'),
                            pcb_data=pcb_data)
        print(f"Wrote {args.output_file}")
        # #962: a via this run's moves put under a pad or paste opening
        # declares Type VII (the GUI fanout tab's twin is in fanout_gui).
        from fab_notes import ship_via_protection_file as _ship962
        _ship962(args.output_file, _input_vias962, context='place_fanout_clearance')
        from net_tie_order import put_first
        put_first(args.output_file)
        # Carry the input board's .kicad_pro to the output (issue #160 chain of
        # custody). Without this, the next pipeline step finds no sibling
        # project, seeds a minimal one, and the board's own DRC rules -- notably
        # min_copper_edge_clearance -- are silently lost for the REST of the
        # chain (ottercast_audio: the 0.5mm edge rule vanished here, so the
        # signal-routing step stamped its board-edge band at the 0.1 track-
        # clearance fallback and shipped 18 board-edge violations).
        _write_drc_floors()
    else:
        # A no-op must still WRITE the output board (input copied verbatim,
        # sibling .kicad_pro included): recorded chains reference this step's
        # output by name, so skipping the write starves every later step
        # (lpddr4: an all-perimeter BGA escape legitimately places 0 vias,
        # the #445 via gate declines to move caps, and the whole chain died
        # on the missing file). copy_board keeps the DRC-floor custody.
        print("No caps moved; passing the board through unchanged.")
        if os.path.abspath(args.input_file) == os.path.abspath(args.output_file):
            # In-place invocation (X X): the output already IS the input;
            # copying a file onto itself raises SameFileError (recorded
            # manifests use the in-place form, so a no-op crashed replays).
            print(f"{args.output_file} unchanged (in-place)")
            # Still the same rule: in-place means the output project IS the
            # input's, so a ceiling that was asked for must land on it.
            _write_drc_floors()
            return
        try:
            from copy_board import copy_board
            copy_board(args.input_file, args.output_file)
        except Exception:
            import shutil
            shutil.copyfile(args.input_file, args.output_file)
            _pro = os.path.splitext(args.input_file)[0] + '.kicad_pro'
            if os.path.isfile(_pro):
                shutil.copyfile(_pro, os.path.splitext(args.output_file)[0]
                                + '.kicad_pro')
        print(f"Wrote {args.output_file} (unchanged copy)")
        _write_drc_floors()


if __name__ == "__main__":
    from console_encoding import enable_utf8_console
    enable_utf8_console()  # cp1252-safe non-ASCII prints (issue #152)
    # each line reaches a pipe or a log when it is printed, not at exit
    # (#1829); no CMD/EXIT banner, so its stdout reads as it always has
    import cli_banner
    cli_banner.line_buffer_streams()
    sys.exit(main())
