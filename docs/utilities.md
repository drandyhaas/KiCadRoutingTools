# Utility Scripts

This document describes the checkers, placement tools, renderers and other
utility scripts included with KiCad Routing Tools. Every script prints its full
option list with `--help`; `python3 krt_registry.py --list` lists every
runnable tool in the clone with a one-line purpose.

**Contents**

- Verifying a routed board: [DRC](#drc-checker-check_drcpy) ·
  [connectivity](#connectivity-checker-check_connectedpy) ·
  [KiCad's unconnected count](#kicad-unconnected-count-kicad_unconnectedpy) ·
  [board score](#board-score-board_scorepy) ·
  [is it done?](#completion-check-check_completepy) ·
  [orphan stubs](#orphan-stub-checker-check_orphan_stubspy) ·
  [pad geometry](#pad-geometry-checker-check_padspy) ·
  [cycles](#cycle-checker-check_cyclespy) ·
  [copper hygiene](#copper-hygiene-checker-check_weirdpy) ·
  [non-orthonormal segments](#non-orthonormal-segment-checker-check_orthonormalpy) ·
  [DDR memory](#ddr-memory-check-check_memorypy) ·
  [impedance](#impedance-audit-check_impedancepy) ·
  [return vias](#return-via-coverage-check_return_viaspy) ·
  [reference planes](#reference-plane-check-check_reference_planepy) ·
  [power drop](#power-drop-report-check_power_droppy) ·
  [reachability](#reachability-check-check_reachabilitypy) ·
  [net forensics](#net-forensics-net_forensicspy) ·
  [hand-join verifier](#hand-join-verifier-check_joinpy)
- Routing a whole board: [the autorouter](#deterministic-plan-router-autoroutepy) and
  [its last steps by themselves](#its-last-steps-by-themselves)
- Placement: [placer](#placer-place_simplepy) ·
  [groups checker](#groups-checker-check_groupspy) ·
  [pose setter](#pose-setter-place_posepy) ·
  [assembly checker](#assembly-checker-check_assemblypy) ·
  [board brief](#board-brief-board_briefpy) ·
  [context sheet](#board-context-sheet-board_contextpy) ·
  [route review](#route-review-route_reviewpy) ·
  [seed judge score](#seed-judge-score-quick_scorepy) ·
  [seed judge runner](#seed-judge-runner-judge_seedspy) ·
  [datasheet template fit](#datasheet-template-fit-fit_templatepy) ·
  [cover facts](#cover-facts-cover_factspy) ·
  [run ledger](#run-ledger-convergepy) ·
  [label tidy](#label-tidy-beautify_labelspy) ·
  [decap clearance repair](#decap-clearance-repair-place_fanout_clearancepy) ·
  [rule-area writer](#rule-area-writer-add_rule_areapy) ·
  [mounting-hole copper](#mounting-hole-copper-check_mounting_holespy)
- Pictures: [board renderer](#board-renderer-route_renderpy) ·
  [placement renderer](#placement-renderer-render_placementpy) ·
  [edge close-ups](#edge-close-ups-edge_closeuppy) ·
  [floorplan overlay](#floorplan-overlay-render_planpy) ·
  [nets side by side](#nets-side-by-side-render_netspy) ·
  [power view](#power-view-render_powerpy) ·
  [routing movie](#routing-movie-route_moviepy) ·
  [placement movie](#placement-movie-place_moviepy) ·
  [whole-route film](#whole-route-film-awxwhole_moviepy)
- Fanout: [BGA](#bga-fanout-generator-bga_fanoutpy) ·
  [QFN/QFP](#qfnqfp-fanout-generator-qfn_fanoutpy)
- Boards and projects: [net analyzer](#net-analyzer-list_netspy) ·
  [copy a board](#board-copy-copy_boardpy) ·
  [DRC settings fixer](#drc-settings-fixer-fix_kicad_drc_settingspy) ·
  [fab tiers](#fab-tier-floors-fab_tierspy) ·
  [fill for delivery](#fill-for-delivery-fill_for_deliverypy) ·
  [geometry extractor](#pcb-geometry-extractor-extract_pcb_geometrypy) ·
  [parser-parity validator](#parser-parity-validator-validate_pcb_datapy)
- The clone itself: [build script](#build-script-build_routerpy) ·
  [tool inventory](#tool-inventory-krt_registrypy-krt_capabilitiespy) ·
  [reach metrics](#reach-metrics-repo_metricspy) ·
  [clean ignored files](#clean-ignored-files-clean_ignoredpy) ·
  [kicad-cli path](#kicad-cli-path-kicad_cli_pathpy) ·
  [PDF pages](#pdf-pages-pdf_textpy) ·
  [test scripts](#test-scripts) · [common workflows](#common-workflows)

Documented elsewhere: the routing CLIs `route.py` / `route_diff.py` /
`route_planes.py` / `repair_planes.py` in [Configuration](configuration.md),
[Differential Pairs](differential-pairs.md) and [Plane Routing](route-plane.md);
`check_floorplan.py` in [Floorplan Intent](floorplan-intent.md); `make_plan.py` /
`run_plan.py` in [Claude Skills](claude-skills.md); `analyze_power_paths.py`, the
analysis behind `/analyze-power-nets`, in [Power Nets](power-nets.md); the
last steps of a whole-board route (`supply_blocks.py`, `grow_vias.py`,
`pull_straight.py`, `match_lengths.py`, `switch_patches.py`, `pour_last.py`) under
[the autorouter](#its-last-steps-by-themselves) below;
the placer's internals in [the placement README](../py_placer/placement/README.md);
the release scripts (`package_pcm.py`, `install_plugin.py`, `update_metadata.py`,
`check_release_version.py`) in [Release Pipeline](release-pipeline.md); the bus
step's tools in [its README](../awx/README.md); `cmd_timing.py`, which reads what
a recorded run spent its time on, in the [stress-test RUNBOOK](../tests/stress/RUNBOOK.md).

Two tools route trials of one spot before you decide; their `--help` is their
manual. `py_placer/trial_pair_series.py` moves the two series parts of a
differential pair together and routes the pair at each place.
`py_tools/trial_power_crossing.py` routes one signal across a pour and reads what
the cut costs the loads behind it, against the voltage drop you allow.
Two are for work on this repository: `py_router/drc_rule_audit.py BOARD DRC.json`
sorts the violations of a KiCad DRC report into those whose rule the router does
not read, those where a step chose a size against a rule it reads, and the rest;
`py_router/palette_audit.py` measures the renderers' colours.

## DRC Checker (`check_drc.py`)

Checks a routed PCB for Design Rule Check violations.

### Usage

```bash
python3 py_router/check_drc.py output.kicad_pcb [OPTIONS]

Options:
  --clearance, -c FLOAT  Copper clearance to grade against, in mm. Default: auto-detected
                       from the sibling .kicad_pro Default net-class clearance (the value
                       the routing steps recorded as actually used, incl. auto-stepped
                       fine-pitch taps), floored at Board Setup min_clearance as
                       KiCad's DRC does (#1210); falls back to 0.2 if no project is
                       found. Other net classes are graded at their own clearance
                       (pairwise max, as KiCad does) either way.
  --hole-to-hole-clearance FLOAT  Minimum drill hole edge-to-edge clearance in mm
                                  (default: 0.20, the JLC fab floor — same as routing;
                                  raised to the board's own min_hole_to_hole)
  --board-edge-clearance FLOAT    Minimum clearance from board edge in mm (0 = use
                                  --clearance; raised to the board's own
                                  min_copper_edge_clearance, never below the fab's
                                  0.20 copper-to-edge floor)
  --hole-clearance FLOAT  Minimum copper-to-hole clearance in mm (0 = auto: the
                          project's min_hole_clearance, else the 0.20 fab floor).
                          Raises the floor, never lowers it
  --clearance-margin FLOAT  Fraction of --clearance used as tolerance (default: 0.05 = 5%).
                            Violations smaller than clearance*margin are ignored — filters
                            grid-quantization noise (~8 µm artifacts); raise to e.g. 0.1 to
                            suppress more borderline grazes
  --clearance-margin-mm MM  An ABSOLUTE tolerance in mm for every clearance grade, instead
                            of the fraction (#1594; the two flags refuse each other).
                            0.0005 is KiCad's own (500 nm on every pair) and grades as
                            KiCad does on every net class
  --nets, -n PATTERN [...]  Only check nets matching these patterns (route.py --nets glob
                            syntax: fnmatch, sheet-path aware, '!' excludes). Each pattern
                            is accounted on its own (#1849): one naming no net of the board
                            is named (`--nets pattern(s) matching no net of the board`, JSON
                            `patterns_matching_no_net`, `nets_selected`) and the exit is 2,
                            as it is when the patterns together select no net
  --debug-lines, -d    Write debug lines on User.7 showing violation locations
  --quiet, -q          Print only a summary line unless there are violations
  --max-print INT      Max violations listed per type before "... and N more"
                       (0 = print all; default 20)
  --no-size-checks     Skip the track-width and via/hole-size fab-floor checks
  --min-track-width FLOAT   Minimum manufacturable track width in mm
                            (default: the physical fab floor, see check 11)
  --min-via-diameter FLOAT  Minimum via outer diameter in mm (default: fab floor)
  --min-via-drill FLOAT     Minimum via drill diameter in mm (default: fab floor)
  --size-margin FLOAT       Absolute tolerance in mm for the size checks (default: 0)
  --check-pad-edge          Also check pad-to-board-edge clearance, each pad at the
                            .kicad_dru edge_clearance rule binding it, if any. Off
                            by default: pad-edge violations are almost always
                            pre-existing edge-connector pads, not router-introduced.
  --baseline BOARD          The board this one was derived from (checks 6, 15, 16 and 19)
  --json FILE               Also write the result as JSON: the graded floors with their
                            source (graded_at), the violation and accepted counts,
                            by_type, contacts_by_type, via_in_paste,
                            vias_beside_own_pad, keepout and every item.
                            An item's `short` is true only for copper of two nets in
                            contact, never for a drill, hole or edge item.
                            Complete regardless of --max-print
  --render DIR              Write one cropped PNG per spatial cluster of violations
                            (drawn by route_render)
  --fab-tier {standard,advanced,auto}  JLC fab tier (default: auto)
  --fab-overrides FILE      Fab-floor override file; it replaces the physical floor
                            the size checks grade at (see [Fab Tier Options](configuration.md#fab-tier-options))
```

`check_drc.py` also accepts `--escalation`, `--clearance-ceiling` and
`--strict-sizes`, which the shared fab-tier helper adds to every CLI; they
change nothing here. `--fab-tier` does not move the size floors either (they
are the physical floor, check 11); only `--fab-overrides` does.

Exit 0 when nothing but accepted items and warnings remain, 1 when any
violation is left, 2 when a `--nets` pattern names no net of the board or the
patterns select none (#1849): the grade then covers less than was asked, so it
is not a clean one whatever the graded nets' own verdict.

The per-type listing is capped at `--max-print` (default 20); when a type has
more, a `... and N more (use --max-print 0 to show all)` marker is printed so
the listing is never silently truncated relative to the header count. Use
`--max-print 0` to dump everything for log-based triage.

### Examples

```bash
# Auto-grade at the clearance the board was routed to (read from its .kicad_pro)
python3 py_router/check_drc.py routed.kicad_pcb

# Override the grading clearance explicitly
python3 py_router/check_drc.py routed.kicad_pcb --clearance 0.15

# Override clearance and hole-to-hole explicitly (hole-to-hole defaults to the 0.20 fab floor)
python3 py_router/check_drc.py routed.kicad_pcb --clearance 0.2 --hole-to-hole-clearance 0.2

# Check specific nets only
python3 py_router/check_drc.py routed.kicad_pcb --nets "*DATA*"
```

### Checks Performed

Each finding has a type, printed in capitals over its list and counted under
`by_type` in the `--json` file. What it means, and which check below has the
details:

| Type | What is wrong | Check |
|------|---------------|-------|
| `segment-segment`, `via-segment`, `via-via`, `pad-segment`, `pad-via`, `pad-pad` | copper of two nets closer than their clearance, or touching (`short` in the JSON) | 1-6, 13 |
| `segment-segment-track-rule` | the same, by a `.kicad_dru` rule for tracks alone | 1 |
| `segment-crossing` | two tracks of different nets cross on one layer: a short | 1 |
| `track-hole`, `via-hole`, `pad-hole` | copper too near another net's drill hole | 7, 22 |
| `physical-hole` | anything too near a drill hole, of its own net too, by a `.kicad_dru` rule | 23 |
| `via-drill-hole`, `pad-drill-via-drill`, `pad-drill-via-drill-same-net` | two drill holes too near each other | 8 |
| `segment-board-edge`, `via-board-edge`, `pad-board-edge` | copper too near the board's edge or a cutout | 9 |
| `segment-endpoint-gap` | two track ends of one net overlap without meeting | 10 |
| `track-width`, `via-size`, `via-drill-size`, `via-annular` | thinner or smaller than the fab or the board allows, or a track wider than a rule allows | 11, 12 |
| `graphic-off-board`, `graphic-board-edge` | copper a footprint draws, past the board's edge or too near it | 14, 15 |
| `via-in-paste` | an unfilled via under solder paste | 16 |
| `length-out-of-range`, `skew-out-of-range`, `diff-pair-uncoupled` | a net's length or a pair's legs outside a `.kicad_dru` rule | 17, 18 |
| `chain-skew-out-of-range` | a pair split by series capacitors, matched end to end, off its tolerance | [Length matching](length-matching.md) |
| `keepout`, `items-not-allowed` | copper where the board allows none | 19, 20 |
| `via-count-out-of-range` | more or fewer vias on a net than a rule allows | 21 |

The DRC checker validates:

1. **Track-to-track clearance** - Segments on the same layer maintain minimum clearance
2. **Track-to-pad clearance** - Tracks maintain clearance from pads on other nets. A `net_tie_pad_groups` net may touch its partner pad where the contact lies on its own pad, as KiCad waives it: up to 0.5 um off it, and the contact is the point of a rectangular partner's edge nearest to the track, or the point of the track's centre line nearest to a round, oval or rounded one (`net_tie_contacts`, measured on 10.0.6) -- but KiCad 10 (measured on 10.0.6, #1737) applies that waiver at a partner that is not a plain rect only when the track's uuid sorts before the partner pad's, and reports the contact otherwise. check_drc reports it the same way: a pad-segment violation where the tied pad has copper clear of the partner, and, where the footprint nests the tied pad inside its partner (no landing avoids the contact), an accepted `net-tie-order` row named under WARNINGS (`NET-TIE LANDINGS`) and counted in `--json` `net_tie_order` and `kicad_drc_compare`'s `checkdrc_net_tie_order`. The steps that lay tracks give the ones at such a pad a uuid that sorts before it, so that KiCad accepts them (`net_tie_order.py`, where the versions measured are listed; the plugin does the same on KiCad 10.0.6 and later, where a plugin can set a uuid, and says how many are left on an older one). A track may also cross the ONE pad of another part that a pad of its net lies on in the board as given, where that joins no two circuits (`PCBData.overlaid_pads`): KiCad reports the contact, check_drc accepts it as a `forced-contact` row named under WARNINGS (`TWO PARTS' PADS ON EACH OTHER`), that pad's drill with it
3. **Via-to-track clearance** - Vias maintain clearance from tracks on other nets. A via KiCad types blind, buried or micro is graded only on the copper layers between its end layers, here, in check 5 and inside a filled copper graphic (#1268); a via with no type word is a through via whatever its `(layers ...)` pair, as KiCad loads it
4. **Via-to-via clearance** - Vias maintain clearance from each other
5. **Pad-to-via clearance** - Vias maintain clearance from pads on other nets (an SMD pad off a blind/micro via's span is not graded against it)
6. **Pad-to-pad clearance** - Pads of different nets on a shared copper layer maintain clearance (catches overlaps/shorts, e.g. a placement step nudging a part onto a foreign pad). Two pads of ONE footprint that TOUCH on different nets are a `pad-pad` violation too (#1306, `check_drc.footprint_own_pad_census`, which check_assembly and place_pose read): KiCad reports them as `shorting_items`, or as `clearance` at actual 0 against a no-net pad. Exempt as KiCad exempts them: one net, one pad number (unless it carries two different real nets), one `net_tie_pad_groups` group; two no-net pads are not graded. With `--baseline BOARD`, a contact the baseline's same footprint already had is accepted `inherited-own-pad-contact`. Two of a footprint's pads closer than clearance without touching are library pad geometry no step changes; KiCad reports each as `clearance`, so check_drc publishes each pair without grading it (#1628): an accepted `own-footprint-gap` row named under WARNINGS (`LIBRARY PAD GAPS: N pair(s)`, each with its gap and requirement), the `--json` `own_footprint_gaps` count, `board_score`'s `drc.library_pad_gaps` and console line (also before routing), a `check_complete` disclosure, and a channel of its own in `kicad_drc_compare` (`kicad_library_pad_gaps` counts KiCad's items, which list a pair once per copper layer its pads share, so a through-hole pair on a 2-layer board is two; `checkdrc_library_pad_gaps` counts pairs). What clears one is the board's own: a `.kicad_dru` clearance rule that binds the pair, a pad or footprint `(clearance)` override, or a net-tie pad group. Every clearance rule is asked of each pair as KiCad asks it, the last matching rule in file order winning (#1706), including a rule the clearance channels do not model. A rule scoped by a courtyard term prices the pair before it is counted, by where each pad stands (#1832), so a pair it clears is no gap at all; in the walk after it a courtyard term (`insideCourtyard('X')` / `intersectsCourtyard('X')`) is read for a pad as `memberOfFootprint('X')`. A pair the binding rule clears, or one a `(severity ignore)` rule binds, is not published (a console line counts them by rule); a pair a rule decided by a term check_drc cannot read may clear is published tagged `unverified_rule` (the `--json` `own_footprint_gaps_unverified` count), and board_score and check_complete then say KiCad will report UP TO the count. `kicad_drc_compare` names a published pair KiCad lists no item for (`checkdrc_library_pad_gaps_unreported`, the tagged ones counted apart); it does not enter the verdict. A project that sets `clearance` to `ignore` publishes none.
7. **Copper-to-hole clearance** (`track-hole`, `via-hole`, `pad-hole`) - KiCad's `hole_clearance`, graded in one pass (`check_drc.hole_rule_grade`, #1850): every via drill, plated pad hole and NPTH hole against the copper of each track, via and pad of ANOTHER net (two net-less items are one net), on each copper layer both occupy (a blind or buried via's hole on its own span only). The value binding a pair is KiCad's: a pad clearance override on either item, floored at the board minimum; else the last matching `.kicad_dru` `hole_clearance` rule (check 22); else the board minimum -- `--hole-clearance`, else the project's `min_hole_clearance`, never its `fab_floor_origin` (#1914); none when nothing declares one. At a hole with no copper around it -- an NPTH hole (#233), a plated hole whose ring does not cover its drill (#441), a net-less pad whose copper equals its drill (#1753) -- this tool's own floor stands too, the one the router holds those walls at: the declared value with the `fab_floor_origin` (#1038), raised for a track to the 0.20 NPTH fab floor and, at the first two, for a track or a via to the copper clearance (KiCad applies neither raise, so check_drc may report more there). As kicad-cli 10.0.6 reports it with `--all-track-errors`, a track's or a via's hole row stands beside a failing copper clearance row between the same two items (a short included: kicad-cli reports a via in another net's pad both ways), and a pad's copper against a plated pad's hole is the clearance row alone. kicad-cli's default report stops at a track's first error, so there it lists fewer hole rows than check_drc. One row per pair of items (where both have a hole, the worse direction; KiCad lists a pair once per shared layer and direction), with `required_mm` and `required_source` (`declared hole clearance`, `pad override`, `rule '<name>'`, `NPTH fab floor`, `clearance`). `--json` `graded_at.hole_clearance_scope` is `all_holes` for tracks, vias and pads. Measured by item uuid on probe boards (`tests/test_1850_hole_clearance_board_minimum.py`).
8. **Hole-to-hole clearance** - Drill holes (via drills and through-hole pad drills) maintain edge-to-edge clearance, even on the same net (manufacturing constraint). A `.kicad_dru` `hole_to_hole` rule sets the spacing of the drill pairs it binds (#1848): the last matching rule, whatever layer its `(layer ...)` clause names (KiCad asks two holes at no layer), conditions such as `A.Via_Type == 'Micro'` included, replaces the run's one value above or below it, and a rule the resolver cannot read is named `NOT GRADED (hole_to_hole)`. A rule with `(severity ignore)` still binds its pairs and leaves them ungraded (listed accepted under the rule); any other severity grades them at the rule. The fab floor pins the spacing up (the finding then says so) only for two mechanically drilled holes: a pair with a laser-drilled micro via (one joining two adjacent copper layers) is held to its rule, else Board Setup's `min_hole_to_hole`, alone. As in KiCad (measured on kicad-cli 10.0.6), two vias whose copper spans share no layer are not graded against each other, and neither are two laser-drilled micro vias; the run counts those pairs in one `NOT GRADED (hole_to_hole)` line. A via typed micro over more than two adjacent layers is a mechanical drill and is graded as one.
9. **Board edge clearance** - Tracks and vias maintain clearance from the real `Edge.Cuts` outline (outer ring **plus interior cutouts/slots**), so copper routed into a cutout — which sits inside the bounding box — is caught. Falls back to the bounding box when the parser finds no usable outline. With `--check-pad-edge`, pads are checked too. A line on the Margin layer counts too, at the project's own number, as in KiCad.
10. **Same-net soft joints** (`segment-endpoint-gap`) - Two same-net track ends whose caps overlap without meeting: connected today, an open after etch tolerance. A counted violation; a gap at or below 0.02 mm (quantization-level contact) is only a warning.
11. **Track width** - Segments are at least the physical fab floor: JLC's advanced rung, 0.10 mm on 2-layer and 0.0762 mm on 4+ layer boards (or the `--fab-overrides` file), raised per net and layer to the board's own minimums (Board Setup `rules.min_*` and `.kicad_dru` track_width rules, #530). An explicit `--min-track-width` overrides both. A track wider than the maximum such a rule sets is reported too, as KiCad does (`max_width` in the JSON row), and so is one off its tuning profile, either way, where the project grades that (#1936).
12. **Via / hole size** - Via outer diameter and drill are at least the same physical floor (JLC advanced: 0.25 mm / 0.15 mm), raised per net to the board's own via_diameter / hole_size minimums. On a board thicker than 1.76 mm (1.6 mm and the fab's 10% thickness tolerance) and no thicker than 3.2 mm a through via's drill floor is the thickness over 10.67:1, and the row names the via's aspect ratio (#502). A via typed micro is graded as KiCad grades it instead: its drill at Board Setup's `min_microvia_drill` (KiCad's 0.1 mm when the project declares none, or there is no project), its diameter at its net class's `microvia_diameter`, and any `.kicad_dru` rule over both. The fab floor's via sizes, which are for a mechanical drill, do not bind one that joins two adjacent copper layers (a laser drill); a via typed micro that spans more than that is mechanically drilled and keeps them, and the header counts such vias.
13. **Copper inside a filled footprint graphic** (#1181) - A track, via or pad of another net lying inside a filled copper shape a footprint draws (a SOT-89 tab, a connector shield), where the stroke tests above cannot reach it. Two contacts a part makes by its own drawing are accepted and listed under WARNINGS, since no route and no place of the part can avoid them: a landing on a pad that the part's own copper covers while that copper touches another of its nets (a printed antenna's feed pad), clear of the rest of the shape (`forced-contact`, the line `FORCED BY THE FOOTPRINT`), and the part's own copper against the hole of its own pad (`own-part-hole`, the line `THE PART'S OWN DRAWING`). KiCad reports both.
14. **Footprint graphic copper past the outline** (`graphic-off-board`, #962) - Copper a footprint draws (a SOT-89 tab, an antenna) reaching past the board outline, measured with the stroke as drawn, circles on their true curve, and inside a FILLED shape. One row per shape. It runs even when the edge check is off (severity `ignore`), and regardless of `--nets` (graphic copper is net 0). Waived only for board-level art and for a footprint that owns the board outline; a lock is not a waiver. Copper the parser does not model (pad-less logos, bezier curves, copper text) is printed as not measured.
15. **Graphic copper grazing the edge** - Inside the outline but within the edge clearance, footprint graphic copper is accepted as `immutable-graphic` (library art no routing pass can fix). With `--baseline BOARD`, a graze on a part whose pose differs from the baseline is a `graphic-board-edge` violation (`origin: placement`); an unmoved one is accepted `inherited`. Without it, grazes are accepted `unverified` and a console line says so.
16. **Via in a solder-paste opening** (`via-in-paste`, #962) - A via whose barrel overlaps a paste opening of its own net and is not filled AND capped (IPC-4761 Type VII; the via's own spec, then the board setup, then KiCad's factory value, token by token). Paste wicks into such a barrel, and KiCad has no such check. A filled+capped via is accepted `protected-via-in-paste`; with `--baseline BOARD`, a via the baseline already had inside an opening, unprotected, is accepted `inherited-via-in-paste`; on a file older than KiCad 10 (version < 20250000), which cannot carry per-via capping/filling at all, every other such via is accepted `undeclarable-via-in-paste` (the requirement belongs on the fab drawing). A buried via, or a blind via that does not reach the paste side, is not a hit. A console line and the `--json` `via_in_paste` block count every class.
    - **Copper in another net's mask opening** (`mask-opening`) - A track or via of one net in the solder-mask opening of another net's pad, nearer to the pad's copper than its mask expansion and the project's `solder_mask_to_copper_clearance` together, or in an opening a part or the board draws on a mask layer round pads of other nets, or a pad without copper has (an unplated hole's, one of mask alone), or beside a via that the board's setup leaves open; and such a via too near another net's pad (one row a net's tracks in it, one a via; `opening_of`, `opening_nets`): KiCad's `solder_mask_bridge`. Accepted, never a violation (the copper keeps its clearance, and a net with no other way goes through one), and counted on a line of its own and in the `--json` `mask_openings` block; one the `--baseline BOARD` had is accepted `inherited-mask-opening`. KiCad's other bridges (a pour, two pads) are not among them.
    - **A via beside a pad of its own net** (`via-beside-own-pad`, #1232) - A via whose ring lies in the solder-mask opening of a pad of its own net, its middle off the pad, on a side the via reaches: the pad's solder can reach it. `hole_open` says whether the opening reaches the drilled hole, where solder runs away, or the ring alone. Accepted, never a violation (nothing is shorted, and KiCad has no such check): a row a via, pad and side, counted on a line of its own and in the `--json` `vias_beside_own_pad` block. A filled and capped via is `protected-via-beside-own-pad`; one the `--baseline BOARD` had beside the same pad is `inherited-via-beside-own-pad`. A via in that pad's paste opening is `via-in-paste` and not repeated here.

17. **`.kicad_dru` length windows** (`length-out-of-range`, #1313) - Every `(constraint length (min ..) (max ..))` rule in the sibling `.kicad_dru`, read by `kicad_dru.read_board_length_rules`. The rule binding a net is KiCad's (the last matching rule in file order), and the net is measured the way KiCad's length DRC measures it (`net_queries.net_match_length`, mode `total`: track and via-barrel copper plus every pad's pad-to-die length); outside the window it is a violation, KiCad's `length_out_of_range`. Honoured conditions: none (every net), or `||`-joined `A.NetClass == 'X'`, `A.NetName == 'X'` and `A.hasNetclass('X')` terms (KiCad's case-insensitive `*`/`?` wildcards; class by membership). Such a list (or none) may be ANDed with further lists, and with factors that leave nets out, "these classes or nets, but not those nets": `A.NetName != 'X'`, `A.NetClass != 'X'`, `!A.hasNetclass('X')` and `!A.inDiffPair('X')`. KiCad's `!=` is the negation of the same wildcard match, so `!= 'CS*'` leaves out every net the pattern matches. Property and function names read in any case (`A.netname`). A console line counts the nets graded and out of range, names the nets **not measured** (pads not joined by track copper -- not routed yet, which connectivity already counts; copper joins where it touches, as connectivity has it, #1629), and names every rule whose condition is not modelled with the nets it may bind, as **NOT GRADED (length)** (KiCad still grades them; the diff-pair pass, check 18, prints `NOT GRADED (skew)` / `NOT GRADED (diff_pair_uncoupled)`). `board_score` lists such a rule in `drc.ungraded_rules` and `check_complete` reads INCOMPLETE (#1813). The net is measured as the installed kicad-cli's release measures it (`net_queries.length_measure_release`, #1432): KiCad's length DRC changed within the 10.0 series by up to about one via barrel per via (which layers a via joins and how much of an inner layer it is charged, where runs are cut at via and pad outlines, which tracks merge into a run), and each change is gated on the release that made it, from 10.0.0 to 10.0.7 (the table is in [the API](api-net-analysis.md)). A newer kicad-cli is measured as 10.0.7, an older one as 10.0.0, and with no kicad-cli the measure is 10.0.7's. The printed length equals that release's `length_out_of_range` actual at its four decimals on every net of three routed boards and a one-net-per-change fixture, for 10.0.0, 10.0.2, 10.0.4, 10.0.5, 10.0.6 and 10.0.7 (`tests/test_1432_kicad_release_length.py`). A console line names the release measured as, and the installed kicad-cli when it is outside the modelled range. The one deliberate difference: KiCad also grades a net that is not routed yet, by whatever copper it has, where this check reports it not measured. **Time-domain bounds (#1846).** A bound written in `ps` / `ns` is graded against the delay KiCad 10 gives the net from the project's tuning profiles (`.kicad_pro` `tuning_profiles`, the profile its net class names; `tuning_profiles.DelayModel`): each track's length times its layer's delay, each via's barrel length times the profile's via delay, plus the pads' pad-to-die delays. A track on a layer the profile has no entry for adds nothing; a net whose class names no profile measures 0 ps, and one whose profile has time-domain tuning off gets no track or via delay but keeps its pads' pad-to-die delays, as in KiCad (the run says which nets and why). A project that exists but cannot be parsed gives no profiles, with a warning. A profile's via overrides are applied as KiCad applies them: a via the override names (the two layers the signal joins it on, and the via's own two end layers) takes the override's delay in place of its barrel's. The row reads in ps (`delay_ps`, `limit_ps`; `skew_ps` for a skew rule). The routing steps' `--time-matching` times a net the same way (`impedance.calculate_route_propagation_time_ps`), so a group is tuned to the delay this check and KiCad read.
18. **`.kicad_dru` diff-pair rules** (`skew-out-of-range`, `diff-pair-uncoupled`, #1303) - Every `(constraint skew ..)` and `(constraint diff_pair_uncoupled (max ..))` rule, read through the same channel as check 17 (`read_board_length_rules(kinds=...)`; `A.inDiffPair('X')` is honoured too, with KiCad's case-sensitive match on the pair's base name). **Skew**: the nets a rule binds form one group, and each net is graded by how much shorter it is than the group's longest (`net_match_length`, mode `total`); with `(within_diff_pairs)` each pair (KiCad's `+`/`-`, `P`/`N` suffix pairing) is its own group. **Uncoupled**: for each pair, `max(P, N track length) - coupled length`, where the coupled length is KiCad's (`net_queries.diff_pair_coupling`: parallel facing spans on one layer with nothing between them, under the pair's binding `diff_pair_gap` window). These are KiCad's `skew_out_of_range` and `diff_pair_uncoupled_length_too_long`; on a 4-layer route and a fixture of ten cases (straight, diagonal, offset, split layers, wide gap, a track or a via between P and N) the actuals matched kicad-cli 10.0.0 to 0.1 µm. The lengths a skew is taken from are measured as check 17 measures them, as the installed kicad-cli's release does (#1432); the skew subtracts float mm where KiCad subtracts integer nm, so it can differ from KiCad's in the fourth decimal. Unjoined members and unmodelled conditions are reported as in check 17; a skew bound in time units (`ps`, `ns`) is graded on the nets' delays, as in check 17. `board_score` counts these rows in its `diff_pairs` component, not in `drc`; a pair whose members connectivity passes while their pads are not joined by track copper (they meet through a pour) is measured by nothing here, so `board_score` lists it in `ungraded` as `diff_pairs.unjoined_pairs` and `check_complete` does not read the board DONE (#1629). **Why a pair reads uncoupled that runs side by side (#2214).** KiCad looks along one line across each straight stretch that the two tracks share, and drops the whole stretch when other copper touches that line, be it the pair's own approach: a run of 20 mm with a short jog at one end reads 0 mm coupled, and 19 mm once one of its tracks is split at 1 mm, which moves no copper. The number stays KiCad's. Under such a row the listing says how long the pair runs side by side, how much of that KiCad counts, how much it drops and how much of that has nothing in the gap, then the longest five of the stretches it drops, each with its place, its gap and what touches the line there. `--json` has all of it as the row's `obstruction_detail` ([its fields](api-net-analysis.md#differential-pair-copper-coupling-and-skew-1303)). A row whose pair does run apart has no such lines.
19. **Copper in a keep-out rule area** (`keepout`) - Every rule area (`(zone ... (keepout ...))`, board-level and footprint-owned alike, as `PCBData.board_info.keepouts` reads them) is graded against the copper it forbids: with `(tracks not_allowed)`, a track on one of the area's copper layers (`*.Cu` and `F&B.Cu` expanded; no layer list = every copper layer) whose copper -- the centreline grown by half its width -- reaches into the area, outline minus holes; with `(vias not_allowed)`, a via whose copper disk reaches into it and that has copper on one of the area's layers (a blind or buried via off them is not a hit). A reach of no more than the clearance margin (see below) is not graded. Each row names the area, the net, the layer and a point inside, with how far the copper reaches past the area's edge and how much centreline lies inside. With `--baseline BOARD`, the same item the baseline already had in the same-named area is accepted `inherited-keepout`. Not graded: pads and footprints (an area's `(pads ...)` / `(footprints ...)` flags are not read), zone fill (a pour fills around a keep-out by construction), and footprint graphic copper. kicad-cli 10.0.0 reported no `items_not_allowed` for a track through a tracks-not-allowed rule area when we measured it, while 10.0.3 and 10.0.7 report one row per track inside (#1591), so `kicad_drc_compare` counts it in its `check_drc`, on every release, and pairs it with KiCad's `items_not_allowed` rows where the release lists them (its `keepout` record says how many of the count it is), and `board_score` counts it in `drc` (blocking). A console line and the `--json` `keepout` block count the violations and the inherited rows. **A via in an edge connector's contact finger** (#1116) is graded the same way, as a `keepout` row with `contact_finger` true: every copper pad of a PCB-edge plug or card-edge fingers (`net_keepouts.derive_contact_fingers`, the regions the router keeps vias out of) is an area no net's via may reach into, its own net included, and so is every pad of KiCad's contact type (`connect`) on any other part, the target of a programming cable's spring pins (`derive_contact_pads`; not the land round a screw's hole) -- KiCad reads a same-net via in a same-net pad as legal copper, so nothing else reports a hole drilled in the plating a socket wipes against. It has its own console line and the `keepout` block's `contact_finger` count; `--baseline` accepts a via the baseline already had there as `inherited-keepout`. **Copper in an edge connector's finger strip** (#2022) is graded the same way, as `keepout` rows with `finger_band` set: the strip runs from each finger's inner end past the board edge, across each run of fingers on each of their copper layers (`net_keepouts.derive_finger_bands`, the regions the router keeps copper out of). No net's via may reach into it (`via`, one row per via); no track of another net may reach into a finger's column, which spans to the midpoints with its neighbours, so a track between the fingers or along the strip past them is caught (`column`); and a finger's own track may not run past its outer end (`tail`): a finger is entered from its inner end. The socket wipes the strip and the edge past it is bevelled, and over the corpus 15 of the 17 human boards with a card edge carry no copper in it (one GND via grazing a row's inner end; a connector facing an internal cut-out). A finger whose outer end faces the outline (within 2 mm of it, nearer it than the finger's sides) anchors the row, and every finger in line with the anchors joins it, a shorter presence-detect finger included; strips lying along an edge have no band. KiCad grades none of it. Its own console line and the `keepout` block's `finger_band` count; `--baseline` accepts the copper the baseline already had there.
20. **`.kicad_dru` `disallow` rules** (`items-not-allowed`, #1527) - Every `(constraint disallow track|via|through_via|micro_via|blind_via|buried_via)` rule, graded per track and per via as KiCad's `items_not_allowed`, one row per item naming the last matching rule in file order. A rule whose condition the resolver evaluates (`A.NetClass == 'HS' && A.Layer != 'F.Cu'`, a `(layer ...)` clause, `A.NetName == ...`) binds a track on its own layer and a via on each layer it has copper on; a via's `A.Layer` is undefined, as KiCad reads it, so `A.Layer` comparisons never bind a via. A rule on a named rule area is graded through the router's own net-filtered keep-out (`net_keepouts.derive_area_keepouts` + `audit_items`). What neither reaches -- another token (`pad`, `zone`, `hole`, ...) or a condition outside both models -- is named `NOT GRADED (disallow)`; `board_score` lists it in `drc.ungraded_rules` and `check_complete` reads INCOMPLETE. `board_score` counts the rows in `drc` (blocking).
21. **`.kicad_dru` via count rules** (`via-count-out-of-range`, #1707) - Every `(constraint via_count (min N) (max M))` rule, graded as KiCad's `too_many_vias`: each pad, track and via is bound by the last matching rule in file order (conditions read by the `design_rules` resolver), the items are grouped by binding rule and net, and each group's vias are counted. So the count is every via of the net, a stray one included, and a `min` flags a net with no vias (a one-pad net, and the no-net pads as one net) where a `max` flags only a net with more; a rule bound only by a net's vias (`A.Type == 'Via' && ...`) counts them, and one bound only by its pads counts none. A `(severity ignore)` rule binds and reports nothing, a `warning` rule is a warning (listed, not counted) and an `exclusion` rule an error, as kicad-cli 10.0.6 reports them. Measured equal to kicad-cli 10.0.6's rows (net, rule, bound and count) on a routed corpus board with 89 and on probe boards covering a stray via, `min`, `max`, both, an unconditioned rule and the three severities. An item whose binding rule turns on a term the resolver cannot read (`insideCourtyard()`, ...) leaves the rule `NOT GRADED (via_count)` for its net, which `board_score` lists in `drc.ungraded_rules`. No routing step honours the rule (route.py and route_diff.py list it NOT honoured); `board_score` counts the rows in `drc` (blocking).

22. **`.kicad_dru` `hole_clearance` rules** (`track-hole`, `via-hole`, `pad-hole`) - Every `(constraint hole_clearance (min ..))` rule, graded as KiCad's `hole_clearance` (`check_drc.hole_rule_grade`): every via drill, plated and NPTH hole against the copper of each track, via and pad of ANOTHER net (two net-less items are one net), on each copper layer both occupy (a blind or buried via's hole on its own span only). The value binding a pair is KiCad's: a pad clearance override on either item first (floored at the board minimum), else the last matching rule in file order, read either way round by the `design_rules` resolver, a `(layer ...)` clause scoping the copper item's layer; else the board minimum. One pass grades all three (check 7). A rule REPLACES the minimum, below it too, never below this tool's own floor at a hole with no copper around it (the NPTH fab floor for a track, the copper clearance for a track or a via). Where the two items' copper also fails its clearance, the hole row stands or yields as check 7 says. One row per pair of items, naming its rule (`required_mm`, `rule`); a `(severity ignore)` rule decides its pairs and reports nothing, a `warning` rule's rows are warnings. A rule whose condition the resolver cannot read is named `NOT GRADED (hole_clearance)`, and the pairs it may bind are graded at the board minimum. Zone fill is not graded (KiCad's filler knocks out at the rule). Measured on kicad-cli 10.0.6 on probe boards (`tests/test_dru_hole_clearance_grade.py`) and on three corpus boards with JLCPCB- and PCBWay-style rules, tightened until they bite: every pair kicad-cli reports, check_drc reports. kicad-cli stops testing an item's neighbours on a layer after its first violation there, so it may list fewer pairs than check_drc, and a different subset from run to run. No routing step honours the rule: copper is kept off another net's NPTH holes at the board's `min_hole_clearance` (or the fab floor) and off plated holes at the copper clearance, so every routing step that reads the rules lists it NOT honoured (`JSON_SUMMARY.design_rules.unsupported_rules`).
23. **`.kicad_dru` `physical_hole_clearance` rules** (`physical-hole`, #2303) - Every `(constraint physical_hole_clearance (min ..))` rule, graded as KiCad does (`check_drc.physical_hole_grade`): each hole, a via's, a plated or an unplated pad's, against the outline of every track, via and pad on a layer it passes, **whatever the nets**, 0 where the two overlap. So a rule on vias and SMD pads finds a via in a pad of its own net. Both holes of a pair are asked, a pad of solder paste or of a mask opening alone is asked too, and the last rule that binds the pair counts. A row names the rule, the distance and what was asked. Not graded, though KiCad does: silkscreen, text and the board's edge. [What the routing steps hold of such a rule](configuration.md#no-via-in-or-beside-a-pad-2303)

A clearance or `track_width` rule whose only unread terms are courtyard predicates (`A.insideCourtyard('U1')`, ...) is graded by where each item stands (#1832; a via's sizes since #1805): a track by its capsule, a pad by its copper, against the part's drawn courtyard, as kicad-cli 10.0.6 reads them; a row such a rule priced names it (`courtyard_rule`, with its `required_mm`), and its severity is the rule's. A clearance rule that names a part (`A.NetName == '/PH' && B.Reference == 'C12'`, or `B.memberOfFootprint('C12')`, #2071) is graded pair by pair through the `design_rules` resolver, read either way round, the last matching rule winning: each pad of the part against the copper of the nets it binds. The run lists such rules as `Part-scoped clearance rules`, and a row such a rule priced names it (`Required clearance: 3.0000mm (rule 'x'; ...)`). `B.Reference` is the pad's part, compared as a net name is (case-insensitive, a `*` / `?` literal a wildcard), and undefined on a track or via, as kicad-cli 10.0.6 reads it. A `.kicad_dru` clearance rule check_drc does not model otherwise (`A.getField(...)`, a layer clause beside a name term) is named `NOT GRADED (clearance)` (#1490). The violations it MAY make legal -- the rule relaxes the pair's requirement to a value the gap meets, and its condition, read three-valued with the unmodelled terms unknown, does not rule the pair out -- stay counted but are tagged `unverified_rule` (#1528): a console line `UNVERIFIED (clearance): N violation(s) ...`, the `--json` `unverified` count and `board_score`'s `drc.unverified` say how many of the count KiCad may not report. A clearance or `track_width` rule whose only unread terms are rule-area predicates (`A.insideArea('ROOM')`, `intersectsArea`, `enclosedByArea`) is graded the same way (#1843), each track, via and pad against the board's named rule areas as KiCad reads them: an item partly inside an area is in it, on the copper layers the area is drawn on; `enclosedByArea` wants the whole item inside; and a pair is bound when either item is, unless the rule asks it of both. The run lists such rules as `Area-scoped clearance rules`, and a rule naming an area the board does not draw as a rule area stays `NOT GRADED`. The routing steps do not read these rules. A `hole_clearance` rule of the same kind is graded the same way by the copper-to-hole pass, each hole and copper item by where it stands, a pair asked on each copper layer the two share (listed as `Area-scoped hole-clearance rules`); the route step and the generators read that one too (see [Configuration](configuration.md), hole clearance rules).

Every rule named `NOT GRADED (<kind>)` is also a row of the `--json` `not_graded` list (#1831), `--quiet` or not: `{rule, kind, reason}`, with `nets` where the pass knows which nets the rule may bind (length, via_count, skew, diff_pair_uncoupled), `constraints` on a `size` row and `clearance_mm` / `condition` on a `clearance` one. While the list is not empty, `violations` is a partial grade: KiCad still grades those rules. `run_drc(..., not_graded=[])` fills the same rows in-process.

A rule of a constraint kind check_drc has no pass for is named too, whatever its condition: `NOT GRADED (<kind>): rule '<name>' (check_drc has no grade for this constraint)`, for `assertion`, `courtyard_clearance`, `creepage`, `diff_pair_gap`, `physical_clearance`, `track_angle` and `track_segment_length` (`kicad_dru.UNGRADED_KINDS`; `physical_clearance` binds silkscreen and footprint graphics too, which nothing here grades against copper). A `hole_clearance` rule is graded (check 22), a `physical_hole_clearance` rule too (check 23). A rule whose own severity is warning or ignore is left out (KiCad enforces one of severity `exclusion` as an error, and so does check_drc), and so is a `courtyard_clearance` rule whose `min` is 0 or below (absent reads as 0, as a fab template's test-point courtyard exclusion `(min -1mm)` is): it can only relax KiCad's courtyard check, which kicad-cli 10.0.6 runs at its default under min 0 and skips for a pair a min below 0 binds, so it raises no error KiCad would not report without it (`tests/test_dru_courtyard_relaxing_rule.py`). `board_score` lists it in `drc.ungraded_rules` and `check_complete` reads the board INCOMPLETE, as for every other rule nothing here grades; `check_complete --kicad-rules` has KiCad judge it.

**Severity (#1626).** Each finding is graded at the severity KiCad gives it. The KiCad check a row answers to is its type's (`check_drc.KICAD_SEVERITY_KEY`: the clearance family is `clearance`, or `shorting_items` when the copper of two real nets touches; drill pairs `hole_to_hole`; edge rows `copper_edge_clearance`; size rows `track_width` / `via_diameter` / `drill_out_of_range` / `annular_width`; `disallow` and keep-out rows `items_not_allowed`; the length, skew and uncoupled rows their own). A project `rule_severities` of `ignore` is a check KiCad does not run: the row is accepted `severity-ignore` and counted on a `SEVERITY IGNORE` line. Otherwise the violating `.kicad_dru` rule's own `(severity ...)` decides when it has one (a clearance row is asked of the same resolver that graded it), and the project's severity when it has not; a `warning` is accepted `severity-warning` and listed under WARNINGS (`SEVERITY WARNING: N finding(s)`, each with the rule or project key that set it). An unset severity is an error. A `(severity ignore)` clearance rule is read by no clearance channel, but KiCad still resolves to it: when it is the last rule in file order that binds a clearance row's two items (asked of the `design_rules` resolver, three-valued, so only a certain binding counts), the row is accepted `severity-ignore` under that rule (#1733; measured on kicad-cli 10.0.6 for a rule alone, one after an error rule, which it overrides, and one before an error rule, which overrides it, on tracks, a layer rule and a pad pair). That precedence (a rule's severity over the project's error or warning, a project `ignore` over any rule) was measured on kicad-cli 10.0.6. A severity governs KiCad's rule and not the physical fab floor: a spacing row whose gap is below the fab floor of its kind (copper clearance, hole to hole, copper to edge; touching copper included) and a size row below the fab floor's size (or one only the fab floor makes, which KiCad does not report) keep counting. `--json` counts `severity_warnings` and `severity_ignored`; `board_score` carries both in `drc` and prints them (not blocking); `check_complete` discloses them. `kicad_drc_compare` grades its staged copy, whose copper classes it stages at `error`, with `run_drc(severity_overrides=...)` set to the same.
Same-net copper overlaps -- a track crossing its own net on one layer, two same-net vias touching -- are printed as warnings, not violations, as KiCad permits them. So is a part's net-less footprint copper touching its own pad's net (`footprint-own-copper`, #995), which KiCad's DRC reports as `shorting_items` but is not a short. The router lays such a contact only where the copper covers the pad whole, or where a net has no other way.

Checks 11–12 are on by default; pass `--no-size-checks` to skip them, or override the floors with `--min-track-width` / `--min-via-diameter` / `--min-via-drill`. The floor is derived from the board's copper-layer count unless overridden.

`--baseline BOARD` is the board this one was derived from (the unrouted input, or the placement run's starting board). It is a checker option, not a routing parameter; pass it whenever you have that board, or pre-existing vias in paste openings, a footprint's own touching pads and copper the input already had in a keep-out read as violations against the run.

### Clearance Margin

The DRC checker uses a 5% clearance margin by default to ignore tiny geometric artifacts from corner handling. For example, with a 0.1mm clearance, violations smaller than 0.005mm are ignored.

The margin is a fraction of each pair's own clearance, so it scales with the class: 10 µm at 0.2 mm, 25 µm at 0.5 mm. KiCad's tolerance is an absolute 500 nm on every pair (`net_queries.KICAD_DRC_EPSILON_MM`), so on a board with two classes no fraction reproduces KiCad's grade. `--clearance-margin-mm 0.0005` does (#1594): it replaces the fraction for every clearance grade of the run (pairs, copper-to-hole, hole-to-hole, board edge), and `run_drc(..., clearance_margin_mm=)` is the same in-process. The console line `Clearance tolerance: ...` and the `--json` `graded_at.clearance_margin` / `clearance_margin_mm` say which one a run used.

What a run's tolerance let through that KiCad reports is counted, not graded (#1803): a copper pair clearance shortfall (track, via and pad pairs) above KiCad's 500 nm and at or under the run's tolerance prints `Accepted within the tolerance: N copper clearance shortfall(s) above KiCad's 0.0005 mm ... (the largest X mm, NET_A <-> NET_B); --clearance-margin-mm 0.0005 lists them` after the verdict, and the `--json` carries `within_margin` (`count`, `max_mm`, `max_nets`). The verdict, the exit status and the listed items are unchanged, so `NO DRC VIOLATIONS FOUND!` with no such line means KiCad's copper pair clearance grade agrees. `run_drc(..., within_margin={})` fills the same record in-process.

### Debug Visualization

With `--debug-lines`, the checker writes a line on the `User.7` layer of the
board file itself, joining the closest points of each track-to-track
violation (other violation types get no line):

```bash
python3 py_router/check_drc.py routed.kicad_pcb --debug-lines
```

Output includes the distance of each violation:

```
Debug lines (center-to-center distance, required clearance = 0.2mm):
  Net-(U2A-DATA_0) <-> Net-(U2A-DATA_1): dist=0.2850mm, required=0.300mm, violation=0.0150mm
    from (10.2000, 15.3000) to (10.4015, 15.5015)

Wrote 1 debug line(s) to layer User.7
```

Open the PCB in KiCad and enable the `User.7` layer to visualize where clearance violations occur.

### Output

```
Grading at clearance 0.2 mm (from routed.kicad_pro Default net class)
Loading routed.kicad_pcb...
...
============================================================
NO DRC VIOLATIONS FOUND!
============================================================
```

If violations are found, they are listed by type, each type capped at
`--max-print`, with a count of those in actual copper contact:

```
FOUND 1 DRC VIOLATIONS:

SEGMENT-SEGMENT violations (1):
----------------------------------------
  Net-(U2A-DATA_0) <-> Net-(U2A-DATA_1)
    Layer: F.Cu, Overlap: 0.015mm
    Seg1: (10.20,15.30)-(10.40,15.50)
    Seg2: (10.30,15.20)-(10.50,15.40)

LISTING: 1 of 1 violation(s) shown
```

## Hand-Join Verifier (`check_join.py`)

Verifies a CANDIDATE hand-join (a polyline of track points plus optional
vias) against all board copper, before the first segment is committed —
promoted from the run-7 endgame, where hand-authored copper verified only
against its target pads shipped 42 shorts.

```bash
python3 py_tools/check_join.py BOARD NET x,y,layer x,y,layer ... [via:x,y ...]
```

Consecutive same-layer points become track segments; a layer change must
happen at one coordinate over a `via:` token or it is a `missing-via`
violation. The candidate is staged onto a copy of the board and graded by
the real `check_drc` engine (staged-vs-baseline diff), so netclass pairwise
clearances, `.kicad_dru` layer rules, rotated pads, custom pad polygons,
board-edge and hole-to-hole all apply — plus a same-net via-stack check
KiCad's DRC deliberately never does. Track width and via geometry default
from the board's own Default netclass; override with `--width` /
`--via-size` / `--via-drill`. `--keep-staged PATH` writes the staged board
for inspection in KiCad; `-q` prints only the verdict and the violations.
A point or `via:` typed within 1 um of one of the net's own track ends, via
centres or pad anchors, but not on it to the nanometre, is moved onto it and
a `snapped ...` line says so (#1800): KiCad merges track ends only when they
are equal, and cuts a run at a pad only when it ends exactly on the pad's
anchor, so a near miss connects yet is measured longer -- 0.12 mm through a
1.7 mm pad. `--no-snap` leaves it as typed and reports a
`near-miss-endpoint` violation. The net's length as KiCad measures it is
printed before and after the join.
Exit 0 clean, 1 violations, 2 usage errors.

## Placer (`place_simple.py`)

Places a board by function: the parts sorted into groups, one objective,
lowered by simulated annealing, and exact pad legality at the end. It is the
placer the `plan-pcb-placement` skill runs. By default it places 6 seeds
started scattered and 6 started clustered; the skill fast-routes the 6 legal ones its
cost rates best (`route.py --quick 2`, scored by `quick_score.py`) and keeps
the best, which in full mode is then routed in full (`/plan-pcb-routing`).

```bash
python3 -X utf8 py_placer/place_simple.py board.kicad_pcb placed.kicad_pcb \
    --groups groups.json --intent intent.json [--seed 0] [--json report.json]
# the default seeds (the skill's), one process each, and the ones to judge:
python3 -X utf8 py_placer/place_simple.py board.kicad_pcb 's{seed}.kicad_pcb' \
    --groups groups.json --intent intent.json [--scattered 6] [--clustered 6] \
    [--judge 6] [--jobs 4] --json 's{seed}.json'
# seeds of your own:
python3 -X utf8 py_placer/place_simple.py board.kicad_pcb 's{seed}.kicad_pcb' \
    --groups groups.json --intent intent.json --seeds 0-3 [--clustered-seeds 2-3] \
    [--jobs 4] --json 's{seed}.json'
# keep the board's poses, move only the parts that are not legal (#1756)
python3 -X utf8 py_placer/place_simple.py board.kicad_pcb fixed.kicad_pcb     --groups groups.json --intent intent.json --legalise-only [--json report.json]
# where each group would go, non-binding (#1481): one anchored seed, nothing written
python3 -X utf8 py_placer/place_simple.py board.kicad_pcb preview.png \
    --groups groups.json --intent intent.json --preview [--seed 0] [--draft-zones draft.json]
```

- **A preview before placing** (`--preview`, #1481). It places ONE seed --
  `--seed`, default 0, from the anchored start -- in a scratch directory,
  prints each group's box and centre there (over its members' courtyards, on
  the basis a zone measures them), and draws OUT: that board, with the boxes
  as draft zones. `--draft-zones` also writes them as draft `blocks[]` to
  edit, check with `check_floorplan --plan-only` and paste into the intent;
  nothing reads the draft back. No board is written, and the intent is not
  changed. (The anchored start's own solve, unannealed, is no preview: on a
  pile with nothing fixed it puts every group on the board's centre.)

- **Legalise only** (`--legalise-only`, #1756). No scatter and no anneal:
  the board's poses are kept and only the parts that are not legal where
  they stand move. Legal means **KiCad's standard**, read with the
  checkers' own functions, not place_simple's spacing: pad or drawn copper
  past the outline (check_assembly, check_drc), pad / hole clearance at
  check_drc's clearance model, a body inside another or a frame pin under a
  courtyard, the board's rule-area keep-outs and the intent's keep-outs and
  zones, and courtyard overlap as `check_assembly --baseline <the input>`
  grades it (the project's courtyards_overlap severity honoured): a
  courtyard pair the board already had is left alone, and a part closer to
  a neighbour than place_simple's spacing is not moved -- that spacing is
  only preferred for a pose a part moves to, within 0.5 mm of the nearest.
  The illegal parts move one at a time -- the move that makes the most others
  legal first, then the shortest step at the part's own turn -- each to its
  nearest legal pose (6 mm reach; an edge-seated part slides along its
  edge), with the anneal's repair, shoves only, for a part no such pose
  frees -- legal parts held as walls first, then shoved only to another
  legal pose. A part that was legal never ends illegal, no intent decap
  limit or claim ends further past its limit, no part ends more than 6 mm
  from where the board put it, and an edge-seated part is never
  shoved off its edge; a part those rules leave no legal pose is left where
  it is and named (exit 4). A legal board comes back with every pose as it was. Use it to fix a
  mostly-good placement (a human layout, a seed after hand edits) without
  re-placing it. It places one board, so `--seeds`, `{seed}` without
  `--seed`, the start lists and counts, `--moves` and `--preview` are
  refused; the log names each part moved and how far, and the report's
  `mode`, `start` (`board`) and `legalised` keys say what it did.
- **Inputs.** `--groups` is the groups file (`py_tools/check_groups.py`
  checks it): each group a set of parts kept together, with optional `near`,
  `apart` and `edge` hints and a `side`. `--intent` is the emitted intent
  (`check_floorplan --emit-intent`): its `proximity[]` claims, keep-outs,
  zones, declared faces, `fixed_poses[]`, and the decap limits it grades at
  error (priced per mm past each limit, `--decap-limit-weight`). A price is no
  hold: a seed can end a little past a limit, which it then names as a WARNING.
  `--repair-decaps` moves each such cap, after the anneal, to the nearest legal
  pose inside its limit, where that makes no other limit worse.
- **The plan, checked first.** Before any seed (once, in the parent of a
  `--seeds` run) the intent goes through `floorplan.plan_check`, what
  `check_floorplan --plan-only` runs: its warnings are printed once, and an
  error -- a plan no placement can satisfy, or a block that resolves to
  nothing -- refuses the run at exit 2 with nothing written (#1468).
- **What stays put.** Parts the board locks (`(locked yes)`) and parts the
  intent seats at a declared pose, written there first. Faces the intent or a
  group's `side` declares are applied first, by the writer's flip.
- **What moves.** Every other part starts at a random place on the board and
  is annealed: 4,000 moves per movable part by default, on a board of any size
  (`--moves` sets the total instead; [what it costs and what more
  brings](../py_placer/placement/README.md#how-many-moves)). A seed named in `--clustered-seeds` starts instead with each
  group's movable parts gathered round one random point of the board, in a
  square of their courtyards' area; one named in `--anchored-seeds` (opt-in)
  gathers them round the point its wiring prefers -- a least-squares solve
  pulling each group toward the fixed parts and groups it is wired to and its
  `near` / `edge` hints, re-weighted and jittered per seed (the `start` key of
  the report says which). A group gets no
  region or shape; its gap tree is a cost term that keeps it in one piece.
  The hints are soft terms; the intent's keep-outs and zones bind every part
  through the anneal's overlap term. Every weight is a flag (`--help`).
- **How much it runs (#1483).** One seed anneals up to three times per pass
  (a restart from a fresh start until one is legal), and the #1300 courtyard
  fallback and the face pass are passes of their own. place_simple prints the
  worst case before it starts ("up to N anneal(s) in all"), an estimate after
  each anneal's first tenth of moves ("estimate: about S s for this anneal"),
  and in its last line the kept run's moves with every anneal counted
  ("N anneal(s), M moves in all, 3 front, 3 face"); the `--json` report
  carries each one (`anneals`: pass, run, moves, seconds) and `moves_total`.
- **A part that draws no courtyard** is seated on an estimated one (#1300,
  `body.estimated_courtyards`): its .Fab body, else its silk, else its pads,
  united with its pads -- what `check_assembly` grades it on -- with no
  library courtyard margin round it, since the board declares none. The
  anneal's overlap, the seat
  gate and the final legality read it wherever they read a courtyard, so a
  legal seed keeps the graded bodies apart; a NOTE names the parts. Two
  declared or locked poses are still judged against each other on what the
  board draws.
- **A part under another part's body (#1443).** Each part's height, and the
  room under each part, are read off its 3D model (one `kicad-cli pcb export
  glb` of the board's footprints, each staged at a position of its own so the
  measurement does not depend on where the parts stand (#1734), cached by
  the footprints' models in `~/.cache/krt_heights`), else off an IPC-7351 name (`CAPC1005X55N` is
  0.55 mm tall). A model the board names but does not have, found by its file
  name in the installed library, is another file with axes of its own: it is
  stood on the part by its pads (`py_router/model_pose.py`), never by the
  rotation the board gives, which would tip it over and read its length as its
  height. A part may stand inside a COVER's occupancy -- a module on
  headers, a shield can, a part whose body stands off the board -- where the
  cover's model is over it at least its height plus 0.5 mm higher (and at
  least 1.5 mm: every lower underside the corpus showed was a model's offset
  or a standoff, not room; a declared `heights[].underside_mm` has no such
  floor), never in a
  courtyard the cover draws and never on the cover's pads; and it may not
  stand under a cover's raised body past that occupancy (a module's overhang)
  where the two models meet, cell by cell -- the human boards tuck a part's
  edge under a raised body with as little as 0.06 mm to spare, never through
  one. A part something reaches from above (a connector, a switch, a test
  point: `part_class` classes it, or its designator says so) never goes
  under, and nothing goes inside its outline (the run names a part whose
  model's room that sets aside), unless the intent declares its
  `heights[].underside_mm`. Only a model's surfaces that
  face the board say how much room is under it, so a model drawn without a
  bottom reads as solid, not hollow. A part whose height is unknown is judged on its occupancy alone, as
  before, and with no kicad-cli every height is unknown. The seat gate, the
  anneal, check_assembly and place_pose read the one measurement
  (`placement.heights`); the run prints which parts have room under them.
  On the human boards, 157 put 2898 parts inside another part's outline and
  KiCad flags 87 of them: the covers draw no courtyard where parts go under.
  A card in a socket or a module on stacking connectors is DECLARED in the
  design brief (`covers[]`, from `cover_facts.py` and the datasheets,
  compiled into the intent; `removable` lets a test point under it): its body
  moves with its connector, a part goes under it only when its height is
  known and fits, and its standoffs are held at their lengths as template
  members (a standoff that cannot move holds the connector instead: each
  seed seats it at a legal turn that puts the standoff there). `heights[]` declares a part's height or underside from its
  datasheet, and a keep-out's `max_height_mm` admits a part of known height
  no taller (`docs/floorplan-intent.md`).
  A run that leaves a part with no legal pose is annealed again from a fresh
  start, up to two more times (the last one shoves its remaining overlaps
  apart where they stand); the run with the fewest illegal parts is kept.
  Each part left illegal is named with the check it fails (`illegal_why`:
  the part it overlaps, the keep-out it is in, how far outside its block's
  zone), and a `{seed}` run WARNs once about a part illegal in every seed
  (`illegal_every_seed` in `judge.json`).
- **Pad copper past a courtyard (#1386, #1588).** Courtyards are graded as
  drawn, as KiCad grades them, so a part whose pads reach past its drawn
  courtyard is seated on that courtyard and a neighbour may stand over such
  a pad; its pads are held out of keep-outs. A part reaching more than 0.3
  mm is named before the anneal as an information NOTE (`pad_overhang` in
  each seed's report and `JSON_SUMMARY`, and in `judge.json`; a `{seed}` run
  prints it once).
- **Deterministic.** The same board, inputs and `--seed` give the same
  placement. Seeds differ more than most input changes, so place several and
  judge them by routing.
- **Several seeds.** An OUT carrying `{seed}` (and `--json` too, when given)
  with no seed named places the default seeds: `--scattered` (default 6)
  started scattered, then `--clustered` (default 6) started clustered, then
  `--anchored` (default 0, opt-in) started anchored, numbered from 0. Over 11
  boards these defaults shipped fewer open nets and vias than 24 scattered
  seeds with 12 judged, in half the time. `--seeds 0-3` (or `0,1,2,3`) places
  the seeds it lists instead, with `--clustered-seeds` and `--anchored-seeds`
  naming their starts; `--seed N` places that one seed. Each seed runs as its
  own `--seed` process, `--jobs` at a time (default one per seed, at most 4),
  its log beside its board as `.log`; it prints one line per seed and exits 2
  if any seed failed, else 4 if any left parts illegal, else 0. One process
  takes about 120 MB.
- **The seeds to judge.** Each seed grades its own floorplan
  (`check_floorplan --intent`, as `board_score --intent` grades it; the
  `floorplan` line of its log and of its report). A run of several seeds then
  names the `--judge` (default 6) legal seeds for a judging route: those
  graded without a floorplan error and buildable (`check_assembly`) first, then
  the fewest such defects, each lot by lowest `final.cost` (`judge_order`,
  #1296). A route cannot clear a
  floorplan error, so such a seed cannot be DONE as placed, and the limit it
  breaks often made it the cheapest. They are printed, a WARNING naming each
  judged seed that carries an error, and written to `judge.json` beside the
  boards (`judge` in judging order, `clean` the judged seeds graded
  buildable and floorplan-clean -- the printed line counts them, of the
  legal seeds, and says when none is, #1824 -- then the `scattered`, `clustered`,
  `anchored` and `illegal` seeds, `floorplan`: each seed's error count,
  `refused`: the declared poses that are not legal, and `oversubscribed`:
  the edges that cannot seat all their declared parts together -- both the
  same in every seed, so they do not keep a seed from the judge, and each
  printed once as a WARNING -- and `links`: each seed's intent links, every
  row with its gap, `max_mm`, `past` and graded `severity`). A link is
  priced, not held, and graded a WARN unless the intent's `severity.link`
  promotes it, so the judge does not rank by it: each link a seed leaves
  past its `max_mm` is named on that seed's line and in one WARNING (the
  seeds past it, the seeds holding it, and whether the first judged seed
  breaks a link another holds, #1632).
  Judging all 12 default seeds instead of the 6 cheapest shipped worse.
- **Output.** The placed board with its siblings, a `JSON_SUMMARY:` line
  (final cost, moves, seed, `start` -- `scattered`, `clustered` or `anchored` -- parts
  moved to a legal pose after the anneal, parts left illegal, seconds) and,
  with `--json`, the full report (adding
  `runs`, the anneals it took; `declared`, the parts set at a declared pose or
  face; `repaired`; `stats`, each move kind's tried and kept counts; the
  groups, the notes, and `unseated`: declared edge parts that found no seat on
  their edge and were placed as any other part, each with what stopped it --
  an overhang reading that never comes down to the band, pads longer than the
  edge, or the conjuncts every tested position failed and the parts in the
  way -- and each also a WARNING line).
- **An edge that cannot hold its declared parts together.** Parts that each
  have a seat may not fit on their edge at once: the seat packs each edge's
  parts, one row per edge and face, as the anneal's row packer would
  (courtyards abutting, each in its own free stretches, at any turn it
  seats at), trying every subset. When they do not all fit, the most that
  fit together keep their seats, the earlier declared in
  `edge_connectors[]` on a tie, and the rest are placed as any other part,
  so the seeds stay legal and are judged. The edge, the parts, each one's
  length along it and where it can stand, and the free span are reported as
  `oversubscribed` (each seed's `JSON_SUMMARY` and report, and
  `judge.json`) and printed once as a WARNING: the intent is the input to
  fix -- another edge for a connector, one declaration fewer, or a wider
  band -- before placing again.

Exit 0 placed; 2 unreadable input, a part in two groups, or a face or pose
the inputs contradict (two declarations disagree, or a KiCad-locked part is
declared on the other face or at another pose), nothing written; 4 placed,
with parts left illegal, a declared pose that is not legal, or an edge that
cannot hold its declared parts (each named on the console). The objective's terms and the anneal's moves are in
`py_placer/placement/README.md` ("The objective").

## Groups Checker (`check_groups.py`)

Checks a groups file against its board before `place_simple.py` places it.
Which parts belong together is a judgement (the `plan-pcb-placement` skill
makes it); this measures the judgement before any part moves.

```bash
python3 -X utf8 py_tools/check_groups.py board.kicad_pcb --groups groups.json
python3 -X utf8 py_tools/check_groups.py board.kicad_pcb --groups groups.json --intent intent.json
python3 -X utf8 py_tools/check_groups.py board.kicad_pcb --groups groups.json --json report.json
```

- **ERROR** (exit 4): a movable part in no group, a part in two groups, a ref
  the board does not have, a group with no part on the board.
- **WARN**: a part with more signal links to another group than to its own
  (rails are left out), and a decap whose IC is in another group while no IC
  of its own group carries its rail -- `place_simple` then leaves it out of
  the decap term, which is right for a load or RC cap and wrong for a real
  decap.
- **Reported**: bridges (two-pad parts linking two groups), the inter-group
  signal-link matrix and the rails.
- **Claims**: the parts `place_simple` seats by a proximity claim -- the
  intent's `proximity[]` rows, and each passive crystal with its load caps at
  its IC's oscillator pins -- and the group each follows its partner into. A
  claimed cap is no decap conflict (`--no-crystals` checks as if no crystal
  claim were written).
- **`--intent`**: the intent `place_simple` will read. Parts it seats at a
  declared pose (`fixed_poses[]`) count as fixed, like locked parts, and its
  claims are followed as above.
- **Templates**: the template candidates the groups name (a group's
  `templates`: a switching stage or an RF front end whose datasheet layout
  the skill copies). With `--intent`, each one's state (templated, skipped
  and why, no row yet), and a WARN for a template member in another group
  than its chip's. As a HINT, each chip the board's pins and nets suggest
  that no group names or records `none`:
  - `emc_roles` reads a switching converter, or a switching-converter
    candidate (a pin-less part an inductor shares a net with; never a part
    it calls a connector), and the hint says which;
  - a pin's net carries an inductor and at most four other parts;
  - a cap sits across two of its pins, one named a bootstrap or flying-cap
    pin;
  - a pin is named as an RF port.

  Hints are for the agent to weigh and never fail the check.

Exit 0 placeable (warnings allowed); 2 unreadable input; 4 errors.

## Pose Setter (`place_pose.py`)

Applies a pose the MODEL chose, and lets the engine grade it, so a rotation or
a lock is a registered lever rather than a hand script around
`placement.writer`.

```bash
python3 py_placer/place_pose.py BOARD OUT set U1 129.9 98.3 --rot 270
python3 py_placer/place_pose.py BOARD OUT set U1 --near 130 98 --rot 270
python3 py_placer/place_pose.py BOARD OUT rotate CON2 180 [--relative]
python3 py_placer/place_pose.py BOARD OUT face U1 W USB1
python3 py_placer/place_pose.py BOARD OUT lock U1 CON1
python3 py_placer/place_pose.py BOARD OUT set U1 129.9 98.3 rotate CON2 180 lock U1
python3 py_placer/place_pose.py BOARD OUT replicate --from CH1 --to CH2 --to CH3 [--anchor REF | --offset DX DY] [--allow-net-mismatch REF.PAD ...] [--only REFS | --skip REFS] [--search MM]
python3 py_placer/place_pose.py BOARD OUT replicate --channel U1,C1,C2 --channel U2,C3,C4   # copies inside one sheet (#1480)
python3 py_placer/place_pose.py BOARD OUT --intent intent.json replicate   # the intent's replicate[]
```

`rotate REF DEG` sets an ABSOLUTE angle and `--relative` adds DEG; both turn
about the footprint ORIGIN, which is pad 1 on a through-hole axial, so a half
turn there swings the body by the pitch. To swap a two-pad part's pads in
place, `set` it at the pose a half turn about the midpoint of its pads gives
(origin `2*M - origin`, rotation + 180). An op that leaves its part where it
was says why (`ops[].unmoved_why`: "already at 180 degrees: `rotate` sets an
ABSOLUTE angle ..."), and the writer counts only changed poses ("Modified 0
footprint positions (1 placement(s) already at that pose, unchanged)",
#1322).

Several verbs in one call describe ONE arrangement: every op is resolved
against the INPUT board and written in a single pass, so no op sees another's
effect, and the arrangement is graded at the exact points given -- so a snap
needs a call with ONE pose op: `--near` beside a second pose op is refused at
exit 2 before anything is graded (issue one `set REF --near X Y` per
call; lock/unlock may ride along), and `--snap` there is skipped and says so.
`set` takes exact coordinates positionally; `--near X Y` is the same
point read as approximate and implies `--snap`, which takes the nearest legal
pose within `--radius` (ranked nearest first by `pose_score`, then RE-GRADED here — the
ranker's legality is an AABB gate and this verb's verdict is exact geometry,
so a candidate is verified, never trusted). `face REF FACE PARTNER` names a
pad row by the face it is on NOW and turns the part until that row points at
the named partner; the rotation is predicted from the rigid body and then
MEASURED on the board actually written, because `escape.face_of` takes an
argmin against a box that is not square and a corner pad can change sides
under a rotation that carries the row.

The verdict is `placement.legality.grade_pad_legality` — the same numbers
`check_assembly` and `render_placement`'s review sheet print, netclass- and
`.kicad_dru`-aware — on the candidate board against the same grade on the
input. A pad pair is priced as `check_drc` grades it, through check_drc's own
resolver (`PairRuleChannels`, #1575): a `.kicad_dru` clearance rule scoped by
net class, item type or net name (`A.NetClass == 'HS' && B.Type == 'Pad'`,
`A.isPlated() && B.Type == 'track'`)
replaces the class value for the pairs it binds, and a diff pair's P against
its N takes a coupled-pair rule or the class's `diff_pair_gap` (KiCad's
"(diff pair)" rule); a requirement above the floor names the rule that set
it (`rule 'pad_escape'`). A request is refused when it makes a category worse:

- the counts (pad conflicts, hole conflicts, pads off-board) **and their
  magnitudes** (`pad_shortfall`, `oob_pad_amount`);
- **pad stacks**: two parts' pad copper overlapping on a shared side, ANY net,
  measured by check_assembly's own `legality.pad_intersection_pairs`
  (`pad_stack_count`, `pad_stack_area` summed over every stacked pad pair, and
  `pad_stack_pairs` as a set, so a new stack is refused when the totals tie).
  The pad-conflict count skips same-net pads, so this is the category that
  catches a part set on another part's same-net pad;
- **pads on another part's footprint graphic copper** (a drawn SOT-89 tab, an
  antenna, its filled interior included): `graphic_pad_conflicts` short of
  clearance on a net the copper is not, `graphic_pad_stack_count` touching on
  any net but a net tie's own, `graphic_pad_shortfall`, and their `_pairs`,
  measured by `check_drc.footprint_graphic_pad_census`;
- **one part's own pads touching on two real nets** (#1306):
  `own_pad_short_count` and `own_pad_short_pairs` (`["U1.1", "U1.2"]`), by
  `check_drc.footprint_own_pad_census`. Every other channel is between two
  parts, so a footprint whose pads the writer left at their old angle read
  clean.

A request is **never refused for damage the board already had**: an absolute
gate is False for a large share of parts on a real board before anything
moves, so it would refuse poses no worse than where the part already sits, and
would make this tool useless on the unplaced pile it exists to arrange. The
summary carries the two facts under different names: `no_worse` is the
verdict the verb acts on, `legal` is whether the board is clean at this pose.
`legal` needs the pad-edge clearance measured exactly, which it is against a
rectangular outline, or one within 0.1 mm of its bbox (measured against the
bbox shrunk by that stray, `pad_edge.outline_inset_mm`); a castellated pad
straddling the outline is exempt there, as it is off the board (#1326).
A snap (`--snap`, or `--near`) is the exception that looks at the part
itself: it also runs when the moved part is in a gating pair at the requested
pose -- a courtyard overlap the project grades as an error, a pad conflict,
one it already had included -- and takes the nearest pose where the part is
in no such pair (`pose_ops.own_pairs`, #1506). Another part's damage never
refuses a candidate. Such an own-pair snap has no `--snap-tries` budget
(#1536): it re-grades every pose within `--radius`, nearest first, until one
clears the part; when none does, it is written as asked, and the note
(`snap_note`) says how many poses it re-graded and what refused them. The text report prints the courtyard error pairs before and after.
`--strict-legal` refuses unless the result is clean; `--force` writes anyway
and records `forced`. A KiCad `(locked yes)` refuses a direct move — name the
ref in `unlock` in the same call if you mean it; `--force` deliberately does
not open that, and the unlock is verified on the staged board before anything
is promoted.

With `--intent PATH` each MOVED part is also graded against that
floorplan intent's zones, by the grade's own `zone_containment` rule. A pose
that leaves a part further outside its block's zone than it was, as an ERROR
finding, refuses at exit 4, and nothing is written; with the rule demoted to
warn the pose is written and the row reported. `JSON_SUMMARY.zone_check` names the block, the
zone and the overrun before and after. The check is relative, like the legality
verdict: a move from the pile toward its zone is never refused for not
arriving. `--force` writes anyway and says so. The intent's `keepouts[]`
(fence keep-outs included) are graded the same way, as check_floorplan's
`keepout` rule measures them: a pose that puts a moved part inside one it was
not in, or deeper inside a rect one, refuses at exit 4
(`intent_keepout_pairs`), a `--near` snap's ranker and re-grade avoid them, and
`JSON_SUMMARY.keepout_check` names the keep-outs graded; with the rule demoted
to warn the moved parts inside one are reported (`inside_after`), not refused. A call that only locks or
unlocks moves nothing and records `zone_check.skipped`. With a plan in hand,
pass it.

`--snap` tries candidates from a ladder of rungs, nearest the aimed point
first, and **every** candidate from any rung is re-graded in this verb's own
currency before it is written:

1. **`ranked`** -- `pose_score.rank_poses`: the poses its gate admits within
   `--radius`, nearest the aimed point first. It judges the part from its pose
   on the INPUT board, the baseline the re-grade compares with, while it
   sweeps around the aimed point.
2. **the lattice** -- every pose on a grid around the aimed point. The
   ranker's gate is absolute, so it can return nothing where the relative
   re-grade would accept many poses; the lattice reaches those.

When the part's INPUT pose is off the board, the ranker's escape branch is
open (its incumbent is the input pose, `QuenchState.incumbent_at`) and admits
poses merely LESS off the board than the input. So the ranking with that
branch closed goes first, as its own rung (`ranked_on_board`, with its own
`--snap-tries`), ahead of `ranked`. A pose only the escape branch admits is
labelled `legal: false, escape: true` wherever it is reported
(`nearest_legal`), and the no-snap suggestion says so in words. A pose on two
rungs is re-graded once, and when `ranked_on_board` answers, a nearer lattice
pose must grade no worse than that answer too, or the lattice would trade it
for pad copper still past the outline. `snap_census` reports the rungs
(`ranked_on_board` is null from an input on the board) and `snapped.rung` says
which answered; the no-snap suggestion takes the same order. Neither the snap
nor the no-snap suggestion ever returns the request itself
(`requested_dropped`). `input_pose_vetoed` is the ranker's verdict on the
part's input pose: when it vetoes even that, its knobs are stricter than the
board, and the refusal says so.
When every candidate fails the re-grade, the refusal says what the census
found instead -- `regrade_refused_by` / `regrade_refused_pairs` per
category, e.g. `hole_conflicts x4 (H1/TP1)` -- plus the `untried` count
(raise `--snap-tries`) and the ranker's nearest pose past the bound
(`nearest_beyond_radius`, raise `--radius`). It never offers back a pose its
own re-grade refused, and never advises `--snap` to a call that snapped:
`nearest_legal` on a snap is the pose it wrote, or null.

`replicate` copies one placed instance of a hierarchical sheet onto
its sibling instances. Parts are matched by the symbol uuid that ends every
footprint's `(path ...)`, the correspondence KiCad's "Repeat Layout" uses.
Each target part takes its source part's rotation and side at the source
position plus one offset. By default each target keeps its anchor in place:
the source part with the most pads, or `--anchor REF` from any named sheet.
`--offset DX DY` gives the offset directly, with one `--to` only. It refuses
at exit 4, writing nothing, unless the instances are interchangeable: the
same parts, the same footprints and pads, and nets that correspond one to
one, with a net on both instances (GND, a rail) mapping to itself. The
pads are judged against the net map under which the most pad pairs agree,
chosen over all of them at once (ties go to the pairings met first), so a
strap names itself rather than the pads wired alike; a pad that
breaks the rule under any map (a shared net renamed, a net against no net)
takes no part in choosing it. The
refusal names the refs and pads and spells, for each pad, the waiver
`--allow-net-mismatch REF.PAD`: one pad per flag, for a pad wired
differently per instance BY DESIGN (glasgow_revC's IO_Buffer address
straps U19.2, U20.6, U21.2). REF on the `--from` sheet waives it in every
target, on a `--to` sheet in that one; `nets_waived` reports each waived pad
and whether it was needed. A copy that does not fit has two answers.
`--only REF[,REF]` / `--skip REF[,REF]` copy part of the channel (a `--from`
ref names that part in every target, a `--to` ref that one part); the rest
stay where they are, need no counterpart and are not checked, but a rail on
a part left out still counts as shared. `--search MM` (pitch
`--search-step`, default 0.5 mm) tries each target's offset on a lattice
within MM of the default, nearest first, and keeps the first one the call
grades no worse; targets are fitted in `--to` order, each judged with the
later targets left out of the grade (they are about to move), every
candidate written and re-graded, a move of a locked part skipped. None
within MM is exit 4, with `replicate.to[].search` saying what was tried
and why each was refused. An unknown or ambiguous sheet (a name such
as `CH1`, or a path or a unique start of one of 4+ characters) exits 2 and
lists the instances.
The copy is graded as one arrangement like any other call, with the same lock
rule; `--snap` does not apply. `summary.replicate` reports the mapping, the
offset and the renamed and shared nets, and each moved member lists its new
conflict pairs and the off-board / edge-band / keep-out findings it newly
carries (`ops[].new_conflicts`), which is the list to `--skip` from. The
same copy can be DECLARED in a floorplan intent (`replicate[]`, `min_reader`
11, see `docs/floorplan-intent.md`): `replicate --intent PATH` with no
`--from`/`--to` applies every declaration as one call, and `check_floorplan`
grades each target's distance from the source arrangement. `place_simple`
does not apply them: arrange and lock the source instance, apply the copies,
lock them, then place the rest. See `py_placer/placement/README.md`.

Knobs come from the board (`list_nets.board_floor_knobs`) unless given
(`--clearance`, `--board-edge-clearance`, and `--track-width` for the `face`
rule's lane price) — a CLI-supplied `--clearance` loosens the verdict on a
tool whose job is to refuse, so it is disclosed on stderr — and the siblings
are carried. The snap sweep's lattice step is `--snap-step` (0.25 mm) and it
re-grades at most `--snap-tries` (6) ranked poses. `--dry-run` grades the
request and prints the summary without writing (OUT is still required; the
summary names it under `would_write`).
The clearance is the one KiCad grades the board at (#1338,
`list_nets.board_grading_clearance`): the Default class floored at Board
Setup `min_clearance`, as check_drc reads it since #1210, source `board
minimum clearance` when the floor binds. check_assembly, check_floorplan,
render_placement, converge and the placers resolve the same value, so a
pose the placer seats is graded at the clearance it was seated at.
The edge clearance is the board's `min_copper_edge_clearance`; when that is
unset (0 or absent) it is the fab edge floor every routing step holds its copper
to there (0.20 mm, `fix_kicad_drc_settings.fab_edge_floor`, source `fab edge
floor (what routing writes)`, #1301), no longer a fixed 0.55 mm. The placed
board and the routed board are therefore graded at the same edge margin. A
declared value, or an explicit `--board-edge-clearance`, under that floor is
raised to it, as routing raises it
(`fix_kicad_drc_settings.effective_board_edge_clearance`): sonde declares
0.01, and every routed copy is graded at 0.20. Its knob keeps its source and
adds `declared` and `raised_to`. A value at or above the floor is read as
given.
That value is each pad's requirement unless a `.kicad_dru` `edge_clearance`
rule binds the pad (#1615): the rule then sets it, in file order, the last
matching rule winning, below the floor too, as KiCad grades it. Edge-launch
connectors depend on this, because their land runs to the edge. The edge seat,
this tool, the floorplan grade and `check_drc --check-pad-edge` all read it
(`design_rules.PadEdgeRules`), and `pad_edge.rules_applied` names the rule and
its pads. A courtyard term (`A.insideCourtyard('J1')`,
`A.intersectsCourtyard('J1')`) is read as J1's own pads, which the row's
`note` says, because placement keeps courtyards apart. `A.Pad_Number` names
pads within a part (#1660): a string, so `'1'` is not `'01'`, compared as
`A.NetName` is (case-insensitive, a `*`/`?` literal on the right a wildcard).
Write it quoted: KiCad refuses `A.Pad_Number == 1` and then enforces no rule of
that file, silently, measured on kicad-cli 10.0.6, so such a rule is listed
with that reason. KiCad tries a failed condition again with the two items
swapped, and here the other item is the Edge.Cuts shape: a rule the shape meets
frees every pad on the board, so `!(A.Pad_Number == '1')` frees pad 1 as well,
and it takes a scope (`A.memberOfFootprint('J1') && ...`, or `A.Pad_Number !=
'1'`, which is false on the shape) to leave pad 1 at the floor. A rule whose condition
is not modelled (a predicate such as `hasComponentClass()`, or a term on `B`, the
edge item, other than `B.Pad_Number`) may bind a pad.
Such a pad fails only short of the lower of its possible requirements, is
listed `unmeasured` between the two, and the rule is listed in
`rules_unmeasured`.
Exit 0 written; 2 the request does not name a thing on this board (a typo you
rewrite); 3 the board carries copper (`--allow-routed` to override); 4 well
formed, and the board said no (a measurement you act on), nothing written —
note that 4 departs from `place_simple`, where it means "written, with parts
left illegal". Every exit the tool itself decides prints one `JSON_SUMMARY:`
line; argparse's own usage errors exit 2 from inside argparse, before there is
a board to summarise. That line caps each per-pad and per-pair list (the
pad-edge findings and unmeasured rows, pad stacks, graphic-copper rows,
`pad_clearance_required`, ...) at 20 entries, with `<list>_count` and
`<list>_truncated` beside a capped one, as board_score does (#1352: a 97-part
pile printed a 291 KB line); the counts and magnitudes the verdict reads are
never cut. `--json PATH` writes the whole summary, and the text report lists 5
pad-edge findings and says how many more. There is no `--allow-unplaced`: this tool has no
unplaced gate, because arranging a pile one decision at a time is what it is
for.

## Assembly Checker (`check_assembly.py`)

Is this placement physically buildable? One verdict, `buildable (blocking 0)`
or `NOT BUILDABLE`, from the body-overlap channel (cross-footprint pad
intersections, fab and courtyard pairs with their waiver labels) and the pad,
hole and off-board legality echo.

```bash
python3 -X utf8 py_tools/check_assembly.py placed.kicad_pcb
python3 -X utf8 py_tools/check_assembly.py placed.kicad_pcb --baseline start.kicad_pcb --json grade.json
```

Read `buildable`. It needs no intent. `--baseline` compares with the board the
placement started from: it reports the advisory pairs that are NEW, and arms
the gates that only make sense for parts that moved -- a courtyard
interpenetration past the area and depth floors, a test point left under
another part's body, a pad on another part's footprint graphic copper.
Without a baseline those are report-only, because healthy human boards ship
such pairs by design. Always gating: pad copper off the outline, a pad
intersection between parts, copper landing on a KiCad-locked part, a stack of
parts at one origin, a containment, a part whose own 3D model is at board
depth inside the outline (#1603, below), and (when `--intent` declares
`assembly.body_edge_mm`) a body inside the body-to-edge band. `--intent` also
reads `overlap_waivers` and a `mating:<ref>` keep-out, and each
`fixed_poses[].accept_courtyard_overlap` pair (#1298): that pair's courtyard
overlap is waived whatever the parts' lock and listed under `COURTYARD
ACCEPTED BY A DECLARED POSE` (JSON `courtyard_fixed_pose_waived`), while a
drawn-body containment, pads and holes keep their gates. `check_floorplan
--emit-intent` writes those pairs, with a WARNING, for declared poses that
overlap each other. Without `--intent` none of this is read, and a NOT BUILDABLE
with a gating pair a waiver could excuse says so in a `NOTE: no --intent` line
after the verdict, naming the pairs (JSON `waiver_candidates`, null with
`--intent`; #1665). Courtyards are graded
at the project's own `courtyards_overlap` severity unless
`--ignore-project-severity`. A part standing under another's body with room
to spare (#1443, the placer's notes above) is labelled `height_clear` on
every channel and never gates; one under a raised body too low for it is a
`height` pair, which gates like a courtyard pair (JSON `heights`,
`height_clear`, `height_pairs`).

**A body through the board (#1603).** The same export says where a part's
model is at board depth: strictly between the board's two faces (0.2 mm in
from each, `heights.DEPTH_FACE_MM`), read as the model's surfaces in that
slab and its cross-section half way through the board. A right-angle or
edge-mount jack whose board slides into its slot is seated past the edge by
the slot's depth; placed wholly on the board, its housing is in the
laminate. Such a part is NOT BUILDABLE, absolutely and lock or not, when the
part of that body inside the outline is at least `DEPTH_MIN_MM2` (4 mm^2) in
area OR, more than `DEPTH_EDGE_TOL_MM` (0.1 mm) inside, at least
`DEPTH_MIN_SPAN_MM` (3 mm) long -- the longest side of its box in the part's
own frame (#1635): by area alone, the stock edge-mount SMA jack 0.7 mm in read
2.0 mm^2 and passed (`BODY THROUGH THE BOARD`, JSON `body_in_board_count`,
`body_in_board` rows with `area_mm2`, `span_mm`, `inside_mm`, `box` and
`gates`; a row under the gate prints what it measured). The depth reads the
body, not the 0.25 mm cell it enters, so one real depth has one verdict
wherever its face falls on the grid (#1659), and the tolerance is there
because KiCad grades edge clearance to the outline's DRAWN line: a pad ending on
a centre line drawn 0.1 mm wide overlaps it by 0.05 mm, so a land whose pads end
level with the part's board slot has to stand that far in. `inside_mm` is how
far the deepest point of that body lies inside the outline: the distance to the
NEAREST outline, not the overhang that would clear it, so a gating row's
`clearing_overhang_mm` ({the part's mating face: mm}, every side where no face
reads, null when it has no reading) and the line printed under it give the
`overhang_mm.min` that does (#1662, `floorplan.body_clearing_overhang`). What lies on the
part's own pads and drilled holes is left out (a header's pins in their
holes), a cutout is not the board (a mid-mount part over its slot reads
nothing), and a body that starts on the edge reads nothing. A board whose
models were not read (no kicad-cli, an export whose frame is a guess, as on
a board with one resolved model) reports `body_in_board_count` null with
`body_in_board_unmeasured`, and does not gate. Measured on the 22 tracked
boards: the only bodies inside an outline are SOT models drawn 1.0-1.45 mm
low, at most 0.94 mm^2 (esp_prog Q1/Q2, glasgow_revC U7) and 2.5 mm long,
listed and not gating. A micro-B receptacle's front lip at board depth
(5.25 x 0.5 mm, past the edge as drawn) gates once it is inside the outline,
so `--emit-intent` gives such a receptacle a band floor too.

Exit 0 buildable; 2 usage or load error; 4 not buildable.

## Board Brief (`board_brief.py`)

Everything a placement author needs to read about a board, in one document:
whether it is a pile, its copper and poured nets, escape-lane deficits and
who causes them, block displacement, net affinity, part classes, groups, lock
advice and the design brief and `mechanical.json` it found beside the board.
It assembles; every number comes from the function that owns it, and
`sources` names that function per section. A section that cannot run says why
under `skipped`.

```bash
python3 -X utf8 py_tools/board_brief.py board.kicad_pcb --json brief.json
python3 -X utf8 py_tools/board_brief.py board.kicad_pcb --fit 15.5x15.5   # where a part this size fits (tried every --fit-step, 2 mm)
```

Read `pile`, `has_copper` and `poured_nets` on the `JSON_SUMMARY` line first.
`--requirements TEXT` (or `--requirements-file`) carries the constraints the
board cannot state (an enclosure, connector edges) verbatim; the design brief
(`--brief`, else the sibling `<board>.design-brief.json`; `--no-brief` to skip
it) is the structured channel for them, and `mechanical.json` beside the board
is read the same way (`--mechanical`, `--no-mechanical`). `--render-json PATH`
folds in a `render_placement --json-out` document.

Exit 0 written; 2 usage or load error; 3 no board outline (nothing to place
against).

## Board Context Sheet (`board_context.py`)

A per-part sheet a model can reason from: each part's value, package and body
size, each pad with its net and pin function, which board face its partners
are on, what each cap decouples, and the pin-order pairs marked `CROSSED`
(a pair whose order crosses costs a via per net at every rotation). A pair
composed through per-leg series parts (AC caps, USB series resistors) carries
`series_pose` per junction -- the two parts' faces, the angle between their
pad axes, how far one stands ahead of the other along the pair, their gap --
and the sheet names a junction whose two parts do not sit as a matched pair
(#1820, `placement/pair_series.py`, limits read off 544 human junctions).

```bash
python3 -X utf8 py_tools/board_context.py board.kicad_pcb --md
python3 -X utf8 py_tools/board_context.py board.kicad_pcb --json -o context.json
```

The JSON adds `emc_roles`: each converter, crystal, oscillator and ESD array
its pin functions name, every leg measured pad edge to pad edge, a ready
`proximity` row with `max_mm` left null for the user to fill, a `role:
unknown` record with a `candidate` and a `why` for a part that looks like one
but whose pins cannot say which pin is which (a pin-less converter or
crystal, or an ESD array read off its nets: a pad on ground, its lines on
one receptacle, its other pads supplies or the lines' flow-through side;
such a record proposes no row, and a small chip on a bus that receptacle
carries can look the same, so its datasheet decides), and
`emc_roles.keep_away`, a proposed keep-away rule per clock with a `brief_row`
to paste into the design brief. Every derived fact carries its source, and
"unknown" is printed apart from "not looked at". `--panels DIR` writes one
cropped PNG per part. Markdown to stdout is the default (`--md`); `--json`
prints the JSON instead, and `-o FILE` writes either to a file. The design
brief is read as `board_brief.py` reads it (`--brief`, `--no-brief`).

**The schematic.** The sheet reads the project's root schematic beside the
board (`<board>.kicad_sch`, else the one `.kicad_pro`'s; `--schematic PATH`
names another, `--no-schematic` reads none) and its whole sheet tree
(KiCad 6+ `.kicad_sch`; a KiCad 5 `.sch` is reported, not read). Each
footprint is matched to its symbol by the uuids of its `(path ...)`, so a
part matches whatever its reference. The `## Schematic` section prints, per
sheet, its **blocks** -- the parts drawn together (average linkage on the gap
between their symbols' drawn boxes, cut at 25.4 mm) -- with the short notes
drawn beside each ("RTC Clock Crystal"), the parts drawn on their own, and
the designer's **layout notes** ("C11 close to pin45", "Place R4/R5 close to
RP2040"): each split into clauses, with a candidate `proximity` row
(`max_mm` null) for every clause whose two parts the note names. Each row is
checked against the netlist, and one whose part is not on the named pin's net
(a note left behind by a renumbering) is printed as STALE with the parts that
are. Each part's
entry gives its sheet and block (`parts[].schematic` in the JSON). A sheet
file that cannot be found, and a board part on no symbol, are named. On 239
corpus boards against where their designers put the parts, how close two
parts are drawn predicted how close they sit (median AUC 0.76) better than the
netlist did (0.60), and a drawn block sat 0.20 as wide as random parts of its
size, against 0.45 for netlist clusters of the same count. The plugin's
Placement tab stages the tree beside its `input.kicad_pcb`.

Exit 0 written; 2 an unreadable design brief.

## Rule-Area Writer (`add_rule_area.py`)

Writes a copper keep-out rule area -- `(zone ... (keepout ...))` -- onto a board.
A module's PCB antenna needs one on every layer; the router stamps
a rule area (`obstacle_map.add_rule_area_keepout_obstacles`), placement grades
it, and `check_drc.py` reports copper inside it as a `keepout` violation
(check 19; kicad-cli 10.0.0 reported no `items_not_allowed` for one when we
measured it, while 10.0.3 and 10.0.7 report one per track inside, #1591).

```bash
python3 py_router/add_rule_area.py in.kicad_pcb out.kicad_pcb \
    --name ANT_KEEPOUT --ref U1 --rect -9 -18 9 -12
```

The area is `--rect X0 Y0 X1 Y1` or `--polygon X,Y X,Y X,Y ...` in board mm,
or, with `--ref`, in that footprint's local frame as the file stores it -- the
frame its pads' `(at)` positions are written in, already mirrored for a part on
the back -- so re-running after the part moves puts the area where the part
now is. It goes on every copper layer unless `--layers` names some, and
forbids `tracks vias copperpour` unless `--forbid` lists others (pads and
footprints stay allowed by default). A board-level rule area of the same
`--name` is replaced, so the command is idempotent; the output gets the
input's siblings. Exit 0 written, 2 for a usage error, a `--ref` the board
does not have, or a layer it does not have.

**Mounting holes (#1442).** `--mounting-holes` (with `--name` as a prefix and an
optional `--ring MM`) writes one area per mounting hole instead of a shape: its
screw-head ring, 0.4 x the drill past the hole's edge (about an ISO 7380 head,
for every metric size), named `<name>_<ref>` and forbidding `tracks vias`. A
mounting hole is a footprint that is ONE round hole: at most 9 pads, the widest
a round drill of 2.0 mm or wider, every other pad that hole drawn again (front
and back pads) or a small plated stitching via inside its pad (KiCad's
`_Pad_Via`), none on a signal net (a milled slot, or a part of several holes
such as a keyboard stabilizer, is not one). A hole drawn with the outline -- an
Edge.Cuts circle of 2.0 to 7.0 mm that is not the board's own outline -- is one
too, named `CUT1`, `CUT2` ... in file order (#1502). A wider Edge.Cuts circle
is a window (a lens, a tube, a cable cut-out), not a screw hole: it is no
mounting hole and gets no ring (#1648). 7.0 mm is ISO 273's coarse-series
clearance hole for M6, the widest clearance any series gives the screws the
ring is derived for (`mounting_holes.EDGE_CUT_MAX_SCREW_DIAMETER`); a footprint
hole has no such limit. `--skip HOLE ...` leaves the named holes, by the
names the run prints, without a ring: a hole that takes no screw, such as an
alignment or test-fixture hole; a name that is not one of the board's mounting
holes is exit 2, nothing written. A hole whose pad carries a net (a
ground ring) gets no area, since its own copper has to reach it; an
`unconnected-*` pin net is not such a net. The router and the plane
steps honour the areas like any other; [`check_mounting_holes.py`](#mounting-hole-copper-check_mounting_holespy)
grades the result.

**Cover hole sites (#1636).** With `--intent <intent.json>`, `--mounting-holes`
also rings each site a floorplan intent's `covers[].holes[]` declare -- where a
module covering a connector is screwed down -- at the same screw-head ring
(`--ring` applies), centred where check_assembly's `mountable` grades the site,
its connector at its pose on this board, named `<name>_<connector>_H<n>`.
Nothing else keeps copper off such a site before routing, so a track through
it turned a cover from mountable to not after the route. A site where the
board's own mounting hole is fitted is left to that hole; a cover row whose
connector the board lacks, or has on the other face, writes nothing.
`--intent` without `--mounting-holes`, or an intent that cannot be loaded,
exits 2.

## Mounting-Hole Copper (`check_mounting_holes.py`)

KiCad checks a mounting hole against the ordinary hole clearance only; the
screw head, washer or standoff on it is not in the board file, so a track laid
up to the hole passes every DRC. This reports each mounting hole's other-net
tracks and vias inside the screw-head ring (0.4 x the drill past the edge, or
`--ring MM`); copper of the hole's own net is not reported.

```bash
python3 py_tools/check_mounting_holes.py board.kicad_pcb [--ring MM]
```

Exit 0 when every ring is clear, 1 when any holds another net's copper.
Declare the ring before routing with `add_rule_area.py --mounting-holes`.

## Connectivity Checker (`check_connected.py`)

Verifies that all nets are fully connected after routing. Detects two types of issues:

1. **Unrouted nets** - Nets with pads but no tracks (routing was never attempted or failed)
2. **Broken routes** - Nets with tracks, vias or a pour that don't connect all pads (incomplete routing, a pour in separate islands)

Unrouted detection is based on whether a net is actually covered by a copper
zone, not a hard-coded name list — a power net (GND, +3V3, …) with no plane on
this board *is* reported as unrouted. Same-net pads whose copper overlaps (e.g.
a castellated module's co-located through-hole + SMD pad pair) count as
connected even with no track between them, and so do same-number pads of a
footprint that declares them jumpered (`duplicate_pad_numbers_are_jumpers yes`,
or a `jumper_pad_groups` group). An auto-named `unconnected-*` net with two or
more pads on ONE footprint (a connector's shield or mounting tabs, a reversible
footprint's doubled pins) is an open net like any other, as KiCad's DRC counts
it (#1405), and route.py's wildcard routes it after the named nets. One whose
pads lie on several footprints (separate no-connect pins under one auto-name)
is skipped and listed, as a single-pad one is; `--nets` naming it still checks it.

### Usage

```bash
python3 py_router/check_connected.py output.kicad_pcb [OPTIONS]

Options:
  --nets, -n PATTERN [...]  Only check nets matching these fnmatch patterns
  --component, -C REF  Check all nets connected to a component (e.g., U1)
  --tolerance, -t FLOAT  Connection tolerance in mm (default: 0.02)
  --verbose, -v        Show detailed break location info
  --quiet, -q          Only print summary line unless issues found
  --routed-only, -r    Only check routed nets (skip unrouted net detection)
```

**KiCad refill cross-check.** On a board with zones, the verdict on
zone-covered nets is also checked against the links missing on KiCad's own
fill (the same oracle as
[`kicad_unconnected.py`](#kicad-unconnected-count-kicad_unconnectedpy)): a
net KiCad sees connected is reclassified CONNECTED (a fill-model artifact),
and a net only KiCad sees unconnected is added as an issue, its stranded
pads listed under `Disconnected pads` from KiCad's own fill (one pcbnew
refill: a KiCad link names a zone island by the zone's first corner, so the
link alone names no pad). On a zone-backed net both grades list, the
`Disconnected components` count is KiCad's (links + 1) when that is larger
than the copper grade's pads-only count, which is kept as `pad_components`
(#1811): KiCad links every copper cluster, a fill island holding only a via
included, so joining an open pad never raises the count. "Agrees" means in
number as well as in name. One status line
always says whether the cross-check ran, agreed, changed something, or could
not run (no `kicad-cli`, a DRC timeout), so a silent clean pass is never
ambiguous. `KICAD_NO_GRADE_RECONCILE=1` disables it.

**A pour the check cannot model joins nothing.** What a pour joins is read off a
model of its fill, whatever the size of the board (#2290). Should the model of one
fail (the memory, an outline it cannot take), the pads that hang on that pour alone
are listed as `NOT JUDGED`, with the reason, and the net is an issue; where the
cross-check runs, KiCad's answer replaces it.

Exit 0 when every checked net is connected, 1 when any issue is found, 2 when
`--nets` / `--component` matched no net at all (nothing was graded).

### Examples

```bash
# Check all nets (detects both unrouted and broken routes)
python3 py_router/check_connected.py routed.kicad_pcb

# Check specific nets
python3 py_router/check_connected.py routed.kicad_pcb --nets "*lvds*"

# Check all nets on a component
python3 py_router/check_connected.py routed.kicad_pcb --component U102

# Check specific patterns on a component
python3 py_router/check_connected.py routed.kicad_pcb --component U1 --nets "*DATA*"

# Only check connectivity of routed nets (skip unrouted detection)
python3 py_router/check_connected.py routed.kicad_pcb --routed-only

# Verbose output with break locations
python3 py_router/check_connected.py routed.kicad_pcb --verbose
```

### Output

```
Loading routed.kicad_pcb...
Checking 64 routed nets
  KiCad refill cross-check: ran, 0 KiCad link(s), agrees with copper grading

============================================================
ALL NETS FULLY CONNECTED!
============================================================
```

If issues are found:

```
============================================================
FOUND 3 ISSUES:

  Unrouted nets (2):
    /PROG- (2 pads)
    /PC-A3 (3 pads)

  Connectivity issues (1):

  Net-(U2A-DATA_5) (net 42):
    Segments: 12, Vias: 2, Pads: 3
    Disconnected components: 2
    Disconnected pads:
      (25.10, 30.40) on F.Cu [U2A]
============================================================
```

## KiCad's Check, Our Own (`board_check.py`)

What `kicad-cli pcb drc` says of a board, worked out by our own compiled check:

```bash
python3 py_router/board_check.py board.kicad_pcb [--json-out report.json]
python3 py_router/board_check.py routed.kicad_pcb --given board.kicad_pcb
```

It has the pours filled anew (by KiCad, as `--refill-zones` does, and by our own fill where there is
no KiCad), reads the project and the `.kicad_dru` beside the board, or beside the one `--given` names, and prints how many findings of
each kind there are. `--json-out` writes the report in KiCad's form: the same kinds, severities,
words and uuids, all of them (KiCad stops counting a kind at 199 or 499). Exits 1 where there is an
error or an unconnected item.

From Python, `board_check.board_check(path, project_from=None, refill=True, fills=None)` gives the
report as a dict: without `refill` the pours are judged as the file has them, or as `fills` says.
`board_check.links(path, project_from=None)` gives the missing links alone, `(net, end, end)`, an end
being `(x, y, its layer or None, 'pad' / 'via' / 'track' / 'zone')`; it is what the route step's last
recheck, `check_connected.py`, the repair of cut pours and the Autorouter's last line ask.

How KiCad measures each thing was learnt by measuring its answers (10.0.6). On 601 boards routed by
the chain, with the pours as KiCad filled them, one finding in a thousand differs, and those were
traced: KiCad's own order of search, a pour it takes for near that is not, a text. With our own fill
as well one in a hundred does, most of them a pour that lies a few thousandths of a millimetre nearer
to something than KiCad's. What it does not look for stands in the report
(`ignored_checks`): drawings and texts, silkscreen, courtyards, the library and the schematic, and
of the copper `connection_width`, `copper_sliver` and `creepage`. An outline whose lines cross is
not named either.

Three more lists are in the report: `ours`, what is wrong and KiCad does not say (two nets in one
another where the clearance asked for is 0; each row marked, none of them in `violations`);
`unread_rules`, rules that ask for something the check does not know; and `refused_rules`, why KiCad
loads none of the rules file's rules -- one constraint it does not know is enough, and it says
nothing of it -- in which case none of them holds here either.

## KiCad Unconnected Count (`kicad_unconnected.py`)

How many links KiCad's check finds missing on a board, its pours filled by KiCad first: the
cross-check for `check_connected.py`, whose fill model can credit
a plane connection through a pour island KiCad's fill never actually joins.
Report both numbers; a gap between them is a grader-parity bug or a real
plane gap, never noise. The links are those of [our own check](#kicads-check-our-own-board_checkpy)
on KiCad's fill.

```bash
python3 py_tools/kicad_unconnected.py routed.kicad_pcb [--items] [--pairs-json pairs.json]
```

It prints `KICAD_UNCONNECTED: <n>`, or `KICAD_UNCONNECTED: ERR <why>` where no
KiCad fills the pours (no oracle, never 0). `--items` prints each link, and
`--pairs-json` writes them (net and both ends with x/y/layer/kind) as a work
list. Exit 0 clean, 4 links remain, 3 nobody filled the pours (no pairs file
is written then).

## Board Score (`board_score.py`)

One authoritative score for a board, so a loop can tell better from worse:
`(blocking, quality)`, compared lexicographically, never as a weighted sum.

```
blocking = unrouted + broken + drc + undersized + floorplan + assembly
           + impedance + length + net_widths + diff_pairs
quality  = (vias, copper_mm, segments)     # compared only once blocking == 0
```

Between two boards of equal `blocking` above 0, compare `joins_needed`
before `quality`: the joins the open nets still need, an unrouted net of N
pads needing N - 1 (`components.unrouted.pads` has each count) and a broken
one its components - 1. `unrouted` counts nets, so a board missing a 17-pad
rail and a board missing one 2-pad net both score 1, and the rail-less one
has fewer vias and less copper because the rail is missing (#1340).

It reimplements no checking: every component runs the real CLI
(`check_connected.py`, `check_drc.py`, `check_assembly.py`,
`check_floorplan.py`, ...), so the score equals what those report. A
component that was asked for and could not run makes `blocking` null, not 0,
and every component carries `ran` and a `reason`; the ones not asked for are
listed as `ungraded`.

```bash
python3 -X utf8 py_tools/board_score.py routed.kicad_pcb --json score.json
python3 -X utf8 py_tools/board_score.py routed.kicad_pcb --baseline start.kicad_pcb \
    --intent intent.json --impedance-nets "/USB_*" --length-groups groups.json
```

- `--clearance` — leave it out: `check_drc` then grades at the board's own
  project floor.
- `--baseline BOARD` — the unrouted input: vias it already had in a paste
  opening are accepted as inherited, and `check_assembly` gates a courtyard
  pair a moved part entered.
- `--intent`, `--impedance-nets GLOB ...`, `--length-groups JSON`,
  `--net-min-widths JSON` — enable the floorplan, impedance, length and
  per-net width components (a path that is not a file leaves its component
  ungraded). `--impedance-nets` takes one pattern per argument, or a
  comma-joined list (`"A, B"` is A and B); a space inside an argument is part
  of the pattern. Each pattern is accounted on its own: one naming no net of
  the board makes impedance unknown and is named (`patterns_matching_no_net`
  and an `IMPEDANCE PATTERNS` line), and when no named net has track copper
  yet impedance is ungraded rather than unknown, so an unrouted board still
  has a `blocking` number. With `--impedance-nets` the score also carries
  `advisory.return_vias`: the named nets' signal vias with no ground return
  via within 2.0 mm (`check_return_vias.py`), never in `blocking`.
- `--min-track-width` / `--min-via-diameter` / `--min-via-drill` /
  `--size-margin` — the board's spec size floors, when tighter than the fab's.
- `--label` — free text carried into the JSON.

Stdout carries a `SCORE_JSON=` line (each assembly list capped at 20 entries,
with `<list>_count` / `<list>_truncated`), a `BLOCKING=` summary and
disclosure lines (`ADVISORY`, `UNGRADED`, ...); `--json` writes everything.
DRC pairs that exist only because a `.kicad_dru` track rule raised the pair
clearance, and vias in paste openings without `--baseline`, are advisory and
outside `blocking`. Exit 0 graded with blocking 0; 4 graded with blockers;
3 board state (missing or unreadable board); 2 bad arguments; 1 crash.

## Completion Check (`check_complete.py`)

Is this board DONE? `board_score` is the authority on `blocking`, but read
alone it says "done" too easily: it exits 0 with components ungraded, its
size check runs at the fab floor unless given the spec, and it has no
component for orphan stubs, weird copper or pad overlaps. This repo-root tool
wraps it, adds those instruments (`check_orphan_stubs.py` per copper layer,
`check_weird.py`, `check_pads.py --cross-footprint`, and with
`--authored-from` `check_orthonormal.py` for tracks the run laid at an odd
angle), and checks the fab floors the board grades itself against.

```bash
python3 -X utf8 check_complete.py routed.kicad_pcb --authored-from original.kicad_pcb \
    [--baseline start.kicad_pcb] [--intent intent.json] [--json done.json]
```

Three verdicts: **DONE** (every component that could be graded is graded and
clean; exit 0), **INCOMPLETE** (a component ran and could not answer, or an
added instrument found something; exit 4) and **UNSOUND** (the board grades
clean only against floors a DRC writeback lowered; exit 5). Ungraded
components do not block DONE but are named in the verdict line -- except a
`.kicad_dru` rule `check_drc` cannot model, which makes the verdict
INCOMPLETE: every rule `check_drc` names `NOT GRADED (<kind>)` (size,
clearance, disallow, via_count, length, skew, diff_pair_uncoupled, and the
kinds it has no pass for: assertion, courtyard_clearance of min above 0,
creepage, physical_clearance, physical_hole_clearance, track_segment_length, and a
hole_clearance rule whose condition it cannot read; #1390, #1490, #1813),
which `board_score` lists in
`undersized.ungraded_rules` or
`drc.ungraded_rules` (with `drc.ungraded_rule_kinds`). `--kicad-rules` (#1810,
off by default) has KiCad's own DRC grade those rules: one `kicad-cli pcb drc`
of a staged copy, on the fill as shipped, whose error-severity violations are
counted per rule KiCad names in them (`(rule 'NAME'`, or bare in a diff-pair
gap or uncoupled-length row, as KiCad prints those, #1901). A violation type
such a rule reports under that the project's `rule_severities` set to `ignore`
gets no row from KiCad at all, so the staged copy's project sets it to `error`
(`kicad_rules.unignored_types`, and the rule's `why` says so, #1901); a type
at `warning` is left alone, and its rows count 0. A rule with none is disclosed (`judged
by KiCad <version>`) and stops blocking; one with N blocks, named with its
count; one KiCad's report cannot be attributed to stays as before, saying why
(no kicad-cli, a timeout, a rules file KiCad does not load (#1690), a rule
name the file declares twice or one containing a quote, or a violation type
the rule reports under that kicad-cli cut short: it lists 199 rows of a type,
499 of `clearance`, and a type the rule's constraint cannot report under
holds nothing (#1865)). Whether KiCad loaded the file is asked of KiCad:
the staged copy's rules file gets one probe rule that KiCad reports once, at
warning severity, and a report with no row naming it or any rule of the file
is a file KiCad dropped, whatever the reason. A board with no footprint of a
reference of its own for the probe to name is asked on a stub board instead,
the load check check_drc and the routing steps read (#1852, "A rule file KiCad
refuses" in `docs/configuration.md`), and its own report then carries no probe.
The refusal model (#1690) only adds its reason when it knows one, and
stands in for KiCad's answer only when kicad-cli cannot be asked. The per-rule results are the
document's `kicad_rules`, `measured_by: kicad-cli`. With the flag the verdict
depends on the installed KiCad. A component the BOARD declares and nothing grades (a project
diff-pair net class with no `.kicad_dru` skew / `diff_pair_uncoupled` rule
that binds it) is named apart, `DISCLOSED, not counted`. Net impedance
declarations recorded by `route.py --impedance` and the power widths route.py
was asked for are measured without a flag and reported by `board_score`
(`impedance.declared_failing`, `impedance.declared_ohms_off_target`,
`net_widths.requested_under`), not graded.
`--authored-from` is the board the chain started from (its project carries
the floors this one should still respect); without it the floors are read
against the project's recorded `fab_floor_origin` (what the board declared
before the first routing step lowered anything) and copper below them is
DISCLOSED in the reason, not graded, and `fab_floors` is named unexamined
when the project records none. A relaxed size floor names its smallest
object and carries a count (`violations`: the tracks, vias or holes below the
authored value; `reference_violations` on the reference). With
`--authored-from` each object is held to the floor that binds IT in the
authored project (#1627): the Board Setup minimum, unless a rule of the
authored `.kicad_dru` sets its minimum (resolved as `check_drc` resolves a
size floor; the graded board's own `.kicad_dru` is not read, so a rule a chain
added cannot excuse its copper). Copper below Board Setup that such a rule
allows is not counted; it is listed under `measured_kept` with
`held_by_rule` and the rule names. The
copper-to-hole floor is graded by `kicad-cli` on the fill as shipped, and the
reference excuses only the kinds of pair it also breaks, at least as badly.
`--baseline` is handed to
`board_score`. It takes `board_score`'s spec flags (`--clearance`, `--intent`,
`--impedance-nets`, `--length-groups`, `--net-min-widths`, the size floors),
`--kicad-rules`, `--skip-slow` (only `board_score`, not the added instruments) and `--timeout S`
per instrument (default 3600). Exit 2 usage, 3 board state.

## Route Review (`route_review.py`)

What to move after a route. It reads one routed board and lists what a
placement pass that moves parts and routes again needs:

- **open nets**, each with the parts holding its loose pads (the
  connectivity checker's verdict). A net a pour serves is marked `poured`,
  since the fill rather than the placement decides it;
- **costly signal nets**, ranked by vias and by detour: routed length over the
  length of the minimum spanning tree of the net's pads. Rails and poured
  nets are left out;
- **congested areas**: the board on a grid (`--cell`, 2 mm). A cell's
  occupancy is its track length times the routing pitch (track width plus
  clearance), plus its vias' footprint on every layer they cross, over its
  area on the layers that carry signal copper. Cells at `--hot` (0.5) or more are
  joined into areas, each listed with its parts and the nets through it;
- **turned parts**: two-pad parts whose two nets would both be shorter with
  the part turned 180°;
- **vias in pads**: via counts and pad names by net. As in the fab notes,
  a via counts when its barrel overlaps an SMD pad on the same net;
- **differential pairs**: routed pairs, least coupled first. The percentage
  is the coupled length divided by the longer track length. The review uses
  the `diff_pair_gap` maximum or, if unset, 1.5 times the nominal gap.
  Each row shows P/N via counts and skew (`-` if either net is open).
  With a stackup, it also shows modeled differential impedance per layer.

```bash
python3 -X utf8 py_tools/route_review.py routed.kicad_pcb
python3 -X utf8 py_tools/route_review.py routed.kicad_pcb --top 12 --json review.json
```

What to do about each finding is in
`.claude/skills/plan-pcb-placement/references/placement-lessons.md`. The
`/plan-pcb-placement` skill (`.claude/skills/plan-pcb-placement/SKILL.md`,
§3.7) runs it in `place` mode on the kept seed's fast route
(`route.py --quick 2`) and turns the two-pad parts it lists;
`render_nets.py` draws a finding's nets beside another routed board's.
Exit 0 reviewed (findings or not), 2 unreadable input.

## Seed Judge Score (`quick_score.py`)

Scores a board a `route.py --quick 2` chain routed, the judging route the
placement skill gives each seed. `blocking` is the board's own connectivity,
graded as `board_score` grades a full route (`check_connected`: unrouted nets
plus the joins each broken net still needs), over the nets without a zone.
Level 2 skips the plane finalize, which taps a poured net's pads into its
pour, so those nets' open pads are listed apart as `poured` and not counted.
The board is graded rather than the route step's tally because each route
step of a chain tallies only its own `--nets`: a recorded one-net retry at the
end reports `already_connected` and nothing about the rest of the board.
`quality` (vias, copper_mm, segments) is `board_score`'s own count of the
board. With `--intent` it grades the floorplan as `board_score --intent`
does (check_floorplan's errors, `blocking_by.floorplan`, summed into
`blocking`): a route cannot clear a floorplan error, so the judge ranks by
it first (`judge_key`: floorplan errors, then blocking, then `joins_needed`
-- board_score's own count of the joins the open nets still need, #1340 --
then vias, copper, segments; #1296). With `--baseline BOARD` (the board the
seed was placed from) it grades the assembly as `board_score --baseline`
does (check_assembly's count, `blocking_by.assembly`, summed into
`blocking`), and `judge_key` ranks it with the floorplan errors: no route
makes a NOT BUILDABLE placement buildable. It leaves DRC out: level 2 skips
the passes that fix grazes, so DRC on its board measures the polish it
skipped, not the placement. The JSON has `board_score`'s keys, so the GUI's candidates
table reads either, and it lists what it leaves out in `ungraded`, by
`board_score`'s component names (`components[k].reason` says why): a converge
ledger compares two rows' graded sets before their `blocking`, so a quick row
followed by a full one reads as incommensurable, not as a full row that
graded fewer components (#1323).

With `--json`, the report also includes `judge_key`, the same sort key used
by `judge_seeds.py`. Compare the entries in order, with lower values first:
floorplan errors plus assembly findings, blocking, joins needed, vias,
copper length in millimetres, and segments. A `null` entry sorts after
every number in that position. Compare candidates scored with the same
inputs and coverage.

```bash
python3 -X utf8 py_tools/quick_score.py s0_fast.kicad_pcb --intent intent.json --baseline pile.kicad_pcb --json s0_fast.score.json
```

Exit 0 when no net blocks, 4 when some do, 2 when check_connected gave no
summary.
Never grade a board to ship with it: route that one in full and run
`board_score`.

## Seed Judge Runner (`judge_seeds.py`)

Runs the placement skill's judging step over the seeds `place_simple` names
in `judge.json`: each seed routed by the SAME chain, its last board copied
out and scored, so the seeds compare (#1327). The chain is a text file, one
command per line (a trailing `\` continues it, `#` comments), each naming its
boards by placeholder: `{in}` the board the step reads (the seed's placement
for the first step, then the board the last step wrote), `{out}` the board it
writes (`s<S>_route/<N>_<script>.kicad_pcb`; a step without one writes no
board), `{dir}` the seed's route folder, `{seed}`, and `{run}` the folder
`judge.json` is in.

```text
python3 -X utf8 py_router/route_planes.py {in} {out} --nets GND --plane-layers B.Cu
python3 -X utf8 py_router/qfn_fanout.py {in} --output {out} --component U2 --nets '*' '!GND'
python3 -X utf8 py_placer/place_fanout_clearance.py {in} {out} --clearance 0.2 --intent {run}/intent.json
python3 -X utf8 py_router/route.py {in} {out} --nets '*' --json-out {dir}/route.json
```

When `list_nets.py --diff-pairs` finds pairs on the board, the chain carries
a `route_diff.py` step before `route.py`, the one `identify-diff-pairs` /
`plan-pcb-routing` give the board. Without one, `route.py` routes each pair as
two single nets, and the runner WARNs once, naming the pair count (#1472); it
judges on.

```bash
python3 -X utf8 py_placer/judge_seeds.py wk/run/judge.json --chain wk/run/judge_chain.txt \
    --intent wk/run/intent.json [--seeds 3,4] [--confirm close|K | --full] [--jobs 1]
```

- Every `route.py` and `route_diff.py` step runs at `--quick 2`, added when
  the line has no `--quick` of its own (and logged), so one chain file in
  this format serves both the judging route and the full route (`--full`,
  `--confirm`): its route steps need no level of their own. The format is
  this one, the board's plan-pcb-routing chain with its boards named by
  placeholder -- not plan-pcb-routing's `<board>_plan.sh`, which names them
  by path and begins with `cd` (the runner refuses it: no step reads `{in}`).
- `route_plan_check.py` proves a chain before any seed is routed (#1592):
  `python3 -X utf8 .claude/skills/plan-pcb-routing/scripts/route_plan_check.py
  wk/run/judge_chain.txt --board <board>` reads a file whose commands name a
  placeholder as a chain, as this runner reads it, and grades its rules with
  `{in}` / `{out}` as the boards (a step with `{out}` writes one); R01, the
  plan's `cd` line, is not asked of a chain. A chain this runner would refuse
  is its exit 3, for the runner's reason.
- A command runs from the current folder (the repo root) with no shell: a
  quoted `'*'` reaches the tool as `*`, and `python3` at the head of a line is
  the runner's own interpreter. A leading `NAME=value` prefix
  (`KICAD_SMOOTH_ROUTE=1 python3 ...`) is that step's environment alone,
  over the runner's (#1497), as `bash` would read it. A shell builtin
  (`cd`, `export`, `set`) is no command here, and a chain carrying one is
  refused.
- Per seed: `s<S>_route/` made afresh with the placement copied in
  (`copy_board`, siblings included), every step's output in
  `s<S>_route/chain.log` and its board in `<N>_<script>.kicad_pcb`, the copy
  and every step, as run, in `s<S>_route/redo_commands.sh` (redo_record's
  format, which `redo_stress_test.py` replays: a manifest of that route
  alone, whatever `REDO_MANIFEST` the caller exported, into which the tools
  still record themselves), the last board copied to `s<S>_fast.kicad_pcb` and
  scored by `quick_score.py` (with `--intent`, and `--baseline` from
  judge.json's `baseline`, the board the seeds were placed from) into
  `s<S>_fast.score.json`,
  the names the skill and the GUI's candidates table read. A step's non-zero
  exit is logged and the chain goes on; a step whose `{out}` was not written
  stops that seed.
- With no `--seeds`, a seed `judge.json` grades with a floorplan error or a
  NOT BUILDABLE assembly (its `floorplan` / `assembly` count above 0) is
  skipped and named, since no route clears either (#1645); `judge.json`
  still names it, ranked last (#1296). When every named seed is such a
  seed, nothing is routed (exit 2, pointing at the skill's "When no seed can
  be judged"). `--seeds` routes exactly the seeds it names, an unclean one
  included (a seed repaired by hand, say). A seed `judge.json` did not grade
  is routed.
- At the end the seeds are ranked by `quick_score.judge_key` and the best
  named; keeping it (its placement, never the `--quick` board) is the
  skill's step. `JSON_SUMMARY:` carries every seed's score and the ranking.
- Everything is written in the folder `judge.json` is in, so a second chain
  judged there replaces the first's boards, logs and scores. Give each arm a
  folder holding a copy of `judge.json` and of what a chain's `{run}` names,
  and the seeds' boards (#1666, plan-pcb-placement 3.7).
- Level 2 is a screen, not a verdict: its copper reads a few percent off the
  full route's per seed. Seeds within that spread of the best (the same
  placement defects, blocking within 1 net, copper within 10%) are NOTEd
  (`close` in `JSON_SUMMARY:`). Where the best leaves many nets blocked at
  level 2, the band grows to 15% of its blocking (rounded up), joins_needed
  is compared the same way and copper is not, and the run says that every
  judged seed leaves N-M nets blocked there and which seeds it cannot
  separate (`not_separable`, #1826). `--confirm close` routes them again at
  the full level (`--quick` taken off every route step) into
  `s<S>_full.kicad_pcb` / `s<S>_full.score.json` and names the best of them
  (`confirmed`); `--confirm K` confirms the K best ranked instead.
  `--confirm close` takes at most 4 seeds, the best of the close ones; when
  more are close, the NOTE and the confirming run name the seeds it leaves
  out with the `--seeds <the close seeds> --confirm K` that confirms every one
  (#1383, #1473). The re-run routes its seeds at level 2 again first.
- `--full` routes the seeds at the full level only, with no level-2 pass,
  into the same `s<S>_full_route/`, `s<S>_full.kicad_pcb` and
  `s<S>_full.score.json`, and ranks them by that route (`level: "full"` in
  `JSON_SUMMARY:`). `--seeds S --full` is the documented way to route ONE
  board by a chain at the full level: per-step boards, `chain.log` and the
  route's own `redo_commands.sh` in `s<S>_full_route/` (#1592).
- `--length-groups FILE` (with `--full` or `--confirm`) grades matched lengths on
  the full routes, by the same JSON file as `board_score --length-groups`: after
  placement, blocking and joins, a seed with fewer groups not measured, then
  fewer out of tolerance, comes first, before vias and copper. The level-2
  ranking does not change.
- `--watch-length-groups FILE` grades the board of every step of the chain
  against such a file and names the first step after which a group that passed no
  longer does (`length_history` in `JSON_SUMMARY:`), with a command that copies
  the last board on which all of them passed. It changes no ranking.

Exit 0 every seed scored; 4 a seed's chain wrote no board or its score could
not be read (named); 2 nothing run: `judge.json` unreadable or naming no
seed (or, with no `--seeds`, naming only seeds with a floorplan error or a NOT
BUILDABLE assembly), a seed's placement missing, `--full` with `--confirm`, or a chain that
reads no `{in}`, writes no `{out}`, names an unknown placeholder (`~{...}`,
KiCad's overbar in a net name, is not one) or carries a shell builtin.

## Datasheet Template Fit (`fit_template.py`)

Turns a chip's datasheet layout into an intent `templates[]` row
(`placement/templates.py`): each support part's pose in the chip's own
frame, fitted to this board's footprints. `--pins REF` prints what matching
the drawing to the board takes: each pad's number, pin function, position and
side in the footprint's own frame (the outer row or column it lies on;
`centre` for an exposed pad and each piece of a split one, `inner -x` and so
on for an inner pad off the middle), net, and the other parts on that net
with their values and pads.

`--sketch` fits a sketch: the members in the drawing's order, nearest the
chip first. Each member gives `pads`, its own pads and per partner (the chip,
or a member listed earlier) the partner's pads it belongs beside, matched by
net as an intent `proximity[]` row's `pads` are. Optionally it also gives:
- `side`: its centre beyond that edge of the chip's courtyard (`-x`, `+x`,
  `-y`, `+y`), or a corner (`+x-y`, beyond both);
- `rot`: its turn relative to the chip.

Each member is seated in turn within `--reach` mm (4, or its own `reach`) of
its partner pads, as close to them as the courtyards already seated allow.
Their courtyards are kept the board's clearance apart and their pads each
pad pair's own clearance apart (a net class above the board's, a `.kicad_dru`
rule, a pad override), as the placer's seat gate holds them, at the quarter
turn that brings the pads closest. The run prints each member's legs
one by one and its gap to the chip, and a NOTE for a member with one `side`
that ended beside another edge. A LOCKED chip's locked neighbours, containers
aside, are where the board has them: obstacles, and partners a member may
name (an antenna's feed); the render draws them in grey. A member that cannot
be seated stops the fit: it names the side, or the members already seated,
that stood in the way, prints the members seated so far, and `--render`
draws them.

`--render` draws the fitted template:
- courtyards, and every pad with its number;
- each leg across its pad-edge gap to the nearest partner pad;
- parts with no courtyard labelled, since each is fitted on the estimated
  courtyard `place_simple` seats it on (#1300), and the run names them.

The sketch's `kind` (`switching stage` or `rf front end`, as the groups
file names the candidate) goes into the row. For a switching stage the run
also prints each member cap's ground return: the pad-edge gaps from its
ground pad to the chip's ground pins, or a member transistor's, through the
other members' ground pads. It adds a NOTE for one past 3 mm, or the
sketch's `ground_return_mm`. An output cap whose ground pad names no partner
is seated by its VOUT pad alone, and can end past the inductor with every leg
short.

`--write-intent` adds the row to an intent, replacing one for the same chip,
and raises its `min_reader` to 13, or 14 for a row with a `kind` or
`ground_return_mm`.

```bash
python3 -X utf8 py_tools/fit_template.py board.kicad_pcb --pins U2
python3 -X utf8 py_tools/fit_template.py board.kicad_pcb --sketch u2.sketch.json -o u2.row.json \
    --render u2.png --intent intent.json --write-intent intent.json
```

`place_simple` seats and carries the template and prices each member's
drift (`--template-weight`); `check_floorplan` grades it (`template`, a
WARN; `template_broken`, an ERROR, for a member past 5 x its tolerance,
#1821), and a switching stage's ground returns (`template_ground_return`, a
WARN). Exit 0 fitted. Exit 2 means one of:
- an unreadable input;
- a sketch the board cannot fit: a partner listed after its member, or no
  pose within reach.

## Cover facts (`cover_facts.py`)

What a board says about the bodies its connectors carry: the facts a
`covers[]` row (#1443, `docs/floorplan-intent.md`) is declared from. A card
in a socket or a module on stacking connectors stands over the board, and
how low it reaches depends on the socket and the card fitted, which the
board does not say. For each connector (ten pads or more), and each part
whose 3D models raise a body past its own outline, it prints in the
connector's own frame:
- its footprint and its height (its model's top, when one resolves);
- each model it names that does not resolve;
- what its resolved models raise over the board, with that model's
  underside -- one card type's, to weigh against the datasheets;
- the air gaps inside its own models, where a model has solid both under and
  over a gap (a socket's card slot, a side-entry housing's mouth): each gap's
  floor and ceiling above the board, area and extent, the largest three
  groups (floor and ceiling to 0.1 mm). A vertical ray at each 0.25 mm cell
  crosses the model's surfaces: one facing up ends solid, one facing down
  starts it. The model's geometry, not a datasheet's;
- the standoffs and mounting holes (a hole 2 mm or wider, at most one
  numbered pad) within 15 mm of one of its four axes, each with its distance
  along the axis and its offset to the axis's left;
- the parts inside the raised extent now, with their heights where known.

```bash
python3 -X utf8 py_tools/cover_facts.py board.kicad_pcb --refs J3 J8 --json facts.json
```

`--refs` takes references space- or comma-separated, and a repeated
`--refs` adds to the list. A reference the board does not have is named and
refused (exit 2), never dropped, since a report short of one connector reads
as complete.

Facts only; the skill's §3.4b turns them and the datasheets into a row.
Exit 0, or 2 for an unreadable board or a `--refs` the board does not have.

## Run Ledger (`converge.py`)

The ledger a long placement-and-routing run keeps: what each lap produced,
where an open net is walled in, and whether the run should go on. The
`/plan-pcb-placement` skill and its verifier drive it; three verbs:

```bash
# what is unconnected, where the gap is, which foreign copper walls it in
python3 -X utf8 py_placer/converge.py where routed.kicad_pcb --nets USB_DP [--oracle]
# store a board by content (with its siblings) and record what produced it
python3 -X utf8 py_placer/converge.py record --ledger ledger.jsonl --board routed.kicad_pcb \
    --kind completion --lever "moved C6 to U3" --score-file score.json
# continue, or stop -- and which stop: DONE-EXHAUSTED, STUCK or BUDGET
python3 -X utf8 py_placer/converge.py verdict --ledger ledger.jsonl --score score.json
```

`where` runs [`net_forensics.py`](#net-forensics-net_forensicspy); `--oracle`
starts from KiCad's own join list instead. `record` keeps each board in a
content-addressed store beside the ledger (`py_placer/board_store.py`), so
"the board of lap 7" is exact; `--score-file` is a `board_score --json`
payload, `--lens-file` a verifier lens verdict, and `--final` with
`--stop-condition` closes the run; `--exhausted` says that one half has nothing left to
try, and `--exhausted-reason` what was tried. `verdict` reads the recorded laps of both
halves (`--budget` ledger entries, `--flat` laps without improvement). Every
flag is in each verb's `--help`. A request it refuses writes nothing and
exits 2.

## Label Tidy (`beautify_labels.py`)

Re-places reference-designator silkscreen labels (#481): each label goes on a
ring around its part's courtyard, upright (world angle 0 or 90, never upside
down), clear of pad copper, drill holes, other labels and the board edge,
shrinking down a size ladder when it cannot fit at the target size.

```bash
python3 py_placer/beautify_labels.py placed.kicad_pcb labeled.kicad_pcb
python3 py_placer/beautify_labels.py placed.kicad_pcb --orientation vertical --refs "C*" "R*"
```

- `--size` (1.0 mm), `--thickness` (0.15 mm), shrinking to `--min-size`
  (0.7 mm) in `--size-step` (0.05 mm) steps.
- `--orientation horizontal|vertical` is the preferred one; the other is tried
  unless `--no-rotate-fallback`.
- `--anchor-gap` (0.2 mm) from the courtyard, growing at most
  `--max-distance` (2.0 mm); `--silk-pad-clearance` and `--label-clearance`
  (0.15 mm); `--board-edge-clearance` (the board's own
  `min_copper_edge_clearance`, else the fab edge floor routing writes, 0.2 mm).
- `--refs PATTERN ...` limits the parts (the other labels stay put as
  obstacles); `--include-hidden` tidies hidden labels too (they stay hidden);
  `--skip-locked` leaves locked parts' labels alone (a lock pins the part, not
  its silkscreen, so they are tidied by default).
- `--report-json PATH` writes every label's outcome; `-v` prints them.

OUT defaults to `<input>_labels.kicad_pcb`. It refuses a board that does not
look placed (parts stacked at one point) unless `--allow-unplaced`. Exit 0
every label placed; 2 argument error; 3 the unplaced-board refusal; 4 done,
with labels that could not be placed left unchanged and reported. The engine
is `py_placer/placement/labels.py`; the GUI's placement tab calls it too.

## Board Renderer (`route_render.py`)

A still PNG of a board straight from its parsed geometry (segments, vias,
pads, zones, outline) with [Pillow](https://python-pillow.org/): no KiCad,
`kicad-cli`, SVG step or headless browser, ~0.2 s a board. It is the one
renderer the other pictures are drawn on: the GUI placement tab's live
preview (`render_board_file`, redrawn each time the board being placed
changes), `render_placement.py`'s stills, `check_drc.py --render DIR`'s
violation-cluster crops, `route.py --preview --preview-png`'s proposed
copper, the stress-run images, and the routing and placement movies.

```bash
python3 py_router/route_render.py BOARD.kicad_pcb [-o OUT.png] [--size 1600]
    [--supersample 2] [--layer-alpha N] [--no-pads] [--no-zones]
    [--layers F.Cu,B.Cu] [--view X0,Y0,X1,Y1] [--refs | --no-refs]
    [--ruler | --no-ruler] [--theme light|dark]
```

- `-o` — the PNG to write (default: beside the board, same name).
- `--size` — longest image dimension in px. `--supersample` anti-aliases (1 = fastest, 2 = crisp stills).
- `--layer-alpha` — per-layer copper opacity 1–255; `<255` blends overlapping layers at crossings, `255` = opaque (default: the theme's own, dark 150, light 205).
- `--layers` — render only these copper layers (per-layer views).
- `--view` — crop to a world rect in board mm; the frame is labelled with the rect.
- `--refs` / `--ruler` — reference designators at footprint origins, and mm ticks along the top and left edges, so the picture can be matched to JSON coordinates. On by default for a `--view` crop, off for the whole board.
- `--theme` — `light` (the default, or `$KICAD_RENDER_THEME`) or `dark` (KiCad's own canvas).

![the same board in both themes](946-themes.png)

Library API:

```python
import sys
sys.path.insert(0, "py_router")
from kicad_parser import parse_kicad_pcb
from route_render import BoardRenderer

r = BoardRenderer(parse_kicad_pcb("board.kicad_pcb"))
r.render().save("board.png")                       # whole board
r.frame(segments=subset, vias=[]).save("f.png")    # an arbitrary subset
```

`BoardRenderer` computes the world→pixel transform and the static substrate
(outline, zones, pads) **once**; each `frame(...)` composites a chosen subset of
copper on top, with optional highlight colors and `overlays=` drawing
callables. `render_board_file(board, out_png, ...)` is the one-call form
(parse, render, save; the same options as the CLI) that the GUI preview uses.

## Placement Renderer (`render_placement.py`)

Headless PNG stills of a placement, drawn on `route_render`: courtyards, pads,
reference designators, airwires, and a legality overlay (pad and hole conflict
rings, NPTH keep-outs, pad copper past the outline), with a metrics caption
that carries the verdict. A board with back-side parts gets an F and a B
panel by default. It draws a broken or unplaced board rather than refusing it
(an unplaced pile is framed to the parts, not the outline).

```bash
python3 -X utf8 py_tools/render_placement.py placed.kicad_pcb -o placed.png
python3 -X utf8 py_tools/render_placement.py placed.kicad_pcb --before start.kicad_pcb -o delta.png
python3 -X utf8 py_tools/render_placement.py placed.kicad_pcb --intent intent.json \
    --review-sheet sheet.png --json-out render.json
```

- `--before BOARD` — dashed rects where each part started and displacement
  arrows; `--pair` instead renders both boards with identical settings and
  diffs their legality findings by name (what the move fixed and broke).
- `--side F|B`, `--per-side`, `--flat` — one face, both faces, or one
  flattened panel.
- `--view X0,Y0,X1,Y1` or `--zoom-group BLOCK` (`--list-groups` prints the
  blocks) — crop; `--focus` with `--summary-json` (a route.py
  `JSON_SUMMARY`) adds one panel per failed-net cluster.
- `--ratsnest-nets PATTERN ...` — airwires for just these nets (route.py
  `--nets` glob syntax), with their parts labelled; `--ratsnest-all` draws
  every net.
- `--groups FILE` — colour each part by its group in a groups file (the
  `place_simple` / `check_groups` format), keyed in a corner.
- What is drawn: `--borders` (courtyards), `--labels` (references), `--ratsnest`
  (airwires), `--legality` (the overlay), `--legend` (the colour keys) and, with
  `--before`, `--arrows` and `--ghosts` are all on; `--no-borders`, `--no-labels`,
  `--no-ratsnest`, `--no-legality`, `--no-legend`, `--no-arrows` and `--no-ghosts` leave
  each out. With `--before` the parts that did not move are drawn faint;
  `--no-delta-first` draws them like the others.
- `--zoom-pad` (default 2 mm) is the margin round a `--zoom-group` crop. For `--focus`,
  failed pads within `--focus-gap` (10 mm) of one another share a panel, and at most
  `--max-focus` (6) panels are drawn.
- `--expect-moved N` — with `--before`, whether N parts moved: `checklist.d` says how
  many did. `--no-describe` leaves out the text that says what each panel shows.
- `--intent PATH` — the floorplan intent: its `overlap_waivers` and
  `assembly.body_edge_mm` are graded, and its zones, keep-outs and edge
  bands are drawn under the parts (`render_plan.py`).
- `--review-sheet PATH` — one composite image: F and B side by side over a
  facts strip (courtyard census, each connector's distance to the nearest
  edge).
- `--json` / `--json-out PATH` — the summary document, including the
  `checklist` (`a_off_outline.pad_copper_gating` names the parts whose pad
  copper lies outside the outline; `b_courtyard_blocking_pairs`,
  `c_hole_conflicts`, ...).
- A part that draws no courtyard is drawn, dashed, on the estimated
  courtyard `place_simple` seats it on (#1300), and
  `a_off_outline.courtyard` measures that estimate;
  `a_off_outline.courtyard_estimated` lists those parts as `[ref, basis]`.
- `--clearance` defaults to the board's own Default net-class clearance, else
  its `min_clearance` constraint, else 0.25; the value used and its source are
  printed.

Exit 0 drawn, whatever the board's state; 2 for arguments that cannot be
honoured (an unreadable `--intent`, `--pair` without `--before`, `--view`
with `--zoom-group`, an unknown block, a requested review sheet that was not
written); with `--gate`, 4 when the checklist finds anything. Every toggle,
with pictures, is in `py_placer/placement/README.md` ("Reviewing a
placement: render it").

## Edge Close-ups (`edge_closeup.py`)

A 3D render of each named edge part, close up and from outside the board edge
it sits on, so which way a connector opens can be read off the picture (the
plan view cannot show a mouth). A whole-board `kicad-cli pcb render` frames
the board, so its scale falls as the board grows (~5.6 px/mm on a ~155 mm
board, where a 1.00 mm header's contacts are 1 px specks); this centres each
part and renders it at a stated scale.

```bash
python3 py_tools/edge_closeup.py placed.kicad_pcb J7 J3:north --out-dir edges [--px-per-mm 40] [--json rows.json]
```

`--width` and `--height` set the size of each picture (1600 x 900 pixels).

Each part is read on the outline edge its pads are nearest unless
`REF:north|south|east|west` names it, and rendered from the side standing
outside that edge (`back` for north, `front` south, `left` west, `right`
east). Name the edge the part is declared to face (its intent row, or
check_floorplan's `facing` clause): a part read on its nearest edge whose
next-nearest edge is within 1 mm as near (a corner part, or one as long as
the board's side) may face the other one, and its line then ends `corner:
also N mm from <edge>` (`corner` in the JSON rows, #1771). The scale defaults to 40 px/mm. kicad-cli's scale at zoom 1 is
measured per side (two renders a 1 cm pivot apart), not assumed, and the
zoom follows from it. One line per part names the image, the edge, the scale
and whether the part's 3D model is declared and resolves; a part without one
renders as its pads only. Needs kicad-cli (found as `kicad_cli_path.py`
finds it).

## Floorplan Overlay (`render_plan.py`)

A library module, not a command: it draws a floorplan intent's geometry onto
a `route_render` frame. Each block's `zone` is a dashed rectangle labelled
with its name and first refs, each keep-out (`rect` or `circle`) is outlined
and hatched, and each edge connector's `along_edge_band` is a thick stroke
on its edge. `render_placement.py --intent` draws it faint, under the parts.

It reads no intent file: it takes an `Intent` already loaded by
`placement.floorplan`, so the overlay cannot disagree with the grade about
what the intent means. `plan_overlay(intent, verdict=..., alpha=...)` returns
a callable for `BoardRenderer.frame(overlays=[...])`; a `verdict` map
(block name to held / drifted) recolours the zones by it. `plan_summary(intent)`
is the one line printed beside the render, and it says so when the intent
declares nothing, so an empty overlay is never mistaken for a plan that was
met. A drawing error never fails the render.

## Nets Side by Side (`render_nets.py`)

Draws chosen nets' copper on several routed boards side by side, one panel
per board over the same window, to compare them track by track: a routed
result against the human layout, or against another placement's route. The
chosen nets' tracks are drawn bright in their layer's colour (F.Cu red, B.Cu
blue, then the inner layers in a fixed order) with their vias, their pads
pink, and every other track, pad and via faint behind them. Each panel's
title is its label, the chosen nets' via count and their track length.

```bash
python3 -X utf8 py_tools/render_nets.py -o osc.png --nets PA1,PA2 \
    human=routed_human.kicad_pcb ours=routed.kicad_pcb
python3 -X utf8 py_tools/render_nets.py -o gnd.png --nets GND --view 120,60,150,90 a.kicad_pcb
```

- Boards are `LABEL=board.kicad_pcb`, or a bare path (labelled by its file
  name).
- `--nets` — exact names or fnmatch patterns, comma-separated; repeat the
  flag for more.
- `--view x0,y0,x1,y1` — the window in mm (default: the chosen nets' pads
  and copper on every board, plus 2 mm).
- `--scale` — pixels per mm (default 12).

Exit 0 drawn; 2 an unreadable board, or a pattern no board's net matches.

## Power View (`render_power.py`)

A picture of a board's power components: each part that passes power from
rail to rail (regulator, filter, fuse, switch) and each connector where power
enters, filled in its output rail's colour, outlined bold and named; each
decap and every other part of the power groups filled in its rail's colour;
under them each supply rail's copper (tracks, vias, plane) in the same
colours, muted, and every other net's copper faint. A key below the board
names the rails and marks the planes.

```bash
python3 -X utf8 py_tools/render_power.py routed.kicad_pcb -o power.png \
    --groups groups.json --manifest runs_set3/tigard/redo_commands.sh
```

- Rails: `--power-nets NET ...`, else a recorded chain's own `--power-nets`
  (`--manifest`, its redo_commands.sh; its route_planes `--nets` mark the
  planes), else the nets `list_nets.find_power_nets` names. Ground is never a
  rail.
- `--groups` adds the parts of the groups file's power groups.
- Which part passes power is read, not graded: one of its rail pins is an
  output (`OUT`, `VO`, `SW`, `LX`), or it is a two-pad part between rails, a
  switch, jumper, fuse, diode, resistor, inductor, bead or transistor, or a
  small (8 pads or fewer) or power-group chip whose pins carry no names; its
  input is the rail on an input pin, else the one whose name gives the higher
  voltage (or says VBUS, VIN, BAT). A chip with supply pins alone on several
  rails -- a level shifter -- is a load. Power enters at a connector on a rail
  some part takes in and no part makes.
- `--size` (default 1800 px), `--theme` (default `dark`), `--title`.

Exit 0 drawn; 2 no rail found (name them with `--power-nets`).

## Routing Movie (`route_movie.py`)

A movie of a routing run: each step's copper in the order it was laid, drawn
by `route_render` on the dark theme with a caption naming the step, the event
and the net. Every stress run makes one (`<rundir>/routing.mp4`, through
`tests/stress/render_run.py`); by hand:

```bash
python3 py_router/route_movie.py RUNDIR                       # RUNDIR/routing.mp4
python3 py_router/route_movie.py RUNDIR --final kept.kicad_pcb # the lineage of the board the run kept
python3 py_router/route_movie.py step1.kicad_pcb step2.kicad_pcb final.kicad_pcb -o run.mp4
python3 py_router/route_movie.py routed.kicad_pcb              # an Autorouter run, from its output board
```

- A run dir plays the LINEAGE of its final board -- the boards a replay of its
  `redo_commands.sh` makes (the pruner's chain, `redo_stress_test.
  compute_prune_keep`), in the order it writes them -- and ends on the final
  board. A try the run went back from, and a branch nothing went on from, are
  not played. The final board is `--final` when given (a name or path), else
  the last board the chain writes whose name says `final` and what the finishing
  command (`autoroute.py .. --finish`) made of that one, else the last board
  it writes: the manifest records what was written, not what was kept, so a run
  whose last try was rejected names its kept board. Without a manifest: `stepN`
  in the name, else the order they were written, a `final*` board last. The first
  frame is the chain's input board, the first board `redo_commands.sh` reads,
  when it can be found. Pours are drawn faint, so a track over a plane on its
  own layer still reads.
- An Autorouter run (`autoroute.py`, or the plugin's Autorouter tab) is played
  from its work folder, `<output>.autoroute`: give the folder, or the output
  board beside it. Its `plan.json` says which steps led to the board that
  shipped; of a run with a second chain (`--bus-step-too`), the chain whose board
  shipped is played. The tries it did not keep (a narrower size that joined no more, a
  fanout done another way) are in the folder and not in the movie. `--final`
  names one of them to see it. Each step is told in the run's own words: what it
  is for as it opens, how it ended at its end, and at the very end the open nets
  and rule violations of the board that ships. The finishing command at the end
  of another chain is played by its own steps in the same way.
- **The plan at work.** The route step plans all its nets together before it
  lays one, and where it left a trace the movie shows how: the supplies first,
  with room for their width; then round after round, every net's way drawn thin
  in its layers' colours, white the ones that stand on another's ground; the
  last ones placed one at a time; and the plan as it is kept. What is not laid
  yet stays faintly drawn until it is.
- Where a step left a `<board>_routetrace.json`, its copper plays one router
  event per frame, and the caption says what it is: **laid as planned** (this
  net, or the vias of a supply's pads, as that plan has them),
  **routed** (by itself), **ripped** (red and
  dashed before it goes) or **put back** (cyan). New copper flashes white.
  `route.py` and `route_diff.py` write that file beside their output when
  `KICAD_ROUTE_TRACE=1` (the stress harness sets it; it records, and changes no
  copper). Set it for `autoroute.py` too to see each net laid.
- Whatever a step changed beyond its events (its closing passes: the plane
  finalize, the closing repair, the clean-ups; or all of a step with no trace)
  then follows, told apart by comparing the board before with the board the step
  wrote: **taken off** (red), **drawn again** another way, **made wider** (the
  finishing step's power tracks), **made longer** by so many mm (the meanders of
  the lengths step), **laid**, a few nets a frame. A track only cut into other
  pieces changes without a word. The last frame of a step is the board that step
  wrote. The closing repair's tries are not shown one by one: the copper it
  ended with is.
- A step names the parts it moved, the nets it poured with their layers (the
  outlines lit), and the way it moved the whole board, where it did.
- `-o` — the movie (default `RUNDIR/routing.mp4`, or `<last board>_routing.mp4`).
  An `.mp4` needs `ffmpeg` on PATH; without it, or with `-o x.gif`, it is a GIF,
  which holds every frame in memory (the stress harness films only with
  `ffmpeg`).
- `--size` (default 1000 px), `--fps` (default 12), `--theme` (default `dark`).
- `--max-frames` (default 2400) — past that many router events, several share
  a frame.
- `--sound` — the movie with a sound track (`awx/film_sound.py`, over
  `awx/whole_movie_sound.py`, the whole-route film's sound): each step announced
  (its name, what it is for, from its trace what its plan came to and how many nets
  were laid as planned, routed, ripped and put back, and how it ended), a tick for
  each track laid,
  a blip for a restore, a snap for a rip, a pluck as each net of an untraced step
  lands, a bell at each new stage, and the whole-route film's music under it,
  ducked under the voice and brought to -16 LUFS. Each step holds its last frame
  until its line is spoken. Needs ffmpeg, numpy and scipy and an `.mp4` output;
  `--voice` picks the voice (default Kokoro-82M's `kokoro:am_puck`, installed into
  the cache on first use and run offline, or a macOS `say` voice).

`awx/film_sound.py`'s `SoundFilm` gives any film drawn frame by frame the same
treatment: set `film.caption` to start a scene (its line, from a
`{caption: words}` dict, spoken from its start, the previous scene's last frame
held until its own line is done), `film.cue(kind, x)` for an effect at the
present frame, `film.add(img)` for frames, and `close()` for the mix.

## Placement Movie (`place_movie.py`)

A movie of a placement, step by step, in the routing movie's style -- and,
with `--route`, of the placement skill's whole flow: seeds placed, some
fast-routed and judged, the best routed in full. It takes every
`place_simple.py` argument (BOARD and OUT first) and places the board exactly
as `place_simple.py` does: the same placement for the same seed and start.
`--seed S` is filmed from the start seed S has in a run of `--scattered`,
`--clustered` and `--anchored` (place_simple's default seeds when none is
given), whose counts become that run's `--clustered-seeds` and
`--anchored-seeds` lists, and a `place_movie: filming seed S from a ... start`
line names it. So a kept seed is filmed with its run's counts, or with its
start list (`--clustered-seeds S`); a list and a count that start the seed
differently are refused (exit 2). The 3D movie (`movie3d/make_movie.py`)
takes the seed and its start the same way.

```bash
python3 -X utf8 py_placer/place_movie.py board.kicad_pcb placed.kicad_pcb \
    --groups groups.json --intent intent.json --seed 0 [--movie placed.mp4]
python3 -X utf8 py_placer/place_movie.py board.kicad_pcb placed.kicad_pcb \
    --groups groups.json --intent intent.json --route ch32v003_usb:6
```

Each placement frame is the board with every part's pads and courtyard, the
airwires the objective prices (ground left out: it is poured), the parts that
moved since the last frame outlined in white, a caption, and a key in a band
along the bottom, spread across the width and never over the board: each
group with a movable part in a colour of its own, by name, then fixed parts
(hatched), parts in no group and the parts that just moved. The steps:

1. **input**: the board's outline with two piles in view, each 2 mm off an
   edge: the movable parts, and the fixed parts (off whichever other edge
   leaves the board biggest in the frame). The fixed parts then fly to their
   places one at a time, biggest first, 3 frames each;
2. **faces and poses**: the parts the intent puts on the other face or at a
   declared pose (when there are any);
3. **scatter**: the pile glides onto the board (10 frames), each part to the
   random place it is seeded at, and the view closes in on the board;
4. **edge seats**: the parts declared on an edge, held to it (when any);
5. **anneal**: the moves, with the move count, temperature, cost and
   overlap, playing faster as it goes (`--speedup`, default 4 times faster
   at its end than at its start; `--frames`, default 120, per run). A long
   edge part's half-turn trial and a fresh start after a run that left a
   part illegal are captioned where they happen;
6. **best**: the best placement the anneal saw, each part moved to its
   nearest legal pose where it needed one;
7. **placed**.

With `--route BOARD:SET` -- a stress-corpus board whose recorded chain routes
this one, the chain `tests/stress/placement_ab/route_placed.py` replays -- it
first runs the flow: places the skill's seeds (`--scattered` and
`--clustered`, default 6 each, and the opt-in `--anchored`, default 0, as
place_simple's default seeds; `--jobs` at a
time), fast-routes the `--judge` (default 6) legal seeds place_simple
names (buildable and floorplan-clean first, then the objective's cheapest; the chain with
`--quick 2`, scored by `quick_score.py`), and routes the best
(`quick_score.judge_key`) in full. The movie films that seed's placement -- the one routed
in full -- then:

8. its **fast route**, played by the routing movie's own player;
9. a **zoom out** to every judged seed's fast route side by side, a box round
   it, and a **zoom in** back to it;
10. its fast route **cleared**, net by net, and its **full route** played.

OUT is then the best seed's placement; the placed seeds, routes and scores
are in `--work` (default: OUT's name + `_work`). A second run reuses them --
every placed seed and finished route there -- so it only films (`--fresh`
places and routes again). `--route-jobs` runs the fast
routes fewer at a time than the placements: a 350-part board's route can take
5 GB, so `--route-jobs 1` there. Measured on one laptop with 24 seeds and
12 fast routes, twice the default, argus_mainboard (334 parts): 48 min
for the whole flow -- 18 min placing the seeds 4 at a time, 23 min for the
fast routes one at a time, 7.5 min for the full route; ch32 (25 parts) took
1 min and tigard (89 parts) 4.3 min, everything 4 at a time.

- `--movie` — the movie (default: OUT's name, `.mp4`); a GIF without `ffmpeg`.
- `--size`, `--fps`, `--theme` — as the routing movie.
- Exit codes are `place_simple.py`'s; with `--route`, 2 also when no seed
  placed legally or a route did not finish.

## Whole-Route Film (`awx/whole_movie.py`)

A film of one whole-route run (a research tool of the experimental bus
step), each stage explained on the board as the run took it. RUNDIR is
`whole_route.py`'s OUTDIR, or a bus step's own run (`route_bus.py`'s
`BUS.bus/run`, under the group's directory: `SRC-DEST.bus/solo/DEST/`, or
`SRC-DEST.bus/neg/DEST/` for a bus of a negotiated group -- `neg/CHIP-DEST/`
for one that goes on from chip to chip). The step must have
been run with `--keep-work`: without it a step that routed every bus keeps its
board and its logs only, and the film says so. The Bus tab's runs have no such
option; run the same command from a terminal to film one. Of a group of
several buses the film follows one, whichever bus's run is named: the one with
the most crossings, then lanes, then changes of layer, said on the console.

```bash
python3 awx/whole_movie.py RUNDIR OUT.mp4 [--fps 30] [--workers 4]
python3 awx/whole_movie.py RUNDIR --stills DIR [--at T1,T2,..]   # PNG stills
python3 awx/whole_movie.py RUNDIR --scenes                       # the scenes and their times
python3 awx/whole_movie.py RUNDIR --check                        # the re-runs compared, no film
python3 awx/whole_movie.py RUNDIR OUT.mp4 --short                # a short of the run, 30 s
```

- **The cut, five minutes at most** (`cut_film`): a cold open on the laid
  copper; where the run's ends are its group's, the group's ends -- the
  lattice they are found on and one lane's worked through (where it leaves
  its ball and on which layer: its TOOTH at the source, its BERTH at the
  destination, named on the picture), the starts side by side, the search as
  it ran (below), one lane that puts another off, and the FIELD, every
  fanout copper of the arrays as laid; then ONE bus end to end -- its ends
  and the crossings their orders fix, the taut strings, the frame, the solve
  (CP-SAT's plans, drawn as a braid), the geometry (and the 2-D geometry's
  cells, points, rounds and a via hopping and sliding, where the loop ran
  it), the snap, the audit and the lay; then its loop told plainly (each
  failed round's places short, the round that passed), the negotiation with
  the other buses, every bus together; what the step lays last, once its buses
  are merged (the nets its own router joined, pads beside its parts tied, the starts
  of pairs no bus routes, the pairs' legs as wide as their net class asks); and
  a closing on the board the step hands on, with the pads the lanes walled in,
  if any. A bus the step laid a second time is shown as laid last. Every line of the
  narration is also its scene's caption, every number read from the run's
  records, and a panel that would list a log shows at most three large
  numbers instead (a lane's share of the vias and copper among them). The
  other scenes the stages have (the check, the settled layout, the polish,
  the result and the coda) are built and left out of the cut.
- The bus's own stages are OBSERVED: the round's solve, geometry and 2-D
  geometry are run again in-process under the run's own settings, and the
  film is refused unless each re-run writes the run's file byte for byte
  (`--force` films it anyway and says so on screen). `--check` makes that
  comparison alone and exits 1 when a re-run differs.
- **Colour is for layers only.** Each copper layer has its colour on the
  board, in the braid and in the 2-D geometry, the eight apart by lightness
  as well as hue (F.Cu red, B.Cu blue, In1 pale yellow, In2 teal, In3 mauve,
  In4 orange, In5 pale sky, In6 violet: every two at least dE 20 apart as
  seen and under deuteranopia and protanopia simulation). A via is a ring
  split in the two layers it joins where the scale allows. Everything else is
  drawn in greys, outlines and shapes: another net's copper one grey, faint;
  a ball's class by its mark (a bus ball a white ring, another signal's a
  grey ring, a plane ball a grey dot); couplings, marks of the loop, the
  phases of the negotiation's clock. The header's legend lists every copper
  layer of the board in its stack order beside a stack-up strip, the layers
  the frame draws in their colours and the rest grey; the 2-D geometry draws
  one layer's cells at a time.
- **A negotiated bus** (its group's buses routed together, `JOINT_DIR`):
  its round's first solve is re-run as the bus solved it alone and compared
  with `solve.solo.json`; a scene of its own then shows the coupled solve's
  plan for it, the one its loop lays out. Its loop's stages are re-run with
  the other buses' published lanes on the board, as the chain ran them, and
  the other buses' copper is drawn under its scenes as the obstacle it was.
  The film shows the negotiation as well, read from the step's records
  (`events.jsonl`, the negotiation directory, the coupled solve's report, each
  bus's summary and the merged board), never run again, on the whole group's
  board in the left half and its table and clock on the right: every bus on
  one clock (its fanout, its first solve, its wait for the coupled solve, its
  loop, its lay and its end), the coupled solve's couplings at their places
  (the ones the buses' own plans broke, the ones the coupled plan settles,
  leaves and breaks anew), the other buses laying their copper while the
  filmed bus's loop runs and, at the end, every bus's copper on the merged
  board together (the followed bus wider) with each one's numbers as laid.
- **Buses that share lines** (a line from the source to one chip, and on from
  there to the next, is a lane of two buses). Each bus has the name the step's
  log gives it, `U2` or `U2-U3`, in every caption, table and label. Of a line
  the followed bus shares, its own lane is drawn in its layers' colours, from
  ball to ball; the other bus's lane is copper in the way, faint like any other
  net's, and the scene of the ends says how many of its nets that is. What both
  stand on, at the ball they meet at, is drawn with each. A bus's vias and
  millimetres are its own lanes'.
- **A lane planned again.** Where the lay left a lane open and the step planned
  it again by itself, round the copper of the rest, the scene of the lay brings
  it in last and says so.
- Needs `ffmpeg` (libx264) for the mp4; `--stills` alone writes PNGs.

**With sound** (`--sound`, made by `awx/whole_movie_sound.py`):

```bash
python3 awx/whole_movie.py RUNDIR OUT.mp4 --sound --workers 4                 # the default voice, kokoro:am_puck
python3 awx/whole_movie.py RUNDIR OUT.mp4 --sound --voice Samantha            # a macOS `say` voice instead
python3 awx/whole_movie.py RUNDIR --scenes --sound                            # every line's and effect's time
python3 awx/whole_movie_sound.py --fetch [kokoro:NAME]                        # the neural voice, ahead of time
```

- The sound track is three stems: a **narration** of every scene (its own
  lines, every number in them read from the run's files, as the captions'
  are), **effects** on what the scenes draw (a plan found, a bound raised, a
  search round, a lane laid ...), each at the moment it is drawn, and
  **music**, a slow pad of chords. They are made with numpy and scipy and
  mixed by `ffmpeg`, with the music ducked under the voice.
- **The timeline is fitted to the narration.** A line starts at its moment of
  its scene; where it needs more time than the scene gives it, the scene is
  slowed up to its next line (or its last frame held), so no line runs into
  the next line or scene. The film is longer with sound than without. The
  run's `--scenes --sound` report lists every line and checks that.
- **The voice.** By default it is the neural Kokoro-82M voice
  `kokoro:am_puck`; `--voice kokoro:NAME` picks another of its voices. Its
  first use installs Kokoro (with torch and spaCy, about 1 GB) into a venv of
  its own under `$XDG_CACHE_HOME` (else `~/.cache`)`/krt_tts`, made by `uv`
  where there is one (else by a Python 3.10 to 3.12 on the PATH), and fetches
  the model's weights and the voice from huggingface.co there, once. After
  that it speaks offline, and the words never leave the machine.
  `whole_movie_sound.py --fetch` does the install and the fetch ahead of time,
  for a machine that will film offline. Where the voice cannot be had, the film
  stops and says how to fetch it. `--voice NAME` with a macOS `say` voice
  (`say -v ?` lists them, e.g. `Samantha`) needs nothing installed, but only
  runs on macOS.
- Without `--sound` the film is unchanged, frame for frame, and none of this
  is needed.

**The group's search, as it ran.** For a bus step's run on its group's
field, the film runs the group's ends again (`group_ends.py`) from their
recorded inputs (the captures, the board and the flags in the group's
`run.json`, under the settings it ran under), each start in a process of its
own as the step starts it, and watches the search: every way a party takes
and every time it is put off. The search is exact arithmetic on one thread, so
the re-run is the run's, and its parts are drawn in the order they ran: `--check` compares its `group.json`, its field's
copper and its starts' worths with the run's. It costs a run of the search (5 s
for a bus of 39 nets, 27 s for a group of two buses and 62), once: the trace is
kept in the bus's movie directory (`trace_ends.json`). The film's scenes and
the short draw it alike: every lane's way out of each part in its layers' colours,
a via a ring, the lane that has just taken its way ringed, the other nets'
copper thin beneath.

**The short** (`--short`, 30 s): not the film but a few of the
run's moments cut tighter -- no narration, no captions, no title or end card,
something moving in every frame. Every clip is an excerpt of the film, drawn
as the film draws that stage, and all of them at one framing: the film's own
of the bus, from its source array to its destination. A cut changes what is
drawn, never where the camera is. The candidates are the group's search
(as it ran: above), the taut strings, the solve's plans, the 2-D geometry's
rounds, the snap and, always last, the lay (a single-ended lane coming in
twice as fast as a pair's), after a hook of two beats on the copper as laid. The solve's plans
are drawn on the lanes' own taut strings, each plan's layers and changes
along them (the frame's slots and references, which the film draws over its
braid, follow the frame's rings round the destination). A stack-up strip
with no names shows the layers each frame draws. Which of them play, and for
how long, is read from the run's own
records (the states, rounds, strings and plans it kept), so a run gives the
same short every time. Its sound is music and effects only
(`whole_movie_sound.short_score`): the film's own music voice, a chord to a
clip over a slow pulse the cuts fall on, and the film's own effects (a plan
found, a via moving, a lane laid, a stage's bell at a cut), the mix brought
to -14 LUFS with its true peak at -1 dBTP (`mux(lufs=...)`, ffmpeg's
loudnorm). `--scenes` and `--stills` work on it as on the film.

## Orphan Stub Checker (`check_orphan_stubs.py`)

Detects trace endpoints that end without a proper connection point (via or pad).

### Usage

```bash
python3 py_tools/check_orphan_stubs.py input.kicad_pcb [compare.kicad_pcb] [OPTIONS]

Options:
  --net NET_NAME       Only check this net
  --layer LAYER        Only check this layer
  --compare            Compare two files to find new/removed orphans
                       (a second file alone also compares)
```

Without `--layer` it scans every copper layer the board declares; `--layer`
narrows it to one. Exit 1 when orphans are found (with `--compare`, when
file 2 has new ones), else 0.

### Examples

```bash
# Check all nets
python3 py_tools/check_orphan_stubs.py board.kicad_pcb

# Check specific net and layer
python3 py_tools/check_orphan_stubs.py board.kicad_pcb --net "+3.3V" --layer F.Cu

# Compare before/after to find new orphans
python3 py_tools/check_orphan_stubs.py original.kicad_pcb modified.kicad_pcb --compare
```

### What It Detects

An orphan stub is a trace endpoint that:
1. Has only one connected segment (degree-1 node in the connectivity graph)
2. Does not overlap same-net copper with its end cap: a via, a pad (by its
   real outline), another track's body, or a same-net zone outline

A track that runs on past a tee or a via on its own body (a reverse T, #1167)
is judged by rule 2 alone: its end is no orphan while that tee's or via's
copper still overlaps its end cap. A nib of up to 3 track widths past the
anchor used to be excused as well; KiCad's DRC reports such an end
`track_dangling`, and check_weird names it (#1870).

These represent traces that end without a proper electrical connection.

### Output

```
Loading board.kicad_pcb...

Checking for orphan trace stubs...

============================================================
FOUND 2 ORPHAN STUBS:

  +3.3V on F.Cu: 1 orphans
    (142.50, 98.30)
  +3.3V on B.Cu: 1 orphans
    (155.20, 102.10)
============================================================
```

When no orphans are found:

```
Loading board.kicad_pcb...

Checking for orphan trace stubs...

============================================================
NO ORPHAN STUBS FOUND!
============================================================
```

When comparing two files:

```
Orphan Stub Comparison
============================================================
File 1 (original.kicad_pcb): 5 orphans
File 2 (modified.kicad_pcb): 3 orphans

New orphans in file 2: 0
Removed orphans (fixed): 2
```

## Pad Geometry Checker (`check_pads.py`)

Reports same-footprint, different-net pads whose copper **overlaps** - a short, and
almost always a sign that the pad's rotation or size is being modelled wrong. The
classic trigger is a QFN/QFP/BGA placed at a non-orthogonal board angle: if the pad
rectangles are mis-oriented, adjacent pads collide here and any fanout escapes its
stubs across them. Run this before fanout as a sanity check (the fanout tools also run
it automatically on their component and warn).

### Usage

```bash
python3 py_router/check_pads.py board.kicad_pcb [OPTIONS]

Options:
  --component, -c REF   Restrict the check to one footprint reference
  --cross-footprint     Also check overlaps across different footprints
                        (broader, noisier board-level short check)
  --tolerance MM        Minimum overlap depth to report (default 0.05)
  --quiet, -q           Print only the PASS/FAIL summary line
```

Only pads that share a copper layer are compared, so edge-connector fingers on opposite
sides and a part's top/bottom ground pads never false-trip. Net-0 (no-connection) pads -
fiducials, mechanical pads - are ignored. The exit code is the number of overlapping
pairs (0 = clean), so it gates a pipeline.

A pad is measured by its outline: rect corners turned by the pad's angle, and
round, oval and roundrect corners as arcs. A CUSTOM pad's outline is only its box,
so a pair involving one that overlaps on outlines is re-measured on the real copper
(#1111): the union of the pad's parsed primitives, and the depth is the thickness of
the shared copper. A solder jumper's interleaved teeth (KiCad's StickHub demo, JP1:
0.150 mm apart, 0.150 mm overlap on the boxes) no longer reads as a short, and the
re-measure can only remove a pair the outlines found. A custom pad the parser could
not draw (a `gr_curve` primitive) stays measured on its box. The placement
graders read the same copper (`check_pads.custom_pad_copper`, #1123): a part's
occupancy and its pad copper past the outline, at the file pose and at a
trial pose, where the pad's box is re-derived for the new angle. As in KiCad, two
copies of one UNCONNECTED pin (KiCad gives each its own `unconnected-(...)` net)
and a footprint's `net_tie_pad_groups` are not shorts; two copies of one number
on real nets are. An `F&B.Cu` pad is on both outer layers.

### Examples

```bash
# Whole board, checked per footprint
python3 py_router/check_pads.py board.kicad_pcb

# One footprint (e.g. before fanning it out)
python3 py_router/check_pads.py board.kicad_pcb --component U23

# Broader board-level short check across all footprints
python3 py_router/check_pads.py board.kicad_pcb --cross-footprint
```

### Output

```
FAILED: 2 overlapping different-net pad pair(s):
  U23.92 (SCL) <-> U23.93 (SDA)  overlap 0.480 mm  at (142.00,148.45)
  ...
Likely a pad-rotation modelling error - fix before running fanout.
```

```
OK: no overlapping different-net pads (tolerance 0.05 mm)
```

## Net Analyzer (`list_nets.py`)

Analyzes nets in a PCB file. Can list nets on a component, detect differential pairs, identify power/ground nets, and report the board's net-class design rules.

### Usage

```bash
python3 py_router/list_nets.py input.kicad_pcb [OPTIONS]

Options:
  --component, -c REF   Component reference (e.g., U1; "auto" picks the first BGA)
  --pads                With --component: show pad-to-net assignments
  --diff-pairs, -d      Detect differential pairs (a name-based P/N pair is
                        suppressed when both nets land on a single
                        crystal/oscillator footprint, since a 2-terminal
                        resonator is not a differential signal — issue #145)
  --power, -p           Show power/ground nets with pad counts, plus each net's
                        per-layer SMD/TH pad profile `(F.Cu n SMD, B.Cu n SMD, TH n)`,
                        high pad-count nets the name patterns missed, and the
                        outer-layer flood hint the plane-mapping skill reads
  --design-rules, -r    Show net-class clearance/track/via/diff-pair rules
                        and the CLI flags to pass them to the routing tools
  --route-groups, -g    When a .kicad_dru clearance rule keeps groups of nets
                        apart, the route.py steps that route them separately,
                        in order, each with its --nets (one call routing every
                        net prices each obstacle at the widest clearance any of
                        them needs, walling in nets the rule does not bind)
  --top, -t N           Show top N most-connected nets (default: 10)
  --pattern GLOB        With --component: filter nets by glob pattern
  --fab-tier, --fab-overrides  The fab tier the manufacturing floor is read from
```

### Design rules

The routers **auto-read** the board's net classes from the sibling `.kicad_pro`
and honor KiCad's cross-class `max(classA, classB)` spacing. `--clearance` sets
the **Default** class's clearance for the run and leaves the other classes at
their own; `--clearance-ceiling` caps **every** class (Default included) at
`min(class, value)` (#530). With neither, each net routes at its own net-class
clearance (base = the board's Default class), and `--hole-to-hole-clearance` /
`--board-edge-clearance` default to the board's own `min_hole_to_hole` /
`min_copper_edge_clearance` constraint (#439). Omitted, `--track-width` and
`--via-size` come from the net classes too (see
[Configuration](configuration.md)). `--design-rules` prints those rules beside
the board's DRC-enforced minimums and the fab floor, with flags to pass
explicitly:

```bash
python3 py_router/list_nets.py board.kicad_pcb --design-rules
```

It reads two tiers of rules and combines them with the JLCPCB fab floor:

- **Net-class values** from the sibling `.kicad_pro` (KiCad 6+,
  `net_settings.classes`) or, failing that, `(net_class …)` blocks in the board
  file (the pre-KiCad-6 form): `clearance`,
  `track_width`, `via_diameter`, `via_drill`, `diff_pair_gap`, `diff_pair_width`.
  These are KiCad *drawing defaults*; only `clearance` is a DRC minimum.
  Membership is read in every form KiCad reads: explicit
  `netclass_assignments`, `netclass_patterns` (each read as KiCad reads it, an
  anchored regular expression or a `*`/`?` wildcard, #2102), and a KiCad 6 project's
  `classes[].nets` lists, which count while the project's `net_settings` schema
  is 0-2 (KiCad migrates them on load; from schema 3 it no longer reads the
  key, #1304). `design_rules.project_class_membership` is the one parser, so
  the router, the graders and the GUI's design-rule table agree on who is in
  a class.
- **Board Constraints** from `board.design_settings.rules`: `min_clearance`,
  `min_track_width`, `min_via_diameter`, `min_via_annular_width`,
  `min_hole_to_hole`, `min_through_hole_diameter`, `min_hole_clearance`,
  `min_copper_edge_clearance`. **These are what DRC actually enforces** for the
  geometric rules — so a board can use a via/track *smaller* than the net-class
  nominal and still pass DRC (issues #111/#115).

From these it prints a **manufacturing floor** (the Constraint or the JLC fab
minimum for the board's layer count, whichever is larger — for **hole-to-hole**
and **board-edge**, which the rest of the toolchain pins up from the board's own
constraint). **Copper clearance is the deliberate exception:** it prints the fab
minimum alone, because `min_clearance` is an unreliable edit-floor (often 0,
sometimes stale-large) that routing does not pin up to (#439). KiCad's DRC and
`check_drc` do grade at it (#1210), so a route below it lowers it in the output
project and says so; the printout names it when it sits above the fab floor. A board minimum that raised
the hole-to-hole floor above the JLC figure is named on its own line, since that
is the value to route *and* grade at (#603 — printing the bare fab 0.2 while
`check_drc` graded at the board's 0.25 sent a value into every command that the
toolchain would not honour). Where an explicit `--hole-to-hole-clearance` /
`--board-edge-clearance` is below such a minimum, `check_drc` now says it is
being clamped (on stderr, so it survives `--quiet`) instead of substituting
silently. The **working via** is the board's `min_via_diameter` /
`min_through_hole_diameter` (or the fab via, where larger). Its diameter is
always at least the drill plus a ring each side: the board's
`min_via_annular_width`, never less than the ring of the active tier's
smallest via. A board whose hole minimum is large and whose via minimum is
small used to be suggested a drill wider than its via (#1349, One-Air-Max:
`0.45/0.508`, now `0.608/0.508`), and a line says when the drill set the
diameter. The floor spells out
two distinct rules the router honours: **hole-to-hole** (drill-to-drill) is
net-INDEPENDENT and applies to via/via and via/pad-drill on *all* nets including
same-net (pad-drill/pad-drill is JLC's larger pad hole-to-hole, 0.45 mm, fixed
by placement); **copper clearance** applies to via/pad and
via/via copper between *different* nets, while same-net via-pad copper clearance
may be 0 (via-in-pad) where the fab allows it. The floor's **track** value is the
DRC-enforced one (the board's own `min_track_width`); separately it reports a
**fine-pitch signal track floor** — the deepest trace width the active fab tier
reaches, which is layer-dependent (JLC advanced, under the default `auto`:
0.0762 mm on 4+ layer, 0.10 mm on 2-layer; `--fab-tier standard`: 3.5 mil /
0.0889 mm and 5 mil / 0.127 mm) and can be *below* the board's `min_track_width`. On dense/congested
boards, route ordinary signals at that fab floor (`route.py --track-width`), below
the board's own rule, like the human originals — thinner completes more nets and
routes faster; keep power nets on `--power-nets` and impedance nets at net-class
width. It then emits ready-to-paste flags: for `route.py` / `qfn_fanout.py` /
`bga_fanout.py` / `route_planes.py` the Default class's `--clearance` and
`--track-width` with the small **working** `--via-size`/`--via-drill` from the
floor (not the net-class `via_diameter`); for `route_diff.py` the Default
class's diff-pair `--track-width` / `--diff-pair-gap`; and `check_drc.py`
graded at the floor (`--clearance <floor> --hole-to-hole-clearance <floor>
--board-edge-clearance <floor>`), not the inflated net-class clearance. When
the tier can escalate (the default `auto`) it also names the advanced
fine-pitch escape via, for sub-0.5 mm-pitch BGA/QFN escapes only. Nets assigned to a non-Default class are reported so they
can be routed separately with that class's values. The floor line names the
active `--fab-tier`. When neither net classes nor Constraints exist, it falls
back to the JLC fab floor for the layer count.

### Examples

```bash
# Board summary with top connected nets
python3 py_router/list_nets.py board.kicad_pcb

# Detect differential pairs
python3 py_router/list_nets.py board.kicad_pcb --diff-pairs

# Show power/ground nets
python3 py_router/list_nets.py board.kicad_pcb --power

# Full board analysis
python3 py_router/list_nets.py board.kicad_pcb --diff-pairs --power

# List all nets on U2A
python3 py_router/list_nets.py board.kicad_pcb --component U2A

# Show pad-to-net assignments
python3 py_router/list_nets.py board.kicad_pcb --component U2A --pads

# List only DATA nets on a component
python3 py_router/list_nets.py board.kicad_pcb --component U2A --pattern "*DATA*"
```

### Output Examples

Board summary (no options):
```
Board: board.kicad_pcb
Total nets: 174
Total components: 25

Top 10 most-connected nets:
  GND: 42 pads
  VCC: 23 pads
  ...
```

Differential pairs (`--diff-pairs`):
```
Differential Pairs (5 found):
  LVDS_CLK_P  /  LVDS_CLK_N    fast: LVDS
  LVDS_DATA0_P  /  LVDS_DATA0_N    fast: LVDS
  USB_D+  /  USB_D-
  ...
```

`fast:` stands beside a pair whose nets, pins or connector name a fast link: the
last steps draw its two lines equally long ([Matched Lengths](matched-lengths.md#the-two-lines-of-a-pair)).
Below the list stand the pairs among them that more than their names tells (the board's record,
their pins, a net class), then the nets that are named as a pair and are none, each with the
reason, and last the nets that only KiCad's own router pairs by their names
([what tells a pair](differential-pairs.md#identifying-differential-pairs)).

Power/ground nets (`--power`):
```
Ground Nets (2 found):
  GND: 42 pads  (B.Cu 3 SMD, F.Cu 31 SMD, TH 8)
  AGND: 8 pads  (F.Cu 8 SMD)

Power Nets (3 found):
  VCC: 23 pads  (F.Cu 21 SMD, TH 2)
  +3.3V: 15 pads  (F.Cu 15 SMD)
  +1.8V: 6 pads  (F.Cu 6 SMD)

Outer-layer flood hint: SMD counts above are pads an F.Cu/B.Cu pour of that net
would reach by fill contact (no via each); ...
```

A name reads as ground or a rail on its last path part only, chunk by chunk
(`list_nets.power_name_kind`, #1835): GND/VSS, VCC/VDD/VBUS/VBAT anywhere in
a chunk (AVDD, VCCINT, GNDA), VIN at a chunk's start or end (so DRIVING is
not VIN), a `+5`-style voltage, a rail-shaped leaf (`3V3`, `-12V`). A name
that also holds a signal word -- an enable, power-good, sense, detect,
feedback, monitor, alert or flag (`VBUS_EN`, `PG_+3.3VA`, `VBAT_SENSE`,
`VBUSDET`, `GND_SCL`) -- is a line about a supply and reads as neither.

This listing goes by names alone. The routing chain also reads a net's pins and
parts, so it can take a net for a supply that is not listed here: see
[what a net is](#what-a-net-is-a-ground-a-supply-a-reference).

Component nets (`--component U2A`):
```
Nets on U2A (42 total):

  Net-(U2A-DATA_0)
  Net-(U2A-DATA_1)
  ...
  GND
  VCC
```

With `--pads`:
```
Pads on U2A (64 pads):

  A1: Net-(U2A-DATA_0)
  A2: Net-(U2A-DATA_1)
  A3: GND
  ...
```

## BGA Fanout Generator (`bga_fanout.py`)

Generates escape routing for BGA packages with support for differential pairs.

### Usage

```bash
python3 py_router/bga_fanout.py input.kicad_pcb --component REFERENCE --output output.kicad_pcb [OPTIONS]

Options:
  --component, -c     Component reference (auto-detect BGA if not specified)
  --output, -o        Output PCB file (default: kicad_files/fanout_test.kicad_pcb)
  --layers, -l        Routing layers (default: F.Cu B.Cu)
  --track-width, --width, -w  Track width in mm (default: 0.3)
  --clearance         Track clearance in mm (default: 0.25)
  --via-size          Via outer diameter in mm (default: the board's Default
                      net-class via, else 0.5)
  --via-drill         Via drill size in mm (default: the board's Default
                      net-class drill, else 0.3)
  --via-span TOP BOTTOM  Escape on this run of neighbouring copper layers only,
                      with vias that join exactly it (e.g. F.Cu In1.Cu: micro
                      vias), as route.py does (default: through vias)
  --via-span-type {micro,blind,buried}  The type written on those vias (default:
                      from where the span lies in the stack)
  --hole-to-hole-clearance  Spacing between drill holes in mm (default: the
                      board's own min_hole_to_hole, else 0.2)
  --nets, -n          Net patterns to include
  --diff-pairs, -d    Which differential pairs leave side by side, as net patterns
                      (e.g., "*lvds*"; default: every pair of the part, by the names
                      of its nets; given with no pattern: none)
  --diff-pair-gap     Gap between P/N traces in mm (default: 0.1): give the pair step's
  --exit-margin       Distance past the BGA boundary the escape stubs extend to, in mm
                      (default: 0.5)
  --primary-escape, -p  Primary escape direction: horizontal or vertical (default: horizontal).
                      Pairs try this direction first, then switch if channels are full
  --force-escape-direction  Only use the primary escape direction; do not fall back to the
                      secondary direction
  --rebalance-escape  Rebalance escape directions after initial assignment: pairs near the
                      secondary edge but far from the primary edge are reassigned to the
                      secondary direction for more even distribution
  --check-for-previous  Skip pads that already have fanouts (also avoids occupied channels)
  --no-inner-top-layer  Prevent inner pads from using F.Cu, and with them the
                      differential pairs they belong to (automatic when the gap
                      between balls cannot hold the track at clearance, #1518)
  --same-net-pad-clearance MM  > 0 forbids via-in-pad entirely (under-pad escapes
                      and plane drops run dog-bone; a ball with no legal off-pad
                      via site fails visibly) and is recorded in the sibling
                      .kicad_pro so later chain steps inherit it; -1 explicitly
                      allows via-in-pad (#581). Default: the project record,
                      else allowed
  --plane-net-layers NET:LAYER[,LAYER...] ...  Declare the future plane plan
                      (e.g. GND:In1.Cu,In4.Cu P3.3V:In2.Cu): balls the future
                      pour will reach on their own layer skip their drop via
                      (fanout-time pour-direct)
  --grid-step         Routing grid step in mm (default: 0.1). Escape stub ends
                      are snapped to this grid so the router gets on-grid
                      terminals; MATCH the --grid-step you pass to route.py
  --escape-method     auto (default), channel, underpad, or dogbone.
                      "channel" is the 45-stub + channel router; "underpad"
                      vias each ball in its pad and routes under the pad
                      field (dense arrays), working outside-in: outer rings
                      first escape as deep as possible on the pad layer, and
                      only the balls that cannot reach the edge via out;
                      "dogbone" places the classic offset via on the channel
                      diagonal beside each ball (opt-in, human-style; never
                      chosen by auto); "auto" runs channel and, if it drops
                      any ball, retries with underpad and keeps whichever
                      escapes more
  --layer-costs       One value per --layers entry, matching route.py semantics:
                      negative = forbidden (no escape copper there, e.g. a
                      soon-to-be-plane inner layer), otherwise a weight in
                      [1.0, 1000] - cheaper layers are filled first and costly
                      layers keep only overflow escapes
  --plane-drop        auto (default) or off. After the signal escape (any
                      method), every SMD ball on a plane net - a net excluded
                      from --nets with >= 6 balls on the part, or an excluded
                      net that already owns a copper zone, is declared in
                      --plane-net-layers, or is a ground or a supply, however
                      few its balls - gets a via
                      immediately: a dog-bone via in a free inter-ball gap,
                      else an exact-checked via-in-pad tap. The plane poured
                      later picks these vias up at fill, so the plane step
                      never has to push a tap through the finished ball field
                      (#360/#424). Per-net counts land in
                      JSON_SUMMARY.plane_drop, and every plane ball left with
                      no copper is named with why in plane_drop.unserved and
                      on the console, the other nets left out of --nets in
                      plane_drop.left_out; KICAD_FANOUT_PLANE_DROP=0/1
                      overrides the flag (the recorded-manifest A/B switch)
  --immovable-refs REF [REF ...]
                      Parts the fanout keeps its vias and escapes off, as if
                      they were locked, separated by spaces or commas
                      (`C17, C31` as place_fanout_clearance prints them); a
                      ref not on the board is an error, exit 1 (#1562).
                      By default it may lay copper on an unlocked 2-pad
                      C/R/FB part, which place_fanout_clearance then moves; name a part that step could not clear and the
                      fanout drops a ball it cannot escape instead (#1521).
                      JSON_SUMMARY.drc_grazes counts the grazes left on parts
                      that step moves as deferred_to_decap (the parts in
                      deferred_parts), included in its total (#1560)
  --add-teardrops     Add teardrop settings to all pads and vias in the output
  --fab-tier {standard,advanced,auto}  JLC fab capability floor (default: auto)
  --fab-overrides FILE  Fab-floor override file overlaying the selected --fab-tier
  --escalation {off,board,fab}, --clearance-ceiling MM, --strict-sizes
                      As on the routing CLIs (see [Fab Tier Options](configuration.md#fab-tier-options));
                      the ceiling caps --clearance and every net class that asks
                      no more than the board's ordinary nets
  --no-fix-drc-settings, --relax-drc-severities, --keep-thermal, --enable-used-layers
                      The post-run DRC-settings writeback, as on the routing CLIs
                      (see [DRC Settings Fixer](#drc-settings-fixer-fix_kicad_drc_settingspy))
```

`--clearance` sets the Default net class for the run; every other class is
read from the board's `.kicad_pro`, as `route.py` reads it, and the escape is
spaced at KiCad's pairwise `max(clearance, class A, class B)` (#1529). That
holds for the copper the fab-floor rescue lays below `--clearance` too: a
class between the two is graded there, and a ball that cannot meet its class
is reported unescaped rather than shipped below it (#1567). A plane drop's
fab-floor retry likewise stops at its net's class (or `.kicad_dru` rule), and
a drop that cannot meet it is left for the plane tap. A `.kicad_dru`
`track_width` rule holds the widths the same way: where it holds nets of the part
above `--track-width`, the whole part is spaced for the widest of them and each
track drawn at its own net's width, unless that leaves more nets without an escape
than leaving those to the route step does (#2084); a plane drop is drawn at the
width the rule asks on the part's layer, and no retry at the fab floor goes
below a rule (#2288). The
output project keeps the classes, or caps each at `min(class, ceiling)` under
`--clearance-ceiling` -- in a chain pass the ceiling, as on the route steps.

Escape stub ends are snapped to the `--grid-step` grid, and the decorative
end-jog is validated against the full obstacle map (foreign pads + tracks +
vias): a jog that would extend into a foreign obstacle is dropped, leaving an
on-grid stub end the router can launch from (issue #149).

A pad or footprint clearance override above `--clearance` is honoured. The
underpad and dog-bone escapes keep their tracks and vias that far from the
part's own balls and from immovable foreign pads, as `qfn_fanout` and the
router's obstacle map do. imx6ulz's U1 declares 0.12 over a 0.1 run, and its
dog-bone escapes used to slide to 0.115 from neighbouring balls (#1317). An
override below `--clearance` leaves `--clearance` in force here.

### Example

```bash
# Generate fanout for the LVDS nets on IC1, its differential pairs side by side
python3 py_router/bga_fanout.py board.kicad_pcb --component IC1 --output fanout.kicad_pcb \
    --nets "*lvds*" --diff-pair-gap 0.127 --primary-escape vertical

# Generate fanout for data nets on U3 with 4 layers
python3 py_router/bga_fanout.py board.kicad_pcb --component U3 --output fanout.kicad_pcb \
    --nets "*DATA*" --layers F.Cu In1.Cu In2.Cu B.Cu
```

### What It Does

Creates escape routing from BGA pads through channels between pad rows:

```
Before:        After:
  o o o          o─┐ o─┐ o─┐
  o o o    =>    o─┘ o─┘ o─┘
  o o o          o── o── o──
```

See [bga_fanout/README.md](../py_router/bga_fanout/README.md) for detailed documentation.

## QFN/QFP Fanout Generator (`qfn_fanout.py`)

Generates the escape copper for a QFN/QFP part: by default (`--method auto`)
the part's lattice on a board with inner copper layers and the stub fanout on
a board without one -- see
[QFN Fanout](../py_router/qfn_fanout/README.md#the-lattice-method---method-lattice).

### Usage

```bash
python3 py_router/qfn_fanout.py input.kicad_pcb --output output.kicad_pcb --component REFERENCE [OPTIONS]

Options:
  --component, -c     Component reference (auto-detected if not specified)
  --method            auto (default: the lattice on a board with a copper layer
                      between its outer two, the stub fanout on a board without
                      one), stubs or lattice (force one); default the
                      KICAD_QFN_METHOD knob, else auto
  --output, -o        Output PCB file (default: kicad_files/qfn_fanout_test.kicad_pcb)
  --layer, -l         Routing layer (default: the layer the component is mounted on)
  --width, --track-width, -w  Track width in mm (default: 0.1)
  --extension         How far past the pad's edge the straight escape runs before
                      a stub may turn, in mm (default: 0.05)
  --clearance         Min clearance to other-net copper in mm (default: the
                      board's Default net-class clearance, else 0.1, capped by
                      --clearance-ceiling). A stub that would graze is
                      cut back; a straight escape that cannot clear is retried
                      at lower clearances when --escalation allows, and
                      dropped only when none clears (#1328)
  --nets, -n          Net patterns to include
  --grid-step         Routing grid step in mm (default: 0.1). Fanned stubs end
                      on this grid so the router gets on-grid terminals; MATCH
                      the --grid-step you pass to route.py
  --escape-method     stub (default) = surface stubs; underpad = drop a
                      through-via just past each pad and escape on an inner layer
                      (issue #164), for crowded fine-pitch edges. With --nets,
                      either method via-drops the interior (under-body) pads the
                      filter selects (stub: after its fan, #1717); unscoped runs
                      never via-drop the exposed/thermal pad (issue #410)
  --via-size          Underpad escape via outer diameter in mm (default: the
                      board's Default net-class via, else 0.45)
  --via-drill         Underpad escape via drill diameter in mm (default: the
                      board's Default net-class drill, else 0.25)
  --via-span TOP BOTTOM, --via-span-type, --hole-to-hole-clearance
                      As on bga_fanout.py above, for the escape vias
  --board-edge-clearance  Min clearance from stub/via copper to the Edge.Cuts
                      outline in mm (default 0 = use --clearance)
  --allow-via-in-pad  Underpad escape: let the escape via overlap its OWN pad
                      (via-in-pad), so a via boxed in on the outward side can
                      stagger inward instead of being dropped. It ALSO enables
                      an inward search along the escape axis that steps by the
                      inter-net stagger -- on a fine-pitch part its later rungs
                      land past the pad edge on the chip side -- and four extra
                      stagger configurations (#846). A via that overlaps its pad
                      is clamped to the pad edge (#202) and needs IPC-4761 Type
                      VII; JSON_SUMMARY reports via_in_pad / via_in_pad_clamped /
                      via_in_pad_offcentre / max_stub_mm.
  --same-net-pad-clearance MM  > 0 forbids via-in-pad (overrides --allow-via-in-pad)
                      and is recorded in the sibling .kicad_pro for later steps;
                      -1 explicitly allows it (#581). Default: the project
                      record, else allowed
  --add-teardrops     Add teardrop settings to all pads and vias in the output
  --power-nets / --power-nets-widths  route.py's power nets and widths (pass
                      the route step's own). A surface stub of such a net, on a
                      pad at least that wide, is laid leg by leg at the net's
                      width wherever that clears everything the stub test
                      checks and every other net's stub, and at --width where it
                      does not (#1318: route.py keeps fanout copper as it is).
                      A pad narrower than the rail keeps --width: that stub ships
                      under width either way. GUI: the route tab's Power Nets /
                      Power Widths fields reach the QFN fanout.
  --fab-tier {standard,advanced,auto}  JLC fab capability floor (default: auto)
  --fab-overrides FILE  Fab-floor override file overlaying the selected --fab-tier
  --escalation, --clearance-ceiling, --strict-sizes, and the DRC-settings flags
                      As on bga_fanout.py above
```

A stub ends on a point of the `--grid-step` grid. Where another net's copper
stands in its way it is cut back along its own lane, one grid point after the
other, so the stubs beside it keep their length (issue #149).

### Example

```bash
# Generate fanout stubs for the nets on U3
python3 py_router/qfn_fanout.py board.kicad_pcb --output fanout.kicad_pcb --component U3 \
    --nets "Net-(U3*)"
```

See [qfn_fanout/README.md](../py_router/qfn_fanout/README.md) for detailed documentation.

## Decap Clearance Repair (`place_fanout_clearance.py`)

The routing chain's step after a BGA fanout: it moves the decoupling caps
(and resistors and ferrite beads, `--cap-prefix`) near a ball field off the
fanout vias and escape copper they now graze. What grazes nothing stays where
the designer put it.
It is the one placement step that writes copper (a via nudge), so it writes the
DRC floor back to the project like a routing step.

```bash
python3 -X utf8 py_placer/place_fanout_clearance.py fanned.kicad_pcb cleared.kicad_pcb \
    --clearance 0.1 --max-displacement 2
python3 -X utf8 py_placer/place_fanout_clearance.py fanned.kicad_pcb cleared.kicad_pcb \
    --intent floorplan.json        # hold the intent's decap limits and cap rotations
```

OUT defaults to `<input>_capcleared.kicad_pcb`. `py_router/place_fanout_clearance.py`
is a forwarder to this script, kept so recorded chains that call the old path
still replay.

- **What moves, and where to.** A part whose pads graze foreign copper goes to
  the clear place that serves it best: the least way from where it stood, the
  least farther from the pins its nets lead to, and for a decoupling cap a place
  where a pad stands on a via of its net, or under a ball of it, whose via will
  reach the pad, for that pad then needs none of its own. Such a pad is worth
  `--capture-radius` (default 2) mm of way from the pin. All four quarter turns
  are tried at once: turned, a pad may land on its own net's via where unturned
  there is only a place farther off, or one it has no way out of. A part that
  grazes nothing is moved only to make room for another.
- **How far.** A cap moves at most `--max-displacement` (default 2 mm), grown
  by `--displacement-growth` up to `--max-displacement-cap` (3 mm) when it
  cannot clear; one that still cannot is reported `Unresolved` for a hand
  fix. A cap no pose clears whose copper TOUCHES another net's where it
  stands (a short, not a graze) is moved to the pose apart from all foreign
  copper that grazes least, named on the `Moved off a short` line; one with
  no such pose is named on the `SHORTED` line (#1563). A route step asked to
  route the net of the copper on that line takes it off the pad and re-routes
  it; what it cannot take is named at the end of its run (see
  [pad contacts](api-routing-config.md#pad-contacts-1680)). A stuck cap whose
  only clear poses are blocked by other movers has them move on, each to a
  clear pose of its own, that one's holder to the next: under an array the parts
  fill the room between the vias, and one finds its place when several move by
  one. They are named on the `Moved to make room` line (result key `made_room`,
  #1681). `--no-rotate` keeps every part's angle;
  `--beneath-only` moves only the passives under a BGA's package and keeps
  them there. `--near REF ...` moves the passives near those parts instead of
  the BGAs' (each part's own box the region a passive is near, nothing held
  beneath): the bus step's way of moving a QFN's decoupling cap off a pad's
  only escape.
- **By its supply pin.** A decoupling cap ends within 2 mm of a supply pin it
  serves, measured from pad edge to pin edge, or, where it stood farther off,
  no farther. Which cap serves which pin is the placement tools' one rule: a
  `C` part between ground and a net that another chip has a supply pin on; one
  between ground and any other pin of a chip (a reference's, a crystal's) is
  held to that pin. Where every clear pose lies too far, another part makes room
  if one can; else the cap clears the copper all the same, at the place that is
  the least too far, and is named with its distance on the
  `Farther than 2 mm from the supply pin` line (result key `far`). A run that
  left a part grazing or a cap too far is compared with the same pass without
  this hold, and the one that leaves fewer parts grazing is kept. A decap limit
  that an `--intent` declares is held in place of the 2 mm.
- **Which parts, and how finely.** A part counts as near a ball field within
  `--near-margin` (1 mm). `--lock PATTERN ...` keeps named parts where they are.
  Poses are tried every `--step` (0.2 mm) and set on the `--grid-step` grid
  (0.1 mm), for at most `--max-passes` (30) passes. The caps keep
  `--board-edge-clearance` from the board's edge (default: the board's own rule
  where it asks for more than 0.55 mm, else 0.55 mm). A via whose size the board does
  not say is taken for `--default-via-size` (0.3 mm). `-v` prints each move.
- **What a move may not do.** A part with a track of its own net
  DEAD-ENDING on one of its pads -- an end on the pad's copper that no other
  segment and no via of the net shares -- is not moved: the track would stay
  where it was, its end on no copper. An end the copper shares (a polyline's
  vertex across the pad, a T, a dog-bone's end at a via in the pad) is no
  such tie, nor is a via on a pad. A held part is still graded with the
  movers: a graze it starts with counts as an initial violation, and stays
  unresolved unless the via nudge frees it -- named on a `HELD` line, and
  in the result's `held` list.
- **Holes.** A cap pad is held off a via's copper at the pair's clearance and
  off its DRILL at the copper-to-hole clearance KiCad grades: the project's
  `min_hole_clearance` (never the fab-floor origin), a `.kicad_dru`
  `hole_clearance` rule where one binds the pair (it replaces the project
  value), or the pad's own clearance override where larger -- on the layers
  the via's barrel joins, as `check_drc` grades it
  (`check_drc.pad_via_hole_required`). A via whose ring is narrower than the
  difference between the two clearances needs the second. A
  `physical_hole_clearance` rule (#2303) holds the pad off the hole of a via of
  its own net too. The run prints the
  value (`Cap pads held off via drills at ...`).
- **Vias.** The last resort for a cap still not clear moves the offending via
  at most 0.6 mm, with a connector back to where it stood. Where the via has no
  room at its own size it is drawn at the next smaller one of the fab tier that
  the board's via rules allow, in its place or beside it, and the run says so.
  It prefers the
  board's own `min_hole_to_hole`, raised to its `hole_to_hole` rules; if nothing clears at that it takes a landing
  at the fab floor rather than leave the via on the part. KiCad fails that hole
  pair, so the part counts as unresolved and the pair is named on the
  `BELOW min_hole_to_hole` line (result key `below_hole_floor`, #1686).
- **Clearance.** Given, `--clearance` is a ceiling: every net class is priced
  at `min(class, value)` and the output project is clamped to it, but for a class that
  asks more than the board's ordinary nets, which keeps its clearance. Omitted,
  each pair is priced at its own net-class clearance and the classes are kept.
  A value below the physical fab floor is pinned up to it with a warning, as on
  the routing CLIs: the advanced rung for the board's layer count (0.1 mm on 2
  layers, 0.09 mm on 4 or more), or the floor in a `--fab-overrides` file. A
  class, `.kicad_dru` rule or pad override the board declares below that floor
  stays as declared.
- **`--intent`.** The intent's decap limits (`decaps.max_distance_mm`,
  `decaps.max_pin_distance_mm`, at error severity) are held: no move takes a
  claim past its limit and further than the board as it stands, unless no
  clear pose keeps it -- then the cap clears the copper anyway and the broken
  claim is named. A gated run that broke a claim or left a cap grazing is
  compared with the same pass without the gate, and the better kept (fewer
  unresolved grazes, then fewer claims made worse). The intent's declared cap
  rotations (`blocks[].rotation`, `rotation_candidates`) are held too. The run
  prints the decap grade before and after.
- **The project.** Written on every exit, a run that moved nothing included
  (#769): the input's `.kicad_pro` carried over, the `--clearance` ceiling
  when given, and the size floors (track, via, drill, ring) of the copper the
  pass laid or moved -- a via it nudged and its connector segments -- and of
  nothing else (#1578). A cap move lays no copper, so a run that only moved
  caps writes no size floor. The copper-to-hole clearance it writes is the one
  the cap pads were held off via drills at, so the project never declares a
  value the moved caps break. `--no-fix-drc-settings` writes none of it and
  carries the input's project through as it was, as on a routing step; in
  the GUI the "Fix DRC settings after routing" box is the same switch.

Exit 0 written (unresolved caps are reported, not failed); 2 unreadable input,
or two intent blocks declaring one part at different angles.

## Deterministic Plan Router (`autoroute.py`)

Routes a whole board with no agent. It reads the board -- its parts, net names, layers
and design rules --, plans a chain of steps from that, runs them, and writes the routed
board with its grade. The plugin's **Auto › Autorouter** sub-tab runs the same script on
a snapshot of the open board. (The other way to route a whole board is the
`/plan-pcb-routing` skill, where an agent plans the chain.)

```bash
# Route a board end to end
python3 py_router/autoroute.py board.kicad_pcb board_routed.kicad_pcb

# Only say what it would do
python3 py_router/autoroute.py board.kicad_pcb board_routed.kicad_pcb --dry-run

# The last command of an agent's chain: close what it left open, and the last steps
python3 py_router/autoroute.py step9_route.kicad_pcb board_finished.kicad_pcb --finish --given board.kicad_pcb
```

**What comes out.** `board_routed.kicad_pcb` with its project, and the folder
`board_routed.kicad_pcb.autoroute/` with each step's board and log. The run ends with its
verdict:

```
AUTOROUTE: shipped step11_ground.kicad_pcb: 0 open, 0 DRC
```

`open` is how many nets are not joined, `DRC` how many violations `check_drc` finds. Lines
after it say what else you should know, when there is something: a net that no order of
routing closes and what shuts it in, a supply that ended in tracks narrower than asked. It
exits 0 when a board ships, open nets or not, so read the line; 1 when none did.

**You may stop it at any time** (Ctrl-C, a time limit, the tab's *Stop*). From the first route
pass that is kept on the best board so far stands at the output, with its project and its
rules, and a better one takes its place as soon as there is one. What such a board lacks is
the last steps (7. to 15. below), or some of them.

**What to look at before you order the board.** "0 open, 0 DRC" says that every net is joined and that
no rule in the project is broken; it does not say that the copper does its work. We looked at every board
of our collection beside its designer's (#2321). What came of that is in the steps above; these things
still need your eye:

- **What carries a current.** The run tells it from the circuit: from a socket through the fuse, the
  switch and the measuring resistor to the supply, a converter's coil, a motor's lines. How MUCH current
  it does not know: it draws such a line as wide as its room allows, up to 3 mm. Record the currents
  (`/analyze-power-nets` finds them in the datasheets) or give the net a class with its width, and
  `check_power_drop.py` tells the drop.
- **Isolated parts.** Ground and tracks keep to their own side of an optocoupler, an isolator, a relay, a
  transformer or an isolated converter where the circuit shows the barrier; the run names the parts it saw
  and how far apart it keeps the two sides. Check both. Where it missed one, draw a rule area that lets
  no copper in: it is obeyed.
- **A high voltage is known only by its net's name or the board's record.** A net called `+180V`, `120VAC` or
  `AC_L_IN` gets the distance its voltage asks by itself, and so does what a relay, a triac or a fuse leads it
  on to; the run names them all. A net called `HV` does not, unless a capacitor or a fuse on it says for how
  many volts it is made: the run names it, and you give it a net class with the clearance it needs, more than
  the Default class's. Every run keeps that, and the last lines name any net that did not close at it.
- **The width of a radio line** is that of your net class or of a recorded impedance, else 50 ohm by the
  stackup in the file ([how](crystals-and-antennas.md#how-wide-the-line-to-an-antenna-is)): give the board
  the stackup your fab builds it with. A board of four layers and more without one gives no width: there
  the line stays as narrow as a signal.
- **A capacitor stays where you put it**, or moves a little: whether it is the right one for its pin it
  cannot tell.

**What it does to your board, unless you say otherwise:**

- **It moves parts**: a fine-pitch QFN/QFP by at most 0.05 mm on each axis onto the
  routing grid, and small parts by a ball array off the array's escape vias.
  `--keep-placement` holds every part where it is.
- **It routes at a fab's standard limits**, not at your net classes: every class above
  them is capped, in the output project too, and a net that cannot complete goes on down
  to the fab's floor. But a net class that asks more clearance than the board's ordinary
  nets, for a high voltage or a power input, keeps it, and the last lines name each net
  that did not close at that distance, how near it comes and beside what. They say too which
  rules were relaxed and how far, and what KiCad finds by the rules your board came with.
  `--board-rules` keeps your board's own rules and its project as they are.
- **It pours copper**: ground and the largest supply on inner layers before it routes
  (ground on the back of a 2-layer board), further supplies and ground on every other
  layer after.

**What it does not do:** draw tracks at an impedance, place
ground vias beside the vias of single signals, stitch pours together, or keep copper out
from under screw heads. For the screw heads write the keep-outs first
([`add_rule_area.py --mounting-holes`](#rule-area-writer-add_rule_areapy)) and give it
that board; where a board needs one of the others, use the `/plan-pcb-routing` skill or
the tools themselves. What the board declares it obeys: its `.kicad_dru` rules, its
keep-out areas, the keep-away rules of its [design brief](design-brief.md), locked copper.

### Options

```bash
python3 py_router/autoroute.py input.kicad_pcb output.kicad_pcb [OPTIONS]

Options:
  --dry-run          Print what it read off the board (AUTOROUTE_ANALYSIS) and the
                     steps it would run (AUTOROUTE_PLAN), and exit
  --finish           Run step 6 and the last steps (7 to 15) on a board another
                     chain has already prepared and routed: the planes are read
                     from the board's pours (not its teardrops), and the input
                     board is graded first; a route pass runs only while it has
                     a net open and ships only where it beats it. route.py works
                     on the nets still open, but like any route step it may rip
                     and reroute existing copper and runs its plane finalize
  --given BOARD      With --finish: the board that chain started from. Its own
                     tracks stay as they are drawn and what is locked on it stays
                     locked; every other track may be straightened, the bus
                     step's locks come off, and a differential pair that chain
                     laid gives way where it keeps an open net from its only way.
                     Without it every track of the input is taken for the user's
                     own, and none is straightened or taken up
  --effort-factor F  A route pass after the first starts only while the router
                     iterations spent, plus the last pass's again, stay within
                     F times the first pass's (default 2; a finite number >= 0).
                     A forecast, not a cap: a pass that starts runs to its
                     end. Iterations are the JSON_SUMMARY total_iterations the
                     router reproduces exactly, so the same board always gets
                     the same passes; a pass that reports none starts no other.
  --plane-layer-cost C  The --layer-costs entry of every inner plane layer in
                     the fanout and diff pair steps, and of the ground planes in
                     the first route pass. Negative
                     (default -1) keeps signals off the planes, so each stays
                     a solid reference for the layers next to it, and only the
                     later route passes may cross them, at 3.0; a positive
                     price lets every step cross them, trading reference
                     integrity for routability. After a kept bus step, whose lanes cross
                     the planes, a negative price is 3.0 in every step that
                     follows, and 6.0 on the ground planes in the route passes.
  --board-rules      Keep the board's own declared rules: its Default
                     net class's clearance, track width, via and diff-pair
                     gap/width, each held at its Board Setup minimums (the via
                     grown to the minimum annular ring), every other class at
                     its own clearance and track width (route.py
                     --class-track-widths), and a net that cannot complete there
                     narrowed only down to those minimums (--escalation
                     board), as the skill routes the user's own rules. One
                     that needs less stays open and is named with the rule;
                     the board ships with the project it came with.
  --net-priority GLOB:N [GLOB:N ...]
                     Every route step's route.py --net-priority: the nets
                     a glob names (priority N, default 0) are routed earlier
                     and ripped later the higher N is; rip-up stays on for
                     every net (see net-ordering.md).
  --floor-first      Start every step at the fab floor (the deepest tier)
                     instead of the standard tier with the floor below it
                     (#1522). Not with --board-rules.
  --keep-placement   No step moves a part: the decap step, which moves
                     decoupling caps off the fanout copper, is not run, nor
                     the align step, which nudges a fine-pitch part onto the
                     0.1 mm grid (the board then routes on 0.05 mm), nor the
                     bus step (--bus-step), which moves the parts by its arrays.
  --bus-step, --no-bus-step
                     EXPERIMENTAL: on a board with a ball array, route the
                     buses the bus step (awx/route_bus.py) finds whole, after
                     the planes and before every fanout (2a.), the steps
                     after a kept bus step running with the bus chain's
                     settings (awx_settings.CHAIN_ENV). Off by default
                     (--no-bus-step)
  --bus-step-too     EXPERIMENTAL: the chain runs without the bus step, and
                     on a board with a bus once more with it, the better
                     board shipping (15.): about three times as long
  --no-match-lengths
                     Leave out the step that matches the nets of a length rule
                     and of a DDR memory, and the two lines of a fast pair, on
                     the finished board (9.)
  --same-net-pad-clearance MM
                     The steps keep their vias this far (edge to edge) from
                     same-net SMD pads and paste openings: > 0 is no
                     via-in-pad, -1 allows it even where the board has a
                     clearance recorded (#581). Without it the recorded value
                     holds, and with none via-in-pad is allowed. Exempt: the
                     thermal array under an exposed pad (#2063). A QFN or BGA
                     fan-out can set a via under a nearby part's paste and does
                     not guarantee the gap. Check the final copper and paste as
                     well as the FAB NOTEs. Only eligible new vias in a KiCad 10
                     file are marked filled and capped. The value is recorded
                     with the output. Give a fresh output: an input inside the
                     output's own .autoroute folder is deleted.
  --write-fill       Write the shipped board with its zones filled by KiCad's
                     own ZONE_FILLER (needs KiCad's python), so it reads no
                     phantom plane opens when opened or graded before a
                     refill -- route.py's --write-fill (#910), applied to the
                     board autoroute ships.
```

### The steps

It makes the same kinds of choices the plan-pcb-routing skill asks an agent
to make, and runs each step as its own process in `<output>.autoroute/`:

1. **Design rules**, as the plan-pcb-routing skill sizes a chain on
   aspirational rules (#2021): a ladder of size rungs, each strictly narrower
   than the one before -- the standard fab tier, then the fab floor (the
   deepest tier: 0.09 mm clearance on 4+ layers, 0.10 on 2). A net class above
   them is taken as aspirational, as the skill takes a stock class, unless it asks
   more clearance than the board's ordinary nets, a tenth more at least: that is a
   statement about its nets, a high voltage or a power input, and it keeps its clearance
   in every step, the pours included, and in the project that ships (`fab_tiers.asks_more`;
   the bus step, which lays all its lanes at one clearance, is given that of its lanes' class);
   `--board-rules` [keeps the board's own rules](configuration.md#the-boards-own-rules---escalation-board)
   instead: its first rung is what the Default class draws with, and where Board Setup
   allows a thinner track or a smaller via than that a second, `least`, is those, at the
   same clearance --
   with the working via and the fine via for fine-pitch escapes
   (`list_nets.read_design_rules`). A board's own `.kicad_dru` holds every
   rung -- the first then named `rules` -- the pair width and gap, the via and
   the fine via at what its custom rules hold every net to
   (`autoroute.custom_rule_floors`): the narrowest `track_width` minimum a
   custom rule sets for every net on every layer the signals take (not an
   inner plane, whose own minimum no signal is drawn at), the clearance of the
   layer rules when they cover every copper layer, and the via rules; a rung
   held to the one above it goes. A fanout draws at the widest per-layer floor
   (`fanout_track`), and leaves to the route step a net whose own rule is above
   the width it draws (`design_rules.hold_fanout_nets`).
   Every step starts at the first rung, its
   clearance passed as `--clearance-ceiling`, and each step's own escalation
   (route.py's `--fab-tier auto --escalation fab`) narrows a net that cannot
   complete there and reports it in `design_rules`. A fanout steps down to
   the floor (3.) and the route step to each narrower rung (6.).
   `--floor-first` starts every step at the fab floor instead (#1522).

1b. **Align** (the `align` row): a four-sided part at 0.5 mm pitch or finer whose pin rows
   stand off the 0.1 mm grid is moved onto it, by at most 0.05 mm on each axis
   (`place_pose.py`). Its escapes then end on the grid, and the board routes on 0.1 mm
   instead of 0.05, a quarter of the cells. Not for a part turned to another angle than
   90 degrees, or with a pitch that is no whole number of 0.1 mm steps: with one such
   part, or a grid array at 0.5 mm or finer, the board routes on 0.05 mm
   (`autoroute.lattice_plan`). Pins within 0.005 mm of a line count as on it.

   Each part that needs a line of the grid is moved so, by itself and before anything is
   laid (`autoroute.room_moves`):

   - *a part with no room beside the way out of its pins* (`autoroute.pin_ways`): a track
     out of a 0.2 mm pin at 0.4 mm pitch, 0.2 mm wide at 0.2 mm clearance, has the pin's
     own middle and nothing beside it, so a pin a hundredth of a millimetre off the grid
     has no way;
   - *a ball array* (`autoroute.channel_rooms`): every ball is escaped to a via a half
     pitch off it on each axis, so the channel between two neighbouring vias runs along a
     ball row or column with a spare of (pitch - via - track - 2 x clearance) / 2 either
     side of its middle, 0.025 mm for 0.45 mm vias at 0.8 mm and 0.1/0.1 mm. Every channel
     lies as far off the grid as the balls do, so an array a few hundredths of a millimetre
     off it closes its whole field. One with no spare at all is left as it is.

   **What stands beneath a shifted array goes along with it** (`autoroute.beneath`), and a
   small part beside one that it would touch does too (`autoroute.shift_parts`). A designer
   sets an array's capacitors between its vias, a few hundredths of a millimetre from them;
   shifted alone, an array with 48 parts beneath it had no room left for a bus at sizes it
   had had room at.

   On a board that routes on 0.05 mm they go onto that grid, by 0.025 mm at most. A part
   another one stands too near to, one that may not move, goes to the line on its other side,
   and where that is refused too it stays. `--keep-placement`, a locked part and one with copper on its pads
   stay as well; where that is a fine-pitch part or an array off the 0.1 mm grid, the board
   routes on 0.05 mm.

   Where the tracks lie farther apart on the 0.1 mm grid than on the other, 0.25 mm wide at
   0.2 mm clearance every 0.5 mm instead of 0.45, only the first route pass goes by it, with
   every net to route, and the passes after it by the 0.05 mm grid (`autoroute.later_grid`).
   So it is on a board of more than 300 nets that routes on 0.05 mm (`autoroute.first_grid`),
   in the first pass at every size, which routes all nets anew: one row of pins whose pitch is
   no whole number of 0.1 mm steps is enough to put a board on the fine grid, and the plan of
   all its nets took five to twenty minutes there. On the coarse grid it takes a third of it,
   and what it leaves open has the fine grid in the next pass.

2. **Planes first**: on 4+ layer boards, the fewest inner layers that put a
   plane next to every signal layer, so each signal layer has a reference:
   In1+In2 on 4 layers, In1+In4 on 6, In1+In3+In6 on 8
   (`autoroute.plane_layers`). The first is GND, the second the dominant rail
   (when one reaches 10 pads), any others GND again. A rail with balls on two
   ball arrays, 5 of them or more (`SHARED_RAIL_BALLS`, one more than the
   four a reference has at most there) -- the supply of what runs between the
   arrays, a memory's and its controller's I/O bank -- is poured as a REGION
   of the dominant rail's layer (`autoroute.shared_rails`; route_planes'
   split, the dominant rail the layer's sheet): a via under each ball joins
   it, where tracks would need ways out of both arrays and across the field
   between them, the room the signals between the arrays need. Signals are kept off
   the ground planes until the route step's second pass, off the supplies' layer until
   the route step (`--plane-layer-cost`, 6.). GND on B.Cu on 2-layer
   boards, where the pour is an outer layer the signals share. Another ground with as many
   pads as designers pour a supply from has
   [its part of the ground's layers](route-plane.md#a-second-ground-gets-its-part-of-the-board). A rail poured
   here is a supply the board file declares, by its name or by power pins of two
   parts ([what a net is](#what-a-net-is-a-ground-a-supply-a-reference)); one
   that only its parts tell gets its pour on the finished board (7.).

2a. **Buses** (experimental, off by default; with `--bus-step`, the Autorouter tab's *Bus
   step*: *From the start*, and in the second chain of 15.). On a board with a ball array,
   the buses that `awx/route_bus.py --find` prints at the chain's sizes are routed
   whole, in one call on the poured board, before any fanout. What a bus is, what
   the step needs and how long it takes: [Bus Routing](bus-routing.md).

   *Sizes:* the chain's clearance as a ceiling, every class clamped to it as on the
   route steps; its track, for the lanes and the escapes; its via. Where one of the
   buses' arrays is at 0.65 mm or finer, the fine via instead, and with it the
   clearance and track of the fab that drills it (the last size rung: 0.1 mm both on
   two layers, 0.09 and 0.1 mm on more): beside those vias wider lanes find no
   room. With `--board-rules` no class is clamped: the step lays every lane at one
   clearance, so it takes the widest that a net class declares for a net with a pad
   on the ball arrays. And it takes the least track and via that the board allows, the
   last size it would come down to (`--escalation board`), from the start: so do
   designers in an array, whatever the class says, and a class's 0.6 or 0.8 mm via leaves
   no track beside it there.

   *Kept* when it laid copper on an array it serves, and the board it hands on has
   no violation more than the board before it (a net's length or skew rule aside: that is
   the last steps' to see to, 9.) and ranks no lower (open nets, then
   violations). Its lanes are then protected (#521) and locked, and its arrays are
   not fanned out again. A bus whose process failed, and each net of the buses still
   open, are named in the step's result; the steps after it route them.

   *Not kept,* failed or not run, the chain goes on from the board before it and
   fans the arrays out as in step 3. It is not run without `ortools`, nor with
   `--keep-placement`: the plan's bus row says so. A board with no bus has no such
   row.

   Once the step is kept, every step after it runs with the bus chain's settings
   (`awx_settings.CHAIN_ENV`, said as the `bus_chain` decision): a rung's second
   route pass may rip any copper the first laid, from a 3,000,000-iteration budget.
   A setting the environment already gives is kept as it is.
   `awx/chain_after_bus.py` runs that same chain on a board a bus step has already
   routed.

3. **Fanout**: the part's shape is read from its copper pads, in its own
   frame, one land per pin, with each exposed pad set aside together with the
   pads under it, and each marker (a net-less pad unlike the part's commonest
   pad, such as a BGA's corner outline pads). A grid array (no exposed pad, at least three
   rows and three columns of three or more pads, each axis on a regular
   lattice, the two pitches within 2x of each other, with interior pads) gets
   `bga_fanout.py` when it is more than two rows deep or at 0.5 mm or finer, but not
   where it fills the board to its edge, less than two rows from it on every side: those
   are the contacts by which a module is soldered onto another board, there is no ground
   round them to escape to, and they are routed from their pads;
   a four-sided perimeter package (pads on all four edges, any others within
   1.5 pitches of an edge: an aQFN's second ring, corner pads set in) gets
   `qfn_fanout.py` at 0.5 mm or finer, or above 40 pads at 0.8 mm or finer.
   A dense board-to-board mezzanine (a CM4/CM5's: 200 or more surface pads on
   at most four lines, 0.4 mm along them) gets `qfn_fanout.py` with the
   under-pad method and via-in-pad, as the plan-pcb-routing skill does.
   On a board with differential pairs a chip that needs no fanout gets one for the
   lines of its crystal alone, so that they lie before the pairs
   ([why](crystals-and-antennas.md#the-lines-of-a-crystal-and-of-a-radio-come-first)).
   The pitch is measured along a pad row (each axis of a grid separately; the
   finer one counts). A two-row part (DFN, a connector), a part whose pads
   form neither shape (a mezzanine aside), a through-hole part other than a PGA, and any
   connector, socket, header or magnetics by footprint name
   (`autoroute.NOT_FANOUT_NAMES`) is not fanned out. Plane nets are excluded, but at a
   mezzanine with `--board-rules`: its ground pins get their vias with the signals', for
   between two fast pairs laid first there is no room left for one, and no later step has
   a finer via then.
   An array the kept bus step laid copper on is not fanned out again, and
   every fanout also excludes the nets the bus step handed on protected.
   Its differential pairs that no bus has the step has led out itself, side by
   side, before it laid a bus, and the pair step goes on from there. One it
   could not lead out so it served with a via beside each ball, and from two
   vias inside a ball field the pair step finds no room to start a coupled pair:
   those escapes are taken up and the balls fanned out again first, with
   `bga_fanout --diff-pairs`, every part held (`--immovable-refs`) and
   without the dogbone method (the step's own escape over again). A pair it
   cannot escape whole -- a ball dropped, or its copper in a violation --
   keeps the bus step's escapes, and the rest are fanned out again without it.
   A part that drops escapes or leaves grazes at the first size rung is
   retried at the fab floor, as the skill retries a fanout at the
   manufacturing floor (its writeback then puts the floor into the project
   the later steps read), then with the fine via
   (BGA), then with the dogbone (BGA) or under-pad (QFN) method, keeping the
   attempt that escaped most, then grazed least (`drc_grazes`, less what the
   decap step clears, #1685).
   BGA escapes take the same layer costs as the route step.
4. **Decaps**: `place_fanout_clearance.py` once, after the fanouts, with the
   chain's clearance as its ceiling, or with none under `--board-rules`, so that
   every net class keeps its own (and `--no-fix-drc-settings`, so that the project
   does). After a
   kept bus step it moves only the parts by the ball arrays the chain itself
   fanned out (`--near`), and does not run when the bus step served every
   ball array: the parts by an array the bus step served stay where its
   escapes and its walled-ball check left them. A decoupling
   cap ends within 2 mm of its supply pin, or no farther from it than it stood;
   the step's result names one with no clear place there. A 2-pad
   C/R/FB part it leaves shorted to a BGA's fanout copper (a `short: true`
   pad-via or pad-segment item of `check_drc`, the copper on a net of that
   BGA's balls) is held in a re-fan of that BGA from the board it was fanned
   on (`bga_fanout.py --immovable-refs`, its whole retry ladder), every later
   fanout replayed at the rung it was accepted at, and
   `place_fanout_clearance.py` runs again. The board with fewer shorts, then
   fewer dropped escapes, is kept; a dropped ball is routed from the bare ball
   by the route step (#1521).
5. **Diff pairs**: name-detected pairs routed first with `route_diff.py`, but
   for a pair the bus step handed on routed. A
   pair net the step leaves in a track or via DRC violation (by `check_drc`,
   against the board before the step) is ripped and routed again on its own with
   `route.py --force-reroute`, single-ended, named exactly where that name
   selects it alone (`route_diff.py` records the pairs it routes protected,
   #521, and only an exact name lifts that); a net that route lays no copper
   for keeps its pair copper. What its single-ended fallback laid for a pair
   it could not couple is taken up (by uuid against the step's input, an
   earlier step's escapes kept): the route step routes those members with
   every other net. Laid first, one at a time, such a member ran along an edge
   connector's finger row just past the fingers' inner ends and sealed their
   only exits.
6. **Route**: `route.py` over every net, **all of them planned together before one
   is laid** ([All nets planned together](planning-together.md)): every net has a way
   beside all the others' before the first is laid, the supplies' first, at their
   width, then the signals' round them.

   The grounds and every supply are power nets, each asked the widest width the
   board asks of it (a recorded
   request, its non-Default class's width, a traced current through the
   analyze-power-nets table) and at least 0.3 mm (`autoroute.rail_widths`); a finer
   grid serves fine-pitch parts, deeper rip-up
   congested boards; the members of any pair `route_diff.py` could not couple
   are rippable, so the stubs it left do not block their partners. The first
   pass keeps signals off the ground planes, which take the vias of the grounds' own
   pads in the same plan; while nets stay open, a second one on
   its result
   may cross them at 3.0 (`autoroute.PLANE_FALLBACK_COST`), so a plane carries
   only what could not route without it. An inner layer whose pours are supplies'
   alone is open to both passes at 2.5 (`autoroute.SUPPLY_LAYER_COST`): a track
   cuts that pour, and what it parts from it is joined again by the pass that laid
   it. Shut, it left the signals of a four-layer board its two faces; at that price
   they have a twelfth fewer vias, with as much of their track inside as on the
   typical designer's board. The fanouts and the pairs step keep off it still. After a
   kept bus step every step
   prices the planes at 3.0, the first pass too (`autoroute.costs_after_bus`):
   the bus step's lanes cross the planes, and it hands on balls whose only way
   out does. The route passes then have the ground planes at 6.0
   (`autoroute.GROUND_AFTER_BUS_COST`), but for those of the
   narrower sizes. While nets stay open, and a board with a bus has been through 14.,
   each narrower size rung has its turn
   (`route_floor`, or `route_least` with `--board-rules`). With `--board-rules` the first
   pass before it is a light one where its plan leaves more than a tenth of the nets,
   or more than twelve, without a route (`KICAD_PLAN_LEAVES`): it lays what the plan has, asks once for the
   others, and the least sizes go on from its board. In a rung the supplies give way too: one
   that only the 0.3 mm makes wider than the other nets is laid as narrow as they are, and a
   board that has no narrower sizes has a pass for that alone, from the best board on
   (`route_narrow_on`, `autoroute.supplies_give_way`). The finishing step asks for their full width again. And on a board with a net
   class that asks more than the board's ordinary nets one after them all, `route_classes`: the
   finest sizes again, the nets of such classes no farther off than any other
   (`--net-clearances`). Before the whole board goes to a finer size those nets alone come
   nearer whose distance closes an open net's way, its own or that of a net beside it
   (`route_nearer`): one pass from the best board at its own sizes, for which
   `ways_on.whose_distance` names the nets in seconds. The later passes from the best board
   (`route_on`, `route_last`, and the one the finest sizes begin with) take the nets it names too; only the
   board routed anew, or one where it names none, has all of them near. Every other net of such a class
   keeps its distance, and what the class asks stays a price for those that need not
   (`--keep-away`), so they come nearer in the gap that asks for it and not all along
   their way. The supplies laid into their pours afterwards keep the classes' distance;
   one that finds no way so is laid nearer, alone. What closes only so is named in the last lines, how near it
   comes and beside what (`nearer_than_class` in the summary). Each rung begins with a pass
   from the best board so far (`route_floor_on`), where one of the nets still open has
   a way there at these sizes (`ways_on.ways_from`, asked in seconds): the pass joins it
   in the time of a second pass, and every other net keeps the wider sizes. After one
   that joined half of the open nets or more, another goes on from what it laid (its row
   stands under the first's); after one that joined none though a net had its way, one
   with the ground round that net's pads cleared (below). Where no net has a way, or one
   stays open all the same, the whole step
   is routed again from the board it started on (two passes, all layers of planes
   forbidden to the first), the
   skill's congestion escalation; a narrower rung ships only when it ranks above the
   best board so far. The supplies' own layer is a plane there too, because a net left
   open may need that ground empty -- unless the plan says otherwise: it is asked both
   ways, and where it leaves fewer nets out with that layer open, both
   passes have it at 2.5 as the first sizes do. The log names the choice and both
   numbers. Where the plan leaves out over six nets more than are open even so, the
   step would end by that plan (`KICAD_PLAN_ANEW`), and is not run. A rung that would route exactly as the one before it
   is not run (`autoroute.rung_repeats`): with the same track, the rungs
   differ only in their ceiling, which route.py reads as min(class, ceiling),
   so when every net class of the step's starting project, the Default class
   included, is already at or under both rungs' clearance the narrower rung
   would lay the same copper; its passes are skipped and say why. It repeats
   only when its passes run with the arguments the rung before ran with, but
   the ceiling. Before another pass, on whichever sizes, the nets still open are
   asked whether they have a way at all (`ways_on.no_way`, a second or so): on the
   board the step started from, past only what no pass moves -- pads, keep-outs,
   the board's edge, locked copper, that of pairs and of nets with a pour, and what
   the board's `.kicad_dru` keeps the net itself from -- at
   the finest sizes any pass runs at. Where none has, no order of routing closes
   the board, and the passes end -- once the other pads of such a net are joined
   (`ways_on.still_apart`); each such net is named with why (`R1.1 at (4.50, 5.00)
   stands in the no-tracks area of U3`, `U8.20 at ... and R33.2 at ... have no layer in
   common, and the rule 'flat' allows the net no via`). When the board's `.kicad_dru` keeps groups of nets
   apart (`list_nets.py --route-groups`), each pass is one `route.py` call
   per group, each from the board the one before laid (`route`, `route_g2`,
   ... under the pass's row), its router iterations summed for the effort
   budget and the pass graded and kept as one. The first call lays the switch nodes of
   converters, where a later group has any: the calls before that group's knew nothing of
   the short way such a net needs.

   A pass that goes on from a board with nets open gives a net that other tracks shut in
   the ground round its pads: what the chain has laid within 2 mm of them is taken up
   (`routing_defaults.GIVE_WAY_REACH`), where the net has its way then, and the pass
   plans it all together with that net. The router alone lifts one net at a time for
   another, and round such a pad several have to move at once. So begin the second pass
   of every rung, the standard sizes' too, the one a narrower rung begins with, and the
   first of `--finish`. Where there is nothing to take up, the second pass goes on from
   the board as it stands. Where no net left open has a way, on that board or with ground
   taken up, there is no second pass: it would lay the same tracks once more.

   Every pass but the first counts only with fewer open nets than the best board has, and
   begins with a plan of all its nets together, made in seconds. Where that leaves more
   nets than were open with a way only over ground another route keeps, the pass ends
   there: nothing after the plan adds ground. Its row says so (`ended by its own plan`).
   Where that was a pass with the ground of several shut-in nets cleared, at the first
   sizes or among the last passes (below), they are taken one after the other, the one
   with the least to take up first, eight at most (`routing_defaults.PLAN_ASKED`): the plan
   is asked, in seconds, with the ground of that one alone cleared, and the first with
   which it leaves fewer nets open than are has the pass. Where none does, the second pass
   goes on from the board as it stands.

   No pass moves a routed differential pair. But a pair is not worth a net: where one
   has a way from the best board only without the stretch of a pair round a pad of its
   own, what lies within 2 mm of that pad is taken up (`routing_defaults.GIVE_WAY_REACH`),
   and the pass joins the pair's two lines there with every other net. The pair stays
   coupled elsewhere. Where a narrower rung begins that is done only for a net that no
   order of routing joins with the pair in place; otherwise the step laid anew has its
   turn first.

   When every pass is done, two more go on from the best board so, where a net is still
   open: `route_on` with the ground round its pads cleared, and `route_last`, from the
   best board then, where a pair gives way for any net. With a net open even so, a pair
   is given up whole, its two nets routed as single ones, for one last pass from the
   best board (`route_unpaired`): a pair takes room along its whole way, not only round
   one pad. Which pair, the plan of that pass says, asked of each in seconds
   (`autoroute.Chain.plan_leaves`): the one without which it leaves the fewest nets
   open, and fewer than are; without such a pair there is no such pass, nor where it
   takes what is open for joined with every pair in place: it does not see then what
   keeps it open, and no pair is given up for its word. A pass that joins fewer than the
   plan said is the last one for that reason too. Of more than two
   it is first asked without the lot of them: where every net stays open then, no one of
   them helps. Of more than eight it is asked by halves, until so few are left. Where no
   pair helps on the best board, that of another size with as many nets open is asked:
   other nets are open there, and a pair may stand in the way of those. Never a pair
   with a track of the given board or a locked one, nor one recorded as matched in
   length or with an impedance, nor a fast one: the strobe or the clock of a memory,
   PCIe, USB 3, MIPI, Ethernet and the like, by the record or by what its nets, its
   pins and its connectors are called (`fast_nets.fast_pairs`), and USB 2 where none
   of them says that it runs at full speed only (`FS`). Laid as two single
   tracks such a pair does no work, so a net stays open rather, and the run says for
   which pairs. The run's last lines name the pair and how much of it
   still runs side by side. A board for which a pair gave way, whole or in part, ships
   only with fewer nets open. Where these passes together joined half of the open nets
   or more, all three have another turn.
7. **The supplies that lie in tracks** (`autoroute.lay_supplies`), on the finished
   board of four layers and more: `supply_blocks.py` gives each supply designers
   would pour (`poured_supplies.py`: 17 pads on four layers, 10 on six, 6 on
   eight; no reference, nothing two flat groups of tracks join) and that has no
   pour a block of an inner layer without a ground pour: an octagon round each
   group of its pads and corridors between what hangs together of them, through
   the room the finished copper leaves, as far off it as KiCad's filler will keep
   that supply's pour: by the board's own clearance rules between two nets, a pad's
   own clearance and the hole clearance too. Its own plated pins, a plug's by which its
   current comes in among them, are in the others' way alone. A layer that is one supply's sheet may be
   cut into: the block parts the sheet's vias inside it and behind it. What it
   costs is the track that joins those again and the supply's pads it does not
   reach; it lies on the layer where that is least, and only where it is less
   than the supply's own tracks. Then `route.py` lays those supplies
   alone again, nearly every pad into the pour by a via of its own, the nets
   poured before with them, nothing else touched (`--max-ripup 0`). The board is
   kept where neither its open nets nor its violations grow; a supply that was whole
   in its tracks and ends open with its pour keeps its tracks. It takes more vias
   than tracks did, as a designer's supplies do. A supply that is open still, a pad
   in a ball array as a rule whose one place for a via a signal crosses, is asked for
   once more, alone, and that signal may be taken up for it and laid again round the
   via; kept only with fewer nets open and no violation more. Where a net is still open then, the
   best board of the other sizes goes through this step too, when fewer of its open
   nets are ones the step cannot join, and the board with fewer nets open ships
   (`autoroute.ship_by_supplies`).
7a. **The small vias: their holes** (`autoroute.grow_small_vias`, `grow_vias.py --holes-only`). A
   fab prices the whole board by its finest hole, and a hole of 0.15 mm in a thick board can
   hardly be plated. A step that finds no room for the via the run asks for lays a smaller
   one, and what stood in its way is often drawn elsewhere, or gone, by now. So each of those gets
   the hole of the fab's standard class (0.2 mm) where there is room. One that has none steps
   aside by up to 0.3 mm, to the nearest place that has it, and its tracks are led on to it; most
   lack a few hundredths of a millimetre. A hole that the edge of a soldered pad cuts steps
   aside in the same way, whole into the pad where the via's middle lies in it, else in or
   clear of it, whichever is nearer: solder runs down a hole at the edge of its pad. A via
   keeps every clearance KiCad grades it at, the openings of the solder mask, and the pours of
   other nets whole. One in a pad stays in its pad; the two vias of a pair move together or not at
   all; the board's own stay as they are, and none moves on a net whose length or shape was
   asked for. Step 8 comes after it, for that one leads the tracks to the middles of the vias and
   draws them close round the others. The copper round the holes waits for 11a.
8. **The last look at the tracks: the stairs taken out, each end in the middle**
   (`autoroute.pull_straight`, `pull_straight.py`): a lane
   that goes along and aside is drawn in small steps wherever others lie beside
   it, for it was laid in the room there was and stepped where its neighbour
   stepped. A straight run and a diagonal are as long, and with every net laid
   none needs the room any more. The route step's smoothing asks the tracks that
   step laid, each once, and leaves the stairs round a fine-pitch part alone, for a
   pin that waits for its copper may need the room for a via; this step asks every
   track, the bus step's lanes
   among them, again and again until none moves: the outermost lane of a bus has
   room first, then the next. A way changes for one that is shorter, or as long
   with fewer corners, clear of all that the router keeps clear of, and never
   where it would cut another net's pour in two, though another layer may join the
   parts. Only a pad that has no copper
   of its net yet keeps the room round it, for one via with a track beside it.
   And each track ends in the middle of its pad or via: the track itself drawn on to
   it, moved over with its corner, or led on in the pad by a piece or two. In a via
   that is its very middle, as KiCad's own check `track_not_centered_on_via` asks (a
   project ignores it unless told otherwise), also for a track that ends just outside
   and touches the via by its side alone; in a pad an end within 0.05 mm that no
   move reaches stays.
   A corner that stays square, because the whole way across is not free, is cut at 45
   degrees as far from it as is clear, of a bundle the inner one first, the two tracks
   of a pair together: the boards that people draw have hardly any square corner, and a
   board may ask for none by a rule (`track_angle`).
   And a line stands off a soldered pin that it passes. Pulled straight it leans on what it
   goes round, at the least distance the rules allow, and beside a pin that is soldered in by hand
   or on a wave that is where solder bridges; designers pass one such pin in twenty-five
   nearer than 0.2 mm. So a single line is moved aside, square to itself, until it is 0.3 mm
   off, or as far as leaves it as much room on its other side; the tracks before and after it
   grow or shrink at the corner, so that no corner comes. It costs a few hundredths of a
   millimetre a pin.
   Before all that every track that runs on past what it joins is cut back to it (KiCad's
   `track_dangling`), and a way that leads nowhere goes whole, but on a net with a pad
   still open.
   None is left at an odd angle, however short: a piece at no multiple of 45 degrees
   counts as long as the way at 0, 45 and 90 it should be, so that such a way is taken
   for it; the last bits to a middle off the grid that no pull reaches go where they join
   nothing and are drawn at such angles otherwise. What has no clear way is said
   (`odd_left`).
   The two tracks of a pair are
   pulled together where they run side by side, both or neither, at the gap they
   have (laid on a grid they stand a little farther apart on a diagonal, or at the
   tip of a bend, than on a straight: a new piece has the gap of most of their way);
   elsewhere either by itself, where the two come out no farther apart, no
   nearer than their class, a rule of the board or a tuning profile asks and no
   more different in length. Vias and joints stay, and so does the copper whose shape was asked for:
   tracks of the board the run was given (`--given`), matched groups, nets of a
   declared impedance, nets that keep to a length or skew rule of the board now, and
   tracks in their own net's pour. The board is kept where neither its open nets nor its
   violations grow. A `route.py` run by hand ends with the same look at the tracks it
   laid; the autorouter's own route steps leave it to this one, as a route step given
   `--defer-audits` leaves it to a later one.
9. **The lengths matched** (`autoroute.match_lengths`, `match_lengths.py`): the nets of the
   board's own length and skew rules drawn equally long, the bits of its DDR memories to
   arrive within 10 ps of their strobe, the addresses within 25 ps of the clock, and the two
   lines of each fast differential pair to within 0.1 mm of each other. The short ones get meanders
   where they run straight and the ground beside them is free, and where a net of a memory
   lacks ground, single tracks of the same memory step aside for it: after the stairs, which
   make a net longer than it need be, and before the power tracks and the ground, which
   take what is left. The board is kept where no net more is open and no kind of violation has
   one more. The run's last lines say whether each byte runs on one layer with its strobe
   and every net arrives in time; if not, which byte and which nets, how far the farthest is off and
   which speeds of a DDR3 that is good for. They name the nets that are still out of a rule's limits,
   the pairs still apart, and those that the route laid badly (a line that took a long way round, two
   lines that hardly run side by side). A board with no rule, no DDR and no fast pair has no such step,
   nor has a run with `--no-match-lengths`.
   More: [Matched Lengths](matched-lengths.md).

   **What is still open then is asked for once more** (`autoroute.ask_again`,
   `route_again`), by itself, at the finest sizes of 6. and with every net in its way
   free to be laid again as there. The steps since have moved tracks: a ground pin
   between two fast pairs had no place for its via until their lengths were matched,
   and the board shipped with it open. Only where such a net has a way as the tracks lie
   now, which takes seconds to ask, and kept only with fewer nets open and no violation
   more. Before 10. and 11., which take what room is left.
10. **The switch nodes** (`autoroute.patch_switch_nodes`, `switch_patches.py`): the
   net between a converter and its coil carries the converter's whole current
   and no supply's name. The board has to prove a net to be one
   (`placement.emc_roles.power_switch_nodes`): the chip calls the pin SW, LX, PH
   or the like; or a transistor stands on it with the diode or the second
   transistor that carries the current once it is off; or, where the chip's pins
   have no names, a coil of a power coil's size, its far end held by a capacitor
   to ground, and nothing that speaks of a radio: no coupling capacitor, no coil
   of a few nH, no connector; or, where the pin is called OUT or the like, a power
   coil on a net that no capacitor ties to ground, whose far end comes back to the
   chip, straight or through the two resistors that set its voltage, whose two ends
   are both the chip's, or beside which a diode stands. An
   agent that read the datasheets [records it](circuit-record.md), and then the
   record alone counts. The route steps lay such a net as any other, short
   and straight: told its width, their search leads it round other pads to keep it.
   They keep its way free: no other net's track or via between the chip's pad and
   the coil's, between the coil and the nearest capacitor of what it feeds, nor
   between the chip's supply pin and the capacitor at its input (of a converter that
   steps up: between its diode, or its output pin, and the capacitor there), on the face they
   stand on: straight, or the shortest way round what stands there already, 4 mm
   at most (`net_keepouts.derive_converter_ways`, in every routing step, with no
   flag).
   On the finished board it gets a patch on the face where the chip and the coil
   stand: the hull of their pads, no larger, with no via. Only where the other nets leave it
   as wide at its neck as the next step makes a track at best; where another part's
   pad stands between the two it goes round that by the shortest way, no longer than
   the tracks there. The others go to that step as they are. The coil's other side gets one as well: from its pad to
   those of its net on that face that stand no more than 2 mm from one another, the
   output's capacitors, one plain hull unless another net's pad stands in it. Where
   the output has a pour on another layer, the patch grows by the vias that lead
   there: one for each mm2 of the pads it joins, up to eight, those that stand there
   counted, each where the router would allow a via and where no pour of another net
   is parted from a pad by it, or left hanging on a thread (read on KiCad's fill of
   the board: without KiCad, no vias). So does the input: the supply pin with the
   shortest loop from the switching pad over it to a capacitor to ground, that
   capacitor, and those of its net beside them; designers lay that joint 0.3 mm wide
   and more on every second board. A converter that steps up gives its current on in pulses
   instead, through its diode or by its output pin: there the patch goes from that pad to
   the nearest capacitor. The run names each patch, and each node left with
   the reason.
11. **The finishing step**, on the board to ship: `route.py --rails-only` draws
   the power tracks as wide as they fit, and those of the switch nodes and of the
   nets behind their coils and at their inputs, named to it (`--power-nets`), and lays vias beside one
   that a wide track goes through alone. The nets of a class wider than the Default class get its
   width there too, the bus step's lanes among them, whose lock comes off first; one that was
   matched in length only where it stays within its limits. Its grade is on the patches too: where
   the board with both grades worse, the step runs again without them.
11a. **The small vias: the copper round their holes** (`autoroute.grow_rings`, `grow_vias.py`),
   in steps of 0.05 mm up to the size the run asks for, as far as there is room: after the power
   tracks, which need it more. A hole that found no place in 7a. is asked again, for its
   neighbours have moved since. At the end the run names the vias that are finer than
   the fab's standard class still (`fine_vias` in the summary), and the log of the step
   `rings` what holds each.
12. **Ground on the other layers** (`autoroute.pour_ground`, `pour_last.py`): a
   pour of the ground net on every copper layer that has none, the size of the
   board, beneath the pours there. A pour that stands while a board is routed is
   filled again by every step that asks what it joins; laid when the last track
   is there it is filled once. No track, via or pour changes. It keeps out of the
   openings of other nets' pads in the solder mask, off milled slots, off tracks
   of declared impedance and off the lines of antennas, out of a card edge's contact fingers, before
   the rows of holes the board is to be broken along
   ([A pour ends where the board is to be broken](route-plane.md#a-pour-ends-where-the-board-is-to-be-broken)),
   on its own side of an isolation barrier (the ground of the other side is poured there the same way:
   [A pour stays on its side of a barrier](route-plane.md#a-pour-stays-on-its-side-of-a-barrier))
   and, on every layer, out of [the ground of an
   antenna](crystals-and-antennas.md#the-ground-of-an-antenna) (the pour's
   clearance, or a cut-out of the zone). **Above it a patch round each tab that leads heat out and lies on another net**
   (`tab_patches.py`): a linear regulator's, a power transistor's, a rectifier's. A route
   step joins such a tab by a track, and it keeps no more copper than itself. The patch
   grows out from the tab on its own face into the room there is, up to 2 cm² joined to
   the tab: by a maker's figures that is three quarters of all the cooling the board can
   give (a SOT-223 falls from 136 to 84 K/W, a TO-252 from 103 to 60). What another net's
   track cuts off, or joins by a neck of less than 1 mm, stays the ground's: no heat comes
   there; so does a strip of 1 mm along the board's edge. Tabs of different nets share the
   ground between them, tabs of one net have one patch. The ground gives way; where a pad
   would lose its pour by that, the patch is as much smaller.
   A tab between a switch and its coil gets none, for that copper has to stay small, nor
   one with copper of its net on it already. The step names each patch, and each tab left
   with the reason. **And beside the tracks of a supply a pour of its own** (`rail_pours.py`),
   where they stayed narrower than they can be of use
   ([A pour beside the tracks](power-nets.md#a-pour-beside-the-tracks)).
   Each pour of this step has a name in KiCad's list of zones that says what it is for:
   `poured last`, `round a hot tab`, `beside its tracks`. By it another `--finish` reads the
   finished board as the first one did, and leaves its tracks as they are.
   **Then the last vias** (`pad_vias.py`), with every pour there: a route step
   joins a pad to its pour by one via, whatever the pad carries. The exposed pad of a
   chip and the tab of a transistor get the grid their size asks for
   ([Thermal via arrays](route-plane.md)), as far as places are left, also where the
   part stands on the side of the board's only pour and its heat goes into the one
   poured last; and a supply's surface pad of 3 mm and more, at the coil of a strong
   converter or the connector it comes in by, gets as many as together have the
   copper of its length, eight at most. Each stands in the pad, where the router may
   stand a via of the net (none on a board that has on record that its vias stay off
   their own pads), over what KiCad fills of its pour, and parts no other pour
   (without a KiCad: none). Which pads get hot is read off the board's
   [record](circuit-record.md) where an agent looked it up. The step names each pad
   with what it had, got and should have.
13. **The ground as it ships** (`autoroute.finish_ground`, `ground_finish.py`),
   where a KiCad is installed: with all copper laid, the ground of the layers is tied
   with vias, each of which has to earn its place
   ([The Ground of the Layers, Tied](route-plane.md#the-ground-of-the-layers-tied)), the
   pours the run made of it are set as far off the other nets as leaves it whole, 0.25 mm
   at most, and its soldered pins are joined by spokes
   ([The Ground on the Board to Ship](route-plane.md#the-ground-on-the-board-to-ship)). No
   track and no other pour changes, and a pour the board came with stays as it is.
14. **KiCad has the last word** (`autoroute.join_by_kicad`), unless it
   has just found every net joined in the step before. (With no KiCad installed our own
   check names the nets.) The grades above
   read a pour off a model of its fill. On a pour of
   your own a net can be whole there and open in KiCad: the ring round a pad with
   thermal spokes cuts the pour in two, or two pours of one priority lie over one
   another. So KiCad's own check is asked about the finished board, and the nets it
   finds unconnected go through `route.py` once more, alone,
   with nothing ripped; it lays the links KiCad names. Those the route passes left open
   are asked for as well where one has a way as the board lies now that it had not when
   the nets were asked for the last time (`route_again`): the steps after that draw lines
   wide and lay patches, and a pin that was shut in may have one. The board with them ships
   where KiCad then finds fewer and nothing else grades worse. What is left is said:
   `kicad_links` in the summary, `{net: links}`, or null where no KiCad was there to
   ask or its check gave no answer.
   Some nets no track can join as the board is drawn: a pad of theirs lies on
   another net's, their missing pads lie beside the board, or they run between two
   boards in one file. They do not count as open and are not routed again. The run
   ends with a line for each of these reasons, with the nets and the pads, so that you
   can mend the board where it is a mistake (`as_drawn` in the summary, `{nets: {net:
   {why, at}}, said}`).

15. **Once more with the buses** (only with `--bus-step-too`, the Autorouter tab's *Bus
   step*: *A second time with it*; `autoroute.WithTheBuses`, the `with_bus` row;
   experimental). If the bus step finds a bus on the board and has what it needs
   (OR-Tools), the whole chain runs once more from the board as it came, now with 2a., and
   the better of the two boards ships: the one with fewer nets open; with as many, the one
   with fewer violations, then with fewer joins lacking, then with less copper, a via
   counted as the router prices it (12 mm of track). On 25 boards with a bus that both
   chains joined, the one with the bus step took 9 % fewer vias and 5 % less track, and its
   board was the better on all but two, which were level; it took about twice the time.
   None of the first chain's steps is used again: what a kept bus step hands on changes
   the parts' places on the grid, the sizes and the fanouts after it. Where that chain's bus step is not
   kept (2a.) it ends there, for the rest would be the first chain over again.

   Where the first chain joins every net the second begins when the first is done: its
   finished board stands at the output meanwhile, and a run that is stopped leaves it. Where
   the passes at the first sizes (6.) leave a net open that another chain may join, the
   second begins there, before a finer size is tried. (Not for one no track can join as the
   board is drawn, nor for one that has no way on the board as it came. `no_way` in the
   summary may name copper that the first chain laid for good, a pair it protects or the
   vias of a pour, so that is asked again; a net with a ball of an array counts in any
   case, for its way out is a fanout's.) Where the second chain joins every net then, with
   no violation, its board ships and the first one ends there: on the boards with a bus that
   were tried the finer sizes closed none that was open then, and took up to half an hour.
   Else the first chain goes on with the finer sizes and its last steps.
   Before the second chain begins the run says so, how long the first one has taken and how
   long this one may. The last lines say what each came to, which one ships and why
   (`chains` in the summary), or why there is no board of a second chain:

   ```
   AUTOROUTE: two chains were run, for the first had 5 net(s) open that another may join (+3V3, A7, A11, DQ9, GND). Without the bus step, before any finer size: 5 open, 0 DRC, 491 vias, 6032 mm in 590 s. With it: 0 open, 0 DRC, 395 vias, 6225 mm in 1239 s
   AUTOROUTE: the board of the chain with the bus step ships: fewer nets open
   ```

   Its boards and logs stand in `<output>.autoroute/with_bus/`; where its board ships,
   `ships` in the run's `plan.json` says so.

Steps 7 to 15 are the last steps of an agent's chain too: `--finish` runs them, after
the passes of 6. that a net still open calls for, on a board another chain has
routed (the plan-pcb-routing skill ends every plan so).

The bus step locks its lanes, so that no step after it moves them. The board that
ships has those locks taken off again (`autoroute.unlock_lanes`); a track, via or
part that was locked on the board the run was given stays locked.

A step that fails is skipped and the chain continues from the last good board.

Each route pass is graded: open nets are the nets `check_connected` reports
unrouted or broken (its KiCad cross-check off, so the same board always grades
the same), and DRC is `check_drc`'s real violations at the board's recorded
floors. A pass is kept when it ranks above the best board so far, completion
first: fewer open nets, then fewer violations at the same open count, then fewer
joins lacking at the same of both (a net in three pieces lacks two), so a
pass that closes nets at the cost of new violations is kept and its grade says
so. The first pass that is not kept ends the passes at its sizes, and a tie keeps
the earlier board. After one of the last steps (7 to 15) a net that reads open and
did not before is asked of KiCad's own fill as well, where there is a KiCad. So is,
at any pass, a net on a pour that `check_connected` could make no model of; with no
KiCad to ask it counts as open, and the summary (`unjudged`, `{net: the pour, and
why}`) and a line at the end say that nobody judged it.

Two variables of the environment change the passes after a rung's first;
each is off unless set, and with neither set the chain is as described above:

- `KICAD_AUTOROUTE_LATER_RIP=1` -- such a pass may rip any copper the passes
  before it laid (`--rip-existing-nets '*'`: the pattern never selects a
  protected net nor locked copper, and a ripped net's copper comes back if its
  reroute fails).
- `KICAD_AUTOROUTE_LATER_ITERATIONS=N` -- such a pass searches from a budget
  of N iterations (`--max-iterations N`).

The board's recorded floors are the ones its project ships with, so a DRC
count is only as strict as those (#2060). A net a step narrowed below its
class (route.py's escalation) lowers that class in the output project, and the
count is then at the lowered class: the grade lists each such class in
`relaxed_rules` (`{class, from, to, nets}`, with `below_board_min` when it
sits below the input's own minimum clearance), and every line that prints the
count says `N DRC at relaxed rules (Default 0.2 -> 0.15)`. A `.kicad_dru` rule
`check_drc` names NOT GRADED is not in the count either, though KiCad grades
it: the grade carries `ungraded_rules` (how many) and `ungraded_rule_names`,
and the lines add `; 2 .kicad_dru rule(s) NOT GRADED (...)`. The run's verdict
line, `AUTOROUTE: shipped <step>: N open, ...`, says both.

So the last word goes by the rules the board came with
(`py_router/closing_grade.py`, in every mode): the board that ships is checked
by the project and the rules file it came with, and what is found there and
not on the board you gave it is the route's. The check is [our own and says what
KiCad's says](#kicads-check-our-own-board_checkpy), on the pours as KiCad fills
them, or as our own fill does where there is no KiCad.

```
AUTOROUTE: shipped step12_ground.kicad_pcb: 0 open, 0 DRC by the project it ships with
AUTOROUTE: routed to a fab's limits, not to the board's own stricter rules (--board-rules keeps those): clearance 0.1 mm where they ask 0.2, via 0.3 where 0.5, hole 0.2 where 0.3, copper to hole 0.225 where 0.25 (its project still allows less: via 0.25, hole 0.15)
AUTOROUTE: by the rules the board came with our own check counts 146 errors for that: clearance 134, hole clearance 12
```

The track, the via, its ring and the hole in that line are the finest there are on the board, what whoever has it
made needs to know. A step that lays a finer one writes the project down for it, and nothing raises that floor again when
the via is drawn larger later: what stands behind is what the project still allows.

Under `--board-rules` no rule is relaxed, and the last line is to read
`finds no error of the route's making`. (Where `(and 8 the board came with)` stands behind
it, those are on the board you gave it, most often between a part's own pads and holes.)
What is wrong with the route and KiCad would not say, a short where the board asks for no
clearance at all, has a line of its own: `wrong beside that, though KiCad would not say so`.
Another, `KiCad may count other bridges of the mask`, stands where copper of the route lies in an
opening of the mask that bared two nets as the board came: KiCad names some of the things in an
opening, by its own order, and may lay the board's own fault to the route.
The nets left open are named with the rules that held them: `AUTOROUTE: left open, no way
found within the board's rules (clearance 0.2 mm of net class Default, via 0.5 mm): /CLK_N`.
In the summary: `closing` (`{by, errors, worst, came_with, shared, unsaid, unread, refused, lowered}`) and `held_open`
(`{net: [{rule, kind, min}]}`). A row of `lowered` is `{rule, net_class, from, to}`, `to` the project's floor, and has
`laid`, the least there is of it on the board, where that is more.

### What a net is: a ground, a supply, a reference

One function says it, `list_nets.net_roles` (`{net: (role, why)}`), and every
step asks it: the plan its power nets and rails, the supplies' step what it
pours (`poured_supplies.py`), the bus step and the return-via and
reference-plane checks what no signal is (`list_nets.power_net_evidence`, which
adds a net the board draws a pour for), and the last lines of a run which
supply ended narrow. `AUTOROUTE_ANALYSIS` lists each supply with what told it
(`supplies`), and the outputs of power stages (`outputs`).

- **A ground**, by its name (`GND`, `AGND`, `VSS`). On a board that names no net
  a ground (`Earth`, a cell's minus) it is the net the ground pins of the most
  parts stand on, by the function each part gives its pins, two parts at least.
- **A supply**, by its name (`+3V3`, `VDD_CORE`; not `VBUS_EN`), by power pins
  (`power_in`/`power_out`) of two or more parts, or by its parts: from 6 pads
  on, a capacitor to a ground and one sign more. The sign is a supply pin, by
  its type or its function; three more capacitors, or one more where no pin is a
  signal's; a coil or a ferrite bead to another net; or as many pads as
  designers pour a supply from (17 on four layers, 10 on six, 6 on eight), below
  ten of them three on one part. A smaller net, from 3 pads on, is one when a
  supply's current runs through it (`small_supplies.py`): when something brings
  it -- a coil, a bead, a fuse, a diode, a jumper, a switch, a transistor, a
  connector, a chip's output, a resistor of one ohm at most -- and a chip's
  supply pin takes it, or two capacitors hold it and another such part passes it
  on. A larger resistor brings none: what is behind it is a filtered or measured
  signal, or takes next to nothing. So is the line in front of a supply, from 2
  pads on: a net a fuse, a bead, a coil, a current sensor or a bridge rectifier
  joins to one, and a net a diode, a jumper, a switch or a transistor joins to
  one (never a resistor), where a connector, a battery or the next such part
  brings the current and nothing on it is a signal's (a chip's pin, a gate, a
  larger resistor, an LED, a keyboard's row). One that has both stays at a
  signal's width, and `autoroute.py` names it. The one resistor that does join
  two nets is one a chip [reads a current over](current-sense-lines.md): both
  carry that current, whatever they are called. And one part, or the name, can
  give a supply away from 2 pads on: a battery's pole, a rectifier's `+`; a
  socket's supply pin (`VBUS`) with something that takes it; a capacitor of 4.7
  uF and more to a ground behind a terminal or a part in series, with nothing of
  a signal's on the net; a name that begins with a `+` or a voltage (`5V0_SYS`,
  `3V3_FFC`; `A15_5V` is a signal at that level), or that is a supply's as a
  whole (`VSYS`, `SERVO_PWR`) between two parts that carry a current. A net with
  a signal's name of its own is none (`CORE_EN`; `Net-(U1-EN)` is a name KiCad
  makes of a pin, and `Net-(U12-VIN+)`, after one of a measuring amplifier's two
  inputs, says nothing at all), nor is a leg of a differential pair.
- **The output of a power stage** (`outputs`; no supply: it gets a supply's
  width and no pour): a motor's phase, a heater's line, a relay's contact. It
  is a net with a load on it -- a plug, a coil, a part of two nets of no known
  kind -- that a transistor switches to a supply or a ground, that several
  output pins of one chip drive, or one called `OUT`, or whose current runs on
  through a resistor of one ohm at most, or is read over one; a relay's coil or
  contact; the net behind a driver's coil; two transistors back to back; and the lines of a plug
  that has neither a ground nor a supply and is driven by one chip's outputs
  alone. No gate stands on it, a signal's pin only beside such a resistor or in
  a half bridge (of two transistors, of two in one case, or of a power block,
  whose pins are two gates, a supply, a ground and the line between them), and
  no small capacitor leads from it to another part: that couples a signal. Such an output, and a line in front of a supply that leads
  from one part to another, is routed half as wide as the pads it joins
  (`power_widths`), what designers draw: the last step gives it the rest where
  there is room.
- **What an agent put on record goes first** ([What the parts
  are](circuit-record.md): `supply_line`, `power_output`): then these nets and
  no others are lines in front of a supply and outputs. Without that record
  they are told by the circuit, as above, and `autoroute.py` says so in a line
  of its own.
- **A reference** (`VREF`), by its parts, never by its name: a divider feeds it
  (a resistor to a ground, one to a net with a capacitor, both of more than an
  ohm, no other and no coil), or half its pins on chips are reference pins by
  their function. It
  carries no current: it is no power net and gets neither a pour nor a supply's
  width.

At the end a supply that lies in tracks alone and narrower than the chain asked
of it is named, with its millimetres, for more than a pad neck's length in all
(the neck at a pad itself is not counted): the finishing step found no room
there. After `--finish` a supply that no route step of the chain before was given a
width for is widened as well, to the width this chain asks of it.

```
AUTOROUTE: supplies and nets of a wide class, with no pour, in tracks narrower than asked of them: VCC_AUX 12.5 of 88.7 mm under 0.3 mm
```

### What it writes and prints

The chain, each step's arguments, return code, iterations and grade are
written to `<output>.autoroute/plan.json`; the last line is `AUTOROUTE_SUMMARY`
with the final step and its open and DRC counts. If no route pass succeeds,
the best board the chain has ships (with `--finish`, the input board itself),
replacing the output and its whole sibling set. The input may be a board
inside `<output>.autoroute/` from an earlier run: it is staged before that
directory is cleared.

Besides its prose the run prints one JSON object per line for a program to
follow it (the plugin's Autorouter sub-tab reads nothing else):

| Line | When | What it carries |
|------|------|-----------------|
| `AUTOROUTE_ANALYSIS` | first | everything `analyze()` read off the board, including where the rules came from (`rules_source`), why each part is fanned out (`fanout_why`) and why the larger ones are not (`not_fanned`), and the grounds and rails it found |
| `AUTOROUTE_PLAN` | after the analysis | the design rules and `rules_why`, planes, parts, pairs, power nets, and `steps`: one `{tag, tool, what, why, optional}` row per step it means to run; an optional row runs only if what comes before calls for it (a later route pass, or the fanout of an array the bus step serves). With `--bus-step`, on a board with a ball array, `bus`: `buses` and `not_taken` (`{src, dest, nets, why}` each), the `arrays` the step serves, its `via`/`drill`, and `missing` (what it lacks, with the install line) or `error` when it cannot run |
| `AUTOROUTE_STEP` | each step start and end | `state` `running`, then `done` or `failed` (one of each per step run), or `skipped` with its `reason` for a planned step that never ran. An ending carries `seconds`, `rc`, a one-line `result`, the step's own `summary` (each bus's exit, lanes, vias and copper, escapes, caps moved, pairs routed, routed/failed/vias), the `cmd` and `log`, a route pass's `grade` (open nets, real DRC) and whether it was `kept`, and on failure `error_tail`, the last lines of its log. A route pass that ended by its own plan is `done` with no `board`, and its `result` says why. A step the plan did not list (a fanout's next rung, a re-fan, the pair re-route) names its planned row as `parent`. A second chain (15.) is one row, `with_bus`: its start carries the `steps` that chain means to run, and the events of those are named `with_bus:<step>` |
| `AUTOROUTE_DECISION` | when the chain chooses | `{tag, kept, why}`: the bus step kept or not (with the arrays it `served` and the nets it handed on `protected`), the fanout rung kept, a re-fan or a route pass kept or not, the pair nets ripped or re-routed |
| `AUTOROUTE_OUTPUT` | when the best board so far changes | that board now stands at the output path (`output`): the step that made it (`tag`), its `open` nets, `open_nets` and `drc`, and `finished`, true once one of the last steps has been at it. What a run that is stopped leaves |
| `AUTOROUTE_SUMMARY` | last | the shipped step (`final_step`, `final_tag`), `output`, `open`, `open_nets`, `no_way` (of those, `{net: why}` where no order of routing closes the net), the nets that do not count as open because no track can join them as the board is drawn (`as_drawn`), `drc`, `drc_items`, what the `drc` count is not (`relaxed_rules`, `ungraded_rules`, `ungraded_rule_names`, #2060), what the board is by the rules it came with (`closing`) and the nets left open for one of them (`held_open`), the tracks at an odd angle (`odd_angle_tracks`), the supplies in tracks narrower than asked of them (`thin_supplies`: `{net: {asked_mm, under_mm, length_mm, narrowest_mm, places}}`, [the places](power-nets.md#the-narrow-places-that-remain) with how long, how narrow and at which pad), the lines of antennas in tracks narrower than their ohms ask, outside their pads (`narrow_feeds`: `{net: {asked_mm, under_mm, length_mm, narrowest_mm}}`, [why](crystals-and-antennas.md#how-wide-the-line-to-an-antenna-is)), on a board with length groups the nets out of their limits (`lengths_left`: `{net: {mm, ps}}`, below 0 too short or too early, `ps` for a net of a memory; null where they are not matched), on one with a DDR how far from its strobe or clock the farthest net of each group arrives, before and now, and what that is good for (`memory_timing`: `[{group, from, farthest_ps, good_for}]`), and of the board that ships whether each byte runs on one layer with its strobe and every net arrives in time (`memory`: `good`, `said` in words, `groups` net by net), on one with fast pairs those whose two lines are still apart (`pairs_left`: `{pair: mm}`), each line that took a long way round (`round_ways`: `{net: [its mm, its partner's]}`) and the pairs whose lines hardly run side by side (`not_side_by_side`: `{pair: [mm beside each other, mm of the shorter line]}`), a pair given up whole for a net that would have stayed open (`given_up`: `[{pair, mm, side_by_side_mm}]`), the vias the run laid with a hole finer than a fab's standard class drills (`fine_vias`: `[{net, at, size, drill}]`), the steps that ended with an error, so that the board has nothing of them (`failed`: `{tag: the last word of its log}`, also said in the run's last line: such a board can be whole and clean all the same, its pairs routed as single tracks), of a run with `--bus-step-too` (15.) what became of the second chain (`chains`: the nets then `open`, the grade, vias, mm and seconds of the chain `without` the bus step and of the one `with` it, which `ships` and `why`, or why there was no second one, `not_run`), `seconds`; `note` when no route pass finished and an earlier board ships (`error` then says what each pass died of, and the run exits 1), `filled` with `--write-fill`, `unlocked` (how many of the bus step's locks came off); with `error` when nothing shipped |

`KRT_AUTOROUTE_FAIL_STEPS` (step tags, comma separated) makes those steps run
a stand-in that exits 3, so a test can drive the failure path on a real board.

Net names reach every tool as patterns that select that net alone through the
tools' own selectors, which also match a pattern's last sheet component and
read a leading `!` as an exclusion: `GND` is passed as `GN[D/]`, `-BATT` as
`[--]BAT[T/]`, `!RESET` as `[ -!]RESE[T/]`, and a sheet-qualified name as
written. Each pattern is checked against the board's nets; a net no pattern
isolates is left out of the power, exclusion and pair lists, and named.

### Its last steps by themselves

`autoroute.py ROUTED OUT --finish --given START` runs 7 to 15, each graded and kept only
where it opens no net and adds no violation. To run one alone, on a routed board: each
reads a board and writes another with its project beside it, and grades nothing, so run
`check_connected.py` and `check_drc.py` on what it wrote. What each does is under its
number above.

| Step | Command | Options |
|------|---------|---------|
| 7. areas for supplies in tracks | `py_router/supply_blocks.py IN OUT [--track MM] [--leave NET ...]` | `--track` (default 0.3): the width of the tracks that could join a small supply on its own face, which then gets no area. `--leave`: supplies that stay in their tracks |
| 7a. the small vias' holes, and those at a pad's edge | `py_router/grow_vias.py IN OUT --given BOARD --via-size MM --via-drill MM --holes-only [--clearance MM]` | `--given` (required): a via this board has too stays as it is. `--via-size` with `--via-drill` (required): the via the run was asked for, which none outgrows. `--clearance`: as in 8. |
| 8. the last look at the tracks | `py_router/pull_straight.py IN OUT [--given BOARD] [--clearance MM]` | `--given`: a track this board has too stays as it is drawn, and a lock it has not is taken for the run's own. Without it every track may be straightened and led to the middle of its pad or via, but a locked one and a way that ends loose, which may be meant so. `--clearance`: the Default net class's, on a board that keeps [its own rules](configuration.md#the-boards-own-rules---escalation-board), whose distance from holes the tracks then keep too; without it the project's, which a step before that narrowed one net has written down |
| 9. the lengths matched | `py_router/match_lengths.py IN OUT [--given BOARD] [--tolerance PS] [--clearance MM]` | [Matched Lengths](matched-lengths.md#ways-to-run-it) |
| 10. patches at converters | `py_router/switch_patches.py IN OUT [--at-least MM] [--via-size MM --via-drill MM] [--clearance MM]` | `--at-least` (default 0.3): lay a patch only where it is this wide at its neck. `--via-size` with `--via-drill`: vias from the patch behind a coil into its net's pours on other layers (needs KiCad; without them, none). `--clearance`: as in 8. |
| 11. power tracks as wide as they fit | `py_router/route.py IN OUT --rails-only` | [The Finishing Step](power-nets.md#the-finishing-step-power-tracks-as-wide-as-they-fit) |
| 11a. the copper round them | the same without `--holes-only` | without 7a. before it, both at once |
| 12. ground on the other layers, patches round hot tabs, pours beside a supply's thin tracks, and the last vias | `py_router/pour_last.py IN OUT --net GND [--via-size MM --via-drill MM]` | `--net` (required): the ground net; `--via-size` and `--via-drill`: lay the last vias, of this size (default: none) |
| 13. the ground as it ships | `py_router/ground_finish.py IN OUT [--given BOARD] [--net NAME ...] [--via-size MM --via-drill MM]` | `--given`: a pour this board has too stays as it is; without it every pour of the ground is taken for the run's. `--net`: the pours of these nets (default: every ground of the board). `--via-size` with `--via-drill`: tie the ground of the layers with vias of this size (default: no tie) |
| the ties of 13. alone | `py_router/ground_ties.py IN OUT --via-size MM --via-drill MM [--pitch MM]` | `--via-size`, `--via-drill` (required). `--pitch` (default 20, or a twentieth of the wave of the highest frequency on record of a fast line): no stretch of the ground farther than this from a tie; 0: no ties at loose ends |
| the last word | `py_router/closing_grade.py ROUTED --given START` | changes nothing: what KiCad's rules find on ROUTED by the project and rules file of START and not on START itself, and which of START's rules ROUTED's project holds lower. Exits 1 when there is an error |

`supply_blocks.py` takes the tracks of the supplies it pours off the board, so it needs a
route step after it, for those nets and the ones poured before. Its last line names both
(`JSON_SUMMARY`: `rails`, `poured`):

```bash
python3 py_router/supply_blocks.py routed.kicad_pcb blocks.kicad_pcb
python3 py_router/route.py blocks.kicad_pcb supplied.kicad_pcb --nets VCORE +3V3 GND \
    --power-nets VCORE +3V3 GND --power-nets-widths 0.3 0.3 0.3 --max-ripup 0
```

Give that route step the sizes and `--layer-costs` of the chain's own. The other tools end
in a line of their own too: `JSON_SUMMARY` with what was pulled straight, matched or patched (and
each node left to its tracks, with why), `POUR_LAST` with the layers poured, the tabs that got a patch, the supplies that got a pour beside their tracks and the pads that got more vias. `pour_last.py`
also names a radio module whose antenna end lies over the new ground, and each side of an
isolation barrier that the ground was kept off, with the distance.

## Build Script (`build_router.py`)

Builds the Rust router module.

### Usage

```bash
python3 build_router.py [OPTIONS]

Options:
  --clean        Remove all Rust build outputs and compiled library files
  --from-source  Skip the prebuilt download and build locally with cargo
  --tag TAG      Download from a specific release tag (e.g. v0.15.0) instead of
                 the latest release
```

### What It Does

By default it downloads the prebuilt binary for the current platform from the
latest GitHub Release (Windows x86_64, macOS arm64 / x86_64, Linux x86_64) and
checks that it imports. It builds from source with `cargo build --release`
instead when:

- `--from-source` is given;
- the download fails, or no binary is published for the platform;
- `rust_router/Cargo.toml` is ahead of the latest release (a crate bump whose
  binaries have not shipped yet);
- the installed binary reports a version other than `Cargo.toml`'s (a stale
  release asset), checked after the download;
- the checkout's `rust_router/` differs from main (a branch carrying crate
  changes, or uncommitted crate edits): release binaries are built from main's
  crate, so a prebuilt can match the version string yet carry a different ABI
  (#615). Release-zip installs (no git) are unaffected.

An explicit `--tag` skips the `Cargo.toml`-ahead and differs-from-main checks
and takes that release as given; the post-install version check still applies.

Either way the library ends up in `rust_router/`:
   - Windows: `grid_router.pyd`
   - Linux/Mac: `grid_router.so`

and stale copies at the repo root, which would shadow it, are removed.

### Requirements

- None for the prebuilt download.
- A Rust toolchain (`rustup`, providing `cargo`) for a source build; `cargo`
  fetches the crate's dependencies (PyO3 included) itself.

## Tool Inventory (`krt_registry.py`, `krt_capabilities.py`)

Two repo-root tools describe the clone itself.

`krt_registry.py` lists every runnable tool in the clone (every script whose
`--help` answers with a usage line), with its one-line purpose, its kind
(`instrument` reads a board, `actor` changes one, `utility`, ...) and which
door it serves (placement, routing, combined), from the `KRT_TOOL`
declaration each script carries (#937).

```bash
python3 krt_registry.py --list                 # one line per tool (the default)
python3 krt_registry.py --door placement       # only the tools one door serves
python3 krt_registry.py --json                 # the whole registry
python3 krt_registry.py --check                # exit 4 if a tool is undeclared
python3 krt_registry.py --root ../other_clone  # the tools of another clone
```

`krt_capabilities.py` publishes what this clone can do as JSON, so a board
repository that pins a clone can assert on it rather than on "route.py
exists":

```bash
python3 krt_capabilities.py                                        # everything
python3 krt_capabilities.py --require route.py:--rip-existing-nets check_drc.py
python3 py_router/route.py --capabilities                          # the same JSON
```

`--require` takes `module` or `module:--flag` tokens and exits 3 listing every
one that is missing (`-q`: silent on success). Its module list is a short,
hand-kept set of the modules a consumer is likely to pin; the full catalogue
is `krt_registry.py`.

## PCB Geometry Extractor (`extract_pcb_geometry.py`)

Extracts PCB geometry data into a simple JSON format for analysis or debugging.

### Usage

```bash
python3 py_tools/extract_pcb_geometry.py input.kicad_pcb [output.json] [OPTIONS]

Options:
  -o, --output FILE         Output JSON file (another way to give output.json;
                            default: <input name>_geometry.json in the current directory)
  --nets PATTERN [...]      Keep only nets matching these glob patterns
  --summary                 Print summary counts only, write no JSON
  --indent N                JSON indent (default: 2; 0 = compact)
```

### Example

```bash
# Extract all geometry to JSON
python3 py_tools/extract_pcb_geometry.py board.kicad_pcb geometry.json

# Extract specific nets
python3 py_tools/extract_pcb_geometry.py board.kicad_pcb --nets "*lvds*" "*clk*" --output lvds.json

# Print summary without writing file
python3 py_tools/extract_pcb_geometry.py board.kicad_pcb --summary
```

### Output Format

```json
{
  "source_file": "board.kicad_pcb",
  "nets": {"1": {"name": "GND", "id": 1}, ...},
  "segments": [{"net_id": 1, "net_name": "GND", "start": {"x": 10.0, "y": 5.0},
                "end": {"x": 12.0, "y": 5.0}, "layer": "F.Cu", "width": 0.25, "uuid": "..."}, ...],
  "vias": [{"net_id": 1, "net_name": "GND", "x": 12.0, "y": 5.0, "size": 0.6,
            "drill": 0.3, "layers": ["F.Cu", "B.Cu"], "uuid": "..."}, ...],
  "pads": [{"net_id": 1, "net_name": "GND", "component": "U2A", "pad_number": "A1",
            "x": 20.0, "y": 30.0, "size": {"x": 0.4, "y": 0.4}, "shape": "circle",
            "layers": ["F.Cu"], "rotation": 0, "pinfunction": "GND", "pintype": "power_in"}, ...],
  "pads_by_component": {"U2A": [...]},
  "footprints": {"U2A": {"reference": "U2A", "footprint_name": "...", "x": 20.0, "y": 30.0,
                         "rotation": 0, "layer": "F.Cu", "pad_count": 256}, ...},
  "stubs": [{"net_id": 7, "net_name": "...", "x": 15.0, "y": 8.0, "segment_count": 2}, ...],
  "summary": {"net_count": 174, "segment_count": 1234, "via_count": 89,
              "pad_count": 512, "footprint_count": 25, "stub_count": 3}
}
```

With `--nets`, segments, vias and pads are kept only for the matching nets.
`stubs` lists the free track ends of nets with at most 5 segments.

## Test Scripts

`tests/test_fanout_and_route.py` runs fanout, routing, planes and the checkers one
after the other on an example board:

```bash
python3 tests/test_fanout_and_route.py --all            # every stage
python3 tests/test_fanout_and_route.py --all --quick    # fewer nets a stage
```

Its other options, the other test scripts and how to run the whole suite are in
[the test guide](../tests/README.md).

## Cycle Checker (`check_cycles.py`)

Robustly detects **redundant copper loops (cycles)** per net. A routed signal net
should be a **tree**; rip-reroute / failed-edge retry and overlapping fanout +
routed copper can close loops (the "crazy" wandering traces and via stacks seen
on dense boards). This reports the **cyclomatic number** (independent loops =
`E - V + components`) per net, plus same-net **overlapping via pads**.

The connectivity graph is geometry-correct (this is what makes it robust, and
what a naive shared-endpoint graph misses):

- tolerance endpoint matching (size-aware for vias/pads),
- **T-junction** detection — an endpoint landing on another segment's *interior*
  splits that segment, but only when the cluster actually has copper on that
  layer (no false cross-layer junctions),
- via / through-hole-pad **layer joins** (a via connects all copper at its spot).

Copper pour / zone nets (planes) are meshes by design and are hidden unless
`--all`. A non-zero loop count means redundant copper (a detour loop and/or
fanout/route overlapping on the same line). Overlapping via pads (centre distance
< sum of radii) are flagged as redundant via stacks.

### Usage

```bash
python3 py_tools/check_cycles.py board.kicad_pcb [OPTIONS]

Options:
  --net NAME       Check one net by exact name (always shown, even if clean)
  --nets PATTERN   Glob of net names to check (e.g. 'RAM_*')
  --all            Also list zoned/plane nets (meshes, normally hidden)
  --verbose        Also list the overlapping via-pad coordinates / per-net detail
```

Exits non-zero if any signal net has loops or overlapping vias (usable in CI).
A footprint's drawn copper (#908) is not routed copper and is not counted: a
closed shape's perimeter is a ring by construction. The routing skill runs this
as a reported read on every routed board; `check_complete` does not run it.

### Examples

```bash
# Whole board: list every signal net with loops or overlapping vias
python3 py_tools/check_cycles.py routed.kicad_pcb

# Focus one net (the wandering loop you saw in the layout)
python3 py_tools/check_cycles.py routed.kicad_pcb --net RAM_D8

# All RAM data lines, with via-overlap coordinates
python3 py_tools/check_cycles.py routed.kicad_pcb --nets 'RAM_D*' --verbose
```

### Output

```
net                           segs  vias  loops  comp  ovlVias
--------------------------------------------------------------
RAM_LDM                         28     4     13     1        1  <== LOOPS  <== 1 OVERLAPPING VIA PAIR(S)
...
signal nets with loops: 116; total independent loops: 615; nets with overlapping vias: 11
```

`loops` is the cyclomatic number (0 = tree). `comp` is the number of connected
copper components for the net (should be 1 for a fully-routed net). On the
nets a `route.py` run cleans, its post-route cleanup removes redundant loops
itself (`prune_redundant_cycles`, then `collapse_strict_redundant`, #1063);
`check_weird.py` grades the same redundancy per segment (`redundant-cycle`,
`removable-segment`).

## Copper Hygiene Checker (`check_weird.py`)

Read-only scan for **weird copper** a routed board should not have. One
category each:

- `dangling-end` -- trace ends and tails anchored on no same-net pad, via,
  T-junction or zone outline, nor inside a filled copper shape of the net
  that the track enters (a track lying wholly inside one is named, as KiCad
  names it). A track that runs on past a tee or a via on its
  body is named once no anchor's copper touches its end (half the track's
  width plus half the anchor's), where KiCad's DRC reports `track_dangling`
  (#1870; it used to be allowed 3 track widths). `--tolerance` still drops
  a tail shorter than it, so on a track under 0.1 mm wide the default hides
  a tail KiCad reports;
- `soft-joint` -- near-open joints: same-net segments that overlap by their end
  caps instead of meeting endpoint-to-endpoint, and meet nowhere else (two stubs
  leaving one vertex are not one, #984);
- `redundant-cycle` -- copper loops whose edges can go without changing
  connectivity;
- `removable-segment` -- copper that can be deleted without disconnecting the
  net (below);
- `stacked-copper` -- exactly duplicated segments and coincident same-net vias;
- `unsupported-via` -- floating vias, touching no same-net copper on any layer;
- `dangling-via` -- a via reached on only one of its layers (KiCad's
  `via_dangling`);
- `orphan-island` -- a group of same-net track copper that reaches no pad of
  the net;
- `narrow-pad-joint` -- a track end that meets a same-net pad only near a
  corner, through a copper web thinner than the min-track floor (#416, KiCad's
  `connection_width`);
- `kicad-dangling` -- a joint segment whose ends both lie on other same-net
  tracks, which KiCad's DRC reports as `track_dangling` (#1217);
- `off-centre-via-end` -- a track end inside a same-net via's copper, on a
  layer the via carries, but not on its centre (#1235). It is connected, so
  DRC and connectivity pass it, but KiCad's length measure reads it
  differently from the routed copper, which is how a matched pair shipped
  skewed (#1583). An end that tracks carry on to the via's centre inside its
  copper (the route cleanup's via-centre bridge, one piece or two) is not
  reported. An end that is also a
  pad's terminal names the pad. **Advisory**: printed
  after the report, never counted in the headline or the exit code, since a
  via-in-pad is drawn this way and a human-routed board carries many.

It never modifies the board — use it as a triage pass before or after the
other checkers. Exit 1 when anything but an advisory category is found, else 0.

**Removable** is graded by the same predicate route.py's post-route cleanup
removes by (`pcb_modification.StrictRemovalModel`, #1063): a segment, or an
unbranched run of them, whose removal keeps every pad connected and leaves no
new dangling end, soft joint, copper island or dangling via. On a layer where a
through-hole pad's `remove_unused_layers` mode leaves it unflashed, a track
joins that pad only by reaching its drill, as in KiCad, so a tail into the pad
centre there is not removable. Nor is the piece that leads a track on, inside a
pad or a via, to the middle of it: the last look at a board leaves each track
there. So a plain
`route.py` output carries no removable segment on the nets it cleaned; one that
remains is copper that run did not own (a net outside its `--nets`, or input
copper kept by `--keep-input-copper`).

### Usage

```bash
python3 py_router/check_weird.py board.kicad_pcb [OPTIONS]

Options:
  --nets, -n PATTERN [PATTERN ...]  Net name patterns to check (fnmatch wildcards,
                                    e.g. "*lvds*"). Default: all nets
  --thorough            Run the removable-segment scan on nets with >500 segments too
                        (slow — off by default so big power/plane nets don't dominate)
  --tolerance FLOAT     Minimum finding size in mm (dangle/tail length, gap,
                        duplicated-copper length, via diameter); smaller findings are
                        dropped. Default: 0.1; use 0 to report everything.
                        soft-joint, narrow-pad-joint, kicad-dangling and
                        off-centre-via-end carry no size and are always reported
  --max-print INT       Max findings printed per category (<=0 prints all; default 20)
```

### Examples

```bash
# Whole board, default 0.1mm tolerance
python3 py_router/check_weird.py routed.kicad_pcb

# Only the LVDS nets, report every finding regardless of size
python3 py_router/check_weird.py routed.kicad_pcb --nets "*lvds*" --tolerance 0

# Include the slow removable-segment scan on large nets
python3 py_router/check_weird.py routed.kicad_pcb --thorough
```

## Non-Orthonormal Segment Checker (`check_orthonormal.py`)

Lists the tracks that run at an angle other than a multiple of 45° **and** are
longer than a grid step. The router's moves, and every escape and join, run in
the eight directions; the one piece that need not is the last bit between the
grid and the middle of a pad that stands off it, which is shorter than a step.
A longer one was joined and not routed: it can cut across the ways of other
nets (issues #157/#159), and no DRC names it, because KiCad allows any angle.

`autoroute.py` counts them on the board it ships, however short, for its last look at
the tracks leaves none (`odd_angle_tracks` in `AUTOROUTE_SUMMARY`, and in its last line
when there is one; `--grid-step 0` lists them), and
`check_complete.py --authored-from` does not call a board with one done. The bus
step counts them on the board it hands on, each named with its net, its layer and
its length (`odd_angle_tracks` in its summary).

### Usage

```bash
python3 py_tools/check_orthonormal.py board.kicad_pcb [OPTIONS]

Options:
  --grid-step FLOAT     Step of the grid the board was routed on, in mm; a track no
                        longer than this is not reported (default: 0.1)
  --aside FLOAT         How far beside its direction a track's end may stand, in mm
                        (default: 0.005, what rounding leaves)
  --baseline BOARD      The board the run was given: a track that lies in it as it is
                        its author's and is not reported
  --max-list INT        Most tracks to list (default: 40)
```

Exit code 1 when a track is reported, 0 when none is.

### Examples

```bash
# A routed board
python3 py_tools/check_orthonormal.py routed.kicad_pcb

# ...whose input had tracks of its own
python3 py_tools/check_orthonormal.py routed.kicad_pcb --baseline board.kicad_pcb
```

## DDR Memory Check (`check_memory.py`)

Is the DDR memory of a board routed as it should be: each byte on one layer with its
strobe, and every net in time? It reads any routed board and changes nothing.

```bash
python3 py_tools/check_memory.py routed.kicad_pcb [--tolerance PS]
```

It prints a line for each byte and for the addresses (their layers, and how far from the
strobe or the clock the farthest net arrives), then the verdict: `SUCCESS` in one line, or a
`WARNING` that names each byte that is not on one layer, net by net with its layers and vias,
and each net out of time with the speeds of a DDR3 that allow for it. `--tolerance`:
how many ps from its strobe a bit may arrive, and an address from its clock (without it 10
and 25). Exit code 1 with a warning, 0 without one or without a DDR. The last line is `JSON_SUMMARY`: `good`, and
`groups` as [Matched Lengths](matched-lengths.md#what-you-get) has them. What a layer and what a
violation is: [there](matched-lengths.md#is-the-memory-routed-as-it-should-be).

`autoroute.py`, the plugin's Autorouter tab and `match_lengths.py` say the same at their end.

## Impedance Audit (`check_impedance.py`)

Post-route impedance and return-path analysis (#486) of the copper as it
ended up: where a controlled-impedance trace crosses a gap in its reference
plane (the serious one: a return-path discontinuity), and where it runs
coplanar-coupled to same-layer ground pour that pulls its impedance down.
Read-only.

```bash
python3 py_tools/check_impedance.py routed.kicad_pcb
python3 py_tools/check_impedance.py routed.kicad_pcb --nets "/DDR*" "/USB_*" --json report.json
python3 py_tools/check_impedance.py poured.kicad_pcb --coplanar-gap 0.2
```

Nets the routing steps recorded an impedance declaration for (`--impedance`,
kept in the sibling `.kicad_pro`) are audited at their own declared coplanar
gap; `--coplanar-gap` is the fallback for nets without one. The coplanar
declaration audit prints whenever a net carries a declared gap, from either
source. Over the net's own pad, and within the pour's clearance of it, the gap
read from the track misses the declaration on any pad wider than the track
(the conductor there is the pad); that length is reported as `at its own pad`
(`length_at_own_pad_mm`) and never counted, the way the net's own via antipad
is never a crossing (#1582). A pad with no pour beside it at all still counts
as no ground. The gap is read on KiCad's own fill, at exact distance (#1624):
the `(filled_polygon ...)` KiCad stored in the board when it carries one,
else the fill model, to within half its cell and at the project's net-class
clearances, which KiCad fills at whatever the pour's own zone clearance says.
No refill is run: fill the board (`fill_for_delivery.py`) to grade on KiCad's
own fill. The JSON's `gap_source` (`stored`, `model`) and a note name which
one; a stored fill lying over the trace reads gap 0 and
says to refill. The reference-plane check reads the fill model either way.
A net carrying a recorded declaration also reports its declared ohms against
the model's reading of the shipped copper -- the width, and for a pair the
measured P/N gap where the two run coupled -- and names a net more than 10%
off (`nets_ohms_off_target`, `ohms_off_pct`; #1630). That is disclosure:
neither the exit code nor `board_score`'s count includes it, and
`check_complete`'s verdict does not read it. `board_score` names such nets with
no flag, on its `DECLARED IMPEDANCE OFF TARGET` console line: JSON
`impedance.declared_ohms_off_target` for nets `--impedance-nets` does not name,
`nets_ohms_off_target` for the ones it does (which grades their continuity and
gap, never their ohms), with `ohms_off_pct` for both (#1673). A record a
step wrote with `--impedance-declare-only` (`declare_only`: the copper is
the project's, only the ohms were recorded) is graded the same way and
marked declare-only; any other record left `applied: false` is skipped.
A net whose class names a KiCad 10 tuning profile also reports its copper
against the width, and a pair the P/N gap, the profile stores for each layer
(#1936): the length drawn at another width, the length facing its
partner at another gap, and the length on layers the profile gives no width
(not graded). A net with more than 0.01 mm off is marked `OFF PROFILE`
(`nets_off_profile`, each net's `profile_*` keys). Disclosure too, never in
the exit code.
Plane nets are skipped unless `--include-plane-nets`. Exit 1
when any reference-plane crossing is found, or when a net misses its declared
gap -- no ground beside it, or a gap off the declaration -- over more than
0.01 mm of its outer-layer length (`promise_broken`, the rule `board_score
--impedance-nets` counts by; the audit names those nets); else 0
(`--exit-zero`: always 0). The model is in [Impedance API](api-impedance.md).

- `--sample-step` (0.15 mm): how densely a trace is sampled.
- `--min-void-length` (0.3 mm): a shorter run over no reference copper is not
  counted.
- `--gap-ratio-limit` (3.0): side copper counts as coplanar where its gap is at
  most this many times the dielectric height.
- `--gap-tolerance` (0.05 mm): how far a measured gap may stray from the declared
  one.
- `--verbose` lists every crossing; `--top` (20) limits the rows of a table.

The JSON locates the declared-impedance reading. A net with a declaration has
`ohms_runs`, a row per stretch of its copper: `layer`, `width_mm`, `gap_mm`,
`start_mm` and `end_mm` (each `[x, y]`), `length_mm`, `ohms` and `status`.
`gap_mm` is the P/N edge gap on the stretch, 0 for a single-ended net, and
null on a row where no gap is read (`no facing mate`, `ambiguous`,
`overlap`). The status is `in range`, `low` or `high` against the declared
ohms at the same 10%, or the reason a stretch has no reading (`ohms` null):
`no facing mate`, `ambiguous` (more than one partner track faces it),
`overlap`, `unequal widths`, `no model`. `ohms_unmeasured_mm` totals the rows
with no reading and `ohms_outside_mm` the `low` and `high` ones. A pair is
read where a partner track of the same width, on the same layer, faces the
leg within 4 degrees of parallel (`FACING_TILT_DEG`) and no further than
twice the declared pair gap (0.5 mm when the record has none); a partner
tilted more than that is not read as facing. Where the partner is tilted the
gap changes along the leg, and the stretch is read in pieces of at most
0.015 mm of gap change (`FACING_GAP_STEP`), a row each. Rows merge only where
they are collinear and read alike, so a bend drawn as a KiCad arc, which is
read as chords, gives one row for every pair of facing chords (49 rows for
the 25 chords of a 90 degree arc at r = 10 mm, none longer than its 0.63 mm
chord). `--verbose` lists the rows that are not `in range`, longest first and
at most `--top` of them, each on its own and only from `--min-run-mm` up
(default 1 mm): a stretch made of shorter rows, such as that arc's, is in the
JSON and in the two totals but not in the list.

## Reference Plane Check (`check_reference_plane.py`)

Where does a signal track leave its reference plane (#595)? It reports, per
signal net, the track that runs over NO pour copper on its adjacent plane
layer(s), how many times a track crosses such a void, and how many times the
pour under it changes net, as text and JSON. Read-only, report-only (exit 0
whatever it counts; 2 when a `--nets` pattern names no net of the board; 3 for
a missing board).

```bash
python3 py_tools/check_reference_plane.py routed.kicad_pcb [--nets GLOB ...] \
    [--step MM] [--json report.json]
```

- A track's reference layers are the copper layers next to its own in the stack
  that carry a pour. Track on a layer with no poured neighbour is totalled apart
  (`unreferenced_mm`).
- The copper under a point is the zone's FILL (`plane_fill_model`: the zone
  clearance around foreign tracks, vias and pads included), so a slot a track or
  a row of vias cuts in a plane counts like a split between two pours. On a
  split plane -- a board-wide pour under higher-priority pours of other nets on
  the same layer -- a zone also gives way to each higher-priority zone of another
  net, at the larger of the two zones' clearances, so the gap around a power
  island reads as a gap and not as the pour beneath it. This reading gives way
  to the island's whole outline; the routing engine's fill model gives way to
  the fill the island keeps, as KiCad's filler does, and a pour of the same
  priority does not carve it (#483).
- Tracks are followed as chains: a net's segments on a layer, joined where
  exactly two of them meet. `crossings` counts the voids a track enters and
  leaves over copper (a track ending in a void does not cross it); `void_mm` is
  the length over no copper on any reference layer; `partial_crossings` counts
  the voids in one of two reference layers while the other stays under the
  track; `reference_changes` counts the places where the pour under the track
  changes net on a reference layer, across a void or not, on each reference
  layer. In `rows` these are the kinds `void`, `partial_void` and `change`, and
  a clearance hole (below) is `hole`.
- A void that lies inside the clearance of ONE via, drilled hole or pad on the
  reference layer is a clearance hole, not a split: it is counted apart
  (`hole_crossings`, `hole_mm`) and in none of the counts above. That includes
  the clearance around the track's own via at its end.
- Tracks are sampled every `--step` mm (default 0.1), so a void's length is good
  to one step.
- A signal net is one that is neither ground nor power
  (`list_nets.power_net_evidence`), as in the return-via check.

The JSON carries `reference_layers`, `totals`, `by_net` and `rows` (each crossing,
clearance hole and change with its position; `reference_layer` names the layer of
a partial crossing or a change). The measure is `reference_plane.
reference_plane_report`. It prices and routes nothing: it is the instrument a
routing cost for this would be judged by.

## Return Via Coverage (`check_return_vias.py`)

Which signal vias have no ground return via nearby? It reports every signal via
with no via or drilled pad of its OWN ground domain within `--distance`, per
net, as text and JSON. Read-only, report-only (exit 0 whatever it counts; 2
when a `--nets` pattern names no net of the board; 3 for a missing board).

```bash
python3 py_tools/check_return_vias.py routed.kicad_pcb [--nets GLOB ...] \
    [--distance MM] [--gnd-via-net NAME] [--json report.json]
```

- `--nets` — only the vias of these nets (`route.py --nets` glob syntax);
  default every signal via. Each pattern is accounted on its own: one naming
  no net of the board is named (`--nets pattern(s) matching no net of the board`,
  `patterns_matching_no_net`) and the exit is 2, since the `0 of 0` it selects
  would read as full coverage.
- `--distance` — default 2.0 mm, the `--add-gnd-vias` step's own
  `--gnd-via-distance` default. The review skill passes its tier distances.
- `--gnd-via-net` — pin every return to one ground net, as the step's flag
  does; default each via's own ground domain (#489).

A signal via is a via on a net that is neither ground (every ground of the board) nor
power (`list_nets.power_net_evidence`: a supply by its name, its pins or its
parts, `list_nets.net_roles`, or a net the board draws a pour for). The test is
`return_vias.ReturnViaModel`, the one `route_planes.py --add-gnd-vias` and the
Planes tab skip a covered via with, so the check and the step cannot disagree.
A signal on a side of the board's barriers that has no ground (a relay's contacts,
the mains) has nothing to return to: `without_ground` counts those vias, and they
are none of `signal_vias`.
The JSON carries `signal_vias`, `uncovered`, `power_vias` (left out),
`power_nets` (the nets those vias are on, each with its via count and why it
reads as power, also listed on the console), `distance_mm`, `gnd_net`, `by_net`
and every `uncovered_vias` entry with its nearest return distance. A raw count
over-reads vias inside a BGA field, and a layer change between two layers that
share one reference plane: the stackup is not consulted. `board_score
--impedance-nets` publishes the count for the named nets as
`advisory.return_vias`, outside `blocking`, and its `RETURN VIAS` line names a
named net whose vias were left out as power.

## Power Drop Report (`check_power_drop.py`)

How many millivolts does each load lose, and how much current does each via
carry, with every load drawing at once (#1847)? The "Power trace ampacity"
line a route step prints names a net's narrowest segment and its rating; it
does not know the loads. This solves each net of a loads file as one resistor
network of its tracks, vias and copper pours. Read-only and report-only: an
item over its rating never changes the exit code. Exit 0 when the report is
complete, 1 when it is INCOMPLETE (below), 2 for a loads file it cannot read,
3 for a missing board or loads file.

```bash
python3 py_tools/check_power_drop.py routed.kicad_pcb --loads loads.json \
    [--via-plating-um UM] [--pour-mesh-mm MM] [--temp-rise C] [--json report.json]
```

The loads file states what a board file cannot -- which pad feeds the net and
what each load draws (pads as `REF.PAD`, currents in A):

```json
{"nets": {"+3V3": {"sources": ["J1.1"],
                   "loads": {"U1.1": 0.5, "U2.1": 0.3}}}}
```

Pads of one part that share a number are one pin: `J1.1` names every pad of
`J1` numbered `1`, joined as one terminal, so a connector's two pads `1` both
feed and an exposed pad split into several pads of one number all draw.

- A track segment is `rho * length / (width * thickness)`, at its layer's own
  copper weight from the stackup (1 oz without one, which the report then
  names under `not_modelled`). A via is a barrel
  between the layers it is joined on, `rho * height / (pi * (drill + wall) *
  wall)` -- the drill is the finished hole, the wall the plating around it.
  Its height is the span between the layers it joins: from the stackup's
  copper and dielectrics, else the board's declared thickness with the
  copper layers spread evenly through it, else 1.6 mm, which the report then
  names as assumed (`via_height_from` in `--json`).
- Copper joins wherever it overlaps, as KiCad connects it: a track end
  within its half-width of a pad's copper, a track passing over a pad, a via
  whose disc meets a track or a pad, two track ends whose copper overlaps
  without meeting, a tee within the trunk's half-width, two same-net tracks
  that cross, two overlapping pads. A contact part-way along a track cuts the
  track there. A straight track drawn in several pieces of one width is solved
  as one, so where it is split does not change what its ends reach (#2219).
- A copper pour is a sheet of `rho / thickness` ohms per square: its fill is
  read from the fill model (`plane_fill_model.get_fill_models`, the copper the
  pour lays around foreign items) and solved on a square mesh, each cell
  weighted by the share of it that is copper. A via, a pad and a track end on
  the pour meet the cells under their copper. Whether one is on the pour at
  all is read off the fill model's own raster (its copper reaches a fill
  cell), not off the mesh, so a track end beside the fill stays off it at
  every `--pour-mesh-mm` and wherever the mesh grid falls.
- `--pour-mesh-mm` — the mesh cell, default 0.25. A 20 x 2 mm strip between
  two pads reads within 1% of `rho * L / (W * t)` at the default.
- `--via-plating-um` — the barrel wall, default 25. It is an ASSUMPTION about
  the fab, and the report says so until the flag states it.
- `--temp-rise` — the rise the ratings are read at, default 10 °C: IPC-2152
  (`plane_resistance.calculate_max_current_ipc2152`) for both, on a track's
  cross-section and on a via barrel's plated one.

Per net it prints the current solved and the worst drop, each load's drop,
each via's current against its rating, and the track segments carrying the
most (every one in `--json`), marking `OVER` what exceeds its rating. Several
vias in parallel share the current by their resistances, so a rail that
needs two vias and has one shows that via over its rating.

What is not in the solve is named, never guessed: a load with no copper path
to a source is `NOT SOLVED` and gets no number, and its net's line, the
`INCOMPLETE:` lines under it and the closing `REPORT INCOMPLETE` say so. The
other loads are then solved as if it drew nothing, so their drops and the
worst drop read low. The same holds for a reference that is not a pad of its
net, a net with no source, and a net the board lacks. A net is also
`INCOMPLETE` when one track end reaches both a source pad and a load pad that
do not touch: the copper between them is not solved, and the line names the
two pads. In `--json` each net
carries `complete` and `incomplete` (the reasons), `stated_current_a` next to
`total_current_a`, and the report a top-level `complete`. **Thermal-relief spokes are
not modelled** (a pad's contact with a pour is taken as solid, so its drop
reads low by the spokes' resistance); a pour with no fill model is left out
and the drop is then an upper bound; footprint graphic copper is left out. The pour is
read from this tool's fill model of the zone, not from KiCad's stored fill.
The engine is `power_drop.solve_net`.

## Reachability Check (`check_reachability.py`)

Is this pad reachable at all, or is the router being blamed for the geometry?
It measures the widest track that can get from the pad to the rest of its
net (a distance transform plus an exact widest path), at the clearances the
board would actually route at: each foreign track, via and pad is held to the
value its PAIR with the routed net's track gets, through check_drc's resolver
(both net classes, the sibling `.kicad_dru`'s class/type-scoped and layer
rules, a pad override; #1625), pinned up to the fab floor. The knobs line
names a rule or class that set a pair's value (`pairs priced by rule
'<name>': 0.1mm`), and `--json` carries it as `clearance_sources`. A via's
legality is judged at the same track pricing.

```bash
python3 py_tools/check_reachability.py board.kicad_pcb --pad U3.23
python3 py_tools/check_reachability.py board.kicad_pcb --net GND --at 142.5,88.1
python3 py_tools/check_reachability.py board.kicad_pcb --pad U3.23 --track 0.15 --json
```

- **PASSABLE** (exit 0) — a route exists at this track width; a failed route
  there is a finding about the router (grid, ordering, rip-up budget).
- **CAGED** (exit 1) — no route exists at any grid; the fix is placement or a
  spec change. `--defect-json PATH` then writes the throat coordinates, the
  nearest foreign pads, the shortfall and the relief distance per direction,
  which `render_placement.py --defect-json` crops a panel to.
- **INCONCLUSIVE** (exit 3) — neither (#2045). A raster bottleneck stands up
  to 3.5 steps from the continuous one, so a margin inside that is no
  finding: such a reading is re-measured at halved steps (down to 1 um,
  within a cell budget) until its margin leaves its own step's resolution,
  and the verdict is read there, with the coarser readings in `--json`'s
  `refined_from` and the step's band as `resolution_mm`. Measured: a 46 um
  step read +1 um PASSABLE for a pad a 5 um step put 89 um short; it now
  refines to CAGED. Only a reading the budget cannot settle is INCONCLUSIVE;
  re-measure it on a small `--view` round the throat at a finer `--step`.

`--track` / `--via` / `--clearance` default to the board's Default net class,
then its `min_track_width` / `min_via_diameter` constraint, then
`routing_defaults` (track 0.3, clearance 0.25, via 0.5) -- `escape.lane_rules`,
the resolver `--part` and the lane ledger share (#1837) -- and are wrapped at
the fab floor; the knobs line names each value's source (`fixed default` on a
board with no project), and `--json` carries them as `floors`;
`--layers` (seed pad's layer first), `--step` (raster, 0.01 mm), `--margin`
(4 mm view half-size) or `--view` set the measurement window. `--json` prints
only the JSON; `--json-out PATH` also writes it. Exit 2 when an argument names
nothing on the board (a ref, a pad number), the board cannot be read, or
nothing of the net is inside the view (NO-TARGET).

`--part REF` (#1817) asks the question one pad at a time cannot: how many of
the part's signal nets can leave a window round it (`--margin`, default 3 mm)
AT ONCE, each by its own track. N pads that share one lane each read PASSABLE
under `--pad`; here they share it. It is a maximum flow
(`placement/escape_flow.py`) over a lattice of half-lane cells, at the rules
`--pad` resolves (the same resolver and fab wrap; `--track` / `--clearance` /
`--via` override), printed with their sources and carried in the JSON as
`rule_sources`, each net's own halo usable only by that net, another part's copper
of the same net a place to end, a via wherever one fits on every layer and no
rule area bans it. Plane nets (ground and supply names) and nets with no
copper off the part are no demand. The lattice OVER-STATES capacity (two
tracks a lane apart cannot share a half-lane cell, but a one-lane gap
straddling two cells reads as two), so **a positive deficit is a proof** --
exit 1, naming the parts whose copper closes the cut -- and 0 (exit 0) is
"not proven short". A pad no track of this width can legally touch is
counted as escaping and named. The proof is AT THE RULES PRICED: a part
escaped with narrower tracks or smaller vias than the Default class reads
short (a 0.8 mm BGA a human escaped at 0.15-0.19 mm tracks and 0.4 mm vias,
on a 0.2 mm / 0.6 mm Default class, reads 19 nets short, and 0 at
`--track 0.15 --clearance 0.15 --via 0.4`); `stranded` names the nets left
without a path. When no lattice cell is saturated those nets are closed in
where they start, and the cut is named as the OTHER parts with pad copper
within a halo's reach of their pads (clearance + half the wider of track and
via + one cell) on any layer: a part in front of a pin, or one on the far
side taking the via site -- on that BGA the capacitors under it, and with
those gone it reads 0 short at the same class. Only when no other part is
that close, and none lines the space the pads still open into, does the line
name the part's own pads and narrower geometry as the other answer.
The flow grades the PLACEMENT: like `--pad`'s verdict, it sets the board's
routing aside. A `routed` line says how much was set aside, and the JSON
carries `graded` and `routed_set_aside` (#1981). It also counts the nets that
can leave by a track, not a via site beside each pin. A via-drop fan-out run
after a route step can therefore drop pins this flow reads as free, because the
routed tracks now stand on their via sites. `qfn_fanout.py` names that
copper for each pad it drops.

```bash
python3 py_tools/check_reachability.py board.kicad_pcb --part U3
python3 py_tools/check_reachability.py board.kicad_pcb --part U3 --try-move C1 --intent intent.json
```

With a deficit, `--try-move REF` tries one of the parts that close the cut a
little farther off, on copies of the board, and prints the move that brings the
deficit down most: 0.3 and 0.8 mm in four directions, or each `--offset DX DY`
given (up to 16). `--intent` holds the trials to a floorplan intent. That is
advice from the flow alone; `--retry-fanout bga` or `qfn` also fans the part out
and routes its nets on the copy, and only suggests a move whose copy passes
`check_drc` and `check_connected`. With no deficit, `--retry-fanout` names what
the fanout's dropped pads ran into, most pads first. Neither option changes the
board or the exit code.

## Net Forensics (`net_forensics.py`)

For each named net: its copper **islands** (which pads sit in each), the
**gap** between the two largest (the unclosed edge, with coordinates and
distance), the **walls** (foreign copper within `--radius`, default 1 mm, of
each gap end, nearest first per layer) and, with `--route-log`, the net's
routing / rip / restore **history** grepped from a step log.

```bash
python3 py_tools/net_forensics.py routed.kicad_pcb --nets BT_PCM_SYNC USB_D_P \
    [--radius 1.0] [--route-log step11.log] [--log forensics.txt] [--json-out forensics.json]
```

An island is what tracks, vias and pads join: a pour is not counted. A net whose
pads meet in a pour therefore reads as many islands with gaps between them,
connected or not; [`check_connected.py`](#connectivity-checker-check_connectedpy)
says whether it is open.

`converge.py where` runs it on a run's open nets.

## Parser-Parity Validator (`validate_pcb_data.py`)

Headless twin of the GUI About-tab "Validate PCB Data" button: loads the board
with pcbnew, builds `PCBData` from the live board objects (the GUI plugin's
path), text-parses the same file with `parse_kicad_pcb` (the CLI path), and
diffs the two models with `compare_pcb_data`. Any difference means one of the
two parsers mis-models the board (pad geometry, arc tracks, zones, bounds,
...) and the CLI and GUI would route against different worlds.

```bash
python3 py_tools/validate_pcb_data.py board.kicad_pcb [more.kicad_pcb ...]
```

Needs the pcbnew Python module; when run with a plain `python3` it re-execs
itself into KiCad's bundled interpreter automatically. Exit 0 = all boards
match, 1 = differences, 2 = error. The stress-test flows run it per board
(RUNBOOK rule 1b; `redo_stress_test.py` validates the final board after each
replay, `--skip-validate` to opt out).

## Board Copy (`copy_board.py`)

Copies a board **together with its sibling files** (#441). Use it instead of
`cp` whenever a board is renamed or duplicated mid-chain.

```bash
python3 py_router/copy_board.py src.kicad_pcb dst.kicad_pcb
```

A bare `cp a.kicad_pcb b.kicad_pcb` strands the `.kicad_pro`, which carries
the DRC floor the board was routed to: the next routing step then reads no
project, takes its floor from the stock (looser) net class, and its writeback
stamps that over copper routed tighter, so KiCad grades correct copper as
clearance violations (icepi_zero: a dropped 0.09 mm floor became 0.10 mm and
160 phantom grazes). `copy_board` copies the `.kicad_pcb` and every sibling in
`copy_board.SIBLING_EXTS` (`.kicad_pro`, `.kicad_prl`, `.kicad_dru`,
`.design-brief.json`), and records itself in a stress-run redo manifest like
the routing tools do. The routing scripts warn when an input board has no
sibling `.kicad_pro`.

## DRC Settings Fixer (`fix_kicad_drc_settings.py`)

Rewrites a board's **project file** (`.kicad_pro`) so that a manual DRC in the
KiCad GUI shows only the routing-relevant errors instead of stock-default noise,
making KiCad's enforced constraints consistent with the floors the board was
actually routed to (issue #160).

KiCad stores DRC *design rules* and *violation severities* in the `.kicad_pro`,
not in the `.kicad_pcb`. A freshly written board gets a project with KiCad's
defaults, which produce noise in two ways:

1. **Constraint floors stricter than the routed board** — stock `min_clearance`
   0.2 mm, `min_via_diameter` 0.45 mm, `min_track_width` 0.2 mm,
   `min_hole_clearance` 0.25 mm — fire on every track/via/drill the router placed
   below them (hundreds of markers). They are spurious at the real manufacturing
   floor; `check_drc.py` never reports them.
2. **Non-routing categories** — courtyard overlaps, solder-mask bridges and
   footprint/library markers (`annular_width`, `lib_footprint_*`) the router
   neither creates nor fixes — often dominate the report (e.g. ~200 annular +
   ~150 library markers on the orangecrab stress board).

The script sets the relevant **Constraints** to the per-object minima the board
uses — copper `min_clearance` (+ the Default net-class **clearance**),
`min_hole_to_hole`, `min_hole_clearance`, `min_copper_edge_clearance`, and the
min track / via / drill / annular sizes.

**The board floor and the net-class clearance are two different numbers**
(#900). `rules.min_clearance` is an *absolute* floor KiCad applies underneath
everything, including a pad's own `(clearance …)` override and a `.kicad_dru`
rule — so it is capped at the smallest copper-pad clearance override on the
board (#530); leaving it above one would flag copper routed correctly at that
value. The net classes carry the clearance the board was actually **routed** to
and are capped by **neither** that override nor a `.kicad_dru` rule: a class
lowered to one part's 2 mil library override would declare every pair in that
class legal at 0.05 mm, and the next chain step reads that class back as the
board's own floor and routes the whole board at it. Both writebacks — the file
one and the live-`pcbnew` one — record the two apart.

> A second cap, at the smallest `.kicad_dru` layer-rule clearance (#498),
> applies to `rules.min_clearance` in the writeback the ROUTING steps use
> (`fix_project_for_output`, and its live-board twin). This standalone CLI has
> never applied it: run it on a board with a relaxing rule and the recorded
> floor is your `--clearance`, not the rule. Pre-existing, and named here
> because the paragraph above would otherwise imply otherwise.

The net-class `track_width`,
`via_diameter`, `via_drill` and `diff_pair_*` values are **never written**: KiCad
loads them as draw defaults (`opt`), not DRC minimums, so lowering them prevents
no violation and rewrites the designer's intent — one 0.127 mm neck used to make
the Default class 0.127 mm and every later run then routed at it (#842).
Severities are **untouched unless you pass `--relax-severities`** (#856); with
it, the courtyard / solder-mask / footprint categories go to `ignore`,
`starved_thermal` and `courtyards_overlap` to `warning`, each change is printed,
and the previous value is recorded under `kicad_routing_tools.saved_severities`
so it can be restored.
For the **size** floors (track / via / drill) it uses the **smaller** of the
routing param you pass and the smallest such object actually on the board, so a
later coarse step (say a 0.3 mm repair pass) can't raise the floor above 0.127 mm
tracks that earlier steps left — the floor always sits at or below the smallest
object physically present. A size param you do not pass is the active fab
tier's deepest floor (for the default `auto`, the advanced rung). **Clearance / hole-to-hole / edge** can't be read back
from the board (a spacing isn't stored per object, and the *achieved* spacing may
dip below the intended value at real violations, which we must not mask), so they
come from the routing param; across a chain they accumulate the **minimum** used
in any step via the only-loosen rule as each step threads its `.kicad_pro` to the
next. Clearance defaults to the project's Default net-class clearance when not
passed, and hole-to-hole to the fab floor (0.20). Pass the routing parameters
(`--clearance`, `--hole-to-hole`, `--edge-clearance`, `--track-width`,
`--via-size`, `--via-drill` — the same values you gave `route.py`) to pin them
exactly. This standalone CLI always clamps the NON-Default net classes'
clearance down to the copper clearance too (the routing steps do so only under
`--clearance-ceiling`, below).

If the project has **no** Default net class (a bare/stub project), the script
seeds a *complete* one before lowering its clearance — KiCad silently ignores a
sparse net class and falls back to the stock 0.2 mm clearance, so an incomplete
class would leave the board flagging 0.2 mm clearance everywhere.

**Only loosen, never tighten.** Every constraint is set to `min(current, target)`
— lowered toward the fab floor but never raised — so the fix can never introduce
a new violation or silently strengthen a rule you set looser. `clearance` shorts
and `unconnected_items` are left untouched (KiCad shows unconnected items in
their own tab).

**The board's edge.** A fab mills at 0.20 mm from copper, and every step holds
what it lays to that at least (#441), whatever the project says. The project's own
`min_copper_edge_clearance` stays as you have it: KiCad grades the pads of the
board by it as well, and who puts a card's fingers 0.1 mm from the edge declares
0.1 there, or 0 for no check. So KiCad learns of the 0.20 by a rule in the
`.kicad_dru` beside the board, for tracks, vias and pours alone:

```
# Written by KiCadRoutingTools (docs/utilities.md, "The board's edge"): tracks, vias and pours keep what a fab mills at; the pads keep the project's own distance.
(rule "kicad_routing_tools copper off the edge"
	(condition "(A.Type == 'Track' || A.Type == 'Via' || A.Type == 'Zone') && B.Layer != 'Margin'")
	(constraint edge_clearance (min 0.2mm)))
```

It stands there where the project asks for less than 0.20 mm, and where it says
nothing of the edge: KiCad takes 0.5 then, and would name what was laid between
the two. Such a project stays silent, and the pads are graded at KiCad's 0.5 as on
the board you came with. KiCad holds copper off a drawing on the Margin layer as off
the edge; nobody mills there, so the rule leaves it to the project's own number (in a
silent project, where that is 0.5, it binds there too). Where the project asks for 0.20 or more there is no rule; its value is
lowered only to what a run laid nearer, on your `--board-edge-clearance`. The rule
stands before every rule of your own, so that each of those wins over it, once
however many steps run, and it is taken out again when the project asks for enough
by then. `--no-fix-drc-settings` writes neither. Every step after it reads it as the
board's distance for what it lays. A step of the plugin and its Apply write it into
the file beside the open board; KiCad reads that file when it runs its DRC or opens
the board, so refill the zones (`B`) only after one of the two. Apply says so.

**KiCad-version safe.** The script edits only the `.kicad_pro` (JSON); it never
touches the `.kicad_pcb` (unless you pass `--enable-used-layers`), so a KiCad-9
board (`version 20241229`) stays
KiCad-9 — unlike a `pcbnew`/GUI round-trip, which upgrades the board to the
running KiCad's format on save. (One caveat: copper **zones** are not refilled by
`kicad-cli pcb drc` unless it is given `--refill-zones`, so a stale GND pour can
still show "zone clearance" markers on the command line; KiCad's *interactive*
DRC refills zones first, so those do not appear in the GUI.)

> **Close the board in KiCad before running.** KiCad keeps the project in memory
> and overwrites an externally-edited `.kicad_pro` on save/close, reverting the
> fix. Run the script with the board closed, then reopen.

### Usage

```bash
python3 py_router/fix_kicad_drc_settings.py board.kicad_pcb [OPTIONS]

Options:
  --clearance MM        Copper clearance floor (default: project Default net-class clearance)
  --hole-clearance MM   Hole/copper clearance floor (default: the copper clearance)
  --hole-to-hole MM     Hole-to-hole clearance floor (routing --hole-to-hole-clearance;
                        default: the fab floor)
  --edge-clearance MM   Copper-to-edge clearance floor (routing --board-edge-clearance)
  --track-width MM      Min track width (default: the smaller of the fab tier's
                        deepest floor and the smallest track on the board)
  --via-size MM         Min via diameter (default: likewise, smallest via)
  --via-drill MM        Min hole/drill diameter (default: likewise, smallest drill)
  --relax-severities    ALSO lower the non-routing DRC severities (off by default,
                        #856): courtyard / solder-mask / footprint categories ->
                        ignore, starved_thermal and courtyards_overlap -> warning.
                        Previous values are kept in kicad_routing_tools.saved_severities
  --keep-courtyards     With --relax-severities: do not ignore the courtyard categories
  --keep-mask           With --relax-severities: do not ignore solder_mask_bridge
  --keep-footprint      With --relax-severities: do not ignore footprint/library
                        categories (annular_width, lib_footprint_issues, lib_footprint_mismatch)
  --keep-thermal        With --relax-severities: leave starved_thermal untouched
  --ignore CAT [CAT...] Additional severity categories to set to "ignore" (works
                        with or without --relax-severities)
  --ignore-warnings     Set EVERY category currently at "warning" severity to
                        "ignore" (hides all warning markers; errors untouched)
  --enable-used-layers  Also add any layer the board uses but its (layers) table
                        lacks back into the .kicad_pcb (stops item_on_disabled_layer)
  --dry-run             Print what would change without writing
  --fab-tier, --fab-overrides  The fab tier the default size floors come from
```

It also accepts `--diff-pair-gap` / `--diff-pair-width`, `--relax-drc-severities`
and the shared `--escalation` / `--clearance-ceiling` / `--strict-sizes`, none of
which changes anything here: the net-class diff-pair values are draw defaults it
never writes (above), and the severity switch of this CLI is `--relax-severities`.

When the board has no sibling `.kicad_pro`, the script seeds a minimal one and
fills it (with `--dry-run` it stops and says so instead). The script is
idempotent and accepts either the `.kicad_pcb` or the `.kicad_pro` path.

### Runs automatically after routing

You normally don't run this by hand: **`route.py`, `route_diff.py`,
`route_planes.py`, `repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py` and
`place_fanout_clearance.py` invoke it as their final
step** (issue #160), pinning the floors to the clearances/sizes they just routed
with, so the written project is DRC-consistent by default. If the output is a new
file with no project yet, they copy the input board's `.kicad_pro` (or seed a
complete one when the input has none). Pass `--no-fix-drc-settings` to skip it
(every one of them, `place_fanout_clearance.py` too since #1578; route.py's
mid-run copy of it, the #650 in-run floor sync, is skipped with it, #1285), or
`--relax-drc-severities` to ALSO lower the non-routing severities (off by
default, #856; with it, `--keep-thermal` leaves `starved_thermal` as it is, and
without it `--keep-thermal` does nothing). Every routing step
that writes the project prints one `PROJECT_WRITES_JSON: {...}` line listing
what it changed, so a harness can see it without grepping prose. Its `writes`
include what route.py's in-run floor sync wrote earlier in the step, which
`inrun_writes` lists again on its own (#2105).

A step writes only the floors of copper it drew. A fanout writes its via
floors only when it placed a via and nothing when it drew nothing (#1195,
`fanout_fix_kwargs`). A pour (`route_planes.py`, the Planes tab) writes its
via floors and hole-to-hole only when it placed a via, its track floor only
when it laid a track, and its copper-to-hole floor only when it drew either
(#1319, `plane_fix_kwargs`); its soft-joint bridges, which join copper the
board already carried, are not copper it drew (#1577,
`plane_floor_segments`). A bare pour writes the copper clearance alone,
because a KiCad refill regrows the pour at max(zone clearance, net class).
`route_diff.py` (and the Differential tab) writes the copper-to-hole floor it
HELD -- the board's own `min_hole_clearance`, which its router keeps NPTH
walls at -- lowered only to the smallest distance from the copper it drew to a
hole of another net (a P via's drill beside the N track can sit under it), and
never below its copper clearance (#1369, `step_hole_clearance`). It used to
write the copper clearance, which the delivered fill then followed. `route.py`
(#1493), the fanouts, `bga_fanout.py`, `qfn_fanout.py` and the Fanout tab
(#1568), and the pours, `route_planes.py`, `repair_planes.py` and the Planes
tab (#1577), write it the same way, and a floor written under the board's own
is a `hole_clearance` row in `JSON_SUMMARY.design_rules`. A writeback only
ever lowers this floor: a step whose copper holds more than the project
already declares says so (`Copper-to-hole floor stays ...`) rather than
raising it. A rule written below the hole clearance the via descent ladder
preferred a ring for is recorded with it
(`kicad_routing_tools.via_ring_hole_clearance`: `{rule, hole_clearance}`), so
a later step's ladder prefers the same ring while the rule still holds that
value; KiCad and `check_drc` grade the rule (#1914).

The `#530` cap lowers `rules.min_clearance` to the smallest pad clearance
override the run honoured (KiCad floors an override there), and the `#498`
cap to the smallest `.kicad_dru` clearance rule. The first number belongs to
one part and the second binds only the items its rule names, which route at
the rule anyway, so the writeback records either
(`kicad_routing_tools.pad_override_min_clearance`: `{rule, board}`), and
`--escalation board` reads the board's own minimum (`board`) while the rule
still holds the capped value (#1369, #2060).

The `FAB FLOOR RELAXED` disclosure compares against the floors the board declared
before the chain began (`kicad_routing_tools.fab_floor_origin`). A floor that
origin does not carry was never declared, so nothing is reported as its
"ORIGINAL".

When routing used `--clearance-ceiling` (#530; formerly the implicit meaning of
`--clearance`, #439), the writeback also **clamps** each NON-Default net class'
**clearance** DOWN to the ceiling, so KiCad grades the copper at what was
actually routed rather than at the (usually aspirational) stock class. Without
it the classes are preserved (each net routed at its own class; `--clearance`
alone sets only the Default class). In the GUI the **Clearance ceiling** checkbox
next to Min Clearance is the switch.

The **GUI plugin** does the equivalent on the live board via the pcbnew API
(`BOARD_DESIGN_SETTINGS` + the Default net class clearance) after routing, and
marks the board modified so your next save keeps it. A single **"Fix DRC settings
after routing"** checkbox on the **Route tab** controls this for every routing
action in the dialog — single-ended routing, differential pairs, and plane
create/repair all read that one shared toggle (it is on by default); a **"Relax
non-routing DRC severities in the project"** checkbox on the **Advanced
tab** is the GUI counterpart of `--relax-drc-severities` (off by default). Both
front-ends share the same target-computing logic (`compute_targets` /
`severity_plan` in `fix_kicad_drc_settings.py`) and differ only in how they apply
it (`.kicad_pro` file vs. pcbnew API).

### Examples

```bash
# Default: derive floors from the board's own minima + project clearance;
# severities untouched
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb

# Also silence the courtyard, solder-mask and footprint/library
# (annular_width, lib_footprint_*) categories -- explicit opt-in
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb --relax-severities

# Pin every floor to the routing parameters you gave route.py (recommended)
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb \
    --clearance 0.15 --track-width 0.15 --via-size 0.4 --via-drill 0.3 \
    --hole-to-hole 0.2 --edge-clearance 0.0

# Preview without writing
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb --dry-run

# Pin the hole-clearance floor explicitly
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb --hole-clearance 0.1

# Also silence every warning-severity marker (track_dangling, silk_*, etc.)
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb --ignore-warnings

# Keep courtyard checks, ignore only the mask bridges plus one extra category
python3 py_router/fix_kicad_drc_settings.py routed.kicad_pcb --relax-severities --keep-courtyards --ignore starved_thermal
```

### Output

Prints each change (`rules.min_hole_clearance: 0.25 -> 0.0889 mm`,
`net_class[Default].clearance: 0.2 -> 0.1 mm`,
`severity[solder_mask_bridge]: error -> ignore`, …) and a reminder to reopen the
board. On a typical dense BGA board this turns a ~300-violation DRC into the few
dozen genuine routing errors (clearance + shorts + real sub-floor hole clearance).

## Fab Tier Floors (`fab_tiers.py`)

A shared library — not a stand-alone command — that defines the JLCPCB
manufacturing **floor ladder** every routing/DRC CLI shrinks tracks, vias and
clearances *down toward*. It is stdlib-only so the lightweight DRC-settings
script can import it without the PCB parser, and its `add_fab_tier_args()`
helper adds the same flags to `route.py`, `route_diff.py`, `route_planes.py`,
`repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py`, `check_drc.py`,
`fix_kicad_drc_settings.py`, `list_nets.py` and `check_reachability.py` (so a
flag is identical everywhere). The defaults live in `routing_defaults.py`
(`FAB_TIER`, `ESCALATION`).

- **`--fab-tier auto`** (default) — the standard floor, **escalating to
  `advanced`** (one warning per context, counted in the run summary) when a
  fine-pitch fan-out, a plane tap or a last-resort via genuinely cannot fit at
  the standard floor.
- **`--fab-tier standard`** — the cheap, no-extra-cost floor. A **hard** floor:
  it never escalates.
- **`--fab-tier advanced`** — JLC's tighter, "more costly" floor (0.25 via /
  0.15 drill, 0.0762–0.10 mm track, 0.09–0.10 mm clearance). A **hard** floor.
- **`--escalation off|board|fab`** (default `fab`) — how far below a
  *requested* size a failing net may be retried; `--clearance-ceiling` caps
  every net class that asks no more than the board's ordinary nets; `--strict-sizes` turns any delivery below the requested size
  into exit code 3. See [Fab Tier Options](configuration.md#fab-tier-options).

`--fab-overrides FILE` overlays the selected tier with a plain, human-editable
`key = value` file — only the floor values listed change; the rest come from the
base tier. Supplying one **disables escalation** (the floor becomes exactly
*base tier + file*), since the file states your exact fab limits. Keys are
`track_width`, `clearance`, `via_diameter`, `via_drill`, `hole_to_hole`,
`pad_hole_to_hole`, `annular`, `board_edge`; `#` starts a comment; values are in
mm and must be > 0 (unknown/invalid lines are warned and skipped). A
fully-commented template listing every key and the built-in tier values ships as
[`fab_overrides.example.txt`](../fab_overrides.example.txt) in the repo root.

```bash
# Default: the standard floor, escalating where a fan-out cannot fit (warned + counted)
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*"

# A hard standard floor: never escalate
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-tier standard

# Opt the whole board into the tighter, more-costly floor
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-tier advanced

# Declare your own fab capability (pins the floor, no escalation)
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-overrides my_fab.txt
```

See [Fab Tier Options](configuration.md#fab-tier-options) for the full floor
tables and the escalation policy. A size or clearance flag set below the fab's
physical floor is pinned up to it, with a warning; an explicit request below
the selected tier but above that floor is drawn as asked.

## Fill for Delivery (`fill_for_delivery.py`)

A routed board ships zone **outlines** with no `(filled_polygon ...)`: the
writer emits the `(fill yes ...)` properties, and nothing in the plane path
ever writes a fill. Opened in KiCad before a refill — or graded by `kicad-cli
pcb drc` **without** `--refill-zones` — such a board reports plane-net opens
that are not real. Measured on `lvds_converter_dualclk_gnd` with its fills
stripped: **54 unconnected without the flag, 42 with the fill written** — 12
phantom opens that were never a routing defect.

This is the opt-in delivery step (issue #910). It runs KiCad's own
`ZONE_FILLER` through the bundled interpreter and saves with
`aSkipSettings=True`, so the sibling `.kicad_pro` — and every non-Default net
class in it — survives; the tool re-reads the classes afterwards and
**refuses**, deleting its own output, if any went missing.

### Usage

```bash
python3 py_tools/fill_for_delivery.py routed.kicad_pcb -o delivered.kicad_pcb
```

| Flag | Meaning |
|------|---------|
| `-o, --output` | Destination board (required, and not the input itself). Its siblings (`.kicad_pro`, `.kicad_prl`, `.kicad_dru`, design brief) are copied first, via `copy_board`. |
| `--timeout N` | Seconds to allow the KiCad fill (default: the exact-fill budget). |
| `--baseline BOARD` | The board *before* the routing that made the input. Used only when the re-save changes the file format (below): vias it already had under solder keep what it gave them. |
| `--exit-zero` | Report problems but exit 0. |

`route.py --write-fill` does the same thing in place, at the very end of a
run, after the DRC-floor writeback — so the fill is graded against the
project's real net classes.

**File format.** KiCad saves what it runs, so a board older than KiCad 10 comes
back as KiCad 10's format (printed as `file format: 20241229 -> 20260206`; KiCad
9 cannot open the copy). That format can declare per-via protection, and the
re-save writes an explicit `(capping no) (filling no)` on every via. The tool
removes those tokens again and declares IPC-4761 Type VII on the vias in a pad
or paste opening — the declaration the route step makes on a KiCad 10 file — so
`check_drc` reports the same zero via-in-paste violations it did on the input.
A filled copy with more unprotected vias-in-paste than its input is refused.

### Output

```
Filled: delivered.kicad_pcb
  filled_polygon blocks: 1
  net classes preserved: 2
  unconnected (no --refill-zones): 54 -> 42
```

The before/after line is the record that the fill **revealed** connectivity
rather than changing it.

### Requirements and exit codes

Needs KiCad's bundled python (`KICAD_PYTHON` overrides the search) or, where
that has no pcbnew (KiCad 11), the `kicad-cli` of KiCad 10 or later
(`KICAD_CLI`); the copy is then in that KiCad's file format. Without either
the step reports `no_kicad_python` and writes no fill — the copied board
is simply unfilled, and `kicad-cli pcb drc --refill-zones` (or **B** in
KiCad) still grades it correctly. When a net class went missing it removes
the output and its siblings instead. Exit 0 when filled with classes intact,
1 when the fill did not run or a class went missing (`--exit-zero`: 0 either
way).

## Reach Metrics (`repo_metrics.py`)

Snapshots this repository's own GitHub reach — release asset downloads, daily
views and clones, referrers and popular paths — into a snapshot archive, and
renders `docs/site/` for GitHub Pages — a landing page at the root and the
metrics page at `/metrics`. Run daily — and on every published release — by
`.github/workflows/metrics.yml`.

**Where the archive lives:** the orphan **`metrics-data`** branch, not `main`.
It has to be committed (see below) but not to a branch anyone reads history on:
one bookkeeping commit per day plus one per release buries the project's real
log, and eight had landed within two days of the workflow going live. The
branch shares no history with `main` and holds nothing but the JSON. Locally
the default is still `metrics/data/`; `--data-dir` (or `$KRT_METRICS_DATA`)
points the collector anywhere, which is how CI aims it at the branch checkout.

    git fetch origin metrics-data
    git show origin/metrics-data:traffic_daily.json

Snapshots taken before 2026-09-16 remain in `main`'s history; the branch was
seeded from the last of them.

**Why it must be committed and run on a schedule:** GitHub's traffic API is a
**rolling 14-day window** that is never backfilled. Days older than that are
discarded by GitHub and cannot be recovered by anyone, so the committed archive
on `metrics-data` is the project's only history of its own reach. Actions
artifacts expire and the Actions cache is evicted, so neither can hold it — it
must be a branch. Release
counters do not expire, but they are **cumulative**, so "how many downloads
last week" exists only as the difference between two snapshots.

Each traffic call returns 14 daily buckets, so any cadence under a fortnight
observes every day — the margin is the point: weekly left one run of slack,
daily leaves thirteen. Merging is by date keeping the **max**, which makes the
heavy overlap between daily runs idempotent and lets a part-elapsed day be
corrected by the next run instead of being frozen low. Snapshot stores are
thinned to one per ISO week after 30 days, which cannot move a lifetime total
(counters only rise, so the last snapshot of a week holds its maximum).

**Two populations, never summed.** The PCM zip is what KiCad's Plugin and
Content Manager fetches on install/update, and it accumulates on whichever
release PCM currently points at — so a newer release showing few zip downloads
means PCM has not been pointed at it, not that interest fell. The
`grid_router-*` binaries are fetched by `build_router.py` and therefore count
from-source installs **including this project's own CI**: every Modal image
build downloads the Linux binary, which makes Linux an upper bound rather than
a user count.

**PCM listing history.** GitHub records when a release was published, not when
PCM began serving it, and PCM serves only its newest *listed* version, skipping
every release in between. So the collector also reads the merge history of our
package file in `gitlab.com/kicad/addons/metadata` (a blobless `git clone` plus
the public GitLab API, no token) into
`pcm_listings.json`. That file holds one entry per upstream commit: the newest
version in the file at that commit, and the date its MR merged. This is
history, so each commit is fetched once and kept.

**How the downloads chart places counts in time.** From the first snapshot on,
the chart is measured: the difference between two snapshots of the counters,
spread over the hours between them. The collector records each snapshot's time
in `release_times.json`, because runs do not land a day apart. Scheduled runs
start anywhere from about 11:00 to 13:00 UTC, and a manual or release-triggered
run replaces the day's snapshot at any hour. When one whole interval was booked
to a single day, a manual run at 19:04 made one day read 30% high. The day the
last snapshot falls in is left out until it is over. Before the first snapshot,
the archive holds only each release's lifetime total,
so the chart spreads that total evenly over the release's *reign*. The reign
runs from when the release became the newest until its successor did. For the
PCM zip, both dates come from the listing history above. The chart used to
spread each total from publish to *today* instead. Every release then added a
layer to every later day, so flat interest drew a rising line. The snapshots
show why the reign is the right window: when PCM switched from v0.20.4 to
v0.22.1, v0.20.4 dropped from ~150 installs a day to ~3.

**PCM installs count only listed releases.** PCM cannot install a version its
catalogue does not list, so a zip downloaded from any other release is a
*direct* download. It comes from the release page, or from automation. The
chart draws these as a separate dashed line, and the PCM card and tables count
them apart. On 2026-09-27, v0.19.0 was never listed and had been superseded for
two months. It took 415 zip downloads in a day, and its Linux binary climbed
alongside while its other platforms did not move. Before the split, the PCM
line counted every one of those as an install. With no listing history
collected, every zip is counted as PCM and the page says so.

```bash
# Both stages (default): snapshot, then render
python3 py_tools/repo_metrics.py

# Re-render the page from the committed archive without calling the API
python3 py_tools/repo_metrics.py --only render
```

`--repo OWNER/NAME` defaults to the git remote, `--token` to the environment or
the `gh` CLI, and `--site-dir` (or `$KRT_METRICS_SITE`) to `docs/site`.
The traffic endpoints need a token with **push access**; releases are public
and need none. A failing endpoint is recorded in the archive's `meta.json` and
disclosed on the page, because a silently absent series looks exactly like a
quiet week.

## Clean Ignored Files (`clean_ignored.py`)

Lists every git-ignored file and directory in the checkout (routed outputs,
build artifacts, caches) with its size, and deletes them on request.

```bash
python3 py_tools/clean_ignored.py              # list only
python3 py_tools/clean_ignored.py --delete     # delete, after a confirmation prompt
python3 py_tools/clean_ignored.py --delete -y  # delete without asking
```

It always works from the repository root, wherever it is run from.

## kicad-cli Path (`kicad_cli_path.py`)

Prints the path of `kicad-cli` as the repo's own tools resolve it
(`kicad_oracle.find_kicad_cli`: `$KICAD_CLI`, then PATH and the packaged
locations such as the macOS app bundle, then versioned Windows installs). A
stock macOS KiCad keeps the binary off PATH, so a bare `kicad-cli` exits 127
there; use this instead in shell recipes:

```bash
KCLI=$(python3 py_tools/kicad_cli_path.py) && "$KCLI" pcb drc board.kicad_pcb --format json -o drc.json
```

stdout carries only the path. Exit 1, with the reason on stderr, means no
`kicad-cli` was found.

## PDF Pages (`pdf_text.py`)

Finds pages, prints page text, or renders a page of a datasheet PDF, through
whichever backend the machine has: poppler, pypdf, PyMuPDF, or macOS's own
PDFKit (no install needed on a Mac).

```bash
python3 py_tools/pdf_text.py ds.pdf --find "layout example" "typical application"
python3 py_tools/pdf_text.py ds.pdf --pages 31-33
python3 py_tools/pdf_text.py ds.pdf --render 41 --out fig41.png --dpi 200
```

`--find` prints `page N: <line>` for each matching line; `--render` writes a
PNG to open as an image. `--backend` forces one. Exit 2 is a bad argument or
an unreadable file, exit 3 that no backend could do it.

## Common Workflows

### Route and Verify

```bash
# Route the nets
python3 py_router/route.py input.kicad_pcb routed.kicad_pcb "Net-*" --ordering mps

# Check for DRC violations
python3 py_router/check_drc.py routed.kicad_pcb

# Verify connectivity (every net, routed or not)
python3 py_router/check_connected.py routed.kicad_pcb

# Or verify connectivity for a specific component
python3 py_router/check_connected.py routed.kicad_pcb --component U1
```

### BGA Differential Pair Flow

```bash
# 1. Generate fanout stubs
python3 py_router/bga_fanout.py board.kicad_pcb --component U2A --output fanout.kicad_pcb \
    --nets "*lvds*" --diff-pairs "*lvds*"

# 2. Route the differential pairs (route_diff.py pairs the P/N nets itself)
python3 py_router/route_diff.py fanout.kicad_pcb routed.kicad_pcb --nets "*lvds*" \
    --ordering inside_out

# 3. Verify results
python3 py_router/check_drc.py routed.kicad_pcb
python3 py_router/check_connected.py routed.kicad_pcb --nets "*lvds*"
```

### Debug Routing Issues

```bash
# List nets on problematic component
python3 py_router/list_nets.py board.kicad_pcb --component U2A --pads

# Route with debug lines enabled
python3 py_router/route.py input.kicad_pcb debug.kicad_pcb "Net-(*)" --debug-lines

# Open debug.kicad_pcb in KiCad, check User.3/4/5/6/8/9 layers
```
