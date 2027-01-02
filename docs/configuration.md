# Configuration Reference

The options of `route.py` and `route_diff.py`, and those every routing tool shares. `--help` prints
them too; this page says what they are for. To route a whole board you need none of them:
[`autoroute.py`](utilities.md#deterministic-plan-router-autoroutepy) chooses them from the board.

- What to route: [net selection](#net-selection) ·
  [ripping existing routes](#ripping-pre-existing-routes) · [forcing a re-route](#forcing-a-re-route)
- Sizes and rules: [geometry](#geometry-options) · [fab tier and escalation](#fab-tier-options) ·
  [the board's custom rules](#the-boards-custom-rules-kicad_dru) · [via span](#via-span) ·
  [DRC settings of the output](#post-route-drc-settings) · [power nets](#power-net-options)
- How it routes: [all nets planned together](#planning-the-nets-together) ·
  [algorithm](#algorithm-options) · [strategy](#routing-strategy-options) · [layer costs](#layer-costs) ·
  [proximity and keep-away](#proximity-penalty-options) ·
  [guide corridor](#guide-corridor-options-preferred-route) · [keep-out zones](#keepout-zone-options) ·
  [mask artwork](#solder-mask-artwork) · [edge connector fingers](#edge-connector-fingers) ·
  [sense branches](#kelvin-sense-branches-board-declared-no-option)
- Pairs and lengths: [differential pairs](#differential-pair-options-route_diffpy-only) ·
  [length matching](#length-matching-options) · [time matching](#time-matching-options)
- Output: [debug](#debug-options) · [files](#output-options-routepy)
- More: [`GridRouteConfig`](#gridrouteconfig-class) for use from Python ·
  [how to choose the main parameters](#parameter-guidelines) · [examples](#example-configurations)

## Command-Line Options

### Basic Usage

```bash
# Single-ended routing (all nets by default)
python3 py_router/route.py input.kicad_pcb [output.kicad_pcb] [OPTIONS]  # Default output: input_routed.kicad_pcb
python3 py_router/route.py input.kicad_pcb --overwrite [OPTIONS]         # Overwrite input file

# Differential pair routing (all nets by default)
python3 py_router/route_diff.py input.kicad_pcb [output.kicad_pcb] [OPTIONS]  # Default output: input_routed.kicad_pcb
python3 py_router/route_diff.py input.kicad_pcb --overwrite [OPTIONS]         # Overwrite input file
```

Use `route.py` for single-ended nets and `route_diff.py` for differential pairs. By default, all nets are routed. Use `--nets` to filter specific patterns. The output may also be named with `--output FILE`.

This page covers the options of `route.py` and `route_diff.py`, and the ones
every routing CLI shares (fab tier, escalation, DRC settings). The plane
CLIs' own options (`route_planes.py`, `repair_planes.py`) are in
[Power/Ground Planes](route-plane.md#command-line-options); the fanout CLIs' in
[`bga_fanout`](../py_router/bga_fanout/README.md) and
[`qfn_fanout`](../py_router/qfn_fanout/README.md).

`route.py` always writes the output file, even when nothing routes (no valid nets, or all already connected) — it writes an unchanged copy of the input in that case, so output→input pipelines don't break on a missing file. The exception is a step whose `--nets` holds a poured (zone) net: there "all already connected" is only the router's fill model, so the run carries on to the in-run plane finalize, which checks the pours against KiCad's exact fill and repairs them, and the end-of-run cleanup runs with it (#1112).

Pads with no pad number (paste/thermal-via artifacts KiCad doesn't netlist individually) are not used as routing targets; they remain copper obstacles.

### Net Selection

Net names support glob wildcards. Use `--nets` (or `-n`) to specify patterns:

```bash
# Exact net names
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net-(U2A-DATA_0)" "Net-(U2A-DATA_1)"

# Wildcard patterns
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net-(U2A-DATA_*)"

# Multiple patterns
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net-(*CLK*)" "Net-(*DATA*)"

# Route all nets on a component (auto-excludes GND/VCC/VDD/unconnected)
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --component U1

# Several components at once, with fnmatch globs. A BARE reference is exact,
# so U1 does not also select U10; write U1* if that is what you want.
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --component U3 U4 "J1*"
```

`--component` takes one or more references and errors out (naming the offender,
with a did-you-mean) if any of them matches no footprint — routing the remaining
subset after a typo would quietly do the wrong thing. Because it accepts several
values it consumes the tokens after it, so pass the output via `--output` or put
`--component` last.

A pattern prefixed with `!` excludes the nets it matches (`--nets "*" "!GND"`);
a list of exclusions only implies `*`. A pattern without a sheet path (`GND`,
`VCC*`) also matches the last path component of a hierarchical net (`/GND`),
so the plain spelling works on a sheet-qualified board -- except that a plain
name which IS a net's whole name selects that net alone: `ENABLE` never also
takes a sheet's `TEST/ENABLE`, and the run says
which namesakes it left out (name them to take them too). A `!`-name that is
itself a net on the board is that net (an active-low signal), and `\!` escapes
the `!`. A single-pad `unconnected-*` net is left out of a wildcard. A
multi-pad one on ONE footprint (a connector's shield or mounting tabs, a
reversible footprint's doubled pins) is an open net to `check_connected` and
`board_score` until it is routed, as KiCad counts it, so the wildcard routes it,
after every named net (#1405) -- unless the footprint declares those pads
jumpered. So is one that a pad of another part was given by hand (a hole beside
a spare pin). One whose pads of one number lie on SEVERAL footprints (separate
no-connect pins sharing an auto-name, as on a panel of copies) is neither routed
nor counted open; name it to route it.

**Placement blocks** (`route.py` only) route the nets of one block -- a
schematic sheet, a KiCad group, an IC and its decaps:

| Option | Default | Description |
|--------|---------|-------------|
| `--group BLOCK` | - | Route only the nets of this placement block (e.g. `decap:U3`, `sheet:558c3023`). Composes with net patterns (both given: the intersection) |
| `--group-by SOURCES` | `auto` | How blocks are derived: a comma list of `kicad`, `sheet`, `netprefix`, `decap`; `auto` = `kicad,sheet` |
| `--group-scope` | `touching` (`internal` with `--undo`) | `touching` = every net with a pad in the block, its interface included (what `--component` means); `internal` = nets whose every pad is inside the block |
| `--list-groups` | off | List the blocks `--group-by` derives, with their net counts, and exit |

**Preview and undo** (`route.py` only):

| Option | Default | Description |
|--------|---------|-------------|
| `--preview` | off | Route, report what WOULD change, and write no output file |
| `--preview-png FILE` | - | With `--preview`, also render the board with the proposed copper highlighted (needs Pillow) |
| `--undo` | off | Remove the scoped nets' routed copper (tracks and vias, never a pour) instead of routing them. Needs an explicit scope (`--group`, `--component` or net patterns; pass `'*'` to mean every net). KiCad-locked copper and `sense:` group copper are refused; pad/target swaps are not inverted |

### Ripping Pre-Existing Routes

| Option | Default | Description |
|--------|---------|-------------|
| `--rip-existing-nets` | off (small nets only) | Net name patterns of **pre-existing** routed nets that may be ripped up and re-routed when they block a net being routed |

Without the flag the router may still rip **small** pre-existing nets: an
unprotected, unlocked, non-zone net with at most 30 segments and 6 vias that is
not `!`-negated in `--nets`. Such a rip is custody-backed -- the victim is
rerouted in the same run, restored, or at least keeps its escape stub -- and the
in-run plane finalize's pad repair may rip a signal net blocking a tap
(`KICAD_RIP_PREEXISTING=0` / `KICAD_FINALIZE_RIP=0` switch these off; see
[Rip-Up and Reroute](rip-up-reroute.md)). `--rip-existing-nets PATTERN` extends
the authority to the matching pre-existing routed nets whatever their size, so
the router may tear them up and re-route them when they block a net it is trying
to route (for example on a board already routed by a previous run). Use `'*'` to
allow any non-plane net.

```bash
# Let the router rip and re-route any pre-existing DATA net that gets in the way
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "*CLK*" --rip-existing-nets "*DATA*"

# Allow ripping any pre-existing (non-plane) net
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "*" --rip-existing-nets "*"
```

### Forcing a Re-Route

| Option | Default | Description |
|--------|---------|-------------|
| `--force-reroute` | off | Rip and re-route **from scratch** every net selected by `--nets`, even if it is already fully connected |

`--rip-existing-nets` only rips nets that *block* another route, so an
already-connected net named in `--nets` is normally skipped ("already fully
connected") — there is no way to make the router replace a
connected-but-unwanted route (e.g. one that squeaked through a corridor you
want cleared). `--force-reroute` is that way: every selected net has its
copper stripped and is replanned from scratch. In the GUI it is the
**Force re-route selected nets** checkbox on the Route tab.

Safety rails:

- Requires an explicit net scope (`--nets`, positional patterns, or
  `--component`) — without one the run is rejected rather than silently
  ripping the whole board.
- Protected nets (length-matched groups, routed diff pairs — see
  [Length Matching](length-matching.md)) are skipped unless named **exactly**
  (a glob is not an override); KiCad-**locked** copper is never ripped.
- Plane (zone-owning) nets are skipped — use `route_planes.py` for those.
- If the re-route produces no copper at all, the net's original copper is
  restored, so a failed replan never trades a working route for nothing.
- The net re-routes at its original dominant track width unless this run
  specifies one (same width-preservation as ripped pre-existing nets).

```bash
# Replace the existing /CLK route with a fresh from-scratch plan
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "/CLK" --force-reroute
```

`route_diff.py --force-reroute` is the same for differential pairs: both
members of every selected pair are stripped and the pair is routed again AS a
coupled pair (`route.py` routes single-ended and would de-pair it). A pair is
re-routed together or not at all: if one member is protected or plane-owning
the other stays too. A routed pair is protected, so name both members exactly:

```bash
python3 py_router/route_diff.py in.kicad_pcb out.kicad_pcb --nets "/DQS_P" "/DQS_N" --force-reroute
```

### Geometry Options

| Option | Default | Description |
|--------|---------|-------------|
| `--track-width` | Default net-class track width (else 0.3) | Track width in mm. `route.py` ignores it when `--impedance` is given. `route_diff.py`: the pair's leg width, defaulting to the Default class's `diff_pair_width` (else 0.3); with `--impedance` it is the minimum width and the fallback when the board has no stackup, and a pair whose net class [states a width and gap of its own](differential-pairs.md#sizes-that-a-net-class-states) is laid at them where they fit. Omitted, `route.py` draws each net at its net class's track width. A net whose class names a KiCad 10 tuning profile keeps the profile's width on each layer either way (see [Tuning profiles](#tuning-profiles-1936)) |
| `--class-track-widths` | off | `route.py`: with an explicit `--track-width` (which then sizes the Default class only), every net of a non-Default net class still routes at its OWN class width (`.kicad_pro` class, `.kicad_dru` `track_width` rule), as it does when `--track-width` is omitted, through rip-up and reroute, with clearance priced at that width. A power net with a class width of its own routes at the wider of it and `--power-nets-widths`. No effect with `--impedance`. GUI: the Route tab's *Net-class widths with a set track width* box. `autoroute.py --board-rules` passes it |
| `--impedance` | - | Target single-ended impedance in ohms (calculates width per layer from stackup) |
| `--impedance-declare-only` | off | With `--impedance`: record the target ohms (a `declare_only` net_impedance record) and change nothing else -- the nets route as without `--impedance`, at their own widths, and `check_impedance.py` grades the shipped copper against the ohms. No later step recomputes widths from such a record. For a net class the project sized itself (#1630); the GUI's "declare only" box beside Impedance |
| `--coplanar-gap` | 0.0 (off) | Declare that the impedance-controlled traces run through a ground pour on their own layer, this far (mm, trace edge to pour edge) from it: outer layers then use the coplanar-waveguide-over-ground model, which gives a narrower trace for the same ohms. Requires `--impedance`. The pour does not exist yet, so pour with a matching `route_planes.py --zone-clearance` and verify with `check_impedance.py --coplanar-gap` (see [Impedance API](api-impedance.md)). `route.py` and `route_diff.py` (where it applies to every pair in the call) |
| `--coplanar-nets` | (every net) | `route.py` only: limit `--coplanar-gap` to the nets these patterns match; the rest stay microstrip |
| `--clearance` | board's Default net-class clearance (else 0.25) | Copper clearance of the **Default net class** for this run, in mm; nets in other classes route at their own class clearance (pairwise `max`, as KiCad's DRC does). **Omitted** → the board's own Default class from the sibling `.kicad_pro`. Given below the board's Default class, the DRC writeback lowers the output project's Default class to it (it never raises a class). Since #530 this no longer caps the other classes; use `--net-clearances FILE` for explicit per-net values |
| `--net-clearances FILE` | (auto-read) | Path to a UTF-8 JSON file mapping net name to that net's class clearance in mm. The file replaces the map auto-read from the sibling `.kicad_pro`'s non-Default classes. `route.py`, `route_diff.py`, `route_planes.py`. See [cross-class clearance](api-routing-config.md#cross-class-clearance-kicad-maxclassa-classb) |
| `--clearance-ceiling` | - | Cap the Default net class, and every class that asks no more than the board's ordinary nets, at this clearance for the run and clamp the output `.kicad_pro`'s classes down to it — the "stock net classes are aspirational" workflow that `--clearance` used to switch on implicitly (#439). **A class that asks MORE than the board's ordinary nets keeps its clearance**, in the route, in the pours and in the project: a high voltage, a power input, an antenna feed is a statement about its nets, not a wish (`fab_tiers.asks_more`). What the ordinary nets are asked is the Default class's own clearance, or what more than half of the nets to be routed are asked by their classes, where that is more; a class asks more than that from a tenth over it on. The value is noted in the project before a step lowers a class. The run names each such class; `python3 py_router/autoroute.py` routes a net that does not close at that distance without it at last, says which and how near, and leaves the class in the project, so that KiCad shows the places. **This is the flag for a chained run**: on a project an earlier step already lowered, the run stays at that lower floor instead of routing wider, which is what the recorded corpus chains and the routing skills use. GUI: the **Clearance ceiling** checkbox next to Min Clearance. A ceiling below the physical fab floor is pinned up to it with a WARNING, as `--clearance` is, so no class is lowered below that floor (#1691); a class the board itself declares below it stays as declared. A non-Default class the ceiling lowers by more than 2x is named with a WARNING on the console and in `JSON_SUMMARY.design_rules.ceiling_lowered_classes` (class, clearance, capped value, nets); a clearance that must hold belongs in a `.kicad_dru` rule, which the ceiling never lowers (#1561) |
| `--via-size` | Default net-class via (else 0.5) | Via outer diameter in mm. **Given** → every net's vias are this size. **Omitted** → each net's vias are drawn at its **own** net class / `.kicad_dru` `via_diameter` (#530 decision 4): the router carries one via-legality map per distinct via geometry on the board (`grid_router` 0.22.0+; an older binary routes every net at the Default class size and says so) |
| `--via-drill` | Default net-class drill (else 0.3) | Via drill diameter in mm; per-net exactly like `--via-size` |
| `--via-span TOP BOTTOM` | none (through vias) | `route.py`: lay vias that join only this run of neighbouring copper layers, and route on those layers only. See [Via span](#via-span) |
| `--via-span-type` | read off the span | The via type written for `--via-span`: `micro`, `blind` or `buried` |
| `--via-span-escape` | off | With `--via-span`: `route` first lays an escape (a via of the span beside each surface pad of the selected nets, and the short track to it), then routes; `only` lays the escapes and routes nothing |
| `--grid-step` | 0.1 | Grid resolution in mm |
| `--same-net-pad-clearance` | the project's recorded value, else -1 | Edge-to-edge clearance (mm) between every via the run places and same-net pads (#581). `> 0` keeps vias off same-net SMD pads and off the net's solder-paste openings (#962), i.e. no via-in-pad (one exception: `route_planes.py`'s thermal array under an exposed pad is exempt from that pad, never from its paste, #2063), and is recorded in the sibling `.kicad_pro` so later chain steps inherit it; `-1` allows via-in-pad. On every routing CLI (`route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py`), and on `autoroute.py`, which records it for every step it runs. A QFN or BGA fan-out can still set a via under a nearby part's paste and does not guarantee the gap |

**Impedance-controlled routing:** When `--impedance` is specified, track widths are automatically calculated per layer using IPC-2141 formulas based on the board stackup. Outer layers use microstrip formulas (typically wider tracks) and inner layers use stripline formulas (typically narrower tracks). Via clearance calculations account for the varying track widths per layer.

### Fab Tier Options

The **fab tier** is the JLCPCB manufacturing floor every routing step shrinks tracks,
vias and clearances *down toward* when it needs to. It is shared by every CLI
(`route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py`,
`bga_fanout.py`, `qfn_fanout.py`, `check_drc.py`, `fix_kicad_drc_settings.py`,
`list_nets.py`, `py_tools/check_reachability.py`) and the GUI (one selector on
the Route tab). The defaults (`auto`, `fab`) live in `routing_defaults.py`
(`FAB_TIER`, `ESCALATION`). Values are sourced from
[jlcpcb.com/capabilities](https://jlcpcb.com/capabilities).

| Option | Default | Description |
|--------|---------|-------------|
| `--fab-tier` | `auto` | `auto` (the standard floor, escalating to advanced when a fine-pitch fan-out, plane tap or last-resort via cannot fit; warned and counted), `standard` (no extra fab cost, **hard**) or `advanced` (tighter, "more costly", **hard**) |
| `--fab-overrides` | - | Path to a file overlaying the tier's floors (only the keys it lists) |
| `--escalation` | `fab` | How far below a **requested** size a failing net may be retried: `fab` (down to the fab tier floor, below the board's own minimums; completion first, every narrowing disclosed), `board` (the board's own rules are kept, and its project is left as it came: [below](#the-boards-own-rules---escalation-board)), `off` (never; the net fails and is reported -- except a wide power/impedance net's pad-entry neck of at most 2 mm of path, `routing_defaults.PAD_ENTRY_NECK_MM`) |
| `--strict-sizes` | off | Exit 3 when any feature was delivered below its requested size or a fab-tier escalation fired -- on every routing CLI that takes it (`route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py`); an exit code the run already had for its own reason wins. For a net with its own width -- `--power-nets`, an impedance width, a wider net class -- this means copper that SHIPS under width (one `design_rules` row per net), not every narrower routing attempt: a power net on `route.py` is measured over the whole net (#1033); an impedance- or class-width net, `repair_planes.py`'s `--power-nets` taps, and on `route_diff.py` every pair member -- one routed single-ended by the member fallback (a `pair member fallback copper shipped under width` row, #1679) and one routed coupled (a `coupled pair copper shipped under width` row in place of its per-attempt `terminal neck` and `pair partner neck` rows, graded against the layer's width with the connectors the pair router draws at the pair's track width counted as delivered, #1725), and one coupled narrowed to fit where its layer width found no coupled route (a `coupled pair narrowed to fit, both members` row, #1742) -- over the copper the run laid, so a fanout stub an earlier step drew at its own width is not counted. A row is a request not met, not a KiCad DRC flag: KiCad grades a track only against the board's minimum track width and `.kicad_dru` track_width rules, never a net class width |

The tier is a **floor ladder**:

- **`standard`** — the cheap floor (per layer count: 2-layer track/clearance 0.127/0.127,
  4+ layer 0.0889/0.10; via 0.45 / drill 0.20; via hole-to-hole 0.20). A **hard**
  floor since #857: the router never descends below it on its own (an explicit
  request below it is honoured, see *Floor enforcement* below).
- **`advanced`** — the JLC "more costly" floor (track/clearance 0.10/0.10 on 2-layer,
  0.0762/0.09 on 4+; via 0.25 / drill 0.15). A **hard** floor.
- **`auto`** — the default: `standard` first, **escalating to `advanced`** (one
  warning line per context, and a count in the run summary) when a fine-pitch fan-out,
  a plane tap or a last-resort via genuinely cannot fit at the standard floor. On a
  4+ layer board a 0.30 / 0.15 via is tried between the two. This completes the most
  nets, but a smaller via can make the board dearer to build, so every escalation is
  counted and named (#857). On a whole board the autorouter's last steps draw those vias
  larger again where there is room by then (`grow_vias.py`,
  [7a. of its steps](utilities.md#deterministic-plan-router-autoroutepy)). Pass `standard`
  or `advanced` for a hard floor that never escalates.

**Escalation policy** (`--escalation`, the same choice on the GUI's Route tab) is
orthogonal to the tier and bounds every place the engine narrows a track, shrinks a
via or tightens a clearance to complete a net: the per-net rescue, the terminal
escalation, the terminal graze neck, fine-pitch plane taps, plane region joins,
the KiCad oracle's plane links, via-in-pad clamps and last-resort vias. Under the default `fab`, a descent may go down to the fab tier
floor, below the board's Board Setup minimums and net classes (the writeback then
lowers the project's `rules.min_*` to match, as before); this is the
completion-first setting. No descent goes below a custom rule of the board's
`.kicad_dru` under any policy: a net that cannot complete above one is left
open, and the step names the rule (`JSON_SUMMARY.design_rules.held_open`). The
passes that neck a laid track or lay a short connector hold the same minimum,
on the layer the track is on (#2288): where a track at it does not clear its
neighbour, the clearance is what the run reports.

The distance from the board's edge is the last to give way. A neck of the board
narrower than twice `min_copper_edge_clearance` (0.5 mm in KiCad's stock project) and
a track has room for no track at all. So a net that no order of routing joins as far
from the edge as that, and some does nearer, is asked once more at the end of the run:
no nearer than the tier's floor (0.20) and as far off as such a way is found. It is the
way of that net alone, so it is written down as a rule of its own in the board's
`.kicad_dru`, for that net's tracks and vias:

```
(rule "kicad_routing_tools edge of Net-(AE1-A)"
	(condition "A.NetName == 'Net-(AE1-A)' && (A.Type == 'Track' || A.Type == 'Via')")
	(constraint edge_clearance (min 0.427mm)))
```

`min_copper_edge_clearance` stays as it came, and every other net and every pour with it,
in KiCad and in the steps after this one, which read the rule. A line of the run
(`Edge rule: ...`) and `JSON_SUMMARY.design_rules` (kind `board_edge`) say which net, how
near and where. A later step does not write the rule twice, and takes it out again when
the net's copper keeps the board's distance. A net that an `edge_clearance` rule of the
board's own binds is not asked nearer, nor is any with `--no-fix-drc-settings`.

Under `board` the board's own rules are kept, all of them, and its project is
left as it came ([below](#the-boards-own-rules---escalation-board)): a descent
stops at the board's own `rules.min_*` (Board Setup > Constraints), and no
clearance goes below a net's class.
The annular ring (`min_via_annular_width`) bounds the via rather than a key of
its own: a rung's diameter is raised to its drill plus that ring each side, as
the working via is sized (#1349), so no descended via rings below it (#1579;
on a board declaring ring 0.12, via 0.25 and hole 0.15 the 0.30/0.15 and
0.25/0.15 rungs both become 0.39/0.15). Where every rung is then larger than
the request, a via-in-pad that cannot fit its pad keeps the requested via.
A via a step sizes itself (no `--via-size` / `--via-drill`, or the GUI's via
override unticked) is raised under `board` to `min_through_hole_diameter`,
`min_via_diameter` and that ring round its drill (#1775; on a board declaring
ring 0.13, qfn_fanout's built-in 0.45/0.25 becomes 0.51/0.25). Under any other
policy it keeps its size; when the writeback is off (below), a via laid under a
Board Setup minimum is named after the step, as a WARNING line and the
`board_setup_vias` rows of `JSON_SUMMARY` (the fanouts' top level, `route.py` /
`route_diff.py`'s `design_rules`), because KiCad grades it against that minimum.
A `.kicad_dru` layer rule or a pad clearance override replaces the
base clearance where it applies, as KiCad does. Under
`off` nothing is narrowed and a net that cannot complete at the requested
geometry fails and is reported, with one bounded exception: a wide (power or
impedance) net may neck below its width for at most 2 mm of routed path
(`routing_defaults.PAD_ENTRY_NECK_MM`) at a pad entry -- the stretch a wide
rail cannot keep into a narrow pin: a whole edge that short, the last stretch
into the pin of a longer edge whose rest keeps the net's width (#1452), or one
via-to-pad tap. A longer neck fails the edge, and the failure names the
allowance and the edge's span rather than advising a smaller track. Under
`off` the DRC-settings writeback (#160) records what the run asked for (an
explicit `--clearance`, `--clearance-ceiling`, `--track-width` or via size)
and the copper it added, but never lowers a declared rule to an object the
input already held below it: an input pad drill under the hole floor, say,
is listed at the end of the run and KiCad's DRC reports it, instead of the
rule being lowered until the board grades clean. The router also routes to
the copper-to-edge and via-hole clearances KiCad grades the input at (the
declared rule, else KiCad's factory 0.5 mm / 0.25 mm), as it does whenever
`--no-fix-drc-settings` leaves the project unwritten. A power net's under-width copper is recorded like any other
narrowing (below), so `--strict-sizes` still sees it.

#### The board's own rules (`--escalation board`)

With `--escalation board` (the plugin's **Escalation** choice, `autoroute.py
--board-rules` for a whole board) a board comes back without an error it did not
have, as KiCad judges it by the project it came with (but for the three kinds below):

- **Of two values the stricter one holds.** Every size the run is given, or reads
  from the net class, is raised to what KiCad grades the board at, and the run says
  so: `--clearance 0.15 is below the 0.16 mm the board's own rules ask; routing at
  0.16`. For the clearance that is the net class or `min_clearance`, whichever is
  larger; for track, via, hole, ring, hole to hole and copper to edge it is Board
  Setup's `rules.min_*`. A rule the project leaves out counts at the value KiCad
  loads for it (KiCad 10: track 0.2, via 0.5 / drill 0.3, annular 0.1, hole-to-hole
  0.25, copper-to-hole 0.25, copper-to-edge 0.5; `fab_tiers.KICAD_FACTORY_RULES`,
  #1287), a board with no project at all of these; a declared 0 is KiCad's "no
  check".
- **A net that does not fit is narrowed no further than that**, and at no smaller
  clearance. If it still does not fit, it stays open and is named with the rule:
  `The board's own rules held (clearance 0.2 mm of net class Default, via 0.5 mm): no
  way found within them for 1 open net(s): /CLK_N`, `held_open` in
  `JSON_SUMMARY.design_rules`. (None was found: another order of the routes, or a part
  moved, may still have one.)
- **Copper keeps Board Setup's distance from holes** (`min_hole_clearance`), those of
  other nets' vias and plated pads included. KiCad measures it from the hole, so
  round a via with a narrow ring it asks more room than the clearance does. A
  `.kicad_dru` `hole_clearance` rule replaces it where it applies, as in KiCad.
  `--escalation off` keeps this distance too; in every other mode only the holes
  without copper have it.
- **Nothing is written down.** The output has the input's project, whatever
  `--no-fix-drc-settings` (the plugin's "Fix DRC settings after routing") says. Only
  the tools' own records are added to it.

Three kinds of error are still possible, none over a distance the route could have
kept. Copper in the solder-mask opening of another net's pad, where a net has no other
way ([a pad's opening](#solder-mask-artwork)): KiCad's `solder_mask_bridge`, which the
run names. The track to a pin whose pad lies on another net's pad, as the sense pins of
some shunts do: it has to cross that pad, which KiCad counts as a short or a clearance,
and the route step names it (`forced_contacts`). And the loose ends of a net that stayed
open (`track_dangling`, `via_dangling`), where the project makes errors of them.

It costs nets: a board whose net class is wider than its finest part allows does not
route whole by its own rules. When the class is a wish and not a rule, name what you
do accept: `--clearance-ceiling X` says that the net classes do not count, and beside
it `board` only bounds how far a net may be narrowed. A descent stops at the declared
`rules.min_*`; a minimum the board leaves unset falls back to the fab tier floor for
that key, except `min_clearance`, which falls back to the Default class (#1160); one
the run's own request is below is stale for the run, and said to be. The writeback
runs, and lowers the output's classes and minimums to what was routed; with
`--no-fix-drc-settings` it does not, and every descent stops at what KiCad grades the
input project at (#1262, #1287).
A `min_clearance` that the writeback of an earlier run lowered to a pad clearance
override or a `.kicad_dru` clearance rule is not read as the board's own minimum there:
the value it replaced is recorded in `kicad_routing_tools.pad_override_min_clearance`
and read instead while the rule still holds the capped value (#1369 / #2060).

**Disclosure.** Every descent is recorded and reported three ways: the
`JSON_SUMMARY` block `design_rules` (policy, tier, the board floors read, every
narrowing with net / kind / requested / delivered / site, the fab-tier escalation
count, and the `.kicad_dru` rules the tool could not honour), an `escalations`
count in `JSON_SUMMARY_MIN`, and one end-of-run line (`Design rules [--escalation
fab, --fab-tier auto]: 7 feature(s) on 3 net(s) delivered below the requested
size (smallest track width 0.1667 mm vs 0.2 mm requested)`). "Requested" is the
size the recorded copper was measured against -- the net's wider class / power /
input width, or an impedance width, not necessarily the run's `--track-width`; the
row in `design_rules.narrowed` names the net and the site.
`--strict-sizes` makes that line a non-zero exit. Every routing CLI
prints the line and honours the flag; the non-route CLIs add `design_rules` to their
`JSON_SUMMARY` only when the run narrowed something, and the GUI's diff, planes and
fanout tabs print the same line in their log.

| Floor (per layer count) | standard | advanced |
|---|---|---|
| via diameter / drill | 0.45 / 0.20 | 0.25 / 0.15 |
| track / clearance (2-layer) | 0.127 / 0.127 | 0.10 / 0.10 |
| track / clearance (4+ layer) | 0.0889 / 0.10 | 0.0762 / 0.09 |
| via hole-to-hole / pad hole-to-hole | 0.20 / 0.45 | 0.20 / 0.45 |
| copper to board edge | 0.20 | 0.20 |

**Override file** (`--fab-overrides`) — a plain, human-editable file overlaying the
selected tier. Only the floor values it lists change; the rest come from the base tier
(`standard` under `auto`). Supplying one **disables escalation** (the floor becomes
exactly *base tier + file*), since the file states your exact fab limits. One
`key = value` (or `key: value`, or `key value`) per line; `#` starts a comment; keys
are `track_width`, `clearance`, `via_diameter`, `via_drill`, `hole_to_hole`,
`pad_hole_to_hole`, `annular`, `board_edge`:

```
# my_fab.txt — JLC + a tighter drill I've confirmed
via_drill = 0.15
clearance = 0.09
```

A ready-to-copy, fully-commented template listing every key and the built-in tier
values lives at **[`fab_overrides.example.txt`](../fab_overrides.example.txt)** in the
repo root. (`track_width` / `clearance` are layer-dependent in the tier tables, but an
override sets one fixed value for every board — override them only if you want that.)

```bash
# The defaults (--fab-tier auto --escalation fab): the standard floor, escalating to
# the advanced via where a fan-out, plane tap or last-resort via cannot fit; descents
# may go below the board's own minimums, and every one is disclosed
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*"

# Keep the board's own rules, and leave its project as it is
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --escalation board

# A hard cheap floor, every net class capped at 0.127; descents stop at the board's own Board Setup minimums
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-tier standard --clearance-ceiling 0.127 --escalation board

# Opt the whole board into the tighter, more-costly floor
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-tier advanced

# Never narrow anything; fail the net instead, and make that a non-zero exit
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --escalation off --strict-sizes

# Declare your own fab capability
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net*" --fab-overrides my_fab.txt
```

**Floor enforcement.** An explicit `--track-width`, `--clearance`, `--via-size`,
`--via-drill` or `--hole-to-hole-clearance` is checked against the **physical** fab
floor (the standard tier with the `--fab-overrides` file overlaid when one is given,
else the advanced rung: 0.25/0.15 via, track/clearance 0.10/0.10 on 2-layer and
0.0762/0.09 on 4+) and **pinned** up to it with a warning when set below.
The selected tier and the board's own minimums bound what the router may descend to
on its own, never an explicit request: `--via-size 0.3` under the hard `standard` tier
is routed at 0.3 as asked (no automatic descent below it), exactly as a request below a
stock Board Setup minimum is. `--escalation board` is the exception: the board's own
rules are kept, and a request below one is raised to it. The GUI pins the Route tab's spin control the
same way. When the floor does pin one value of a via pair, the size grows to hold the
BOARD's `min_via_annular_width` (the drill pinned up from 0.1 to 0.15 on a 0.25 mm via
grows it to 0.30, not to a 0.05 mm ring the board grades short); a pair that needs no
pin is left exactly as asked. The pair may be explicit or the Default net class's (an
omitted `--via-size` / `--via-drill`, or an unchecked GUI override box, is read off the
class first), and both fronts draw it through one rule, `fab_tiers.resolve_via_pair`.
For an EXPLICIT pair -- both `--via-size` and `--via-drill`, or both GUI via override
boxes checked -- the ring held is `max(fab ring, min(declared ring, (size - drill) / 2))`:
a declared ring above the ring the pair itself asks for is stale for the run, as a request
below any other Board Setup minimum is (`--via-size 0.25 --via-drill 0.1` on a board
declaring 0.10 draws 0.30/0.15). A pair filled from the class, or one a step sizes itself,
holds the declared ring (0.35/0.15 there). With `--escalation board` every pair holds it.
Grade verification (`check_drc.py`)
grades sizes at the board's own minimums and rules (what KiCad grades) raised to the
same physical floor.

**Drill aspect ratio (#502).** On a board more than 10% thicker than the
thickness a fab floor's via drill is legal at (a fab holds a board's thickness to
+-10%, so the stock rungs move only past 1.76 mm) that drill is raised to
`thickness / ratio`, the ratio being the tier's own floor drill at
the 1.6 mm reference a fab quotes it for (standard 8:1 = 1.6 / 0.20, advanced
10.67:1 = 1.6 / 0.15), and the via grows to keep its ring: on a 2.0 mm board the
rungs are 0.50/0.25, 0.338/0.188 and 0.288/0.188. The thickness is
`BoardInfo.board_thickness`; up to 1.76 mm, or unknown, nothing moves. A declared
thickness past 3.2 mm, the thickest standard board, is taken for a stackup that was
never set (KiCad gives each dielectric a layer adds 1.51 mm, so a 4-layer board left
at its 2-layer stackup reads 4.67 mm): nothing is raised, and the run, `check_drc`
and the `Design rules [...]` line warn (`aspect_floor.not_applied`). It holds the
descents, the physical floor an explicit `--via-drill` is pinned to, and the drill
`check_drc` grades a through via at, and the `Design rules [...]` line and
`JSON_SUMMARY.design_rules.aspect_floor` state it. No flag or control.

### The Board's Custom Rules (.kicad_dru)

A board may carry rules of its own in a file beside it, `<board>.kicad_dru` (KiCad: Board Setup,
Custom Rules). Every routing step reads that file, as KiCad's own check does, and routes to what
it says. There is no option and no control for it: the file is the one place the rules are
written. The run prints which rules it read, and names each one it cannot obey
(`design_rules.unsupported_rules` in `JSON_SUMMARY`). A layer's own clearance is in
[the API page](api-routing-config.md#clearance-details-and-drc-margins) (`layer_clearances`); the kinds
of rule that need a word are below.

#### What a step says of them (#2291)

A step says once which of the rules it does not hold: a line `.kicad_dru rule 'x': NOT honoured (why)`
each, and after them the list `RULE GUARD`. With `KICAD_RULES_STRICT=1` in the environment, a step that
does not hold a rule KiCad could flag it for ends there, with exit code 1 and no board; in the plugin its
tab shows the refusal. This holds for each step of a session in the plugin as for each command. A step
speaks for all it does: an engine it calls (the fan-out by which a route run rescues a pad, a lap over the
finished board, a fan-out or a `route.py` that the bus step starts) neither reports nor refuses.

A routing step says it as it starts. The fan-outs say it as they end, of the copper they laid. They do not
name a rule that binds none of it: a track ban on a layer they laid no track on, a via rule where they laid
no via. What they hold differs from a route step, and between them:

| Rule | `bga_fanout.py` | `qfn_fanout.py`, stubs | `qfn_fanout.py`, lattice |
|------|-----------------|------------------------|--------------------------|
| Clearance on a layer | held on the layers it escapes on | held on its layer | held |
| Clearance between nets, by class, type or name | held | held | held |
| A `track_width` minimum for some nets, above the call's width | held: the part is spaced for it, each track drawn at its own net's, or those nets left to the route step where fewer get out so | the same | the same |
| Clearance off one part | not read | not read | held |
| Clearance or track width in a rule area or a courtyard | held in one the part stands in, not in one its escapes only cross | the same | the same, for the parts laid together |
| `edge_clearance` | one distance, the board's own minimum: a rule that asks more is named | held | one distance, as the BGA escapes |
| `hole_clearance` | held by the vias; a track that falls short is escaped again, wider | held by the vias | held, one distance for the parts laid together |
| No via for a net (`disallow via`, `via_count (max 0)`) | held | held | held |
| `hole_to_hole` | held, one distance for the board | the same | the same |
| `physical_hole_clearance` of a via and a pad (#2303) | held | held | held |
| Any other `disallow`, `via_count` | not read | not read | not read |

Whether the copper meets a rule is measured where it can be: the width of the tracks, the size and number of
the vias, the distance from a hole, from one part's pads and from copper on a layer the fan-out does not
escape on. A rule that is not read and that no piece happens to break is not named, but for `edge_clearance`
and `hole_to_hole`, which are named where they ask more than the distance kept, and the
[spacings no step reads](#hole-to-hole-and-physical-spacings-865). A ball or a pin that gets out
only at the fab floor is laid below a clearance or a width that a rule asks, and the line says how many are.
A run that keeps the board's own rules (`--escalation board` with no clearance ceiling, and `off`) lays none
inside a hole distance: such a ball or pin is left to the route step, which takes it from the pad.

#### Tuning profiles (#1936)

KiCad 10 lets a project store, for each layer, the track width that gives a target impedance there,
and for pairs the gap too (Board Setup, Tuning Profiles); a net class names the profile its nets
follow. To KiCad such a profile is a rule, and it stands between the net classes and the custom
rules. So it does here: nothing to pass and no control, on the command line and in the plugin.

- **A net** of such a class is drawn at the profile's width on each layer: 0.287 mm on the outer
  layers and 0.12 mm inside, say, for one impedance. The run counts them (`Tuning-profile widths: 3
  net(s) ...`).
- **A pair** is coupled at the profile's width and gap on each layer, its legs to the pads included,
  and each pair of a call at its own profile's (`Tuning-profile pair geometry: ...` names each
  geometry with its pairs). A differential profile sizes only nets that are in a pair, and only on a
  layer it stores both a width and a gap for.
- **What comes before it:** `--power-nets-widths` naming the net, the `--impedance` of the call, a
  stored impedance declaration, and a custom rule. **What comes after it:** `--track-width` and
  `--diff-pair-gap`, which size every other net of the call, then the net class. A layer the profile
  has no entry for takes what the net would have without it.
- **A custom rule outranks it only with a minimum and a maximum of its own.** Where a `track_width` or
  `diff_pair_gap` rule matches a net, KiCad grades whatever the rule leaves open at the profile's
  value, so a rule that gives a size alone would be drawn in violation. The profile's is drawn, and
  the run says so.
- **A width below** Board Setup's minimum or the fab floor is drawn at that. **A gap below the class
  clearance** is built at the clearance, but where KiCad takes the profile's gap for the clearance
  between P and N: on a board with a net class whose own pair gap is below its clearance, or with any
  custom clearance rule (measured on 10.0.0 to 10.0.9). Each is named.
- **What grades it.** KiCad reports a track or a gap off its profile only where the severity "Tuning
  profile track geometries" (Board Setup, Violation Severity) is not "ignore", which is what it is
  until somebody changes it, or where a custom rule of that kind matches the net too. There the
  profile binds like a custom rule in every step: no neck goes below it, and `check_drc.py` reports a
  track off it. Otherwise a net that does not fit may be narrowed, as one of any net class may, and
  the run says so. `check_impedance.py` lists what is off its profile in either case.
- **The bus step** lays the lanes of a bus at one width on every layer. It names the lanes whose class
  has a profile.

#### Keep-outs for some nets only

A KiCad rule area has no net dimension, so a
region only some nets may cross is a NAMED rule area plus a `.kicad_dru` rule
whose condition names it, e.g.
`(rule "corridor" (constraint disallow track via) (condition "A.intersectsArea('corridor') && A.NetName != 'GND'"))`.
Every routing step reads such rules from the board's own `.kicad_dru` (no flag,
no GUI control: as for the per-layer rules, the rules file is the single source
of truth) and keeps each net the rule binds out of the area while that net
routes; the nets it exempts route through. The bound nets are the rule's own
condition evaluated per net (net name, net class, item type, layer), separately
for tracks (`track`) and vias (`via`, `through_via`); a diff pair is bound when
either member is, and its members' copper, not just its centreline, is kept out.
`insideArea`, `intersectsArea` and `enclosedByArea` are read (the last as
`intersectsArea`, which keeps out more than KiCad requires). The console says
`.kicad_dru rule 'corridor': honoured as a net-filtered keep-out: N of M net(s)
kept out of 'corridor' (tracks, vias)`. A rule the tool cannot model completely
-- one with another constraint beside `disallow`, one that forbids an item
outside every named area (`!A.intersectsArea(...)`), one that combines areas
other than as a union (`a && b`), or one naming no area the board has -- stays
`NOT honoured` and is listed in `design_rules.unsupported_rules`; nothing of it
is applied. The plane step honours the same rules, standalone (`repair_planes.py`)
and as route.py's in-run finalize: its region joins and the KiCad oracle's welds
route with the plane net's regions blocked, a width upgrade or sub-grid via nudge
that would reach into one is refused (`check_drc.copper_keepout_gate`, which
also judges plain rule areas), and its pad taps refuse a site or trace inside
one. The route step's plan (below) honours them as
the search does: its routes and its supply pads' vias are found with the
regions that bind their net closed, and none is kept with copper inside one.
The run ends with an audit of the board it ships: bound-net
copper inside a region (from a path that does not stamp the region, such as a
post-route pass, or already in the input) is printed and reported as
`net_keepouts` in `JSON_SUMMARY` / `--json-out` and the GUI's results (`[]` =
clean; absent when the board has no such rule).

#### Clearance round one part

A `.kicad_dru` clearance rule that keeps a net
or class away from one part, e.g.
`(rule "phase_c_off_C12" (constraint clearance (min 3mm)) (condition "A.NetName == '/OUT_E_PHASE_C' && B.Reference == 'C12'"))`
or the same with KiCad's `B.memberOfFootprint('C12')` (#2071), is routed to by
every routing step (no flag, no GUI control). So is one that names the parts of a
schematic sheet, `A.memberOfSheet('/Mains/')` or `A.memberOfSheetOrChildren(...)`:
the way to keep everything 2 mm from the pads of one circuit. KiCad knows the sheet
of a part, not of a track, so such a rule holds a track off those pads whichever
circuit the track belongs to. Each pad of the part becomes a
net-filtered keep-out on the pad's copper layers: the pad's copper outline with
the rule's value as its clearance, so a bound net's track and via EDGES stay that
far from the pad's copper, as KiCad measures a clearance. Which nets, layers and
items (tracks, through vias) a pad binds comes from the resolver, either way
round and the last matching rule winning, so a later rule that relaxes the pair
is respected; a pad is kept out only where the rule is above the pair's class
clearance. The console says `.kicad_dru rule 'phase_c_off_C12': honoured as a
part keep-out: 1 net(s) kept 3 mm (copper edge to pad edge) from 2 pad(s) of C12`,
and the shipped-board audit above counts bound-net copper left inside a pad's
reach. A net whose own pad stands so near to pads the rule guards that no track
leaves it at the rule's distance stays open, and the step names the rule with the
pad: `rule 'mains' (clearance min 2 mm) held: 1 open net(s) with a pad that no track
leaves at that distance: SENSE (R7.2)`, a row `{rule, kind: "clearance", min, nets, pads}` of
`design_rules.held_open` in `JSON_SUMMARY`. `B.Reference` reads the pad's part, compared as a net name is
(case-insensitive, a `*` / `?` literal a wildcard), and is undefined on a track
or via (kicad-cli 10.0.6, `tests/oracle/constraint_agreement.py` `part_*` rows).
A part term under `!`, beside an `||`, or `B.Reference != 'X'` (every other part)
is not routed to and stays `NOT honoured`, as does a rule naming only a pad
number (`A.Pad_Number`); check_drc grades every rule that names a part. One that holds
between two pads alone (`A.Type == 'Pad' && B.Type == 'Pad' && ...`) asks nothing of a
step, for none lays a pad.

#### Clearance in a rule area

A `.kicad_dru` clearance rule whose condition
is one rule-area predicate or an OR of them, e.g.
`(rule "room" (constraint clearance (min 0.09mm)) (condition "A.insideArea('ROOM')"))`
or `"A.insideArea('SOC_ROOM') || A.insideArea('RAM_ROOM')"`
on named rule areas, is routed to (no flag, no GUI control;
`area_clearance.py`). KiCad binds a pair when either ITEM's copper meets the
area on the layer the pair is on (kicad-cli 10.0.6, probe boards): a track
partly in the area is bound along its whole length, a track that stops short
of it, round cap included, is not, and a via in an area drawn on F.Cu only is
bound against F.Cu copper only. The router reads it the same way:

- every keep-out is stamped twice and composed, the class values outside the
  areas and the rule's value inside (a track cell is inside on the layers the
  area is drawn on, a via cell where the area covers every copper layer), in
  the base obstacle map, the per-net keep-outs, the stamp functions, and the
  plane steps' via and connection maps (pour taps, the in-run plane
  finalize, plane repair), so rip-up and retry see the same picture;
- around an area whose rule is ABOVE the run's clearance (a tightened area),
  a ring keeps the larger of the two stamps, and laid copper that touches the
  area (a pad, an input track, a via) is held at the rule's value along its
  whole extent. The ring is as wide as the rule's value plus a track width
  and half the largest via or track, so copper that does not touch the area
  is also held at the rule's value that close to it -- a route that needs the
  class value there is refused;
- the run's tracks are SPLIT where they leave a tightened area, half the
  widest track plus 0.01 mm past its edge, so the piece outside is an item
  KiCad does not bind -- at the start and end of the cleanup pipeline and on
  the board the route step ships, copper unchanged, input copper left whole;
  no via of the run straddles a tightened area's edge;
- every post-route pass that prices a pair (graze prune, detour weld,
  octolinear re-bend, micro-shift, via nudge, smoothing, stub-gap snap,
  soft-joint bridges, width neck), the terminal check and the end-of-run pad
  audit price it at the area's value where the area binds either item.

The rule's value is raised to the fab floor every other rule channel uses
(`fab_tiers.rule_fab_floors`: the tier's floor, or `--fab-overrides`), so a
room routes as the same value in a layer or class rule would, and the run
says when it was. The run names the rule as routed to, and the DRC writeback
keeps `rules.min_clearance` at or below it. The rule is read in KiCad's
order, the last matching rule winning: in the room it replaces the class
values and every rule BEFORE it in the file, while a per-layer rule or a
class-, type- or net-scoped rule that comes AFTER it still binds its own
pairs there. Not routed to, and said so: a condition with more than
rule-area predicates (`A.insideArea('ROOM') && A.NetClass == 'HS'`) and
`enclosedByArea()`; a rule with another constraint beside its clearance and
track width (a `disallow`) is applied whole or not at all, by the reader of
that constraint. Inside a
tightened area KiCad grades a diff pair's P against its N at the area's
value (the custom rule outranks the pair's implicit gap rule), and a coupled
pair is laid at one gap, so a pair built below the area's value either keeps
out of the area at its own gap (the area does not lie on the span of its
pads: a net-filtered keep-out takes away only a detour through it) or, where
the area lies on that span, is built at the area's value for the run -- its
impedance changes, said per pair on the console and in
`JSON_SUMMARY.area_pair_gaps` (`how` `around` / `widened`, `built_gap`,
`routed`). The run still warns on a pair whose shipped gap is below the area.

#### Track width in a rule area

A `track_width` rule with the same kind of
condition gives the room a width, its `opt` value or else its `min`, raised
to what the fab can physically make:
`(rule "room" (constraint track_width (min 0.09mm)) (condition "A.insideArea('ROOM')"))`.
Where it is narrower than the run's track, the keep-outs in the room reserve
the narrower track, and a net routed no wider than the run's width may NECK
to the room's width there. Its track is split where it enters and leaves the
room grown by 1.5 grid steps (the split helpers the tightened-area split
uses), each piece whose copper meets the room is drawn at the room's width,
and then every grid step of it where the net's own width keeps the clearance
KiCad holds that copper to (the room's value where the room binds it or its
neighbour, the class value elsewhere, and the board's copper-to-hole floor
against holes) is put back to the net's width. So a controlled-width net is
narrow between the balls it squeezes past and not for its whole run through
the room. A net routed wider (a power width, an impedance width) keeps its
width; its search margin is computed against the room's reserve as well,
and since the router takes one margin per layer, that larger margin holds on
the whole of every layer the room is drawn on, not only inside the room.
Rules on one area are read together, so one room can set both a clearance
and a width; a room's width is not routed to when a later `track_width` rule
asks for a wider track.

#### A part's courtyard as a rule area

A clearance or `track_width` rule
whose condition is one courtyard predicate on A, or an OR of them --
`(rule "bga" (layer outer) (constraint track_width (min 0.1016mm)) (constraint clearance (min 0.1016mm)) (condition "A.insideCourtyard('U1')"))`,
the usual way a board states its fan-out sizes under one part -- is routed
to the same way: each courtyard the rule names is a region of the reader
above, on every copper layer the rule's `(layer ...)` clause leaves (KiCad
binds an item whose copper overlaps the courtyard whatever layer it is on).
`insideCourtyard()` / `intersectsCourtyard()` read both of the part's
courtyards, `insideFrontCourtyard()` the one on its own side,
`insideBackCourtyard()` the other. Everything said of a rule area holds:
the composed keep-outs, the ring and the track split of a tightened region,
the pair plan, the passes that price a pair, the neck to a narrower width.
The outlines are read from the board file's courtyard drawings. Courtyard
regions that read alike -- the same layers and values, and no other clearance
or `track_width` rule between their rules in the file, as with one "fan-out"
rule per part -- are composed as ONE region of all their outlines, so each
keep-out is stamped once for them rather than once per part.

A clearance rule may want BOTH items of a pair in the place, as a board writes
it for the gaps between one part's own pins:
`(condition "A.intersectsCourtyard('U*') && B.intersectsCourtyard('U*')")`.
Where it asks less than the run keeps, its value is routed to only so far
inside the courtyard that what stands outside keeps the run's own clearance
from it, half a via and that clearance from the edge; where it asks more, the
whole courtyard is held. A condition
with any other term, or a negated one, is not routed to and is reported.

#### A track width minimum above the run's width

Where a region's
`track_width` rule sets a `min` above a width the run draws -- the rule above
under a chain routing at 0.1 mm -- a track of the run is drawn AT that
minimum inside the region and at its own width outside: the region's
keep-outs reserve the wider track (out to the ring a tightened region
keeps), the track is split where it leaves the region's split zone, and
each piece inside is widened. The per-route width pass does it for a
single-ended route; the cleanup pipeline and the end-of-run pass do it for
whatever else the run laid (a tap, a rescue, a pair's connector), and the
smoothing pass checks a shortcut there at the width it will be drawn at.
That copper was laid with no wider track reserved, so a piece of it is
widened only where it keeps its clearance from every other net's copper at
the minimum, as KiCad grades it (a shortfall inside KiCad's DRC epsilon is
no reason to ship the piece narrow); one that would not stays at its width, as the console says. A track
already narrower than the width the run draws its net at was necked to keep
a clearance and stays as it is, as does locked and input copper. A minimum
that asks for just the run's own width binds no track of the run, and holds
where a later step would go narrower: the rungs of a rescue, of the last
escalation and of a fine-pitch tap take the regions of their own width, so a
gap is closed at the minimum inside the region or stays open. Every
track the run ships below a region's minimum (rule, net, layer, count) is
listed in JSON_SUMMARY `area_width_shortfalls`: KiCad grades each as a
track_width error. This
holds for a rule area's rule as for a courtyard's. A coupled pair is laid
at one width as at one gap, so a pair that has to pass such a region is
built at the minimum for the run (`area_pair_gaps` rows carry `width` /
`built_width`), and one that need not is kept out of it. A minimum is not
routed to when a later `track_width` rule caps a track below it.

#### What the fan-outs do with these rules

`bga_fanout.py` and `qfn_fanout.py` space an escape at one
clearance and draw it at one width, so they compose over a rule region as
over a layer rule, tighten-only: where the part's pads stand in a region on
an escape layer -- its own courtyard, under such a rule -- the escape (and a
BGA's plane drops) is spaced at the region's clearance where that is above
the run's and drawn at its `track_width` minimum, said per rule on the
console. The QFN lattice (`--method lattice`, and `auto` on a board with
inner layers) lays a part's lanes on every copper layer at one clearance and
one width too: it reads the regions the pads of the part and of the partners
it lays with it stand in, on any copper layer, and no rung of its ladder
draws a track below the minimum. A region that relaxes the clearance leaves a fan-out at the class
values (the wider side), unless it is a rule area holding the whole ball
field on every layer (above).

A neck is the board's own rule, so it is allowed under every
`--escalation` policy (`off` included) and is not a narrowing below a
request: the shipped-width reports (power widths, impedance and class widths,
pair widths) leave it out and `--strict-sizes` does not fail on it. Every
neck the run ships is said instead, on the console (`Rule-area necks: ...`)
and in `JSON_SUMMARY` / `--json-out` / the GUI's results as `area_necks`,
one row per net, room and layer with the width and the necked length. A
track a room's `track_width` rule binds -- by KiCad's reading, its copper
meets the room -- is graded at the rule and not at Board Setup's
`min_track_width` (kicad-cli 10.0.6), so the DRC writeback leaves that
minimum alone on both fronts and `check_complete.py --authored-from` grades
such a track at the rule; a room rule that cannot be read is an ERROR on the
console, and the writeback then measures no track rather than lowering the
minimum to a width it could not judge.

#### Track bans

A `disallow track` rule scoped without a rule area -- the usual
way to keep a class on some layers, e.g.
`(rule "hs_layers" (constraint disallow track) (condition "A.NetClass == 'HS' && A.Layer != 'F.Cu'"))`
or the same with a `(layer B.Cu)` clause -- is honoured by route.py and
route_diff.py the same way (no flag): each net it binds (its condition
evaluated per net and copper layer) routes with those layers FORBIDDEN, so it
lays no track there while through vias may still span them, which is what
KiCad grades (`items_not_allowed` per track, never per via). The console says
`.kicad_dru rule 'hs_layers': honoured as forbidden layers: N of M net(s) route
no track on B.Cu`, stub layer switches refuse those layers for those nets, and
the shipped-board audit above counts any bound-net track left on one. A net
that cannot reach its pads within its allowed layers fails, as it would by
hand. A fan-out keeps off no track ban: it names the rule where it laid a track
the rule forbids. A token that names neither a track nor a via (`pad`, `zone`,
`hole`, ...) is listed NOT honoured in `design_rules.unsupported_rules`.
check_drc grades every track and via token (`items-not-allowed`).

#### Nets without vias (#865)

A net a rule allows no via is routed without one, by every step and with no
flag: `(constraint disallow via)`, `through_via`, or `(constraint via_count (max 0))`,
scoped by a net's name or class (`(condition "A.NetClass == 'XTAL'")`) or by
nothing, and whatever a `(layer ...)` clause says, since a through via stands on
every layer. The router's searches, the plan of all nets, stub layer switches,
taps to a pour, stitching, thermal and ground return vias, KiCad's own welds and
the fan-outs lay none on it. It still changes layers at a drilled pad of its
own and at a via the board came with. A `micro_via`, `blind_via` or `buried_via`
ban binds the vias of a step that lays them ([Via span](#via-span)) and asks
nothing of any other.

The step says `.kicad_dru rule 'xtal': honoured: 2 of 83 net(s) get no via`. A
net that cannot be joined so stays open, and the step names the rule for it:
`.kicad_dru rule 'xtal' held: 1 open net(s) may have no via: ...`, a row
`{rule, kind: "disallow via", nets}` of `design_rules.held_open` in `JSON_SUMMARY`.
`autoroute.py` does not route the board again for a net that no order of routing joins
under its rules, one with pads on two layers and no drilled pad between them: it names the
pads and the rule (`no_way`).
In a fan-out a ball or a pin of such a net gets out on its own layer or stays
bare. The bus step lays no lane for one: a lane goes down at both its ends, so the net is the
route step's. The step names the rule where it binds a rail, whose balls it takes down
by vias.

#### Via sizes (#1676)

A step given no explicit via (`--via-size` omitted, the
GUI's Via Size override unticked) starts from a via that meets the
`via_diameter`, `hole_size` and `annular_width` rules binding it: the drill is
raised to the hole minimum, and the diameter to the diameter minimum and to the
drill plus the ring each side. Which vias a rule binds is its condition, read as
KiCad reads it, and a kind the project's `rule_severities` ignore raises nothing.
The working via `list_nets.py --design-rules` and `autoroute.py` hand a step is
sized the same way, and a rule's minimum replaces the Board Setup minimum of its
kind there, as it does in KiCad. An explicit via is drawn as asked.

Descents read the same rules. No rung of the ladder is below them, under any
policy: a net that no via meeting them connects is left open, and the step
names the rule. The fanouts, plane taps and rescue paths walk the same ladder. A via-in-pad the clamp shrinks to fit its pad is
held to the same rules (#1727): where a via of the pad's size can meet them, it
takes the drill that leaves the rule's ring and meets the hole minimum, rather
than keeping the requested drill round the rung's own ring. Where none can (the
pad is under the diameter minimum, or too small for the ring round the hole
minimum) every via there breaks a rule, and the clamp sizes it as before.

#### The copper-to-hole ring (#1914)

KiCad grades other-net copper against a
via's drill at the board's hole clearance, so a via whose ring is narrower than
`hole clearance - clearance` lets copper kept at the clearance off its copper
sit too close to its hole (a 0.45/0.2 via rings 0.125; at 0.1 clearance that
copper is 0.225 from the hole, under KiCad's 0.25). Under `--escalation fab`
every descent ladder therefore tries each tier rung raised to hold that ring
just before the rung itself, so the ring is preferred within a tier and never
forces a step to a smaller (costlier) tier: completion first, and each via
that ships smaller than its net asked and below the ring is a `hole_clearance`
row in `JSON_SUMMARY.design_rules` and the `Design rules` line. Under
`--escalation board` the ring is one of the board's own rules, like its via
and drill minimums (#2018): every ladder rung and every layer-swap shrink
holds it, and a via no ring-holding size fits is not placed. The hole clearance is
the board's declared `min_hole_clearance` (the live board's, on the GUI), raised
to the chain's `fab_floor_origin`, else KiCad's factory 0.25; a declared 0 asks
for no ring. A step's DRC writeback lowers `min_hole_clearance` to what it
routed (on a board that declared nothing, it writes the rule at the
clearance), so when it leaves the rule below the hole clearance the ladder
preferred it records both (`kicad_routing_tools.via_ring_hole_clearance`:
`{rule, hole_clearance}`, both fronts), and while the rule still holds that
value every later step's ladder prefers the same ring. A rule set to any other
value -- a Board Setup edit between steps -- is read as declared. The record
is the ladder's alone: KiCad, `check_drc` and the router's NPTH keep-outs grade
and hold the rule the project declares.

Every such rule is graded when route.py or route_diff.py ends, over the vias the
step laid: `.kicad_dru rule 'rf ring' (annular_width min 0.07 mm): this step's 7
via(s) it binds meet it (smallest ring 0.075 mm)`, or `... 7 BELOW it`, and
likewise for `via_diameter` and `hole_size`. `design_rules.annular_rules` in
`JSON_SUMMARY` carries each ring rule's `min`, `vias`, `below` and
`smallest_ring` (#1649), and `design_rules.via_rules` each size rule's `kind`,
`min`, `vias`, `below` and `smallest`. A via counts for the rule that sets its
minimum (the last matching rule, as KiCad resolves it). The step's tracks below
the minimum of the `track_width` rule that binds them are named too, on the
console and in `design_rules.width_rules` (`rule`, `net`, `layer`, `min`,
`narrowest`, `tracks`, `length_mm`): copper the board came with that the step
moved or cut keeps the width it had. An `annular_width` rule
is also listed NOT honoured at the start of every routing step that reads the rules,
whatever the vias are (#1490), since an explicit via and a descent need not hold
it. A fan-out, which speaks when its vias are laid, lists it only where some of
them fall short. `list_nets.py --design-rules` lists the rules that set a minimum below the
Board Setup one, with the condition each binds, and then the nets each via-size
rule binds (#1805): the nets its condition names, its `(layer ...)` clause read
as below (a clause that binds no via names no net). A rule scoped by a courtyard term (`A.insideCourtyard('U1')`)
is listed "bound by POSITION": KiCad applies it to a via whose disc overlaps that
part's courtyard and to no other via of the same net, so its nets are an upper
bound (the nets with a pad on the part). `check_drc.py` grades a via under such a
rule by where it stands, as kicad-cli 10.0.6 does: `insideCourtyard()` and
`intersectsCourtyard()` read either of the part's courtyards,
`insideFrontCourtyard()` the one on the part's own side and
`insideBackCourtyard()` the other. It grades a `track_width` or `clearance` rule
of that kind by position too (#1832): a track by its capsule (partly inside
binds; one only touching the courtyard's edge does not; its own layer does not
matter), a pad by its copper (one straddling the edge binds), and a clearance
pair under the last matching rule in file order, its condition tried both ways,
so `A.insideCourtyard('U1')` binds a pair one of whose items is inside -- each
measured on kicad-cli 10.0.6. Such a rule is then not NOT GRADED. A rule whose
condition is not read otherwise, or whose courtyard terms do not confine it to
the part (`!A.insideCourtyard('U1')` binds a via outside that part,
`A.insideCourtyard('U1') || A.NetName == 'X'` X's via anywhere), is listed as one
that MAY relax, with the nets its other terms do not rule out. A clearance or
`track_width` rule whose condition is courtyard predicates on A alone is routed
to by position (see "A part's courtyard as a rule area" above); no routing step
applies a courtyard-scoped rule of another kind (a via size, a ring) or with
another term: the router routes that copper at the class value. The end-of-step
via grades (the per-rule lines above and
`board_setup_vias`) and the DRC writeback do read such a rule by position, as
check_drc does (#1972). A via inside the courtyard is graded at the rule and is
not named under the Board Setup minimum. The writeback lowers
`min_via_annular_width`, `min_via_diameter` and `min_through_hole_diameter` only
to vias that no `.kicad_dru` rule sizes, because KiCad grades a via that a rule
sizes at the rule (kicad-cli 10.0.6). This holds on both fronts.

#### A via rule's `(layer ...)` clause (#1805)

Every reader of a via's size
reads it as kicad-cli does for a via, of any type (through, blind, buried,
micro): `check_drc.py`, the routing steps' via floors (`design_rules.via_floors`,
the per-net via size, the escalation rungs), the end-of-step via grades and
`list_nets.py --design-rules`. An `annular_width` rule's clause is tested
against F.Cu whatever layers the via spans: `(layer "F.Cu")` and `(layer outer)`
bind the vias the condition names, `(layer "B.Cu")`, an inner layer and
`(layer inner)` bind none. A `hole_size` rule's clause is not tested: the rule
binds under any. A `via_diameter` rule's clause is tested as an `annular_width`
one's from kicad-cli 10.0.7, and not at all on 10.0.6 (measured on 10.0.6 and
10.0.7 only). The graders (`check_drc.py`, `list_nets.py`) follow the
installed kicad-cli (the newest reading without one), as the length measure
does. The routing steps do not, since copper may not depend on the machine
(`DesignRules.resolve_for_copper`): they take the strictest of the two
readings, so a via they size passes on either release -- a tightening rule
binds where either release binds it, a relaxing one only where both do.

#### Via count (#1707)

A `(constraint via_count (min N) (max M))` rule, but for a maximum of 0
([Nets without vias](#nets-without-vias-865)), is
not honoured by any routing step: a net is routed with the vias it needs
(completion first), so every routing step that reads the rules lists it NOT honoured on
the console, and route.py in `design_rules.unsupported_rules`; a fan-out lists it
where a net has more vias than it allows with those the fan-out laid. `check_drc.py`
grades it (`via-count-out-of-range`, KiCad's `too_many_vias`), and board_score
counts it in `drc`.

#### Hole-to-hole and physical spacings (#865)

A step keeps the holes of its vias one distance from every other hole:
`--hole-to-hole-clearance`, else the board's own `min_hole_to_hole`, raised to
the most a `(constraint hole_to_hole ...)` rule asks of any via, whatever its net
and wherever it stands. (Of a rule of 0.5 mm between two nets and one of 0.45 to
a drilled pad, 0.5 for all.) Every step that lays a via does so, the fan-outs and
the bus step included, with no flag and no control. Two vias of one net stand
nearer where the rules say so: along one net's own route, and where two of its
vias would be made one. The board's project keeps its own minimum. The last rule
that binds a pair decides, and KiCad reads no `(layer ...)` clause of these.

A rule that names a net, a class, a part or an area asks it of some vias alone.
Where that is more than the distance kept, it is named NOT honoured with that
distance, and `check_drc.py` grades it; to hold it, pass its value as
`--hole-to-hole-clearance`. A `physical_clearance` rule that can bind a track
or a via of the board is named too: no step keeps copper off by it, and
`check_drc.py` does not grade it. What a `physical_hole_clearance` rule asks of a
via and a pad is held (next section).

A rule of severity `ignore`, by which KiCad reports nothing, is listed as not
read and does not count for `KICAD_RULES_STRICT=1`: a rule or a class it was
written to waive is still held.

#### No via in or beside a pad (#2303)

A `physical_hole_clearance` rule keeps a hole its distance from the outline of
anything on a layer it passes, **whatever the nets**: from its own net's copper
too, and a hole in a pad is 0 mm from it. So this rule allows no via in an SMD
pad, nor with its hole nearer than 0.35 mm to one, but in a thermal pad:

```
(rule "no via in an SMD pad"
  (condition "A.Type == 'Via' && B.Type == 'Pad' && B.Pad_Type == 'SMD' && B.Fabrication_Property != 'Heatsink pad'")
  (constraint physical_hole_clearance (min 0.35mm)))
```

The steps that lay a via hold it for each pad it binds, with no flag and no
control: the route steps and the plan of their nets, the vias of the supply pads,
the ground and stitching vias, the patches behind a converter's coil, and the
fan-outs. An array whose own pads it binds is led out with its vias between the
balls (`--escape-method dogbone`). The step that moves capacitors off the vias
moves them off those of their own net as well. A net with no way out but a via in
its pad stays open, and the step names the rule: a row `{rule, kind:
"physical_hole_clearance", min, nets}` of `design_rules.held_open` in
`JSON_SUMMARY`. The bus step does not hold such a rule and says so. What a rule
asks of a via and a track, or of two vias, no step holds; it is named NOT honoured.
`check_drc.py` grades all of it as KiCad does (`physical-hole`), but for
silkscreen, text and the board's edge.

`A.Fabrication_Property` reads a pad's fabrication property by KiCad's name:
`BGA pad`, `Fiducial, global to board`, `Fiducial, local to footprint`,
`Test point pad`, `Heatsink pad`, `Castellated pad`, `Mechanical pad`,
`Press-fit pad`, and `None` where the pad has none. A track or a via has no such
property: a term on it is false there, `==` and `!=` alike.

KiCad asks a pad that is only solder paste as it asks any SMD pad. Where a
thermal pad's paste is drawn as windows of their own, a via beneath a window
breaks the rule above though the thermal pad is excepted: give the windows the
property `Heatsink pad` as well.

#### Edge clearance (#1678)

A `.kicad_dru` `edge_clearance` rule holds the
tracks and vias of every routing step but two fan-outs (below), on both fronts,
with no flag or control, and `check_drc.py` grades them at it. It replaces `--board-edge-clearance` and the
Board Setup minimum for what it binds, tightening or relaxing, and only the fab
floor pins it up on what is routed; check_drc grades KiCad's value. It is read as
kicad-cli 10.0.6 reads it:

- A `(layer ...)` clause scopes a zone's gap (#1643) and nothing else: `(layer
  inner)` also binds an F.Cu track, an F.Cu pad and a through via.
- The condition is read for the item: `A.Type`, `A.NetName`, `A.NetClass`,
  `A.Layer` (a track's own layer; a via has none) and `A.existsOnLayer`. KiCad
  tries it both ways with the Edge.Cuts shape as the other item, so `A.Type !=
  'Via'` binds a via too.
- A condition the tools cannot decide for a track or via (a courtyard or area
  term) is a range: a step holds the larger value, and check_drc fails copper only
  short of the smaller, publishing what lies between as `edge-rule-undecided`.

The board's shared edge band is each kind's lowest floor over the nets, and a net
above it gets the rest while it routes. A step or pass that keeps one number (a
plane tap, a meander, the oracle, the stubs of `qfn_fanout.py`) holds the strictest floor of any
net, so it cannot break a rule, and can hold a net further from the edge than its
own rule asks. The escapes of `bga_fanout.py` and of the lattice of `qfn_fanout.py`
keep one distance too, but the board's own minimum (the copper clearance where it
declares none, the fab floor at least), and read no such rule: one that asks more of
what they laid is named NOT honoured, with the distance they keep. The start of
the step prints `.kicad_dru rule 'x': edge_clearance min 1 mm: the tracks and vias
it binds are held to 1 mm from Edge.Cuts`, and its end grades the step's copper:
`... this step's 256 track(s), 36 via(s) it binds: 1 closer to Edge.Cuts`, with
`design_rules.edge_rules` in `JSON_SUMMARY` (`min`, `tracks`, `vias`, `closer`,
`closest`). A track may stay inside the rule only where it lands on a pad that is
itself inside it (check_drc accepts it as `edge-exempt-pad`; KiCad flags both). The
rule stays in the rule file: the output project's `min_copper_edge_clearance`
is what it was. (Where that asks for less than a fab mills at, or says nothing, a rule of
the tool's own stands before yours: "The board's edge" under
[the DRC settings fixer](utilities.md#drc-settings-fixer-fix_kicad_drc_settingspy).)

#### Lines on the Margin layer

KiCad holds copper off what is drawn on the Margin layer as it does off the edge, by the project's
`min_copper_edge_clearance`, the line's stroke counted. So does every routing step, and
`check_drc.py` names a track or a via that lies nearer. No via stands on such a line, and no
track crosses it but one of a net with a pad behind it. No net is left open for one. A project that asks
for 0 there, or has KiCad's edge check turned off, keeps nothing free.

#### Hole clearance (#1853)

A `.kicad_dru` `hole_clearance` rule holds the
route step's copper off the HOLES of other nets, on both fronts, with no flag or
control, and `check_drc.py` grades the same pairs (`hole_rule_grade`). KiCad
measures it from the hole's wall, so it binds wherever it is wider than the ring or
pad around the hole plus the copper clearance:

- a routed track is kept the rule's distance from the hole of another net's via,
  plated pad and unplated pad, on each layer the rule names;
- a via the step adds keeps its own hole that far from other nets' tracks, vias
  and pads, and its copper that far from their holes;
- the joins between the pieces of a pour, the repair step's and those KiCad's own
  fill asks for at the end of a step, are laid on a map of their own that holds the
  same three (`plane_region_connector.build_base_obstacles`): two pieces no join
  reaches within the rule stay apart, and the net is named open. The last bit of a wide
  track at its pad, which is measured again exactly where the map refuses it, keeps
  its width by the same rule;
- a via placed off the obstacle map (the rescue's pad escape, a layer-swap or
  stub-switch via) is refused by `check_drc.hole_rule_refusal`, which runs the
  grader over the board near it;
- the post-route passes that move copper (smoothing, the graze prune and re-bend,
  the micro-shift, the via nudge) measure a track or a via against another net's
  via, and against the hole of another net's pad, with the rule folded in
  (`single_ended_routing._hole_via_excess`, `_seg_pad_hole_rule_dist`), so they
  cannot move copper back inside the distance the router held.

Every rung of the terminal escalation holds the rule (`net_rescue._escalation_ladder`),
as every policy holds a custom rule: a net no rung joins within it ships open.

The value is the last rule in the file whose condition and `(layer ...)` clause
match the pair, read either way round, as KiCad decides it, for the copper as it
is (a track, a new via, a pad); a hole's own net is exempt. One obstacle map serves
every net a step routes, so a hole is held at the largest value the rules give any
other net against it -- of the hole's own side, where an isolation barrier parts the
board: a rule that keeps the mains' nets 5 mm from everything else would close 5 mm
round every hole to every net. The two sides keep apart as their tracks do
(`net_keepouts.derive_other_sides`), and the step names what stands nearer than the
rule. A rule of severity `ignore` binds nothing, and a rule whose
condition the tools do not read binds nothing either -- the rules before it still
do -- and is named `NOT honoured` and left to the grade. A condition that names
nets one by one costs build time: each named net is read on its own (a rule ORing
200 net names added about half a minute to a 250-net board's map). The step
prints `.kicad_dru rule 'x': hole_clearance min 0.254 mm: routed tracks and vias
are kept that far from the holes of other nets' vias and pads`.

Board Setup's own `min_hole_clearance` is held the same way where the run keeps the
board's rules (`--escalation board` with no clearance ceiling, and `off`): it is the
lowest of these rules, so any rule of the file replaces it where that one binds, and
the lines name it `Board Setup's copper-to-hole distance`.

A `hole_clearance` rule whose only unread terms are rule-area predicates
(`A.insideArea('ROOM')`, `intersectsArea`, `enclosedByArea`, on either item,
with any of the terms above) binds by where each item stands, as kicad-cli
10.0.8 grades it: an item is in an area where its copper overlaps the area on
the layer the pair is asked on (a through via pair is asked on every layer the
two share), `enclosedByArea` wants the whole item inside, and the last matching
rule still wins. `check_drc.py` grades it so (`Area-scoped hole-clearance
rules`), and the generators' gate (`HoleRuleGate`: the fan-outs, GND vias, plane
taps) and the route step read the same answer. The route step measures each
hole of the board against the areas; the copper it lays has no position when
the map is built, so where the condition turns on that copper being in an area
-- one drawn on the layer, within the rule's reach of the hole -- the hole is
held at the larger of the rule's value and what the earlier rules give
(tighten-safe). A track that passes such a hole outside the area and enters it
further along is not held by the map; the step's own grade names any such row.
A rule naming an area the board does not draw stays `NOT GRADED` and `NOT
honoured`.

The generators that test a via site by their own means ask the same grader:
`bga_fanout.py` (dogbone and under-pad), `qfn_fanout.py`, `route_planes.py
--add-gnd-vias` and the plane taps each refuse a site through
`check_drc.HoleRuleGate` (the board's copper and holes indexed once, with the
lists the generator lays copper into watched, so a site is graded against its
own vias and tracks too) or `hole_rule_refusal`, reading the rules a step's
`config.rules` holds (`check_drc.board_design_rules` for an engine with no
config). Once the BGA and QFN engines are done, every track and via the call laid
is graded with the grader, against the board and each other
(`fanout_hole_rule`). Completion first, disclosed: the BGA escape escapes each
ball that falls short again at the copper clearance that holds the rule at its
via's ring, and a ball that rung leaves bare keeps its first escape, below the
rule, as the last rung; the QFN fan-out keeps its escapes. What the copper still
breaks is named per rule on the console and in `JSON_SUMMARY.design_rules.hole_rules`
(the fanout tab lists it too) -- the key `design_rules.disclose_step_rules` gives a
route step's own copper.

An unplated hole with no copper round it (a connector's locating peg, a screw's hole: its
land no wider than its drill) is held by the hole clearance alone, as KiCad grades it. The
clearance of a net class, and a `clearance` rule such as `B.NetClass != 'HV'`, do not reach
it (#2304). A land wider than the drill is copper, and they do.

#### A rule file KiCad refuses

One thing KiCad cannot load in a `.kicad_dru` makes
it enforce NONE of the file's rules, with exit 0 and nothing printed (measured on
kicad-cli 10.0.6). A condition does it with a function or property KiCad does not
know (`A.onLayer('F.Cu')`, `A.Foo`), a plain number against anything but a number
(`A.NetName == 1`, `A.Pad_Number < 2`, `A.Width > 1`), a call short of an argument
(`A.hasNetclass()`), or a syntax error (`A.Type = 'Via'`, an unbalanced
parenthesis); so does an unknown constraint, severity or clause, a length with no
unit (`(min 1)`), a copper layer KiCad has no such name for (`Foo.Cu`), and a file
with no `(version ...)` line. Each step that reads the rules, and check_drc, says so
first, naming the rule: `.kicad_dru: KiCad ENFORCES NO RULE OF THIS FILE: rule 'x':
...`, and `kicad_refuses_file` (rule, reason) is in `JSON_SUMMARY.design_rules` and
in check_drc's `--json`. The tools still read the file's other rules, so such a board
is routed and graded by rules KiCad's DRC is not applying until the file is fixed.

That list is a hand-written model of KiCad's grammar, and KiCad drops more forms
than it names (#1852: a constraint kind twice in one rule, two `(layer ...)`
clauses, `(layer "f.cu")`, a length or skew with no unit, `zone_connection
thermal`, `(version 1)` not first, ... -- 31 measured on kicad-cli 10.0.6). So
when kicad-cli is installed, **KiCad is asked** (`py_router/dru_load.py`): one
`kicad-cli pcb drc` of a stub board -- one footprint and the board's own layer
table, user names included, so a layer named either way resolves as on the board --
with the rules file plus one probe rule, an `assertion` at warning severity the
footprint fails. "Loaded" means a row names the probe. KiCad's answer then decides,
and the model only says WHY: a file KiCad drops for a cause the model names keeps
the model's reason, one it drops for a cause the model does not know reads `KiCad
refuses this file: kicad-cli <version> enforced no rule of it on a stub board ...`,
and a file KiCad loads has no finding even where the model would name one. The line
then reads `.kicad_dru: KiCad ENFORCES NO RULE OF THIS FILE (kicad-cli <version>
does not load it): ...` and each `kicad_refuses_file` row carries `kicad_version`.
Without kicad-cli the model's answer stands, as before.

The stub costs one kicad-cli start (about 1.5 s) whatever the board's size, and
only a board with a `.kicad_dru` asks it, once per step and only when the finding
is printed or written. Answers are cached by the rules text, the layer table and
the kicad-cli version in `$XDG_CACHE_HOME/krt_dru_load` (else
`~/.cache/krt_dru_load`), one file per answer written by rename, so parallel runs
share it safely; the version is remembered by the binary's path, size and
modification time, so a cached answer starts no kicad-cli at all. **It is disclosure
only**: what a step reads and routes is the same with and without kicad-cli
(`tests/test_1852_dru_load_check.py` routes one board both ways); only what it says
about the file differs.

### Via Span

`route.py --via-span TOP BOTTOM` makes one route step lay
vias that join only that run of neighbouring copper layers, and route on those
layers only. The via type is read off the span: `micro` for two neighbouring
layers one of which is an outer layer (`F.Cu In1.Cu`), `blind` for a longer span
that reaches one outer layer, `buried` for a span that reaches neither
(`In1.Cu In6.Cu` on an 8-layer board); `--via-span-type` overrides it where the
span allows. A micro via is laser drilled from an outer layer to the layer next
to it, so `micro` is refused on a longer span (that is a blind via,
mechanically drilled). The whole stack is no span: through vias, as without the
flag. On a board whose file format predates KiCad 10, which has no `buried`
word, a buried span's vias are written `blind` (KiCad 9's one blind/buried
type) on the same layer pair, and the run says so.

- **What blocks a via of the span** is the copper on the span's layers, and
  every drilled pad (its barrel passes through the span). Tracks, pours and
  undrilled pads on other layers, and vias with no copper on the span's layers,
  do not: the step's obstacle maps are built from the board without them
  (`via_span.SpanView`). So a pad on B.Cu no longer closes a micro via site on
  F.Cu-In1.Cu.
- **Size.** With no `--via-size` / `--via-drill`, a micro via span draws the
  board's Default net-class micro via (`microvia_diameter` / `microvia_drill`)
  on every net. The fab floor's via sizes are a mechanical drill's and are not
  applied to it, whether the size is the class's or given (the GUI's via
  controls read the same `via_span.laser_drilled`), and its size is not written into the output project's via or
  drilled-hole minimums (`check_drc` grades a micro via at the micro via
  minimums, #1844). A blind or buried span uses the run's via as a through via
  step does.
- **The micro vias' own rule.** KiCad grades a micro via's ring at the board's
  `min_via_annular_width` and its drill at `min_hole_clearance`, as it grades
  a through via's, and a micro via laid at the copper clearance (0.25/0.1 mm at
  0.1 mm) sits under both on an ordinary board (0.1 / 0.2 mm). The writeback
  leaves those two board minimums at what the other copper needs and keeps a
  rule for the micro vias in the board's `.kicad_dru` instead
  (`fix_kicad_drc_settings.MICRO_VIA_RULE`), so a through via is still graded
  at the board's own:

  ```
  (rule "kicad_routing_tools micro vias"
  	(condition "A.Via_Type == 'Micro'")
  	(constraint annular_width (min 0.075mm))
  	(constraint hole_clearance (min 0.1795mm)))
  ```

  Each value is the smallest the board's micro vias have (rounded down to
  0.1 um), written only when it is under the board's minimum. A rules file
  the board already has is kept and the rule merged into it: replaced in place
  when it is there (each value only ever lowered), appended otherwise, and a
  run that changes nothing leaves the file as it was. Every step that lays
  micro vias writes it, on both fronts (the GUI beside the board file, which
  KiCad reads when its DRC runs); `copy_board` carries it with the board;
  `check_drc` and every later step read it as any `.kicad_dru` rule (no step
  sizes a via of its own up to it, since it binds micro vias only, and a later
  step names it among the rules it does not route to, as it does any
  `annular_width` or `hole_clearance` rule). With `--no-fix-drc-settings`
  nothing is written. Measured with kicad-cli 10.0.6: the micro vias pass at
  the rule, and a through via under the board's ring and hole clearance beside
  them is still flagged at the board's 0.1 / 0.2 mm.
- **BGA fields.** A micro via span allows vias inside a BGA's pad field, as
  `--no-bga-zones` does: a micro via between the balls is how a dense part
  escapes. Give `--no-bga-zones` with references to keep the rest.
- **One span per step.** A board with several via types is routed as one step
  per sub-stack; a single search does not choose between via types.
- **Escapes (`--via-span-escape`).** A step on an inner sub-stack routes from
  the copper a net already has there, so a pad on an outer layer needs a
  landing first. `--via-span-escape only` lays one at each surface pad of the
  selected nets -- a via of the span beside the pad
  (`via_span.ESCAPE_PAD_GAP_MM`) and the short track joining them, found by
  the pad-tap search on the same view of the board -- and routes nothing. (A
  board that already carries a via of the span IN a pad is routed from that
  via as well.) `route` lays the escapes and then routes
  within the span. A pad whose net already has copper on the span's other
  layers nearby is left alone, as is a drilled pad.
- **Plane taps are vias of the span.** The route step's plane finalize, and
  `repair_planes.py --via-span TOP BOTTOM` on its own, lay their taps and
  region joins as vias of the span, and count "this site reaches the plane"
  on the span's layers only. A pour on a layer the span does not have is
  not tapped by the step (the run names it; `repair_planes.py` refuses a
  `--plane-layers` entry outside the span). Like the fan-out, the engine
  runs with the copper outside the span set aside and put back, with its
  net protection read on all of the board's copper (a net whose KiCad-locked
  copper is all off the span is still never ripped as a blocker), and its
  guaranteed-join check hands KiCad the taps as the span's vias, as they are
  written. Stitch and thermal vias laid by `route_planes.py` are through
  vias.
- **Pour first.** A via of the span reaches a plane only on a layer the
  span has, and the diff-pair step lays a pair's GND return vias only when
  a ground pour is already on one of those layers. Pour the planes before
  the steps that tap them or route pairs under a span, and expect no return
  vias for a span that does not include the ground plane's layer.
- **The summary says so.** `JSON_SUMMARY` and `--json-out` carry `via_span` on
  every via-span step: `{"layers": [top, bottom], "type": ..., "plane_finalize":
  "run" | "not run", "zones": N, "zones_off_span": M}` -- whether the step's
  plane finalize ran on a pour of the span (its taps are vias of the span),
  and M of the board's N
  pours lie on layers the span does not have and are left to the plane step.
  The printed `JSON_SUMMARY:` line predates the finalize and reads "not run";
  `--json-out` and the summary the engine returns carry the final state.
- **Copper outside the span is held in place.** A via-span step lays copper on
  the span only, so it could not lay an escape's stub and via again: every
  existing track on another layer, and every via with copper on a layer the
  span lacks, is immutable for the step (`via_span.hold_outside_copper`). The
  step still rips and retries its own routes (a rip, a pre-existing net's rip
  and `--force-reroute` take the net's other copper and leave the held items),
  so a net it cannot complete keeps its landings for a later step. The hold is
  no sense hold: a route end beside a held escape is bridged onto it as onto
  any copper of its net.
- **The step's maps are the span's throughout.** The base map, each net's
  cache and every rebuild after a rip or a route read the board through the
  same view, so a routed net's pad outside the span blocks no via site after a
  rip either.

  ```bash
  # micro-via escapes at every pad, then the inner layers with buried vias
  python3 py_router/route.py board.kicad_pcb escaped.kicad_pcb --nets "S*" \
      --via-span F.Cu In1.Cu --via-span-escape only
  python3 py_router/route.py escaped.kicad_pcb routed.kicad_pcb --nets "S*" \
      --via-span In1.Cu In6.Cu
  ```
- **The diff-pair step takes the span too.** `route_diff.py --via-span TOP
  BOTTOM` (and `--via-span-type`) has the same meaning: the pairs route on
  that run of layers, their layer-change vias join exactly it, and only
  copper on those layers and drilled pads blocks a via site. With no
  `--layers` the pairs route on the span's layers. GND return vias are laid
  only when a pour of the ground net is on a layer the span has (a return
  via that stops short of its plane is not laid, and the run says so).
- **The fan-out steps take the span too.** `bga_fanout.py --via-span TOP
  BOTTOM` escapes the part on that run of layers, with its vias (in the pad
  or beside it, whichever the engine picks) joining exactly it;
  `qfn_fanout.py --via-span` does the same for its via drops. The part's
  layer must be one end of the span. The fan-out engines measure each via
  site off the board themselves, so for the call the board carries only the
  copper the span has (`via_span.only_span_copper`: pads and tracks on other
  layers are set aside and put back, drilled pads stay), and a pad on the
  far side of the board under a ball no longer blocks that ball's via. The
  set-aside puts every list back in its original order (what the call added
  after it), also when the call raises; the memos derived from the copper
  are dropped and the copper epoch bumped on the way in and out; and a net's
  KiCad-locked copper off the span keeps the net unrippable inside the call
  (the lock readers read the set-aside copper too). With
  no `--layers` the escape uses the span's layers, and a micro span with no
  via size draws the Default class's micro via. Measured on a top-side
  BGA. Not separately measured: a back-side part, and the QFN via drops,
  which go through the same mechanism. A plane-ball drop is a via of the
  span like any other, so it reaches a plane only on a layer the span has.
- The GUI route tab has the same three controls (**Via Span**, the type and
  the escape mode beside it), and the differential and fan-out tabs read the
  span from them; the route tab's finalize carries it to the plane taps.

On an 8-layer board with a 0.8 mm BGA over a field of bottom-side pads
(`tests/fixtures/1842`), a bare route completes 25 of 36 nets with through
vias; `--via-span F.Cu In1.Cu` completes all 36 with micro vias, clean in
`check_drc`, `check_connected` and KiCad's DRC against the board's own rules.
The two-step form above lays 72 micro-via escapes and then routes 35 of the 36
on the inner layers with buried vias, both steps clean in `check_drc` and
KiCad's DRC.

### Post-Route DRC Settings

As their final step, the routing CLIs (`route.py`, `route_diff.py`,
`route_planes.py`, `repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py`) rewrite the output's sibling
`.kicad_pro` so KiCad's Board Setup floors match the clearances/sizes just routed
— a manual DRC in KiCad then flags only genuine problems instead of stock-default
noise (issue #160). The [DRC Settings Fixer](utilities.md#drc-settings-fixer-fix_kicad_drc_settingspy)
does the work; these flags tune it. The GUI plugin applies the equivalent on the
live board via the pcbnew API.

| Option | Default | Description |
|--------|---------|-------------|
| `--no-fix-drc-settings` | off (fix is on) | Do **not** adjust the output's `.kicad_pro` DRC constraints; it ships with the input project's floors as authored. route.py's in-run floor sync (#650) stands down too, so its in-run audits grade the pours at those floors (#1285) |
| `--relax-drc-severities` | off | ALSO lower the project's DRC severities for the non-routing categories (courtyard shapes, solder-mask bridges, footprint/library issues incl. `annular_width` → ignore; `starved_thermal`, `courtyards_overlap` → warning). Off by default (#856): a routing step never changes what the project counts as a violation unless asked; the previous values are kept under `kicad_routing_tools.saved_severities` |
| `--keep-thermal` | off | Deprecated no-op (with `--relax-drc-severities`, leaves `starved_thermal` untouched) |
| `--enable-used-layers` | off | Add any layer the board uses but is missing from its `(layers)` table back into the `.kicad_pcb`, so KiCad stops flagging `item_on_disabled_layer`. Off by default because it edits the board, not just DRC settings |

### Power Net Options

| Option | Default | Description |
|--------|---------|-------------|
| `--power-nets` | - | Glob patterns for power nets (e.g., `"*GND*" "*VCC*"`) |
| `--power-nets-widths` | - | Track widths in mm for each power-net pattern (must match `--power-nets` length) |
| `--neckdown-length` | 2.5 | Length in mm of the pad-entry zone at each pad end of a neck-down route (a failed wide power route retried at the default width): the power width capped at the pad's short side where it fits, the default width only where it does not (#1318). Under `--escalation off` capped at 2 mm less the taper (#1452) |
| `--neckdown-taper-length` | 0.5 | Narrow-to-wide width taper length in mm (0 = abrupt) |
| `--no-power-tap-neckdown` | off | Disable the neck-down retry of failed wide power routes |

```bash
# Route with wider tracks for power nets
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net*" \
  --power-nets "*GND*" "*VCC*" "+3.3V" \
  --power-nets-widths 0.4 0.5 0.3
  # other nets route at --track-width (default: the board's Default class, else 0.3)
```

Patterns are matched in order - first match determines width; a power width below `--track-width` is raised to it. Obstacle clearances automatically adjust for wider power traces. `route_planes.py` and `repair_planes.py` take the same two options for the nets they re-route.

See [Power Net Analysis](power-nets.md) for automatic detection, AI-powered analysis, and IPC-2221 track width guidelines.

### Algorithm Options

| Option | Default | Description |
|--------|---------|-------------|
| `--via-cost` | 120 | Via penalty in 0.1mm grid steps, i.e. 120 = 12 mm of path; mm-equivalent at any `--grid-step` (effectively doubled for diff pairs since two vias are placed) |
| `--max-iterations` | 200000 | A* iteration limit per route |
| `--max-probe-iterations` | 5000 | Quick probe per direction to detect stuck routes |
| `--heuristic-weight` | 2.3 | A* greediness (>1 = faster, <1 = more optimal). 2.3 is the corpus dose-response peak (#586); 1.9 was the default before it |
| `--turn-cost` | 1000 | Penalty for direction changes (encourages straighter paths) |
| `--direction-preference-cost` | 250 | Penalty for a move off the layer's preferred direction (layers alternate horizontal / vertical, horizontal on top; 0 = off). `route.py`, `route_diff.py` |
| `--max-ripup` | 3 | Max blockers to rip up at once during rip-up and retry |
| `--quick [LEVEL]` | 0 (off) | Route to judge, not to ship. `--quick` (level 1), a placement review's first round: the main pass only, without the net rescue, the terminal escalation, the plane finalize and the reconciliation; what stays open and what costs most names what to move (`py_tools/route_review.py`). `--quick 2`, the seed judge: also skips every pass that only polishes copper for shipping (the cleanup's graze, cycle and neck passes, smoothing, the seam re-asks, the plane-fragility field, the late collapse and sweeps, the final re-grade, the improvement gate, the via-protection stamp, the planned power nets drawn at their width), about half the time of level 1. `route_diff.py --quick 2` skips the cleanup polish, the seam re-asks and the plane-fragility field; level 1 changes nothing there. The board is a diagnosis, not one to ship, and `route.py`'s JSON_SUMMARY says so (`quick`: level and skipped stages) |
| `--defer-audits` | off | `route.py`, for every route step of a chain but the last: skip the end-of-run passes that only report (the final re-grade, the pour-cut, pad-contact and keep-out audits, the tap-via census) and leave them to the next route step run without the flag, which runs them once over the whole board. The last look at the step's tracks (no stairs, each end in the middle of its pad or via) is left to a later step too. The other copper-changing passes and the improvement gate still run. See [deferred-audits.md](deferred-audits.md) |
| `--rails-only` | off | `route.py`: the finishing step of a chain. Route nothing; draw the power nets' tracks as wide as they fit where they lie, up to the width their route steps were given and a supply's beyond it, with vias to match where a wide one changes layer. Run it once, after every step that lays copper. See [power-nets.md](power-nets.md#the-finishing-step-power-tracks-as-wide-as-they-fit) |
| `--ripup-abandon-metric` | `stranded` | `route.py`: keep-retry vs abandon rule for multipoint tap rip-ups (see [rip-up-reroute.md](rip-up-reroute.md#abandon-metrics)) |
| `--ripup-blocker-select` | `count` | Which blocker the rip-up ladder rips first: `count`, `near-target`, `bidir`, `mincut` or `cost` (see [rip-up-reroute.md](rip-up-reroute.md#blocker-selection-algorithms)). `route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py` |
| `--routing-clearance-margin` | 1.0 | Diff pairs only (a pair the run routes or restores): multiplier on the track-to-via distance that sets the P/N via offset and the centerline's via keep-out (1.0 = minimum DRC). Single-ended tracks and vias do not read it |
| `--hole-to-hole-clearance` | board's `min_hole_to_hole` (else 0.20) | Minimum drill hole edge-to-edge clearance (mm). Omitted → the board's own constraint minimum (#439). Raised to the board's [`hole_to_hole` rules](#hole-to-hole-and-physical-spacings-865) either way |
| `--board-edge-clearance` | board's `min_copper_edge_clearance` (else 0.0) | Clearance from board edge in mm. Omitted → the board's own constraint minimum (#439). A net with no way at all that far from it may come nearer ([fab tier and escalation](#fab-tier-options)) |
| `--proximity-heuristic-factor` | 0.02 | Factor for proximity-aware A* heuristic (higher = faster but may find suboptimal paths, 0 = disabled) |
| `--ripped-route-avoidance-radius` | 1.0 | Radius around ripped route corridors to apply soft penalty (mm) |
| `--ripped-route-avoidance-cost` | 0.1 | Cost for other nets routing through a ripped net's former corridor, reserving it for that net's reroute (0 = disabled) |

See [Rip-Up and Reroute](rip-up-reroute.md) for how failed routes trigger rip-up, how blockers are identified and ranked, and how ripped nets are rerouted.

### Routing Strategy Options

| Option | Default | Description |
|--------|---------|-------------|
| `--ordering` / `-o` | mps | Net ordering: `mps`, `inside_out`, or `original`. See [Net Ordering](net-ordering.md) |
| `--net-priority` | - | `route.py`: per-net priority, `NET_GLOB:N` specs (N an integer, default 0; the highest matching glob wins). A higher N routes earlier (stable over the ordering strategy) and is ripped later (blockers ranked lowest priority first); rip-up stays on for every net. GUI: *Net Priority* on the Advanced tab. See [Net Ordering](net-ordering.md#after-the-strategy) |
| `--direction` / `-d` | forward | Direction: `forward` or `backward` |
| `--layers` / `-l` | all copper layers | Routing layers. For `route.py` the default is all of the board's copper layers; `route_diff.py` and `bga_fanout.py` default to `F.Cu B.Cu` |
| `--layer-costs` | (see below) | Per-layer cost multipliers (1.0-1000; a negative value forbids track on that layer, which stays an obstacle vias may span), one per `--layers` entry (any other count is refused, see [Layer Costs](#layer-costs)). `route.py` default: 1.0 when routing 4+ layers but on an inner layer that is a plane, else F.Cu=1.0 and the others 3.0; `route_diff.py` default: all 1.0 |
| `--no-bga-zones [REFS...]` | (auto-detect) | Disable BGA exclusion zones. No args = all. With refs (U1 U3) = only those. A part that got no fan-out has no zone where a net of the run ends in it, nor has one with a bare ball deep inside: the zone would shut them in |
| `--no-crossing-layer-check` | off | Count crossings between routes whatever their layers (by default only same-layer crossings count) |
| `--mps-reverse-rounds` | off | Route the most-conflicting MPS groups first (instead of least) |
| `--mps-layer-swap` | off | MPS-aware layer swaps to reduce crossing conflicts |
| `--mps-segment-intersection` | auto | Force segment intersection for MPS crossing detection (auto-enabled when no nets are on BGAs) |
| `--swappable-nets` | - | Glob patterns for nets whose targets may be swapped (e.g. `'*DATA_*'`, `'rx1_*'`) |
| `--crossing-penalty` | 1000.0 | Penalty for crossing assignments in target swap optimization |
| `--schematic-dir` | - | Directory of `.kicad_sch` files to update with the pad swaps made (default: no schematic update) |
| `--smoothing` / `--no-smoothing` | on | `route.py`: collapse grid-A* staircase micro-jogs into octolinear shortcuts (#536). A staircase whose shortcut would split another net's pour so that pads it joined fall apart is kept as routed (`pour_guard.PourSplitCheck`, read on KiCad's fill of the run's board). `KICAD_SMOOTH_ROUTE=0/1` overrides either way. At its end the step takes a last look at the tracks it laid: the stairs round a fine-pitch part go as well, and each track ends in the middle of its pad or via ([the autorouter's step 8](utilities.md#deterministic-plan-router-autoroutepy)); not with `--no-smoothing`, nor in a step whose chain has a later one (`--defer-audits`) |
| `--keep-input-copper` | off | Treat the input file's own copper as read-only in the post-route cleanup: no pass removes or rewrites it, only this run's copper, including stubs of nets this run failed to route. For chains whose earlier steps author copper (fanout stubs, hand routes) a later step must see verbatim. Off: dead input stubs on in-scope nets are swept (#84) |

The options above are on both `route.py` and `route_diff.py` unless marked.

### Edge Connector Fingers

The contact fingers on the two faces of a card edge stand back to back, so a via at the tip of
one closes the only way out of the finger on the other face. Every routing step therefore keeps
ground free in front of each finger of a mating edge connector:

- its **exit**: the finger's column carried on 1 mm past its inner end, on every layer, where no
  other net may place a via;
- a **via place**: the next 0.6 mm of that column, for a via of the finger's own net or of the
  finger facing it alone;
- its **way to that via**, closed to other nets' tracks on the finger's own layer. A ground or
  supply finger has one, since it reaches its plane by a via alone, and so has every finger that
  faces another net, where the column is at least 0.85 mm wide.

The two nets of a differential pair, routed as one, count as one at their two fingers: neither
finger's column is closed to them. Pairs are laid before the nets beside them, so a pair keeps both
its lines off the exit and the via place of every other finger on its layer; one that turned to its
own fingers right in front of three others left those with no way out. A finger whose net goes
nowhere else keeps none of these.
No track runs under the strip either, on a layer none of the part's fingers stands on: nothing is to
be reached there but a net's own pad.
They are preferences of the router, not rules of the board: `check_drc` does not grade them.
`KICAD_FINGER_EXITS=0` turns them off.

The strip of the fingers itself, from their inner ends to the board's edge, is closed whatever the
settings: no via of any net in a finger or between two, no track of another net across one. The
socket's springs wipe there, and the edge is ground off at a slant. `check_drc` reports what lies in
it as `keepout`. A finger's own track comes in at its inner end: the gaps beside it are closed to
it as well, for the way down beside a finger and in at its middle is no longer. Where a finger can be
reached no other way, the last passes of a route step, which join what is still open, go there all
the same, and nothing is reported.

**No pour lies in that strip** on the fingers' own face, nor within half a millimetre of it: the one laid
before the routing and those laid after it keep out (`pour_last.finger_strips`). Copper before a finger's
tip is laid bare by the slant just where the spring comes over it. Of the 1776 fingers of 19 boards, their
designers poured in front of 18. The inner layers keep their planes there, as designers' do.

**The pads a spring pin presses on**, the target of a programming cable, are contacts too, wherever on
the board they lie: no via of any net stands in one or on its rim, for its hole is just where the pin
lands. KiCad has the pad type `connect` for them. The land round a screw's hole has the same type and
may have vias, as designers put them there, and so may a pad that takes solder
(`net_keepouts.derive_contact_pads`; `check_drc` reports a via in one as `keepout`).

**Which parts are such an edge.** KiCad says it of its own footprints by the type of their pads
(`connect`), and every step knows those. M.2, SODIMM and cartridge edges are mostly drawn with
plain pads, and then nothing on the board says it: a connector soldered at the edge has the same
rows. The skill [`/find-high-speed-nets`](claude-skills.md#find-high-speed-nets), which looks up
what each part is, records them on the board, and every later step of the chain and the plugin
read the record. By hand, once, before the first step:

```python
from card_edges import save_card_edges
save_card_edges('board.kicad_pcb', {'J1': 'mini PCI Express card edge, 52 fingers'})
```

It is kept in the project beside the board (`card_edges` in `kicad_routing_tools`); `{}` takes it
back. **With nothing on record the library's name tells it** (`card_edges.by_name`), for `autoroute.py`
started by itself has nobody to look a part up: a part called an edge, a cartridge, M.2, SODIMM, DC-SCM or
PCIe, whose pads are strips at the board's edge with neither a hole nor paste, eight or more. The run says
which it took and why. A socket called after the same card has paste on its pads, or holes in them.
(`net_keepouts.derive_finger_bands`. Over the nine boards of the test corpus that have a card
edge, the autorouter left two nets fewer open with them, and none more.)

### Planning the nets together

Before `route.py` lays any copper it finds a whole route for every net of the run, with
all the others in view, and settles by price which of them goes round and which goes
under. It is on by default. [All nets planned together](planning-together.md) shows how it
works, with an example, which nets it leaves to the ordinary search, and how to read what it
prints.

It plans the nets of ONE run: name every net that is still to be routed in one step, not a
group of them a step.

| Option or variable | What it does to the plan |
|---|---|
| `--nets` | Which nets are planned together |
| `--via-cost` | What a via is worth in track: 120 is 12 mm |
| `--layer-costs` | What a step on each layer costs ([the defaults](#layer-costs)). A negative price closes the layer to tracks; the pads of its own plane still get their vias |
| `--net-priority GLOB:N` | A net of a higher N is found first, and its ground is dearer to the others, the more so the higher its N |
| `--power-nets`, `--power-nets-widths` | The plan keeps the room for the width; the track is drawn as wide as fits, and never narrower than the run's |
| `--track-width`, `--clearance`, `--via-size`, `--grid-step` | The sizes and the grid the routes are found at |
| net classes, `--clearance-ceiling` | A net whose class asks for more clearance is planned at that; the ceiling caps the classes |
| `--fab-tier`, `--escalation` | How small a via may be for a net or a supply pad that has no way with the run's own |
| `--impedance`, `--no-power-tap-neckdown`, `--keep-away`, `--guide-corridor` | Leave the nets they bind to the search ([which, and why](planning-together.md#what-takes-part-and-what-does-not)) |
| `KICAD_PLAN_TOGETHER=0` | Route net by net, without a plan |
| `KICAD_PLAN_TAPS_PADS="U3.12, C7.1"` | Pads of poured nets, as `PART.PAD`, that get a way to their net from the first round though they stand on their own pour. For a second run of the same step, naming the pads the first one left cut off |

Eight more variables are for a tool that runs the plan or the router for its own ends, as the bus step does:

| Variable | Effect |
|---|---|
| `KICAD_PLAN_ONLY=FILE` | Write the plan's report to FILE as JSON and end the run before it routes. It names the nets planned, those with no way (`boxed`), those left on another's ground (`shared`), under `ways` the way found for each net as the corners `[x, y, layer]` of its legs, and under `taps_boxed` the supply pads with no place for a via (`NET at REF.PAD`). It answers for the nets of at most six pads that have no power width, at the run's own via |
| `KICAD_PLAN_BOXED_ONLY=1` | With `KICAD_PLAN_ONLY`: only which nets have no way at all, each net's first leg searched once |
| `KICAD_PLAN_COPPER='["NET", ..]'` | With `KICAD_PLAN_ONLY`: the tracks and vias of these nets in the plan of all nets, as the run would lay them (`copper` in the report), for a step that lays them alone |
| `KICAD_PLAN_WHOLE=FILE` | The run is of use only if it joins every net. Where the plan finds a net with no way, even with the smallest via the fab tier allows, FILE names it (`boxed`, as JSON) and the run ends before it routes, with no board written |
| `KICAD_LAID_SINCE=BOARD` | What stands on the input board and not on this one counts as the run's own copper where a net that stays open is asked for once more together with the routes in its way: so the bus step's lanes give way to a net they have shut in. The nets that may not are protected in this board's project |
| `KICAD_PLAN_LEAVES=SHARE` | For a pass that one at finer sizes follows. Where the plan leaves more than this share of the run's nets, or more than twelve, without a whole route, the run lays what the plan has, asks once for each of the others and is done: no finer grid, no rescue. Nor does such a plan go on with longer rounds for the nets it leaves. `left_to_finer` in the `JSON_SUMMARY` says how many. `autoroute.py --board-rules` gives its first route pass `0.1` |
| `KICAD_PLAN_MAX_PADS=N` | Leave the nets of more than N pads out of the plan |
| `KICAD_PLAN_TAPS=0` | The nets alone, no via for a supply pad |
| `KICAD_PLAN_ROUNDS=N` | At most N rounds |

### Proximity Penalty Options

| Option | Default | Description |
|--------|---------|-------------|
| `--stub-proximity-radius` | 2.0 | Radius around stubs to penalize (mm) |
| `--stub-proximity-cost` | 0.2 | Cost penalty at stub center (mm equivalent) |
| `--via-proximity-cost` | 10.0 | Via cost multiplier in stub/BGA proximity zones (0 = no extra cost) |
| `--bga-proximity-radius` | 7.0 | Radius around BGA edges to penalize (mm) |
| `--bga-proximity-cost` | 0.2 | Cost penalty at BGA edge (mm equivalent) |
| `--track-proximity-distance` | 2.0 | Radius around routed tracks to penalize on same layer (mm) |
| `--track-proximity-cost` | 0.0 | Cost penalty near routed tracks (0 = disabled) |
| `--keep-away AGG:VICTIM:GAP` | (off) | Soft keep-away between two net groups (#1146), repeatable. While a net of one side routes, cells where its track would sit closer than GAP mm (edge to edge, same layer) to the other side's copper -- pads, tracks, vias and pours (a pour's band from its zone outline, #2070) -- cost `--keep-away-cost`. `AGG:VICTIM:GAP:adjacent` also prices the other side's copper on the copper layers next to the routed one, in plan view. Each side is comma-separated net patterns as in `--nets` and/or net classes as `class=NAME` (`!class=NAME` takes one out), e.g. `class=Digital:class=Audio:0.5`. `route.py` and `route_diff.py`. The board's design brief may declare rules too (its `keep_away` list, #1253); they are added to these with no flag. A net under such a rule is not in the [plan of all nets](#planning-the-nets-together), so name the nets that matter and not `*`. See [Keep-away](api-routing-config.md#pairwise-keep-away-keep_away--keep_away_free--keep_away_cost) |
| `--keep-away-free` | 1.5 | Within this distance of the routed net's own pads the keep-away band is not priced (mm) |
| `--keep-away-cost` | 0.5 | Cost per cell inside a keep-away band (mm equivalent; 0 = measure and report only) |
| `--vertical-attraction-radius` | 1.0 | Radius for cross-layer track attraction (mm) |
| `--vertical-attraction-cost` | 0.0 | Cost bonus for aligning with tracks on other layers (0 = disabled) |

### Guide Corridor Options (preferred route)

Draw a polyline on a User layer in KiCad, then enable `--guide-corridor` to route the
selected nets so they **follow** that line. The router takes the polyline's vertices as
waypoints (`--guide-corridor-spacing > 0` subdivides long segments for tighter curves) and
routes source → waypoints → target. It keeps the route on a single layer where it can — a
waypoint it can't reach cleanly on the current layer is skipped rather than forcing a layer
change, so a corridor doesn't add vias the direct route wouldn't need. It applies to all nets
routed in the run and works in either draw direction; multiple nets following the same
corridor pack alongside each other without overlapping. Supported by `route.py` and the
plugin ("Follow User-layer guide path" checkbox); not currently supported by `route_diff.py`
or `route_planes.py`.

| Option | Default | Description |
|--------|---------|-------------|
| `--guide-corridor` | off | Route selected nets to follow a user-drawn guide polyline |
| `--guide-corridor-layer` | User.1 | User layer the guide polyline is drawn on |
| `--guide-corridor-spacing` | 0.0 | Max mm between waypoints. `0` uses only the drawn segment endpoints (vertices); `>0` subdivides long segments to follow curves more tightly |

```bash
# Route two nets so they follow a corridor drawn on User.1
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net-(A)" "Net-(B)" --guide-corridor
```

Notes:
- **Endpoints/topology are untouched.** The waypoints only steer the path *between* the
  pads the router already chose to connect. For a multi-point net the existing MST is kept,
  and each waypoint steers the MST segment it is nearest to (so the net follows the whole
  drawn line across its topology); a waypoint used by one segment is not reused by others.
- **A corridor never makes a route fail.** It is strictly best-effort: a waypoint that
  can't be reached (or that would strand the route) is dropped, and if no waypoints can be
  followed the segment routes directly — identical to routing with no corridor. With the
  flag off, routing is byte-for-byte unchanged.
- Routes are placed one at a time; each becomes an obstacle for the next, which keeps
  multiple corridor nets from overlapping. Draw the corridor wide enough (or use separate
  lines) if you want several nets to follow it comfortably.
- The guide applies to every net routed in the run, so select only the nets you want it to
  steer.
- The route is built by routing A* legs between the waypoints and concatenating them. A
  multi-point tap or a detour can cross an earlier leg of the **same** net. KiCad allows
  same-net copper to overlap, so the net stays connected and DRC-clean against other nets,
  but the trace may be less tidy than a hand-route.
- Tested by `tests/test_guide_corridor.py` — follow, blocked-waypoint snap, shared-corridor
  non-overlap, flag-off regression, never-blocks-routing, spacing subdivision, and a real
  bundled board (`kicad_files/lvds_converter_dualclk.kicad_pcb`) with a `User.1` guide.

### Keepout Zone Options

Draw one or more closed polygons (`gr_poly`) or rectangles (`gr_rect`) on a User layer in KiCad,
then enable `--keepout` to keep routed tracks **out** of those areas. This is a **hard** keepout:
routes (and vias) cannot enter any of the polygons on any copper layer. It applies to every net
routed in the run.

| Option | Default | Description |
|--------|---------|-------------|
| `--keepout` | off | Keep routed tracks out of polygons drawn on a User layer |
| `--keepout-layer` | User.2 | User layer the keepout polygons are drawn on |

```bash
# Route a net so it avoids keepout polygons drawn on User.2
python3 py_router/route.py in.kicad_pcb out.kicad_pcb --nets "Net-(A)" --keepout
```

Notes:
- All closed polygons (`gr_poly`) and rectangles (`gr_rect`) found on the keepout layer are
  blocked — draw as many as you need. Use the polygon or rectangle tool, not the line tool: open
  lines (`gr_line`) don't bound an area and are ignored.
- The default keepout layer is `User.2`, distinct from the guide-corridor layer (`User.1`), so
  you can use both features at once.
- **Coverage:** keepouts are respected across single-ended, multipoint, and **differential-pair**
  routing (`route_diff.py --keepout`), and across plane via-stitching and plane repair. KiCad
  native keep-out rule areas (`(zone … (keepout …))`) are honoured automatically everywhere too,
  with no flag. (Guide corridors, by contrast, steer single-ended/multipoint routing only.)
  That includes the copper laid after the search: the soft-joint and stub-gap bridges, the
  length-matching meander bumps, the KiCad-oracle recheck's welds (its stitching via, sliver
  weld, rescue escalation and exact-fill strap, #1778), the net rescue's bare-ball escape and the
  GND return vias (`--add-gnd-vias`) refuse to enter a forbidding rule area or a net-filtered
  keep-out (`check_drc.copper_keepout_gate`, the copper grown by half its width, #1760/#1761),
  and so does a single-ended route's terminal copper (#1777): a pour-launch cell or a seeded
  on-pad cell is offered as an endpoint only where its grid point and weld bridge clear the
  area, a terminal bridge reaching in from the terminal's own copper is dropped, and a route
  whose copper still enters an area fails that edge so the rip/retry ladder runs. route.py /
  route_diff.py report what the routed board still has inside a forbidding rule
  area as `rule_area_keepouts` in `JSON_SUMMARY` / `--json-out` and the GUI's results (rows of
  area, net, tracks, vias; `[]` = clean; absent when the board has no such area).

### Solder-Mask Artwork

A graphic on `F.Mask` or `B.Mask` (a logo, a label, a window over an antenna or a shield frame),
or a zone there (over the contacts of a card's edge, over the copper a heat sink lies on), is a
mask OPENING: copper under it ships bare. Routing keeps new tracks and vias of that side's
copper out from under it, by default, with no setup: the board's own mask graphics and zones and
every footprint's are read from the board file and stamped as keep-outs on `F.Cu` / `B.Cu`.

| Option | Default | Description |
|--------|---------|-------------|
| `--mask-keepouts` / `--no-mask-keepouts` | on | Keep new copper out from under mask artwork, and out of the mask openings of other nets' pads, drawn ones too (route.py; GUI: "Keep out of mask artwork") |

Notes:
- An opening a pad stands in is its net's: every netted pad whose copper meets the artwork is
  cut out of it, grown by 0.5 mm, so a mask-defined pad, a test point or an edge-connector finger
  stays reachable. That room is **closed to every other net**: under a push button's contact
  field, or on the bare field beneath a module, a track or via of another net would lie bare
  beside the pads, KiCad's `solder_mask_bridge`. KiCad asks each drawn shape by itself, so each has
  the nets of the pads in it; text is no opening to it, nor are the shapes of a part that allows
  such bridges.
- **An opening that pads of several nets share**, a solder jumper's or the bare field under a
  module, bares each net's copper beside the others'. Their tracks have to leave through it;
  their vias stay out of it, but for those that lie in a pad of their own.
- **A pad without copper opens the mask too.** Round an unplated hole every net keeps out of the
  bare ring where that is wider than the hole's clearance: a connector's peg in a land of mask
  alone, a screw's hole with a mask margin, where the screw's head comes to stand. A pad of mask
  alone is as a drawn shape where pads stand in it (a solder jumper, the windows over a thermal
  pad). One with no pad in it, a probe's spot on a track, keeps no track out, but every via;
  where a pour lies in it already, it keeps out the tracks of every net but the pour's.
- **A zone on a mask layer** opens the mask as a shape drawn there does: by its fill, or by its
  outline where the file has no fill yet. KiCad's check does not look at zones, so it names no
  copper in one; `check_drc` counts it with the rest and says how much of it lies in a zone. Where
  only a pour stands in it, tracks and vias of the pour's own net stay out as well.
- The artwork is not copper, so copper keeps only 0.05 mm (mask registration) from it, not the
  copper clearance. From an opening with pads in it other nets keep the board's mask margin as
  well, which KiCad's check gives a shape drawn on the mask as it gives a pad's opening.
- **A pour** on an outer layer is cut out of an opening that another net's copper stands in, a
  pad, a track or another pour, and of the bare ring round an unplated hole. Copper stands in it
  that comes nearer than the 0.05 mm a track keeps (more where the board has a mask margin): a
  track that passes a shield's land leaves the land its ground.
- Copper already on the board is left where it is; only the copper a run lays is kept out.
- It reaches every engine that builds its map with the shared keep-out stamper: single-ended and
  differential-pair routing and the plane steps. The bus step does not read it, nor do the BGA/QFN fanouts, but
  for the opening that a library draws round each pad by strokes: that is the pad's own to them.
  `--no-mask-keepouts` is on route.py only; use it on a board whose mask art is MEANT to show
  the copper routed under it.
- **A pad's opening, to the other nets.** Where a pad's mask expansion (its own, its footprint's
  or the board's, plus the project's `solder_mask_to_copper_clearance`) reaches further than the
  clearance, a track or via of another net keeps that far from the pad on the opening's side:
  closer, it lies bare beside the pad, KiCad's `solder_mask_bridge`. Every step that lays copper
  holds it, the fanouts too (`mask_openings.py`).
- **A via the board leaves open.** A setup may leave its vias uncovered (`(tenting (front no)
  (back no))`), and the mask then opens round each as round a pad, by the board's mask margin. On
  such a board, and there alone, a track or a pour of another net keeps that margin and the
  project's `solder_mask_to_copper_clearance` from a via, a via keeps its margin and the pad's from
  another net's pad or an unplated hole, and two vias keep both of theirs; between two open items
  the board's `solder_mask_min_width`, the least web of mask, comes on top. These are KiCad's
  own distances (10.0.6), held on the outer layers the vias lie open on by the route steps, the
  taps, the pours, the passes after them and the QFN/QFP fanout; the array fanout does not read
  them.
- **No net stays open for an opening**, a pad's, a via's, a drawn one or a logo's: a net with no other way
  goes through it. The run names it, with how deep it lies there (`mask_openings` in `--json-out`
  and JSON_SUMMARY_MIN), and `check_drc` counts such copper apart (`mask-opening`).
- It's a non-copper User layer, so the polygon never affects manufacturing — it only steers the
  router.
- **Don't draw a zone over a pad you need to route.** Cells inside the polygon are blocked
  unconditionally, so a zone covering a routed net's pad can make that net unroutable. Zones are
  meant for open board area.
- Unlike a guide corridor (which is best-effort), a keepout is absolute — if a zone walls off the
  only path to a pad, that net will fail to route. With the flag off, routing is unchanged.
- **Plugin only:** the Route tab has optional "Clear guide layer after routing" / "Clear keepout
  layer after routing" checkboxes (unchecked by default). When ticked, a *successful* route deletes
  the drawn guide/keepout graphics from that User layer so you can draw fresh ones — it only acts
  for the feature it pairs with, and never runs if nothing routed.
- Tested by `tests/test_keepout.py` — flag-off regression, single-net detour, multi-net avoidance,
  and a real bundled board (`kicad_files/lvds_converter_dualclk.kicad_pcb`).

### Kelvin Sense Branches (board-declared, no option)

A Kelvin sense trace (a regulator's VOS/feedback divider, a shunt's sense
pair) is on the same net as the load current it measures, so the router would
otherwise connect the net's loads to it anywhere: connected, DRC-clean and
electrically wrong. Declare it in the board with a KiCad **group** named
`sense:<REF>.<PAD>`, where `REF.PAD` is the join (star) pad, holding the sense
tracks, arcs and vias:

```
(group "sense:C108.1" (uuid ...) (members "<track uuid>" "<via uuid>" ...))
```

A route step declares the ones it lays itself, the lines by which a chip reads a
current over a resistor ([Current-sense lines](current-sense-lines.md)). For another
one, in KiCad: select the sense copper, Group it, and name the group. The sense pads
are the pads of the same net that member copper touches, the join pad excepted
-- touching the way KiCad's connectivity does: a track across a pad off-centre
touches it, so do two tracks crossing in an X, and a blind or buried via touches
only on the layers it spans. Pads are their real copper (a round pad is a
circle). A member uuid that matches no item is ignored, as KiCad drops it on
load, and named in the entry's `warnings`.
There is no CLI flag and no GUI control: the board file is the declaration, so
every step of a chain, both front-ends and every leg that parses the board read
it (`sense_branch.py`). For the branch's own net the member copper and the
sense pads are foreign copper, at the net's clearance, everywhere except on the
join pad: only new copper sticking out of the join pad is held to the
clearance, so a join pad no wider than the track (an 0402 cap under a power
track) is landed at its centre without narrowing anything; the endpoint derivations never offer them as a place to attach, plane
pad taps skip the sense pads, and the member copper is held immutable
(`held_by`): no pass moves, rewrites or removes it, even when the branch is
refused. The hold is not a KiCad lock and is never written to the board. The
net's routes of this run stay rippable like any other net's; only a whole-net
strip of the net's PRE-EXISTING copper (`--rip-existing-nets`,
`--force-reroute`, plane-repair blocker rips, undo) is refused, with the
protection reason `sense:<REF>.<PAD>` and no exact-name override -- ungroup or
rename the group to release it. Net ids are never changed.

Each branch is printed and reported in `JSON_SUMMARY.sense_branches`
(`route.py` and `route_diff.py`), as the input resolved it; a branch the input
protected and the routed copper no longer does also carries `tapped_by_run`,
with a printed WARNING. A branch is reported and left unprotected,
with the reason, when the group name is not `sense:REF.PAD`, the join pad is
missing or has no net, a member is not a track or via on the board, member
copper is on another net, member copper does not touch the join pad, a sense
pad or member is not joined to the join pad by member copper yet, other copper
of the net already touches the branch off the join pad, or a pour of the same
net can fill over it off the join pad (the fill already taps it). A pour's
cut-outs and copper-pour keep-out rule areas are not fill: a pour cut around
the sense trace leaves the branch protected. KiCad's DRC cannot
see topology, so check the written board.

`route_planes.py` and the Planes tab print a WARNING naming each protected
branch a pour they create covers, and `route_planes.py` records the layers as
`poured_over` in its `JSON_SUMMARY.sense_branches`; `repair_planes.py` reports
the branches judged on the board it wrote. The last steps of a whole-board route
pour such a net all the same: an area for a supply (`supply_blocks.py`), a patch
at a converter (`switch_patches.py`) or round a hot tab is cut out round the
branch, and meets it at the join pad alone.

### Differential Pair Options (route_diff.py only)

These options are only available in `route_diff.py`. All nets passed to route_diff.py are treated as differential pairs.

| Option | Default | Description |
|--------|---------|-------------|
| `--impedance` | - | Target differential impedance in ohms (calculates width per layer from stackup) |
| `--impedance-declare-only` | off | With `--impedance`: record the target ohms and the gap each pair is built at (a `declare_only` net_impedance record) and change nothing else -- the pairs route as without `--impedance`, at their class geometry, and `check_impedance.py` grades the shipped width and P/N gap against the ohms. No later step recomputes widths from such a record. For a pair class the project solved itself (#1630); the Differential tab's Declare Only box |
| `--diff-pair-gap` | Default net-class `diff_pair_gap` (else 0.101) | Gap between P and N traces (mm), also used as spacing for impedance calculation. A pair whose net class [states a width and gap of its own](differential-pairs.md#sizes-that-a-net-class-states) is laid at them where they fit. A pair whose class names a differential tuning profile keeps the profile's gap on each layer (see [Tuning profiles](#tuning-profiles-1936)) |
| `--diff-pair-centerline-setback` | 2x P-N dist | Distance in front of stubs to start centerline (mm) |
| `--min-turning-radius` | 0.2 | Minimum turning radius for pose-based routing (mm) |
| `--max-turn-angle` | 180 | Max cumulative turn angle (degrees) to prevent U-turns |
| `--max-setback-angle` | 45.0 | Maximum angle for setback position search (degrees) |
| `--polarity-swap-nets` | (none = deny all) | Glob patterns naming pairs allowed to polarity-swap; `'*'` = all (#279) |
| `--no-gnd-vias` | false | Disable GND via placement near signal vias |
| `--diff-chamfer-extra` | 1.5 | Chamfer multiplier for diff pair meanders (>1 avoids P/N crossings) |
| `--diff-pair-intra-match` | false | Match P/N lengths within each diff pair |
| `--diff-pair-intra-lane` | - | Measure each intra-matched pair between two pads (its lane) instead of in total copper: `auto` or `P_NET=REF.PAD:REF.PAD ...` (#1869); the N member's pads are its pads on the same two parts, or named too (`N_NET=REF.PAD:REF.PAD`) when they are on other parts, as for a pair through a series part per member (#1970) |
| `--ac-couple-match` | false | End-to-end length-match AC-coupled pairs split by series DC-blocking caps (#196): the cap chain is found, the concatenated P path is matched against the N path, and the meanders go on whichever segment has room |

`--track-width` is the pair's leg width here (see [Geometry Options](#geometry-options)).
The ordering, swap and MPS options in [Routing Strategy Options](#routing-strategy-options)
apply to `route_diff.py` too.

### Layer Optimization Options

These options control stub layer switching, which moves stubs to different layers before routing to avoid vias. Works for differential pairs, single-ended nets, and multi-point nets (3+ endpoints).

| Option | Default | Description |
|--------|---------|-------------|
| `--no-stub-layer-swap` | false | Disable stub layer switching (enabled by default): the upfront pass and every rescue that moves a stub (route.py's stub-swap rescue and boxed-stub switches, route_diff.py's multipoint terminal switch). The GUI's "Stub layer swaps" checkbox is the same setting |
| `--can-swap-to-top-layer` | false | Allow swapping stubs to F.Cu (off by default for diff pairs due to clearance) |

**How it works:**
- When source and target stubs are on different layers, a via is normally required
- Stub layer switching moves one stub to match the other's layer, eliminating the via
- For **swap pairs**, two nets exchange layers to help each other (e.g., Net1 src:A→B and Net2 src:B→A)
- For **solo switches**, a single stub moves when it doesn't conflict with other stubs
- For **bare-pad target swaps**, a diff-pair target that is a bare outer-layer pad
  (F.Cu/B.Cu) with no stub - e.g. a connector pin boxed in by neighbouring pads
  such as the front row of a 2-row header - is fanned out onto the pair's source
  layer: a through-via is dropped on each pad and a short stub grown on the source
  layer, so an inner-layer pair can land on the pad via the via instead of fighting
  through the congested surface channel
- Multiple swap options are tried: src/src, tgt/tgt, src/tgt, tgt/src
- No switch, relocation or fan-out targets a **forbidden** layer: the copper
  layers a `--layers` subset run did not request (appended as obstacles at
  cost -1) or a negative `--layer-costs` entry. A stub whose other end sits on
  a forbidden layer is not moved there; the net keeps its via
- For **multi-point nets** (3+ endpoints, #265), all movable stubs are collapsed onto one
  common layer when every endpoint allows it (through-hole and via-in-pad pads reach any
  layer; bare SMD pads fix their copper layers; already-connected pad-to-pad copper never
  moves), picking the destination layer that needs the fewest new pad vias. Nets with no
  feasible common layer are left unchanged
- The **pad via sizes itself to fit**: a switch leaving the pad's layer drops a
  through-via at the pad, at the run's nominal via size when it clears the
  surrounding copper, else the first smaller via from the fab-tier ladder that
  does (with the standard fab-escalation warning). Every switch that keeps the
  via also checks its drill against every existing hole by the hole-to-hole
  floor, the net's own vias included, shrinking it further when that helps and
  reverting the switch when nothing fits. A nominal 0.5mm via never
  fits a 0.65mm-pitch ball field boxed by neighboring fanout vias; the 0.3/0.25
  rungs do — so a stub walled in on its own layer can still switch to an open
  layer and escape. Applies everywhere the switch machinery is used: the
  routing-failure rescue rungs (single-ended and diff-pair fallback swaps), and
  the diff-pair multipoint chain, which moves blocked terminals' stubs to the
  most-open layer as its last resort before deferring the pair to single-ended
  (moving a stub also removes the copper that walls its coupled twin)

### Length Matching Options

Length matching adds trombone-style meanders to match route lengths within groups. Useful for DRAM DQ/DQS signals. At the end of a whole-board route the nets of a board's own length and skew rules and of its DDR memories, and the two lines of each fast pair, are matched without any of these options: see [Matched Lengths](matched-lengths.md).

| Option | Default | Description |
|--------|---------|-------------|
| `--length-match-group` | - | Group of nets to length match. Use `auto` for DRAM auto-grouping (DDR2-DDR5, LPDDR4/5), or specify patterns |
| `--length-match-tolerance` | 0.1 | Acceptable length variance within group (mm) |
| `--meander-amplitude` | 1.0 | Height of meanders perpendicular to trace (mm) |
| `--meander-spacing` | 2.0 | Centre-to-centre pitch of adjacent single-ended meander arms, in multiples of the net's routed track width (2.0 = 2W, a 1W gap between arms; #501). On `route_diff.py` it sets the intra-pair and AC-coupled meanders; pair-centerline meanders scale with the pair gap (`--diff-chamfer-extra`) |
| `--diff-chamfer-extra` | 1.5 | `route_diff.py`: chamfer multiplier for diff pair meanders (>1 avoids P/N crossings) |
| `--diff-pair-intra-match` | false | `route_diff.py`: match P/N lengths within each diff pair (meander shorter track) |

**Auto-grouping for DRAM:**
```bash
--length-match-group auto
```
Groups nets by byte lane: DQ0-7 + DQS0, DQ8-15 + DQS1, etc., plus one
command/address group, separately for each DRAM interface and channel
(see [Length Matching](length-matching.md#ddr-auto-grouping)).

**Manual grouping:**
```bash
--length-match-group "Net-(*DQ[0-7]*)" "Net-(*DQS0*)"
--length-match-group "Net-(*DQ[8-9]*)" "Net-(*DQ1[0-5]*)" "Net-(*DQS1*)"
```

**How it works:**
- Routes all nets first, then adds meanders to shorter routes
- Calculates pad-to-pad length including existing stub segments and via barrel lengths (parsed from board stackup)
- Stub via barrel lengths use actual stub-layer-to-pad-layer distance (not full via span for through-hole BGA pad vias)
- Via barrel length matches KiCad's length calculation for accurate matching
- Adds each pad's pad-to-die length (`(die_length ...)`, #1248) before picking the target, and with `--time-matching` each pad's `(die_delay ...)` in ps, as KiCad's tuners and length/skew DRC do
- Finds longest straight segment for meander insertion
- Iteratively adds meander bumps until length exceeds target, then scales down amplitude to hit exact target
- Per-bump clearance checking reduces amplitude to avoid conflicts with other traces
- Uses 45° chamfered corners for smooth trombone patterns
- Supports multi-layer routes: meanders are applied to same-layer sections, preserving via positions

See [Length Matching](length-matching.md) for the full algorithm: meander geometry, per-bump clearance checking, via barrel lengths, and DRAM auto-grouping details.

### Time Matching Options

Time matching is an alternative to length matching that matches propagation delay instead of physical length. This accounts for different signal speeds on different layers:
- **Outer layers (microstrip)**: Faster propagation, part of the field in the air: the effective dielectric follows from the track's width, its height over the plane and the solder mask
- **Inner layers (stripline)**: Slower propagation, effective dielectric = Er

| Option | Default | Description |
|--------|---------|-------------|
| `--time-matching` | false | Match propagation time instead of length |
| `--time-match-tolerance` | 1.0 | Acceptable time variance within group (ps) |

**When to use time matching:**
- When routes in a group use different layers with different dielectric properties
- For high-speed signals where propagation delay matters more than physical length
- Typical FR4: outer layers ~5.9 ps/mm, inner layers ~6.9 ps/mm (outer ones 11 to 19 % faster)

**Example:**
```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "*DQ*" \
    --length-match-group auto \
    --time-matching \
    --time-match-tolerance 1.0
```

See [Length Matching](length-matching.md#time-matching) for how propagation delay is computed from the stackup, including via barrel delays.

### Debug Options

| Option | Default | Description |
|--------|---------|-------------|
| `--debug-lines` | false | Output debug geometry on User.3 (connectors), User.4 (stub dirs), User.8 (simplified), User.9 (raw A*) |
| `--verbose` / `-v` | false | Print detailed diagnostic output (setback checks, the search of each route, etc.) |
| `--skip-routing` | false | Skip actual routing, only do swaps and write debug info |
| `--debug-memory` | false | Print memory usage statistics at key points during routing |
| `--stats` | false | `route.py`: print A* search statistics (cells expanded, heuristic efficiency) |
| `--add-teardrops` | false | Add teardrop settings to all pads **and vias** in the output file. Available on every step that writes pad/via copper: `route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py`, `bga_fanout.py`, `qfn_fanout.py` (#489 §9). In the GUI it is the one shared "Add teardrops" checkbox, which now reaches the fanout and planes tabs too. |

### Output Options (route.py)

| Option | Default | Description |
|--------|---------|-------------|
| `--json-out FILE` | - | Also write the run's `JSON_SUMMARY` to FILE. This is the merged tally: when the end-of-run reconciliation fires, stdout carries a second, subset-scoped summary, and scraping either one alone is wrong. Prefer this over parsing stdout. `route_diff.py` takes it too, with the same meaning (#1421). A run with nothing to route still writes the file, with a `status` saying why. Its `design_rules` is the ledger the run ships (the narrowed rows, re-measured on the shipped board), each summary's own `unsupported_rules` / `scoped_clearance` / `kicad_refuses_file`, and the grades of the step's own copper against the board's rules -- `annular_rules`, `via_rules`, `edge_rules`, `hole_rules`, `board_setup_vias` -- which route.py measures once on the copper it ships (what the input did not carry), since each printed `JSON_SUMMARY` grades only the copper its own pass laid; a `JSON_SHIPPED_RULES` line carries the same to a reader of the log |
| `--strict-outcome` | off | Exit 4 when nets of the run ship broken (its closing line `Ships broken: N net(s)`) and 5 when the improvement gate rejected the run and the output is the input board, so that a script under `set -e` stops at that step. The board is written all the same, and a line says which it was. Without the flag both exit 0, so that a chain goes on to the steps that close what one left open. Both win over the 3 of `--strict-sizes`. Not with `--defer-audits`, which leaves the closing grade to a later step |
| `--write-fill` | off | After writing the board, fill its zones as KiCad fills them, so that the file carries `(filled_polygon ...)` blocks (#910); without it the board ships zone outlines only. Nothing else in the file changes |
| `--capabilities` | off | Print this clone's module and flag inventory as JSON and exit (see `krt_capabilities.py --require`) |

## GridRouteConfig Class

The `GridRouteConfig` dataclass holds the routing parameters; the main ones
are below. Every field, with the engine-set ones and the methods, is in the
[Routing Configuration API](api-routing-config.md).

**These are the DATACLASS's own field defaults, which is what a bare
`GridRouteConfig()` gives you — not what a routed board gets.** The four track
geometry fields below read lower than the `--track-width` / `--clearance` /
`--via-size` / `--via-drill` rows in the flag table above, and both are right:
every routing entry point resolves geometry from the board's own net class,
else from `routing_defaults.py` (`TRACK_WIDTH` 0.3, `CLEARANCE` 0.25,
`VIA_SIZE` 0.5, `VIA_DRILL` 0.3), and passes that in — so these four are
overridden before a single track is laid. `tests/run_doc_examples.py` holds
the scalar values in this block against `py_router/routing_config.py` (and
holds the field NAMES against the API page's tables); the flag tables above
are compared with the parsers by `tests/release/check_docs.py`.

```python
@dataclass
class GridRouteConfig:
    # Track geometry -- the dataclass floor; the CLIs pass the board's net
    # class, else routing_defaults.py's (looser) values, over the top
    track_width: float = 0.1      # mm (default for non-power nets)
    clearance: float = 0.1       # mm between tracks
    via_size: float = 0.3         # mm via outer diameter
    via_drill: float = 0.2        # mm via drill
    power_net_widths: Dict[int, float] = {}  # net_id -> width for power nets
    power_tap_neckdown: bool = True   # retry failed wide power routes at default width
    neckdown_length: float = 2.5      # mm pad-entry zone on necked routes (pad-capped width where it fits)
    neckdown_taper_length: float = 0.5  # mm narrow->wide width taper (0 = abrupt)

    # Grid
    grid_step: float = 0.1        # mm grid resolution

    # A* algorithm
    via_cost: int = 120           # via penalty in 0.1mm grid steps = 12 mm of path (diff pairs place 2 vias)
    max_iterations: int = 200000
    max_probe_iterations: int = 5000  # quick probe per direction to detect stuck routes
    heuristic_weight: float = 2.3
    turn_cost: int = 1000         # penalty for direction changes (straighter paths)
    direction_preference_cost: int = 250  # off-direction move penalty (layers alternate H/V; 0 = off)
    max_rip_up_count: int = 3     # max blockers to rip up at once (progressive N+1)
    ripup_abandon_metric: str = 'stranded'  # tap rip-up abandon rule (docs/rip-up-reroute.md)
    ripup_blocker_select: str = 'count'     # which blocker the rip-up ladder rips first
    max_setback_angle: float = 45.0  # degrees
    routing_clearance_margin: float = 1.0  # diff-pair via spacing only: track-to-via distance multiplier (1.0 = min DRC)
    hole_to_hole_clearance: float = 0.20  # mm - drill-to-drill fab floor
    hole_to_hole_own_net: float = None    # two vias of one net, where the board's rules say
    board_edge_clearance: float = 0.0    # mm - clearance from board edge (0 = use clearance)
    same_net_pad_clearance: float = -1.0  # mm via to same-net pad (> 0 = no via-in-pad; -1 = allowed)
    proximity_heuristic_factor: float = 0.0  # proximity-aware heuristic (0 = off; the CLIs pass 0.02)
    ripped_route_avoidance_radius: float = 1.0  # mm - radius around ripped route corridors
    ripped_route_avoidance_cost: float = 0.1    # cost for routing through ripped corridors

    # Layers
    layers: List[str] = ['F.Cu', 'B.Cu']
    layer_costs: List[float] = []    # per-layer cost multipliers (route.py fills 1.0 for 4+ layers, else F.Cu=1.0/others 3.0)

    # BGA zones
    bga_exclusion_zones: List[Tuple[float, float, float, float]] = []

    # Stub proximity
    stub_proximity_radius: float = 2.0   # mm
    stub_proximity_cost: float = 0.2     # mm equivalent
    via_proximity_cost: float = 10.0     # multiplier for vias near stubs

    # BGA proximity
    bga_proximity_radius: float = 7.0   # mm from BGA edges
    bga_proximity_cost: float = 0.2      # mm equivalent

    # Track proximity (same layer)
    track_proximity_distance: float = 2.0  # mm
    track_proximity_cost: float = 0.0      # mm equivalent (0 = disabled)

    # Pairwise keep-away between net groups (#1146)
    keep_away: Tuple[str, ...] = ()        # 'AGG:VICTIM:GAP[:adjacent]' rules
    keep_away_free: float = 1.5            # mm around the routed net's own pads
    keep_away_cost: float = 0.5            # mm equivalent per cell (0 = report only)

    # Vertical track alignment (cross-layer attraction)
    vertical_attraction_radius: float = 1.0  # mm
    vertical_attraction_cost: float = 0.0    # mm equivalent bonus

    # Direction
    direction_order: str = "forward"     # forward or backward

    # Differential pairs
    diff_pair_gap: float = 0.101         # mm between P and N
    diff_pair_centerline_setback: float = None  # mm in front of stubs (None = 2x P-N spacing)
    min_turning_radius: float = 0.2      # mm for pose-based routing
    max_turn_angle: float = 180.0        # degrees, prevents U-turns
    stub_layer_swap: bool = True         # enable stub layer switching optimization
    gnd_via_enabled: bool = True         # place GND vias near signal vias
    target_swap_crossing_penalty: float = 1000.0  # penalty for crossing assignments
    crossing_layer_check: bool = True    # only count crossings on same layer

    # Length matching
    length_match_groups: List[List[str]] = []  # groups of net patterns to match
    length_match_tolerance: float = 0.1        # mm - acceptable length variance
    meander_amplitude: float = 1.0             # mm - height of meander perpendicular to trace
    meander_spacing: float = 2.0               # arm pitch, in multiples of the net's track width
    diff_chamfer_extra: float = 1.5            # chamfer multiplier for diff pair meanders
    diff_pair_intra_match: bool = False        # match P/N lengths within each diff pair

    # Time matching (alternative to length matching)
    time_matching: bool = False                # match propagation time instead of length
    time_match_tolerance: float = 1.0          # ps - acceptable time variance

    # Debug
    debug_lines: bool = False
    verbose: bool = False
    debug_memory: bool = False

    # --quick LEVEL: 0 = route to ship, 1 = review, 2 = seed judge
    quick: int = 0
```

## Parameter Guidelines

### Via Cost

The `via_cost` parameter controls how much the router penalizes layer changes:

| Value | Effect |
|-------|--------|
| 0-25 | Many vias, shorter paths |
| 75 | More vias, a little less track |
| 120 (default) | Few unnecessary vias |
| 200+ | Fewer still, longer paths |

A via is worth 12 mm of track. Over 650 boards, each routed whole by `autoroute.py`
both ways, 120 instead of 75 took 8.6 % fewer vias of signals and a quarter fewer nets
with more than four of them, for 1.9 % more track; as many nets stayed open, and it took
as long (#2283). Do not lower it for BGA escape routing: 25 lost on a corpus that
includes BGA escape boards (#586).

All cost knobs (via cost, proximity costs, the cross-layer attraction bonus, the lane price) are calibrated at a 0.1mm
reference grid and scale internally so the cost per mm of path is the same at any
`--grid-step` - changing the grid resolution does not change what the router optimizes for.

### Heuristic Weight

Controls A* behavior:

| Value | Effect |
|-------|--------|
| 1.0 | Optimal paths (slower) |
| 2.3 (default) | The corpus dose-response peak (#586) -- measured, not intuitive |
| 2.5+ | Faster but may miss tight routes |

### Grid Step

Smaller grid steps allow finer routing but increase computation:

| Value | Use Case |
|-------|----------|
| 0.05 | Fine-pitch BGAs, tight clearances |
| 0.1 (default) | General purpose |
| 0.2 | Fast routing, less detail |

### Layer Costs

The `--layer-costs` parameter controls per-layer routing preferences. Higher costs make the router avoid that layer:

| Value | Effect |
|-------|--------|
| 1.0 | No penalty, layer used freely |
| 3.0 | Moderately avoided (3x cost per grid step) |
| 10.0+ | Strongly avoided, used only when necessary |

**Defaults** (`route.py`, by the number of routing layers; `route_diff.py`
uses 1.0 on every layer):
- 4+ layers: 1.0, but more on an inner layer that is a plane (its pours cover half
  the board or more), because every track across a plane cuts it: 3.0 where a
  ground is among them, 2.5 where they are supplies' alone
  (`routing_config.default_layer_costs`)
- Up to 3 layers: F.Cu=1.0, the others 3.0 (prefer the top layer for cleaner assembly)

A negative value (e.g. `-1`) forbids the layer: it stays an obstacle and
through-vias may span it, but no track is placed on it.

**Example:** To keep signals on F.Cu and only use B.Cu when necessary:
```bash
--layers F.Cu B.Cu --layer-costs 1.0 5.0
```

**One value per routing layer, in `--layers` order** (for `route.py` with
`--layers` omitted, one per board copper layer; for `route_planes.py`, one per
entry of its `--layers`, default `F.Cu` + plane layers + `B.Cu`). The copper
layers a run does not route on are appended after them as FORBIDDEN
obstacles, so a list of any other length is refused (`ERROR: --layer-costs
needs one value per routing layer ...`) rather than shifted onto the wrong
layers: `--layers F.Cu B.Cu --layer-costs 1.0` on a 4-layer board used to
forbid the requested `B.Cu` and leave the unrequested `In2.Cu` routable.
`route.py`, `route_diff.py`, `route_planes.py`, `repair_planes.py` and
`bga_fanout.py` all refuse it. In the GUI the Layer Costs field is empty by
default, which takes the defaults above; it takes one value per copper layer or
one per selected layer, and each tab places them on its own layers by name.

### Stub Proximity

Penalizes routes that pass near unrouted stubs:

```
Cost = stub_proximity_cost * (1 - distance/stub_proximity_radius)
```

This encourages routes to avoid blocking future routing paths.

## Layer Configuration

### Standard 4-Layer Stack

```bash
--layers F.Cu In1.Cu In2.Cu B.Cu
```

### 2-Layer Board

```bash
--layers F.Cu B.Cu
```

### 6-Layer with Ground Planes

```bash
# Skip In1.Cu and In4.Cu (ground planes)
--layers F.Cu In2.Cu In3.Cu B.Cu
```

## Example Configurations

### BGA Fanout (Dense, Many Vias)

```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net-(*)" \
    --ordering inside_out
```

Leave the via cost, heuristic weight and stub proximity at their defaults
(120, 2.3, 0.2): a lower via cost or heuristic weight measured worse across
the corpus (#586), and the stub penalty is near-optimal as shipped (#584).

### Long Routes (Few Vias)

```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net-(*)" \
    --ordering mps
```

`--via-cost` is the knob that trades path length for vias: raising it above
the default 120 buys fewer vias with longer routes, lowering it the reverse.
The default is the corpus-measured setting, so compare a changed value
against a default run on the same board before keeping it.

### Differential Pairs (LVDS)

```bash
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*" \
    --diff-pair-gap 0.1 \
    --track-width 0.1 \
    --clearance 0.1 \
    --no-bga-zones
```

### Fast Routing (Large Boards)

```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net-(*)" \
    --grid-step 0.2
```

A coarser grid is the speed lever. Keep `--heuristic-weight` at 2.3 (lower
is slower, not faster) and `--max-iterations` at its default: a smaller
budget fails long routes instead of finishing them sooner.

### Fine-Pitch BGA

```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net-(*)" \
    --grid-step 0.05 \
    --track-width 0.1 \
    --clearance 0.1 \
    --via-size 0.25 \
    --via-drill 0.15
```

These are the advanced fab rung. A value below the physical fab floor is
pinned up to it with a warning (see *Floor enforcement* under
[Fab Tier Options](#fab-tier-options)); pass `--fab-overrides` to declare a
fab that can go smaller.

### Power and Signal Mixed (Wider Power Tracks)

```bash
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "*" \
    --power-nets "*GND*" "*VCC*" "*VDD*" "+*V" \
    --power-nets-widths 0.5 0.4 0.4 0.3 \
    --track-width 0.2 \
    --clearance 0.2
```
