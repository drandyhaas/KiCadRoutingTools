# Power Net Analysis

Identify power nets and determine appropriate track widths for routing.

## Overview

Power nets (GND, VCC, etc.) typically require wider tracks than signal nets to handle higher currents. This document covers two approaches:

1. **Manual patterns** - Specify net patterns and widths via CLI
2. **AI-powered analysis** - Use the `/analyze-power-nets` skill for datasheet lookup and component analysis

A board whose net classes already size its power nets needs neither: when `--track-width` is omitted, every net routes at its own net class's track width (and any `.kicad_dru` `track_width` rule that matches it), so a `Power` class drawn at 0.5 mm routes at 0.5 mm. `--power-nets` is for the nets the classes do not size, and outranks the class width for the nets it names.

## Command-Line Options

| Option | Default | Description |
|--------|---------|-------------|
| `--power-nets` | - | Glob patterns for power nets (e.g., `"*GND*" "*VCC*"`) |
| `--power-nets-widths` | - | Track widths in mm for each pattern (must match length) |
| `--neckdown-length` | 2.5 | Narrow track length from the pad on a necked-down power route (mm) |
| `--neckdown-taper-length` | 0.5 | Narrow-to-wide width taper (mm, 0 = abrupt) |
| `--no-power-tap-neckdown` | off | Disable the narrower retry (width ladder and neck-down) of failed wide power routes |

The plugin's Route tab has the same fields (Power Nets, Power Widths, and the "Power route neck-down" checkbox).

```bash
# Route with wider tracks for power nets
python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net*" \
  --power-nets "*GND*" "*VCC*" "+3.3V" \
  --power-nets-widths 0.4 0.5 0.35
```

This routes:
- Nets matching `*GND*` with 0.4mm tracks
- Nets matching `*VCC*` with 0.5mm tracks
- Nets matching `+3.3V` with 0.35mm tracks
- All other nets at the run's track width (`--track-width`; omitted, each net's own net-class width, where an unclassed net takes the Default class's, else 0.3mm)

Patterns are matched in order - first matching pattern determines the width. Obstacle clearances automatically adjust for wider power traces.

**Note:** Power net widths are automatically enforced to be at least the run's base track width (`--track-width`, else the Default net class's). This prevents accidentally specifying power widths smaller than signal widths.

**The widths asked for are measured, not graded.** Each `route.py` step (and the GUI's routing tab) records the widths it was given in the output's `kicad_routing_tools` records (`power_widths`, net name -> mm), and `board_score.py` measures every recorded net against them with no flag: copper narrower than the request is reported in `net_widths.requested_under` (and on a `REQUESTED POWER WIDTHS` line), except a pad neck -- copper within the router's pad-entry zone of a narrower pad of its own net, at no less than that pad's short side -- which is excused and listed per net (`pad_neck_allowed_mm`). It is not counted in `blocking`: the router narrows a power route where its width does not fit and discloses it, so a request is what it aimed for. A width a net must have goes in `--net-min-widths`, which is graded (with the same pad-neck allowance) and outranks the record. A net class's own `track_width` is a drawing default, not a spec: the router honours it and discloses copper under it, and nothing grades it.

**Fanout stubs come first.** `qfn_fanout.py` takes `--power-nets`/`--power-nets-widths` too, and lays a
power net's SURFACE stub at that width where it fits (#1318); its via-drop stub (the under-pad escape, and
the interior pads a stub run's `--nets` selects) is always drawn at `--width`. `route.py` keeps fanout copper
as it finds it, so a stub drawn narrow ships narrow. The fanout names each such stub on a net that reads as
power or ground in its `JSON_SUMMARY` `power_stubs_at_width` (#1743; see `py_router/qfn_fanout/README.md`).

## Neck-Down for Failed Power Routes

A wide power track sometimes cannot fit where it matters most - escaping a fine-pitch pad,
or threading a congested region. When a power route (a 2-pad route, a multipoint main
connection, or a tap edge) fails at its power width, the router automatically retries it
narrower, on a ladder of half, a quarter, ... of the power width down to the layer's default
track width, and keeps the widest width that routes:

- An edge whose ends are at most 10 mm apart (`SHORT_POWER_EDGE_MM`) walks the ladder from
  the top (#180).
- A longer edge is retried at the default width first. If that does not route either, the
  edge fails there, and rip-up reads both attempts' frontiers (#1400). If it routes, the
  widths between are tried, widest first (#1983): a 2 mm trunk through a gap that passes
  1 mm but not 2 mm ships at 1 mm there, not at the default width. The log names the net, the
  edge's span and the width reached -- `Wide power route blocked on +12V: long edge spanning
  19.00mm routed at 1.0000mm (down from 2.0000)`, or `... routed at the 0.2500mm neck width
  (down from 2.0000; 1.0000, 0.5000mm did not route), neck-down` when only the default
  width routes. Each width between is one more search, and it runs only on an edge the
  default width has already routed.

Except under `--escalation fab`, no width on the ladder goes below the net's own
`track_width` rule minimum on a layer (its `.kicad_dru` rule or the Board Setup minimum,
#2084): where that minimum is above the default width, it is the bottom of the ladder on
that layer, for short and long edges alike.

The width reached is where the route narrows, not the width of all of it. The result is
laid out with neck-down widths, the "narrow width" below being the width reached:

- Segments within `--neckdown-length` (default 2.5mm) of a pad endpoint are laid at the
  pad-entry width -- the power width capped at that pad's short side -- wherever it fits, and
  at the narrow width only where it does not (#1318). Whether it fits is measured exactly
  against the neighbouring pads, tracks and vias where the routing grid would refuse it (the
  grid rounds, so it refuses some pin entries that clear); near the board edge, a bare drill
  hole, a keep-out or a filled copper graphic the grid's answer stands. An end on a via or a
  track takes the power width there. They used to stay at the default width whole, fit or not, so a short edge
  (a 1 mm pin-to-pin run, a 1.2 mm drop to a via at a 0.5 mm-pitch LQFP) shipped narrow end to
  end.
- Farther segments return to the power width wherever the wide clearance actually fits;
  a mid-route pinch stays narrow while open stretches go wide.
- Each narrow/wide transition gets a stepped width taper (`--neckdown-taper-length`,
  default 0.5mm, 4 steps; set 0 for an abrupt width change).

Disable the feature with `--no-power-tap-neckdown` (CLI) or the "Power route neck-down"
checkbox under the Power Widths field in the plugin. The narrowed sections are short pad
escapes, so the current-carrying impact matches a hand-routed neck-down.

Under `--escalation off` (the GUI's Escalation `off`) the neck-down is bounded to the pad
entry (`routing_defaults.PAD_ENTRY_NECK_MM`, 2 mm): a failed wide edge whose pads are at
most 2 mm apart retries narrower when the narrow route is at most 2 mm long, and a
via-to-pad tap drawn narrower than the net's width is refused past the same length. A
longer edge (or a short one whose narrow route is longer) is routed in two legs (#1452):
at the power width to a landing near the pin, then at the default width into it, kept only
when that narrow leg fits the pad-entry zone -- which under `off` is the allowance less the
taper (`--neckdown-length` capped at 2 mm minus `--neckdown-taper-length`), so the zone and
its taper together stay within 2 mm at each pad. The trunk keeps the power width and only
the pin entry narrows. When no such route exists the edge fails at the power width rather
than shipping a thin trunk, and the log says so: `Neck-down refused (--escalation off)`
with the edge's span, and a hint naming the allowance instead of advising a smaller track.

## Trunk First: Pads That Carry No Current

A power net's width request is for its current, and not every pad on the net
carries any: a current-sense input, a divider's top, a pull-up, an enable tied
to the rail. For a power net asked wider than the layer's routing width, the
route step judges each pad by the same power analysis the `/analyze-power-nets`
skill runs (`py_router/power_paths.py`, which `py_tools/analyze_power_paths.py`
re-exports -- one source, no second heuristic):

- the multipoint MST is built over the pads that carry current first (the
  TRUNK), each trunk edge landing on such a pad, and the trunk is routed at the
  net's width before anything else of the net;
- a component whose every pad carries none hangs off the trunk as a BRANCH,
  routed after it at the net's default width (its class's, else the layer's),
  and no trunk edge launches from branch copper;
- the `power_widths` disclosure (and `board_score`'s `requested_under`)
  measures branch copper apart, as `branch_mm`, and never counts it under
  width. Branch copper is found on the shipped board (`routing_common.
  branch_segment_ids`): the copper whose every path leads only to such pads.

When unsure, a pad carries current. A pad carries none only when the analysis
says so: a SHUNT part (a resistor, a filter cap) whose other nets carry no
current; a pin the board types as a signal pin (an `input`, `output`,
`bidirectional` ... pintype whose pin function names no supply or ground); or a
pad of a part the agent classified whose named nets leave it out. A pad with no
pin metadata, a pass-through or an unknown part always carries current, and so
does a pull-up to such a pad. On a board with no pin metadata the automatic
classification therefore decides little; the skill's classification decides
the rest: its last step records it in the board's records (`power_roles` and
`net_current_ma` in `kicad_routing_tools`, carried down a chain by the
project copy), and every route step reads it. Each judged pad is named in the
log: `Power trunk first: N pad(s) carry no current ...`.

## No Tracks Beside a Pour

A route step lays a poured net's tracks where the pour is cut at the time;
later copper (a straightened staircase, a rip) can open the pour again, and the
board would then ship tracks under the asked width that only crowd a pour
already joining their ends. At the end of every route step (both fronts, on
the board it ships) `pcb_modification.prune_pour_redundant_tracks` removes the
runs of track this step laid on a layer where their net pours, inside that
pour, whose removal leaves the net joined exactly as before -- held to the
joins KiCad's fill is sure to make (#1581: KiCad's own fill when installed,
else a conservative model), never to a pour that is not really there. Input,
locked and sense-held copper is never removed. The log says
`Pour-redundant tracks (end of run): removed N segment(s) ...`.

Two rules keep it from opening what the plane finalize joined:

- **Graded on the fill without the track.** Every model the removal is held
  to is the fill of the board *without* the copper it takes -- the fill the
  finalize reads when it finds a pad on a pinched fill island and ties it by
  track. Where a higher-priority pour of another net covers the track's path,
  that pour is carved round the track, and the carved corridor is fill of the
  track's own pour along it: on the board that still has the track, the
  track's own corridor joins its ends. Without it the higher pour fills the
  corridor and the pad is cut off again.
- **Never the plane finalize's copper.** The step records its board's copper,
  by value, as the finalize begins and ends, after the reconciliation and
  before its end-of-run passes; what the finalize lays (its pad repair, region
  joins, oracle welds), what the reconciliation lays on the nets the finalize
  handed it in custody, and what the re-audits after it lay is never taken.
  The log line adds `kept the N the plane finalize laid`.
- **Necks don't count.** A removal also holds only where the pour joins the
  track's ends with one more routing channel (the step's clearance plus half
  its track width) carved beside every foreign item: in a via field the pour
  joins through necks between the vias, and a later step's route through the
  corridor a pruned track leaves severs them.
- **Nothing while the step leaves a net open.** No track is pruned in a step
  that leaves one of its own nets (its `--nets`) open -- a single net not
  joined, a multipoint net's pads short -- since a later step routes it
  across the pour. The log says which nets held it back.

## AI-Powered Power Net Analysis

Use the `/analyze-power-nets` Claude Code skill for AI-powered datasheet lookup and component analysis. This is the recommended approach as it catches mislabeled power pins and provides current-based track width recommendations.

### When to Use AI Analysis

- You need to identify all power nets in a board
- You need current-based track width recommendations
- KiCad symbols have missing or incorrect pintype annotations
- You're working with unfamiliar components

### How to Invoke

```
# Ask the AI to analyze your board
Analyze the power nets in kicad_files/my_board.kicad_pcb and recommend track widths

# Or invoke the skill directly
/analyze-power-nets kicad_files/my_board.kicad_pcb
```

In the plugin, the **Ask AI** button beside the Power Nets field runs the same skill headless and fills the Power Nets and Power Widths fields from its recommendation.

### What the Skill Does

1. **Auto-classify obvious components** - Resistors, capacitors, inductors, ferrite beads, fuses, LEDs are classified automatically
2. **Identify unknowns** - Components that need datasheet lookup (ICs, connectors, transistors, diodes)
3. **Datasheet lookup** - Uses WebSearch to look up datasheets for unknown components
4. **Component classification** - Determines each component's role:
   - POWER_SOURCE: Regulators, power input connectors
   - CURRENT_SINK: ICs that consume power (MCUs, CPLDs, FPGAs)
   - PASS_THROUGH: Series elements (inductors, ferrite beads, fuses, power switches)
   - SHUNT: Decoupling capacitors, pull-up resistors
5. **Trace power paths** - Traces current flow from sinks back to sources
6. **Width recommendations** - Calculates track widths from the IPC-2221 chart fit and estimated current (see the note under Track Width Guidelines: this is 2221, not 2152)

### Why AI Analysis Helps

Many KiCad symbols have incorrect pintype annotations. Common mislabeling patterns:

| Actual Function | Often Mislabeled As | Examples |
|-----------------|---------------------|----------|
| PLL power supply | `passive` | VDDPLL, PLLVDD |
| Analog power | `input` | VCCA, AVDD, VDDA |
| Analog ground | `input` | VSSA, AGND, GNDA |
| Reference voltage | `input` | VREF, VRH, VRL |
| Core power | `passive` | VDDCORE, VCORE |
| Regulator input | `input` | VIN, IN |

**Example:** The MCF5213's VDDPLL pin is often marked as "passive" in KiCad symbols, but the [NXP datasheet](https://www.nxp.com/docs/en/data-sheet/MCF5213EC.pdf) shows it's the PLL power supply requiring filtered 3.3V.

### Example Output

```
## Power Net Analysis for my_board.kicad_pcb

### AI-Classified Components
| Ref  | Value   | Role          | Current | Notes |
|------|---------|---------------|---------|-------|
| J201 | JACK_2P | POWER_SOURCE  | 1000mA  | DC power input |
| U102 | MCF5213 | CURRENT_SINK  | 200mA   | ColdFire MCU |
| VR201| LT1129  | POWER_SOURCE  | 700mA   | 3.3V LDO output |

### Power Paths Traced
  TB201 (power input) -> SW_ONOFF201 -> F201 -> VR201 -> +3.3V -> U102 (MCU)

### Recommended Power Nets
| Net Name | Width | Reason |
|----------|-------|--------|
| Net-(TB201-P1) | 0.5mm | Power input path |
| Net-(F201-Pad1) | 0.5mm | After fuse |
| +3.3V | 0.5mm | Main rail, 500mA total |
| /VDDPLL | 0.3mm | PLL supply, 10mA |

### Routing Command
--power-nets "GND" "+3.3V" "/VDDPLL" "/VCCA" "Net-(TB201-P1)" --power-nets-widths 0.5 0.5 0.3 0.3 0.5
```

## Track Width Guidelines (IPC-2221)

Use these guidelines to select appropriate track widths based on expected current.

These come from the **IPC-2221** current-carrying charts (`I = k × ΔT^0.44 ×
A^0.725`), which this project labeled IPC-2152 in several places until #489 §6.
IPC-2152 is the later standard and reverses 2221's 2× derating of *internal*
layers, so the widths below are conservative for inner-layer routing. The
recommended column already carries safety margin over the bare formula.

| Current | 1oz Cu, 10C rise | 1oz Cu, 20C rise | Recommended |
|---------|-------------------|-------------------|-------------|
| <100mA  | 0.15mm (6 mil)    | 0.10mm (4 mil)    | 0.25mm      |
| 100-500mA | 0.25mm (10 mil) | 0.20mm (8 mil)    | 0.35mm      |
| 500mA-1A | 0.40mm (16 mil)  | 0.30mm (12 mil)   | 0.50mm      |
| 1-2A    | 0.60mm (24 mil)   | 0.45mm (18 mil)   | 0.60mm      |
| 2-5A    | 1.00mm (40 mil)   | 0.75mm (30 mil)   | 1.00mm      |
| >5A     | Use planes        | Use planes        | Plane       |

### General Recommendations

- **Ground nets**: Use widest practical width (0.4-0.5mm) or copper planes
- **Main power** (3.3V, 5V): 0.35-0.5mm depending on total load
- **Low-current supplies** (VREF, PLL): 0.25-0.3mm
- **Regulator outputs**: Size for max output current + margin
- **Regulator inputs**: Same width as output (input current = output current + quiescent current)

### Special Considerations

- **Analog supplies** (VCCA, VDDA): Route with star topology from main supply, use ferrite bead isolation
- **PLL supplies** (VDDPLL): Keep traces short to filter components, use LC filtering
- **Analog ground** (GNDA, VSSA): Separate star-ground connection, may need isolation from digital ground

### Related: GND Return Vias for Signal Integrity

When using GND planes, signal vias that transition between layers need nearby GND return vias
for proper return current paths. Use the `/find-high-speed-nets` skill to identify which signals
need this, and `route_planes.py --add-gnd-vias` to place them (with GND poured on two layers). See
[GND Return Via Placement](route-plane.md#gnd-return-via-placement) for details.
