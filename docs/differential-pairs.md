# Differential Pair Routing

This document describes how the router handles differential pairs, including P/N pairing, centerline routing, and via placement.

## Overview

Differential pairs are routed using a **centerline + offset** approach with **pose-based A* routing**:

1. **Setback position finding** - Find clear launch positions in front of the stubs, over a ladder of setback distances, each scanned at 9 angles (0°, ±max/4, ±max/2, ±3max/4, ±max)
2. **Pose-based centerline routing** - Route using orientation-aware A* with Dubins path heuristic
3. **Path simplification** - Remove collinear points and in-place turns for cleaner geometry
4. **P/N offset generation** - Create P and N paths as perpendicular offsets from centerline
5. **Via handling** - Add approach/exit tracks at layer changes to keep P/N parallel

The pose-based approach treats routing as searching through (x, y, θ) space, ensuring routes properly respect entry/exit angles at pads. Every piece of both tracks runs at 0, 45 or 90 degrees, their ways from the pads to the coupled run included.

A pair is routed before the single nets, and no later step moves it. So the step takes care that it [leaves the other nets a way](#a-pair-leaves-the-other-nets-a-way).

## Identifying Differential Pairs

Every step asks the same function which nets of a board are pairs: the pair step, the fan-outs, the bus step, the autorouter's plan, the checks and the plugin's tabs. What tells a pair, in this order:

1. **The board's record.** The skill [`/identify-diff-pairs`](claude-skills.md#identify-diff-pairs) finds the pairs by the pins they go to, as the datasheets have them, and records them on the board ([the kind `pair`](circuit-record.md#the-kinds)). Then exactly those are pairs, whatever their nets are called.
2. **Their names**, where nothing is recorded: the table below, less the nets that are [no pair for all their names](#no-pair-for-all-their-names).
3. **A net class that holds nothing but pairs**, the P or N anywhere in the names (`IO_L10_P_35` and `IO_L10_N_35`): whoever made it has said so.
4. **[Their names and their pins together](#pairs-by-names-and-pins)**, where the sign does not stand at the end of the names.
5. **A clock or a strobe and its complement**: `CK` and `~{CK}`, or `CK0` and `CK#0`, between the same two parts.

`python3 py_router/list_nets.py board.kicad_pcb --diff-pairs` shows what comes of it.

The naming conventions:

| Convention | Example P | Example N |
|------------|-----------|-----------|
| `_P` / `_N` suffix | `LVDS_CLK_P` | `LVDS_CLK_N` |
| `_PX` / `_NX` indexed suffix | `FE_CLK_P0`, `FE_CLK_P1` | `FE_CLK_N0`, `FE_CLK_N1` |
| `_t` / `_c` suffix (case-insensitive) | `DQS0_t_A`, `CK_T` | `DQS0_c_A`, `CK_C` |
| `_tX` / `_cX` (no-separator channel) | `DQS0_TA` | `DQS0_CA` |
| `P` / `N` suffix (after a digit, `_` or capital) | `DATA0P`, `TXP` | `DATA0N`, `TXN` |
| `DP` / `DM` / `DN`, `DPLUS` / `DMINUS` (USB) | `USB_DP`, `USB_DPLUS` | `USB_DM`, `USB_DN`, `USB_DMINUS` |
| `+` / `-` suffix | `CLK+` | `CLK-` |
| `+` / `-` before an `_`-led suffix | `D+_L` | `D-_L` |

For the indexed `_PX` / `_NX` convention the trailing index is kept in the base
name, so each index pairs only with its own twin (`FE_CLK_P0` pairs with
`FE_CLK_N0`, never with `FE_CLK_N1`). For the `DP`/`DM`/`DN` USB convention, the
`P` half is positive and both `N` and `M` are treated as the negative half (so
`/USB_DP` pairs with either `/USB_DN` or `/USB_DM`).

KiCad auto-named nets such as `Net-(U12-USB_D+)` / `Net-(U12-USB_D-)` are
recognized too: the wrapping `Net-(…)` is peeled before the suffix is matched.

Pairing is suffix-style aware: nets only pair when both use the **same**
convention. For example `/CLK+` pairs with `/CLK-` but never with an unrelated
`/CLK_N` net, even though both reduce to the base name `/CLK`. This prevents
boards that mix conventions (e.g. an LVDS input pair `CLK+`/`CLK-` alongside a
single-ended inverted output `CLK_N`) from producing corrupted pairs.

### Pairs by Names and Pins

`SSTXP1` and `SSTXN1`, `USBDP` and `USBDM`, or KiCad's own `Net-(J1-D+-PadA6)` and `Net-(J1-D--PadA7)` follow none of these conventions. They are a pair all the same where two pins of one part are called the two of a pair (`D+` / `D-`, `TXP` / `TXN`, a clock) and the names of the nets differ in one polarity sign. Names alone are no reason (`CMP_DP_1` and `CMP_DM_1` are the outputs of two comparators), nor are pins that can be many things, an FPGA's for instance. One with less than 3 mm to go is left out: it is too short to be laid as a pair.

KiCad's own router looks at the names alone. Where it does not see such a pair, `list_nets.py --diff-pairs` gives the labels by which it would.

KiCad's router also pairs `GP12` with `GN12` and `GPIO-P1` with `GPIO-N1`, where a number follows the sign directly. `list_nets.py --diff-pairs` lists such nets at its end, under "KiCad's own router pairs these by their names, route_diff.py does not". That is no statement about them: of 128 on seven boards the designers had drawn 72 as pairs. `/identify-diff-pairs` looks in the parts' datasheets which of them are, and for pairs that no name tells.

### No Pair, for All Their Names

A `+` and a `-` are how the poles of a supply are called as well. Laid as a pair, as narrow as a fast one and side by side, such lines carry their current badly or are held together for nothing. So two nets named as a pair are none where

- a pin that is typed and called a supply's stands on them (`V+`, `VS-`, `VIN`),
- a battery, a relay or a loudspeaker stands on them, or they are called a battery's (`BAT+`, `PACK-`, `CELL2+`),
- they come from two numbered outputs of one driver (`OUT1` and `OUT2`): a motor's or a coil's winding; the driver of a pair names the side on its pins (`OUT+`, `TXP`),
- a capacitor lies across the two and only one other part stands on them: a chip's own capacitor, of a charge pump for instance,
- a resistor of an ohm and less joins the two: they are the two sides of one that a [current is measured by](current-sense-lines.md) (`IN+` and `IN-` of a supply),
- their pins hold a level each: `VRP` / `VRN`, by which a bank of an FPGA calibrates its outputs, and `FBP` / `FBN`, by which a converter senses its own,
- they are the two ends of a crystal. (A terminal called `X1` is none: [what tells one](crystals-and-antennas.md).)

Each is named with its reason, by the lister, the pair step, the autorouter, and in the line below the list of the plugin's Differential tab. Its nets are routed as single lines, as wide as their class or their role asks. To have two such nets laid as a pair after all, name them (`--nets BAT+ BAT-`; a pattern such as `*` does not do), or put the board's pairs on record.

## Usage

Use `route_diff.py` for differential pair routing. All nets specified are treated as differential pairs:

```bash
# Route a specific diff pair
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds_rx1_11*"

# Route with debug visualization
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds_rx1_11*" \
    --debug-lines

# Route all LVDS nets with custom gap
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*" \
    --diff-pair-gap 0.1 \
    --diff-pair-centerline-setback 1.5

# Keep diff pairs out of a keepout polygon drawn on a User layer (issue #27)
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*" \
    --keepout --keepout-layer User.2

# 4+ layer board: pass EVERY copper layer (issue #116)
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*" \
    --layers F.Cu In1.Cu In2.Cu B.Cu
```

The pairs among them are found [as above](#identifying-differential-pairs).

A `--nets` (or positional) pattern token may list several patterns separated by
commas, e.g. `--nets "/DVI_CK_P,/DVI_CK_N"`; the token is split so each pattern
is matched on its own rather than as a single glob containing a comma (which
would match nothing). A token that is a net's name as it stands, commas in its
sheet's name included, is left whole. `route_diff.py` also warns loudly about any pattern that
matches no real net on the board, instead of silently dropping it (issue #143).

**Escape layers (4+ layer boards):** `--layers` defaults to `F.Cu B.Cu` only.
When a pair was escaped onto an INNER layer by `bga_fanout.py`, `route_diff.py`
can only launch from those escaped stubs if that inner layer is in `--layers` —
omitting it strands the inner-layer stubs and silently drops those pairs
(butterstick: 8/40 pairs without, 22/40 with the full layer list). Pass the same
copper-layer list you gave `bga_fanout.py`; drop `--layers` only for true 2-layer
boards (issue #116).

Differential pairs respect user-drawn keepout polygons (`--keepout`, default layer
`User.2`), KiCad native keep-out rule areas (`(zone … (keepout …))`, honoured
automatically) and net-filtered keep-outs declared by `disallow` rules in the
board's `.kicad_dru` (#1278). See [configuration.md](configuration.md#keepout-zone-options) for details.

## Centerline Routing

### Endpoint Detection

The router finds paired P/N endpoints by:

1. Getting free ends of P and N stub groups
2. Finding closest P-N pairs on the same layer
3. Designating one pair as source, other as target

### Setback from Stubs

The centerline starts a configurable distance ("setback") in front of the stubs, in the direction the stubs are pointing:

```
Stub tips:  P---o       o---P
                 \     /
Centerline:       o---o
                  ^
                  Setback distance (diff-pair-centerline-setback)
```

The centerline endpoints are positioned:
- At the midpoint between P and N stub tips
- Offset by the setback distance in the stub direction

### Bare-Pad Endpoints (No Fanout Stubs)

When a pair connects directly to bare SMD pads (no stub segments, e.g. SOIC
pins or a termination resistor), there is no stub direction to derive the
setback from. In that case the router synthesizes an escape direction:

1. Perpendicular to the P-N pad axis
2. Pointing away from the owning component's pad centroid (so pin-row pads
   escape away from the chip body)
3. For symmetric parts (e.g. a 2-pad resistor), pointing toward the other end
   of the route
4. If the pair cannot leave straight on the chosen side, the opposite side is
   tried, from the end of the pads there, and only then a launch sideways

The pair sets out from the end of its pads on that side, however long they are. On
a layer where the pads have no copper, reached through a via in them, it sets out
from the via.

Additionally, the pair's **own pads** are added as obstacles for the
centerline (`add_diff_pair_own_pads_as_obstacles`), since the pair's nets are
otherwise excluded from the obstacle map and the offset P/N tracks could cross
the partner polarity's pad mid-route. Capsule-shaped corridors from each
pad-pair center out past the setback position, which is counted from the end of
the pads, stay open so the route can still reach its endpoints and fan out to the
pads. The straight line between the two pads is closed while the pair is routed,
on their layer: with both sides open a way could lead through between them, one
track over the other's pad, and round again.

### Bare-Pad Target on a Different Layer (Connector Fanout)

When the target is a bare outer-layer pad (F.Cu/B.Cu) with no stub and the
pair's source copper is on a different layer, the surface approach can be
blocked - e.g. a connector pin in the **front row of a 2-row header** is boxed
in between the board edge and the tall back-row pads, so an inner-layer pair
can't reach it through the surface channel. The upfront layer-swap pass handles
this with a **bare-pad target swap**: it drops a through-via on each pad and
grows a short stub on the source layer (aimed toward the source), turning the
bare pad into a stub the router lands on while the via carries the connection
back to the pad's outer layer. Where more than half of the source layer is shut
round the pad, the stub goes on the most open layer instead. See the layer-optimization options in
[configuration.md](configuration.md#layer-optimization-options).

### Multi-Point Differential Pairs

A diff pair cannot tap onto the middle of an existing pair of tracks - the
tapping leg's P/N tracks would have to cross the existing pair. So pairs with
3+ pad-pair terminals (e.g. connector -> termination resistor -> IC pins) are
routed as a **chain** of 2-point legs (`diff_pair_multipoint.py`):

1. The pair's pads are grouped into (P pad, N pad) terminals by nearest
   matching (connector pins, IC input pairs, termination resistors). A pad of
   a declared Kelvin sense branch (a `sense:` group, #1279) is never a
   terminal; it joins its net at the branch's join pad.
2. Terminals are ordered as the shortest open chain. Each terminal has only
   two usable sides (the +/- directions of its escape axis), so the topology
   must be a path, not an MST tree. Orderings whose interior terminals have
   both neighbors on the same side of the escape axis are penalized (they
   force a wrap-around leg).
3. Legs are routed sequentially. A continuation leg leaves a shared terminal
   on the **opposite side** from the leg that arrived - the chain passes
   "through" the pads. It sets out from the terminal's own pads, or from the end of
   a fan-out stub that stood on them before the chain, never from copper the chain
   has laid. The forced side gets a connector corridor exemption in
   the obstacle map (own pads AND the previous leg's tracks). So the leg that comes
   to a terminal in the middle is asked first for the side away from the next one,
   and where P and N would arrive the wrong way round there, from the other side of
   its own pads as well. A leg's map holds the pads and stubs of the nets still to
   come as for one track, and the check after the search sees exactly what is too
   near for the pair, at KiCad's own tolerance. Where that refuses a way of the leg,
   the leg is asked for once more on a map that holds those nets as the pair needs,
   and the shorter way is laid.
4. Polarity is resolved per leg: connector flips at the fresh terminal, and -
   when polarity fixing is enabled - pad swaps at **chain-fresh terminals
   only** (each leg's far terminal; never a shared terminal, which already
   has a routed leg attached). Swap and flip candidates compete by routed
   length. If a chain attempt is ripped out, its pad swaps are undone too.
5. If a leg fails (unroutable, or its P/N tracks cross), the attempt's legs
   are ripped out and the next-best chain ordering is tried - the side
   constraints depend on routing order, so a reversed chain can succeed
   where the forward one wraps itself into a corner. If none is laid and a way was
   refused as in 3, all are tried once more on the maps that hold the nets still to
   come as the pair needs. A leg that takes a long way round ends its order too: one that
   asks for more than 1.25 times the track of two single lines straight from pad to
   pad, and at least 3 mm more for either line, a mm where its two lines run side by
   side counting once for both (the measure by which `match_lengths.py` names a line
   that took a long way round). Where no order does better, the least dear of these ways
   is laid all the same, unless it asks for more than a change of layer costs, a via a
   line, on top of the two single lines: they pay that too where something stands in
   their way.
   If no order is laid whole, one that lacks a leg shorter than what was laid of it
   is laid without it. The next route step joins that leg by single lines, as it does
   one that is electrically short:

   ```
   Leg 2 as a hybrid asks for 52.3 mm, two single lines for 6.2: not laid
   Leg 2 left to single lines (could not route)
   ```
6. If no chain finds a way, or none for one of its legs, not even after the stub switch below, and the
   failing leg is shut in (its search ended for want of room next to one of its
   ends, not of steps), the pair is asked for once more when every pair of the run
   has had its turn (`make_room`): as the board stands then, and if it is still
   shut in, the laid pair that shuts it in is taken up, this pair is
   laid, and the other right after it, with no taking up of its own
   (`_room_for_chain`; a pair of two terminals takes up what is in its way at its
   turn). Laid again, it pays no price for ground that nets have contested: no
   other net of the exchange is to come. Both or
   neither: all is put back where one of them has no way, or where their ways
   together ask for more than before, a mm counting twice where the lines do not run
   side by side; the pair, or the leg, that would be left counts as two single
   lines. Up to `--max-ripup` pairs are taken up
   for one:

   ```
   /DB, shut in at its turn, is asked for once more
   /DB is shut in: /DA taken up (17 blocked cells) for another try
   /DB laid first, then /DA: 51.6 mm asked for, 61.2 before
   ```

### Blocked-Terminal Stub Switch (Last Resort)

A multipoint chain whose terminal sits in a dense ball field can fail every
chain ordering: the terminal's escape stubs are walled in on their own layer,
and no coupled launch swath exists there. Before the pair is deferred to
single-ended, the router MOVES such terminals' escape stubs (own layer ≥45%
blocked nearby) onto the most-open other layer with the standard stub layer
switch, validated by `validate_swap`. The switch's pad via sizes itself down
the fab-tier ladder when the nominal via doesn't fit the field (see
[Configuration](configuration.md), "Layer Optimization Options"). Moving a
stub also removes the copper that boxed its coupled twin — the two USB twins'
F.Cu escapes are each other's nearest walls, so switching the pair's stubs
unboxes both at once. If the chain retry still fails, the switch is reverted
exactly.

### Electrically-Short Pairs (Single-Ended Deferral)

A coupled pair only earns its keep over an *electrically long* run. A leg
shorter than a few millimetres has no real coupled middle section — you spend
~1 setback fanning in and ~1 fanning out — so coupling buys nothing and only
tangles the pair through clustered connector pads (e.g. a USB connector's
D+/D-). Such legs are routed **single-ended** instead: the router defers them,
and the downstream `route.py` single-ended pass connects them as plain tracks.

A leg is electrically short when `min(P-run, N-run) < threshold`, where
(`diff_pair_min_coupled_length`):

```
threshold = max( 5 × setback,        # geometric: keep short fan-ins from tangling
                 3.0 mm )            # electrical: λ/10 at 5 GHz on FR4
setback   = centerline_setback (if set) else 4 × (track_width + diff_pair_gap)/2
```

- A **2-terminal** pair whose single leg is short is deferred whole.
- A **multi-point** pair defers short legs individually; if *every* leg is
  short the whole pair is left for single-ended.

For a 2-terminal pair a run counts the member's **own copper** (#1362): the
copper already on its pads (a fanout escape, a layer-swap stub) plus the
straight gap from that copper's free tips, the points the pair router launches
from (`member_run_mm`). A pair is deferred only when it is short both pad to
pad and along those runs. Escapes that lead away from the far terminal make a
pair long however close its pads are, and it is routed coupled from the escape
tips, where the single-ended fallback could join one member through its ball
via and the other along its escape. Copper only lengthens a run, so this never
defers a pair that the pad-to-pad test routes coupled. The log says
`Short pad to pad, but its own escape copper ...` when it applies.

Being short is not the only way a pair is left whole for single-ended: a
multi-point pair whose coupled chain cannot be routed at all is deferred as
the fallback (#165), and so is a 2-terminal pair whose coupled route failed.
Each such pair is listed in `single_ended_diff_pairs` with `pair_reports[]`
`outcome: "deferred"`, and its `failure_reason` says which: `electrically-short`,
`coupled-route-failed` (the multi-point fallback), or the 2-terminal pair's
own failure code. The end-of-run `Single-ended:` line and the GUI's completion
dialog count the deferred pairs by that reason.

**Narrowed to fit (#1742).** On a run with per-layer widths (`--impedance`, or a
stored impedance declaration), a 2-terminal pair whose coupled route failed and
whose members the single-ended member fallback then routed is tried once more,
coupled at a narrower width, before the run ships it single-ended. Its fallback
copper is lifted for the try and put back if no narrowed route is found, and every
other net of the run is already on the board, so the try can only replace this
pair's own single-ended members: it takes room from no other net, and the pair is
connected either way. Both members are narrowed together -- one width, on a
centreline map built for it -- from one grid step under the widest layer width down
to the fab floor, on each layer raised to what a rule of the board asks of a member
there, widest first; the first width that routes is kept. A pair that fits at no
width the rules allow is asked for as two lines side by side at its full width (the
last resort of a pair without a coupled middle, which on such a run waits until every
narrower width was tried). Where that is no cheaper than each line by itself it stays
single-ended, and the run names the rules (`width_held`
in its `pair_reports[]` record: `layers`, `min`, `rule`). Then every centreline edge where
the full-width pair fits goes back to the layer width: the full pair's centreline is
free there on the full-width map and both full-width members clear every foreign pad,
via and track. Where a full edge meets a narrow one each member steps across at the
narrow width, so P and N change width at the same point. The edges beside a via stay
narrow (the narrowed pitch places the vias). Where a graze neck narrows one member, the
partner beside it is drawn at that width too, and a width at which the two members
still do not change width in the same order along their path is skipped for the next
narrower one, so a narrowed pair ships matched. A narrower trace raises the
differential impedance, so each narrowed layer also narrows the P/N gap (#1747): to
the gap that holds the impedance target the layer widths were solved for at the
narrowed width (`impedance.differential_gap_for_impedance`), never below the gap
KiCad grades clean between P and N (the pair's net class, a rule binding P against N,
the run's clearance and the fab floor). The narrower pitch also lets a wider narrowed
width fit. A narrow trace's own impedance can hold the pair above the target even at
that floor (on one 4-layer stackup a 100 ohm microstrip pair narrowed from 0.41 mm to
0.21 mm is about 130 ohm at its 0.19 mm gap and still about 116 ohm at 0.09 mm), and a
pair whose gap is already its floor keeps it. Without an impedance target (widths from
a layer-scoped rule) the gap is kept. The pair is reported coupled, with
`narrowed_to_mm` in its `pair_reports[]` record -- and, per narrowed layer, the gap it
was built at (`narrowed_gap_mm`) and the impedance that reaches
(`narrowed_zdiff_ohm`) -- and each member's narrowed copper is
a `coupled pair narrowed to fit, both members` row in `design_rules` (measured on the
shipped copper, as the #1725 rows are), which `--strict-sizes` counts. A pair left
single-ended because it is electrically short, a multi-point pair and a pair with a
member the input already connects are not tried; a run without per-layer widths never
narrows a pair. A narrowed pair takes no centreline meanders in length matching
(regenerating its members from the centreline would lay it back at full width).

**Why the 3 mm absolute floor.** The geometric term alone (`5 × setback =
10 × (width+gap)` in the auto case) drops to only ~2 mm at tight pitch, which
is *below* the length at which coupling matters electrically. Below ~λ/10 at
the design's top frequency a pair is electrically short — SE vs coupled is
indistinguishable (no meaningful reflection, skew-induced common-mode, or
radiation difference). On FR4, `v = c/√εr_eff ≈ 145–173 mm/ns`
(stripline…microstrip), so at **5 GHz**, `λ = v/f ≈ 29–35 mm` and
`λ/10 ≈ 3 mm`. The floor therefore governs all pairs with
`width + gap ≤ 0.3 mm` (most real diff pairs); only wider pairs
(e.g. 0.2/0.2 → 4 mm) are bounded by the larger geometric term. The floor
assumes a ≤5 GHz design; a much faster board would warrant a smaller value.

This rule is shared by the CLI (`route_diff.py`) and the GUI. In the GUI's
Differential tab, the **"Hide short routes"** option (on by default) uses the
same test to drop these pairs from the differential pair list, and keeps their
nets visible on the Route tab — even under "Hide differential" — so they get
routed single-ended.

### Pose-Based Centerline Routing

The centerline is routed using orientation-aware A* search with state space (x, y, θ, layer):

```
Source stub                                              Target stub
    |                                                        |
    o----> setback ======== Dubins path ========= setback <---o
           position                               position
```

**State Space**: Each node is defined by position AND heading (θ discretized to 8 directions at 45° intervals).

**Dubins Heuristic**: Instead of Euclidean distance, the heuristic uses Dubins path length - the shortest curve connecting two poses with prescribed headings and minimum turning radius.

**What the ground leaves to the target** (`grid_router.PoseGuide`): that curve runs through empty ground, so where
copper stands in the way it is far too low, and a search went through all the ground that looked nearer before it
tried the way round. A whole search therefore goes by what the ground itself asks: the cost of the cheapest way from
a cell to the target where no heading is asked, at the search's own prices, with room for the pair's two vias. It is
found from the target, backwards and only as far as it is asked, over blocks of cells whose open parts are joined
exactly where their cells touch; where it says that no way leads there, the search ends at once. Either end gets
100,000 steps before one of them gets all (`FEW_STEPS`): what shuts a search in at one end is mostly soon passed from
the other.

**A pair at any price is none.** A search that finds every way there is also finds the one round the board. Between a
pair's two terminals a way that asks for much more track than two single lines would -- a quarter more, or 6 mm, a mm
where the two run side by side counting once for both -- is refused as if none had been found, with who stands in the
way of a nearer one: those are taken up, the pair has its short way, and they have theirs (the log: `not laid at that
price`). Where that helps nothing either, the hybrid escape lays it all the same if two single lines are no cheaper as
the ground is; else its two lines are laid as single ones, and the pair's reason reads `longer-than-two-lines`.

**Transitions**:
- Move forward in current direction (cost = distance)
- Turn in place by ±45° (cost based on arc length at min turning radius)
- Layer change via (keeps position and heading)

This produces routes that:
- Start in the stub direction at the source
- End approaching from the correct direction at the target
- Smoothly curve between orientations respecting the minimum turning radius

### Setback Position Finding

The setback (`--diff-pair-centerline-setback`, default 2× the P-N centre pitch) is the first rung of a ladder of distances (#90): the configured setback, then 0.75×, 0.5×, the geometric floor (the room the connector fan needs to taper from the pad separation to the pair pitch at ≤45°, at least 2× the half-pitch) and 1.5× and 2× the setback. At each distance the router scans 9 angles about the escape direction (`--max-setback-angle`, default 45°):

```python
# With max_setback_angle = 45° (default):
angles_deg = [0, 11.25, -11.25, 22.5, -22.5, 33.75, -33.75, 45, -45]
```

For each angle:
1. Check if the position is blocked in the obstacle map
2. Check if the connector path from stub center is clear, or, where that is another
   net's pad (P and N of an HDMI connector have one between them), if the two legs are

A long bare pad launches from its edge rather than its centre, and the setback is then pulled in by the same distance so the setback point stands where a centre launch would put it.

The first distance with a clear angle wins (0° is preferred unless it sits too close to a neighbouring stub). If no distance works, the ladder is re-run with the launch direction rotated 90°, −90° and 180°, so a terminal buried in a dense row can launch sideways or backwards; such a launch routes like a flipped end (it must wrap around its endpoint). A launch backwards that would end over the pair's own pads is left out: the opposite side, from its own end of the pads, takes its place.

A pulled-in launch has two far rungs as well, tried straight and then rotated, only once the whole ladder has failed in every direction (#1736). They stand where a centre launch's 1.5× and 2× rungs stand: half and one configured setback past the pulled-in setback. 1.5× and 2× of the pulled-in setback leave even the outermost rung within a third of a millimetre of a long pad's edge, short of where a pair priced at its layer width clears the pads beside its own. They come last because a far launch, tried with the ladder, wins over the rotated launch that routes such a pair better.

### Extra Clearance

The centerline is routed with extra clearance to accommodate both P and N tracks:

```python
# Extra clearance = offset from centerline to the P/N track centres, on each
# layer that layer's own (diff_pair_routing.centreline_extra_clearance)
extra_clearance(l) = (layer_width(l) + diff_pair_gap) / 2
```

It is added to the ordinary single-track keep-out (half the track width plus the clearance), so each offset track keeps its clearance from every obstacle.
Every stamp on one layer (tracks, pads, the via ring on that layer, the board edge and
cut-outs, keep-out areas, pour barriers and hole keep-outs) takes its layer's own offset;
a stamp across the stack (where a via may sit) keeps the call's,
`(track_width + diff_pair_gap) / 2`. The call's offset on every layer let the outer
member on a layer wider than `--track-width` (an `--impedance` outer layer) come up to
(layer width - track width) / 2 inside a neighbour's clearance, where it was necked
alone, shipping the pair with one member narrow beside a full-width partner; the widest
layer's offset on every layer reserved a narrow stripline layer room no member there
needs (#1729). Pads and the board edge reserve the layer's width too, as track and via
stamps do (`GridRouteConfig.stamp_track_width`, #1736): at the call's track width a
member at its layer width came (layer width - track width) / 2 inside a foreign pad's
clearance, and was necked there. A segment that still grazes is necked where it is
emitted, the same fab-floored neck the terminal legs get.

## P/N Path Generation

### Perpendicular Offsets

P and N paths are created as perpendicular offsets from the simplified centerline.
The offset is half the P/N centre pitch, `(width + gap) / 2`. With per-layer widths
(an `--impedance` solve, a stored impedance declaration, a layer-scoped
`.kicad_dru` width rule, or a tuning profile) it is taken per layer from that
layer's own width, and its own gap where a tuning profile gives one
(`layer_pair_spacing`), so a narrower stripline layer keeps the declared gap:

```python
def create_parallel_path_from_float(centerline_path, sign, spacing_mm, start_dir, end_dir):
    for i, (gx, gy, layer) in enumerate(centerline_path):
        # Calculate perpendicular direction using bisector at corners
        if i == 0:
            dx, dy = start_dir      # Use stub direction at start
        elif i == len(centerline_path) - 1:
            dx, dy = end_dir        # Use stub direction at end
        else:
            dx, dy = compute_bisector(prev, curr, next_pt)  # Bisector at corners

        # Apply perpendicular offset with corner scaling for miters
        perp_x = -dy * sign * spacing_mm * corner_scale
        perp_y = dx * sign * spacing_mm * corner_scale
        result.append((x + perp_x, y + perp_y, layer))
```

A layer-scoped `.kicad_dru` rule such as
`(rule "strip" (layer "In2.Cu") (constraint track_width (opt 0.154mm)))` sets the
pair width on that layer when neither `--track-width` nor `--impedance` is given
(the GUI: the width override unchecked) and no stored impedance is reapplied, as
`route.py` does for single-ended nets. Each member is resolved as KiCad resolves a
coupled-pair track: its net class's `diff_pair_width`, then the rules that match it
on that layer, clamped into their min/max and the fab floor. A layer no rule scopes
therefore keeps the class pair width, not the class's single-ended track width. The
run prints `Design-rule layer widths: ...`. Pairs that resolve different widths on a
layer (pairs in different classes, a rule scoped to some of them) are each built at
their own (`Design-rule layer widths of 2 pair(s) (...)`, #1936). An
explicit `--track-width` is `route.py`'s custom size (#2014): drawn as asked where
the rules binding the members allow it, and clamped into their window on a layer
where they exclude it (the legs off the coupled run too, each on the layer it is on).
A width solved for `--impedance` that a
rule excludes is drawn at the rule's too, for every pair of the call, and the run
says so (`Impedance widths held by the board's track_width rules: ...`, #2288).

A KiCad 10 differential tuning profile gives the same thing from the project (#1936):
per signal layer, the member width and the P/N gap that meet its target impedance
there. A pair whose class names one is coupled on each layer at the profile's width
and gap for that layer, its legs to the pads at the width of the layer they are on,
whatever width and gap the call was given; the other pairs of the call are built as
before. A leg routed by itself (the hybrid escape, a re-ask) keeps the layer's gap from
the partner's track, not the clearance alone, and a polarity crossover has each
layer's width and pitch. Two profiles in one call are two geometries, each with obstacle maps of its
own (`pair_geometry.PairGeometry`, `pair_frame`), and a pair that is ripped comes back
at the geometry it was first built at. The run prints `Tuning-profile pair geometry:
...` for each. What outranks a profile, how a gap below the class clearance is built,
and what KiCad grades is under
[Tuning profiles](configuration.md#tuning-profiles-1936).

### Sizes That a Net Class States

A net class with a pair width and a gap of its own, a `90ohm` or a `PCIe`, says what its pairs need, mostly for their impedance. Its pairs are laid at them wherever they fit, whatever `--track-width` and `--diff-pair-gap` say: those stand for the Default class, as `--clearance` does. Of 1069 pairs of such classes that people drew side by side, on 88 boards, 945 have the class's width on most of their track, a narrower one as well as a wider one; with the Default's sizes one in three has, with KiCad's own numbers one in a hundred.

A class states sizes where both are set and are neither the Default class's nor the 0.2 / 0.25 mm that KiCad fills into every new class. With `--impedance` the widths are solved for the whole call, and the class's do not count.

A pair has a partner before it has a width. So all pairs of the call are laid at the call's sizes first, and then those of such classes once more, each at its own (`diff_pair_loop.at_class_sizes`):

1. They are taken up, all of them, and laid again in the same order. Nobody takes up another, and ground that nets have contested has no price, so the ways are shorter too.
2. A pair for which there is no way at its own sizes is laid at the call's.
3. The first ways are the net below: they fit beside each other. A pair that finds no way now, or a dearer one (the mm of both lines, twice where they do not run side by side, and a via at `--via-cost`; its own sizes are worth one change of layer), or one with 3 mm more of single lines, or with its lines too near each other, has its first one back, and whoever stands in that by then has theirs back as well.

So no pair loses its partner to the width of another. The run names those that stay at the call's sizes:

```
The pairs once more: 12 of 12 on a new way, 479 > 509 mm asked for, vias at their price (4.2 s)
  No room for the sizes of their net class: /DA, /DB
```

### Corner Handling (Miters)

At corners, the perpendicular offset is scaled using the bisector angle to maintain constant P-N spacing:

```python
# Corner compensation: scale offset by 2/length to maintain perpendicular distance
# When summing two unit vectors, length = 2*cos(theta/2)
corner_scale = min(2.0 / bisector_length, 3.0)  # Cap at 3x to avoid extreme miters
```

### Polarity Detection

P is assigned +1 or -1 based on which side of the centerline it's on at the source:

```python
# Cross product with path direction determines side
cross = path_dir_x * to_p_dy - path_dir_y * to_p_dx
src_p_sign = +1 if cross >= 0 else -1
```

The router also detects if polarity differs between source and target (P on the other side at the target end) and says how it resolves it:

```
  Polarity swap needed - will swap target pad and stub nets in output
  Polarity mismatch - trying target connectors out the opposite side
```

**Note:** For a pair `--polarity-swap-nets` allows (none by default), a mismatch can be fixed by swapping the target pad net assignments (P↔N) so polarity matches. The swap is applied consistently in three places:

- the in-memory `pcb_data` (pads and stub segments/vias), so post-route cleanup
  and subsequent routes see the swapped nets - without this, the appendix
  cleanup would collapse the connectors ending on the swapped pads, leaving
  gaps between tracks and pads
- the output file (CLI mode, via `write_routed_output`)
- the live pcbnew board (plugin mode, via `kicad_routing_plugin/board_swaps.py`)

The swap changes pad net assignments on the **board only** - update the
schematic to match (the CLI can do this with `--schematic-dir`).

A pad-swap route is judged on the board as the swap will leave it (#1830):
its terminal neck, its widening and the foreign-copper graze check (#165)
read the two target pads, and the stub copper the swap relabels, under their
post-swap nets. P landing on the pad it will own is therefore not a graze of
the partner's pad; P passing the pad N will own still is.

There is a second, purely geometric resolution: re-routing with the
connectors taken out the **opposite side at one end** (flipping one end flips
its P/N handedness; flipping both would reintroduce the mismatch). Only
bare-pad endpoints can flip - stub directions are fixed by existing copper.
Flipped attempts get a full-loop turn budget since they must wrap around
their endpoint, and every candidate is validated for P/N track crossings.

The mismatch verdict is a suspicion: it compares P's side at the first and
last centreline segments, so a route that turns can trip it. Every pair
therefore also routes the **no-swap** candidate -- the pair as the schematic
has it, rejected if its P and N tracks really cross -- whatever its swap
policy (#1802). For a pair with swaps allowed (`--polarity-swap-nets`), the
no-swap, pad-swap and connector-flip candidates **compete by routed length**
and the shortest clean route wins; if only one succeeds, it is used.

For a pair NOT matching `--polarity-swap-nets` (or with the flag absent
entirely - the default), pad swaps never ship: the no-swap and flip
candidates compete.

When no candidate produces a clean route (no crossing tracks are ever
written), the coupled route gives up and the log names every candidate with
the reason it failed, then what runs next -- the hybrid escape (a coupled
middle with single-ended terminal legs, which resolve polarity at the pads),
and if that fails too, the single-ended follow-up:

```
  WARNING: Polarity mismatch not resolved by any coupled candidate:
    no swap: intra-pair clearance (P and N 0.0376mm apart)
    pad swap: intra-pair clearance (P and N 0.0376mm apart)
    flipped source: intra-pair clearance (P and N 0.0758mm apart)
    flipped target: no escape path
  COUPLED ROUTE FAILED - polarity mismatch, and no candidate routed clean; trying the hybrid escape
```

For a pair whose swap the policy denies, the pad swap is then routed once as a
probe, never shipped, to learn whether the swap is what is missing. Its row
reads `pad swap: not allowed for this pair (--polarity-swap-nets); probed, the
swap would route` or `...; probed, the swap fails too: <reason>`. Only in the
first case is the pair reported `polarity-swap-denied` (its last line says so,
and it is listed in `JSON_SUMMARY.polarity_swap_denied_pairs`); in the second
it is a `polarity-mismatch`, which allowing the swap would not fix.
`no opposite-side option` is printed only when neither end can flip.

The ladder's last rung is the **polarity crossover**
(#1055): the legs cross at a layer change, the way a designer does it, on a
site along the centreline the rejected no-swap route found. It is asked where no rung above has a way,
and where the cheapest of them costs more than that centreline would with a layer there and back to cross at:
led out by the back of its pads a pair can have a long way round to come. Each leg keeps one
via; the two spans either side of the crossover are routed by the pair router
itself. The rung tries every site along the path, through every layer the run
may lay track on, and the pair crosses where that costs least: the length of its
two lines, each layer at its price, and its vias at theirs. (The site that routes
first is next to an end, where a pair may have to turn round once to arrive at
its pads in the other order: a loop beside them that shuts in whatever lies
within.) It leaves the rest once a crossing costs no more than the path itself
would with as many vias, for none can be much cheaper, and once the sites have
taken as many steps as one search of the pair may:

```
  Crossover: of 5 that route the cheapest taken, at (157.40,81.20) F.Cu->In2.Cu: 80.7 mm with its vias, the first 95.7
```

A pair the hybrid escape left **uncoupled** -- its copper reads `uncoupled`,
every pad of both members connected; its two ends usually need opposite hands
-- gets one more coupled try at the end of the run, once every other net is on
the board (`couple_uncoupled_hybrids`). Its hybrid copper is lifted and the
pair is routed again under the crossover's **second search**. After the
rung's own sites come others, whose entry and exit each keep the router's
setback of straight run before and after them, so the span arriving there does
not loop round and cross its own legs. The spans are laid with the crossover's
hand. A lay refused because its
legs cross reaches the crossover even when no mismatch was suspected. The new
route replaces the hybrid only if it is coupled, connects every pad of both
members and clears every other net's copper. Otherwise the hybrid copper is
put back exactly as it was. A coupled hybrid, and every pair that did not ship
through the hybrid escape, is never touched by it:

```
[DA] the hybrid escape left it uncoupled (coupled share 0.0197): its copper lifted for a coupled try, the crossover's second search
  ...
  COUPLED: DA in place of its uncoupled hybrid, crossing over at (76.30,68.20) In6.Cu->In2.Cu (coupled share 0.8282)
```

A pair the second search does not couple either gets one more try with one
end's legs in the **other order** (`diff_pair_hand`). Two pads that stand in
line along the way their legs leave them, such as two BGA balls one behind
the other in an escape row, can leave in either leg order. The two orders are
the pair's two hands, and the fanout lays one of them by its own rule, which
knows nothing of the far end. The other order is the mirror of the legs in the
line through the two pads. It keeps both pads, every leg's length and the
legs' spacing, and it puts each leg on the other side. It is read off the
copper as it stands, so no earlier step records anything for it.

An end qualifies only when both legs are copper the run was given, unlocked,
reaching no other pad of their net, and leaving along the pads' line (two
pads side by side, whose legs leave across it, do not). The mirrored legs
replace the legs as laid only where they clear every other net's copper, filled
copper graphics, the board edge and every keep-out. The pair is then routed
again under the second search, first with its bare-pad target swap (laid for
the legs as they were) in place, then without it, to the bare pads as the
#142 retry routes a pair. Where none of those tries finds a coupled route
(the legs' ends walled in by the escape row's other legs, on every layer), the
same tries are made once more with the pair's last resort in its own turn, the
hybrid escape, laid from the legs in the other order: its coupled middle now
leaves with the hand the far end needs. It comes after every coupled try, so a
pair one of them couples is routed exactly as without it. Either way the pair
is kept on the same terms as the second search's route: coupled, complete, no
swap, clean. Kept, the mirrored legs ship as this
run's copper and the legs as laid leave the output. Otherwise the board is put
back exactly as it was, hybrid and legs:

```
  DB keeps its hybrid route (no coupled route)
  DB: its legs at U1.B2/U1.B1 in the other order (the two pads stand in line), for a coupled try
  DB: not in the other order (no coupled route)
  DB: its legs at U1.B2/U1.B1 in the other order (the two pads stand in line), for a coupled try, without its bare-pad target swap
  COUPLED: DB in place of its uncoupled hybrid, its legs at U1.B2/U1.B1 in the other order (7 track(s), 0 via(s) mirrored in the line through the two pads; its bare-pad target swap lifted; coupled share 0.8061)
```

A pair whose ladder failed and whose hybrid escape was rejected as well
(it is deferred to the single-ended follow-up) prints a
`Retry hint:` line and carries it as `retry_hint` in its `pair_reports` row:
the candidates and the hybrid's middle and legs are all laid on the routing
grid, and whether one of them fits a tight terminal can change with
`--grid-step`, in either direction, so one grid A/B (coarser and finer) comes
before re-planning the pair.

## Via Placement

### Collinear Via Constraint

The Rust router enforces a **collinear via constraint** for differential pair routing to ensure clean via geometry. The constraint requires:

1. **2 steps minimum before via** - At least 2 grid steps must exist before placing a via
2. **Approach direction within ±45°** - The approach direction must be within ±45° of the previous direction
3. **Exit same as approach** - After the via, must continue in the same direction
4. **Then ±45° allowed** - After the exit step, can turn up to ±45°

This creates symmetric geometry around vias: `±45° → D → VIA → D → ±45°`

### Via Cost

The via cost is **doubled** for differential pairs since each layer change requires placing two vias (P and N). This discourages unnecessary layer transitions.

### A Memory's Strobe or Clock

The bits of a byte are read by their strobe, the addresses by the clock, so each of them
is drawn out to it once everything is laid ([matched lengths](matched-lengths.md)). A mm
such a pair takes too much is therefore paid once more by every net that is timed to it:
by nine of them for a strobe, by twenty and more for a clock. The step reads the groups
off the names of the nets, as the lengths step does. Where the way it finds for such a
pair is longer than the longest straight way in its group, it asks for the pair once more
with the vias as much cheaper as the length is dearer, and takes the way that comes to
less with the vias, the two lines and what the others would have to be drawn out by. To be
shorter than that straight way gains nothing: the pair would be drawn out to it again. The
step says what it took:

```
  9 net(s) are timed to this pair, their longest straight way 13.3 mm: 26.6 mm with 4 via(s) rather than 44.9 mm with 0 via(s)
```

A pair that nothing is timed to is asked for once, at the price of the run.

**The lanes of a link** that a clock pair of its own reads (a MIPI camera's, an HDMI port's:
[which](matched-lengths.md#the-lanes-of-a-link)) are weighed so too, each with all the others:
whichever comes out longest, the others and the clock are drawn out to it.

Nor may such a pair be too short. No net of a group can be made shorter than the straight
way between its own pads, so the strobe or clock has to be as long as the longest of these
ways at least, and the ground beside it is free only now, before everything that is timed to
it is laid. At the end of the step a strobe or clock that is shorter than that by more than
half of what its group may be apart is therefore drawn out to it, by meanders of both its
lines, as far as the ground lets it:

```
  DDR-CK_P / DDR-CK_N: the longest straight way of the 19 net(s) timed to them is 20.7 mm, theirs was 11.7: drawn out to 17.4, while the ground beside them is free
```

The [lengths step](matched-lengths.md) does the rest once all of the group are laid. A run
that is given length groups of its own (`--length-match-group`) matches those, and draws out
nothing else.

### Via Exclusion Zones

The router tracks via positions along the centerline path and enforces exclusion zones to prevent P/N offset tracks from conflicting with P/N vias. When a via is placed:

1. **Re-entry blocked** - After escaping the exclusion radius, the route cannot re-enter
2. **Perpendicular drift blocked** - Within half the exclusion radius, perpendicular movement is blocked
3. **Only escape allowed** - Within the exclusion zone, only moves that increase distance from the via are allowed

This prevents the centerline from drifting near its own via locations, which would cause the offset P/N tracks to intersect the offset P/N vias.

### Via Positions

P and N vias are placed perpendicular to the centerline direction at layer changes:

```python
# Average perpendicular direction from incoming and outgoing segments
perp_x = (-in_dir_y + -out_dir_y) / 2
perp_y = (in_dir_x + out_dir_x) / 2

# Via offset from the centerline (_pair_via_offset): at least the track
# half-pitch, half the minimum via-to-via distance, and far enough that the
# partner's track clears the via, all at the P-against-N clearance (#1218)
track_via_clearance = (pn_clearance + track_width / 2 + via_size / 2) * routing_clearance_margin
via_spacing = max(spacing_mm, min_via_spacing / 2, track_via_clearance - spacing_mm)

# Place vias perpendicular to centerline
p_via = (cx + perp_x * p_sign * via_spacing, ...)
n_via = (cx + perp_x * n_sign * via_spacing, ...)
```

### Approach and Exit Tracks

To keep the main P/N tracks parallel while routing to vias, approach and exit segments are added:

```
Main P track ────┐
                 │ approach
             [Via P]
                 │ exit
Main P track ────┘

Main N track ────┐
                 │ approach
             [Via N]
                 │ exit
Main N track ────┘
```

The approach/exit positions are calculated to:
1. Maintain track-via clearance from the inner via
2. Keep P and N tracks at constant diff pair spacing

With per-layer widths both are per layer: the approach runs at the incoming
layer's pitch and clears the via at that layer's width, the exit likewise on the
outgoing layer, and the via offset is large enough for every routable layer's
tracks to clear the partner via at their own pitch.

```python
# Determine which via is "inner" (closer to turn direction)
cross = in_dir_x * out_dir_y - in_dir_y * out_dir_x
inner_is_p = (p_sign > 0) if cross >= 0 else (p_sign < 0)

# Position outer track with clearance from inner via
outer_approach = inner_via + perpendicular * track_via_clearance
```

### GND Via Placement

By default, the router places GND vias adjacent to each differential pair signal via. This provides a return current path and improves signal integrity.

```
         GND via
            ○
            │
    P via ○─┼─○ N via    (signal vias)
            │
            ○
         GND via
```

**How it works:**

1. **Rust router checks clearance** - During A* search, when evaluating via positions, the router also checks if GND via positions are clear
2. **Ahead or behind** - GND vias can be placed ahead of or behind the signal vias along the route direction. The router tries both and picks the clear option
3. **Direction stored** - The chosen direction (1=ahead, -1=behind) is stored per layer change
4. **Python places vias** - After routing, Python uses the direction info to place GND vias connected to the GND net
5. **Each via clears its own pair** - The router checks a site on the grid, at the floored offsets, and lets the pair turn soon after the via; the via lands at the exact (float) offset, where the pair's own tracks as drawn -- a turn toward the via, the smoothed path -- can pass inside clearance. The via is moved straight outward up to 0.25 mm until it clears the pair's new tracks and vias and the pair's copper already on the board (stubs, pads) (#1207). Where nothing outward clears (the pair wraps round the site), the site mirrored across the signal via -- the router's other candidate, as close to the signal via -- is tried. A moved or mirrored site must also clear every other net's copper. A via neither site clears is **not placed** rather than shipped grazing: a console line `GND return via at (x,y) not placed: no site clears the pair's own copper ...` names it and the copper it would touch, and the run totals them in `JSON_SUMMARY.gnd_vias_not_placed` (also in the GUI's completion dialog).
6. **The final site is drill-checked** (#1341) - That final site is checked against every drill at hole-to-hole: every via (any net, so another pair's GND via too), the pair's own signal vias, every pad hole, and the GND vias already placed. A site that fails is not placed, with a console line `GND return via at (x,y) not placed: ...` naming the blocking drill (and a `drill` record in `JSON_SUMMARY.gnd_vias_not_placed`); usually another pair's GND via is already there to carry the return current.

**GND via positions** (`_gnd_via_offsets()`):
- Perpendicular offset: `P/N spacing + track_width/2 + clearance + via_size/2`
- Along-heading offset: `via_size + clearance` (ahead or behind signal vias)

The clearance is the one `check_drc` grades GND against the pair at (the pair's net class or `.kicad_dru` value, #1207), not just the run's base clearance. After the tracks are drawn, a GND via that sits too close to them is moved outward by up to 0.25 mm, and only to a site clear of every other net's copper.

Use `--no-gnd-vias` to disable this feature. GND vias are recommended for all high-speed
differential pairs (LVDS, USB, Ethernet, PCIe). Use the `/find-high-speed-nets` skill to
identify which pairs on your board are high-speed if uncertain.

## Connectors

Simple straight connectors link the original stub endpoints to the corresponding P/N track start/end points.

## Inner-Layer Launch via Escape Vias

The setback search (above) launches the coupled pair from the **stub's own
layer**. When that layer's launch corridor is jammed — e.g. a QFN/BGA fanout
whose escape stubs face *into* a dense pad field on `F.Cu` — but the terminal
sits on a **through-via or through-hole pad**, the pair can launch on any
routing layer that barrel spans instead (issue #195). The setback search retries
on the via-reachable inner/back layers and prefers a clean launch there:

```
source: F.Cu corridor jammed - launching on In1.Cu (reachable through the endpoint via)
```

A via is associated with a terminal when it sits within ~a via-radius of the
pad/stub tip (`_launch_assoc_tol`), so a hand- or auto-placed escape via that is
slightly offset still counts. This makes under-pad fanout (`bga_fanout` /
`qfn_fanout --escape-method underpad`) compose with coupled routing: the fanout
drops the escape vias, and the diff route picks the pair up on the open inner
layer.

When a launch can be found only by rotating the escape direction (the stub faces
away from the route), the search also tries launching **toward the other
terminal** and keeps a clean launch there if one exists, so the centerline heads
down the open corridor instead of U-turning off the stub.

## Hybrid Escape (Direct Coupled Middle + Point-to-Point Legs)

Some terminal geometries have **no clean connector join** for the coupled
centerline at all: the straight P/N connectors graze the partner's escape via
(issue #165), or the pair must **swap sides** between the two ends (P above N at
one terminal, below at the other), or no valid setback exists in any direction.
The normal centerline+connector pipeline fails these.

As a **last resort** — only after rip-up and the polarity/flip retries are
exhausted — the router falls back to a hybrid that decouples the coupled middle
from the terminal escapes (`_route_direct_coupled_middle`):

1. **Direct coupled middle.** Route the centerline *straight* from the source
   via-midpoint to the target via-midpoint on the best open layer — no
   escape-direction setback, no connectors, no polarity stage. Candidate layers
   are all routing layers, in the order of what the ground says each comes to with
   the vias its ends need (among those about as dear: the terminals' own layers, then
   those an existing via barrel spans, inner, `F.Cu`/`B.Cu`). Offset the centerline into a clean parallel P/N
   pair. The pair runs the open corridor as close to each terminal as it can.

2. **Polarity by the pads' sides.** There is no coupled polarity stage. Each end
   votes for the offset side its P pad lies on, relative to the local centerline
   direction. A genuine side-swap still costs one crossing leg either way, so the
   hybrid is then assembled with **both** polarities and the cleaner one kept
   (fewest P/N overlaps, then fewest vias, then shortest copper; #248).

3. **Point-to-point legs.** Attach each terminal to its middle near-end with a
   short single-ended A* leg (`_route_hybrid_leg`), trying leg orders in turn
   (P's legs first, then N's first, then both source legs before either target
   leg; #244) so a first leg cannot box out its partner's in a dense terminal
   field. The second leg at each end is attracted to its partner's just-routed
   leg, and the first keeps room beside itself for it, so the two escape
   together (`KICAD_HYBRID_COUPLE=0` disables this). The leg starts on the
   terminal's own through-via (any layer) or the bare pad's layer and **drops its
   own escape via** for the layer change to the middle. The **partner net's
   copper** — its middle, its terminal vias, the first net's just-routed legs, and
   the partner's **original fanout stub** (excluded from the diff-pair obstacle
   map, so re-added here) — is added as an obstacle, so a side-swap leg routes
   *around* it. That is where polarity is resolved: at the pads, by independent A*,
   with no coupled crossing. A leg's escape via keeps out of the connector region
   of every pair not yet routed, as the centreline map's vias always have (#1736):
   in a row of bare connector pads, a via dropped in front of the next pair's pads
   sealed its launch. When no leg attaches on the run's maps, whose pads and board
   edge reserve the layer's width, the legs are routed once more on a map that
   stamps them at the call's track width (`routing_context.hybrid_leg_maps`,
   #1736), built the first time a hybrid needs it. On a fine-pitch part whose
   layer width is wider than its pads, a leg at that width fits only along its
   own pad's centreline. The assembled route is still graded at the legs' real width against
   foreign pads, vias and tracks, so a leg that grazes is rejected, not shipped.

   **Boxed-endpoint handling.** A bare-pad stub tip can sit in a foreign keep-out
   tight enough that the leg can't get a via in *at the tip* — but a via still
   fits a short walk away. The leg finds it, because the obstacle maps measure the
   clearance of a diagonal stub from the stub's own line (`build_base_obstacle_map`,
   #173): no clear cell beside the tip is blocked, and the via lands clean. The
   surface-fanned `USB_D` pair of the example board `watchy`, boxed by the adjacent
   `USB_DET` stub about 0.225 mm away, routes this way (#197).

   **The middle must carry the signal (#1303).** A net's own copper is no
   obstacle to its legs, so a leg that cannot reach the middle's near end
   directly can reach its FAR end and run back along it. Both terminals then meet at that via
   and the middle hangs off the signal path as a loop; the post-route cleanup
   correctly breaks the loop and removes the dangling middle (imx6ulz DQS0 shipped
   0 mm coupled with 12 mm of skew that way). A leg plan whose legs join a net's
   terminals without its middle is refused (`_middle_bypassed`), and the next
   plan, polarity or layer pair is tried (`hybrid F.Cu: rejected -- 4 leg plan(s)
   joined the terminals without the coupled middle` under `--debug-lines`).

4. **Seam re-ask (#444), never splitting the pair (#1303).** Each net's
   assembled copper (escape → middle → escape) is re-asked as ONE whole-connection
   A*, and the cheapest pair of replacements is taken where it costs less
   (`_both_lines_again`, `pair_way_costs`: the mm of both lines, a mm counting twice
   where they do not run side by side, and a via what it costs any net). Each
   line is asked for beside its partner as that lies, either first; and both AFRESH,
   either first as though the pair were not laid, with room for the other, which then
   goes beside it at the pair's pitch: beside a middle that is led round, the first
   line would go round with it. A candidate that SPLITS the pair is rejected
   outright (`#444 seam re-ask rejected: it splits the pair (42% -> 0% of the
   route alongside its partner)`, `seam_splits_pair`): the share of its route
   that runs alongside the partner -- KiCad's coupling geometry, parallel
   facing spans on one layer at any distance, as KiCad counts them when the
   board sets no maximum gap -- has fallen below half the composed route's.
   On imx6ulz DQS0 and CLK0 the re-ask used to swap the middle for P and N on
   different layers (0 mm coupled) on length alone.

   The test is a share, not a length, and not at the routed gap. A re-ask
   exists to remove the composed route's detours, so a shorter route carries
   less coupled length by construction (ottercast EPHY_TX: a 44 mm composed
   leg against a 6 mm re-ask); and a re-ask is one single-ended A* per net,
   attracted to its partner, so it runs alongside at the routing clearance or
   wider, a few times the pair gap. How far apart it runs is the score's
   business (the split term). A gate at 1.5x the gap that refused any loss of
   coupled length rejected every re-ask on a coupled middle and shipped the
   composed detours instead: 13 corpus boards lost a net or more
   (esp32s3_m2_som 1 → 6: SPICLK's F.Cu middle swung across the corridor its
   GPIOs need, where the re-ask ran straight on B.Cu at a 0.3 mm gap), and
   fewer pairs ended within 0.1 mm of skew (112 → 96). The chain re-ask of a
   multipoint leg (`seam_reask_chain_leg`) carries the same gate. It runs on a
   leg already on the board, so its connectivity check leaves out the copper
   the candidate would replace: counting it let an EMPTY candidate "replace"
   daisy_pedal_board /USBCONN-D's leg, and the pair shipped disconnected.

5. **Two lines side by side.** Where no coupled middle is found, or none that the
   legs reach, the two lines are asked for afresh in the same way, from end to end
   (the log: `TWO LINES SIDE BY SIDE`), and laid where they are no dearer so than each by itself. So a pair
   passes two gaps that are each wide enough for one of its lines alone.

The result is a fully-connected, DRC-clean pair: coupled where it matters (the
parallel run) and single-ended only on the last millimetre at each terminal,
where coupling buys nothing and flexibility is everything.

**Scope.** The hybrid needs each terminal to have *room* for inner-layer access —
a through-via/THT pad, or a bare pad with a clean via spot within a short walk of
the tip (the exact keep-out lets the leg reach it even when the tip itself is packed
against a neighbour stub). It does **not** rewrite placement: a terminal with **no
via-legal cell anywhere near** it (a neighbour stub hard against the pad on every
side) genuinely has nowhere to escape, and no amount of routing fixes that — fan
such pairs out **under-pad** (escape vias instead of surface stubs) so they are
not boxed, or open the obstruction in placement. The hybrid is gated by
`diff_pair_hybrid_escape` (default on) and returns the pair to the normal failure
path (single-ended follow-up) when it can't lay a clean route, so it never makes a
pair worse.

A hybrid-routed pair is a blocker a later pair can name, as any routed pair is
(#1736): its middle, legs and vias are read off the board by the blocking
analysis, so a pair whose launch they seal can rip it and route, rather than
being told no routed net blocks it.

**How it is reported (#766).** A hybrid-routed pair is genuinely routed — its pads
connect and its copper is DRC-clean — so it keeps its place in `routed_diff_pairs`
and in `successful`, as long as the copper it ships still carries its coupled
middle (#1303, [below](#how-a-pair-is-graded-the-copper-it-ships-1303)). But its **terminal legs are point-to-point single-ended
copper**, which is not what `outcome: "coupled"` claims ("both members routed
coupled"), and the terminals are exactly where P/N geometry breaks and intra-pair
skew is born. The pair report therefore discloses it rather than reclassifying it:

```
"outcome": "coupled", "escape": "hybrid", "coupled_terminals": false
```

plus a `Hybrid escape: N pair(s) ...` line in the printed summary. **If you hold an
intra-pair skew budget, gate on `coupled_terminals`** — a `false` there is the
signal that the pair's terminals want a coupled fanout (`bga_fanout.py` gives it
to the pairs of the array it fans out) rather than more routing effort.
Deliberately *not* demoted to `partial`: a partial pair's terminals are peeled to a
downstream single-ended pass, whereas a hybrid's are already routed, so demoting
would drop it out of the routed column and imply follow-up work that does not exist.

## A Pair Leaves the Other Nets a Way

No later step moves a routed pair, so a net whose last way a pair takes would stay
open. Before a pair is laid, the step therefore asks of each net nearby that is still
to be routed: can its pieces still meet once this copper is down? It asks by the
router's own search, at the finest sizes a later step draws (`ways_on.py`).

- **A pair that would cut a net off is routed once more**, with that net's way held
  free. The second route is taken where it is whole, cuts off fewer nets and is
  coupled as the first was, with at most three vias on each of its tracks unless the
  first route had more. Its length does not matter.
- **A pair that found room only by taking others up** is not laid where it then cuts
  one of those off for good: they are put back.
- **At the end of the step each laid pair is asked about again.** One that keeps
  another net from the only way it has gives way to it, with no more than it takes:
  the stretch of the pair within 2 mm of the pads that stand shut in is taken up again.
  The rest stays as it was laid, and the next `route.py` joins the pair's two lines
  there with every other net. Only where that does not free the net is the pair taken up
  whole, and its two nets are routed as single nets, which a later step can move. The
  run says `<pair>: the stretch of it round 1 pad(s) taken up again: it kept <nets> from
  the only way there is`, or `<pair> taken up again: ...`, and the pair's report has the
  reason `shuts-others-in`.

Nor does a pair run across short links that are still to be laid without need. Where two
pads of a net lie on one face, on two parts less far apart than two vias are worth in track
(24 mm), the straight line between them is free and nothing of the net is laid yet, crossing
that line costs the pair two vias: once it lies there that net goes under it or round
(`obstacle_costs.links_to_come`). Laid first, the pairs saw nothing of such lines in the open
ground before a connector: on one board two pairs crossed 96 of them, and five of those nets
shipped open; priced so they crossed two, with the same vias and 2 % less track, and every net
was joined.

A net that is still cut off at the end is named, with the pair and why, on the console
(`Cut apart: ...`) and in `JSON_SUMMARY.nets_cut_apart`.

A net with a pour is asked about pin by pin (`GND at U8.3`): a pin that no via hangs on
yet needs room for one, or a way out for the pour or a track. The two tracks of a wide
pair that part round the ground pin of a small protection chip can take both. Only what no
later step moves counts here, for the steps that join such pins to their pour take up
whatever else stands in the way. A track that gets away from the pin and then comes to
an end, say between two pairs that close up, is no way out.

## How a Pair Is Graded: the Copper It Ships (#1303)

A pair's outcome used to come from its routing RESULT: both members had a
coupled-route result, so the pair was `coupled`. On imx6ulz that reported DQS0
`coupled` -- "coupled middle on F.Cu" -- while the copper written put P on In2.Cu
and N on B.Cu: **0 mm coupled, 4.5 mm of P/N skew** (the #444 seam re-ask had
swapped the coupled middle for two single-ended routes). Every claim is now read
off the board the run ships (`pcb_data` after the post-route cleanup, which the
`KICAD_BOARD_LEDGER=1` audit holds equal to the written file), engine-side, so
the GUI diff tab gets the same answer:

- **The measure** (`net_queries.diff_pair_coupling` / `diff_pair_skew`, see
  [the API](api-net-analysis.md)) is KiCad's: coupled length as KiCad 10's
  diff-pair coupling DRC computes it, in its integer geometry, and P/N skew as
  its skew DRC does, from lengths measured as the installed kicad-cli's release
  measures them (#1432). Both matched kicad-cli 10.0.0 to 0.1 µm.
- **Coupled** means the pair's coupled run -- at a gap no wider than 1.5x the
  gap the pair was routed at -- is at least one pitch (track width + gap) long
  AND covers at least 10% of the pair's length
  (`diff_pair_custody.measure_pair_copper`, `meets_coupled_floor`; the share is
  `COUPLED_SHARE_FLOOR`, #1429). The router lays its coupled run AT the gap (a
  45° run lands ~12 µm wider after grid snapping); its via approach tracks and a
  hybrid's single-ended legs sit 3-6x apart and do not count. The pair's length
  is the longer member's track length, `max(length_p_mm, length_n_mm)` -- the
  length KiCad's coupling test measures against (its `diff_pair_uncoupled`
  actual is that length minus the coupled run), so the share is
  `coupled / (coupled + uncoupled)`. The pitch rejects two legs that only pass
  each other at a corner (2 µm to 0.15 mm); the share rejects a coupled sliver
  on a long pair (0.5 mm of a 21.5 mm pair used to read `coupled`). A hybrid's
  coupled middle (1.4 mm of a 3 mm pair) passes both.
- **Every claimed pair carries its record** as `pair_reports[].copper`:
  `coupled_mm`, `uncoupled_mm`, `length_p_mm` / `length_n_mm`, `layers_p` /
  `layers_n`, `skew_mm`, the gap window, `coupled_floor_mm`, `coupled_share`
  (coupled run over the pair's length, capped at 1), `coupled_share_floor` and
  `coupled`. A member whose copper runs back along itself (#1873: a hybrid
  terminal leg laid beside its own coupled middle) adds `self_overlap_mm`
  (`{p, n}`, `net_queries.net_self_overlap`: two same-layer passes within 5
  degrees of parallel whose copper overlaps over more than a width, counted
  where it does, so two passes that converge count from where they meet and a
  narrow pass inside a wider track counts too) and every such overlap in
  `self_overlaps` (`member`, `layer`, the two passes, `centre_gap_mm`,
  `along_mm`, `width_mm`). A `Self-overlap:` line names a pair with one longer
  than twice its track width: `skew_mm` and the intra-pair status count all of
  a member's copper, as KiCad's skew rule does, so that stretch is in them
  twice. The pair's `intra_pair_matching` record carries the totals beside its
  `status`, so a `matched` there can be read with them. A member with more
  segments than the search takes is listed in `self_overlap_not_searched`
  (and reads `null`, not 0, in `self_overlap_mm` beside a partner that has
  some), and a search that failed is `self_overlap_error`: none of the three
  keys means both members were searched and have none.
  The direct hybrid no longer lays the shape it was found on: a terminal leg
  that ran beside its own coupled middle up to the middle's end is joined to
  the middle where the two first meet, and the doubled stretch (the middle's
  tail and the leg copper on it) is not laid
  (`diff_pair_routing._fold_legs_onto_middle`; the step prints `leg fold
  (#1873): net N joins its coupled middle X mm short of the middle's end`). A
  tail that carries the net's own via is left as it was.
- **A pair routed but not coupled** is outcome `uncoupled`, listed in
  `JSON_SUMMARY.uncoupled_diff_pairs` (and the GUI's completion dialog), and is
  **not** counted in `routed_diff_pairs` / `successful`. The end-of-run summary
  names it with what does ship:

  ```
  Not coupled:   1 pair(s) routed whose shipped copper is not coupled (#1303: under one pitch or 10% of the pair's length, #1429; not credited as routed; protected only while the members still run alongside, #1361): /DRAM/DRAM_DQS0 (0.000mm coupled of 21.081mm (0.0%); P on F.Cu/In2.Cu, N on B.Cu/F.Cu; skew 4.510mm; 0.000mm alongside within 1mm, not protected)
  ```

  A `partial` pair with no coupled copper is flagged `no_coupled_trunk` and
  moves to `partial_diff_pairs`, as before.
- **#521 protection follows the copper**: a pair whose copper is SPLIT is not
  recorded in `kicad_routing_tools.protected_nets` -- it is two single-ended
  routes a later step can redo, so freezing it would only take rip room away.
  Not coupled at the routed gap is not split (#1361). A pair that is not
  coupled also carries `alongside_mm`: KiCad's coupled length again, at any gap
  up to 1 mm (`diff_pair_custody.ALONGSIDE_GAP_MM`, the radius beyond which the
  seam re-ask's score counts copper as split), and its share `alongside_share`.
  When that run passes the same two floors as `coupled` -- one pitch and 10% of
  the pair's length (#1429) -- and both members end terminal to terminal, the
  pair stays protected and its report says `"protected": true`. The case is the seam re-ask: on ulx3s it
  routes GPDI straight from the AC caps to the HDMI pins, P and N 0.8 mm apart
  (the connector's pin pitch), with 0.17-0.40 mm of skew. Unprotected, the
  chain's next steps ripped GPDI_D1 and laid P on In2.Cu beside N on F.Cu.
  Split layers (DQS0) run alongside nowhere, and two members routed to
  separate connectors 20 mm apart are not alongside either, although KiCad's
  geometry with no maximum gap counts them. A pair with a member left open
  stays unprotected (#1107).
- **The intra-pair status** (`--diff-pair-intra-match`) is re-read off the
  shipped copper too; see [Intra-Pair P/N Length Matching](#intra-pair-pn-length-matching).

Graders see the same numbers: `check_drc.py` grades a board's `.kicad_dru`
`skew` and `diff_pair_uncoupled` rules (check 17 in
[utilities](utilities.md#checks-performed)), and `board_score.py`'s `diff_pairs`
component measures every pair KiCad recognises and counts those rule rows. With
no such rule the component is UNGRADED, as KiCad grades no pair without one; its
console line still names the largest skews and any pair with no coupled copper.

## Debug Visualization

With `--debug-lines`, debug geometry is output on User layers as graphic lines:

| Layer | Content |
|-------|---------|
| `User.3` | Connectors (stub to P/N track) |
| `User.4` | Stub direction arrows (1mm arrows from midpoint at src/tgt) |
| `User.5` | BGA exclusion-zone rectangles (inner zone + proximity outer) and stub/pad proximity circles |
| `User.6` | Boundary position labels |
| `User.7` | DRC violation lines (from `check_drc.py --debug-lines`) |
| `User.8` | Simplified centerline path |
| `User.9` | Raw A* centerline path |

This helps visualize the routing structure without affecting the actual routed copper layers.

## Configuration Options

| Option | Default | Description |
|--------|---------|-------------|
| `--via-span TOP BOTTOM` | none (through vias) | Route the pairs on this run of neighbouring copper layers and lay vias that join exactly it (micro, blind or buried, by where it sits in the stack; `--via-span-type` overrides), as `route.py --via-span` does. See [Configuration](configuration.md#via-span) (#1842) |
| `--diff-pair-gap` | board class, else 0.101 | Gap between P and N traces (mm). A pair whose net class [states sizes of its own](#sizes-that-a-net-class-states) is laid at those where they fit. Omitted (the GUI: override unchecked), each pair takes its net class's `diff_pair_gap` and the call the Default class's; a class that leaves it unset inherits Default's, and a 0 is unset, falling back to the class clearance (the same rule makes an omitted `--track-width` the class `diff_pair_width`, else the class track width). Raised, never lowered, to the clearance (#441), the pair's net class (#530) and any `.kicad_dru` clearance rule that binds the pair on a layer it routes on (#1145): KiCad grades P against N as two nets. A pair a coupled-pair rule grades -- a clearance rule whose condition ANDs in `AB.isCoupledDiffPair()`, e.g. `AB.isCoupledDiffPair() && A.hasNetclass('USB')` -- keeps the gap asked for, floored at that rule alone (#1293). So does a pair whose net class has a `diff_pair_gap` below its clearance -- KiCad then grades P against N at that gap (its implicit "netclass '...' (diff pair)" rule, floored at the board minimum clearance; #1542) -- and a pair a class-scoped clearance rule binds, e.g. `A.NetClass == 'CSI' && B.NetClass == 'CSI'` (floored at the board minimum clearance too, which KiCad's coupling check grades the gap at; #1526). Under `--escalation board --no-fix-drc-settings` such a rule still floors at the board minimum, not at the Default class the clearance base descends to there (#1630), and the post-route graze passes price P against N at the same rule, so the cleanup no longer moves the pair off its gap. A "keep pairs apart" rule (`!AB.isCoupledDiffPair()`) never raises it: KiCad exempts a pair's own partner, by name (#1295). A `.kicad_dru` `diff_pair_gap` rule bounds it, whatever was asked (#865): raised to the rule's `min` and lowered to its `max`, but not below what the clearance allows (the step then names the rule NOT honoured); omitted, the gap is the rule's `opt` where it has one. Rules of one layer, `(layer inner)` say, hold there alone: the pair is built at its own gap on each layer, and the step says so. `--impedance` solves its widths for one gap on every layer, and names a rule that gap breaks on one of them |
| `--track-width` | board class, else 0.3 | Each leg's width (mm). A pair whose net class [states sizes of its own](#sizes-that-a-net-class-states) is laid at those where they fit. Omitted, the net class's `diff_pair_width` (see above). With `--impedance` it is the min-width floor and the no-stackup fallback |
| `--impedance` | - | Target differential impedance (ohms, e.g. 100): solves each layer's leg width from the board stackup at the gap the pairs are BUILT at -- `--diff-pair-gap` after every floor above, or, with it omitted, each pair's own class gap -- and records that gap with the declaration (#1630). Pairs of one call built at different gaps get one width per layer, which is said; route each gap in its own call. `check_impedance.py` reads the declared ohms back off the shipped width and P/N gap (disclosure) |
| `--impedance-declare-only` | off | With `--impedance`: record the target ohms and the gap each pair is built at (a `declare_only` net_impedance record) and change nothing else -- the pairs route as without `--impedance`, at their class geometry, and `check_impedance.py` grades the shipped width and P/N gap against the ohms. No later step recomputes widths from such a record. For a pair class the project solved itself (#1630); the Differential tab's Declare Only box |
| `--coplanar-gap` | - | Declares that every pair in the call runs through a same-layer ground pour this far (mm) from each trace's outer edge, so outer layers use the coplanar-waveguide model (requires `--impedance`; see [configuration.md](configuration.md#differential-pair-options-route_diffpy-only)) |
| `--diff-pair-centerline-setback` | 2x P-N dist | Distance in front of stubs to start centerline (mm) |
| `--max-setback-angle` | 45 | Half-angle of the setback angle scan (degrees) |
| `--routing-clearance-margin` | 1.0 | Multiplier on the track-to-via distance that sets the P/N via offset and the centerline's via keep-out (1.0 = minimum DRC) |
| `--diff-chamfer-extra` | 1.5 | Chamfer of pair-centreline meanders, as a multiple of the P/N half-pitch (>1 keeps P and N from crossing) |
| `--min-turning-radius` | 0.2 | Minimum turning radius for pose-based routing (mm) |
| `--max-turn-angle` | 180 | Max cumulative turn angle (degrees) to prevent U-turns |
| `--polarity-swap-nets` | (none = deny all) | Glob patterns naming the pairs ALLOWED to resolve a P/N mismatch by a pad-net swap (#279). `'*'` = all pairs; omit for no swaps ever |
| `--no-gnd-vias` | false | Disable GND via placement near signal vias |
| `--swappable-nets` | - | Glob patterns for diff pair nets that can have targets swapped |
| `--crossing-penalty` | 1000.0 | Penalty for crossing assignments in target swap optimization |
| `--debug-lines` | false | Output debug geometry on User.3/4/5/6/8/9 layers |
| `--stub-proximity-radius` | 2.0 | Radius around stubs to penalize routing (mm) |
| `--stub-proximity-cost` | 0.2 | Cost penalty near stubs (mm equivalent) |
| `--bga-proximity-radius` | 7.0 | Radius around BGA edges to penalize routing (mm) |
| `--bga-proximity-cost` | 0.2 | Cost penalty near BGA edges (mm equivalent) |
| `--track-proximity-distance` | 2.0 | Radius around routed tracks to penalize (mm, same layer) |
| `--track-proximity-cost` | 0.0 | Cost penalty near routed tracks (0 = disabled) |
| `--mps-reverse-rounds` | false | Route most-conflicting MPS groups first (instead of least) |
| `--diff-pair-intra-match` | false | Match P/N lengths within each diff pair (meander shorter track) |
| `--diff-pair-intra-lane` | - | Match, record and grade each intra-matched pair on its **lane**, the copper path between two pads, instead of total copper (#1869): `auto`, or `P_NET=REF.PAD:REF.PAD ...` (the N member's pads are its pads on the same two parts; name it too, `N_NET=REF.PAD:REF.PAD`, when its pads are on other parts, #1970) |
| `--ac-couple-match` | false | Match an AC-coupled pair end to end across its series caps (see [Length Matching](length-matching.md#differential-pairs)) |

## Track Proximity Avoidance

The `--track-proximity-distance` and `--track-proximity-cost` options penalize routes that run close to previously routed tracks on the same layer. This spreads routes apart, which can rescue a congested board, but across the corpus it ADDS DRC violations (#584: +119 to +244 at cost 2), so it is a retry lever: re-run with it, compare, and keep whichever grades better. Disabled by default (cost = 0).

**Note:** Track proximity works correctly for differential pair routing (pose-based A*).

## Target Swap Optimization

For swappable diff pairs (e.g., memory data lanes where any source can connect to any target), the router can optimize target assignments to minimize crossings.

### Usage

```bash
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*rx*" \
    --swappable-nets "*rx*"
```

### How It Works

1. **Chip boundary detection** - Identifies source and target chips from pad positions
2. **Boundary position computation** - "Unrolls" each chip's boundary into a linear ordering
3. **Crossing detection** - Two routes cross if their source order is inverted relative to their target order
4. **Hungarian algorithm** - Finds optimal assignment minimizing total cost (distance + crossing penalty)
5. **Pad net swapping** - Swaps target pad net assignments in the PCB data before routing

The crossing penalty (default 1000) heavily discourages crossing assignments, prioritizing non-crossing routes even if they're slightly longer.

## Length Matching for Differential Pairs

Differential pairs support length matching with trombone-style meanders. This works for both single-layer and multi-layer routes:

- **Single-layer routes**: Meanders are added to straight sections of the centerline, then P/N paths are regenerated
- **Multi-layer routes**: Meanders are applied to same-layer straight sections, preserving via positions. GND vias are regenerated after meander application
- **Via barrel length**: Route length calculations include via barrel length (parsed from board stackup) for accurate length matching that matches KiCad's measurements
- **Pad-to-die length**: each leg also carries its pads' `(die_length ...)` (#1248), the term KiCad's skew tuner and skew DRC add, so inter- and intra-pair matching equalize the lengths KiCad compares. In a match group a pair is its larger leg, each leg its own copper plus its own end pads' term, as KiCad's pair tuner measures it, so unequal legs (no intra-match) are exact too; a multipoint pair counts only its matched leg's terminals. Copper alone matches KiCad only on a board that declares none
- **Stub via barrel length**: BGA pad vias in stubs are included using the actual stub-layer-to-pad-layer distance (not the full via span)

### Intra-Pair P/N Length Matching

On a whole board you need none of this: one of the last steps of `autoroute.py`, and of its `--finish`, makes the two lines of each fast pair equally long on the finished board, across series capacitors too ([Matched Lengths](matched-lengths.md#the-two-lines-of-a-pair)). A pair that this step matched is held there to the tolerance recorded here.

Use `--diff-pair-intra-match` to match P and N track lengths within each differential pair in this step. This is useful when P and N have different lengths due to:
- Connector regions near pads
- Curves (inner vs outer radius)
- Different via positions

When enabled:
1. After routing and inter-pair length matching, the router measures P and N
   **on the board's copper** (#1303, `net_queries.net_signal_length`): the
   pad-to-pad copper path of a 2-pad member, the copper of a larger one with
   every dead-end branch trimmed, plus pad-to-die -- what the post-route cleanup
   will leave of it. The routing result alone is not that copper: a hybrid
   escape or seam re-ask returns no stub lengths, and on imx6ulz DQS0 the result
   read P 12.00 < N 13.08 while the board had P 21.31 > N 16.82. A member whose
   pads are not joined yet falls back to the result's own sums (segments plus
   recorded stub lengths), as before. The copper kept is measured as KiCad's
   skew DRC measures it (#1623): copper inside a pad that the run carries is
   charged, a run ending at a pad's anchor is charged from the pad's outline,
   and a via the stackup between the layers it joins. A track that ends inside
   a via is charged from where it enters the via straight to the centre, the
   line KiCad's skew DRC measures and the copper the post-route cleanup's
   via-centre bridge leaves (#1583; step 6 reports what ships)
2. If the difference exceeds `--length-match-tolerance` (default 0.1mm), meanders are added to the shorter track. When the first bump count falls short because foreign copper beside the leg clamps its bumps, more bumps are added at a lower amplitude (never above `--meander-amplitude`) before the pair is reported `meanders-ran-out` (#1583)
3. The meanders are placed with clearance checking against the other track of the pair
4. For polarity-swapped pairs, stub lengths are correctly recalculated using post-swap assignments (P gets P_source + N_target stubs, N gets N_source + P_target stubs) -- in the fallback; the board copper already carries the swap
5. A multipoint pair's meander lands in the **leg** that held the copper it
   replaced (`length_matching._splice_into_legs`), as group matching's does: the
   writer emits the per-leg dicts, so a meander written only to the merged
   bookkeeping dict shipped beside the leg's original straight run, which
   shorted the bump out (imx6ulz CLK0; `KICAD_BOARD_LEDGER=1` reported the net
   diverged)
6. **The verdict is read off the shipped copper** (#1303). The board the matcher
   measures (step 1) is the one BEFORE the post-route cleanup, so what ships can
   still differ by what the cleanup trims or collapses (imx6ulz CLK0: the matcher
   reached 0.001 mm, the board shipped 0.214 mm).
   Once the board is final, `length_matching.regrade_intra_pair_reports` sets each
   `intra_pair_matching` record's `delta_mm` to the shipped skew (KiCad's
   measure, `net_queries.diff_pair_skew`) and its `status` from it: `matched` /
   `within-tolerance` inside `--length-match-tolerance`, `unmatched` over it
   (`reason` keeps the matcher's own, or `copper-skew-over-tolerance` when the
   matcher believed it matched, or `not-measured` when a member's pads are not
   joined). `matcher_status` / `matcher_delta_mm` keep what the matcher reported;
   `delta_before_mm` stays the matcher's estimate. The `Intra-pair (shipped
   copper)` console line prints the regraded verdict
7. **A pair the cleanup moved out of its tolerance is matched again** (#1622),
   before the regrade, on the copper the cleanup left
   (`length_matching.rematch_intra_pairs_on_shipped_copper`): a graze re-bend
   took 1.378 mm out of a member matched to 0.089 mm, and the pair shipped at
   1.466 mm against 0.127 mm. Every pair with a single coupled result whose
   shipped skew (`diff_pair_skew`) is over its tolerance is meandered once more,
   and the new copper is kept only when that skew goes down; otherwise the
   copper is left exactly as the cleanup left it. The record's `rematch` says
   what happened (`skew_before_mm`, `skew_after_mm`, `kept`), and on a kept one
   `matcher_status` / `matcher_delta_mm` are the second pass's

```bash
# Enable intra-pair matching
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*DQS*" \
    --diff-pair-intra-match

# Combine with inter-pair matching
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*DQS*" "*CK*" \
    --length-match-group auto \
    --diff-pair-intra-match
```

**Execution order**: Inter-pair matching runs first (on centerline), then intra-pair matching adds meanders to individual P/N tracks. This order is intentional - inter-pair regenerates P/N from the meandered centerline, so intra-pair must run last to preserve its meanders.

**A pair with a branch (`--diff-pair-intra-lane`, #1869).** KiCad's skew DRC, and
so the default here, sums ALL of a member's copper. A pair whose members each
branch to a third pad -- a protection part, a termination -- cannot be matched in
both senses: matched pad to pad, its total copper differs by the branches and
`check_drc.py` fails it against the tolerance the pair step recorded; matched in
total copper, the signal paths differ. With a lane the pair is matched, recorded
and graded on the copper path between two pads, and a branch is a stub:

```bash
# the two terminals the pair step routes the pair between
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "/DATA*" \
    --diff-pair-intra-match --diff-pair-intra-lane auto

# or name the P member's two pads; the N member's are its pads on the same parts
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "/DATA*" \
    --diff-pair-intra-match --diff-pair-intra-lane "/DATA+=J1.5:IC4.10"

# or name both members' pads: a pair whose members end on different parts
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "DPA_*" \
    --diff-pair-intra-match --diff-pair-intra-lane DPA_P=C1.1:J1.1 DPA_N=C2.1:J1.2
```

A named member keeps the two pads named. A member not named takes its one pad
on each of the two parts its twin's lane ends on, so one entry per pair is
enough when both members end on the same two parts. A pair whose members each
run through their own series part (USB D+/D- through two resistors, a
DC-blocked pair through two capacitors; `kicad_files/cap_chain.kicad_pcb`'s
`DPA_P` runs C1.1 - J1.1 and `DPA_N` C2.1 - J1.2) has no pad of the twin on
that part: one entry refuses with `DPA_N has 0 pad(s) on C1 (none), so its end
of the lane is not decided; name that member's lane too`, and the lane is given
by naming both members (#1970). The same holds for a pair whose twin has two
pads on one of the parts (`has 2 pad(s) on IC4`). Naming both is also how to
give the N member a lane other than the derived one. The entries come in
either order. A member named in two entries must name the same two pads in
both, in either order (the last entry's order is recorded); an entry naming
other pads for it refuses, naming both entries.

The pads are recorded with the tolerance (`kicad_routing_tools.intra_pair_tolerance`,
`lane: {p: [...], n: [...]}`), so later steps and graders read the same path.
`check_drc.py` prints `Recorded lane (route_diff, #1869): ... skew 0.1050 mm on the
lane` with each member's stub length, carries the rows in `--json` under
`recorded_lanes`, and `board_score.py` adds `lane` and `lane_skew_mm` to the pair's
record beside the total-copper `skew_mm`.

`auto` is the pair step's own two end terminals: a two-terminal pair's two, a
multi-point pair's coupled legs' ends (a branch the step leaves for a later step
is not the lane, however long). N's lane ends on the same two parts as P's; a
pair whose coupled legs do not form one path, or whose P and N end on different
parts, gets no lane, is matched on total copper, and the step says why (a pair
whose members end on different parts takes a lane by naming both). A lane
applies only to a pair the step intra-matches (with no `--diff-pair-intra-match`
the step says the lane is unused) and that no `.kicad_dru` skew rule binds: KiCad
grades such a rule on total copper, so that pair is matched on total copper, and
the console line, the record and the step's `intra_pair_matching` row say so
(`lane_ignored`). A lane naming a net no pair of the step has, or pads its nets
lack, refuses with the reason (exit 2). In the GUI it is the differential tab's
**Intra-pair lane** field.

### Time Matching

Use `--time-matching` as an alternative to length matching when routes traverse layers with different dielectric properties. Time matching accounts for the different signal propagation speeds:

- **Outer layers (microstrip)**: ~5.9 ps/mm for typical FR4 under a solder mask
- **Inner layers (stripline)**: ~6.9 ps/mm for typical FR4

This is useful when differential pairs in a group are routed on different layers. Time matching ensures equal propagation delay rather than equal physical length.

```bash
# Time match differential pairs
python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*DQS*" \
    --length-match-group auto \
    --time-matching \
    --time-match-tolerance 1.0
```

## Limitations

1. **Polarity swap** - Off by default; allow it per pair with `--polarity-swap-nets <patterns>` (`'*'` = every pair; the GUI's "Polarity-swap allowed nets" field, empty by default). Only allow pairs an endpoint can compensate (FPGA generic I/O, polarity-tolerant SerDes) - never USB/MIPI/TMDS (#279). For a denied pair, a suspected mismatch is routed as laid (no swap, rejected if P and N cross) and with the connectors out the opposite side at one end (bare-pad endpoints only); a pair a flip resolved, or (when none of those routes, the swap is probed) one the swap alone would have coupled, is listed in `polarity_swap_denied_pairs` in the JSON summary (#1802)
2. **Fixed spacing** - Spacing is constant along each layer of the route (no tapering); with per-layer widths each layer keeps its own pitch
3. **Grid snapping** - Centerline endpoints snap to grid for the search; the
   terminal endpoints of the generated geometry are un-snapped back to the
   exact setback positions so the connector fan stays centered between the
   pads (snapping could bias it half a grid cell toward one pad and graze it)
4. **Multi-point pairs** - Routed as a chain of terminals; mid-track taps are
   geometrically impossible for a pair, and each terminal supports at most
   two legs (one per side of its escape axis)
