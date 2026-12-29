# BGA Fanout Generator

The inner balls of a BGA (ball grid array) cannot be reached by a router working from outside. `bga_fanout.py` leads a
track or a via from every ball that needs one out of the array, to a point where `route.py` can take it up. Run it for
each such part before the routing steps; the
[autorouter](../../docs/utilities.md#deterministic-plan-router-autoroutepy) and the `/plan-pcb-routing` skill do so by
themselves.

## Features

- **Generic BGA support** - Works with any BGA package pitch and size
- **Any placement angle** - The grid/channel/escape logic is global-axis-based, so a
  BGA placed at a non-orthogonal angle (anything other than 0/90/180/270°) is routed
  by rigidly rotating the whole board into the footprint's own frame, running the
  pipeline there, and mapping the resulting tracks/vias back (issue #137). The transform
  is an isometry, so the result is identical to solving the un-rotated board; orthogonal
  placements skip it entirely and are unaffected. Foreign-pad clearance is exact, including
  for rotated rectangular neighbours (both the routing obstacle map and the explicit
  pad-collision test honour each pad's rotation).
- **Either face** - A BGA on the back fans out as the mirror of the same BGA on the
  front: the whole board is turned over in memory (every part to the other face, y
  mirrored about the board's centre line, every layer swapped, pad locals re-derived
  under the parser's convention), the pipeline runs on the part now on F -- the
  rotation transform above still applies after it -- and the copper is mirrored back
  (`bga_fanout/flip_frame.py`), so a board and its mirror get the same escapes. A part on the
  front skips it entirely.
- **Differential pairs side by side** - the pairs of the part, [as every step tells them](../../docs/differential-pairs.md#identifying-differential-pairs), are laid
  before all other balls, P and N on one layer and together from the array on; see
  [Differential pairs first](#differential-pairs-first)
- **Collision-free routing** - Automatic layer assignment to avoid conflicts
- **Multi-layer support** - Distributes routes evenly across available layers
- **Adjacent same-net optimization** - Connects neighboring pads on same net directly
- **Existing fanout detection** - With `--check-for-previous`, skips pads that already have fanouts
- **Existing copper kept off** - Whichever way it goes, an escape keeps its clearance from the tracks
  and vias the board already has, a via on every layer it passes, whether or not their net has a ball in
  this call; only its own net's track it may meet. A ball left without a way out is failed and named
- **Spare pins skipped** - A net with one pad on the whole board (an NC ball) gets no escape; it would only burn a channel (`skipped_nc` in the summary)
- **Via management** - Adds vias only for SMD pads on non-top layers (through-hole pads connect all layers)
- **Under-pad escape for dense arrays** - An alternate engine (`underpad`, tried automatically by the default `auto`) that escapes fully-populated BGAs the channel router can't (see [Escape methods](#escape-methods))
- **Plane balls dropped to vias, or served by the pour** - see [Plane-ball drops](#plane-ball-drops-424)
- **Board rules honoured** - the board's per-layer `.kicad_dru` clearance rules (#498: the
  escape clearance is floored at the largest rule on the escape layers), the project's
  same-net-pad record (#581), and the fab floors and escalation policy every routing step
  shares (`--fab-tier` / `--escalation`, below); net classes (#1529) and the `.kicad_dru`
  clearance rules scoped by net class or item type and the track-scoped ones (#1565), below;
  a `track_width` rule above `--track-width` for nets of the part, for which the whole array
  is spaced ([how](../../docs/utilities.md#bga-fanout-generator-bga_fanoutpy))
- **Rules not held, named** - as it ends, a fan-out names each `.kicad_dru` rule that binds copper
  it laid and that it does not hold (`NOT honoured`, `RULE GUARD`), whichever escape laid it; see
  [What a step says of them](../../docs/configuration.md#what-a-step-says-of-them-2291)
- **Staggered packages refused** - a staggered no-lead array (AQFN and friends) is not a
  ball grid: its rows read at half the real pitch. bga_fanout stops in a second and prints
  the `qfn_fanout.py ... --escape-method underpad --allow-via-in-pad` command that handles
  it (#500; `KICAD_ALLOW_STAGGERED_BGA=1` runs anyway)

## Usage

```bash
# Basic fanout
python3 py_router/bga_fanout.py kicad_files/input.kicad_pcb --component U3 --output kicad_files/output.kicad_pcb

# With net filter (include pattern)
python3 py_router/bga_fanout.py kicad_files/input.kicad_pcb --component U3 --output kicad_files/output.kicad_pcb --nets "*DATA*"

# With exclusion pattern (all nets except GND and VCC)
python3 py_router/bga_fanout.py kicad_files/input.kicad_pcb --component U3 --output kicad_files/output.kicad_pcb \
    --nets "*" "!GND" "!VCC"

# The LVDS nets, their pairs side by side at the pair step's gap
python3 py_router/bga_fanout.py kicad_files/input.kicad_pcb --component IC1 --output kicad_files/output.kicad_pcb \
    --nets "*lvds*" --diff-pair-gap 0.127 --primary-escape vertical

# Specify layers
python3 py_router/bga_fanout.py kicad_files/input.kicad_pcb --component U3 --output kicad_files/output.kicad_pcb \
    --layers F.Cu In1.Cu In2.Cu In3.Cu B.Cu
```

## Net Pattern Syntax

The `--nets` option supports fnmatch-style wildcards (`*`, `?`) and exclusion patterns:

| Pattern | Description |
|---------|-------------|
| `*DATA*` | Nets containing "DATA" |
| `/*` | Nets starting with "/" (hierarchical) |
| `!GND` | Exclude net named "GND" |
| `!*VCC*` | Exclude nets containing "VCC" |
| `"*" "!GND" "!VCC"` | All nets except GND and VCC |
| `D[3]` | The net named `D[3]` (a pattern that spells a board net is that net, not a `[...]` class, #1641) |

**Note:** Nets starting with "unconnected-" (KiCad pins not connected in schematic) are automatically excluded.

**Selected nothing (#1641):** each `--nets` pattern that selects no ball on the part is printed and listed
in `JSON_SUMMARY`'s `unmatched`, with its `reason` (`not_on_part`, `single_pad`, `unconnected`, `no_such_net`); `requested` counts only what a
pattern selected. A `--nets` list none of whose patterns names a net on the board is refused, exit 2, with no
board written, as `route.py` refuses one.

## Options

| Option | Description | Default |
|--------|-------------|---------|
| `--component`, `-c` | Component reference | Auto-detect BGA (the first one found) |
| `--output`, `-o` | Output PCB file | kicad_files/fanout_test.kicad_pcb |
| `--layers`, `-l` | Routing layers | F.Cu B.Cu |
| `--track-width`, `--width`, `-w` | Track width (mm) | 0.3 |
| `--clearance` | Track clearance (mm) | 0.25 |
| `--via-size` | Via outer diameter (mm) | the board's Default class, else 0.5 |
| `--via-drill` | Via drill size (mm) | the board's Default class, else 0.3 |
| `--hole-to-hole-clearance` | Drill hole-to-hole floor of every via the step places (mm); the step prints the floor and its source, and records it as the output project's `min_hole_to_hole` when it places a via (#2106) | the board's `min_hole_to_hole`, else 0.2 |
| `--nets`, `-n` | Net patterns to include | All nets |
| `--diff-pairs`, `-d` | Which differential pairs leave side by side, as net patterns; with no pattern: none | every pair of the part, by the names of its nets |
| `--diff-pair-gap` | Gap between P/N traces (mm); give the pair step's | 0.1 |
| `--exit-margin` | Distance past BGA boundary (mm) | 0.5 |
| `--primary-escape`, `-p` | Primary escape direction | horizontal |
| `--force-escape-direction` | Only use primary direction | False |
| `--rebalance-escape` | Rebalance escape directions | False |
| `--check-for-previous` | Skip existing fanouts | False |
| `--no-inner-top-layer` | Prevent inner pads from using F.Cu, and with them the pairs they belong to (automatic when the ball gap cannot hold the track at clearance, #1518) | False |
| `--escape-method` | `auto`, `channel`, `underpad` (dense arrays) or `dogbone` (gap vias); see [Escape methods](#escape-methods) | auto |
| `--plane-drop` | `auto` = drop a via for every excluded plane-net ball after the signal escape (#424); `off` disables. `KICAD_FANOUT_PLANE_DROP=0/1` overrides either | auto |
| `--plane-net-layers` | The future plane plan, `NET:LAYER[,LAYER...]` per plane net (e.g. `GND:In1.Cu,In4.Cu P3.3V:In2.Cu`): a ball the declared pour will reach on its own layer gets no drop via (see [Plane-ball drops](#plane-ball-drops-424)) | none |
| `--same-net-pad-clearance` | `> 0` forbids via-in-pad: under-pad escapes and plane drops run dog-bone, a ball with no legal off-pad site fails visibly, and the value is recorded in the sibling `.kicad_pro` for later steps (#581). `-1` allows via-in-pad | the project's record, else allowed |
| `--grid-step` | Routing grid step (mm); escape stubs end on it (#149). Match the `--grid-step` you give `route.py` | 0.1 |
| `--layer-costs` | One cost per `--layers` entry, route.py semantics (#288): negative = no escape copper on that layer (e.g. a future plane layer), otherwise a weight in [1, 1000]; the channel engine fills cheaper layers first | none |
| `--add-teardrops` | Add teardrop settings to all pads and vias in the output | False |

The fab floor and escalation flags every routing step shares (`--fab-tier`,
`--fab-overrides`, `--escalation`, `--clearance-ceiling`, `--strict-sizes`) and
the post-run DRC-settings flags (`--no-fix-drc-settings`,
`--relax-drc-severities`, `--keep-thermal`, `--enable-used-layers`) are
described in [Configuration](../../docs/configuration.md#fab-tier-options). A
fan-out whose via cannot fit the pitch at the standard floor may escalate to the
advanced one under the default `--fab-tier auto`; it is warned and counted in
`JSON_SUMMARY.design_rules`.

### Sizing the escape via to the pitch (issue #158)

The channel engine runs one escape track down the **half-pitch** between adjacent
via columns, so the via, track, and clearance must fit it or an escape grazes
the vias beside it by a few µm (a sub-clearance DRC violation the fanout would
otherwise report as a clean `failed: 0`). The budget, per array:

```
via_size  ≤  pitch − track_width − 2·clearance        (one escape track per channel)
via_size  ≥  via_drill + 2·min_annular_ring           (fab floor)
```

Example: at 0.8 mm pitch with `--track-width 0.127 --clearance 0.1`, the escape
via must be ≤ 0.473 mm — **Ø0.5 grazes (every escape ~13 µm short), Ø0.45 is
clean** (pair with `--via-drill 0.25` to keep a 0.1 mm annular ring). When handed
infeasible params, `bga_fanout` prints a `WARNING: escape via ... busts the
half-pitch budget` and `JSON_SUMMARY.escape_budget` carries the same numbers.
It names a smaller via, narrower track or smaller clearance only when that value
clears the floor that would pin it back up (`fab_tiers.enforce_fab_floors`), and
says which it cannot be otherwise, as at 0.5 mm pitch on the fab floor's 0.25 mm
via, where neither fits (#1685); it always names `--escape-method dogbone`,
which runs no track between the via columns but is another escape, which may
drop balls this one does not. More escape layers is not a remedy: a via spans
them all. The grazes stay disclosed and are not a failure: `failed` counts
balls, and every one escaped. The `plan-pcb-routing` skill computes this
automatically.

On the **top layer** (the balls' own layer) the channel runs between two rows of
balls instead of vias, so it needs `ball gap ≥ track_width + 2·clearance`, where
the ball gap is the pitch minus the ball size (and the clearance a ball's own,
or the reach of its mask opening, where that is more). When it does not hold
(0.5 mm pitch with 0.35 mm balls leaves 0.15 mm), the channel engine keeps inner
balls off the top layer on its own, as `--no-inner-top-layer` does, and says so;
edge balls exit outward across no gap and keep it (#1518). A differential pair
with one ball on the outer ring and the other behind it goes with the inner
balls: the second ball's leg would run through such a gap, and a pair's legs
stay on one layer (#2287).

**The channel engine leaves no escape nearer to a ball of its own part than the
clearance (#2287).** What still passes one too near (beside a ball larger than the
others, or with a wider clearance of its own) is moved to another layer. If none
takes it, the escape comes off, a pair's with both legs, and counts as failed, so
that `auto` asks the under-pad engine for it. So does a pair that runs into another
escape, or the board's own copper, on every layer it may take. On a run with a
single layer, or with drilled balls, there is no other layer: a ball that no gap
lets out is not laid at all.

## Net classes: spaced pairwise, and kept (#1529)

`--clearance` is the Default class for the run. Every other net class is read
from the board's `.kicad_pro` (the GUI reads the live board's), as `route.py`
reads it, capped at `--clearance-ceiling` when one is given, and every pair of
the escape is spaced at KiCad's `max(clearance, class A, class B)`, which a
`.kicad_dru` rule on the layer replaces. The run prints `Netclass clearances
for N net(s) ...` when the board has any.

The escape engines space a run at one clearance, so the pair is priced from
both sides:

- **the obstacle's class** in the engines: the channel engine's obstacle map
  stamps a foreign track or via at its class and its pad map holds a pad at
  its class, and its foreign-pad trim keeps each escape at the pair's class;
  the under-pad engine stamps the part's own balls, the board's tracks, vias
  and pads, and its exact via/stub checks at the obstacle's class;
- **the escaping ball's class** after the escape (`class_clearance.py`): every
  pair of this run's copper is graded at its class with check_drc's own
  primitives. The escape of each ball whose copper sets a pair below its class
  (or that sits below a class of copper already on the board) is taken off,
  and those balls -- with any ball of a wider class the escape left bare --
  are escaped again with their class as the run clearance (the under-pad
  engine, against everything kept), lowest class first. What still falls short
  is taken off and reported unescaped. The run says so: `Net classes (#1529):
  N pair(s) ... re-escaping M ball(s) at their class`.

The #1518 top-layer gap test reads the class too: a ball whose own class
cannot fit the gap between the balls keeps its escape off the top layer, the
others keep it. No rescue rung lowers a classed ball's clearance below its
class. Plane drops are laid one class at a time, lowest first, each at its
class. A diff pair's P against its own N is spaced at `--diff-pair-gap` and
not re-graded here (`drc_grazes` still reports it).

## Class- and type-scoped `.kicad_dru` rules (#1565)

A `.kicad_dru` clearance rule scoped by net class or item type (the #1491
channel, e.g. `A.NetClass == 'HV' && B.NetClass == 'HV'`) and a track-scoped
class rule (#735) are held the way the route steps hold them, through the same
readers (`kicad_dru.install_pair_rule_channels`): the obstacle map stamps a
foreign track, via or pad at the rule, and `class_clearance.py` grades every
pair a rule binds -- at any clearance it was laid at, since a rescue rung can
lay copper below the run clearance -- and re-escapes the balls that fall short.
Balls alike to every rule re-escape together at the value a rule sets between
two of them, and a rule between such groups is held on the obstacle side, as a
class is; plane drops hold it the same way. What still falls short is reported
unescaped. The run prints `.kicad_dru: N class/type-scoped ... clearance
rule(s) held by this escape (#1565)`. A board with no such rule is unchanged.

A rule scoped with `(layer ...)` (#1897) is held too: it binds nothing asked
without a layer, so the check that sends a part's escape to the grading asks
it on each layer it names.

## A rule area over the ball field (#1843)

KiCad's last matching rule wins. A `.kicad_dru` clearance rule on a rule area
(`A.insideArea('ROOM')`, `intersectsArea`, read as the route steps read it:
`area_clearance`, `design_rules.AreaIndex`) binds every pair either item of
which meets the area, and replaces the net classes and every rule before it in
the file. When such an area encloses every ball, on every copper layer, and no
later area rule reaches the ball field (`area_view.part_view`), the escape is
spaced at the room's view: no class map, only the layer and class/type-scoped
rules after the room's rule, the run clearance raised to the room's value if
the room tightens it, and no rescue rung below it. The grading then prices a
pair touching the area at that view and a pair wholly outside it at the full
rules, so escape copper laid past the area still holds a wide class-pair rule
there (and is re-escaped when it does not). The run prints `Rule area: U1's
ball field lies in rule ...`. An area rule the reader cannot take for the
whole field (its condition is more than area predicates, its area misses a
ball or a copper layer) leaves the escape at the class and rule values, the
wider side, and the run says why. Plane drops and `qfn_fanout.py` keep the
class and rule values.

The writeback treats the classes as `route.py` does: kept without
`--clearance-ceiling`, each capped at `min(class, ceiling)` with it -- so a
class whose nets the part does not touch keeps its value. It used to lower
every class to the run clearance (#439), which hid copper laid below a class.
`drc_grazes` is graded at the written project's classes. In a chain pass
`--clearance-ceiling <floor>`, as on the route steps: under a ceiling at the
run clearance every class is at it and the escape is the one-clearance escape
it always was.

## Board edges and filled graphics (#1677, #1682)

The fanout does not route on the shared obstacle map, so it reads two things no
ball's copper may enter from the gates that speak for that map and for
`check_drc`, in `check_drc.py`:

- **`BoardEdgeGate`**: outside the outline, inside a cut-out, or within the edge
  clearance of either. The clearance is `laid_copper_edge_clearance`: the board's
  `min_copper_edge_clearance`, else `--clearance`, raised to the fab floor, and
  only `--clearance` on a project that sets `copper_edge_clearance` to `ignore`.
  There is no flag: the engine reads the board off `source_path`, on both fronts.
- **`FilledCopperGate`**: a filled copper graphic foreign to the net, by the rule
  the map and the checker use. A shape is own copper for the net it is tagged
  with and the nets its own pads lift it for; a via stays off a net tie's copper
  even for a tied net, since a drill cuts the bridge.

The under-pad engines stamp both into their grid (a graphic in `_Occ.owned`, which
is net-aware and takes no ball's home lift) and ask the gates for every via site
and stub. The channel engine holds the outline and cut-outs as collision tracks
(`board_copper_tracks`) and asks the gates in `manage_vias`. A ball that cannot
escape past them is dropped and named, like any other.

## Plane-ball drops (#424)

With any escape method, after the signal escape completes every SMD ball on a
**plane net** — a net excluded from `--nets` with ≥ 6 balls on the part, or an
excluded net that already owns a copper zone, is declared in
`--plane-net-layers`, or is a ground or a supply of the board, however few its
balls ([what tells one](../../docs/utilities.md#what-a-net-is-a-ground-a-supply-a-reference)) —
is dropped to a via immediately:
a dog-bone via in a free inter-ball gap (the #128 site allocator, exact-checked),
falling back to a pad-clamped via-in-pad tap. The ball is not routed anywhere;
the plane poured later picks the via up at fill. This claims the tap while the
under-package space is still open, instead of leaving the plane step to push a
via through the finished ball field (the #360 failure class). Existing same-net
connections are respected, so re-runs are idempotent; per-net counts are
reported in `JSON_SUMMARY.plane_drop`. Disable with `--plane-drop off`;
`KICAD_FANOUT_PLANE_DROP=0/1` overrides the flag either way (the
recorded-manifest A/B switch). With `--same-net-pad-clearance > 0` there is no
via-in-pad fallback: a ball with no free gap is left for the route step.
Every plane ball the call leaves with no copper is named with its reason, on
the console and in `JSON_SUMMARY.plane_drop.unserved` (`{ball, net, reason}`):
a drop that found no via site, or a net that a rule of the board allows no via
(#865). The other excluded nets whose balls it leaves
bare are counted on the console and named in `plane_drop.left_out`: signals
another step escapes, or a rail nothing tells, to be declared.

**Pour-direct.** A ball needs no drop via at all when a pour of its own net
already reaches it on the ball's own copper layer (the main fill component, not
an islet): the fill connects it, as human boards do for rail balls under an
outer-layer flood. A ball the fill just misses gets a short surface track into
the fill instead of a via (#652). `--plane-net-layers` extends this to pours
that do not exist yet: each declared (net, layer) is modelled as a board-sized
zone filled against the copper present now, and a ball that predicted fill
reaches skips its via. The per-net report counts these as `pour`.

**A pour-served ball is a promise (#678).** Each one is recorded, keyed
`"REF.PAD"`, in the output's `kicad_routing_tools.pour_served_pads` record (the
sibling `.kicad_pro`, merged across a chain's fanout steps). The route step's
in-run plane finalize audits every promise after routing; see
[route-plane.md](../../docs/route-plane.md).

## Escape methods

Every engine lays its tracks at 0, 45 or 90 degrees. An escape goes on in its
own line towards the grid point it ends on, and the hair between that line and
the point is its last piece, turned 45 degrees; the hair between a ball's centre
and the under-pad engine's search lattice is taken the same way, under the ball.
(In the frame of the array: one turned by an angle that is no multiple of 45
degrees has its escapes along its own rows.)

`--escape-method` selects the fanout engine:

- **`auto`** (default) - runs `channel` first and, if it drops any ball,
  retries with `underpad` and keeps whichever escapes more (#288).

- **`channel`** - the 45°-stub + channel router. Each ball jogs to a
  routing channel between the ball rows and runs out to the boundary. Full
  differential-pair support. Best for sparse/medium BGAs and signal-grouped escapes.

- **`underpad`** - a grid escape for **dense, fully-populated arrays** (issue
  #122). The channel router confines every layer to the gaps *between* ball
  rows, so on a fully-populated array a few channels over-subscribe and the
  deepest balls can't escape (e.g. ulx3s 22×22 dropped ~23 balls). The under-pad
  method instead drops a **via in each signal ball's pad** and routes it
  *straight under the pad field* on an inner layer (SMD pads only block their own
  layer), jogging into a between-ball channel only to dodge a via. Near-edge
  balls escape via-less on the BGA's own layer, keeping the rim clear so the
  deeper balls can run underneath. Balls are routed deepest-first (inside-out).
  Round a ball the search climbs in stairs of one lattice cell; they are laid as
  one straight piece and one diagonal, as long and as clear.
  A search that goes on for long is asked whether the ball has a way out at all,
  read off the pieces of free ground that hang together: one that is shut in is
  left at once, where the search would have gone everywhere first.

- **`dogbone`** - the under-pad engine with the escape via in the **diagonal
  inter-ball gap** instead of in the pad (issue #128): ball → short 45° stub
  (and a straight piece where the array's two pitches differ) →
  staggered gap via → inner-layer run starting at the via. This is the standard
  hand-layout escape pattern (the human ulx3s board is 100% dog-bone): the
  ball-grid positions stay free of barrels on the inner layers, opening the
  routing streets a via-in-pad grid closes, and the via ring never bulges into
  a small neighbouring ball (the #267 graze class -- daisho U2 went 31 → 1
  pre-cap-opt violations, at identical 113/113 escapes). Every gap site is
  validated against exact geometry (drill hole-to-hole, foreign rings, locked
  pads, the stub itself); a ball with no free gap falls back to via-in-pad, so
  dog-bone never escapes fewer balls than `underpad`. Coupled diff-pair escapes
  use each ball's gap via the same way (partner legs are checked against the
  partner's via explicitly).

  Notes / when to use it:
  - Use it when `channel` reports dropped balls (`failed > 0`) on a dense array.
  - **Power/plane nets are skipped as escapes** - but every skipped plane ball
    still gets a **plane-drop via** (below), so excluding them with `--nets` is
    all the setup a later plane pour needs.
  - **Differential pairs are escaped coupled** (issue #182), those that found no
    straight way ahead of the method ([below](#differential-pairs-first)):
    each pair's P and N exit on the **same layer**, converged to
    the diff spacing and extended past the boundary, so `route_diff` picks them
    up. Edge pairs escape **via-free on the top layer** (broadside pairs straight
    off the boundary; stacked pairs *END-ON*, the trail ball running through the
    gap beside the lead and converging behind it), which keeps the rim via-free so
    the **deeper stacked pairs escape
    END-ON on an inner layer** (via-in-pad, same layer for P/N) running underneath
    them. A pair that can't fit a coupled corridor falls back to single-ended
    (still connected, just not coupled). On `glasgow_revC` (BGA U30, 0.8 mm
    pitch) all 13 FPGA Z-pairs escape coupled and route_diff couples them.
  - Use a **small via and track** for the pitch - the escape needs one clean
    track between adjacent via-in-pads, roughly `via ≤ pitch − 2·track − 2·clearance`.
    For 0.8 mm pitch, `--via-size 0.35 --track-width 0.12 --clearance 0.1` works well.
  - Works for top- **and** bottom-side (B.Cu) BGAs - the via-less edge escape
    runs on the BGA's own layer.
  - **Movable passives' pads are soft keep-outs** (#278): escapes prefer to
    detour around foreign C/R/FB pads in the region (a wide cap between two
    escape legs can't be moved anywhere by the cap-placement step) and only
    graze one when boxed in - `place_fanout_clearance.py` then moves the cap.
    Keep-out disks are stamped against the pad/via's true coordinate, so a
    clear grid cell genuinely guarantees the clearance (no more few-µm
    VIA-SEGMENT quantization grazes).
  - **Existing tracks are obstacles whichever way they were drawn** (#1315):
    a board segment counts when its extent, grown by its keep-out, reaches the
    escape window, so a foreign track running INTO the ball field from outside
    blocks the escapes it crosses (on a layer this fanout routes) and the via
    sites it passes (on any copper layer, since a barrel spans the stack). The
    test used to be the segment's start point, which made such a track
    invisible or not depending on which end KiCad wrote first.

```bash
# Dense BGA that the channel router can't fully escape
python3 py_router/bga_fanout.py board.kicad_pcb -c U1 -o out.kicad_pcb \
    --layers F.Cu In1.Cu In2.Cu B.Cu \
    --escape-method underpad --via-size 0.35 --track-width 0.12 --clearance 0.1
```

## The lines of a crystal and of a radio before all

A crystal's two lines, and the line from a radio's ball through its matching parts to the antenna, are laid whole before any
ball is led out, on the part's own side and with no via, where they have such a way (`lines_first.py`,
[why](../../docs/crystals-and-antennas.md#the-lines-of-a-crystal-and-of-a-radio-come-first)). Their balls get no other way out.

## Differential pairs first

A pair is to run as one from the array on. Led out ball by ball, its two nets mostly leave on
two layers or some way apart, and the pair step finds no two ends to go on from. So the pairs
of the part whose two balls the call fans out are laid before all other balls, whichever method
does those (`pair_ways.py`). They are the pairs [every step takes for one](../../docs/differential-pairs.md#identifying-differential-pairs); `--diff-pairs` picks some
of them, and a bare `--diff-pairs` none.

A gap between two rows of balls mostly holds one track, not two. On the balls' own layer each
track of a pair takes the gap on its own side of the row, the outer balls ahead between them,
and the two meet past the last one: no via, and apart for a few millimetres only. On the other
layers vias stand in place of the balls and the same holds with their size. Together the two run
at `--diff-pair-gap`, raised to the clearance they are graded at and held inside the board's
`diff_pair_gap` rules on that layer, as the pair step builds them. The middle between their ends
stands on the routing grid (`--grid-step`), where the pair step sets out: from off the grid it
had to begin with a jog of both lines at one height, and there they stand nearer than their gap.
Where the pair step's tracks are wider than the fan-out's, give it that much more gap: its tracks
go on from these ends.

Every such way is priced for what it costs in the end, at the router's own price of a via
(7.5 mm):

- the vias in the two balls, and those at the far end if its pads are not on that layer;
- a pair already laid on that layer that it has to cross: two vias to change the layer, two more
  to come back to pads there;
- an outer ball shut in between the two tracks: two vias, for it leaves on another layer;
- its length out, where a millimetre inside the array counts three, and on to its far end;
- one via if P and N would arrive the wrong way round.

The cheapest one that keeps every clearance is laid, never to the far side of the array. The
other balls' vias to come keep their room, the outer balls their straight ways out; where vias
stand in the gaps (`dogbone`), the two tracks shut in no more balls than there are gaps between
them. A pair whose far pads stand on the balls' own layer chooses before one that has to go
down, the outermost first; one that finds no way left because those beside it hold the gaps it
needs goes before them, and one to three of them move over. An outer ball whose net a rule allows
no via is not shut in. What finds no way of this kind goes to the method with the other balls.

## Planned moves: following a caller's plan (full-move hints)

`generate_bga_fanout(..., escape_dir_hints=...)` takes, per pad (keyed by
board-frame pad position), either a bare face (`'left'`, `'right'`, `'up'`,
`'down'`) or a FULL planned move:

```python
{'face': 'down', 'exit': (x, y), 'layer': 'B.Cu',
 'kind': 'surface' | 'via_in_pad' | 'dogbone', 'site': (x, y) or None}
```

`exit` is a board point on the array's boundary line; only its coordinate
along the face is used (the gap). A rotated part's hints are transformed
into the routing frame with its pads (`rotate_frame.forward_transform`).
The channel engine reads the face of either form. The UNDER-PAD engine
(`escape_method='underpad'`; `'auto'` lets the channel engine take the
face first) follows a full move in its plan-follow phase, which lays the
planned balls to the most of their moves that can be achieved OVERALL:

* planned balls leave the generic phases; a `via_in_pad` ball's centre
  and a `dogbone` ball's asked site are reserved before any track is laid
  (the site validated exactly as the engine's own dog-bone chooser does:
  an inter-ball gap, clear of every registered copper and reservation,
  with a clear pad-to-site stub), the engine's own gap chosen when the
  asked one is not legal;
* every ball is routed to its EXACT move deepest-first: the A* takes a
  goal cell, the boundary cell at the asked gap, and may leave the window
  nowhere else; a `surface` ball on the top layer with no via, a
  `via_in_pad` ball diving at its pad to the asked layer, a `dogbone` ball
  running from its reserved site on the asked layer;
* a ball whose exact move is blocked NEGOTIATES: its blockers among the
  same call's committed escapes are found by routing the move on a
  snapshot of the occupancy taken before any commit, ripped, the ball
  laid exactly, the blockers re-laid, and the new state kept only if the
  score (escaped balls, then exact, then face+layer, then face, then
  fewer vias) rises -- at most 3 blockers per ball, 16 tries per call;
* what is still short degrades along the least damaging dimension: the
  nearest free gaps first (up to 6 pitches along the face, both ways),
  then the other layer/kind, then any face;
* the outcome is printed per ball (`Plan-follow: ... exact N, face+layer
  N, ...`, one line per ball that lost a dimension, the negotiation
  ledger) and returned in `pcb_data._fanout_plan_report` as
  `{net: {'asked', 'face', 'gap', 'layer', 'kind', 'got', 'level'}}`.

Balls with a bare-face hint, or none, run the unchanged phases. Two
engine facts a planner must respect, both measured: a via cannot sit in
a diagonal gap of a 0.65 mm pitch array unless it is small enough (0.45
fails by 5 um at 0.1 clearance; 0.25/0.15 fits), and a partial re-fan of
an already-fanned array must use the under-pad engine -- the channel
engine assigns channels without treating the unmoved nets' existing
stubs as occupants and lays new escapes over them.

## After fanout: optimize decoupling-cap placement (issue #130)

A fanout drops vias near the ball field. Where a foreign-net via lands under a
decoupling cap placed at a ball, the via copper overlaps the cap pad — a real
`PAD-VIA` DRC violation at the clearance floor. The fix is *placement*, so run
[`place_fanout_clearance.py`](../../py_placer/placement/README.md) on the **fanned** board
to nudge those caps clear and pull each pad toward its nearest same-net ball
(so a power/GND via dropped there later shares the via):

```bash
python3 py_placer/place_fanout_clearance.py out.kicad_pcb capclean.kicad_pcb --clearance 0.1
```

Use the same `--clearance` as the fanout. It only moves 2-pad caps near a BGA,
never overlaps caps, and is a no-op when nothing collides. The pass is
board-global (it reads every via and every BGA), so run it **once, after all
fanouts**, before signal routing: per-BGA runs compound the displacement. (GUI:
the "Optimize decoupling cap placement" checkbox on the BGA fanout tab does this
automatically.)

## Module Structure

```
bga_fanout/
├── __init__.py          # Main fanout logic and public API
├── types.py             # Data types: Channel, BGAGrid, DiffPairPads, FanoutRoute, create_track
├── escape.py            # Escape channel finding and assignment
├── reroute.py           # Collision resolution and rerouting
├── layer_balance.py     # Layer rebalancing for even distribution
├── layer_assignment.py  # Layer assignment for collision avoidance
├── underpad.py          # Under-pad grid escape engine (dense arrays, #122), plane drops
├── rotate_frame.py      # Non-orthogonal parts: route in the footprint's own frame (#137)
├── flip_frame.py        # Back-side parts: route the board turned over, mirror back
├── tracks.py            # Track generation and collision detection
├── geometry.py          # 45° stub and jog calculations
├── collision.py         # Low-level collision detection utilities
├── grid.py              # BGA grid analysis
├── diff_pair.py         # Differential pair detection
├── pair_ways.py         # The pairs' own ways out, laid before all other balls
└── constants.py         # Configuration constants
```

### Key Components

- **`generate_bga_fanout()`** - Main function that generates fanout tracks
- **`generate_tracks_from_routes()`** - Converts FanoutRoute objects to track dictionaries
- **`find_differential_pairs()`** - Finds P/N pairs in a footprint; `own_pairs()` those a call fans out whole
- **`pairs_first()`** - Lays each pair's cheapest way out, P and N side by side, before the method
- **`assign_layers_smart()`** - Assigns routes to layers avoiding collisions
- **`rebalance_layers()`** - Rebalances routes across layers for even distribution
- **`detect_collisions()`** - Detects track spacing violations between nets and pairs
- **`pair_self_collisions()`** - Detects a diff pair's two legs colliding with each other (#1684): the `Validated:` line reports legs closer than the pair's spacing, and a pair whose legs touch is dropped and reported failed
- **`resolve_collisions()`** - Attempts to fix collisions via rerouting
- **`OwnBalls`** - Measures an escape against the part's own balls, at the clearance check_drc grades the pair at (#2287)
- **`pairs_in_the_way()`** - The pairs to take off so that none runs into another escape: `resolve_collisions()` can only move a pair to another layer
- **`BGAGrid`** - Analyzes BGA pad grid geometry
- **`FanoutRoute`** - Represents a single pad's fanout route
- **`Channel`** - Routing channel between pad rows/columns

## Output

The fanned board is written to `--output` (passed through unchanged when there
is nothing to fan, so a chain always has a next input), and the run ends with a
`JSON_SUMMARY:` line: `requested` / `escaped` / `failed` / `unescaped_nets`
(balls actually attempted, so skipped plane balls and already-fanned nets are
not counted), `skipped_nc`, `clearance`, `track_width`, `layers`, `drc_grazes`
(a `check_drc` pass over the output at `--clearance`: `pad_via`,
`via_segment`, `pad_segment`, `segment_segment`, `segment_crossing`, `total`; #130),
`escape_budget` (the half-pitch overrun and `can_take_effect`, `{}` when the via
fits; #1685),
`min_clearance_used`, `deferred_fanout_nets` (nets deliberately left for the
route step; empty by default), `plane_drop` (per-net
`gap`/`in_pad`/`existing`/`pour`/`failed` counts and the promised
`pour_served_pads`), `env_knobs`, and `design_rules` when a feature was
delivered below its requested size. Unless `--no-fix-drc-settings`, the output's
`.kicad_pro` DRC floors are lowered to what the fanout used (#160), so the next
step and `check_drc` grade at it.

## Algorithm

1. **Grid Analysis** - Detect BGA pitch, grid size, and boundary
2. **Channel Calculation** - Identify routing channels between pad rows/columns
3. **Escape Direction Assignment** - Determine which edge each pad exits toward
4. **Adjacent Pad Connection** - Connect neighboring pads on same net directly
5. **Layer Assignment** - Distribute routes across layers to avoid collisions
6. **Track Generation** - Create 45° stubs, channel segments, and exit jogs
7. **Collision Resolution** - Reassign layers or reroute to resolve conflicts
8. **Layer Rebalancing** - Even out route distribution across layers
9. **Via Management** - Add vias for SMD pads on non-top layers. A neighbour
   link off the top layer gets a via in BOTH balls it joins, since the layer
   passes move it and its anchor ball's route independently; a link refused
   either via is dropped, and dropping an escape takes off only the vias no
   kept escape still reaches its ball through
