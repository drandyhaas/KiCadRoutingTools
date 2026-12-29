# QFN/QFP Fanout Generator

The pins of a fine-pitch QFN or QFP stand closer together than the router's grid. `qfn_fanout.py` leads a track from
each pin away from the part, to a point where `route.py` can take it up. Run it for each such part before the routing
steps; the [autorouter](../../docs/utilities.md#deterministic-plan-router-autoroutepy) and the `/plan-pcb-routing` skill
do so by themselves.

A part is fanned out by one of two methods: the **stub fanout** described below, or the part's **lattice** (every lane
of the part planned together, the stub fanout its backup part by part). The default, `--method auto`, lays the lattice
on a board with a copper layer between its outer two and the stub fanout on a board without one; `--method lattice` and
`--method stubs` force one. See [The lattice method](#the-lattice-method---method-lattice).

## Features

- **Generic package support** - Works with any QFN/QFP package regardless of pin count or size
- **Automatic geometry detection** - Analyzes pad positions and sizes to determine layout
- **Rotation-agnostic** - Edge classification runs in the footprint's local frame and the
  escape follows each pad's own long axis, so packages placed at any board angle (including
  non-orthogonal, e.g. an LQFP144 at -135°) fan out correctly. The previous global-bounding-
  box edge detection saw a rotated part as a diamond and escaped almost none of its pads.
- **Every piece at 0, 45 or 90 degrees** - a stub leaves its pad straight; toward the ends of a
  row it turns 45 degrees outward, the nearer the end the earlier, and its row turns like a
  bundle: no two diagonals closer than the pins (see [Stub pattern](#stub-pattern)). The same
  holds of the lattice's lanes and the via-drop's stubs. Only a part turned by an angle that is
  no multiple of 45 degrees has pieces at another one: out of each pad, along the pin, as far as
  it takes to clear the pad
- **Side detection** - Automatically determines which side each pad is on
- **Neighbour escape room** - A stub stops at the midline of any gap it shares with
  another chip's pins (a QFN, QFP or two-row IC with at least 8 perimeter pads):
  each chip's would-be stubs, cut at that midline, are copper the other's must
  clear. Only what lies past the straight escape yields; the escape never does. So two
  chips side by side get the same stubs whichever is fanned out first
  (`tests/test_qfn_neighbour_escape_room.py`).
- **A stub ends on a same-net pad it reaches** (#1332) - every clearance test skips
  same-net pads, so a fan could clip its pin's own decoupling cap and run on past it,
  leaving a dangling tail route.py keeps as input copper. Each stub is now walked
  against the exact pad copper and ends at its deepest contact with the first
  same-net pad it overlaps. If that contact joins through a web below the board's
  connection-width floor (a corner graze), a short closing piece runs into the
  pad (two, at 45 and 90 degrees, where it is longer than a grid step) -- the
  same connector close_soft_joints adds (#416), decided by the same KiCad-exact
  erosion -- and only if it clears every foreign object. Such a stub has
  no tip for the router to launch from, so it is left out of the endpoint check.
- **Collision validation** - Checks endpoint spacing after generation
- **Pad-geometry sanity check** - Runs `check_pads.py` on the component first; if its pads
  overlap (a sign the pad rotation/size is modelled wrong) it warns before escaping.
- **Board rules honoured** - a `.kicad_dru` clearance rule for the escape layer replaces
  `--clearance` exactly (the stubs live on one layer, #498); stubs and vias keep the board's
  copper-to-edge clearance; a `--width` below the board's fab track floor is clamped up to
  it (#223); where a `track_width` rule holds nets of the part above `--width`, the whole part
  is spaced for the widest of them and each stub drawn at its own net's width (unless that
  leaves more nets without an escape than leaving those to the route step does); the project's
  same-net-pad record (#581) is read.
- **Rules not held, named** - as it ends, the step names each `.kicad_dru` rule that binds copper
  it laid and that the method that laid it does not hold (`NOT honoured`, `RULE GUARD`); see
  [What a step says of them](../../docs/configuration.md#what-a-step-says-of-them-2291).
- **Auto-pick** - with no `--component`, the QFN (else QFP) candidates lose connector and
  marker parts and are ranked by name (QFN/QFP/DFN/MLF in the footprint name), then pin
  count; the ranking is printed.
- **Not a QFN, said so** - a part whose pads span a single line (an edge-finger row, a
  single-row header) is refused by name and nothing is written (#1195).

## Usage

```bash
# Basic fanout
python3 py_router/qfn_fanout.py kicad_files/input.kicad_pcb --component U1 --output kicad_files/output.kicad_pcb

# With net filter (include pattern)
python3 py_router/qfn_fanout.py kicad_files/input.kicad_pcb --component U1 --output kicad_files/output.kicad_pcb --nets "*DATA*"

# With exclusion pattern (all nets except GND and VCC)
python3 py_router/qfn_fanout.py kicad_files/input.kicad_pcb --component U1 --output kicad_files/output.kicad_pcb \
    --nets "*" "!GND" "!VCC"

# Specify layer and track width
python3 py_router/qfn_fanout.py kicad_files/input.kicad_pcb --component U1 --output kicad_files/output.kicad_pcb \
    --layer F.Cu --width 0.15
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

**Note:** Nets starting with "unconnected-" (KiCad pins not connected in schematic) are automatically excluded,
and so is any net with **a single pad on the whole board** (#1342) -- a spare pin the schematic still names
(an unused DPHY/HDMI/SD lane on a CM4/CM5 module) has nothing to connect to, so its escape would be copper
that only blocks routing. This is bga_fanout's #122 rule (`single_pad_net_ids`), applied whatever `--nets`
says; the run prints `Skipping N single-pad/NC net(s)` and `JSON_SUMMARY` carries `skipped_nc`. Such a net
counts as neither requested nor failed.

**Selected nothing (#1641):** each `--nets` pattern that selects no pad on the part is printed and listed
in `JSON_SUMMARY`'s `unmatched`, with its `reason` (`not_on_part`, `single_pad`, `unconnected`, `no_such_net`); `requested` counts only what a
pattern selected. A `--nets` list none of whose patterns names a net on the board is refused, exit 2, with no
board written, as `route.py` refuses one.

**Interior pads a filter selected (#1717):** the surface fan has no edge for an interior pad, so a stub run
with `--nets` gives each interior pad its filter selects the under-pad via-drop after the fan (the
`--escape-method underpad` code, its clearance ladder, `--via-size`/`--via-drill`/`--allow-via-in-pad`), placed
clear of the fan's stubs. A pad the via-drop cannot place fails its net, as an underpad run does, and is
named in `JSON_SUMMARY`'s `skipped_interior` (`"U1.34"`) with one `WARNING` line. A run without `--nets` never
via-drops an interior or exposed pad and lists nothing.

**Power stubs drawn at `--width` (#1743):** the via-drop draws every pad-to-via stub at `--width`, and
`--power-nets` widens only a surface stub (where it fits, #1318). So `JSON_SUMMARY`'s `power_stubs_at_width`
lists each escape stub drawn at the track width on a net that reads as power or ground -- `pad` (`"U1.5"`),
`net`, `width` (as drawn), `escape` (`surface` or `via-drop`) and `why` -- with a console `NOTE` saying what
widens it. A net reads as power by the rules autoroute builds `--power-nets` from (`list_nets.
power_net_evidence`): a ground, a supply by its name, its pins or its parts, or a pour the board draws for it.
A surface stub of a net `--power-nets` names is not listed; a via-drop stub is, while its named width is wider
than drawn. Disclosure only: the copper is unchanged.

**The via a run sizes itself (#1775, #1795):** with no `--via-size`/`--via-drill` the via-drop's via starts at the
board's Default net-class via, as on `route.py` and the GUI fanout tab (0.45/0.25 when the board declares
none), raised to the board's `.kicad_dru` via rules (#1676) and, under `--escalation board` only, to its
Board Setup `min_through_hole_diameter`, `min_via_diameter` and `min_via_annular_width` round the drill (a
0.13 ring raises 0.45/0.25 to 0.51/0.25). Under the default `fab` it keeps its size; with `--no-fix-drc-settings` a via
laid below a Board Setup minimum is named in a `WARNING` line and in `JSON_SUMMARY`'s `board_setup_vias`
(`rule`, `min`, `vias`, `below`, `smallest_ring` / `smallest`). bga_fanout.py does the same, from the
same class via (0.5/0.3 when the board declares none).

A class via can be too large for the part's pitch (KiCad's stock Default class via is 0.6/0.3, against a
0.5 mm pitch QFN). So when the underpad via-drop still drops pads at every rung of its clearance ladder
(#1328) and the via was sized by the run, it steps the via down the fab via rungs, re-running the clearance
ladder at each, and keeps the run that drops fewest (`Via escalation (#1795)` on the console; every via laid
below the class via is a `via_diameter` row of `JSON_SUMMARY.design_rules`). An asked-for `--via-size` (or
the GUI's ticked via override) is drawn as asked. Nothing steps under `--escalation off`.

## Options

| Option | Description | Default |
|--------|-------------|---------|
| `--component`, `-c` | Component reference | Auto-detect QFN/QFP |
| `--method` | `auto` (the lattice on a board with a copper layer between its outer two, the stub fanout on a board without one), `stubs` (the stub fanout below, on every board) or `lattice` (the part's lattice on every board, the stub fanout its backup part by part; see [The lattice method](#the-lattice-method---method-lattice)) | the `KICAD_QFN_METHOD` knob, else `auto` |
| `--output`, `-o` | Output PCB file | kicad_files/qfn_fanout_test.kicad_pcb |
| `--layer`, `-l` | Routing layer for the stubs; any layer but the part's own warns, since the stubs then miss its SMD pads (#96). GUI: the QFN panel's **Escape layer** | the layer the part is mounted on |
| `--width`, `--track-width`, `-w` | Track width (mm) | 0.1 |
| `--extension` | How far past the pad's edge the straight escape runs before a stub may turn (mm) | 0.05 |
| `--clearance` | Clearance to other-net copper (mm). Omitted, it is the board's **Default net-class** clearance, as on `route.py` (0.1 only when the board declares no Default class); `--clearance-ceiling` caps it. GUI: the QFN panel's **Clearance** box, unchecked = the board's value (#1328) | the board's Default class |
| `--nets`, `-n` | Net patterns to include | All nets |
| `--grid-step` | Routing grid step (mm); stubs end on it (#149). Match the `--grid-step` you give `route.py` | 0.1 |
| `--escape-method` | `stub` (surface stubs) or `underpad` (via-drop); with `--nets`, `underpad` also escapes **interior (under-body) pads** (issue #410) | stub |
| `--via-size` | Underpad escape via outer diameter (mm) | the board's Default class, else 0.45 |
| `--via-drill` | Underpad escape via drill diameter (mm) | the board's Default class, else 0.25 |
| `--hole-to-hole-clearance` | Underpad escape: drill hole-to-hole floor of every via (mm); the step prints the floor and its source, and records it as the output project's `min_hole_to_hole` when it places a via (#2106) | the board's `min_hole_to_hole`, else 0.2 |
| `--board-edge-clearance` | Stub/via copper to the Edge.Cuts outline (mm); stubs are shortened or dropped, underpad vias near the edge rejected (#288) | the board's `min_copper_edge_clearance`, else `--clearance` |
| `--allow-via-in-pad` | Underpad escape: let the via overlap its **own** pad so it can stagger *inward* (via-in-pad) | off |
| `--same-net-pad-clearance` | `> 0` forbids via-in-pad (overrides `--allow-via-in-pad`) and is recorded in the sibling `.kicad_pro` for later steps (#581); `-1` allows it | the project's record, else allowed |
| `--add-teardrops` | Add teardrop settings to all pads and vias in the output | off |

The fab floor and escalation flags every routing step shares (`--fab-tier`,
`--fab-overrides`, `--escalation`, `--clearance-ceiling`, `--strict-sizes`) and
the post-run DRC-settings flags (`--no-fix-drc-settings`,
`--relax-drc-severities`, `--keep-thermal`, `--enable-used-layers`) are
described in [Configuration](../../docs/configuration.md#fab-tier-options).

### The lattice method (`--method lattice`)

**On by default where the board has inner copper layers.** The default method,
`--method auto`, picks by the board: the lattice where the board has a copper
layer between its outer two, the stub fanout where it has none
(`lattice_method.auto_stubs_reason`; the part's path is `stubs` with the
`fallback` `layers`). The lattice moves a lane it cannot keep on the pads'
layer to another layer, and on a two-layer board the one other layer is the
far side, which the route beyond needs for itself. `--method lattice` lays the
lattice on every board, `--method stubs` the stub fanout on every board; the
`KICAD_QFN_METHOD` knob (`auto`, `lattice` or `stubs`) sets the method of every
step that names none. The engine decides (`generate_qfn_fanout`'s `method`,
`lattice_method.resolve_method`, the one default `lattice_method.DEFAULT_METHOD`),
so the CLI, a recorded chain, autoroute and the GUI's in-process fanout (which
has no method control and passes none) all take it from one place.

The lattice holds the board's `.kicad_dru` clearance rules as the stub fanout
does (#1565) and `check_drc` grades them: the per-layer rules (#498), the rules
scoped by net class, item type or net name (#1491, such as
`A.NetClass == 'HV' && B.NetClass == 'HV'` or `A.Type == 'Via' && B.Type ==
'Track'`), the track rules (#735) and the rules bound to one part (#2071). It
lays every lane at one clearance; its guard prices each pair of items its copper
makes through the route steps' own resolver (`lattice_method.PairRules`), and
the clearance ladder below lays the lanes the guard names again at the value
the rule sets between them -- a part rule's at the clearance of its keep-out
round the pad. A lane of a net that a rule reading its class by name binds
(`A.NetClass == 'X'`, `hasExactNetclass`) takes no rung: the net class a rung
declares would take the net out of the class the rule names. The step names the
rules on a `.kicad_dru clearance rules held by the lattice's guard` line. On a
board with no `.kicad_dru`, or none of these rules in it, the lattice is as it
was. On the in-repo QFN-76 with #1565's HV rule (0.2 mm over a 0.1 mm class),
the lattice laid 222 rows `check_drc` grades below it (KiCad: 154); it now lays
the part with none, its time about doubled by the lanes laid again.

A rule for the distance from a HOLE (`hole_clearance`, #1853) is held from the
first lattice on. It binds where a via's ring is narrow -- a widely used
manufacturer's template asks 0.33 mm from any plated hole to a track, 0.1 mm more
than a 0.45 mm via with a 0.3 mm drill holds at 0.15 mm -- so each via is spaced
as if its ring were as wide as the rule needs, the largest value the file sets
between two nets of the parts laid, and drawn at its own size. The vias the
lattice finds on the board count the same way.

The part is laid by the
QFN lattice (`awx/qfn_lattice.py`, see
[awx/README.md](../../awx/README.md#a-row-parts-lattice-qfn_latticepy-opt-in)):
every signal pin's lane (a pin whose net has a pad on another part) out to a
boundary past its pads, in the order and on the layer its destination asks, the
supply pins served, all of the part's lanes
together -- so `--nets` is not read. Its sizes are the step's: `--clearance`,
`--width`, the via size and drill, `--hole-to-hole-clearance` and
`--board-edge-clearance`. The clearance is a ladder: the part is laid at the
step's clearance and kept where its copper clears the board at the classes the
step leaves (KiCad's pairwise max of the two nets' clearances) and the
`.kicad_dru` rules above; else the lanes it names laid again, locally, at the
clearance they break, the rest held; else at the
largest net class of the nets whose pad copper reaches the lattice -- the
part's own and its neighbours', which the lattice otherwise prices at its one
clearance -- or the widest value a `.kicad_dru` rule sets between two of them,
over every lane; else at the widest clearance the check still names, where that
is wider (a rule by layer and by kind of item, `(layer outer)` with
`A.Type == 'track'`, is set between no two nets); else it goes to the stub fanout
(`fanout_paths`' `clearance`: `step`, `class` or `rule`). Where
it leaves lanes with no way it is laid again at each smaller rung the step's
`--escalation` policy allows (none under `off`), the clearance never below the
part's net class; the narrowing is disclosed in `design_rules`. A kept rung
declares a net class of its own on the part's lanes' nets (`lattice_rung_<part>`,
one per source class: the net's own class copied with the laid track, via and
drill, and with the rung's clearance where the net has no class of its own),
above every class in priority, so KiCad and this repo's readers both resolve
the lanes to it; the Default class is not lowered for it. KiCad has no class
of its own for the minimum clearance, hole clearance, track width, via and
drill, so those Board Setup minimums are lowered to the rung class's. Both
fronts declare it at their floor writeback (`declare_rung_classes`,
`result_apply.declare_lattice_rungs_live`); JSON_SUMMARY
`lattice_rung_classes` names them.

**The boundary stands at the room in front.** Each face's boundary stands past
the pads by the depth its fan of vias needs at the step's via. Where another
part's pad on the pads' layer stands straight out of the face's lanes nearer
than that, the face
stands at that room instead, no nearer than the fan of the finest rung the
`--escalation` policy allows needs (none under `off`): every lane runs out to
the boundary and ends there, and a boundary past the parts in front of a face
left the lanes' ends among them, side by side, in the room the route after
needs to take them on. A lane the nearer boundary leaves no via room goes down
the rungs as above (`fanout_paths`' `room_faces`: each such face, its fan's
depth and its boundary's).

**A poured pin with no via place is left to the route.** A supply pin of a
poured net that the lattice gives no via site (inward and outward) gets no lane
of its own out to the boundary -- such a lane ended there with no via, among the
parts in front -- and is named in `fanout_paths`' `supply_left`.

**A pin beside its part's own thermal pad is left to the plan of all nets.** Where
that pad is of the pin's net and the net has a pour
(`lattice_method.by_thermal_pad`), the plan ties the two by a third of a
millimetre of track, and gives the pin a via where it has no way there
([`docs/planning-together.md`](../../docs/planning-together.md)). A via of the
lattice's own was one more hole beside those the pad has.

**Supply and local pins are served on their own layer.** A pin whose net's
other pads all stand right in front of its face on the pads' layer (the nearest
within the face's fan depth, every one nearer than a change of layer needs room),
and that keeps its layer by order, takes no via: it gets its straight start
alone, out of its pad, and its way straight out is kept clear of every other
net's track on that layer and every other net's via -- the route joins it to the
pads in front. A ground's way that the lattice leaves on the pads' layer with no
via, ending short of its net's pads, is not drawn: those pins are left bare for
the route and the ground's pour (a way that ends at its cap is kept; on a board
with no copper layer between its outer two every ground's way is kept). Any
other supply's way is drawn as far as it goes.

The stub fanout is the backup, part by part:

- a part the lattice cannot model (pads at a non-orthogonal angle, pads inside
  the rows on more than one net, no rows), or a step with a `--via-span` -- the
  stub fanout, with the step's `--nets`, as `--method stubs`;
- the lattice raises, its own audit fails, or its copper does not clear the
  board and itself (graded at KiCad's epsilon and the net classes) -- its copper
  is dropped and the stub fanout runs;
- lanes left with no way out -- the stub fanout for those nets alone, on the
  board with the lattice's copper, each net's stubs kept only where they clear.

**Differential pairs are left to the route.** The lattice plans a pair whose
pins stand side by side as one unit, and every other lane is laid round that
plan, but the pair's copper is only its legs' stubs: out of the pads on the
pads' layer, no via, the legs in their pins' order, both cut at one depth along
the pins' way out -- the shorter leg's straight start (each leg cut at its
first bend), never inside the pads (a shorter one runs on to the pads' outer
edge, a track wholly in its own pad) -- so the two ends stand abreast. Cut at two depths, the line between the ends slanted,
and the route read a hand the pins do not have, or laid one leg across the tip
of the other's longer stub. A pair whose legs must cross (its pins stand the
other way round from its destination) keeps each leg cut at its own first
bend, where the lattice began the crossing. `route_diff.py` then couples the pair from its pins, with the hand and the
layer its destination asks. A lattice that carried the legs on to its boundary
left the route no room in front of a near destination (a series resistor, an
ESD part), committed a hand the route could not cross back, or crossed the legs
with vias the route then could not use. The one pair kept as laid is one the
lattice dived with its vias side by side, its legs not crossing -- but not a
pair whose destination stands in front of it on the pads' layer: its two
destination pads on that layer alone, ahead of its face within 45 degrees of
its pins' way out, and no pad of another net in the strip from its pads to
them (as wide as its legs, a track and a clearance either side). Such a pair's
legs are held on the pads' layer and the pair is left to the route: a dive put
two vias between it and a destination the route reaches with none, and the
route laid its launch against them. A pair whose legs must cross is not held.
`fanout_paths`' `pairs_left_to_route` names the pairs left so, and
`pairs_kept_as_laid` the dived pairs kept (the path line says `N kept as
laid`).

**Partners.** A part and its *satellite* are laid together, in the first
`qfn_fanout` step that lays either: another surface-mount row part the lattice
models, on the same side, no more than 8 mm off (`PARTNER_GAP`, their pads'
boxes not meeting), the room between them no more than 10% covered by other
parts' pads, at least 12 of whose lanes -- and 90% of them -- go to the part and
nowhere else (an SDRAM beside its controller). There is no flag: the board
decides (`partner_census`). The two lattices are laid in turn, two rounds, each
on the board with the other's copper, each keeping to its half of the room
between them, each such lane headed for the other part's exit (its place and
layer) -- the part with the most lanes planned first -- so the lanes cross the
gap straight rather than leaving the route to make the vias between the two.
Each part's lanes take the ladder and the backups below; every part of the group
is recorded laid, naming its `partners`. A partner already laid or fanned is
left out, and a group that cannot be laid leaves the part laid alone. A
through-hole part is never a partner (its pins stand on every layer), nor are
parts sharing a bus with a third.

**The lines of a crystal and of a radio come before all**, by either method: the crystal's two lines, and the line from a
radio's pin through its matching parts to the antenna, are laid whole on the part's own side with no via, clear of the ground
straight ahead of the other pins, and every lane keeps off them (`lines_first.py`,
[why](../../docs/crystals-and-antennas.md#the-lines-of-a-crystal-and-of-a-radio-come-first)). A pin with such a line has its way
out and gets no lane.

**Stacked twins are joined inside the body.** A *stacked twin* is a part on the
board's other outer side whose pads lie over this part's -- an alternate
footprint of the same chip at the same place (`lattice_array.stacked_twins`).
A net the two share -- one signal pin of each on a face of each, no supply net
of either, no diff pair's leg -- is one terminal: the first lattice step of
either part, the other not fanned yet, joins its two pins by one via inside
both parts' rows, each pin's track straight in from its pad on its own pads'
layer to it (`plan_twin_joins`: the shortest way on a grid inside the body, a
pitch's quarter a step, clear of every other net's copper and of the joins laid
before it; the nets whose pins stand nearest first). A net whose join does not
fit, or does not clear the board, is left as the two parts leave it unjoined.
The net then leaves the two parts by one lane: from the pin whose face faces
its destination (`twin_lane_owner`), none where its only pads are the twins'.
Every lattice of either part reads the joins off the board (`twin_joins`): the
other part's pin of a joined net is no lane of its, and the body is the joins'
alone -- no lane of either part runs through it, on any layer. The step says
what it joined (`fanout_paths`' `twin_joins`); a twin fanned before, or one the
lattice cannot model, keeps the rivals' behaviour, each part laning every pin
out.

A part the lattice laid is recorded (`kicad_routing_tools.qfn_lattice_parts`,
carried down the chain with the project and the board), and a later
`qfn_fanout` step on that part lays nothing.

**A pin whose way out the board carries already is left out**, whoever laid it:
the question of the stub fanout (#1834, below) asked of the same copper
(`pads_with_their_way`). The bus step lays a row part of its buses whole, every
pin's way past the part's rim, and the fanout after it has nothing to do there:
such a part is `already-laid`, with no search; one with some of its pins done
gets lanes for the others (`fanout_paths`' `finished`: the pins left out, each
with its net). Their copper is the board's, which every lane keeps off.

The stub fanout's own settings
(`--nets`, `--escape-method`, `--allow-via-in-pad`, `--power-nets`,
`--layer`) are not read; the step says which it was given
(`lattice_ignored`). `--extension` is read as a floor on how far past the pads
the lattice's boundary stands. Each part's path is printed
(`QFN_FANOUT_PATH U1: lattice -- ...`) and published in JSON_SUMMARY
`fanout_paths`: `lattice`, `lattice+stubs`, `stubs` with its `fallback`
(`unmodelled`, `error`, `audit`, `clearance`, `via-span`), or `already-laid`;
`fanout_method` is the method the step ran.

**The lanes end on `--grid-step`, as the stubs do.** The lattice runs on a
lattice of its part's own pitch, so its lanes end off the route's grid, and the
route reaches such an end only by a connector from the grid point beside it.
So every tip of the lattice's copper -- an end of its tracks no other copper of
its net meets (`qfn_fanout.copper_tips`) -- off the grid moves onto a grid
point within one grid step: the track runs in its own line, steps over to the
point's by one piece at 45 degrees and runs out on that, where it clears the
board, the rest of the copper and every other such end at the clearance each lane
was laid at (and the board's `.kicad_dru` rules), in no pad of its net
(`lattice_method._grid_tips`). Lanes laid a clearance apart cannot step over side
by side -- two diagonals stand nearer than the lines they join -- so the steps of
a bundle are settled together, one behind the other over up to ten grid steps of
the lanes (`settle_places`). A lane that finds no place so may step two grid steps
aside or end shorter or a little longer, and then its whole bundle. The two stubs
of a pair left to the route cut flush move as one, to points at one depth. A tip
that finds no place at all keeps its end. The tips the step leaves off the grid, the stubs its lanes with
no way took included, are read off the copper laid and published as the stub
fanout publishes them: JSON_SUMMARY `off_grid_ends` ("U1.5"), and per part
`fanout_paths`' `grid_ends` (`grid_step`, `moved`, `off`).

**A lane starts on its own pad's line.** The lattice has one pitch, and the pads
of a part drawn on another grid alternate about it by a few hundredths of a
millimetre. A pin's start runs straight out on its pad's own line, and the
difference to the lattice's line is one step aside at 45 degrees halfway along
it, inside the pad (`awx/qfn_lattice.draw`), not a slant over the whole start.

**A lane whose destination stands under its pins dives there.** A signal
pin whose lane's destination (the nearest pad of its net on another part) is a
surface pad on another layer, its middle inside the part's pins -- a capacitor
under the part, a resistor under the pin -- goes down at its pin before the
lattice is laid: a via in its pad where the board lets a via stand in a pad of
its net (the step's `--same-net-pad-clearance`, else the board's record; none
active), else one just past its pad's end on its own axis, at the step's via
size, the first that clears and takes no neighbour's straight start nor a
supply neighbour's via sites (`lattice_method._dives`). The lattice lays no lane
for it (`fanout_paths`' `dives`). Run out to the boundary, such a lane went away
from its destination, and the route, coming back for it, met the lattice's
lanes and its own copper there.

### Clearance: the board's own, escalating only where a pad needs it (#1328)

An omitted `--clearance` is the board's Default net-class clearance, capped by
`--clearance-ceiling` -- the reading `route.py` gives its own flags, through one
resolver (`resolve_qfn_clearance`) that the GUI QFN panel calls too. It used to
default to 0.1, and since a fanout's writeback clamps every net class to the
clearance it escaped at, a chain's `--clearance-ceiling 0.15` lowered the
Default and Power classes 0.15 -> 0.1 and every later step routed the board at
0.1, while the same part escaped every pad at 0.15.

A surface stub whose straight escape cannot clear at the run clearance used to
be dropped. When `--escalation` allows a descent (the default, `fab`), it is
retried down a ladder (`qfn_clearance_ladder`: 0.005 mm steps plus the tier's
own rungs, to the deepest rung `fab_tiers.escalation_rungs` allows -- the fab
floor under `fab`, the board's declared minimum under `board`, nothing under
`off`) and keeps the first clearance it clears at; the rest of the stub is laid
at that same clearance. A `.kicad_dru` rule on the escape layer
states that layer's clearance, so a ruled layer does not escalate.

Each escalated stub is disclosed the way `route.py` discloses a descent: a
`clearance` row (site `qfn escape`) in `JSON_SUMMARY.design_rules` and the
end-of-run `Design rules [...]` line, a fab-tier escalation when the rung is
below the tier's nominal floor, and `JSON_SUMMARY.escalated` (pad, net, rung).
The project floor written back is the lowest rung a stub actually cleared at --
never the fab floor the ladder was allowed to reach -- and a Default class it
lowers is recorded and announced by the writeback's descent record (#1160), so
the next step says so. A run in which nothing escalates writes the run
clearance, as before. `drc_grazes` is graded at that written floor.

### Net classes: spaced pairwise, and kept (#1529)

The run clearance is the Default class. Every other class is read from the
board's `.kicad_pro` (the GUI reads the live board's), as `route.py` reads it,
and every pair the escape tests -- a stub or via against foreign copper, a pad,
another fanned net's copper, a neighbouring chip's reserved escape room, this
run's own stubs -- is priced at KiCad's `max(clearance, class A, class B)`,
which a `.kicad_dru` rule on the layer replaces. A stub escalates (#1328) no
lower than its own class. The run prints `Netclass clearances for N net(s)
...` when the board has any.

The writeback then treats the classes as `route.py` does: kept when
`--clearance-ceiling` is omitted, each capped at `min(class, ceiling)` when it
is given. A class is never lowered to the clearance the escape ran at, so a
class whose nets the part does not touch keeps its value. `drc_grazes` is
graded at the written project's classes too. (`bga_fanout.py` does the same;
see its README.)

### Class- and type-scoped `.kicad_dru` rules (#1565)

A `.kicad_dru` clearance rule scoped by net class or item type (the #1491
channel, e.g. `A.NetClass == 'HV' && B.NetClass == 'HV'`) and a track-scoped
class rule (#735) price every pair the escape tests, through the same readers
the route steps use (`kicad_dru.install_pair_rule_channels`): the obstacle maps
stamp foreign copper at the rule, and the pairs above are priced for the two
items' types, a track rule on a track pair pair-exact. A rule holds at every
escalation rung. The run prints `.kicad_dru: N class/type-scoped ... clearance
rule(s) held by this escape (#1565)`; a board with no such rule is unchanged.

### Under-pad (via-drop) escape — `--escape-method underpad` (issue #164)

The default surface stub stays on the pads' layer, so on a **crowded
fine-pitch edge** (a neighbour pair on one side, a foreign track on the other)
it runs into them and the stub is dropped. `--escape-method underpad` instead
drops a **through-via just past each pad** and lets signal routing pick the net
up on an inner/back layer — going *straight out* past the lateral congestion
rather than fanning into it. Adjacent vias are **staggered** along the escape
axis so two neighbours one pitch apart still clear (e.g. 0.45 mm vias on 0.5 mm
pitch escape with centres ~0.56 mm apart). A via stands on the routing grid, a hair
beside its pin's own line: the stub runs along that line and takes the hair in one
diagonal at the via (`geometry.drop_ways`). Each via **and its stub** are
obstacle-checked against foreign tracks/vias/pads — and "foreign" means *any net
other than the one being escaped, even on the same chip* (a routed neighbour
pair, a crossing track), so the via can't land on a neighbour's copper and short
it (issue #161). A via that can't find a clear offset is dropped and reported.
Pair the via with `--via-drill` to keep a sane annular ring (e.g.
`--via-size 0.45 --via-drill 0.25`).

Placement is greedy per edge, but if the default nearest-first stagger **drops**
a leg the edge is re-tried under alternative stagger configurations — reversed
order, and per-leg direction biases that send one leg back while its neighbour
goes forward — keeping whichever escapes the most legs (issue #161 follow-up).
The default is tried first, so an edge that already escapes fully is unchanged;
the alternatives only kick in to rescue an otherwise-dropped leg.

#### `--allow-via-in-pad` (issue #161)

On a genuinely boxed-in pair (the outer leg has a neighbour pad one pitch away
*and* the neighbour's diagonal escape sweeping through the only outward room) the
via has nowhere to go outward, so the plain escape **drops** it. With
`--allow-via-in-pad` the escape via may sit on its **own** pad (via-in-pad), and
the search gains an extra ladder of **signed offsets along the escape axis**,
tried *before* the outward one, plus four extra stagger configurations. So each
leg independently takes whichever escapes — a boxed-in leg staggers *inward*,
away from the neighbour, instead of being dropped, while a leg with outward room
still goes out. The via still must clear every other-net pad, via and track — it
only gains permission to overlap its own pad.

**That inward ladder is not confined to the pad (#846).** Its increment is the
*inter-net* stagger — the centre-to-centre a via needs from a **different** net's
via at this pitch — which on a fine-pitch part is larger than the pad. On
`routed_output`'s QFN-76 (pitch 0.40, via 0.45, clearance 0.1) the step is
0.4275 mm against a pad whose escape-axis extent is 0.875 mm, so rung 1 is
already half a pad-length off centre and rung 8 reaches ±3.42 mm. Measured, the
flag's rungs are load-bearing: with it on, this ladder won 66 of 84 accepted
offsets on `routed_output` U2 and every one on `tigard`, `qfn_underpad_coupling`
and `qfn_diffpair_escape`, and it owns the longest emitted stub there (3.0125 mm;
the ladder asks for a 2.9924 mm offset at that rung, before the via is snapped to
the routing grid). So the offsets stay and the name was the wrong half.
`KICAD_QFN_ONPAD_REACH` confines them: `pad` keeps the via centre on the pad,
`barrel` the whole barrel; `full` (the default, and any unrecognised value) leaves
the ladder whole.

A via that **does** overlap its pad is clamped to the pad edge so it cannot bulge
past it (#202), and needs IPC-4761 Type VII (filled + capped + plated) — the run
prints a FAB NOTE naming the pads. `JSON_SUMMARY` carries `allow_via_in_pad`,
`via_in_pad`, `via_in_pad_clamped`, `via_in_pad_offcentre` and `max_stub_mm`.
Name and behaviour match the "Allow via-in-pad" option elsewhere in the tools.

A pad that already has its via escape gets no second one (#1804): a same-net
via reaching the escape layer either overlaps the pad's copper or is joined to
it by one same-net track on the pad's layer (`pad_has_via_escape`). Such a pad
on the input is left out before the escape runs (the run prints `N pad(s)
already have a via escape, skipped`), so the step re-run on its own output adds
nothing and a retry tries only the pads still unserved; a pad stacked with
another (an exposed pad's rectangle and the thermal hole at its centre) whose
copper a via of the same run already overlaps is served by it, not dropped.
The via-drop's PADS are in `JSON_SUMMARY` beside the per-net counts:
`pads_requested` = `pads_escaped` + `pads_already_served` + the dropped pads,
named in `dropped_pads` (`"U1.57"`); `pads_reused` (bridged to an existing
via) and `vias_placed`. A net whose selected pads were all served counts as
escaped. Each dropped pad gets a line saying what refused its via sites (#1981):
for each site, the first test it fails. That is a foreign track or via by net,
a pad by `REF.PAD`, the board edge, or the pad-to-via stub's path, with the
track or via standing nearest on it. `dropped_blockers` in `JSON_SUMMARY`
carries the same (`{pad, net, sites, blockers: {what: count}}`). Copper that a
route step laid between the pins shows up here: fan a part out before routing
its neighbours' nets.
Example:

```bash
python3 py_router/qfn_fanout.py board.kicad_pcb --component U1 --nets 'DP1*' \
    --escape-method underpad --allow-via-in-pad \
    --via-size 0.45 --via-drill 0.2 --clearance 0.15 --grid-step 0.05
```

#### Interior pads — `--escape-method underpad --nets ...` (issue #410)

Some packages carry pads **under the body** that are not on the perimeter:
AQFN inner rings, and connector-style parts whose signal pins sit surrounded by
ground pads. A surface stub can never escape these (there is no free edge
to route from), so the fanout classifies them `center` and skips them. A
via-drop needs no free surface edge, though — the via goes straight down — so
on a run that is **both** `--escape-method underpad` **and** scoped with
`--nets`, interior pads are escaped like any other pad, each along its own
long-axis direction.

Requiring `--nets` is a deliberate safety guard: an unscoped run never
via-drops the exposed/thermal pad. The EP escapes only if your filter
explicitly matches its net (e.g. `--nets 'GND'`), which is a valid, deliberate
choice — not a default. Interior pads are usually boxed in by their neighbours,
so pair this with `--allow-via-in-pad`; the via then sits centred on the pad
and no stub is emitted at all. Example:

```bash
python3 py_router/qfn_fanout.py board.kicad_pcb --component U1 --nets 'INT*' \
    --escape-method underpad --allow-via-in-pad \
    --via-size 0.45 --via-drill 0.2 --clearance 0.15 --grid-step 0.05
```

## Module Structure

```
qfn_fanout/
├── __init__.py    # Main fanout logic and public API
├── lattice_method.py  # --method lattice: the QFN lattice, the stub fanout its backup
├── layout.py      # Layout analysis functions
├── geometry.py    # Where a pin's stub would end, and its way there
└── types.py       # Data types: QFNLayout, PadInfo, FanoutStub
```

### Key Components

- **`generate_qfn_fanout()`** - Main function: the part's fanout by its `method` (stubs or lattice)
- **`stub_fanout()`** - The stub fanout (`--method stubs`)
- **`analyze_qfn_layout()`** - Extracts package parameters from pad geometry
- **`analyze_pad()`** - Determines pad side and escape direction
- **`fan_aim()`** - The tip a pin's row would have it end on: how far out, how far aside
- **`escape()`** - The way there as far as it clears, on the pin's own lane
- **`QFNLayout`** - Package layout parameters
- **`PadInfo`** - Analyzed pad information
- **`FanoutStub`** - A stub, and the points it runs through

## Output

The fanned board is written to `--output` (passed through unchanged, project
and all, when nothing was drawn), and the run ends with a `JSON_SUMMARY:` line:
`requested` / `escaped` / `failed` / `unescaped_nets` (a stub-less via-in-pad
escape counts as escaped, and so does a net whose pins had their way on the
board already: `had_their_way`, how many of the escaped the run laid nothing
for), `clearance`, `track_width`, `escape_method`,
`via_size`, `via_drill`, `layer`, `drc_grazes` (a `check_drc` pass over the
output at `--clearance`: `pad_via`, `via_segment`, `pad_segment`,
`segment_segment`, `total`; #179), `min_clearance_used`, `allow_via_in_pad`
(plus `via_in_pad`, `via_in_pad_clamped`, `via_in_pad_offcentre`,
`max_stub_mm` for a run that via-dropped), the per-pad `pads_requested` =
`pads_escaped` + `pads_already_served` + the pads named in `dropped_pads`,
with `pads_reused` and `vias_placed` (the surface fan's pads and the
via-drop's together), `fanout_method` and `fanout_paths` (each part's path,
see the lattice method above; `lattice_ignored` in lattice mode), `env_knobs`,
and `design_rules` when a
feature was delivered below its requested size. Unless `--no-fix-drc-settings`,
the output's `.kicad_pro` DRC floors are lowered to what the fanout drew (#160);
a run that drew no copper writes no floors, and the via floors are written only
when it drew a via.

## Algorithm

1. **Layout Analysis** - Extract package center, dimensions, and pitch from pad positions
2. **Pad Classification** - Determine which side (top/bottom/left/right) each pad is on
3. **Escape Direction** - Calculate perpendicular escape direction for each pad
4. **Stub Generation** - each side from its ends to its middle:
   - Straight escape: perpendicular to the chip's edge, `pad_width / 2 + extension`,
     just past the pad; a pin whose straight escape cannot clear is dropped
   - On from there, straight or straight and then at 45 degrees, to the tip its row
     would have it end on ([Stub pattern](#stub-pattern)), as far as that clears
     everything on the board, always to a point of the routing grid
5. **Collision Check** - Validate endpoint spacing meets minimum spacing requirements

A pad that already has its surface escape gets no second stub (#1834): same-net
track copper on the pad's layer that starts on the pad's copper and, through
tracks that touch, reaches a same-net via or ENDS outside the hull of the
part's pads (a track end no other track continues: a stub's tip, a route's far
end) -- or a via escape (`pad_has_via_escape`, #1804) -- serves it
(`pad_has_stub_escape`). Such a pad is left out before the fan is planned (the
run prints `N pad(s) already have their surface escape, skipped`) and counted
in `pads_already_served`; its stub stays on the board, where the new stubs of
other nets clear it. So the step re-run on its own output, with the same or
other parameters, adds nothing, and a pad whose copper stays inside the hull (a
stub cut back to the pad, a track inward, a tie to the next pin), or is a
closed outline of tracks drawn round the pad, is escaped again. Where a pin turns is measured from the last
selected pad of its row, served or not, so a pad still to escape gets the stub a first run would have given it.

## Stub Pattern

```
   \
    \     \                           the end of the row turns at once,
     \     \     \                    each pin nearer the middle further out,
      \     \     |    |
       \     |    |    |    |         and the middle goes straight
        |    |    |    |    |    |
        ●    ●    ●    ●    ●    ●
```

A row turns like a bundle. Each tip lies as **deep** as the pin is far from the middle of its row (0
there, `chip_width / 3 / sqrt(2)` at the package's corner). The last pin of a side **turns** 45 degrees
outward at the end of its straight escape and runs its whole depth so; each pin nearer the middle turns
`(sqrt(2) - 1) x pitch` further out than the one before it (taken up to the grid step, so that every two run
alike), at which two diagonals run a pitch apart, as the pins do. A pin whose tip lies nearer than its turn
goes straight. So the pitch never narrows, whatever it is, and the tips stand no closer to the next stub than
the pins: room for an escape via between two of them wherever one fits between two pins (issue #200: a fan
that turned every pin at one depth ran `pitch / sqrt(2)` apart, too near for that).

A tip is a point of the routing grid. A straight stub ends on the grid line beside its pin's own; the hair
between the two is one diagonal inside the pad, so that the track leaves the pad straight, on the grid.

Where something stands in its way a stub is **cut back on its own lane**, grid point by grid point, so that
what stops one pin leaves its neighbours alone. Where its straight piece is shut before the turn it turns
earlier, if that takes it past what stands there and clears the stubs beside it; else it ends straight. It
keeps nothing but its straight escape where nothing past that clears (JSON_SUMMARY `off_grid_ends` names an
end off the grid).

A part turned by an angle that is no multiple of 45 degrees runs along the pin only as far as it takes to
clear the pad; everything after that runs in the eight directions.
