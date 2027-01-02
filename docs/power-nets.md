# Power Net Analysis

Identify power nets and determine appropriate track widths for routing.

## Overview

Power nets (GND, VCC, etc.) typically require wider tracks than signal nets to handle higher currents. This document covers two approaches:

1. **Manual patterns** - Specify net patterns and widths via CLI
2. **AI-powered analysis** - Use the `/analyze-power-nets` skill for datasheet lookup and component analysis

A board whose net classes already size its power nets needs neither: when `--track-width` is omitted, every net routes at its own net class's track width (and any `.kicad_dru` `track_width` rule that matches it), so a `Power` class drawn at 0.5 mm routes at 0.5 mm. `--power-nets` is for the nets the classes do not size, and outranks the class width for the nets it names. A chain that gives its steps an explicit `--track-width`, as `autoroute.py` does, names in it every net of a class wider than the Default class as well, at its class's width: such a net is drawn that wide wherever there is room, and narrower where there is none. (A net whose width is its impedance's, by a tuning profile or by a recorded `--impedance`, keeps that one.)

## Power and Ground on a Whole Board

`autoroute.py`, and with it the plugin's Autorouter tab, looks after power and ground from
the first step to the last, without being told any net. The chain of an agent
(`/plan-pcb-routing`) does the same, and leaves the last steps to `autoroute.py --finish`.
In a chain of your own each of these is a command:

| When | What happens | Command |
|------|--------------|---------|
| First | The ground, and on four and more layers the largest supply, are poured as planes | [`route_planes.py`](route-plane.md) |
| While routing | Every other supply is routed at a width of its own, 0.3 mm at least, and what leads a current from one part to another, a line in front of a supply or the output of a power stage, at half the width of the pads it joins, as designers draw it. The [plan of all nets](planning-together.md) keeps the room for it, and gives each pad of a poured net its via | `route.py --power-nets ... --power-nets-widths ...` (below) |
| | Where nets stay open after that, the next passes lay a supply that only the 0.3 mm makes wide as narrow as the other nets; the finishing step widens it again where there is room | `route.py --power-nets ... --power-nets-widths ...` |
| On the finished board | A larger supply that ended in tracks gets an area of an inner layer, and its pads a via each into it (four and more layers) | `supply_blocks.py`, then `route.py` for those nets |
| | A voltage converter gets patches of copper: between the chip and its coil, behind the coil, and at its input; where it steps up, at its output | `switch_patches.py` |
| | The power tracks are drawn as wide as they fit | [`route.py --rails-only`](#the-finishing-step-power-tracks-as-wide-as-they-fit) |
| Last | Ground is poured on every copper layer that has none; a regulator's or a transistor's tab on another net gets copper round it, up to 2 cm²; a supply's track that stayed narrower than it can be of use gets [a pour of its own beside it](#a-pour-beside-the-tracks); and the pads that lead heat or a strong supply into a pour get more vias | `pour_last.py --net GND --via-size MM --via-drill MM` |
| | The ground of the layers is tied with vias, [each where it gains something](route-plane.md#the-ground-of-the-layers-tied); it is set as far off the other nets as leaves it whole, and [its soldered pins are joined by spokes](route-plane.md#the-ground-on-the-board-to-ship) | `ground_finish.py --via-size MM --via-drill MM` |

How each of the last steps works, and how to run it by itself:
[Its last steps by themselves](utilities.md#its-last-steps-by-themselves).

**Which nets are supplies** the tools read off the board: by the net's name, by the parts'
power pins, by its capacitors, and for a small supply without a telling name by what its
current runs through, such as a fuse, a ferrite bead or a switch. So are **the line in front
of a supply** (from the terminal over the fuse and the protection transistor to the rail) and
**the outputs of power stages** (a heater's line, a motor's phases, a relay's contacts), which
carry the same current and have no supply's name
([the rules](utilities.md#what-a-net-is-a-ground-a-supply-a-reference)). To see what is taken
for one on your board, and what told it:

```bash
python3 py_router/autoroute.py my_board.kicad_pcb out.kicad_pcb --dry-run    # `supplies` and `outputs` in its AUTOROUTE_ANALYSIS line
```

The circuit does not tell everything: a heater that hangs on a plug is on no board file. An agent
that looks the parts up ([below](#ai-powered-power-net-analysis)) records what it found on the
board, and every step takes that first: which nets such lines are
([What the parts are](circuit-record.md)), and the current of each net. **A net whose current is
on record is routed at the width of that current** ([the table](#track-width-guidelines-ipc-2221))
by every `route.py` step that is not told another, and widened up to it at the end.

At the end `autoroute.py` names each supply that still lies in tracks narrower than asked.

## Command-Line Options

| Option | Default | Description |
|--------|---------|-------------|
| `--power-nets` | - | Glob patterns for power nets (e.g., `"*GND*" "*VCC*"`) |
| `--power-nets-widths` | - | Track widths in mm for each pattern (must match length) |
| `--neckdown-length` | 2.5 | Narrow track length from the pad on a necked-down power route (mm) |
| `--neckdown-taper-length` | 0.5 | Narrow-to-wide width taper (mm, 0 = abrupt) |
| `--no-power-tap-neckdown` | off | Disable the neck-down retry of failed wide power routes |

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
the interior pads a stub run's `--nets` selects) is always drawn at `--width`. `route.py` keeps the course
of fanout copper as it finds it. The fanout names each such stub on a net that reads as
power or ground in its `JSON_SUMMARY` `power_stubs_at_width` (#1743; see `py_router/qfn_fanout/README.md`). Its tracks are widened where they lie, as
every step's are, by the finishing step below.

## Neck-Down for Failed Power Routes

The [plan of all nets](planning-together.md) lays a supply where it can hold it, one routed by
itself too: it finds the way that is narrow over as little as possible and draws it as wide as
it fits there. This section is about the supplies it
[leaves to the ordinary search](planning-together.md#what-takes-part-and-what-does-not), such as
those a `.kicad_dru` rule holds to a width, and the legs it could not lay.

A wide power track sometimes cannot fit where it matters most - escaping a fine-pitch pad,
or threading a congested region. When a power route (a 2-pad route, a multipoint main
connection, or a tap edge) fails at its power width, the router automatically retries it at
the layer's default track width and applies neck-down widths to the result:

- Segments within `--neckdown-length` (default 2.5mm) of a pad endpoint are laid at the
  pad-entry width -- the power width capped at that pad's short side -- wherever it fits, and
  at the default width only where it does not (#1318). An end on a via or a
  track takes the power width there. They used to stay at the default width whole, fit or not, so a short edge
  (a 1 mm pin-to-pin run, a 1.2 mm drop to a via at a 0.5 mm-pitch LQFP) shipped narrow end to
  end.
- Farther segments return to the power width wherever the wide clearance actually fits;
  a mid-route pinch stays narrow while open stretches go wide.
- Whether a piece fits is measured exactly against the neighbouring pads, tracks, vias and
  keep-outs where the routing grid would refuse it. The grid rounds, so it refuses some that
  clear: a track of 0.1 mm with a neck of 0.0889 changed its width at every via it passed.
  Near the board edge, a bare drill hole or a filled copper graphic the grid's answer stands.
- Each narrow/wide transition gets a stepped width taper (`--neckdown-taper-length`,
  default 0.5mm, 4 steps; set 0 for an abrupt width change). It is for the eye, so a change by
  up to a fifth, which is what a fab may miss a track's width by, is drawn in one step, and a
  short track gets fewer steps, not shorter ones.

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

## The Narrow Places That Remain

A route step, the finishing step below and `autoroute.py` say in their last lines where a
supply is narrower than asked for longer than a pad's neck (2.5 mm): the net, how long, how
narrow, and the pads the place ends on, the worst first.

```
Power widths: narrow for longer than a pad's neck, the worst first: +12V 36.2 mm down to 0.25 of 3 mm at J12.5, J13.5, J7.5 (F); +12V 14.3 mm down to 0.25 of 3 mm at J6.5 (F)
```

A place that ends on no pad is given by its middle, `round (108.65, 118.4)`; `(F/B)` is one that
goes on through a via. The summary (`--json-out`) has them all, under
`power_widths.<net>.narrow_places` of a route step, `rail_widths.narrow_places.<net>` of the
finishing step and `thin_supplies.<net>.places` of `autoroute.py`: `mm`, `narrowest_mm`, `layers`,
`pads`, `at`, and `more_squares`, what the place adds to the net's resistance, in squares of copper
(one square of 35 um copper is half a milliohm). Not counted are a neck at a pad, a branch to pads
that carry no current, and a net with a pour, which carries its current.

## The Finishing Step: Power Tracks as Wide as They Fit

The search asks for a power net's width and necks where it does not fit. Other copper of the
net does not come from the search: a plan's tap, a fanout's escape, a bus step's tie. It is
drawn at the run's track width, often with room for the whole width beside it. Each `route.py`
step says how many mm that is, and the finishing step draws them:

```bash
python3 py_router/route.py routed.kicad_pcb finished.kicad_pcb --rails-only
```

It routes nothing: every track of a net asked for a width, whichever step laid it, is drawn as wide
as it fits where it lies, up to the width asked for (`rail_widths.widen_rails`), and those of the
supplies [wider than that](#wider-than-asked). Where a wide one changes its layer it gets [vias to
match](#vias-where-a-wide-track-changes-layer). No track moves, and the project is carried through
as it is. One thing goes: the bit of a widened track that lies wholly on a pad or via of its net and
joins nothing any more, because the wide track ends well inside the pad without it; what leads the
track on to the middle of the pad stays. The widths are
the ones the route steps were given, as the board's records hold them (`power_widths`), and of a net
with a recorded current that current's; `--power-nets` / `--power-nets-widths` add to them.

**Run it once, last.** What it draws wide is room a later step no longer has, and no step can
know that it is the last. So an ordinary route step widens nothing: it says how many mm have
room. To route on, start from the board before the finishing step. Run again on the finished board
it leaves the board as it is: it reads the widths the nets were asked for, not those it drew, and
the pours that were there before the last ones, and draws a line anew only where that saves more
than a change of width costs. `autoroute.py` runs it on
the board it ships, after every route pass, and grades that board again; so does
`autoroute.py --finish`, the last command of an agent's chain. In the GUI it is the
Route tab's *Only widen the power tracks (last step)* (plan parameter `rails_only`).

- **What fits** is everything that binds the net's tracks while it routes, asked by the one
  question the smoothing pass asks too (`pcb_modification.track_clears_fn`): each pair's
  clearance (net class, pad override, every `.kicad_dru` scope), holes, the board edge and
  milled slots, every keep-out -- the net-bound ones as well, such as the bands between an edge
  connector's fingers -- guarded pours, and no more track in a `--keep-away` band than before.
  Nor is a track widened into the solder-mask opening of another net's pad, which may reach
  farther than the clearance. Nets are taken one at a time, each on the board as it then
  stands.
- **Another net's pour is neither parted nor squeezed.** A wide track takes more of the fill it
  lies in; where that would leave a pad off its pour, or hanging on a neck too thin above the
  pour's least width for the router's own fill model to be sure of it, or give the pour a new
  web under the board's least connection width, the track is raised piece by piece, only as far
  as that allows.
- **No joint is made of copper that only touches**: two free ends of the net a hair apart, or a
  pad's corner beside the track that it would graze by less than the board's least connection
  width. Such a track keeps its width.
- **Thermal spokes are not looked at.** A track drawn wide beside another net's pad can take one of the spokes that join
  the pad to its pour; the pad stays joined by the others, and KiCad may report `starved_thermal`.
- **A net matched in length** keeps its length, but on an outer layer a wide track is slower, by 1
  or 2 %. A single track of a group that the [lengths step](matched-lengths.md) holds to a limit is
  drawn wide where it is within that limit afterwards, or no farther out of it than before. Else it
  stays as it was and is named. So the lines of a memory whose net class asks for a
  wider track get it at the end, when no meander needs the ground beside them any more.
- **It stays as it is:** locked and sense-held copper; a branch to pads that carry no current
  (next section); a net recorded as a coupled pair or as matched to a limit nobody can read off the
  board, or drawn at an impedance width; and a track in a rule area with a track width of its own.
  The lock that the bus step sets on its lanes is no reason: `autoroute.py`, with `--finish` too,
  takes it off before this step. Unlocked tracks drawn by
  hand are widened too: lock a track to keep its width. Within `--neckdown-length` of a pad no
  track is wider than the pad's short side (one drawn wider than asked: within the pad's own
  short side).
- **One item, one width.** A track that takes one width whole gets it where it lies: it keeps
  its uuid, its group and everything else about it. An arc is widened as an arc, and a track
  with exposed copper keeps its solder-mask opening, which stays clear of other nets' copper;
  neither is cut, so a tight spot sets the width of the whole of it. Only a track cut into
  pieces is replaced by them (and leaves its group).
- **No saw of tiny pieces.** No other track is cut into pieces shorter than the width asked for, or
  than `--neckdown-taper-length` where that is less, a piece takes one of eight widths between the
  narrowest track a fab makes and that width (wider than asked, of widths a sixth apart), and a wide run no
  longer than twice `--neckdown-taper-length` with a narrower one beside it stays narrow.

### Wider than asked

The width asked of a supply is a least one, 0.3 mm where the board says nothing: enough for a
quarter of an ampere, and a hundred millivolts at one ampere over a few centimetres. So once every
net has the width it was asked for, the finishing step goes on with the supplies, the grounds
without a pour and the outputs of power stages, the net that can use the most first. **Each track
becomes as wide as there is room for it, and as wide as it can be of use:** what comes along it
enters the net by the pads on its one side and leaves by those on its other, and a pad takes a track
as wide as its short side, so a track is never wider than the side that takes less, nor than the
pads of the one part that brings the current, nor than 3 mm, where [the table of
widths](#track-width-guidelines-ipc-2221) ends and a pour is the copper for it
(`rail_widths.useful_widths`). A capacitor's pad takes none, nor a pull-up's, an LED's, a test
point's, a transistor's gate, or a pin that [carries no
current](#trunk-first-pads-that-carry-no-current); a pour of the net takes any. What a part is the
circuit says, not the first letter of its reference: a plug may be called X4 or CN1. So the line
from a power socket to its fuse becomes as wide as the socket's pin, and the one to a sensor's
supply pin stays at that pin's width. Along a line of tracks the width changes only where that saves
at least four squares of copper, 2 mV at one ampere: drawn as wide as its room is everywhere it
would look like beads on a string, and a short wide piece between two narrow ones takes next to
nothing off the drop.

Two kinds keep to the width the board gives them: a load's line of a net class wider than the
Default class, and a net whose current is on record, up to 5 A, where the table ends. A supply's
class is a least width like any other: designers pour or widen more than half of such supplies.

### Vias where a wide track changes layer

A route step lays one via wherever a track changes its layer, and the barrel of a 0.25 mm hole has
the copper of 0.6 mm of track. A line of 2 mm that goes through it gets hot there first. So the
finishing step ends with a look at those vias (`change_vias.py`): where the narrower of the two
sides bears about twice what the barrel bears, by the table [the drop
report](utilities.md#power-drop-report-check_power_droppy) rates both with, others are laid beside
it until together they bear what the track bears: two from 1.3 mm of track on at a hole of 0.25 mm,
three from 2.5 mm. That is where designers draw the line: on the boards of 625 designs none of 49
such places relies on one via. A pour of the net on the other layer counts as the wider side.

The via that was there stays. The others stand in a row along the track, or across it, wherever the
router may stand a via of that net and no other net's pour is parted or squeezed; where one of the
two layers has no copper of the net there, a short track goes along, as wide as the one it carries
on or as there is room for. Where there is no room for all, the step names the place. The drop gains
next to nothing by them, a millivolt or two at one ampere: it is a matter of heat.

### A pour beside the tracks

A track grows round its own middle, so one that runs beside a neighbour stays as thin as that
side allows, however much room there is on the other. That room is known when the last ground is
poured, and `pour_last.py` gives it to the supply (`rail_pours.py`): each track of a supply, of a
ground without a pour or of the output of a power stage that stayed narrower than it can be of use
gets a pour of its own net, drawn as wide as the track could have been, half to either side of its
middle. KiCad leaves out of it what stands in the way. In KiCad's list of zones it is called
`beside its tracks`.

It lies on the layers that this ground is poured on, above the ground and beside every other pour.
The ground poured before the routing stays whole, for the signals refer to it. None is laid where it
would part a ground pad from its ground, nor where the neighbours leave it hardly any room. The
ground on the outer layers loses one or two per cent of its area by them.

`--json-out` (and the GUI's results) carry `rail_widths`: `under_mm_before` and `under_mm`, the mm
of those tracks under the width asked for; `tracks`, `pieces`, `mm` widened, `shortest_mm`;
`wider_than_asked`, for each net that went on beyond it `widest_mm` and how many `mm`;
`change_vias`, for each net the places where a wide track lacked vias (`at`, `layers`, how many it
`had`, `has` and should have, `of`); `pour_held`, the tracks held for another net's pour; and
`narrowest_strap`, the piece of a cut pour with three loads or more that hangs by the narrowest
track (`net`, `width_mm`, `loads`, `area_mm2`), read on KiCad's own fill of the written board. That
one is a track with one tight spot, or a pour that wants a second layer: widening in place does not
cure it. A chain does not ask for it, for its last pours come after this step. An ordinary route step carries `rail_widths` as `under_mm` and `room_mm`.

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
`bidirectional` ... pintype whose pin function names no supply or ground: PVIN,
VS, V+ and BAT do); or a pad of a part the agent classified whose named nets
leave it out. A pad with no pin metadata, a pass-through (a fuse called R11
too, and the resistor of an ohm and less a current is measured by) or an
unknown part always carries current, and so does a pull-up to such a pad. On a
board with no pin metadata the automatic classification therefore decides
little; the skill's classification decides the rest: its last step records it
in the board's records (`power_roles` and `net_current_ma` in
`kicad_routing_tools`, carried down a chain by the project copy), and every
route step reads it. Each judged pad is named in the log: `Power trunk first: N
pad(s) carry no current ...`.

## No Tracks Beside a Pour

A route step lays a poured net's tracks where the pour is cut at the time;
later copper (a straightened staircase, a rip) can open the pour again, and the
board would then ship tracks under the asked width that only crowd a pour
already joining their ends. At the end of every route step (both fronts, on
the board it ships) `pcb_modification.prune_pour_redundant_tracks` removes the
runs of track this step laid on a layer where their net pours, inside that
pour, whose removal leaves the net joined exactly as before -- held to the
joins the fill is sure to make (#1581: the filled pours, or, where they
cannot be filled, a conservative model), never to a pour that is not really there. Input,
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

## A High Voltage

A chain routes at a fine clearance, 0.1 mm or so. A net at 170 V needs more, and nothing in its shape says so. A designer gives it a net class
with a clearance of its own, and [such a class keeps it](configuration.md#geometry-options) through the whole chain. Where the board has none,
`autoroute.py` writes one before its first step, into the project of the chain's own copy:

- **which nets**: those that the [record of the circuit](circuit-record.md) has as `high_voltage`. Where nobody has looked, those whose own name
  says a voltage over 30 V, as `+45V` or `/PSU/120VAC_HOT` does (of an alternating one, its peak). Where a name says "mains" or "high voltage" and
  not how high, the parts decide. `AC_L_IN` or `MAINS`, or `L` beside `N`, is taken for 230 V, unless a pad of another net stands nearer than 0.6 mm on one of
  its parts, as it does at every net of that name that is a fast pair's leg or a chip's pin. `HV_IN` is taken for the least that a capacitor or a fuse
  on it is made for, by their values; where none says that, the run names the net and gives it no distance: put its volts on record, or give it a net class;
- **and what they lead on to**: the line that a relay or a triac switches to the mains stands at the mains, whatever its name. The voltage is followed
  through what conducts or can be switched on: fuses, chokes, switches, a relay's contacts, transistors and triacs, a load or the plug to it, rectifiers, and a
  resistor too small to bear it, as before a triac's gate. Not through a transformer, an optocoupler, a capacitor or a large resistor, and not to a net
  whose name or record says another voltage. The run names each such net with the part that leads there;
- **how far**, by IPC-2221, table 6-1, for outer layers under a coating:

| Between two nets | Tracks and vias | Pours |
|---|---|---|
| 31 to 100 V | 0.13 mm | 0.3 mm |
| 101 to 300 V | 0.4 mm | 0.8 mm |
| 301 to 500 V | 0.8 mm | 1.6 mm |
| each volt more | 0.00305 mm more | 0.0061 mm more |

The column for tracks and vias is revision B's. The one for pours is revision C's (2023), since a pour that stands off costs no way; it was read off one
copy, the table of an open-source calculator, and not checked against the standard itself. A distance on record (`mm`) goes before the table. All this is
what the copper needs to work. What a hand may touch beside mains asks for millimetres more, and that is the record's `barrier`.

The class (`high voltage 0.4 mm`) stands over every other class of the net, unless that one already asks more, and KiCad's own check reads it. The pours'
distance is a rule in the [board's `.kicad_dru`](configuration.md#the-boards-custom-rules-kicad_dru), before all rules of your own. Two pads of one part may stand
nearer to each other than the class asks, as an optocoupler's pins do. KiCad would name them for this class alone, so a rule of their own lets those two be,
and no track, via or pour comes nearer by it. A net that does not close at its distance is routed nearer at last, and the run's last lines name it, how near
it comes and beside what.

To do the same before steps of your own, once and on the board they start from:

```bash
python3 py_router/high_voltage.py board.kicad_pcb
```

With `--board-rules` the board's own classes are kept as they are, and none is added.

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
   - POWER_SOURCE: Regulators, power input connectors, motor drivers
   - CURRENT_SINK: ICs that consume power (MCUs, CPLDs, FPGAs), and the plug of a load that is not on the board (a heater, a motor, a fan)
   - PASS_THROUGH: Series elements (inductors, ferrite beads, fuses, power switches)
   - SHUNT: Decoupling capacitors, pull-up resistors
5. **Trace power paths** - Traces current flow from sinks back to sources, and names the nets that look like power lines and that no load runs through yet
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
| Net-(TB201-P1) | 1.0mm | Power input path |
| Net-(F201-Pad1) | 1.0mm | After fuse |
| +3.3V | 1.0mm | Main rail, 500mA total |
| /VDDPLL | 0.3mm | PLL supply, 10mA |

### Routing Command
--power-nets "GND" "+3.3V" "/VDDPLL" "/VCCA" "Net-(TB201-P1)" --power-nets-widths 1.0 1.0 0.3 0.3 1.0
```

## Track Width Guidelines (IPC-2221)

Use these guidelines to select appropriate track widths based on expected current.

These come from the **IPC-2221** current-carrying charts (`I = k × ΔT^0.44 ×
A^0.725`), which this project labeled IPC-2152 in several places until #489 §6.
IPC-2152 is the later standard and reverses 2221's 2× derating of *internal*
layers, so the widths below are conservative for inner-layer routing. The
recommended width is what `autoroute.py` and the skill ask of a net
(`power_paths.current_to_width_mm`): twice what the current needs, for a fab's
tolerance, for heat and for the voltage lost on the way.

| Current | 1oz Cu, 10C rise | 1oz Cu, 20C rise | Recommended |
|---------|-------------------|-------------------|-------------|
| <50mA   | 0.15mm (6 mil)    | 0.10mm (4 mil)    | 0.30mm      |
| 50-100mA | 0.15mm (6 mil)   | 0.10mm (4 mil)    | 0.50mm      |
| 100-500mA | 0.25mm (10 mil) | 0.20mm (8 mil)    | 0.70mm      |
| 500mA-1A | 0.40mm (16 mil)  | 0.30mm (12 mil)   | 1.00mm      |
| 1-2A    | 0.60mm (24 mil)   | 0.45mm (18 mil)   | 1.20mm      |
| 2-5A    | 1.00mm (40 mil)   | 0.75mm (30 mil)   | 2.00mm      |
| >5A     | Use planes        | Use planes        | 3.00mm, better a plane |

The table is for 1 oz (35 µm) copper. Half the copper needs twice the width for
the same current, or carries about 40% less at the same width, and the inner
layers of common 4-layer stacks are often 0.5 oz. The router reads each layer's
copper from the board's stackup (Board Setup > Physical Stackup). Where power
widths are given and the board states none for an inner layer the run may use,
it warns; its current report then says `1 oz copper assumed` and what the
current is if the inner copper is 0.5 oz (`copper_oz_assumed` and
`max_current_thin_inner_a` in `power_trace_ampacity` of `JSON_SUMMARY`). Outer
copper is 1 oz at any fab unless it is ordered otherwise, so a two-layer board
gets the word `assumed` and no warning.

### General Recommendations

- **Ground nets**: copper planes, else the widest practical width
- **Main power** (3.3V, 5V): 0.7-1.2mm by its total load, as the table has it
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
