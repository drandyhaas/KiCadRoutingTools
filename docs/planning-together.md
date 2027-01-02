# All nets planned together

Before `route.py` lays any copper, it finds a whole route for every net of the
run, with all the others in view. Only when these routes fit beside one another
are they laid. Fewer nets stay open that way, and far fewer tracks have to change
layer, than when the nets are routed one after another.

It is on by default wherever a route step runs: `route.py` by hand, the plugin's
Route tab, the Autorouter (`autoroute.py`) and the chain of the
`/plan-pcb-routing` skill. The one thing it asks of you: **route all nets in one
run**, not a group of them at a time. The plan can only take into account what the
run is about.

- [The problem](#the-problem) and [the idea](#the-idea)
- [An example](#an-example)
- [Step by step](#step-by-step)
- [What takes part, and what does not](#what-takes-part-and-what-does-not)
- [Chips on both faces](#chips-on-both-faces)
- [What the run prints](#what-the-run-prints)
- [What you can influence](#what-you-can-influence)
- [Limits](#limits)
- [What it brought](#what-it-brought)
- [In the code](#in-the-code)

## The problem

Routed one after another, each net takes the way that is best for it alone, and
its track is a wall for the next. The nets that come late find their pads fenced
in, or have to dive under every track that lies across their way. Taking up one
track for another rarely helps: it mostly changes *which* net stays open, because
what the open net needs is that several others move a little, all at once.

## The idea

Find the routes first, lay them last. As long as nothing is laid, routes may
overlap. An overlap has a price, and the price rises from round to round. A net
with a cheap way round gives way early; a net that has no other way stays where it
is. So the cost decides who goes under and who goes round, not who came first.
Tools for chip and FPGA routing have worked this way for decades; there it is
called negotiated congestion, or PathFinder.

## An example

One of the repository's example boards, two copper layers, 17 nets. The run takes
a second or two, and `--verbose` prints the rounds:

```bash
python3 py_router/route.py kicad_files/esp_prog.kicad_pcb planned.kicad_pcb --verbose
```

**After round 1.** Each net has taken the way that is cheapest for it. Red is the
front, blue the back. Yellow marks the ground two routes want at once: 11 of the
16 routes are in conflict. (The 17th net is the ground. It has many pads and is
placed after the others, see [step 6](#step-by-step).)

![The routes after the first round: many cross or lie on one another](planning_together_round1.png)

**After round 8.** Four routes are left in conflict. Some nets went round, some
went under, wherever that cost them least.

![The routes after the eighth round: two crossings are left](planning_together_round8.png)

**As laid.** All 17 nets are joined, with 19 vias. Net by net the same board takes
31 vias and 13 % more track. (`KICAD_PLAN_TOGETHER=0` in front of the command shows
it.)

![The board as laid: no track crosses another](planning_together_laid.png)

## Step by step

1. **The ground.** The plan works on the router's own grid. For every grid point
   it knows two things: may the middle of a track stand here, on which layers, and
   may the middle of a via stand here. It holds the rules the ordinary search
   holds: clearances, also those of a rule area, a layer or a hole; the distance
   between holes; keep-outs, also those that bind only some nets; the board's
   edge. A pad drawn as a shape of its own counts by its outline, not by the box
   round it: a ground pad drawn as a frame round the whole board leaves the board
   inside it open. The ground round a net tie is open to the nets it joins, and a pad of another part
   that a net's own pad lies on (a net tie on a shunt's pad) to that net.
2. **Round 1.** Each net finds its cheapest way. A track costs its length times
   the price of its layer; a via costs as much as 12 mm of track
   (`--via-cost`). A net with more than two pads grows as a tree, one leg after
   another. Crossing another route is allowed; in this round it costs half of what
   going under it would cost, which is two vias.
3. **The rounds.** Every route that stands on another's ground is taken up and
   found again; of a tree only the legs in conflict are. From round to round
   sharing gets 30 % dearer, and places that were fought over stay dearer for
   good. This settles most of the routes. The rounds end when no route is in
   conflict, or when three in a row brought no progress.
4. **The last few, one at a time.** Who is still in conflict waits in a queue. The
   first in line is routed on the ground as it now stands. It may push others off
   their ground, at a price; those join the end of the queue. Each time a route is
   placed its ground gets dearer, so two that keep pushing each other out part in
   the end. A route that still needs another's ground after twenty turns (the via
   of a supply pad after ten) is left over. If any net is left over like that, the
   rounds go on from where they ended, now until thirty in a row brought no
   progress, or a good half as many routes were found again for nothing as in all the
   rounds before, and the last few are placed again. The better of the two arrangements
   counts; what is left over then is the ordinary search's.
5. **The pads of planes.** A pad whose net is poured on another layer needs a via.
   That via is a small route of the same plan, from the pad to the pour: within
   1 mm where there is room, up to 5 mm where not. So it is not laid later on
   ground a signal has already taken. Neighbouring pads of one net may share a
   way and a via. A pin beside the thermal pad of its own part gets no via if both are
   of one net: a short track joins the two, and the ground beside the next pin stays free.
6. **Power nets and nets with many pads.** For a power net that has a width of its
   own, no pour and three pieces or more to join, the plan first finds the way it
   would take alone, and keeps the room for its width: other nets pay more to run
   through it. Then the signals are settled. Then these nets are placed, and with
   them every other net of seven pieces or more. They give way to the signals,
   because such a tree can be laid in part, and one missing branch is easier to
   close later than a signal with no way at all. Every net with a width of its own
   is found at the run's track width and drawn as wide as fits, up to the width you
   asked for. At the end, who stands in a power net's room is asked once more
   whether it has a way elsewhere.
7. **The pours are checked.** Tracks laid across a pour can cut a pad off its
   plane. So the plan reads the pours again with its own routes in them, gives
   such pads a via to another layer or a track to the rest of their net, and lets
   the routes around make way: up to four times.
8. **What is kept.** Each route is measured once more exactly as it will be drawn.
   One that comes out too close to another goes to the ordinary search.
   The short piece that joins a route to the net's own copper is made narrower where a
   track of the run's width would stand too close to other copper there, for that copper
   is often narrower itself: a line of a pair, or an escape between two vias.
9. **Laying.** A net the plan has no route for is tried once more among the planned
   ones, if need be on a finer grid and at smaller sizes. Then the planned nets are
   laid as planned; the run does not rip them up again. The other nets are routed
   the ordinary way: search, [rip-up and reroute](rip-up-reroute.md), rescue.
10. **The plan gives way.** If a net is open at the end only because planned routes
    stand in its way, those routes are taken up, the open net is laid, and they are
    planned again around it. That is kept only if the net is joined whole, no net
    taken up ends in more pieces than before and no pour loses a pad. Otherwise the
    board stays as it was.

A net, or a pad of a plane, that has no way with the run's via is tried again with
the smallest via the fab tier allows (`--fab-tier`, `--escalation`). As with every
narrowing, the run says so at its end.

## What takes part, and what does not

Every net of the run takes part, signals and supplies alike, each at the clearance of
its net class (two nets keep the larger of their two, as in KiCad), and every pad of a
poured net that needs a via. A run of one net alone is planned too where that net has
a width of its own, a supply of `--power-nets-widths` for one: the plan finds the way
that is narrow over as little as possible. A net that a `.kicad_dru` rule holds to a
wider track than the run's is planned with so much more clearance as it is wider, and
drawn at the rule's width on each layer. So is a net for which a rule names an optimum
(`opt`) by layer, in a run that is told no `--track-width`: the least the rule allows is
kept free for it on every layer, and it is drawn at the optimum wherever that fits. Any
other net alone is the ordinary search's, as these are:

| Left to the search | Why |
|---|---|
| A net held to a width above the run's track along its whole length: an impedance or a tuning profile, a power net under `--no-power-tap-neckdown`, any wider net under `--escalation off` | The plan finds its ways at the run's track width |
| A net a `.kicad_dru` rule gives a larger via, or keeps off a layer | The plan has the run's via and the run's layers for all |
| A net under a [keep-away](configuration.md#proximity-penalty-options) rule | Its price depends on whose copper is near. `--keep-away "/CLK:*:0.5"` has every net on one side and leaves the plan none: name the nets that matter |
| The smaller of two groups of nets that a `.kicad_dru` rule keeps farther apart than their net classes do | The larger group stays in the plan |
| Every net of a run with `--guide-corridor` | It follows the line you drew |

Differential pairs are not in it either: `route_diff.py` lays them in a step of
its own, before `route.py`. The plan goes round them.

Two pads of a net left to the search that stand within 2 mm of one another keep the
straight way between them: the planned routes pay to cross it. A run whose nets all
have a pour is planned for the vias of their pads alone.

## A capacitor and its pin

A decoupling capacitor works over the few millimetres between it and the supply pin it
stands beside. To a plan that lets a supply give way to the signals, that piece is one
like any other, and a signal may take its place: the capacitor then joins its supply
farther off, where it is of little use to the pin.

So these pieces come before everything else. For each decoupling capacitor within 3 mm of
its pin, on either side of the board, the plan finds the short way between the two before
it looks for any route, and the net's route begins with it. The other nets go round: that
ground costs them four times what another signal's does. It is not closed to them, so a
net that has no other way still gets through, and none stays open for it. Which capacitor
serves which pin is what the [placer](floorplan-intent.md) goes by too. A supply with a
pour has its pour for this.

The same goes for the short ways of a voltage converter's current: from its switching pin,
and from the diode or the second transistor beside it, to the coil, and from the coil to
the nearest capacitor of what it feeds. They come before the capacitors, for they have no
plane to go by, and a strip as wide as their pads is kept free along them for the
[patch of copper](utilities.md#its-last-steps-by-themselves) that is laid there at the end. Which nets these are stands on the board's
[record](circuit-record.md) where an agent looked them up, and is read off the circuit
otherwise.

The lines of crystals and antennas are held the same way, and before the capacitors, each
as a whole net ([why](crystals-and-antennas.md#the-lines-of-a-crystal-and-of-a-radio-come-first)):
those that no fan-out has laid already.

## Chips on both faces

A memory module often has the same chip twice at one place, on the front and on the
back. The lines of its bus go to both. But the chip on the back stands there in the
mirror, so the two pins of a line are on opposite sides of the package. Routed pin by
pin, each looks for a via of its own in the narrow ground between them.

`route.py` finds such chips by itself and lays the lines they share before it plans the
rest: for each line one via in the middle under the two chips, a short track to it from
the pin on either face, and, where several such pairs stand side by side, a straight
track inside the board from via to via. The plan starts from these tracks, and they
are part of its routes.

![Three times the same row of chips: a tangle of tracks and vias, then ordered rows of vias with straight tracks between them, then the same rows on the designer's board](shared_vias.png)

*Eight memory chips, four on the front and four behind them. Above: each pin routed for
itself; the board has 552 vias, and one net stays open. Middle: with shared vias, 372
vias and no net open. Below: as its designer drew it, 247 vias. The winding tracks there
make the lines equally long. (The board is antmicro's open hardware
[stm32h7-hdmi-board-sodimm](https://github.com/antmicro/stm32h7-hdmi-board-sodimm), Apache License 2.0.)*

It is done where two chips with two rows of pins stand back to back and at least eight
lines change sides between them, on a board with an inner layer open to signals. There is
nothing to switch on, and no other board is touched. The run says what it laid:

```
Mirrored parts: 100 shared via(s) and 585 track(s) laid for 28 net(s)
```

A pin whose via or track has no room there is routed like any other, and so is a net that
a rule of the board allows no via. Where such a net later has to make room for another,
it is taken up as any net is, and starts again from those of its shared vias that still
have room.

## What the run prints

```
Plan: 83 of 83 net(s) routed by a plan made of them together (10 round(s), 42 via(s), 2.7 s)
Plan: 89 of 89 supply pad(s) with no via given one by the same plan
```

The first line may go on, and each part of it tells you something:

| It says | It means |
|---|---|
| `N laid as far as its route reaches, the search's to finish` | The plan reached some of the net's pads. That part is laid; the search joins the rest |
| `left to the search: N with no way` | The net has no way at these sizes, even with none of the other new tracks laid. If there are many, the track, the clearance or the grid is too coarse for the pitch of a part: use a smaller `--track-width` and `--clearance`, a finer `--grid-step`, or fan that part out first |
| `on ground another route keeps` | It has a way only where another route already is |
| `too close as drawn` | It fitted on the grid, but not to the micrometre |
| `inside a keep-out that binds the net, as drawn` | Its copper would have touched an area closed to it |

Further lines:

| Line | Meaning |
|---|---|
| `Plan: 2 net(s) in others' way after 17 round(s), so the rounds went on for 42 more: 1 net(s) and pad(s) with no whole way for 5` | [Step 4](#step-by-step) left nets over, and going on helped: one net or pad without a complete route instead of five. `not taken` at the end: it didn't help, and the first arrangement counts |
| `Plan: N short leg(s) held for their nets before any route (C9 at U1.1, ...)` | The capacitors whose way to their pin came first (above). `with no short way` names those whose pin has none |
| `..., N of them a track to the large pad of its part` | Pins joined to the thermal pad beside them, with no via of their own |
| `... left to the plane step: GND at C3.2` | The plan found no place for this pad's via. The plane finalize at the end of the run looks for one |
| `Plan: pass 1 over the pads not joined with the plan's routes laid: ...` | Step 7: which pads the routes would have cut off their pour |
| `Plan: N of M piece(s) of a pour off its main body joined to it by the same plan` | A pour lies in pieces, and the plan joined them |
| `Plan: N of M net(s) the plan left with no route of their own routed first` | Step 9: the try on the finer grid |
| `Routed by the plan (8 segment(s), 2 via(s))` | Under a net's name: it was laid as planned |
| `Plan not taken: ... -- searching` | The board has changed since the plan was made, and the net is searched after all |
| `Plan gives way to NET: ...` | Step 10, for this net, and what became of it |
| `Plan: ... with a way only over ground another route keeps ...: 5 were open before and the run counts only with fewer, so it ends here` | A later pass of `autoroute.py`. Its board is kept only with fewer nets open than the best one has, and there is no room for so many: nothing is routed, no board is written, and the exit code is 4 ([the route step](utilities.md#deterministic-plan-router-autoroutepy)) |
| `Plan gives way: N open net(s) not asked -- ...` | Which open nets step 10 passed over, and why. `... so it is asked after it` is no fault: the net's turn comes later in the same run |

`--verbose` adds a line for each round (`plan round 3: 11 route(s) found, 299 shared
cell(s), 9 route(s) on shared ground`) and one for step 4 (`plan placed: 3 waited, 8
placings, 0 left`). The time the plan takes is part of the line `[setup] base
obstacle map`, which the run prints when it takes more than a moment.

## What you can influence

| To | Use |
|---|---|
| let the plan see everything | one run for all nets, `--nets "*"`. The nets of poured planes belong in it too |
| trade vias against length | `--via-cost`, in tenths of a millimetre of track (120: a via is worth 12 mm) |
| keep signals off a layer, or open it to them | `--layer-costs`, one price for each layer. With four and more layers it is 1 everywhere, but 3 on an inner layer that is a ground plane and 2.5 on one that carries supplies only; with fewer, 1 on the front and 3 on the others. A negative price closes a layer to tracks; the pads of its own plane still get their vias |
| give a net the better way | `--net-priority "GLOB:N"`. A net of a higher N is found first, and its ground is dearer to the others |
| get wide supplies | `--power-nets` with `--power-nets-widths`: the plan keeps the room for them |
| get through a fine-pitch part | a smaller `--track-width` and `--clearance`, a finer `--grid-step`, or fan the part out first |
| route net by net | `KICAD_PLAN_TOGETHER=0` in the environment |

[Configuration](configuration.md#planning-the-nets-together) has the options and
variables in full.

## Limits

- It sees one run. Copper laid before it is a wall; nets routed after it have to
  live with what it laid.
- It finds a good arrangement, not the best one. Where several nets would have to
  change sides at the same time, it can settle on a dearer one.
- It does not know about length matching. The nets of a
  [length-matched group](length-matching.md) are planned as short as any other, and
  their meanders are added afterwards, where there is room.
- It moves no parts. If a part stands where nothing gets past, the net stays open,
  and the run names it.

## What it brought

You can repeat this on the repository's own boards (`kicad_files/`), with
`route.py` and no options. The first number is with the plan, the second with
`KICAD_PLAN_TOGETHER=0`. None of these boards has a clearance violation
(`python3 py_tools/board_score.py BOARD` counts all of it):

| Board | Copper layers | Open nets | Vias | Track, mm |
|---|---|---|---|---|
| `esp_prog` | 2 | 0 / 0 | 19 / 31 | 285 / 322 |
| `sonde_u` | 2 | 0 / 0 | 10 / 16 | 507 / 525 |
| `flat_hierarchy` | 2 | 0 / 0 | 41 / 39 | 1534 / 1642 |
| `splitflap_driver` | 2 | 0 / 0 | 145 / 165 | 2799 / 2868 |
| `interf_u_unrouted_placed` | 2 | 0 / 3 | 199 / 278 | 4632 / 5029 |
| `tigard` | 4 | 0 / 1 | 134 / 189 | 1873 / 1846 |

On a larger scale, the recorded routing chains of 121 open-hardware boards, drawn
by lot from 393, were replayed in December 2026 by the same program twice, with
the plan and with `KICAD_PLAN_TOGETHER=0`. With it 9 nets were left open instead
of 22 (fewer on 5 boards, more on none), with 18 % fewer vias, 10 % less track and
17 % less computing time. Signals had 40 % fewer vias; poured supplies had 53 %
more, because each of their pads now has a via of its own where a track used to
chain several.

## In the code

- `py_router/plan_together.py`: its docstring is the full technical account, with
  the reasons. `plan_run` is what a route step calls (`route.batch_route`),
  `plan_routes` holds the rounds, `keep` decides what is laid.
- `rust_router/src/plan_search.rs`: the way of one leg, compiled. It is read off a map of
  what it costs to go to the leg's targets (`tile_map.rs`), made from both ends, a tile of
  the board at a time and no farther than the way needs; what a tile's cells cost is kept
  from leg to leg.
- `py_router/net_rescue.py`: `route_boxed_first` (step 9), `plan_gives_way` (step 10).
- `py_router/held_first.py`: the pieces that come first, and who names them.
- `py_router/mirror_pads.py`: the shared vias of chips on both faces.
- `tests/test_plan_*.py`: the tests of these rules.
